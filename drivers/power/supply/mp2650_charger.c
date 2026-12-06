// SPDX-License-Identifier: GPL-2.0-only
/*
 * Monolithic Power Systems MP2650 2S-4S buck-boost battery charger driver
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#define MP2650_REG_IINLIM1		0x00
#define MP2650_IINLIM_MASK		GENMASK(6, 0)
#define MP2650_IINLIM_STEP_UA		50000
#define MP2650_IINLIM_MIN_UA		100000
#define MP2650_IINLIM_MAX_UA		5000000

#define MP2650_REG_VINDPM		0x01
#define MP2650_VINDPM_STEP_UV		100000
#define MP2650_VINDPM_MIN_UV		3200000
#define MP2650_VINDPM_MAX_UV		22000000

#define MP2650_REG_ICHG			0x02
#define MP2650_ICHG_STEP_UA		50000
#define MP2650_ICHG_MIN_UA		100000
#define MP2650_ICHG_MAX_UA		5000000

#define MP2650_REG_IPRE_ITERM		0x03
#define MP2650_IPRE_MASK		GENMASK(7, 4)
#define MP2650_ITERM_MASK		GENMASK(3, 0)
#define MP2650_IPRE_480MA		8
#define MP2650_ITERM_200MA		2

#define MP2650_REG_VREG			0x04
#define MP2650_VREG_MASK		GENMASK(6, 1)
#define MP2650_VRECHG_MASK		BIT(0)
#define MP2650_VREG_CELL_MIN_UV		3712500
#define MP2650_VREG_CELL_STEP_UV	12500
#define MP2650_VREG_CELL_MAX_UV		4500000

#define MP2650_REG_BAT_CFG		0x07
#define MP2650_BAT_CELLS_MASK		GENMASK(7, 6)
#define MP2650_BAT_CELLS_2S		0
#define MP2650_PRECHG_TH_MASK		GENMASK(5, 4)
#define MP2650_PRECHG_TH_6800MV		1

#define MP2650_REG_CTRL0		0x08
#define MP2650_CTRL0_REG_RST		BIT(7)
#define MP2650_CTRL0_WDT_RST		BIT(6)
#define MP2650_CTRL0_OTG_EN		BIT(5)
#define MP2650_CTRL0_CHG_EN		BIT(4)
#define MP2650_CTRL0_LEARN_EN		BIT(3)
#define MP2650_CTRL0_BFET_EN		BIT(1)

#define MP2650_REG_CTRL1		0x09
#define MP2650_CTRL1_TERM_EN		BIT(6)
#define MP2650_CTRL1_WDT_MASK		GENMASK(5, 4)
#define MP2650_CTRL1_WDT_DISABLE	0
#define MP2650_CTRL1_CHG_TIMER_EN	BIT(3)
#define MP2650_CTRL1_FAST_TIMER_MASK	GENMASK(2, 1)
#define MP2650_CTRL1_FAST_TIMER_12H	2

#define MP2650_REG_IINLIM2		0x0f
#define MP2650_REG_ILIM2_TIME		0x10
#define MP2650_REG_ILIM_TOTAL_TIME	0x11

#define MP2650_REG_STATUS		0x13
#define MP2650_STAT_CHG_MASK		GENMASK(3, 2)
#define MP2650_STAT_CHG_NONE		0
#define MP2650_STAT_CHG_PRE		1
#define MP2650_STAT_CHG_FAST		2
#define MP2650_STAT_CHG_DONE		3
#define MP2650_STAT_VIN_PG		BIT(1)

#define MP2650_REG_FAULT		0x14
#define MP2650_REG_REV			0x15

#define MP2650_REG_VBAT_L		0x16
#define MP2650_REG_IBAT_L		0x1a
#define MP2650_REG_VBUS_L		0x1c
#define MP2650_REG_IBUS_L		0x1e
#define MP2650_MAX_REG			0x36

#define MP2650_DEFAULT_CELLS		2U
#define MP2650_DEFAULT_VREG_UV		8875000U
#define MP2650_DEFAULT_MAX_ICHG_UA	2000000U
#define MP2650_DEFAULT_MAX_IINLIM_UA	2000000U
#define MP2650_5V_ICHG_UA		1100000U
#define MP2650_CDP_ICHG_UA		1000000U
#define MP2650_CDP_IINLIM_UA		1500000U
#define MP2650_SDP_UA			500000U
#define MP2650_VINDPM_5V_UV		4500000U

struct mp2650_charger {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct gpio_desc *otg_en_gpio;
	struct notifier_block psy_nb;
	struct delayed_work sync_work;
	struct mutex lock;

	u32 cells;
	u32 vreg_max_uv;
	u32 ichg_max_ua;
	u32 iinlim_max_ua;

	enum power_supply_usb_type usb_type;
	u32 cur_vindpm_uv;

	spinlock_t name_lock;
	char tcpm_name[64];
	char bc12_name[64];
};

static const struct regmap_config mp2650_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MP2650_MAX_REG,
	.cache_type = REGCACHE_NONE,
};

static int mp2650_read_adc10(struct mp2650_charger *mp, u8 reg_lo, u32 *raw)
{
	u8 buf[2];
	int ret;

	ret = regmap_bulk_read(mp->regmap, reg_lo, buf, sizeof(buf));
	if (ret)
		return ret;

	*raw = ((u32)buf[1] << 2) | (buf[0] >> 6);
	return 0;
}

static int mp2650_set_iinlim(struct mp2650_charger *mp, u32 ua)
{
	u32 val;
	int ret;

	ua = clamp(ua, MP2650_IINLIM_MIN_UA, mp->iinlim_max_ua);
	val = ua / MP2650_IINLIM_STEP_UA;

	ret = regmap_update_bits(mp->regmap, MP2650_REG_IINLIM1,
				 MP2650_IINLIM_MASK,
				 FIELD_PREP(MP2650_IINLIM_MASK, val));
	if (ret)
		return ret;

	return regmap_update_bits(mp->regmap, MP2650_REG_IINLIM2,
				  MP2650_IINLIM_MASK,
				  FIELD_PREP(MP2650_IINLIM_MASK, val));
}

static int mp2650_get_iinlim(struct mp2650_charger *mp, int *ua)
{
	unsigned int val;
	int ret;

	ret = regmap_read(mp->regmap, MP2650_REG_IINLIM1, &val);
	if (ret)
		return ret;

	*ua = FIELD_GET(MP2650_IINLIM_MASK, val) * MP2650_IINLIM_STEP_UA;
	return 0;
}

static int mp2650_set_vindpm(struct mp2650_charger *mp, u32 uv)
{
	u32 val;
	int ret;

	uv = clamp(uv, MP2650_VINDPM_MIN_UV, MP2650_VINDPM_MAX_UV);
	val = uv / MP2650_VINDPM_STEP_UV;

	ret = regmap_write(mp->regmap, MP2650_REG_VINDPM, val);
	if (!ret)
		mp->cur_vindpm_uv = val * MP2650_VINDPM_STEP_UV;
	return ret;
}

static int mp2650_get_vindpm(struct mp2650_charger *mp, int *uv)
{
	unsigned int val;
	int ret;

	ret = regmap_read(mp->regmap, MP2650_REG_VINDPM, &val);
	if (ret)
		return ret;

	*uv = val * MP2650_VINDPM_STEP_UV;
	return 0;
}

static int mp2650_set_ichg(struct mp2650_charger *mp, u32 ua)
{
	u32 val;

	ua = clamp(ua, MP2650_ICHG_MIN_UA, mp->ichg_max_ua);
	val = ua / MP2650_ICHG_STEP_UA;
	return regmap_write(mp->regmap, MP2650_REG_ICHG, val);
}

static int mp2650_get_ichg(struct mp2650_charger *mp, int *ua)
{
	unsigned int val;
	int ret;

	ret = regmap_read(mp->regmap, MP2650_REG_ICHG, &val);
	if (ret)
		return ret;

	*ua = val * MP2650_ICHG_STEP_UA;
	return 0;
}

static int mp2650_set_vreg(struct mp2650_charger *mp, u32 uv)
{
	u32 cell_uv, val;

	cell_uv = uv / mp->cells;
	cell_uv = clamp(cell_uv, MP2650_VREG_CELL_MIN_UV,
			min(mp->vreg_max_uv / mp->cells,
			    (u32)MP2650_VREG_CELL_MAX_UV));
	val = (cell_uv - MP2650_VREG_CELL_MIN_UV) / MP2650_VREG_CELL_STEP_UV;

	return regmap_update_bits(mp->regmap, MP2650_REG_VREG,
				  MP2650_VREG_MASK,
				  FIELD_PREP(MP2650_VREG_MASK, val));
}

static int mp2650_get_vreg(struct mp2650_charger *mp, int *uv)
{
	unsigned int val;
	u32 cell_uv;
	int ret;

	ret = regmap_read(mp->regmap, MP2650_REG_VREG, &val);
	if (ret)
		return ret;

	cell_uv = MP2650_VREG_CELL_MIN_UV +
		  FIELD_GET(MP2650_VREG_MASK, val) * MP2650_VREG_CELL_STEP_UV;
	*uv = cell_uv * mp->cells;
	return 0;
}

static int mp2650_hw_init(struct mp2650_charger *mp)
{
	int ret;

	if (mp->otg_en_gpio)
		gpiod_set_value_cansleep(mp->otg_en_gpio, 0);

	/* Keep 2nd input current limit duration short (hardware safeguard). */
	ret = regmap_write(mp->regmap, MP2650_REG_ILIM2_TIME, 0x01);
	if (ret)
		return ret;
	ret = regmap_write(mp->regmap, MP2650_REG_ILIM_TOTAL_TIME, 0xff);
	if (ret)
		return ret;

	/* Configure 2S cell count and 6.8 V precharge threshold. */
	ret = regmap_update_bits(mp->regmap, MP2650_REG_BAT_CFG,
				 MP2650_BAT_CELLS_MASK | MP2650_PRECHG_TH_MASK,
				 FIELD_PREP(MP2650_BAT_CELLS_MASK,
					    MP2650_BAT_CELLS_2S) |
				 FIELD_PREP(MP2650_PRECHG_TH_MASK,
					    MP2650_PRECHG_TH_6800MV));
	if (ret)
		return ret;

	/* 480 mA precharge, 200 mA termination. */
	ret = regmap_write(mp->regmap, MP2650_REG_IPRE_ITERM,
			   FIELD_PREP(MP2650_IPRE_MASK, MP2650_IPRE_480MA) |
			   FIELD_PREP(MP2650_ITERM_MASK, MP2650_ITERM_200MA));
	if (ret)
		return ret;

	/* 100 mV recharge offset and pack float voltage. */
	ret = regmap_update_bits(mp->regmap, MP2650_REG_VREG,
				 MP2650_VRECHG_MASK, 0);
	if (ret)
		return ret;
	ret = mp2650_set_vreg(mp, mp->vreg_max_uv);
	if (ret)
		return ret;

	/* Enable termination and 12h safety timer; keep WDT off for s2idle. */
	ret = regmap_update_bits(mp->regmap, MP2650_REG_CTRL1,
				 MP2650_CTRL1_TERM_EN | MP2650_CTRL1_WDT_MASK |
				 MP2650_CTRL1_CHG_TIMER_EN |
				 MP2650_CTRL1_FAST_TIMER_MASK,
				 MP2650_CTRL1_TERM_EN |
				 FIELD_PREP(MP2650_CTRL1_WDT_MASK,
					    MP2650_CTRL1_WDT_DISABLE) |
				 MP2650_CTRL1_CHG_TIMER_EN |
				 FIELD_PREP(MP2650_CTRL1_FAST_TIMER_MASK,
					    MP2650_CTRL1_FAST_TIMER_12H));
	if (ret)
		return ret;

	/* Conservative startup limits until TCPM / BC1.2 reports a source. */
	ret = mp2650_set_vindpm(mp, MP2650_VINDPM_5V_UV);
	if (ret)
		return ret;
	ret = mp2650_set_iinlim(mp, MP2650_SDP_UA);
	if (ret)
		return ret;
	ret = mp2650_set_ichg(mp, MP2650_SDP_UA);
	if (ret)
		return ret;

	/* Disable OTG and learn/suspend mode; enable BFET and charging. */
	return regmap_update_bits(mp->regmap, MP2650_REG_CTRL0,
				  MP2650_CTRL0_OTG_EN | MP2650_CTRL0_CHG_EN |
				  MP2650_CTRL0_LEARN_EN | MP2650_CTRL0_BFET_EN,
				  MP2650_CTRL0_CHG_EN | MP2650_CTRL0_BFET_EN);
}

static struct power_supply *mp2650_get_tcpm_psy(struct mp2650_charger *mp)
{
	struct power_supply *psy;
	char name[64];
	unsigned long flags;

	spin_lock_irqsave(&mp->name_lock, flags);
	strscpy(name, mp->tcpm_name, sizeof(name));
	spin_unlock_irqrestore(&mp->name_lock, flags);

	if (name[0]) {
		psy = power_supply_get_by_name(name);
		if (psy)
			return psy;
	}

	psy = power_supply_get_by_reference(dev_fwnode(mp->dev),
					    "power-supplies");
	if (IS_ERR_OR_NULL(psy))
		return NULL;
	return psy;
}

static struct power_supply *mp2650_get_bc12_psy(struct mp2650_charger *mp)
{
	struct power_supply *psy;
	char name[64];
	unsigned long flags;

	spin_lock_irqsave(&mp->name_lock, flags);
	strscpy(name, mp->bc12_name, sizeof(name));
	spin_unlock_irqrestore(&mp->name_lock, flags);

	if (name[0]) {
		psy = power_supply_get_by_name(name);
		if (psy)
			return psy;
	}

	psy = power_supply_get_by_reference(dev_fwnode(mp->dev),
					    "bc12-supply");
	if (IS_ERR_OR_NULL(psy))
		return NULL;
	return psy;
}

static void mp2650_sync_work(struct work_struct *work)
{
	struct mp2650_charger *mp =
		container_of(work, struct mp2650_charger, sync_work.work);
	struct power_supply *tcpm_psy, *bc12_psy;
	union power_supply_propval val;
	bool tcpm_online = false, bc12_online = false;
	enum power_supply_usb_type tcpm_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	enum power_supply_usb_type bc12_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	enum power_supply_usb_type new_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	u32 tcpm_vbus_uv = 0, tcpm_imax_ua = 0;
	u32 vindpm_uv = MP2650_VINDPM_5V_UV;
	u32 iinlim_ua = MP2650_SDP_UA;
	u32 ichg_ua = MP2650_SDP_UA;
	int ret;

	tcpm_psy = mp2650_get_tcpm_psy(mp);
	if (tcpm_psy) {
		if (!power_supply_get_property(tcpm_psy,
					       POWER_SUPPLY_PROP_ONLINE, &val))
			tcpm_online = !!val.intval;
		if (!power_supply_get_property(tcpm_psy,
					       POWER_SUPPLY_PROP_USB_TYPE, &val))
			tcpm_type = val.intval;
		if (!power_supply_get_property(tcpm_psy,
					       POWER_SUPPLY_PROP_VOLTAGE_NOW, &val))
			tcpm_vbus_uv = max(val.intval, 0);
		if (!power_supply_get_property(tcpm_psy,
					       POWER_SUPPLY_PROP_CURRENT_MAX, &val))
			tcpm_imax_ua = max(val.intval, 0);
		power_supply_put(tcpm_psy);
	}

	bc12_psy = mp2650_get_bc12_psy(mp);
	if (bc12_psy) {
		if (!power_supply_get_property(bc12_psy,
					       POWER_SUPPLY_PROP_ONLINE, &val))
			bc12_online = !!val.intval;
		if (!power_supply_get_property(bc12_psy,
					       POWER_SUPPLY_PROP_USB_TYPE, &val))
			bc12_type = val.intval;
		power_supply_put(bc12_psy);
	}

	if (tcpm_online &&
	    (tcpm_type == POWER_SUPPLY_USB_TYPE_PD ||
	     tcpm_type == POWER_SUPPLY_USB_TYPE_PD_PPS) &&
	    tcpm_vbus_uv >= 8000000) {
		new_type = tcpm_type;
		vindpm_uv = clamp(tcpm_vbus_uv - 1000000,
				  (u32)MP2650_VINDPM_5V_UV, 15000000U);
		iinlim_ua = clamp(tcpm_imax_ua ? tcpm_imax_ua : mp->iinlim_max_ua,
				  (u32)MP2650_SDP_UA, mp->iinlim_max_ua);
		ichg_ua = mp->ichg_max_ua;
	} else if (tcpm_online &&
		   (tcpm_type == POWER_SUPPLY_USB_TYPE_PD ||
		    tcpm_type == POWER_SUPPLY_USB_TYPE_PD_PPS ||
		    tcpm_imax_ua >= 1500000)) {
		new_type = (tcpm_type == POWER_SUPPLY_USB_TYPE_PD ||
			    tcpm_type == POWER_SUPPLY_USB_TYPE_PD_PPS) ?
			   tcpm_type : POWER_SUPPLY_USB_TYPE_C;
		vindpm_uv = MP2650_VINDPM_5V_UV;
		iinlim_ua = clamp(tcpm_imax_ua ? tcpm_imax_ua : mp->iinlim_max_ua,
				  MP2650_SDP_UA, mp->iinlim_max_ua);
		ichg_ua = min(mp->ichg_max_ua, MP2650_5V_ICHG_UA);
	} else if (bc12_online) {
		new_type = bc12_type;
		vindpm_uv = MP2650_VINDPM_5V_UV;
		switch (bc12_type) {
		case POWER_SUPPLY_USB_TYPE_DCP:
			iinlim_ua = mp->iinlim_max_ua;
			ichg_ua = min(mp->ichg_max_ua, MP2650_5V_ICHG_UA);
			break;
		case POWER_SUPPLY_USB_TYPE_CDP:
			iinlim_ua = min(mp->iinlim_max_ua, MP2650_CDP_IINLIM_UA);
			ichg_ua = min(mp->ichg_max_ua, MP2650_CDP_ICHG_UA);
			break;
		default:
			iinlim_ua = MP2650_SDP_UA;
			ichg_ua = MP2650_SDP_UA;
			break;
		}
	} else if (tcpm_online) {
		new_type = POWER_SUPPLY_USB_TYPE_C;
		vindpm_uv = MP2650_VINDPM_5V_UV;
		iinlim_ua = MP2650_SDP_UA;
		ichg_ua = MP2650_SDP_UA;
	}

	guard(mutex)(&mp->lock);

	mp->usb_type = new_type;

	/* Raise VINDPM before raising current; lower current before lowering VINDPM. */
	if (vindpm_uv >= mp->cur_vindpm_uv) {
		ret = mp2650_set_vindpm(mp, vindpm_uv);
		if (!ret)
			ret = mp2650_set_iinlim(mp, iinlim_ua);
	} else {
		ret = mp2650_set_iinlim(mp, iinlim_ua);
		if (!ret)
			ret = mp2650_set_vindpm(mp, vindpm_uv);
	}
	if (!ret)
		ret = mp2650_set_ichg(mp, ichg_ua);
	if (ret)
		dev_err(mp->dev, "failed to apply limits: %d\n", ret);
	else
		dev_dbg(mp->dev, "type=%d vindpm=%u mV iinlim=%u mA ichg=%u mA\n",
			new_type, vindpm_uv / 1000, iinlim_ua / 1000,
			ichg_ua / 1000);

	power_supply_changed(mp->psy);
}

static int mp2650_psy_notifier(struct notifier_block *nb, unsigned long evt,
			       void *ptr)
{
	struct mp2650_charger *mp =
		container_of(nb, struct mp2650_charger, psy_nb);
	struct power_supply *psy = ptr;
	unsigned long flags;

	if (evt != PSY_EVENT_PROP_CHANGED || !psy || psy == mp->psy)
		return NOTIFY_OK;

	if (!strncmp(psy->desc->name, "tcpm-source-psy-", 16)) {
		spin_lock_irqsave(&mp->name_lock, flags);
		strscpy(mp->tcpm_name, psy->desc->name, sizeof(mp->tcpm_name));
		spin_unlock_irqrestore(&mp->name_lock, flags);
		mod_delayed_work(system_dfl_wq, &mp->sync_work,
				 msecs_to_jiffies(100));
	} else if (!strncmp(psy->desc->name, "mt6360-chg", 10)) {
		spin_lock_irqsave(&mp->name_lock, flags);
		strscpy(mp->bc12_name, psy->desc->name, sizeof(mp->bc12_name));
		spin_unlock_irqrestore(&mp->name_lock, flags);
		mod_delayed_work(system_dfl_wq, &mp->sync_work,
				 msecs_to_jiffies(100));
	}

	return NOTIFY_OK;
}

static void mp2650_external_power_changed(struct power_supply *psy)
{
	struct mp2650_charger *mp = power_supply_get_drvdata(psy);

	mod_delayed_work(system_dfl_wq, &mp->sync_work, msecs_to_jiffies(100));
}

static enum power_supply_property mp2650_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
};

static int mp2650_get_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct mp2650_charger *mp = power_supply_get_drvdata(psy);
	unsigned int reg;
	u32 raw;
	int ret;

	guard(mutex)(&mp->lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = regmap_read(mp->regmap, MP2650_REG_STATUS, &reg);
		if (ret)
			return ret;
		val->intval = !!(reg & MP2650_STAT_VIN_PG);
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		ret = regmap_read(mp->regmap, MP2650_REG_STATUS, &reg);
		if (ret)
			return ret;
		switch (FIELD_GET(MP2650_STAT_CHG_MASK, reg)) {
		case MP2650_STAT_CHG_PRE:
		case MP2650_STAT_CHG_FAST:
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
			break;
		case MP2650_STAT_CHG_DONE:
			val->intval = POWER_SUPPLY_STATUS_FULL;
			break;
		default:
			val->intval = (reg & MP2650_STAT_VIN_PG) ?
				      POWER_SUPPLY_STATUS_NOT_CHARGING :
				      POWER_SUPPLY_STATUS_DISCHARGING;
			break;
		}
		return 0;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = mp->usb_type;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = mp2650_read_adc10(mp, MP2650_REG_VBUS_L, &raw);
		if (ret)
			return ret;
		val->intval = raw * 25000;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = mp2650_read_adc10(mp, MP2650_REG_IBUS_L, &raw);
		if (ret)
			return ret;
		val->intval = raw * 6250;
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return mp2650_get_iinlim(mp, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		return mp2650_get_vindpm(mp, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return mp2650_get_ichg(mp, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = mp->ichg_max_ua;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return mp2650_get_vreg(mp, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = mp->vreg_max_uv;
		return 0;
	default:
		return -EINVAL;
	}
}

static int mp2650_set_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       const union power_supply_propval *val)
{
	struct mp2650_charger *mp = power_supply_get_drvdata(psy);

	guard(mutex)(&mp->lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return mp2650_set_iinlim(mp, val->intval);
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		return mp2650_set_vindpm(mp, val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return mp2650_set_ichg(mp, val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return mp2650_set_vreg(mp, val->intval);
	default:
		return -EINVAL;
	}
}

static int mp2650_prop_is_writeable(struct power_supply *psy,
				    enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return 1;
	default:
		return 0;
	}
}

static const struct power_supply_desc mp2650_psy_desc = {
	.name = "mp2650-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_C) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS),
	.properties = mp2650_props,
	.num_properties = ARRAY_SIZE(mp2650_props),
	.get_property = mp2650_get_property,
	.set_property = mp2650_set_property,
	.property_is_writeable = mp2650_prop_is_writeable,
	.external_power_changed = mp2650_external_power_changed,
};

static void mp2650_unreg_notifier(void *data)
{
	power_supply_unreg_notifier(data);
}

static int mp2650_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config psy_cfg = {};
	struct mp2650_charger *mp;
	unsigned int rev, stat;
	u32 vbus_raw = 0, vbat_raw = 0;
	int ret;

	mp = devm_kzalloc(dev, sizeof(*mp), GFP_KERNEL);
	if (!mp)
		return -ENOMEM;

	mp->dev = dev;
	mp->cells = MP2650_DEFAULT_CELLS;
	mp->vreg_max_uv = MP2650_DEFAULT_VREG_UV;
	mp->ichg_max_ua = MP2650_DEFAULT_MAX_ICHG_UA;
	mp->iinlim_max_ua = MP2650_DEFAULT_MAX_IINLIM_UA;
	spin_lock_init(&mp->name_lock);

	device_property_read_u32(dev, "constant-charge-voltage-max-microvolt",
				 &mp->vreg_max_uv);
	device_property_read_u32(dev, "constant-charge-current-max-microamp",
				 &mp->ichg_max_ua);
	device_property_read_u32(dev, "input-current-limit-microamp",
				 &mp->iinlim_max_ua);

	ret = devm_mutex_init(dev, &mp->lock);
	if (ret)
		return ret;

	mp->regmap = devm_regmap_init_i2c(client, &mp2650_regmap_config);
	if (IS_ERR(mp->regmap))
		return dev_err_probe(dev, PTR_ERR(mp->regmap),
				     "failed to init regmap\n");

	ret = regmap_read(mp->regmap, MP2650_REG_REV, &rev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read MP2650 rev\n");

	mp->otg_en_gpio = devm_gpiod_get_optional(dev, "otg-en", GPIOD_OUT_LOW);
	if (IS_ERR(mp->otg_en_gpio))
		return dev_err_probe(dev, PTR_ERR(mp->otg_en_gpio),
				     "failed to get otg-en gpio\n");

	ret = mp2650_hw_init(mp);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init MP2650\n");

	psy_cfg.fwnode = dev_fwnode(dev);
	psy_cfg.drv_data = mp;
	mp->psy = devm_power_supply_register(dev, &mp2650_psy_desc, &psy_cfg);
	if (IS_ERR(mp->psy))
		return dev_err_probe(dev, PTR_ERR(mp->psy),
				     "failed to register power supply\n");

	ret = devm_delayed_work_autocancel(dev, &mp->sync_work,
					   mp2650_sync_work);
	if (ret)
		return ret;

	mp->psy_nb.notifier_call = mp2650_psy_notifier;
	ret = power_supply_reg_notifier(&mp->psy_nb);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, mp2650_unreg_notifier, &mp->psy_nb);
	if (ret)
		return ret;

	regmap_read(mp->regmap, MP2650_REG_STATUS, &stat);
	mp2650_read_adc10(mp, MP2650_REG_VBUS_L, &vbus_raw);
	mp2650_read_adc10(mp, MP2650_REG_VBAT_L, &vbat_raw);
	dev_info(dev, "MP2650 rev 0x%02x stat 0x%02x vbus=%u mV vbat=%u mV\n",
		 rev, stat, vbus_raw * 25, (vbat_raw * 25) / 2);

	schedule_delayed_work(&mp->sync_work, msecs_to_jiffies(500));
	return 0;
}

static const struct of_device_id mp2650_of_match[] = {
	{ .compatible = "mps,mp2650" },
	{ }
};
MODULE_DEVICE_TABLE(of, mp2650_of_match);

static const struct i2c_device_id mp2650_i2c_id[] = {
	{ "mp2650" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, mp2650_i2c_id);

static struct i2c_driver mp2650_driver = {
	.driver = {
		.name = "mp2650-charger",
		.of_match_table = mp2650_of_match,
	},
	.probe = mp2650_probe,
	.id_table = mp2650_i2c_id,
};
module_i2c_driver(mp2650_driver);

MODULE_DESCRIPTION("MPS MP2650 2S-4S buck-boost battery charger driver");
MODULE_LICENSE("GPL");
