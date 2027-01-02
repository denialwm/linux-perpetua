// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PM7250B (SMB5) charger: minimal charge control.
 *
 * Exposes the state of the SMB5 charger block and lets userspace stop and
 * resume battery charging through the charge_behaviour property
 * ("auto" / "inhibit-charge"), so a USB powered device can run in bypass
 * mode. This driver writes the charge enable command bit, and when USBIN is
 * online may program USBIN_CURRENT_LIMIT_CFG, USBIN AICL options/thresholds
 * (AICL_EN cleared, not enabled),
 * and JEITA_EN_CFG (offsets from qcom_smbx.c). No APSD or QC. Adapter-allow
 * 0x360 is written from TCPM VOLTAGE_NOW (CAF ALLOW_9V / ALLOW_5V); OVERRIDE
 * is not written.
 *
 * If the device tree names a fuel gauge in "power-supplies", the driver also
 * implements a laptop style charge limit (charge_control_start_threshold and
 * charge_control_end_threshold): the gauge capacity is polled and charging
 * is inhibited once it reaches the end threshold and resumed when it falls
 * to the start threshold. When the gauge cannot be read, charging is left
 * enabled. When the device tree lists qcom,charge-current-limits-microamp,
 * a thermal cooling device writes FAST_CHARGE_CURRENT_CFG (0x61) from
 * thermal zone policy; ICL / AICL / JEITA / adapter-allow are unchanged.
 */

#include <linux/bits.h>
#include <linux/bitfield.h>
#include <linux/devm-helpers.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/string.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

/* Offsets from the charger peripheral base (CHGR_BASE, DT "reg" = 0x1000) */
#define CHGR_STATUS_1			0x06
#define  CHGR_STATUS_MASK		GENMASK(2, 0)
#define  CHGR_INHIBIT			0
#define  CHGR_TRICKLE			1
#define  CHGR_PRE			2
#define  CHGR_FULLON			3
#define  CHGR_TAPER			4
#define  CHGR_TERMINATE			5
#define  CHGR_PAUSE			6
#define  CHGR_DISABLE			7
#define CHARGING_ENABLE_CMD		0x42
#define  CHARGING_ENABLE_CMD_BIT	BIT(0)
#define CHGR_CFG2			0x51
#define  CHG_EN_SRC_BIT			BIT(7)
#define  CHG_EN_POLARITY_BIT		BIT(6)
#define FAST_CHARGE_CURRENT_CFG			0x61
#define  FAST_CHARGE_CURRENT_SETTING_MASK	GENMASK(7, 0)

/* DCDC_BASE = CHGR_BASE + 0x100 */
#define POWER_PATH_STATUS		0x10b
#define  USE_USBIN_BIT			BIT(4)
#define  VALID_INPUT_POWER_SRC_BIT	BIT(0)

/* USBIN_BASE = CHGR_BASE + 0x300 */
#define USBIN_INT_RT_STS		0x310
#define  USBIN_PLUGIN_RT_STS_BIT	BIT(4)

#define BATTERY_CHARGER_STATUS_4	0x0A
#define  CHARGE_CURRENT_POST_JEITA_MASK	GENMASK(7, 0)
#define JEITA_EN_CFG			0x90
#define  JEITA_EN_HARDLIMIT_BIT		BIT(4)
#define  JEITA_EN_HOT_SL_CCC_BIT	BIT(1)
#define  JEITA_EN_COLD_SL_CCC_BIT	BIT(0)
#define USBIN_CURRENT_LIMIT_CFG		0x370
#define USBIN_AICL_OPTIONS_CFG			0x380
#define  SUSPEND_ON_COLLAPSE_USBIN_BIT		BIT(7)
#define  USBIN_AICL_START_AT_MAX_BIT		BIT(5)
#define  USBIN_AICL_ADC_EN_BIT			BIT(3)
#define  USBIN_AICL_EN_BIT			BIT(2)
#define  USBIN_HV_COLLAPSE_RESPONSE_BIT		BIT(1)
#define  USBIN_LV_COLLAPSE_RESPONSE_BIT		BIT(0)
#define USBIN_5V_AICL_THRESHOLD_CFG		0x381
#define  USBIN_5V_AICL_THRESHOLD_CFG_MASK	GENMASK(2, 0)
#define USBIN_CONT_AICL_THRESHOLD_CFG		0x384
#define  USBIN_CONT_AICL_THRESHOLD_CFG_MASK	GENMASK(5, 0)
#define AICL_THRESHOLD_SMBX			0x3
#define USBIN_ADAPTER_ALLOW_CFG		0x360
#define  USBIN_ADAPTER_ALLOW_5V		0
#define  USBIN_ADAPTER_ALLOW_9V		2
#define DCDC_FSW_SEL			0x150
#define  DCDC_FSW_9V			8
#define MICRO_9V			9000000
#define TCPM_PSY_PREFIX			"tcpm-source-psy-"
#define ICL_STATUS			0x607
#define CURRENT_SCALE_FACTOR		25000
#define ICL_UA_PD			3000000
#define TEMP_C_MIN			15
#define TEMP_C_MAX			45

#define CHG_LIMIT_POLL_MS		20000
#define CHG_LIMIT_AUTO_HYST		5	/* resume this far below the end threshold */

struct pm7250b_chg {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply *gauge;	/* optional, for the charge limit */
	struct delayed_work limit_work;
	struct mutex lock;	/* protects the fields below and the enable bit */
	bool user_inhibit;	/* userspace asked for inhibit-charge */
	bool limit_hold;	/* charge limit reached */
	u8 start_thr;		/* 0 = end threshold minus CHG_LIMIT_AUTO_HYST */
	u8 end_thr;
	u32 base;
	bool sw_ctrl;		/* charge enable is driven by the command bit */
	bool icl_logged;
	bool aicl_logged;
	bool jeita_logged;
	struct notifier_block psy_nb;
	char tcpm_name[96];
	bool pd_allow_logged;
	unsigned int fcc_hw;
	u32 *fcc_levels_ua;
	unsigned int fcc_num_levels;
	unsigned long fcc_state;
	bool fcc_cool_logged;
};

static int pm7250b_chg_read(struct pm7250b_chg *chg, unsigned int off,
			    unsigned int *val)
{
	return regmap_read(chg->regmap, chg->base + off, val);
}

static int pm7250b_chg_online(struct pm7250b_chg *chg, int *online)
{
	unsigned int stat;
	int ret;

	ret = pm7250b_chg_read(chg, POWER_PATH_STATUS, &stat);
	if (ret)
		return ret;

	*online = (stat & USE_USBIN_BIT) && (stat & VALID_INPUT_POWER_SRC_BIT);
	return 0;
}

static int pm7250b_chg_status(struct pm7250b_chg *chg, int *status)
{
	unsigned int stat;
	int online, ret;

	ret = pm7250b_chg_online(chg, &online);
	if (ret)
		return ret;

	ret = pm7250b_chg_read(chg, CHGR_STATUS_1, &stat);
	if (ret)
		return ret;

	stat = FIELD_GET(CHGR_STATUS_MASK, stat);

	if (!online) {
		*status = (stat == CHGR_TERMINATE || stat == CHGR_INHIBIT) ?
			  POWER_SUPPLY_STATUS_FULL :
			  POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}

	switch (stat) {
	case CHGR_TRICKLE:
	case CHGR_PRE:
	case CHGR_FULLON:
	case CHGR_TAPER:
		*status = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case CHGR_TERMINATE:
	case CHGR_INHIBIT:
		*status = POWER_SUPPLY_STATUS_FULL;
		break;
	case CHGR_PAUSE:
	case CHGR_DISABLE:
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	default:
		*status = POWER_SUPPLY_STATUS_UNKNOWN;
		break;
	}

	return 0;
}

static int pm7250b_chg_charge_type(struct pm7250b_chg *chg, int *type)
{
	unsigned int stat;
	int ret;

	ret = pm7250b_chg_read(chg, CHGR_STATUS_1, &stat);
	if (ret)
		return ret;

	switch (FIELD_GET(CHGR_STATUS_MASK, stat)) {
	case CHGR_TRICKLE:
	case CHGR_PRE:
		*type = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case CHGR_FULLON:
	case CHGR_TAPER:
		*type = POWER_SUPPLY_CHARGE_TYPE_FAST;
		break;
	default:
		*type = POWER_SUPPLY_CHARGE_TYPE_NONE;
		break;
	}

	return 0;
}

static int pm7250b_chg_behaviour(struct pm7250b_chg *chg, int *behaviour)
{
	unsigned int cmd, stat;
	int ret;

	if (!chg->sw_ctrl) {
		/* Pin controlled: the command bit is meaningless, use status */
		ret = pm7250b_chg_read(chg, CHGR_STATUS_1, &stat);
		if (ret)
			return ret;
		*behaviour = FIELD_GET(CHGR_STATUS_MASK, stat) == CHGR_DISABLE ?
			     POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE :
			     POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		return 0;
	}

	ret = pm7250b_chg_read(chg, CHARGING_ENABLE_CMD, &cmd);
	if (ret)
		return ret;

	*behaviour = (cmd & CHARGING_ENABLE_CMD_BIT) ?
		     POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO :
		     POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	return 0;
}

static int pm7250b_chg_start_thr(struct pm7250b_chg *chg)
{
	if (chg->start_thr)
		return chg->start_thr;

	return max_t(int, chg->end_thr - CHG_LIMIT_AUTO_HYST, 0);
}

/* Write the enable bit from the user and charge limit state, lock held */
static int pm7250b_chg_apply(struct pm7250b_chg *chg)
{
	bool inhibit = chg->user_inhibit || chg->limit_hold;
	int ret;

	if (!chg->sw_ctrl)
		return -EOPNOTSUPP;

	ret = regmap_update_bits(chg->regmap, chg->base + CHARGING_ENABLE_CMD,
				 CHARGING_ENABLE_CMD_BIT,
				 inhibit ? 0 : CHARGING_ENABLE_CMD_BIT);
	if (!ret)
		dev_dbg(chg->dev, "charging %s\n",
			inhibit ? "inhibited" : "enabled");
	return ret;
}

/* Update the charge limit state from the gauge, lock held */
static void pm7250b_chg_limit_eval(struct pm7250b_chg *chg)
{
	union power_supply_propval cap;
	bool hold = chg->limit_hold;

	if (chg->end_thr >= 100 || !chg->gauge ||
	    power_supply_get_property(chg->gauge, POWER_SUPPLY_PROP_CAPACITY,
				      &cap) ||
	    cap.intval < 0 || cap.intval > 100) {
		/* Limit off or gauge unusable: always allow charging */
		hold = false;
	} else if (cap.intval >= chg->end_thr) {
		hold = true;
	} else if (cap.intval <= pm7250b_chg_start_thr(chg)) {
		hold = false;
	}

	if (hold != chg->limit_hold) {
		chg->limit_hold = hold;
		dev_info(chg->dev, "charge limit %s\n",
			 hold ? "reached, charging stopped" : "released");
		pm7250b_chg_apply(chg);
	}
}

#define ICL_REG_MA	(ICL_UA_PD / CURRENT_SCALE_FACTOR)

/* Program PD ICL when USBIN is online; lock held */
static void pm7250b_chg_apply_icl(struct pm7250b_chg *chg)
{
	unsigned int cur;
	int online, ret;

	ret = pm7250b_chg_online(chg, &online);
	if (ret || !online)
		return;

	ret = pm7250b_chg_read(chg, USBIN_CURRENT_LIMIT_CFG, &cur);
	if (ret)
		return;

	if (cur == ICL_REG_MA)
		return;

	ret = regmap_write(chg->regmap, chg->base + USBIN_CURRENT_LIMIT_CFG,
			   ICL_REG_MA);
	if (ret)
		return;

	if (!chg->icl_logged) {
		chg->icl_logged = true;
		dev_info(chg->dev, "USBIN ICL set to %u mA scale (%u uA)\n",
			 ICL_REG_MA, ICL_UA_PD);
	}
}

static void pm7250b_chg_apply_aicl(struct pm7250b_chg *chg)
{
	unsigned int opts;
	int online, ret;

	ret = pm7250b_chg_online(chg, &online);
	if (ret || !online)
		return;

	ret = regmap_update_bits(chg->regmap, chg->base + USBIN_AICL_OPTIONS_CFG,
				 USBIN_AICL_START_AT_MAX_BIT |
				 USBIN_AICL_ADC_EN_BIT |
				 USBIN_AICL_EN_BIT |
				 SUSPEND_ON_COLLAPSE_USBIN_BIT |
				 USBIN_HV_COLLAPSE_RESPONSE_BIT |
				 USBIN_LV_COLLAPSE_RESPONSE_BIT,
				 USBIN_HV_COLLAPSE_RESPONSE_BIT |
				 USBIN_LV_COLLAPSE_RESPONSE_BIT);
	if (ret)
		return;

	ret = regmap_update_bits(chg->regmap,
				 chg->base + USBIN_5V_AICL_THRESHOLD_CFG,
				 USBIN_5V_AICL_THRESHOLD_CFG_MASK,
				 AICL_THRESHOLD_SMBX);
	if (ret)
		return;

	ret = regmap_update_bits(chg->regmap,
				 chg->base + USBIN_CONT_AICL_THRESHOLD_CFG,
				 USBIN_CONT_AICL_THRESHOLD_CFG_MASK,
				 AICL_THRESHOLD_SMBX);
	if (ret)
		return;

	if (!chg->aicl_logged) {
		chg->aicl_logged = true;
		if (!pm7250b_chg_read(chg, USBIN_AICL_OPTIONS_CFG, &opts))
			dev_info(chg->dev,
				 "USBIN AICL options=0x%02x (no AICL_EN)\n",
				 opts);
	}
}

/* Clear JEITA soft CCC when gauge temp is in range and POST_JEITA is 0; lock held */
static void pm7250b_chg_apply_jeita(struct pm7250b_chg *chg)
{
	union power_supply_propval temp;
	unsigned int stat4;
	int ret;

	if (!chg->gauge)
		return;

	ret = power_supply_get_property(chg->gauge, POWER_SUPPLY_PROP_TEMP, &temp);
	if (ret || temp.intval < TEMP_C_MIN * 10 || temp.intval > TEMP_C_MAX * 10)
		return;

	ret = pm7250b_chg_read(chg, BATTERY_CHARGER_STATUS_4, &stat4);
	if (ret)
		return;

	if (FIELD_GET(CHARGE_CURRENT_POST_JEITA_MASK, stat4) != 0)
		return;

	ret = regmap_update_bits(chg->regmap, chg->base + JEITA_EN_CFG,
				 JEITA_EN_HOT_SL_CCC_BIT | JEITA_EN_COLD_SL_CCC_BIT,
				 0);
	if (ret)
		return;

	if (!chg->jeita_logged) {
		chg->jeita_logged = true;
		dev_info(chg->dev, "JEITA soft CCC limits cleared (temp %d.%d C)\n",
			 temp.intval / 10, abs(temp.intval % 10));
	}
}

static bool pm7250b_is_tcpm_psy(const struct power_supply *psy)
{
	const char *name;

	if (!psy || !psy->desc)
		return false;
	name = psy->desc->name;
	return name && !strncmp(name, TCPM_PSY_PREFIX, strlen(TCPM_PSY_PREFIX));
}

static void pm7250b_chg_apply_pd_allow(struct pm7250b_chg *chg)
{
	struct power_supply *psy;
	union power_supply_propval volt;
	unsigned int allow, want, fsw;
	int ret;

	if (!chg->tcpm_name[0])
		return;

	psy = power_supply_get_by_name(chg->tcpm_name);
	if (!psy)
		return;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &volt);
	power_supply_put(psy);
	if (ret)
		return;

	want = (volt.intval >= MICRO_9V) ? USBIN_ADAPTER_ALLOW_9V :
					   USBIN_ADAPTER_ALLOW_5V;

	ret = pm7250b_chg_read(chg, USBIN_ADAPTER_ALLOW_CFG, &allow);
	if (ret)
		return;

	if (allow != want) {
		ret = regmap_write(chg->regmap,
				   chg->base + USBIN_ADAPTER_ALLOW_CFG, want);
		if (ret)
			return;
	}

	if (want == USBIN_ADAPTER_ALLOW_9V) {
		ret = pm7250b_chg_read(chg, DCDC_FSW_SEL, &fsw);
		if (!ret && fsw != DCDC_FSW_9V)
			regmap_write(chg->regmap, chg->base + DCDC_FSW_SEL,
				     DCDC_FSW_9V);
	}

	if (!chg->pd_allow_logged && want == USBIN_ADAPTER_ALLOW_9V) {
		chg->pd_allow_logged = true;
		dev_info(chg->dev, "USBIN adapter allow 9V (TCPM %d uV)\n",
			 volt.intval);
	}
}

static int pm7250b_chg_apply_fcc(struct pm7250b_chg *chg)
{
	unsigned int want, got;
	int ret;

	if (!chg->fcc_num_levels)
		return 0;

	if (chg->fcc_state == 0)
		want = chg->fcc_hw;
	else
		want = chg->fcc_levels_ua[chg->fcc_state - 1] /
		       CURRENT_SCALE_FACTOR;

	want &= FAST_CHARGE_CURRENT_SETTING_MASK;

	ret = pm7250b_chg_read(chg, FAST_CHARGE_CURRENT_CFG, &got);
	if (ret)
		return ret;
	if (got == want)
		return 0;

	ret = regmap_write(chg->regmap, chg->base + FAST_CHARGE_CURRENT_CFG,
			   want);
	if (ret) {
		dev_err(chg->dev, "FAST_CHARGE_CURRENT_CFG write failed: %d\n",
			ret);
		return ret;
	}

	if (!chg->fcc_cool_logged && chg->fcc_state) {
		chg->fcc_cool_logged = true;
		dev_info(chg->dev, "FCC thermal state %lu -> 0x%02x\n",
			 chg->fcc_state, want);
	}
	return 0;
}

static int pm7250b_fcc_get_max_state(struct thermal_cooling_device *cdev,
				     unsigned long *state)
{
	struct pm7250b_chg *chg = cdev->devdata;

	*state = chg->fcc_num_levels;
	return 0;
}

static int pm7250b_fcc_get_cur_state(struct thermal_cooling_device *cdev,
				     unsigned long *state)
{
	struct pm7250b_chg *chg = cdev->devdata;

	*state = chg->fcc_state;
	return 0;
}

static int pm7250b_fcc_set_cur_state(struct thermal_cooling_device *cdev,
				     unsigned long state)
{
	struct pm7250b_chg *chg = cdev->devdata;
	int ret;

	if (state > chg->fcc_num_levels)
		return -EINVAL;

	mutex_lock(&chg->lock);
	chg->fcc_state = state;
	ret = pm7250b_chg_apply_fcc(chg);
	mutex_unlock(&chg->lock);
	return ret;
}

static const struct thermal_cooling_device_ops pm7250b_fcc_cooling_ops = {
	.get_max_state = pm7250b_fcc_get_max_state,
	.get_cur_state = pm7250b_fcc_get_cur_state,
	.set_cur_state = pm7250b_fcc_set_cur_state,
};

static int pm7250b_chg_fcc_cool_init(struct pm7250b_chg *chg)
{
	const char *prop = "qcom,charge-current-limits-microamp";
	struct device *dev = chg->dev;
	struct thermal_cooling_device *cdev;
	int count, i, ret;
	unsigned int hw;

	if (!device_property_present(dev, prop))
		return 0;

	count = device_property_count_u32(dev, prop);
	if (count <= 0)
		return dev_err_probe(dev, count ?: -EINVAL, "invalid %s\n", prop);

	chg->fcc_levels_ua = devm_kcalloc(dev, count, sizeof(*chg->fcc_levels_ua),
					  GFP_KERNEL);
	if (!chg->fcc_levels_ua)
		return -ENOMEM;

	ret = device_property_read_u32_array(dev, prop, chg->fcc_levels_ua, count);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read %s\n", prop);

	for (i = 0; i < count; i++) {
		if (!chg->fcc_levels_ua[i] ||
		    (i && chg->fcc_levels_ua[i] >= chg->fcc_levels_ua[i - 1]))
			return dev_err_probe(dev, -EINVAL,
					     "%s must be positive and descending\n",
					     prop);
	}

	ret = pm7250b_chg_read(chg, FAST_CHARGE_CURRENT_CFG, &hw);
	if (ret) {
		dev_err(dev, "FAST_CHARGE_CURRENT_CFG read failed: %d\n", ret);
		chg->fcc_levels_ua = NULL;
		return 0;
	}

	chg->fcc_hw = hw & FAST_CHARGE_CURRENT_SETTING_MASK;
	chg->fcc_num_levels = count;
	chg->fcc_state = 0;

	cdev = devm_thermal_of_cooling_device_register(dev, 0, "pm6150-charger",
						       chg, &pm7250b_fcc_cooling_ops);
	if (IS_ERR(cdev))
		return dev_err_probe(dev, PTR_ERR(cdev),
				     "failed to register FCC cooling device\n");

	return 0;
}

static void pm7250b_unreg_notifier(void *nb)
{
	power_supply_unreg_notifier(nb);
}

static int pm7250b_psy_notifier(struct notifier_block *nb, unsigned long evt,
				void *ptr)
{
	struct pm7250b_chg *chg = container_of(nb, struct pm7250b_chg, psy_nb);
	struct power_supply *psy = ptr;

	if (evt != PSY_EVENT_PROP_CHANGED || !pm7250b_is_tcpm_psy(psy))
		return NOTIFY_DONE;

	strscpy(chg->tcpm_name, psy->desc->name, sizeof(chg->tcpm_name));
	schedule_delayed_work(&chg->limit_work, 0);
	return NOTIFY_OK;
}

static void pm7250b_chg_limit_work(struct work_struct *work)
{
	struct pm7250b_chg *chg = container_of(to_delayed_work(work),
					       struct pm7250b_chg, limit_work);

	mutex_lock(&chg->lock);
	pm7250b_chg_limit_eval(chg);
	pm7250b_chg_apply_icl(chg);
	pm7250b_chg_apply_aicl(chg);
	pm7250b_chg_apply_jeita(chg);
	pm7250b_chg_apply_pd_allow(chg);
	mutex_unlock(&chg->lock);

	schedule_delayed_work(&chg->limit_work,
			      msecs_to_jiffies(CHG_LIMIT_POLL_MS));
}

static int pm7250b_chg_get_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct pm7250b_chg *chg = power_supply_get_drvdata(psy);
	unsigned int stat;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		return pm7250b_chg_online(chg, &val->intval);
	case POWER_SUPPLY_PROP_PRESENT:
		ret = pm7250b_chg_read(chg, USBIN_INT_RT_STS, &stat);
		if (ret)
			return ret;
		val->intval = !!(stat & USBIN_PLUGIN_RT_STS_BIT);
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		return pm7250b_chg_status(chg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		return pm7250b_chg_charge_type(chg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return pm7250b_chg_behaviour(chg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = chg->end_thr;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = pm7250b_chg_start_thr(chg);
		return 0;
	default:
		return -EINVAL;
	}
}

static int pm7250b_chg_set_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    const union power_supply_propval *val)
{
	struct pm7250b_chg *chg = power_supply_get_drvdata(psy);
	int ret = 0;

	if (!chg->sw_ctrl)
		return -EOPNOTSUPP;

	mutex_lock(&chg->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		switch (val->intval) {
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
			chg->user_inhibit = false;
			break;
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
			chg->user_inhibit = true;
			break;
		default:
			ret = -EINVAL;
		}
		if (!ret) {
			ret = pm7250b_chg_apply(chg);
			if (!ret)
				dev_info(chg->dev, "charging %s by userspace request\n",
					 chg->user_inhibit ? "inhibited" : "enabled");
		}
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (val->intval < 1 || val->intval > 100 ||
		    (chg->start_thr && val->intval <= chg->start_thr)) {
			ret = -EINVAL;
			break;
		}
		chg->end_thr = val->intval;
		pm7250b_chg_limit_eval(chg);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		if (val->intval < 0 || val->intval >= chg->end_thr) {
			ret = -EINVAL;
			break;
		}
		chg->start_thr = val->intval;
		pm7250b_chg_limit_eval(chg);
		break;
	default:
		ret = -EINVAL;
	}
	mutex_unlock(&chg->lock);

	return ret;
}

static int pm7250b_chg_writeable(struct power_supply *psy,
				 enum power_supply_property psp)
{
	struct pm7250b_chg *chg = power_supply_get_drvdata(psy);

	return chg->sw_ctrl;
}

static const enum power_supply_property pm7250b_chg_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc pm7250b_chg_desc = {
	.name = "pm7250b-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
	.properties = pm7250b_chg_props,
	.num_properties = ARRAY_SIZE(pm7250b_chg_props),
	.get_property = pm7250b_chg_get_property,
	.set_property = pm7250b_chg_set_property,
	.property_is_writeable = pm7250b_chg_writeable,
};

static int pm7250b_chg_probe(struct platform_device *pdev)
{
	struct power_supply_config cfg = {};
	struct device *dev = &pdev->dev;
	struct pm7250b_chg *chg;
	unsigned int cfg2, cmd, stat;
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
	chg->end_thr = 100;
	mutex_init(&chg->lock);

	ret = devm_delayed_work_autocancel(dev, &chg->limit_work,
					   pm7250b_chg_limit_work);
	if (ret)
		return ret;

	chg->regmap = dev_get_regmap(dev->parent, NULL);
	if (!chg->regmap)
		return dev_err_probe(dev, -ENODEV, "no parent regmap\n");

	ret = device_property_read_u32(dev, "reg", &chg->base);
	if (ret)
		return dev_err_probe(dev, ret, "no reg property\n");

	/*
	 * Read-only look at how charge enable is wired. With CHG_EN_SRC = 0
	 * the command register decides (active high, polarity only applies
	 * to the hardware pin). Anything else: report only, never write.
	 */
	ret = pm7250b_chg_read(chg, CHGR_CFG2, &cfg2);
	if (!ret)
		ret = pm7250b_chg_read(chg, CHARGING_ENABLE_CMD, &cmd);
	if (!ret)
		ret = pm7250b_chg_read(chg, CHGR_STATUS_1, &stat);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read charger registers\n");

	chg->sw_ctrl = !(cfg2 & CHG_EN_SRC_BIT);

	dev_info(dev,
		 "CHGR_CFG2=0x%02x (CHG_EN_SRC=%s, CHG_EN_POLARITY=%s) ENABLE_CMD=0x%02x STATUS_1=0x%02x: %s\n",
		 cfg2, (cfg2 & CHG_EN_SRC_BIT) ? "pin" : "command",
		 (cfg2 & CHG_EN_POLARITY_BIT) ? "1" : "0", cmd, stat,
		 chg->sw_ctrl ? "charge control via command bit (active high)" :
				"pin controlled, charge control disabled");

	if (chg->sw_ctrl && device_property_present(dev, "power-supplies")) {
		chg->gauge = devm_power_supply_get_by_reference(dev, "power-supplies");
		if (IS_ERR(chg->gauge))
			return dev_err_probe(dev, PTR_ERR(chg->gauge),
					     "cannot get the fuel gauge\n");
	}

	cfg.drv_data = chg;
	cfg.fwnode = dev_fwnode(dev);

	chg->psy = devm_power_supply_register(dev, &pm7250b_chg_desc, &cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "failed to register power supply\n");

	if (chg->gauge)
		schedule_delayed_work(&chg->limit_work,
				      msecs_to_jiffies(CHG_LIMIT_POLL_MS));

	if (chg->sw_ctrl) {
		mutex_lock(&chg->lock);
		pm7250b_chg_apply_icl(chg);
		pm7250b_chg_apply_aicl(chg);
		pm7250b_chg_apply_jeita(chg);
		pm7250b_chg_apply_pd_allow(chg);
		mutex_unlock(&chg->lock);
	}

	chg->psy_nb.notifier_call = pm7250b_psy_notifier;
	ret = power_supply_reg_notifier(&chg->psy_nb);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register psy notifier\n");
	ret = devm_add_action_or_reset(dev, pm7250b_unreg_notifier, &chg->psy_nb);
	if (ret)
		return ret;

	return pm7250b_chg_fcc_cool_init(chg);
}

static const struct of_device_id pm7250b_chg_of_match[] = {
	{ .compatible = "qcom,pm6150-charger" },
	{ .compatible = "qcom,pm7250b-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, pm7250b_chg_of_match);

static struct platform_driver pm7250b_chg_driver = {
	.probe = pm7250b_chg_probe,
	.driver = {
		.name = "qcom-pm7250b-charger",
		.of_match_table = pm7250b_chg_of_match,
	},
};
module_platform_driver(pm7250b_chg_driver);

MODULE_DESCRIPTION("Qualcomm PM7250B charger status and charge inhibit control");
MODULE_LICENSE("GPL");
