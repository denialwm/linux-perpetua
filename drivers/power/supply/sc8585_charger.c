// SPDX-License-Identifier: GPL-2.0-only
/*
 * Southchip SC8585 4:1 / 2:1 / 1:1 switched-capacitor charge pump and
 * integrated USB OVPGATE controller.
 *
 * Wakes the IC from low-power mode, verifies chip ID 0x85, programs 2:1-ready
 * hardware OVP/OCP limits (14 V VUSB_OVP, 12 V VBUS_OVP, 4.7 V VBAT_OVP,
 * 5.5 A IBUS_OCP), coordinates OVPGATE with OTG boost notifications, handles
 * fault interrupts, exposes on-demand ADC telemetry, and provides Phase 2B
 * 2:1 direct-charge control hooks for standard USB-PD PPS charging.
 */

#include <linux/bits.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/power/sc8585.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/unaligned.h>

#define SC8585_REG_VBAT_OVP		0x01
#define SC8585_REG_VUSB_OVP		0x03
#define SC8585_REG_VWPC_OVP		0x04
#define SC8585_REG_VBUS_VOUT_OVP	0x05
#define SC8585_REG_IBUS_OCP		0x06
#define SC8585_REG_IBUS_UCP		0x07
#define SC8585_REG_PMID2OUT_OVP		0x08
#define SC8585_REG_PMID2OUT_UVP		0x09
#define SC8585_REG_VBUS_ERR		0x0a
#define SC8585_REG_CHG_CTRL		0x0b
#define SC8585_REG_FSW_CTRL		0x0c
#define SC8585_REG_WDT_CTRL		0x0d
#define SC8585_REG_MODE_CTRL		0x0e
#define SC8585_REG_GATE_STAT		0x0f
#define SC8585_REG_INT_STAT		0x10
#define SC8585_REG_INT_FLAG1		0x11
#define SC8585_REG_INT_FLAG2		0x12
#define SC8585_REG_INT_FLAG3		0x13
#define SC8585_REG_INT_FLAG4		0x14
#define SC8585_REG_ADC_CTRL		0x15
#define SC8585_REG_ADC_FN_DIS		0x16
#define SC8585_REG_ADC_IBUS		0x17
#define SC8585_REG_ADC_TDIE		0x27
#define SC8585_REG_RCP_CTRL		0x40
#define SC8585_REG_TRIM_42		0x42
#define SC8585_REG_VBAT_OVP_ALARM	0x6c
#define SC8585_REG_VBAT_ALARM2		0x6d
#define SC8585_REG_DEVICE_ID		0x6e
#define SC8585_MAX_REGISTER		0x85

#define SC8585_DEVICE_ID_VAL		0x85

#define SC8585_OVP_DIS_BIT		BIT(7)
#define SC8585_VBAT_OVP_MASK		GENMASK(4, 0)
#define SC8585_VUSB_OVP_MASK		GENMASK(3, 0)
#define SC8585_VWPC_OVP_MASK		GENMASK(3, 0)
#define SC8585_VBUS_OVP_MASK		GENMASK(5, 2)
#define SC8585_VOUT_OVP_MASK		GENMASK(1, 0)
#define SC8585_IBUS_OCP_MASK		GENMASK(4, 0)
#define SC8585_PMID2OUT_MASK		GENMASK(2, 0)

#define SC8585_UCP_INIT_MASK		GENMASK(5, 4)
#define SC8585_UCP_INIT_VAL		0x10
#define SC8585_UCP_PROT_CLEAR_MASK	(BIT(7) | BIT(3) | BIT(1))

#define SC8585_CHG_EN_BIT		BIT(7)
#define SC8585_QB_EN_BIT		BIT(6)
#define SC8585_OVPGATE_INIT_MASK	GENMASK(5, 3)
#define SC8585_OVPGATE_INIT_VAL		0x38
#define SC8585_OVPGATE_EN_BIT		BIT(3)

#define SC8585_FSW_MASK			GENMASK(6, 3)
#define SC8585_FSW_MIN_KHZ		180
#define SC8585_FSW_MAX_KHZ		1080
#define SC8585_FSW_STEP_KHZ		60
#define SC8585_FSW_DEFAULT_KHZ		600
#define SC8585_FSW_INIT_LOW_MASK	GENMASK(1, 0)
#define SC8585_FSW_INIT_LOW_VAL		0x03

#define SC8585_WDT_INIT_MASK		GENMASK(5, 3)
#define SC8585_WDT_INIT_VAL		0x28

#define SC8585_REG_RST_BIT		BIT(7)
#define SC8585_MODE_INIT_BIT		BIT(3)
#define SC8585_MODE_MASK		GENMASK(2, 0)

#define SC8585_OVPGATE_STAT_BIT		BIT(7)
#define SC8585_USB_PRESENT_BIT		BIT(0)

#define SC8585_ADC_EN_BIT		BIT(7)
#define SC8585_ADC_INIT_CLEAR_MASK	(BIT(6) | BIT(0))

#define SC8585_TRIM_42_VAL		0x82

#define SC8585_VUSB_OVP_7500_CODE	0x0f
#define SC8585_ADC_NUM_CHANNELS		9
#define SC8585_ADC_BLOCK_LEN		(SC8585_ADC_NUM_CHANNELS * 2)

#define SC8585_ID_RETRY_COUNT		5
#define SC8585_OVPGATE_RETRY_COUNT	5
#define SC8585_CHG_DISABLE_RETRY_COUNT	3
#define SC8585_NLPM_WAKE_MS		400

/* Hardware protection flag bit positions (verified against stock sc8581.ko) */
#define SC8585_VBAT_OVP_FLAG_BIT	BIT(5)
#define SC8585_VUSB_OVP_FLAG_BIT	BIT(5)
#define SC8585_VWPC_OVP_FLAG_BIT	BIT(5)
#define SC8585_IBUS_OCP_FLAG_BIT	BIT(5)
#define SC8585_IBUS_UCP_FLAG_BIT	BIT(0)
#define SC8585_PMID2OUT_OVP_FLAG_BIT	BIT(3)
#define SC8585_PMID2OUT_UVP_FLAG_BIT	BIT(3)
#define SC8585_POR_FLAG_BIT		BIT(7)
#define SC8585_CBOOT_FLAG_BIT		BIT(0)
#define SC8585_TSHUT_FLAG_BIT		BIT(6)
#define SC8585_VBUS_OVP_FLAG_BIT	BIT(1)

struct sc8585 {
	struct device *dev;
	struct i2c_client *client;
	struct regmap *regmap;
	struct gpio_desc *nlpm_gpio;
	struct dentry *debugfs_dir;
	/* Serializes all register sequences, mode changes, OVPGATE, and ADC reads. */
	struct mutex lock;

	enum sc8585_mode mode;
	bool adc_enabled;
	bool charging_allowed;
	bool suspended;
	u32 fault_flags;

	u32 vbat_ovp_mv;
	u32 vbat_ovp_alarm_mv;
	u32 vusb_ovp_mv;
	u32 vwpc_ovp_mv;
	u32 vbus_ovp_mv;
	u32 vout_ovp_mv;
	u32 ibus_ocp_ma;
	u32 pmid2out_ovp_mv;
	u32 pmid2out_uvp_mv;
};

static u8 sc8585_encode_vbat_ovp(u32 mv)
{
	u32 clamped = clamp(mv, 4450U, 5225U);

	return (clamped - 4450U) / 25U;
}

static u8 sc8585_encode_vusb_ovp(u32 mv)
{
	u32 clamped;

	if (mv <= 7500U)
		return SC8585_VUSB_OVP_7500_CODE;

	clamped = clamp(mv, 11000U, 22000U);
	return (clamped - 11000U) / 1000U;
}

static unsigned int sc8585_decode_vusb_ovp_mv(u8 code)
{
	if (code == SC8585_VUSB_OVP_7500_CODE)
		return 7500U;
	return 11000U + code * 1000U;
}

static u8 sc8585_encode_vbus_ovp(enum sc8585_mode mode, u32 mv)
{
	u32 clamped;

	switch (mode) {
	case SC8585_MODE_4_1:
		clamped = clamp(mv, 15000U, 22000U);
		return (clamped - 15000U) / 800U;
	case SC8585_MODE_1_1:
		clamped = clamp(mv, 3750U, 5500U);
		return (clamped - 3750U) / 200U;
	case SC8585_MODE_2_1:
	default:
		clamped = clamp(mv, 7500U, 13300U);
		return (clamped - 7500U) / 400U;
	}
}

static u8 sc8585_encode_vout_ovp(u32 mv)
{
	u32 clamped = clamp(mv, 4800U, 5100U);

	return (clamped - 4800U) / 100U;
}

static u8 sc8585_encode_ibus_ocp(u32 ma)
{
	u32 clamped = clamp(ma, 2100U, 6750U);

	return (clamped - 2100U) / 150U;
}

static u8 sc8585_encode_pmid2out_ovp(u32 mv)
{
	u32 clamped = clamp(mv, 200U, 900U);

	return (clamped - 200U) / 100U;
}

static u8 sc8585_encode_pmid2out_uvp(u32 mv)
{
	u32 clamped = clamp(mv, 50U, 400U);

	return (clamped - 50U) / 50U;
}

static int sc8585_apply_mode_locked(struct sc8585 *cp, enum sc8585_mode mode)
{
	u32 vusb_mv, vbus_mv, ibus_ma, pmid2out_uvp_mv;
	u8 vbat_code, alarm_code, vusb_code, vwpc_code, vbus_code, vout_code;
	u8 ibus_code, p2o_ovp_code, p2o_uvp_code;
	unsigned int val;
	int ret;

	/* Never switch operating mode while the charge pump is switching. */
	ret = regmap_read(cp->regmap, SC8585_REG_CHG_CTRL, &val);
	if (ret)
		return ret;
	if (val & SC8585_CHG_EN_BIT)
		return -EBUSY;

	switch (mode) {
	case SC8585_MODE_4_1:
		vusb_mv = 21000;
		vbus_mv = 21000;
		ibus_ma = 5000;
		pmid2out_uvp_mv = 350;
		break;
	case SC8585_MODE_2_1:
		vusb_mv = cp->vusb_ovp_mv;
		vbus_mv = cp->vbus_ovp_mv;
		ibus_ma = cp->ibus_ocp_ma;
		pmid2out_uvp_mv = cp->pmid2out_uvp_mv;
		break;
	case SC8585_MODE_1_1:
		vusb_mv = 7500;
		vbus_mv = 5500;
		ibus_ma = 5000;
		pmid2out_uvp_mv = 100;
		break;
	default:
		return -EINVAL;
	}

	vbat_code = sc8585_encode_vbat_ovp(cp->vbat_ovp_mv);
	alarm_code = sc8585_encode_vbat_ovp(cp->vbat_ovp_alarm_mv);
	vusb_code = sc8585_encode_vusb_ovp(vusb_mv);
	vwpc_code = sc8585_encode_vusb_ovp(cp->vwpc_ovp_mv);
	vbus_code = sc8585_encode_vbus_ovp(mode, vbus_mv);
	vout_code = sc8585_encode_vout_ovp(cp->vout_ovp_mv);
	ibus_code = sc8585_encode_ibus_ocp(ibus_ma);
	p2o_ovp_code = sc8585_encode_pmid2out_ovp(cp->pmid2out_ovp_mv);
	p2o_uvp_code = sc8585_encode_pmid2out_uvp(pmid2out_uvp_mv);

	ret = regmap_update_bits(cp->regmap, SC8585_REG_MODE_CTRL,
				 SC8585_MODE_MASK, mode);
	if (ret)
		return ret;

	/* Enable hardware protections and program mode-specific thresholds. */
	ret = regmap_update_bits(cp->regmap, SC8585_REG_VBAT_OVP,
				 SC8585_OVP_DIS_BIT | SC8585_VBAT_OVP_MASK,
				 vbat_code);
	if (ret)
		return ret;

	ret = regmap_update_bits(cp->regmap, SC8585_REG_VBAT_OVP_ALARM,
				 SC8585_OVP_DIS_BIT | SC8585_VBAT_OVP_MASK,
				 alarm_code);
	if (ret)
		return ret;

	ret = regmap_clear_bits(cp->regmap, SC8585_REG_VBAT_ALARM2,
				SC8585_OVP_DIS_BIT);
	if (ret)
		return ret;

	ret = regmap_update_bits(cp->regmap, SC8585_REG_VUSB_OVP,
				 SC8585_OVP_DIS_BIT | SC8585_VUSB_OVP_MASK,
				 vusb_code);
	if (ret)
		return ret;

	ret = regmap_update_bits(cp->regmap, SC8585_REG_VWPC_OVP,
				 SC8585_VWPC_OVP_MASK, vwpc_code);
	if (ret)
		return ret;

	ret = regmap_update_bits(cp->regmap, SC8585_REG_VBUS_VOUT_OVP,
				 SC8585_VBUS_OVP_MASK | SC8585_VOUT_OVP_MASK,
				 (vbus_code << 2) | vout_code);
	if (ret)
		return ret;

	ret = regmap_update_bits(cp->regmap, SC8585_REG_IBUS_OCP,
				 SC8585_OVP_DIS_BIT | SC8585_IBUS_OCP_MASK,
				 ibus_code);
	if (ret)
		return ret;

	ret = regmap_clear_bits(cp->regmap, SC8585_REG_IBUS_UCP,
				SC8585_UCP_PROT_CLEAR_MASK);
	if (ret)
		return ret;

	ret = regmap_update_bits(cp->regmap, SC8585_REG_PMID2OUT_OVP,
				 SC8585_OVP_DIS_BIT | SC8585_PMID2OUT_MASK,
				 p2o_ovp_code);
	if (ret)
		return ret;

	ret = regmap_update_bits(cp->regmap, SC8585_REG_PMID2OUT_UVP,
				 SC8585_OVP_DIS_BIT | SC8585_PMID2OUT_MASK,
				 p2o_uvp_code);
	if (ret)
		return ret;

	cp->mode = mode;
	return 0;
}

static int sc8585_init_device_locked(struct sc8585 *cp)
{
	u8 fsw_code = (SC8585_FSW_DEFAULT_KHZ - SC8585_FSW_MIN_KHZ) /
		      SC8585_FSW_STEP_KHZ;
	unsigned int val;
	int ret;

	/* Guarantee charge pump switching stays OFF in Phase 2A. */
	ret = regmap_clear_bits(cp->regmap, SC8585_REG_CHG_CTRL,
				SC8585_CHG_EN_BIT);
	if (ret)
		return ret;

	/* Match stock SC8585 init sequence (vendor == 4). */
	ret = regmap_update_bits(cp->regmap, SC8585_REG_MODE_CTRL,
				 SC8585_REG_RST_BIT | SC8585_MODE_INIT_BIT,
				 SC8585_MODE_INIT_BIT);
	if (ret)
		return ret;

	ret = regmap_update_bits(cp->regmap, SC8585_REG_CHG_CTRL,
				 SC8585_CHG_EN_BIT | SC8585_OVPGATE_INIT_MASK,
				 SC8585_OVPGATE_INIT_VAL);
	if (ret)
		return ret;

	ret = regmap_update_bits(cp->regmap, SC8585_REG_WDT_CTRL,
				 SC8585_WDT_INIT_MASK, SC8585_WDT_INIT_VAL);
	if (ret)
		return ret;

	ret = regmap_update_bits(cp->regmap, SC8585_REG_IBUS_UCP,
				 SC8585_UCP_INIT_MASK, SC8585_UCP_INIT_VAL);
	if (ret)
		return ret;

	ret = regmap_update_bits(cp->regmap, SC8585_REG_FSW_CTRL,
				 SC8585_FSW_MASK | SC8585_FSW_INIT_LOW_MASK,
				 (fsw_code << 3) | SC8585_FSW_INIT_LOW_VAL);
	if (ret)
		return ret;

	/* Configure ADC channels ready, but keep ADC_EN off while idle. */
	ret = regmap_clear_bits(cp->regmap, SC8585_REG_ADC_CTRL,
				SC8585_ADC_EN_BIT | SC8585_ADC_INIT_CLEAR_MASK);
	if (ret)
		return ret;
	cp->adc_enabled = false;

	ret = regmap_write(cp->regmap, SC8585_REG_ADC_FN_DIS, 0x00);
	if (ret)
		return ret;

	/* SC8585-specific silicon trim applied by stock sc8581.ko. */
	ret = regmap_write(cp->regmap, SC8585_REG_TRIM_42, SC8585_TRIM_42_VAL);
	if (ret)
		return ret;

	/*
	 * Program stock 2:1-ready OVP limits (14 V VUSB_OVP, 12 V VBUS_OVP,
	 * 4.7 V VBAT_OVP) so 9 V USB-PD buck charging never trips OVPGATE.
	 */
	ret = sc8585_apply_mode_locked(cp, SC8585_MODE_2_1);
	if (ret)
		return ret;

	/* Verify VUSB_OVP and CHG_EN readback before exposing the device. */
	ret = regmap_read(cp->regmap, SC8585_REG_VUSB_OVP, &val);
	if (ret)
		return ret;
	if ((val & SC8585_OVP_DIS_BIT) ||
	    (val & SC8585_VUSB_OVP_MASK) != sc8585_encode_vusb_ovp(cp->vusb_ovp_mv)) {
		dev_err(cp->dev, "VUSB_OVP verify mismatch: reg 0x03 = 0x%02x\n", val);
		return -EIO;
	}

	ret = regmap_read(cp->regmap, SC8585_REG_CHG_CTRL, &val);
	if (ret)
		return ret;
	if (val & SC8585_CHG_EN_BIT) {
		dev_err(cp->dev, "CHG_EN stuck high after init: reg 0x0b = 0x%02x\n", val);
		return -EIO;
	}

	return 0;
}

static void sc8585_put_device(void *dev)
{
	put_device(dev);
}

static void sc8585_clear_clientdata(void *client)
{
	i2c_set_clientdata(client, NULL);
}

/**
 * sc8585_get() - acquire an SC8585 charge pump by fwnode
 * @consumer: consumer device, which unbinds before the pump does
 * @fwnode: firmware node of the SC8585 I2C device
 *
 * Return: pump handle, or ERR_PTR(-EPROBE_DEFER) until bound.
 */
struct sc8585 *sc8585_get(struct device *consumer, struct fwnode_handle *fwnode)
{
	struct i2c_client *client;
	struct sc8585 *cp;
	int ret;

	client = i2c_find_device_by_fwnode(fwnode);
	if (!client)
		return ERR_PTR(-EPROBE_DEFER);

	ret = devm_add_action_or_reset(consumer, sc8585_put_device, &client->dev);
	if (ret)
		return ERR_PTR(ret);

	if (!device_link_add(consumer, &client->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		return ERR_PTR(-EINVAL);

	/* Set only after sc8585_probe() finishes initialization. */
	cp = i2c_get_clientdata(client);
	return cp ?: ERR_PTR(-EPROBE_DEFER);
}
EXPORT_SYMBOL_GPL(sc8585_get);

/**
 * sc8585_get_by_fwnode() - resolve an SC8585 phandle property on @consumer
 * @consumer: consumer device whose fwnode holds @prop
 * @prop: DT property name (e.g. "xiaomi,charge-pump")
 *
 * Return: pump handle, NULL if @prop is absent, or ERR_PTR() on error/defer.
 */
struct sc8585 *sc8585_get_by_fwnode(struct device *consumer, const char *prop)
{
	struct fwnode_handle *fwnode;
	struct sc8585 *cp;

	fwnode = fwnode_find_reference(dev_fwnode(consumer), prop, 0);
	if (IS_ERR(fwnode)) {
		if (PTR_ERR(fwnode) == -ENOENT)
			return NULL;
		return ERR_CAST(fwnode);
	}

	cp = sc8585_get(consumer, fwnode);
	fwnode_handle_put(fwnode);
	return cp;
}
EXPORT_SYMBOL_GPL(sc8585_get_by_fwnode);

/**
 * sc8585_set_ovpgate() - enable or disable the USB VBUS OVPGATE FET
 * @cp: SC8585 handle
 * @enable: true for normal USB VBUS path, false during OTG 5 V boost
 *
 * Matches stock sc8581_enable_ovpgate() with readback verification of reg 0x0b
 * bit 3. Return: 0 on success, negative errno on I2C or verification failure.
 */
int sc8585_set_ovpgate(struct sc8585 *cp, bool enable)
{
	unsigned int want = enable ? SC8585_OVPGATE_EN_BIT : 0;
	unsigned int ctrl = 0, stat = 0;
	int i, ret;

	if (!cp)
		return -EINVAL;

	mutex_lock(&cp->lock);
	if (cp->suspended) {
		ret = -EBUSY;
		goto out_unlock;
	}
	for (i = 0; i < SC8585_OVPGATE_RETRY_COUNT; i++) {
		ret = regmap_update_bits(cp->regmap, SC8585_REG_CHG_CTRL,
					 SC8585_OVPGATE_EN_BIT, want);
		if (ret)
			goto out_unlock;

		ret = regmap_read(cp->regmap, SC8585_REG_CHG_CTRL, &ctrl);
		if (ret)
			goto out_unlock;

		if ((ctrl & SC8585_OVPGATE_EN_BIT) == want)
			break;

		usleep_range(10000, 10100);
	}

	if ((ctrl & SC8585_OVPGATE_EN_BIT) != want) {
		dev_err(cp->dev, "failed to set OVPGATE=%d (reg 0x0b=0x%02x)\n",
			enable, ctrl);
		ret = -EIO;
		goto out_unlock;
	}

	if (!regmap_read(cp->regmap, SC8585_REG_GATE_STAT, &stat))
		dev_dbg(cp->dev, "OVPGATE set=%d stat=%d (0x0b=0x%02x 0x0f=0x%02x)\n",
			enable, !!(stat & SC8585_OVPGATE_STAT_BIT), ctrl, stat);
	ret = 0;

out_unlock:
	mutex_unlock(&cp->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(sc8585_set_ovpgate);

/**
 * sc8585_get_ovpgate() - read live OVPGATE status from reg 0x0f bit 7
 * @cp: SC8585 handle
 * @enabled: filled with true when OVPGATE is conducting
 */
int sc8585_get_ovpgate(struct sc8585 *cp, bool *enabled)
{
	unsigned int val;
	int ret;

	if (!cp || !enabled)
		return -EINVAL;

	mutex_lock(&cp->lock);
	if (cp->suspended) {
		mutex_unlock(&cp->lock);
		return -EBUSY;
	}
	ret = regmap_read(cp->regmap, SC8585_REG_GATE_STAT, &val);
	mutex_unlock(&cp->lock);
	if (ret)
		return ret;

	*enabled = !!(val & SC8585_OVPGATE_STAT_BIT);
	return 0;
}
EXPORT_SYMBOL_GPL(sc8585_get_ovpgate);

/**
 * sc8585_get_vusb_ovp_mv() - read currently active VUSB_OVP threshold in mV
 * @cp: SC8585 handle
 * @mv: filled with the hardware VUSB_OVP threshold in millivolts
 *
 * Returns -EIO if hardware VUSB_OVP protection is unexpectedly disabled.
 */
int sc8585_get_vusb_ovp_mv(struct sc8585 *cp, unsigned int *mv)
{
	unsigned int val;
	int ret;

	if (!cp || !mv)
		return -EINVAL;

	mutex_lock(&cp->lock);
	if (cp->suspended) {
		mutex_unlock(&cp->lock);
		return -EBUSY;
	}
	ret = regmap_read(cp->regmap, SC8585_REG_VUSB_OVP, &val);
	mutex_unlock(&cp->lock);
	if (ret)
		return ret;

	if (val & SC8585_OVP_DIS_BIT)
		return -EIO;

	*mv = sc8585_decode_vusb_ovp_mv(val & SC8585_VUSB_OVP_MASK);
	return 0;
}
EXPORT_SYMBOL_GPL(sc8585_get_vusb_ovp_mv);

/**
 * sc8585_set_mode() - configure pump ratio and mode-matched OVP/OCP limits
 * @cp: SC8585 handle
 * @mode: target mode (4:1, 2:1, or 1:1); pump must not be switching
 *
 * Phase 2B hook; leaves CHG_EN = 0.
 */
int sc8585_set_mode(struct sc8585 *cp, enum sc8585_mode mode)
{
	int ret;

	if (!cp)
		return -EINVAL;

	mutex_lock(&cp->lock);
	if (cp->suspended) {
		mutex_unlock(&cp->lock);
		return -EBUSY;
	}
	ret = sc8585_apply_mode_locked(cp, mode);
	mutex_unlock(&cp->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(sc8585_set_mode);

/**
 * sc8585_set_adc_enable() - enable or disable continuous SC8585 ADC sampling
 * @cp: SC8585 handle
 * @enable: true to enable continuous ADC, false to power down ADC
 */
int sc8585_set_adc_enable(struct sc8585 *cp, bool enable)
{
	int ret;

	if (!cp)
		return -EINVAL;

	mutex_lock(&cp->lock);
	if (cp->suspended) {
		mutex_unlock(&cp->lock);
		return -EBUSY;
	}
	ret = regmap_update_bits(cp->regmap, SC8585_REG_ADC_CTRL,
				 SC8585_ADC_EN_BIT,
				 enable ? SC8585_ADC_EN_BIT : 0);
	if (!ret)
		cp->adc_enabled = enable;
	mutex_unlock(&cp->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(sc8585_set_adc_enable);

/**
 * sc8585_set_charging() - enable or disable SC8585 charge pump switching
 * @cp: SC8585 handle
 * @enable: true to assert CHG_EN (requires VUSB_OVP enabled and OVPGATE on),
 *          false to force CHG_EN low with readback verification
 */
int sc8585_set_charging(struct sc8585 *cp, bool enable)
{
	unsigned int val = 0, gate = 0;
	int i, ret;

	if (!cp)
		return -EINVAL;

	mutex_lock(&cp->lock);
	if (cp->suspended) {
		ret = -EBUSY;
		goto out_unlock;
	}

	if (enable) {
		ret = regmap_read(cp->regmap, SC8585_REG_VUSB_OVP, &val);
		if (ret)
			goto out_unlock;
		if (val & SC8585_OVP_DIS_BIT) {
			dev_err(cp->dev, "refusing CHG_EN: VUSB_OVP disabled (0x%02x)\n",
				val);
			ret = -EIO;
			goto out_unlock;
		}

		ret = regmap_read(cp->regmap, SC8585_REG_GATE_STAT, &gate);
		if (ret)
			goto out_unlock;
		if (!(gate & SC8585_OVPGATE_STAT_BIT)) {
			dev_err(cp->dev, "refusing CHG_EN: OVPGATE not conducting (0x%02x)\n",
				gate);
			ret = -EIO;
			goto out_unlock;
		}

		cp->fault_flags = 0;
		cp->charging_allowed = true;
		ret = regmap_set_bits(cp->regmap, SC8585_REG_CHG_CTRL,
				      SC8585_CHG_EN_BIT);
		if (ret)
			cp->charging_allowed = false;
		goto out_unlock;
	}

	cp->charging_allowed = false;
	for (i = 0; i < SC8585_CHG_DISABLE_RETRY_COUNT; i++) {
		ret = regmap_clear_bits(cp->regmap, SC8585_REG_CHG_CTRL,
					SC8585_CHG_EN_BIT);
		if (ret)
			goto out_unlock;

		ret = regmap_read(cp->regmap, SC8585_REG_CHG_CTRL, &val);
		if (ret)
			goto out_unlock;

		if (!(val & SC8585_CHG_EN_BIT)) {
			ret = 0;
			goto out_unlock;
		}
		usleep_range(5000, 5500);
	}

	dev_err(cp->dev, "CHG_EN stuck high after disable (reg 0x0b=0x%02x)\n", val);
	ret = -EIO;

out_unlock:
	mutex_unlock(&cp->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(sc8585_set_charging);

/**
 * sc8585_get_charging() - read live CHG_EN status from reg 0x0b bit 7
 * @cp: SC8585 handle
 * @enabled: filled with true when charge pump switching is active
 */
int sc8585_get_charging(struct sc8585 *cp, bool *enabled)
{
	unsigned int val;
	int ret;

	if (!cp || !enabled)
		return -EINVAL;

	mutex_lock(&cp->lock);
	if (cp->suspended) {
		mutex_unlock(&cp->lock);
		return -EBUSY;
	}
	ret = regmap_read(cp->regmap, SC8585_REG_CHG_CTRL, &val);
	mutex_unlock(&cp->lock);
	if (ret)
		return ret;

	*enabled = !!(val & SC8585_CHG_EN_BIT);
	return 0;
}
EXPORT_SYMBOL_GPL(sc8585_get_charging);

/**
 * sc8585_set_busucp() - enable or disable IBUS under-current protection
 * @cp: SC8585 handle
 * @enable: false during initial PPS soft-start, true once path opens
 */
int sc8585_set_busucp(struct sc8585 *cp, bool enable)
{
	int ret;

	if (!cp)
		return -EINVAL;

	mutex_lock(&cp->lock);
	if (cp->suspended) {
		mutex_unlock(&cp->lock);
		return -EBUSY;
	}
	ret = regmap_update_bits(cp->regmap, SC8585_REG_IBUS_UCP,
				 SC8585_UCP_PROT_CLEAR_MASK,
				 enable ? 0 : SC8585_UCP_PROT_CLEAR_MASK);
	mutex_unlock(&cp->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(sc8585_set_busucp);

/**
 * sc8585_set_fsw() - program SC8585 switching frequency (180..1080 kHz)
 * @cp: SC8585 handle
 * @khz: target switching frequency in kHz (0 restores 600 kHz default)
 */
int sc8585_set_fsw(struct sc8585 *cp, unsigned int khz)
{
	unsigned int clamped;
	u8 code;
	int ret;

	if (!cp)
		return -EINVAL;

	clamped = khz ? clamp(khz, (unsigned int)SC8585_FSW_MIN_KHZ,
			      (unsigned int)SC8585_FSW_MAX_KHZ) :
			SC8585_FSW_DEFAULT_KHZ;
	code = (clamped - SC8585_FSW_MIN_KHZ) / SC8585_FSW_STEP_KHZ;

	mutex_lock(&cp->lock);
	if (cp->suspended) {
		mutex_unlock(&cp->lock);
		return -EBUSY;
	}
	ret = regmap_update_bits(cp->regmap, SC8585_REG_FSW_CTRL,
				 SC8585_FSW_MASK, code << 3);
	mutex_unlock(&cp->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(sc8585_set_fsw);

/**
 * sc8585_get_and_clear_faults() - return and clear latched IRQ fault bitmask
 * @cp: SC8585 handle
 */
u32 sc8585_get_and_clear_faults(struct sc8585 *cp)
{
	u32 faults;

	if (!cp)
		return 0;

	mutex_lock(&cp->lock);
	faults = cp->fault_flags;
	cp->fault_flags = 0;
	mutex_unlock(&cp->lock);
	return faults;
}
EXPORT_SYMBOL_GPL(sc8585_get_and_clear_faults);

/**
 * sc8585_kick_wdt() - service the SC8585 watchdog timer (Phase 2B hook)
 * @cp: SC8585 handle
 */
int sc8585_kick_wdt(struct sc8585 *cp)
{
	unsigned int val;
	int ret;

	if (!cp)
		return -EINVAL;

	mutex_lock(&cp->lock);
	if (cp->suspended) {
		mutex_unlock(&cp->lock);
		return -EBUSY;
	}
	ret = regmap_read(cp->regmap, SC8585_REG_WDT_CTRL, &val);
	mutex_unlock(&cp->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(sc8585_kick_wdt);

static int sc8585_read_telemetry_locked(struct sc8585 *cp,
					struct sc8585_sample *sample)
{
	u8 raw[SC8585_ADC_BLOCK_LEN];
	u16 raw_ibus, raw_vbus, raw_vusb, raw_vwpc, raw_vout, raw_vbat;
	u16 raw_ibat, raw_tdie;
	bool temporary_adc = false;
	unsigned int ctrl, stat;
	int ret;

	if (!cp->adc_enabled) {
		ret = regmap_set_bits(cp->regmap, SC8585_REG_ADC_CTRL,
				      SC8585_ADC_EN_BIT);
		if (ret)
			return ret;
		temporary_adc = true;
		/* Wait for one full conversion cycle across all channels. */
		usleep_range(15000, 20000);
	}

	ret = regmap_bulk_read(cp->regmap, SC8585_REG_ADC_IBUS,
			       raw, sizeof(raw));

	if (temporary_adc) {
		int off_ret = regmap_clear_bits(cp->regmap, SC8585_REG_ADC_CTRL,
						SC8585_ADC_EN_BIT);
		if (!ret)
			ret = off_ret;
	}
	if (ret)
		return ret;

	ret = regmap_read(cp->regmap, SC8585_REG_CHG_CTRL, &ctrl);
	if (ret)
		return ret;

	ret = regmap_read(cp->regmap, SC8585_REG_GATE_STAT, &stat);
	if (ret)
		return ret;

	sample->charging = !!(ctrl & SC8585_CHG_EN_BIT);
	sample->ovpgate_on = !!(stat & SC8585_OVPGATE_STAT_BIT);

	/*
	 * SC8585 (vendor == 4) big-endian 16-bit ADC channel scaling.
	 * Unpopulated channels (notably IBAT on SC8585) or disabled-ADC reads
	 * return 0xffff; report 0 cleanly instead of overflowing into garbage.
	 */
	raw_ibus = get_unaligned_be16(&raw[0]);
	raw_vbus = get_unaligned_be16(&raw[2]);
	raw_vusb = get_unaligned_be16(&raw[4]);
	raw_vwpc = get_unaligned_be16(&raw[6]);
	raw_vout = get_unaligned_be16(&raw[8]);
	raw_vbat = get_unaligned_be16(&raw[10]);
	raw_ibat = get_unaligned_be16(&raw[12]);
	raw_tdie = get_unaligned_be16(&raw[16]);

	sample->ibus_ua = raw_ibus == 0xffff ? 0 : raw_ibus * 1875;
	sample->vbus_uv = raw_vbus == 0xffff ? 0 : raw_vbus * 6250;
	sample->vusb_uv = raw_vusb == 0xffff ? 0 : raw_vusb * 6250;
	sample->vwpc_uv = raw_vwpc == 0xffff ? 0 : raw_vwpc * 6250;
	sample->vout_uv = raw_vout == 0xffff ? 0 : raw_vout * 1250;
	sample->vbat_uv = raw_vbat == 0xffff ? 0 : raw_vbat * 1250;

	if (!sample->charging || raw_ibat == 0xffff) {
		sample->ibat_ua = 0;
		sample->ibat_valid = false;
	} else {
		sample->ibat_ua = raw_ibat * 3125;
		sample->ibat_valid = true;
	}

	/* Channel 7 (raw[14..15]) is TS/NTC percentage; channel 8 is TDIE (0.5 C/LSB). */
	if (raw_tdie == 0xffff)
		sample->tdie_decidegc = 0;
	else
		sample->tdie_decidegc = ((((raw[16] & 0x01) << 8) | raw[17])) * 5;

	return 0;
}

/**
 * sc8585_read_telemetry() - read a snapshot of SC8585 voltages, currents, and TDIE
 * @cp: SC8585 handle
 * @sample: output telemetry snapshot
 *
 * Lazily enables the ADC for a single conversion when idle to avoid waking
 * shared I2C5 or burning standby power in Phase 2A.
 */
int sc8585_read_telemetry(struct sc8585 *cp, struct sc8585_sample *sample)
{
	int ret;

	if (!cp || !sample)
		return -EINVAL;

	mutex_lock(&cp->lock);
	if (cp->suspended) {
		mutex_unlock(&cp->lock);
		return -EBUSY;
	}
	ret = sc8585_read_telemetry_locked(cp, sample);
	mutex_unlock(&cp->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(sc8585_read_telemetry);

static irqreturn_t sc8585_irq_handler(int irq, void *data)
{
	struct sc8585 *cp = data;
	u8 blk0[16] = {};
	u8 blk1[5] = {};
	u8 vbus_err, ctrl, gate, int_stat;
	u32 faults = 0;
	bool unexpected_chg = false;
	bool hard_trip = false;
	int ret;

	mutex_lock(&cp->lock);
	if (cp->suspended) {
		mutex_unlock(&cp->lock);
		return IRQ_HANDLED;
	}

	ret = regmap_bulk_read(cp->regmap, 0x00, blk0, sizeof(blk0));
	if (!ret)
		ret = regmap_bulk_read(cp->regmap, SC8585_REG_INT_STAT,
				       blk1, sizeof(blk1));
	if (ret) {
		mutex_unlock(&cp->lock);
		dev_warn_ratelimited(cp->dev, "IRQ status read failed: %d\n", ret);
		return IRQ_HANDLED;
	}

	vbus_err = blk0[SC8585_REG_VBUS_ERR];
	ctrl = blk0[SC8585_REG_CHG_CTRL];
	gate = blk0[SC8585_REG_GATE_STAT];
	int_stat = blk1[0];

	if (blk0[SC8585_REG_VBAT_OVP] & SC8585_VBAT_OVP_FLAG_BIT)
		faults |= SC8585_FAULT_VBAT_OVP;
	if (blk0[SC8585_REG_VUSB_OVP] & SC8585_VUSB_OVP_FLAG_BIT)
		faults |= SC8585_FAULT_VUSB_OVP;
	if (blk0[SC8585_REG_VWPC_OVP] & SC8585_VWPC_OVP_FLAG_BIT)
		faults |= SC8585_FAULT_VWPC_OVP;
	if (blk0[SC8585_REG_IBUS_OCP] & SC8585_IBUS_OCP_FLAG_BIT)
		faults |= SC8585_FAULT_IBUS_OCP;
	if (blk0[SC8585_REG_IBUS_UCP] & SC8585_IBUS_UCP_FLAG_BIT)
		faults |= SC8585_FAULT_IBUS_UCP;
	if (blk0[SC8585_REG_PMID2OUT_OVP] & SC8585_PMID2OUT_OVP_FLAG_BIT)
		faults |= SC8585_FAULT_PMID2OUT_OVP;
	if (blk0[SC8585_REG_PMID2OUT_UVP] & SC8585_PMID2OUT_UVP_FLAG_BIT)
		faults |= SC8585_FAULT_PMID2OUT_UVP;
	if (vbus_err & SC8585_POR_FLAG_BIT)
		faults |= SC8585_FAULT_POR;
	if (vbus_err & SC8585_CBOOT_FLAG_BIT)
		faults |= SC8585_FAULT_CBOOT;
	if (blk1[3] & SC8585_TSHUT_FLAG_BIT)
		faults |= SC8585_FAULT_TSHUT;
	if (blk1[3] & SC8585_VBUS_OVP_FLAG_BIT)
		faults |= SC8585_FAULT_VBUS_OVP;

	if (!cp->charging_allowed && (ctrl & SC8585_CHG_EN_BIT)) {
		unexpected_chg = true;
		regmap_clear_bits(cp->regmap, SC8585_REG_CHG_CTRL,
				  SC8585_CHG_EN_BIT);
	} else if (cp->charging_allowed &&
		   (faults & (SC8585_FAULT_HARD_MASK | SC8585_FAULT_IBUS_UCP))) {
		cp->fault_flags |= faults;
		if (faults & SC8585_FAULT_HARD_MASK) {
			hard_trip = true;
			cp->charging_allowed = false;
			regmap_clear_bits(cp->regmap, SC8585_REG_CHG_CTRL,
					  SC8585_CHG_EN_BIT);
		}
	} else if (faults & SC8585_FAULT_HARD_MASK) {
		cp->fault_flags |= faults;
	}
	mutex_unlock(&cp->lock);

	if (unexpected_chg)
		dev_warn(cp->dev, "unexpected CHG_EN high in IRQ, clearing\n");

	if (hard_trip)
		dev_err_ratelimited(cp->dev,
				    "SC8585 hard fault 0x%x, disabled CHG_EN (err=0x%02x flags=%02x %02x %02x %02x)\n",
				    faults, vbus_err,
				    blk1[1], blk1[2], blk1[3], blk1[4]);
	else if (faults || blk1[1] || blk1[2] || blk1[3] || blk1[4])
		dev_info_ratelimited(cp->dev,
				     "irq: usb=%d ovpgate=%d err=0x%02x ctrl=0x%02x faults=0x%x flags=%02x %02x %02x %02x\n",
				     !!(int_stat & SC8585_USB_PRESENT_BIT),
				     !!(gate & SC8585_OVPGATE_STAT_BIT),
				     vbus_err, ctrl, faults,
				     blk1[1], blk1[2], blk1[3], blk1[4]);
	else
		dev_dbg(cp->dev, "irq: usb=%d ovpgate=%d err=0x%02x ctrl=0x%02x\n",
			!!(int_stat & SC8585_USB_PRESENT_BIT),
			!!(gate & SC8585_OVPGATE_STAT_BIT),
			vbus_err, ctrl);

	return IRQ_HANDLED;
}

static int sc8585_debugfs_status_show(struct seq_file *s, void *unused)
{
	struct sc8585 *cp = s->private;
	struct sc8585_sample sample = {};
	unsigned int val;
	int reg, ret;

	mutex_lock(&cp->lock);

	seq_printf(s, "mode: %u (0=4:1, 1=2:1, 2=1:1)\n", cp->mode);
	seq_printf(s, "suspended: %d charging_allowed: %d fault_flags: 0x%x\n",
		   cp->suspended, cp->charging_allowed, cp->fault_flags);
	if (cp->suspended) {
		mutex_unlock(&cp->lock);
		return 0;
	}
	seq_printf(s, "configured_limits_mv_ma: vbat_ovp=%u vbat_alarm=%u vusb_ovp=%u vbus_ovp=%u vout_ovp=%u ibus_ocp=%u\n",
		   cp->vbat_ovp_mv, cp->vbat_ovp_alarm_mv, cp->vusb_ovp_mv,
		   cp->vbus_ovp_mv, cp->vout_ovp_mv, cp->ibus_ocp_ma);

	ret = sc8585_read_telemetry_locked(cp, &sample);
	if (ret) {
		seq_printf(s, "telemetry_error: %d\n", ret);
	} else {
		seq_printf(s, "ovpgate_on: %d\n", sample.ovpgate_on);
		seq_printf(s, "chg_en: %d\n", sample.charging);
		seq_printf(s, "vusb_uv: %d\n", sample.vusb_uv);
		seq_printf(s, "vbus_uv: %d\n", sample.vbus_uv);
		seq_printf(s, "vwpc_uv: %d\n", sample.vwpc_uv);
		seq_printf(s, "vout_uv: %d\n", sample.vout_uv);
		seq_printf(s, "vbat_uv: %d\n", sample.vbat_uv);
		seq_printf(s, "ibus_ua: %d\n", sample.ibus_ua);
		seq_printf(s, "ibat_ua: %d (%s)\n", sample.ibat_ua,
			   sample.ibat_valid ? "valid" : "n/a");
		seq_printf(s, "tdie_decidegc: %d\n", sample.tdie_decidegc);
	}

	seq_puts(s, "regs 0x00..0x16:\n");
	for (reg = 0x00; reg <= 0x16; reg++) {
		if (!regmap_read(cp->regmap, reg, &val))
			seq_printf(s, "  0x%02x: 0x%02x\n", reg, val);
		else
			seq_printf(s, "  0x%02x: <err>\n", reg);
	}

	seq_puts(s, "regs 0x40..0x42, 0x6c..0x6e:\n");
	for (reg = 0x40; reg <= 0x42; reg++) {
		if (!regmap_read(cp->regmap, reg, &val))
			seq_printf(s, "  0x%02x: 0x%02x\n", reg, val);
	}
	for (reg = 0x6c; reg <= 0x6e; reg++) {
		if (!regmap_read(cp->regmap, reg, &val))
			seq_printf(s, "  0x%02x: 0x%02x\n", reg, val);
	}

	mutex_unlock(&cp->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sc8585_debugfs_status);

static void sc8585_debugfs_remove(void *dir)
{
	debugfs_remove_recursive(dir);
}

static void sc8585_cleanup(void *data)
{
	struct sc8585 *cp = data;

	mutex_lock(&cp->lock);
	cp->charging_allowed = false;
	regmap_clear_bits(cp->regmap, SC8585_REG_CHG_CTRL, SC8585_CHG_EN_BIT);
	regmap_clear_bits(cp->regmap, SC8585_REG_ADC_CTRL, SC8585_ADC_EN_BIT);
	cp->adc_enabled = false;
	mutex_unlock(&cp->lock);
}

static void sc8585_parse_dt(struct sc8585 *cp)
{
	struct device *dev = cp->dev;
	u32 val;

	cp->vbat_ovp_mv = 4700;
	cp->vbat_ovp_alarm_mv = 4650;
	cp->vusb_ovp_mv = 14000;
	cp->vwpc_ovp_mv = 21000;
	cp->vbus_ovp_mv = 12000;
	cp->vout_ovp_mv = 5000;
	cp->ibus_ocp_ma = 5500;
	cp->pmid2out_ovp_mv = 600;
	cp->pmid2out_uvp_mv = 350;

	if (!device_property_read_u32(dev, "southchip,vbat-ovp-microvolt", &val))
		cp->vbat_ovp_mv = val / 1000;
	if (!device_property_read_u32(dev, "southchip,vbat-ovp-alarm-microvolt", &val))
		cp->vbat_ovp_alarm_mv = val / 1000;
	if (!device_property_read_u32(dev, "southchip,vusb-ovp-microvolt", &val))
		cp->vusb_ovp_mv = val / 1000;
	if (!device_property_read_u32(dev, "southchip,vwpc-ovp-microvolt", &val))
		cp->vwpc_ovp_mv = val / 1000;
	if (!device_property_read_u32(dev, "southchip,vbus-ovp-microvolt", &val))
		cp->vbus_ovp_mv = val / 1000;
	if (!device_property_read_u32(dev, "southchip,vout-ovp-microvolt", &val))
		cp->vout_ovp_mv = val / 1000;
	if (!device_property_read_u32(dev, "southchip,ibus-ocp-microamp", &val))
		cp->ibus_ocp_ma = val / 1000;
	if (!device_property_read_u32(dev, "southchip,pmid2out-ovp-microvolt", &val))
		cp->pmid2out_ovp_mv = val / 1000;
	if (!device_property_read_u32(dev, "southchip,pmid2out-uvp-microvolt", &val))
		cp->pmid2out_uvp_mv = val / 1000;
}

static int sc8585_probe(struct i2c_client *client)
{
	static const struct regmap_config regmap_config = {
		.reg_bits = 8,
		.val_bits = 8,
		.max_register = SC8585_MAX_REGISTER,
	};
	struct device *dev = &client->dev;
	struct sc8585 *cp;
	unsigned int id = 0, gate = 0;
	int i, ret;

	cp = devm_kzalloc(dev, sizeof(*cp), GFP_KERNEL);
	if (!cp)
		return -ENOMEM;

	cp->dev = dev;
	cp->client = client;
	ret = devm_mutex_init(dev, &cp->lock);
	if (ret)
		return ret;

	sc8585_parse_dt(cp);

	/* Wake SC8585 from Low-Power Mode before the first I2C access. */
	cp->nlpm_gpio = devm_gpiod_get_optional(dev, "nlpm", GPIOD_OUT_HIGH);
	if (IS_ERR(cp->nlpm_gpio))
		return dev_err_probe(dev, PTR_ERR(cp->nlpm_gpio),
				     "failed to acquire nlpm GPIO\n");
	if (cp->nlpm_gpio) {
		gpiod_set_value_cansleep(cp->nlpm_gpio, 1);
		msleep(SC8585_NLPM_WAKE_MS);
	}

	cp->regmap = devm_regmap_init_i2c(client, &regmap_config);
	if (IS_ERR(cp->regmap))
		return dev_err_probe(dev, PTR_ERR(cp->regmap),
				     "failed to initialize regmap\n");

	for (i = 0; i < SC8585_ID_RETRY_COUNT; i++) {
		ret = regmap_read(cp->regmap, SC8585_REG_DEVICE_ID, &id);
		if (!ret && id == SC8585_DEVICE_ID_VAL)
			break;
		msleep(20);
	}
	if (ret)
		return dev_err_probe(dev, ret, "failed to read SC8585 device ID\n");
	if (id != SC8585_DEVICE_ID_VAL)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected SC8585 device ID 0x%02x (expected 0x%02x)\n",
				     id, SC8585_DEVICE_ID_VAL);

	mutex_lock(&cp->lock);
	ret = sc8585_init_device_locked(cp);
	if (!ret)
		regmap_read(cp->regmap, SC8585_REG_GATE_STAT, &gate);
	mutex_unlock(&cp->lock);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize SC8585\n");

	ret = devm_add_action_or_reset(dev, sc8585_cleanup, cp);
	if (ret)
		return ret;

	if (client->irq > 0) {
		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						sc8585_irq_handler,
						IRQF_ONESHOT,
						dev_name(dev), cp);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request IRQ\n");
	}

	cp->debugfs_dir = debugfs_create_dir("sc8585", NULL);
	if (!IS_ERR_OR_NULL(cp->debugfs_dir)) {
		debugfs_create_file("status", 0444, cp->debugfs_dir, cp,
				    &sc8585_debugfs_status_fops);
		ret = devm_add_action_or_reset(dev, sc8585_debugfs_remove,
					       cp->debugfs_dir);
		if (ret)
			return ret;
	}

	/* Publish clientdata last so consumers never observe an uninitialized pump. */
	i2c_set_clientdata(client, cp);
	ret = devm_add_action_or_reset(dev, sc8585_clear_clientdata, client);
	if (ret)
		return ret;

	dev_info(dev, "SC8585 (id=0x%02x) ready: mode=2:1 CHG_EN=0 VUSB_OVP=%u mV VBUS_OVP=%u mV VBAT_OVP=%u mV OVPGATE=%d\n",
		 id, cp->vusb_ovp_mv, cp->vbus_ovp_mv, cp->vbat_ovp_mv,
		 !!(gate & SC8585_OVPGATE_STAT_BIT));

	return 0;
}

static void sc8585_shutdown(struct i2c_client *client)
{
	struct sc8585 *cp = i2c_get_clientdata(client);

	if (cp)
		sc8585_cleanup(cp);
}

static int sc8585_suspend(struct device *dev)
{
	struct sc8585 *cp = dev_get_drvdata(dev);

	if (!cp)
		return 0;

	/* Mask and drain threaded IRQ before taking lock or suspending I2C. */
	if (cp->client->irq > 0)
		disable_irq(cp->client->irq);

	/* Keep OVPGATE conducting so buck charging continues across suspend. */
	mutex_lock(&cp->lock);
	cp->charging_allowed = false;
	regmap_clear_bits(cp->regmap, SC8585_REG_CHG_CTRL, SC8585_CHG_EN_BIT);
	if (cp->adc_enabled) {
		regmap_clear_bits(cp->regmap, SC8585_REG_ADC_CTRL,
				  SC8585_ADC_EN_BIT);
		cp->adc_enabled = false;
	}
	cp->suspended = true;
	mutex_unlock(&cp->lock);

	return 0;
}

static int sc8585_resume(struct device *dev)
{
	struct sc8585 *cp = dev_get_drvdata(dev);

	if (!cp)
		return 0;

	mutex_lock(&cp->lock);
	cp->suspended = false;
	mutex_unlock(&cp->lock);

	if (cp->client->irq > 0)
		enable_irq(cp->client->irq);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sc8585_pm_ops, sc8585_suspend, sc8585_resume);

static const struct of_device_id sc8585_of_match[] = {
	{ .compatible = "southchip,sc8585" },
	{}
};
MODULE_DEVICE_TABLE(of, sc8585_of_match);

static struct i2c_driver sc8585_driver = {
	.driver = {
		.name = "sc8585-charger",
		.of_match_table = sc8585_of_match,
		.pm = pm_sleep_ptr(&sc8585_pm_ops),
	},
	.probe = sc8585_probe,
	.shutdown = sc8585_shutdown,
};
module_i2c_driver(sc8585_driver);

MODULE_DESCRIPTION("Southchip SC8585 charge pump and USB OVPGATE driver");
MODULE_LICENSE("GPL");
