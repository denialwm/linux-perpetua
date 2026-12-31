// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2024, Teguh Sobirin <teguh@sobir.in>.
 *
 * This driver is for the switch-mode battery charger power delivery
 * and boost hardware found in pm8150b and related PMICs.
 * This work based on pmi8998 charger driver by
 * Caleb Connolly <caleb.connolly@linaro.org>
 * Should be merged with the existing charger driver in the future.
 */

#include <linux/bits.h>
#include <linux/devm-helpers.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/thermal.h>
#include <linux/types.h>
#include <linux/workqueue.h>

/* clang-format off */
#define BATTERY_CHARGER_STATUS_1			0x06
#define ICL_INCR_REQ_FOR_PRECHG_BIT			BIT(7)
#define ZERO_CHARGE_CURRENT_BIT				BIT(6)
#define STEP_CHARGING_STATUS_SHIFT			3
#define STEP_CHARGING_STATUS_MASK			GENMASK(5, 3)
#define BATTERY_CHARGER_STATUS_MASK			GENMASK(2, 0)

#define BATTERY_CHARGER_STATUS_2			0x07
#define DROP_IN_BATTERY_VOLTAGE_REFERENCE_BIT		BIT(7)
#define VBATT_LTET_RECHARGE_BIT				BIT(6)
#define VBATT_GTET_INHIBIT_BIT				BIT(5)
#define VBATT_GTET_FLOAT_VOLTAGE_BIT			BIT(4)
#define BATT_GT_FULL_ON_BIT				BIT(3)
#define CHARGER_ERROR_STATUS_SFT_EXPIRE_BIT		BIT(2)
#define CHARGER_ERROR_STATUS_BAT_OV_BIT			BIT(1)
#define CHARGER_ERROR_STATUS_BAT_TERM_MISSING_BIT	BIT(0)

#define BATTERY_CHARGER_STATUS_4		0x0A
#define CHARGE_CURRENT_REFERENCE_MASK		GENMASK(7, 0)

#define BATTERY_CHARGER_STATUS_7_REG		0x0D
#define BAT_TEMP_STATUS_SOFT_LIMIT_MASK		GENMASK(5, 4)
#define BAT_TEMP_STATUS_HOT_SOFT_BIT		BIT(5)
#define BAT_TEMP_STATUS_COLD_SOFT_BIT		BIT(4)
#define BAT_TEMP_STATUS_HARD_LIMIT_MASK		GENMASK(3, 2)
#define BAT_TEMP_STATUS_TOO_HOT_BIT		BIT(3)
#define BAT_TEMP_STATUS_TOO_COLD_BIT		BIT(2)
#define BAT_TEMP_STATUS_TOO_HOT_AFP_BIT		BIT(1)
#define BAT_TEMP_STATUS_TOO_COLD_AFP_BIT	BIT(0)

#define CHARGING_ENABLE_CMD			0x42
#define CHARGING_ENABLE_CMD_BIT			BIT(0)
#define CHARGING_ENABLE_POF_BIT			BIT(1)

#define CHGR_CFG2				0x51
#define EN_FAVOR_IN_BIT				BIT(5)
#define BAT_OV_ECC_BIT				BIT(4)
#define I_TERM_BIT				BIT(3)
#define AUTO_RECHG_BIT				BIT(2)
#define SOC_BASED_RECHG_BIT			BIT(1)
#define CHARGER_INHIBIT_BIT			BIT(0)

#define PRE_CHARGE_CURRENT_CFG			0x60
#define PRE_CHARGE_CURRENT_SETTING_MASK		GENMASK(2, 0)

#define FAST_CHARGE_CURRENT_CFG			0x61
#define FAST_CHARGE_CURRENT_SETTING_MASK	GENMASK(7, 0)

#define FLOAT_VOLTAGE_CFG			0x70
#define FLOAT_VOLTAGE_SETTING_MASK		GENMASK(7, 0)

#define CHARGE_RCHG_SOC_THRESHOLD_CFG_REG	0x7D
#define CHARGE_RCHG_SOC_THRESHOLD_CFG_MASK	GENMASK(7, 0)

#define ICL_MAX_STATUS				0x106
#define ICL_STATUS				0x107
#define ICL_INPUT_CURRENT_LIMIT_MASK		GENMASK(7, 0)

#define AICL_STATUS				0x108
#define AICL_INPUT_CURRENT_LIMIT_MASK		GENMASK(7, 0)

#define POWER_PATH_STATUS				0x10B
#define P_PATH_INPUT_SS_DONE_BIT			BIT(7)
#define P_PATH_USBIN_SUSPEND_STS_BIT			BIT(6)
#define P_PATH_DCIN_SUSPEND_STS_BIT			BIT(5)
#define P_PATH_USE_USBIN_BIT				BIT(4)
#define P_PATH_USE_DCIN_BIT				BIT(3)
#define P_PATH_POWER_PATH_MASK				GENMASK(2, 1)
#define P_PATH_VALID_INPUT_POWER_SOURCE_STS_BIT		BIT(0)

#define OTG_CFG					0x153
#define OTG_RESERVED_BIT			BIT(7)
#define FAST_ROLE_SWAP_START_OPTION_BIT		BIT(6)
#define DIS_OTG_ON_TSD_BIT			BIT(5)
#define OTG_CFG_4_BIT				BIT(4)
#define EN_SOC_BASED_OTG_UVLO_BIT		BIT(3)
#define ENABLE_OTG_IN_DEBUG_MODE_BIT		BIT(2)
#define OTG_EN_SRC_CFG_BIT			BIT(1)
#define OTG_HICCUP_CNTR_RST_TIMER_SEL_BIT	BIT(0)

#define APSD_STATUS				0x307
#define APSD_STATUS_7_BIT			BIT(7)
#define HVDCP_CHECK_TIMEOUT_BIT			BIT(6)
#define SLOW_PLUGIN_TIMEOUT_BIT			BIT(5)
#define ENUMERATION_DONE_BIT			BIT(4)
#define VADP_CHANGE_DONE_AFTER_AUTH_BIT		BIT(3)
#define QC_AUTH_DONE_STATUS_BIT			BIT(2)
#define QC_CHARGER_BIT				BIT(1)
#define APSD_DTC_STATUS_DONE_BIT		BIT(0)

#define APSD_RESULT_STATUS			0x308
#define APSD_RESULT_STATUS_7_BIT		BIT(7)
#define APSD_RESULT_STATUS_MASK			GENMASK(6, 0)
#define QC_3P0_BIT				BIT(6)
#define QC_2P0_BIT				BIT(5)
#define FLOAT_CHARGER_BIT			BIT(4)
#define DCP_CHARGER_BIT				BIT(3)
#define CDP_CHARGER_BIT				BIT(2)
#define OCP_CHARGER_BIT				BIT(1)
#define SDP_CHARGER_BIT				BIT(0)

#define USBIN_INT_RT_STS_OFFSET			0x310
#define USBIN_PLUGIN_RT_STS_BIT			BIT(4)
#define USBIN_OV_RT_STS_BIT			BIT(3)

#define USBIN_CMD_IL				0x340
#define USBIN_SUSPEND_BIT			BIT(0)

#define CMD_APSD				0x341
#define APSD_RERUN_BIT				BIT(0)
#define SMB5_APSD_MAX_RERUNS			5

#define CMD_ICL_OVERRIDE			0x342
#define ICL_OVERRIDE_BIT			BIT(0)

#define USBIN_ADAPTER_ALLOW_OVERRIDE		0x344
#define FORCE_NULL				0

#define TYPE_C_CFG				0x358
#define BC1P2_START_ON_CC_BIT			BIT(7)

#define HVDCP_PULSE_COUNT_MAX			0x35b
#define HVDCP_PULSE_COUNT_MAX_QC2_MASK		GENMASK(7, 6)
#define HVDCP_PULSE_COUNT_MAX_QC2_9V		0x40

#define USBIN_ADAPTER_ALLOW_CFG			0x360
#define USBIN_ADAPTER_ALLOW_MASK		GENMASK(3, 0)
#define USBIN_ADAPTER_ALLOW_5V_TO_12V		0x0c

#define USBIN_OPTIONS_1_CFG			0x362
#define HVDCP_AUTH_ALG_EN_CFG_BIT		BIT(6)
#define HVDCP_AUTONOMOUS_MODE_EN_CFG_BIT	BIT(5)
#define BC1P2_SRC_DETECT_BIT			BIT(3)
#define HVDCP_EN_BIT				BIT(2)
#define HVDCP_NO_AUTH_QC3_CFG_BIT		BIT(1)

#define USBIN_LOAD_CFG				0x365
#define ICL_OVERRIDE_AFTER_APSD_BIT		BIT(4)
#define USBIN_AICL_STEP_TIMING_SEL_MASK		GENMASK(3, 2)
#define USBIN_IN_COLLAPSE_GF_SEL_MASK		GENMASK(1, 0)

#define USBIN_ICL_OPTIONS			0x366
#define CFG_USB3P0_SEL_BIT			BIT(2)
#define USB51_MODE_BIT				BIT(1)
#define USBIN_MODE_CHG_BIT			BIT(0)

#define USBIN_CURRENT_LIMIT_CFG			0x370
#define USBIN_CURRENT_LIMIT_MASK		GENMASK(7, 0)

#define USBIN_AICL_OPTIONS_CFG			0x380
#define SUSPEND_ON_COLLAPSE_USBIN_BIT		BIT(7)
#define USBIN_AICL_PERIODIC_RERUN_EN_BIT	BIT(4)
#define USBIN_AICL_ADC_EN_BIT			BIT(3)
#define USBIN_AICL_EN_BIT			BIT(2)

#define USBIN_5V_AICL_THRESHOLD_CFG		0x381
#define USBIN_5V_AICL_THRESHOLD_CFG_MASK	GENMASK(2, 0)

#define USBIN_CONT_AICL_THRESHOLD_CFG		0x384
#define USBIN_CONT_AICL_THRESHOLD_CFG_MASK	GENMASK(5, 0)

#define DCIN_CMD_IL				0x440
#define DCIN_SUSPEND_BIT			BIT(0)

#define TYPE_C_SNK_STATUS			0x506
#define DETECTED_SRC_TYPE_MASK			GENMASK(6, 0)
#define SNK_RP_STD_DAM_BIT			BIT(6)
#define SNK_RP_1P5_DAM_BIT			BIT(5)
#define SNK_RP_3P0_DAM_BIT			BIT(4)
#define SNK_DAM_MASK				GENMASK(6, 4)
#define SNK_DAM_500MA_BIT			BIT(6)
#define SNK_DAM_1500MA_BIT			BIT(5)
#define SNK_DAM_3000MA_BIT			BIT(4)
#define SNK_RP_STD_BIT				BIT(3)
#define SNK_RP_1P5_BIT				BIT(2)
#define SNK_RP_3P0_BIT				BIT(1)
#define SNK_RP_SHORT_BIT			BIT(0)

#define TYPE_C_MODE_CFG				0x544
#define TYPEC_TRY_MODE_MASK			GENMASK(4, 3)
#define EN_TRY_SNK_BIT				BIT(4)
#define EN_TRY_SRC_BIT				BIT(3)
#define TYPEC_POWER_ROLE_CMD_MASK		GENMASK(2, 0)
#define EN_SRC_ONLY_BIT				BIT(2)
#define EN_SNK_ONLY_BIT				BIT(1)
#define TYPEC_DISABLE_CMD_BIT			BIT(0)

#define TYPEC_TYPE_C_VCONN_CONTROL		0x546
#define VCONN_EN_ORIENTATION_BIT		BIT(2)
#define VCONN_EN_VALUE_BIT			BIT(1)
#define VCONN_EN_SRC_BIT			BIT(0)

#define TYPE_C_DEBUG_ACCESS_SINK		0x54a
#define TYPEC_DEBUG_ACCESS_SINK_MASK		GENMASK(4, 0)

#define DEBUG_ACCESS_SRC_CFG			0x54C
#define EN_UNORIENTED_DEBUG_ACCESS_SRC_BIT	BIT(0)

#define TYPE_C_EXIT_STATE_CFG			0x550
#define BYPASS_VSAFE0V_DURING_ROLE_SWAP_BIT	BIT(3)
#define SEL_SRC_UPPER_REF_BIT			BIT(2)
#define EXIT_SNK_BASED_ON_CC_BIT		BIT(0)

#define TYPE_C_INTERRUPT_EN_CFG_1			0x55e
#define TYPEC_LEGACY_CABLE_INT_EN_BIT			BIT(7)
#define TYPEC_NONCOMPLIANT_LEGACY_CABLE_INT_EN_BIT	BIT(6)
#define TYPEC_TRYSOURCE_DETECT_INT_EN_BIT		BIT(5)
#define TYPEC_TRYSINK_DETECT_INT_EN_BIT			BIT(4)
#define TYPEC_CCOUT_DETACH_INT_EN_BIT			BIT(3)
#define TYPEC_CCOUT_ATTACH_INT_EN_BIT			BIT(2)
#define TYPEC_VBUS_DEASSERT_INT_EN_BIT			BIT(1)
#define TYPEC_VBUS_ASSERT_INT_EN_BIT			BIT(0)

#define BARK_BITE_WDOG_PET			0x643
#define BARK_BITE_WDOG_PET_BIT			BIT(0)

#define WD_CFG					0x651
#define WATCHDOG_TRIGGER_AFP_EN_BIT		BIT(7)
#define BARK_WDOG_INT_EN_BIT			BIT(6)
#define BITE_WDOG_INT_EN_BIT			BIT(5)
#define SFT_AFTER_WDOG_IRQ_MASK			GENMASK(4, 3)
#define WDOG_IRQ_SFT_BIT			BIT(2)
#define WDOG_TIMER_EN_ON_PLUGIN_BIT		BIT(1)
#define WDOG_TIMER_EN_BIT			BIT(0)

#define SNARL_BARK_BITE_WD_CFG			0x653
#define BITE_WDOG_DISABLE_CHARGING_CFG_BIT	BIT(7)
#define SNARL_WDOG_TIMEOUT_MASK			GENMASK(6, 4)
#define BARK_WDOG_TIMEOUT_MASK			GENMASK(3, 2)
#define BITE_WDOG_TIMEOUT_MASK			GENMASK(1, 0)

#define AICL_RERUN_TIME_CFG			0x661
#define AICL_RERUN_TIME_MASK			GENMASK(1, 0)

#define SDP_CURRENT_UA			500000
#define CDP_CURRENT_UA			3000000
#define DCP_CURRENT_UA			3000000
#define CURRENT_MAX_UA			3300000
#define SMB5_DEFAULT_FCC_UA		1500000
#define SMB5_MAX_FCC_UA			3500000
#define PM6150_MAX_FCC_UA		3000000
#define SMB5_JEITA_SOFT_FCC_UA		1500000
#define SMB5_SUSPEND_CURRENT_UA		25000
#define SMB5_CHG_LIMIT_AUTO_HYST	5

/* PM8150B FV register: 3.60 V base, 10 mV steps */
#define PM8150B_FV_MIN_UV		3600000
#define PM8150B_FV_MAX_UV		4500000
#define PM8150B_FV_STEP_UV		10000

/* PM8150B ICL and FCC registers represent current in 50 mA steps */
#define CURRENT_SCALE_FACTOR		50000
/* ADC5_USB_IN_I sensitivity is 0.2 V/A in buck mode -> uA = uV * 5 */
#define USB_IN_I_SCALE_FACTOR		5
/* ADC5_MID_CHG_DIV6 saturates and reads <1V above ~10.5V input */
#define SMB5_MID_CHG_MIN_VALID_UV	1000000

#define SMB5_THERMAL_POLL_MS		10000
#define SMB5_PD_SETTLE_MS		1500
/* clang-format on */

/* Matches BATTERY_CHARGER_STATUS_1[2:0] on PM8150B / SMB5 */
enum charger_status {
	INHIBIT_CHARGE = 0,
	TRICKLE_CHARGE,
	PRE_CHARGE,
	FULLON_CHARGE,
	TAPER_CHARGE,
	TERMINATE_CHARGE,
	PAUSE_CHARGE,
	DISABLE_CHARGE,
};

struct smb5_chip_data {
	const char *name;
	const char *thermal_zone;
	u32 max_fcc_ua;
};

struct smb5_register {
	u16 addr;
	u8 mask;
	u8 val;
};

struct smb5_thermal_step {
	int up_temp_mc;
	int down_temp_mc;
	u32 fcc_ua;
};

static const struct smb5_thermal_step smb5_thermal_table[] = {
	{ 56000, 52000, 3500000 },
	{ 62000, 58000, 2800000 },
	{ 68000, 64000, 2400000 },
	{ 74000, 70000, 2000000 },
	{ 80000, 76000, 1200000 },
	{ INT_MAX, 76000, 500000 },
};

/**
 * struct smb5_chip - smb5 chip structure
 * @dev:		Device reference for power_supply
 * @name:		The platform device name
 * @base:		Base address for smb5 registers
 * @regmap:		Register map
 * @lock:		Protects charge enable, thermal level, and FCC/ICL state
 * @batt_info:		Battery data from DT
 * @status_change_work:	Worker to handle plug/unplug and PD/APSD updates
 * @thermal_work:	Periodic worker for PMIC charger thermal mitigation
 * @apsd_reruns:	Number of APSD retries issued since the latest plugin
 * @psy_nb:		Notifier block to react to TCPM power_supply updates
 * @cable_irq:		USB plugin IRQ
 * @usb_in_i_chan:	USB_IN current measurement channel
 * @usb_in_v_chan:	Fallback USB_IN_V_16 measurement channel
 * @mid_v_chan:		MID_CHG_DIV6 voltage measurement channel
 * @chg_temp_chan:	PM8150B charger thermistor ADC channel
 * @chg_tz:		Fallback thermal zone ("pm8150b-thermal")
 * @chg_psy:		Charger power supply instance
 * @has_typec_supply:	True when Type-C/PD is managed via DT power-supplies
 * @charge_inhibited:	True when userspace selected inhibit-charge bypass mode
 * @plugin_jiffies:	Timestamp of latest USB plug-in edge
 * @user_fcc_ua:	Requested fast charge current limit before thermal derating
 * @max_fcc_ua:		Maximum battery fast charge current from DT
 * @thermal_level:	Current index into smb5_thermal_table
 */
struct smb5_chip {
	struct device *dev;
	const char *name;
	const struct smb5_chip_data *chip_data;
	unsigned int base;
	struct regmap *regmap;
	struct mutex lock;
	struct power_supply_battery_info *batt_info;

	struct delayed_work status_change_work;
	unsigned int apsd_reruns;
	struct delayed_work thermal_work;
	struct notifier_block psy_nb;
	int cable_irq;

	struct iio_channel *usb_in_i_chan;
	struct iio_channel *usb_in_v_chan;
	struct iio_channel *mid_v_chan;
	struct iio_channel *chg_temp_chan;
	struct thermal_zone_device *chg_tz;

	struct power_supply *chg_psy;
	struct power_supply *gauge;
	char *gauge_supplicant[1];

	bool has_typec_supply;
	bool charge_inhibited;
	bool limit_hold;
	u8 start_thr;
	u8 end_thr;
	unsigned long plugin_jiffies;
	u32 user_fcc_ua;
	u32 max_fcc_ua;
	int thermal_level;
};

static enum power_supply_property smb5_properties[] = {
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static int smb5_get_prop_usb_online(struct smb5_chip *chip, int *val)
{
	unsigned int stat;
	int rc;

	rc = regmap_read(chip->regmap, chip->base + USBIN_INT_RT_STS_OFFSET, &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read USBIN_RT_STS rc=%d\n", rc);
		return rc;
	}

	*val = !!(stat & USBIN_PLUGIN_RT_STS_BIT);
	return 0;
}

static int smb5_get_charger_temp_mc(struct smb5_chip *chip, int *temp_mc)
{
	int usb_online = 0;
	int rc;

	/* ADC5_CHG_TEMP floats (~377C) when USBIN is unpowered; fall back to die temp */
	if (chip->chg_temp_chan &&
	    !smb5_get_prop_usb_online(chip, &usb_online) && usb_online) {
		rc = iio_read_channel_processed(chip->chg_temp_chan, temp_mc);
		if (rc >= 0 && *temp_mc >= -30000 && *temp_mc <= 150000)
			return 0;
	}

	if (!chip->chg_tz && chip->chip_data->thermal_zone) {
		struct thermal_zone_device *tz;

		tz = thermal_zone_get_zone_by_name(chip->chip_data->thermal_zone);
		if (!IS_ERR(tz))
			chip->chg_tz = tz;
	}

	if (chip->chg_tz)
		return thermal_zone_get_temp(chip->chg_tz, temp_mc);

	return -ENODEV;
}

static bool smb5_read_tcpm_state(struct smb5_chip *chip, int *usb_type,
				 int *current_max_ua, int *voltage_uv)
{
	struct power_supply *tcpm_psy;
	union power_supply_propval val = {};
	int rc;

	if (!chip->has_typec_supply)
		return false;

	tcpm_psy = power_supply_get_by_reference(dev_fwnode(chip->dev),
						  "power-supplies");
	if (IS_ERR_OR_NULL(tcpm_psy))
		return false;

	rc = power_supply_get_property(tcpm_psy, POWER_SUPPLY_PROP_ONLINE, &val);
	if (rc < 0 || !val.intval)
		goto out_put;

	rc = power_supply_get_property(tcpm_psy, POWER_SUPPLY_PROP_USB_TYPE, &val);
	if (rc < 0)
		goto out_put;
	*usb_type = val.intval;

	rc = power_supply_get_property(tcpm_psy, POWER_SUPPLY_PROP_CURRENT_MAX, &val);
	*current_max_ua = rc < 0 ? 0 : val.intval;

	rc = power_supply_get_property(tcpm_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val);
	*voltage_uv = rc < 0 ? 0 : val.intval;

	power_supply_put(tcpm_psy);
	return true;

out_put:
	power_supply_put(tcpm_psy);
	return false;
}

/*
 * Qualcomm "automatic power source detection" aka APSD
 * tells us what type of charger we're connected to.
 */
static int smb5_apsd_get_charger_type(struct smb5_chip *chip, int *val)
{
	unsigned int apsd_stat, stat;
	int usb_online = 0;
	int rc;

	rc = smb5_get_prop_usb_online(chip, &usb_online);
	if (rc < 0)
		return rc;
	if (!usb_online) {
		*val = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		return 0;
	}

	rc = regmap_read(chip->regmap, chip->base + APSD_STATUS, &apsd_stat);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read apsd status, rc = %d\n", rc);
		return rc;
	}
	if (!(apsd_stat & APSD_DTC_STATUS_DONE_BIT)) {
		*val = POWER_SUPPLY_USB_TYPE_DCP;
		return -EAGAIN;
	}

	rc = regmap_read(chip->regmap, chip->base + APSD_RESULT_STATUS, &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read apsd result, rc = %d\n", rc);
		return rc;
	}

	stat &= APSD_RESULT_STATUS_MASK;

	if (stat & CDP_CHARGER_BIT)
		*val = POWER_SUPPLY_USB_TYPE_CDP;
	else if (stat & (DCP_CHARGER_BIT | OCP_CHARGER_BIT | FLOAT_CHARGER_BIT |
			 QC_2P0_BIT | QC_3P0_BIT))
		*val = POWER_SUPPLY_USB_TYPE_DCP;
	else
		*val = POWER_SUPPLY_USB_TYPE_SDP;

	return 0;
}

static int smb5_get_prop_usb_type(struct smb5_chip *chip, int *val)
{
	int usb_online = 0, tcpm_type = 0, tcpm_curr = 0, tcpm_volt = 0;
	int rc;

	rc = smb5_get_prop_usb_online(chip, &usb_online);
	if (rc < 0)
		return rc;
	if (!usb_online) {
		*val = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		return 0;
	}

	if (smb5_read_tcpm_state(chip, &tcpm_type, &tcpm_curr, &tcpm_volt) &&
	    (tcpm_type == POWER_SUPPLY_USB_TYPE_PD ||
	     tcpm_type == POWER_SUPPLY_USB_TYPE_PD_PPS)) {
		*val = tcpm_type;
		return 0;
	}

	rc = smb5_apsd_get_charger_type(chip, val);
	return rc == -EAGAIN ? 0 : rc;
}

static int smb5_get_prop_status(struct smb5_chip *chip, int *val)
{
	unsigned int stat, chg_en;
	int usb_online = 0;
	int rc;

	rc = smb5_get_prop_usb_online(chip, &usb_online);
	if (rc < 0)
		return rc;
	if (!usb_online) {
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}

	rc = regmap_read(chip->regmap, chip->base + CHARGING_ENABLE_CMD, &chg_en);
	if (rc < 0)
		return rc;
	if (!(chg_en & CHARGING_ENABLE_CMD_BIT)) {
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	}

	rc = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_1,
			 &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read charging status ret=%d\n", rc);
		return rc;
	}

	switch (stat & BATTERY_CHARGER_STATUS_MASK) {
	case TRICKLE_CHARGE:
	case PRE_CHARGE:
	case FULLON_CHARGE:
	case TAPER_CHARGE:
		*val = POWER_SUPPLY_STATUS_CHARGING;
		return 0;
	case TERMINATE_CHARGE:
	case INHIBIT_CHARGE:
		*val = POWER_SUPPLY_STATUS_FULL;
		return 0;
	case PAUSE_CHARGE:
	case DISABLE_CHARGE:
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	default:
		*val = POWER_SUPPLY_STATUS_UNKNOWN;
		return 0;
	}
}

static inline int smb5_get_current_limit(struct smb5_chip *chip,
					 unsigned int *val)
{
	unsigned int aicl_opt = 0;
	u16 reg = AICL_STATUS;
	int rc;

	if (!regmap_read(chip->regmap, chip->base + USBIN_AICL_OPTIONS_CFG,
			 &aicl_opt) &&
	    !(aicl_opt & USBIN_AICL_EN_BIT))
		reg = ICL_MAX_STATUS;

	rc = regmap_read(chip->regmap, chip->base + reg, val);
	if (rc >= 0)
		*val *= CURRENT_SCALE_FACTOR;
	return rc;
}

static int smb5_set_current_limit(struct smb5_chip *chip, unsigned int val)
{
	u8 val_raw, icl_opt, icl_ovr, apsd_ovr;
	int rc;

	if (val > 4950000) {
		dev_err(chip->dev, "Can't set current limit higher than 4950000uA\n");
		return -EINVAL;
	}

	if (val <= SMB5_SUSPEND_CURRENT_UA)
		return regmap_update_bits(chip->regmap, chip->base + USBIN_CMD_IL,
					  USBIN_SUSPEND_BIT, USBIN_SUSPEND_BIT);

	val_raw = val / CURRENT_SCALE_FACTOR;
	rc = regmap_write(chip->regmap, chip->base + USBIN_CURRENT_LIMIT_CFG,
			  val_raw);
	if (rc < 0)
		return rc;

	/*
	 * Downstream SW_OVERRIDE_HC_MODE requires ICL_OVERRIDE_AFTER_APSD_BIT
	 * for >500mA high-current limits; otherwise AICL stays capped at its
	 * post-APSD limit despite a higher USBIN_CURRENT_LIMIT_CFG.
	 */
	if (val > SDP_CURRENT_UA) {
		icl_opt = USBIN_MODE_CHG_BIT;
		icl_ovr = 0;
		apsd_ovr = ICL_OVERRIDE_AFTER_APSD_BIT;
	} else {
		icl_opt = (val >= SDP_CURRENT_UA) ? USB51_MODE_BIT : 0;
		icl_ovr = ICL_OVERRIDE_BIT;
		apsd_ovr = 0;
	}

	rc = regmap_update_bits(chip->regmap, chip->base + USBIN_ICL_OPTIONS,
				USBIN_MODE_CHG_BIT | USB51_MODE_BIT, icl_opt);
	if (rc < 0)
		return rc;

	rc = regmap_update_bits(chip->regmap, chip->base + CMD_ICL_OVERRIDE,
				ICL_OVERRIDE_BIT, icl_ovr);
	if (rc < 0)
		return rc;

	rc = regmap_update_bits(chip->regmap, chip->base + USBIN_LOAD_CFG,
				ICL_OVERRIDE_AFTER_APSD_BIT, apsd_ovr);
	if (rc < 0)
		return rc;

	return regmap_update_bits(chip->regmap, chip->base + USBIN_CMD_IL,
				  USBIN_SUSPEND_BIT, 0);
}

static int smb5_set_hvdcp_enable(struct smb5_chip *chip, bool enable)
{
	u8 mask = HVDCP_AUTH_ALG_EN_CFG_BIT | HVDCP_AUTONOMOUS_MODE_EN_CFG_BIT |
		  HVDCP_EN_BIT;

	return regmap_update_bits(chip->regmap, chip->base + USBIN_OPTIONS_1_CFG,
				  mask, enable ? mask : 0);
}

static int smb5_start_thr(const struct smb5_chip *chip)
{
	if (chip->start_thr)
		return chip->start_thr;

	return max_t(int, chip->end_thr - SMB5_CHG_LIMIT_AUTO_HYST, 0);
}

static void smb5_limit_eval_locked(struct smb5_chip *chip)
{
	union power_supply_propval cap;
	bool hold = chip->limit_hold;

	if (chip->end_thr >= 100 || !chip->gauge ||
	    power_supply_get_property(chip->gauge, POWER_SUPPLY_PROP_CAPACITY,
				      &cap) ||
	    cap.intval < 0 || cap.intval > 100) {
		hold = false;
	} else if (cap.intval >= chip->end_thr) {
		hold = true;
	} else if (cap.intval <= smb5_start_thr(chip)) {
		hold = false;
	}

	if (hold != chip->limit_hold) {
		chip->limit_hold = hold;
		dev_info(chip->dev, "charge limit %s\n",
			 hold ? "reached, charging stopped" : "released");
	}
}

static bool smb5_inhibited_locked(const struct smb5_chip *chip)
{
	return chip->charge_inhibited || chip->limit_hold;
}

static int smb5_apply_fcc_locked(struct smb5_chip *chip)
{
	unsigned int stat7 = 0;
	int usb_online = 0, temp_mc, lvl, rc;
	bool inhibit;
	u32 target_ua;
	u8 fcc_raw;

	smb5_limit_eval_locked(chip);

	if (!smb5_get_prop_usb_online(chip, &usb_online) && usb_online &&
	    !smb5_get_charger_temp_mc(chip, &temp_mc) &&
	    temp_mc >= -30000 && temp_mc <= 150000) {
		lvl = chip->thermal_level;
		while (lvl < ARRAY_SIZE(smb5_thermal_table) - 1 &&
		       temp_mc >= smb5_thermal_table[lvl].up_temp_mc)
			lvl++;
		while (lvl > 0 &&
		       temp_mc <= smb5_thermal_table[lvl].down_temp_mc)
			lvl--;
		if (lvl != chip->thermal_level) {
			dev_info(chip->dev,
				 "%s chg_temp %d.%dC: thermal level %d -> %d (FCC cap %u uA)\n",
				 chip->chip_data->name,
				 temp_mc / 1000, abs(temp_mc % 1000) / 100,
				 chip->thermal_level, lvl,
				 smb5_thermal_table[lvl].fcc_ua);
			chip->thermal_level = lvl;
		}
	}

	target_ua = min(chip->user_fcc_ua, chip->max_fcc_ua);
	target_ua = min(target_ua, smb5_thermal_table[chip->thermal_level].fcc_ua);

	if (!regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_7_REG,
			 &stat7) &&
	    (stat7 & (BAT_TEMP_STATUS_HOT_SOFT_BIT | BAT_TEMP_STATUS_COLD_SOFT_BIT)))
		target_ua = min(target_ua, (u32)SMB5_JEITA_SOFT_FCC_UA);

	fcc_raw = target_ua / CURRENT_SCALE_FACTOR;
	rc = regmap_update_bits(chip->regmap, chip->base + FAST_CHARGE_CURRENT_CFG,
				FAST_CHARGE_CURRENT_SETTING_MASK, fcc_raw);
	if (rc < 0)
		return rc;

	inhibit = smb5_inhibited_locked(chip);
	rc = regmap_update_bits(chip->regmap, chip->base + CHARGING_ENABLE_CMD,
				CHARGING_ENABLE_CMD_BIT,
				inhibit ? 0 : CHARGING_ENABLE_CMD_BIT);
	if (!rc && inhibit) {
		/* Bypass mode keeps USBIN active to supply VPH_PWR directly */
		rc = regmap_update_bits(chip->regmap, chip->base + USBIN_CMD_IL,
					USBIN_SUSPEND_BIT, 0);
	}

	return rc;
}

static void smb5_status_change_work(struct work_struct *work)
{
	struct smb5_chip *chip =
		container_of(work, struct smb5_chip, status_change_work.work);
	int usb_online = 0, charger_type = 0;
	int tcpm_type = 0, tcpm_curr = 0, tcpm_volt = 0;
	unsigned int current_ua = SDP_CURRENT_UA;
	bool pd_active = false, poll_thermal = false;
	int count, rc;

	rc = smb5_get_prop_usb_online(chip, &usb_online);
	if (rc < 0)
		return;

	if (!usb_online) {
		cancel_delayed_work_sync(&chip->thermal_work);
		mutex_lock(&chip->lock);
		chip->thermal_level = 0;
		smb5_set_hvdcp_enable(chip, false);
		regmap_update_bits(chip->regmap, chip->base + USBIN_AICL_OPTIONS_CFG,
				   USBIN_AICL_EN_BIT | USBIN_AICL_PERIODIC_RERUN_EN_BIT,
				   USBIN_AICL_EN_BIT | USBIN_AICL_PERIODIC_RERUN_EN_BIT);
		mutex_unlock(&chip->lock);
		power_supply_changed(chip->chg_psy);
		return;
	}

	if (smb5_read_tcpm_state(chip, &tcpm_type, &tcpm_curr, &tcpm_volt) &&
	    (tcpm_type == POWER_SUPPLY_USB_TYPE_PD ||
	     tcpm_type == POWER_SUPPLY_USB_TYPE_PD_PPS) &&
	    tcpm_curr > 0) {
		pd_active = true;
		current_ua = clamp_t(u32, tcpm_curr, SDP_CURRENT_UA, CURRENT_MAX_UA);
	} else {
		for (count = 0; count < 3; count++) {
			rc = smb5_apsd_get_charger_type(chip, &charger_type);
			if (rc != -EAGAIN)
				break;
			msleep(100);
		}

		if (rc == -EAGAIN && chip->apsd_reruns < SMB5_APSD_MAX_RERUNS) {
			chip->apsd_reruns++;
			regmap_update_bits(chip->regmap, chip->base + CMD_APSD,
					   APSD_RERUN_BIT, APSD_RERUN_BIT);
			schedule_delayed_work(&chip->status_change_work,
					      msecs_to_jiffies(1000));
			return;
		}
		if (rc == -EAGAIN) {
			dev_dbg(chip->dev,
				"APSD did not complete after %u reruns; using default/Type-C current\n",
				chip->apsd_reruns);
			charger_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
			rc = 0;
		}
		if (rc < 0) {
			dev_err(chip->dev, "get charger type failed: %d\n", rc);
			return;
		}

		switch (charger_type) {
		case POWER_SUPPLY_USB_TYPE_CDP:
			current_ua = CDP_CURRENT_UA;
			break;
		case POWER_SUPPLY_USB_TYPE_DCP:
			current_ua = DCP_CURRENT_UA;
			break;
		case POWER_SUPPLY_USB_TYPE_SDP:
		default:
			current_ua = tcpm_curr > SDP_CURRENT_UA ?
				min_t(u32, tcpm_curr, CURRENT_MAX_UA) :
				SDP_CURRENT_UA;
			break;
		}
	}

	mutex_lock(&chip->lock);
	if (pd_active) {
		smb5_set_hvdcp_enable(chip, false);
		/* PD contracts enforce exact source limits; avoid AICL capping ICL below PD */
		regmap_update_bits(chip->regmap, chip->base + USBIN_AICL_OPTIONS_CFG,
				   USBIN_AICL_EN_BIT | USBIN_AICL_PERIODIC_RERUN_EN_BIT,
				   0);
		regmap_update_bits(chip->regmap, chip->base + USBIN_ADAPTER_ALLOW_CFG,
				   USBIN_ADAPTER_ALLOW_MASK,
				   USBIN_ADAPTER_ALLOW_5V_TO_12V);
		regmap_write(chip->regmap, chip->base + USBIN_ADAPTER_ALLOW_OVERRIDE,
			     FORCE_NULL);
	} else {
		regmap_update_bits(chip->regmap, chip->base + USBIN_AICL_OPTIONS_CFG,
				   USBIN_AICL_EN_BIT | USBIN_AICL_PERIODIC_RERUN_EN_BIT,
				   USBIN_AICL_EN_BIT | USBIN_AICL_PERIODIC_RERUN_EN_BIT);
		if (charger_type == POWER_SUPPLY_USB_TYPE_DCP &&
		    time_after_eq(jiffies,
				  chip->plugin_jiffies +
				  msecs_to_jiffies(SMB5_PD_SETTLE_MS))) {
			/* Allow QC2/3 9V negotiation only after PD has had a window to attach */
			smb5_set_hvdcp_enable(chip, true);
		}
	}

	smb5_set_current_limit(chip, current_ua);
	smb5_apply_fcc_locked(chip);
	poll_thermal = !smb5_inhibited_locked(chip) || chip->end_thr < 100;
	mutex_unlock(&chip->lock);

	if (poll_thermal)
		mod_delayed_work(system_percpu_wq, &chip->thermal_work,
				 msecs_to_jiffies(SMB5_THERMAL_POLL_MS));
	else
		cancel_delayed_work_sync(&chip->thermal_work);

	power_supply_changed(chip->chg_psy);
}

static void smb5_thermal_work(struct work_struct *work)
{
	struct smb5_chip *chip =
		container_of(work, struct smb5_chip, thermal_work.work);
	int usb_online = 0, prev_lvl;
	bool prev_hold, keep_polling;

	if (smb5_get_prop_usb_online(chip, &usb_online) < 0 || !usb_online)
		return;

	mutex_lock(&chip->lock);
	if (chip->charge_inhibited && chip->end_thr >= 100) {
		mutex_unlock(&chip->lock);
		return;
	}
	prev_lvl = chip->thermal_level;
	prev_hold = chip->limit_hold;
	smb5_apply_fcc_locked(chip);
	keep_polling = !smb5_inhibited_locked(chip) || chip->end_thr < 100;
	mutex_unlock(&chip->lock);

	if (chip->thermal_level != prev_lvl || chip->limit_hold != prev_hold)
		power_supply_changed(chip->chg_psy);

	if (keep_polling)
		schedule_delayed_work(&chip->thermal_work,
				      msecs_to_jiffies(SMB5_THERMAL_POLL_MS));
}

static int smb5_get_iio_chan(struct smb5_chip *chip, struct iio_channel *chan,
			     int *val)
{
	int usb_online = 0;
	int rc;

	/* Read USBIN telemetry whenever external USB power is attached, including bypass */
	rc = smb5_get_prop_usb_online(chip, &usb_online);
	if (rc < 0)
		return rc;
	if (!usb_online) {
		*val = 0;
		return 0;
	}

	if (IS_ERR_OR_NULL(chan)) {
		dev_err(chip->dev, "Missing USBIN IIO channel\n");
		return -ENODEV;
	}

	rc = iio_read_channel_processed(chan, val);
	return rc < 0 ? rc : 0;
}

static int smb5_get_usb_voltage_uv(struct smb5_chip *chip, int *val)
{
	int usb_online = 0, tcpm_type = 0, tcpm_curr = 0, tcpm_volt = 0;
	int rc;

	rc = smb5_get_prop_usb_online(chip, &usb_online);
	if (rc < 0)
		return rc;
	if (!usb_online) {
		*val = 0;
		return 0;
	}

	/*
	 * PM8150B ADC5_USB_IN_V_16 intermittently triggers false USBIN_OV at >=9V;
	 * read ADC5_MID_CHG_DIV6 instead and fall back to TCPM above ~10.5V.
	 */
	if (chip->mid_v_chan) {
		rc = iio_read_channel_processed(chip->mid_v_chan, val);
		if (rc >= 0 && *val >= SMB5_MID_CHG_MIN_VALID_UV)
			return 0;
		if (smb5_read_tcpm_state(chip, &tcpm_type, &tcpm_curr,
					 &tcpm_volt) && tcpm_volt > 0) {
			*val = tcpm_volt;
			return 0;
		}
		return rc < 0 ? rc : 0;
	}

	return smb5_get_iio_chan(chip, chip->usb_in_v_chan, val);
}

static int smb5_get_usb_current_ua(struct smb5_chip *chip, int *val)
{
	unsigned int usbin_sts = 0, cmd_il = 0;
	int rc;

	/* Sense amplifier floats upward when USBIN pass-FET is open (OVP/suspend) */
	if (!regmap_read(chip->regmap, chip->base + USBIN_INT_RT_STS_OFFSET,
			 &usbin_sts) && (usbin_sts & USBIN_OV_RT_STS_BIT)) {
		*val = 0;
		return 0;
	}
	if (!regmap_read(chip->regmap, chip->base + USBIN_CMD_IL, &cmd_il) &&
	    (cmd_il & USBIN_SUSPEND_BIT)) {
		*val = 0;
		return 0;
	}

	rc = smb5_get_iio_chan(chip, chip->usb_in_i_chan, val);
	if (!rc)
		*val *= USB_IN_I_SCALE_FACTOR;
	return rc;
}

static int smb5_get_prop_health(struct smb5_chip *chip, int *val)
{
	int rc;
	unsigned int stat;

	rc = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_2,
			 &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read charger status rc=%d\n", rc);
		return rc;
	}

	if (stat & CHARGER_ERROR_STATUS_BAT_OV_BIT)
		dev_err(chip->dev, "battery over-voltage\n");

	rc = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_7_REG,
			 &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read charger status 7 rc=%d\n", rc);
		return rc;
	}

	if (stat & BAT_TEMP_STATUS_TOO_COLD_BIT)
		*val = POWER_SUPPLY_HEALTH_COLD;
	else if (stat & BAT_TEMP_STATUS_TOO_HOT_BIT)
		*val = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (stat & BAT_TEMP_STATUS_COLD_SOFT_BIT)
		*val = POWER_SUPPLY_HEALTH_COOL;
	else if (stat & BAT_TEMP_STATUS_HOT_SOFT_BIT)
		*val = POWER_SUPPLY_HEALTH_WARM;
	else
		*val = POWER_SUPPLY_HEALTH_GOOD;

	return 0;
}

static int smb5_get_charge_behaviour(struct smb5_chip *chip, int *val)
{
	if (chip->limit_hold && !chip->charge_inhibited) {
		*val = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		return 0;
	}

	unsigned int chg_en;
	int rc;

	rc = regmap_read(chip->regmap, chip->base + CHARGING_ENABLE_CMD, &chg_en);
	if (rc < 0)
		return rc;

	*val = (chg_en & CHARGING_ENABLE_CMD_BIT) ?
		POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO :
		POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	return 0;
}

static int smb5_set_charge_behaviour(struct smb5_chip *chip, int val)
{
	bool inhibit, keep_polling;
	int usb_online = 0;
	int rc;

	switch (val) {
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
		inhibit = false;
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		inhibit = true;
		break;
	default:
		return -EINVAL;
	}

	mutex_lock(&chip->lock);
	chip->charge_inhibited = inhibit;
	rc = smb5_apply_fcc_locked(chip);
	keep_polling = !smb5_inhibited_locked(chip) || chip->end_thr < 100;
	mutex_unlock(&chip->lock);
	if (rc < 0)
		return rc;

	if (!keep_polling) {
		cancel_delayed_work_sync(&chip->thermal_work);
	} else if (!smb5_get_prop_usb_online(chip, &usb_online) && usb_online) {
		mod_delayed_work(system_percpu_wq, &chip->thermal_work,
				 msecs_to_jiffies(SMB5_THERMAL_POLL_MS));
	}

	power_supply_changed(chip->chg_psy);
	return 0;
}

static int smb5_get_fcc_ua(struct smb5_chip *chip, int *val)
{
	unsigned int raw;
	int rc;

	rc = regmap_read(chip->regmap, chip->base + FAST_CHARGE_CURRENT_CFG, &raw);
	if (rc < 0)
		return rc;

	*val = (raw & FAST_CHARGE_CURRENT_SETTING_MASK) * CURRENT_SCALE_FACTOR;
	return 0;
}

static int smb5_set_fcc_ua(struct smb5_chip *chip, int val)
{
	int rc;

	if (val < 0 || val > chip->max_fcc_ua)
		return -EINVAL;

	mutex_lock(&chip->lock);
	chip->user_fcc_ua = val;
	rc = smb5_apply_fcc_locked(chip);
	mutex_unlock(&chip->lock);

	if (!rc)
		power_supply_changed(chip->chg_psy);

	return rc;
}

static int smb5_get_property(struct power_supply *psy,
			     enum power_supply_property psp,
			     union power_supply_propval *val)
{
	struct smb5_chip *chip = power_supply_get_drvdata(psy);
	int temp_mc, rc;

	switch (psp) {
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Qualcomm";
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = chip->name;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return smb5_get_current_limit(chip, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return smb5_get_usb_current_ua(chip, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return smb5_get_usb_voltage_uv(chip, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return smb5_get_fcc_ua(chip, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = chip->max_fcc_ua;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return smb5_get_charge_behaviour(chip, &val->intval);
	case POWER_SUPPLY_PROP_TEMP:
		rc = smb5_get_charger_temp_mc(chip, &temp_mc);
		if (!rc)
			val->intval = temp_mc / 100;
		return rc;
	case POWER_SUPPLY_PROP_ONLINE:
		return smb5_get_prop_usb_online(chip, &val->intval);
	case POWER_SUPPLY_PROP_STATUS:
		return smb5_get_prop_status(chip, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		return smb5_get_prop_health(chip, &val->intval);
	case POWER_SUPPLY_PROP_USB_TYPE:
		return smb5_get_prop_usb_type(chip, &val->intval);
	default:
		dev_err(chip->dev, "invalid property: %d\n", psp);
		return -EINVAL;
	}
}

static int smb5_set_property(struct power_supply *psy,
			     enum power_supply_property psp,
			     const union power_supply_propval *val)
{
	struct smb5_chip *chip = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return smb5_set_current_limit(chip, val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return smb5_set_fcc_ua(chip, val->intval);
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return smb5_set_charge_behaviour(chip, val->intval);
	default:
		dev_err(chip->dev, "No setter for property: %d\n", psp);
		return -EINVAL;
	}
}

static int smb5_property_is_writable(struct power_supply *psy,
				     enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CURRENT_MAX:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return 1;
	default:
		return 0;
	}
}

static void smb5_external_power_changed(struct power_supply *psy)
{
	struct smb5_chip *chip = power_supply_get_drvdata(psy);

	mod_delayed_work(system_percpu_wq, &chip->status_change_work, 0);
}

static int smb5_psy_notifier(struct notifier_block *nb, unsigned long event,
			     void *data)
{
	struct smb5_chip *chip = container_of(nb, struct smb5_chip, psy_nb);
	struct power_supply *psy = data;

	if (event != PSY_EVENT_PROP_CHANGED || !psy || psy == chip->chg_psy)
		return NOTIFY_DONE;

	if (strncmp(psy->desc->name, "tcpm-source-psy-", 16) == 0)
		mod_delayed_work(system_percpu_wq, &chip->status_change_work, 0);

	return NOTIFY_OK;
}

static void smb5_unreg_psy_notifier(void *data)
{
	struct smb5_chip *chip = data;

	power_supply_unreg_notifier(&chip->psy_nb);
}

static irqreturn_t smb5_handle_batt_overvoltage(int irq, void *data)
{
	struct smb5_chip *chip = data;
	unsigned int status;

	regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_2,
		    &status);

	if (status & CHARGER_ERROR_STATUS_BAT_OV_BIT) {
		/* The hardware stops charging automatically */
		dev_err(chip->dev, "battery overvoltage detected\n");
		power_supply_changed(chip->chg_psy);
	}

	return IRQ_HANDLED;
}

static irqreturn_t smb5_handle_usb_plugin(int irq, void *data)
{
	struct smb5_chip *chip = data;
	int usb_online = 0;

	smb5_get_prop_usb_online(chip, &usb_online);
	if (usb_online)
		chip->plugin_jiffies = jiffies;
	chip->apsd_reruns = 0;

	power_supply_changed(chip->chg_psy);

	mod_delayed_work(system_percpu_wq, &chip->status_change_work,
			 usb_online ? msecs_to_jiffies(SMB5_PD_SETTLE_MS) : 0);

	return IRQ_HANDLED;
}

static irqreturn_t smb5_handle_usb_icl_change(int irq, void *data)
{
	struct smb5_chip *chip = data;

	power_supply_changed(chip->chg_psy);

	return IRQ_HANDLED;
}

static irqreturn_t smb5_handle_wdog_bark(int irq, void *data)
{
	struct smb5_chip *chip = data;
	int rc;

	power_supply_changed(chip->chg_psy);

	rc = regmap_write(chip->regmap, chip->base + BARK_BITE_WDOG_PET,
			  BARK_BITE_WDOG_PET_BIT);
	if (rc < 0)
		dev_err(chip->dev, "Couldn't pet the dog rc=%d\n", rc);

	return IRQ_HANDLED;
}

static const struct power_supply_desc smb5_psy_desc = {
	.name = "pm8150b_charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.properties = smb5_properties,
	.num_properties = ARRAY_SIZE(smb5_properties),
	.get_property = smb5_get_property,
	.set_property = smb5_set_property,
	.property_is_writeable = smb5_property_is_writable,
	.external_power_changed = smb5_external_power_changed,
	.no_thermal = true,
};

/* Applied only when dedicated qcom,pm8150b-typec is not linked via power-supplies */
static const struct smb5_register smb5_typec_init_seq[] = {
	{ .addr = TYPE_C_MODE_CFG,
	  .mask = EN_TRY_SNK_BIT | EN_SNK_ONLY_BIT,
	  .val = EN_TRY_SNK_BIT },
	{ .addr = TYPEC_TYPE_C_VCONN_CONTROL,
	  .mask = VCONN_EN_ORIENTATION_BIT | VCONN_EN_SRC_BIT |
		  VCONN_EN_VALUE_BIT,
	  .val = VCONN_EN_SRC_BIT },
	{ .addr = DEBUG_ACCESS_SRC_CFG,
	  .mask = EN_UNORIENTED_DEBUG_ACCESS_SRC_BIT,
	  .val = EN_UNORIENTED_DEBUG_ACCESS_SRC_BIT },
	{ .addr = TYPE_C_EXIT_STATE_CFG,
	  .mask = SEL_SRC_UPPER_REF_BIT,
	  .val = SEL_SRC_UPPER_REF_BIT },
	{ .addr = TYPE_C_DEBUG_ACCESS_SINK,
	  .mask = TYPEC_DEBUG_ACCESS_SINK_MASK,
	  .val = 0x17 },
};

/* Init sequence derived from vendor downstream driver */
static const struct smb5_register smb5_init_seq[] = {
	{ .addr = USBIN_CMD_IL, .mask = USBIN_SUSPEND_BIT, .val = 0 },
	{ .addr = AICL_RERUN_TIME_CFG, .mask = AICL_RERUN_TIME_MASK, .val = 0 },
	{ .addr = TYPE_C_CFG,
	  .mask = BC1P2_START_ON_CC_BIT,
	  .val = 0 },
	/* Configure VBUS for software control */
	{ .addr = OTG_CFG, .mask = OTG_EN_SRC_CFG_BIT, .val = 0 },
	/*
	 * Use VBAT to determine the recharge threshold when battery is full
	 * rather than the state of charge.
	 */
	{ .addr = CHARGE_RCHG_SOC_THRESHOLD_CFG_REG,
	  .mask = CHARGE_RCHG_SOC_THRESHOLD_CFG_MASK,
	  .val = 98 },
	/* Enable charging */
	{ .addr = CHARGING_ENABLE_CMD,
	  .mask = CHARGING_ENABLE_CMD_BIT,
	  .val = CHARGING_ENABLE_CMD_BIT },
	/* Enable BC1.2 source detect; leave HVDCP disabled until PD window expires */
	{ .addr = USBIN_OPTIONS_1_CFG,
	  .mask = HVDCP_AUTH_ALG_EN_CFG_BIT | HVDCP_AUTONOMOUS_MODE_EN_CFG_BIT |
		  BC1P2_SRC_DETECT_BIT | HVDCP_EN_BIT,
	  .val = BC1P2_SRC_DETECT_BIT },
	/* Cap QC2.0 boost at 9V for safe single-PMIC buck thermal margin */
	{ .addr = HVDCP_PULSE_COUNT_MAX,
	  .mask = HVDCP_PULSE_COUNT_MAX_QC2_MASK,
	  .val = HVDCP_PULSE_COUNT_MAX_QC2_9V },
	/* Allow 5V to 12V VBUS range (supports 9V PD and 5-9V PPS) */
	{ .addr = USBIN_ADAPTER_ALLOW_CFG,
	  .mask = USBIN_ADAPTER_ALLOW_MASK,
	  .val = USBIN_ADAPTER_ALLOW_5V_TO_12V },
	{ .addr = USBIN_ADAPTER_ALLOW_OVERRIDE,
	  .mask = 0xff,
	  .val = FORCE_NULL },
	/* Default to high-current USB mode, adjusted dynamically on plug-in */
	{ .addr = USBIN_ICL_OPTIONS,
	  .mask = USBIN_MODE_CHG_BIT,
	  .val = USBIN_MODE_CHG_BIT },
	{ .addr = CMD_ICL_OVERRIDE,
	  .mask = ICL_OVERRIDE_BIT,
	  .val = 0 },
	{ .addr = USBIN_LOAD_CFG,
	  .mask = ICL_OVERRIDE_AFTER_APSD_BIT,
	  .val = 0 },
	/* Disable watchdog */
	{ .addr = SNARL_BARK_BITE_WD_CFG, .mask = 0xff, .val = 0 },
	{ .addr = WD_CFG,
	  .mask = WATCHDOG_TRIGGER_AFP_EN_BIT | WDOG_TIMER_EN_ON_PLUGIN_BIT |
		  BARK_WDOG_INT_EN_BIT,
	  .val = 0 },
	/*
	 * Enable Automatic Input Current Limit without suspend-on-collapse so
	 * high-current PD step-ups do not trip USBIN collapse suspend.
	 */
	{ .addr = USBIN_AICL_OPTIONS_CFG,
	  .mask = USBIN_AICL_PERIODIC_RERUN_EN_BIT | USBIN_AICL_ADC_EN_BIT |
		  USBIN_AICL_EN_BIT | SUSPEND_ON_COLLAPSE_USBIN_BIT,
	  .val = USBIN_AICL_PERIODIC_RERUN_EN_BIT | USBIN_AICL_EN_BIT },
};

static int smb5_write_seq(struct smb5_chip *chip, const struct smb5_register *seq,
			  size_t len, const char *tag)
{
	size_t i;
	int rc;

	for (i = 0; i < len; i++) {
		dev_dbg(chip->dev, "%s %zu: Writing 0x%02x to 0x%02x\n",
			tag, i, seq[i].val, seq[i].addr);
		rc = regmap_update_bits(chip->regmap, chip->base + seq[i].addr,
					seq[i].mask, seq[i].val);
		if (rc < 0)
			return dev_err_probe(chip->dev, rc,
					     "%s: %s command %zu failed\n",
					     __func__, tag, i);
	}

	return 0;
}

static int smb5_init_hw(struct smb5_chip *chip)
{
	int rc;

	if (!chip->has_typec_supply) {
		rc = smb5_write_seq(chip, smb5_typec_init_seq,
				    ARRAY_SIZE(smb5_typec_init_seq), "typec");
		if (rc < 0)
			return rc;
	}

	return smb5_write_seq(chip, smb5_init_seq, ARRAY_SIZE(smb5_init_seq),
			      "init");
}

static int smb5_init_irq(struct smb5_chip *chip, int *irq, const char *name,
			 irqreturn_t (*handler)(int irq, void *data))
{
	int irqnum;
	int rc;

	irqnum = platform_get_irq_byname(to_platform_device(chip->dev), name);
	if (irqnum < 0)
		return irqnum;

	rc = devm_request_threaded_irq(chip->dev, irqnum, NULL, handler,
				       IRQF_ONESHOT, name, chip);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc, "Couldn't request irq %s\n",
				     name);

	if (irq)
		*irq = irqnum;

	return 0;
}

static const enum power_supply_property smb5_gauge_ext_props[] = {
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static int smb5_gauge_ext_get(struct power_supply *psy,
			      const struct power_supply_ext *ext, void *data,
			      enum power_supply_property psp,
			      union power_supply_propval *val)
{
	struct smb5_chip *chip = data;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return smb5_get_charge_behaviour(chip, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		mutex_lock(&chip->lock);
		val->intval = smb5_start_thr(chip);
		mutex_unlock(&chip->lock);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		mutex_lock(&chip->lock);
		val->intval = chip->end_thr;
		mutex_unlock(&chip->lock);
		return 0;
	default:
		return -EINVAL;
	}
}

static int smb5_gauge_ext_set(struct power_supply *psy,
			      const struct power_supply_ext *ext, void *data,
			      enum power_supply_property psp,
			      const union power_supply_propval *val)
{
	struct smb5_chip *chip = data;
	bool keep_polling = false;
	int usb_online = 0;
	int rc = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		rc = smb5_set_charge_behaviour(chip, val->intval);
		if (!rc)
			power_supply_changed(psy);
		return rc;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		mutex_lock(&chip->lock);
		if (val->intval < 1 || val->intval > 100 ||
		    (chip->start_thr && val->intval <= chip->start_thr)) {
			rc = -EINVAL;
		} else {
			chip->end_thr = val->intval;
			rc = smb5_apply_fcc_locked(chip);
			keep_polling = !smb5_inhibited_locked(chip) ||
				       chip->end_thr < 100;
		}
		mutex_unlock(&chip->lock);
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		mutex_lock(&chip->lock);
		if (val->intval < 0 || val->intval >= chip->end_thr) {
			rc = -EINVAL;
		} else {
			chip->start_thr = val->intval;
			rc = smb5_apply_fcc_locked(chip);
			keep_polling = !smb5_inhibited_locked(chip) ||
				       chip->end_thr < 100;
		}
		mutex_unlock(&chip->lock);
		break;
	default:
		return -EINVAL;
	}

	if (!rc) {
		if (!keep_polling)
			cancel_delayed_work_sync(&chip->thermal_work);
		else if (!smb5_get_prop_usb_online(chip, &usb_online) && usb_online)
			mod_delayed_work(system_percpu_wq, &chip->thermal_work,
					 msecs_to_jiffies(SMB5_THERMAL_POLL_MS));
		power_supply_changed(chip->chg_psy);
		power_supply_changed(psy);
	}

	return rc;
}

static int smb5_gauge_ext_is_writeable(struct power_supply *psy,
				       const struct power_supply_ext *ext,
				       void *data,
				       enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		return 1;
	default:
		return 0;
	}
}

static const struct power_supply_ext smb5_gauge_ext = {
	.name = "qcom-smb5",
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
	.properties = smb5_gauge_ext_props,
	.num_properties = ARRAY_SIZE(smb5_gauge_ext_props),
	.get_property = smb5_gauge_ext_get,
	.set_property = smb5_gauge_ext_set,
	.property_is_writeable = smb5_gauge_ext_is_writeable,
};

static void smb5_put_gauge(void *data)
{
	power_supply_put(data);
}

static void smb5_unregister_gauge_ext(void *data)
{
	power_supply_unregister_extension(data, &smb5_gauge_ext);
}

static int smb5_probe(struct platform_device *pdev)
{
	struct power_supply_config supply_config = {};
	struct power_supply_desc *desc;
	struct smb5_chip *chip;
	u32 fv_uv, fv_raw;
	int rc, irq;

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &pdev->dev;
	chip->name = pdev->name;
	chip->chip_data = device_get_match_data(chip->dev);
	if (!chip->chip_data)
		return -EINVAL;
	chip->end_thr = 100;
	mutex_init(&chip->lock);
	chip->has_typec_supply = of_property_present(chip->dev->of_node,
						     "power-supplies");
	chip->plugin_jiffies = jiffies;

	if (of_property_present(chip->dev->of_node, "fuel-gauge")) {
		struct power_supply *gauge;

		gauge = power_supply_get_by_reference(dev_fwnode(chip->dev),
						      "fuel-gauge");
		if (IS_ERR_OR_NULL(gauge))
			return dev_err_probe(chip->dev,
					     gauge ? PTR_ERR(gauge) : -EPROBE_DEFER,
					     "cannot get fuel gauge\n");

		rc = devm_add_action_or_reset(chip->dev, smb5_put_gauge, gauge);
		if (rc)
			return rc;

		chip->gauge = gauge;
		chip->gauge_supplicant[0] = (char *)gauge->desc->name;
		supply_config.supplied_to = chip->gauge_supplicant;
		supply_config.num_supplicants = 1;
	}

	chip->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!chip->regmap)
		return dev_err_probe(chip->dev, -ENODEV,
				     "failed to locate the regmap\n");

	rc = device_property_read_u32(chip->dev, "reg", &chip->base);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't read base address\n");

	chip->mid_v_chan = devm_iio_channel_get(chip->dev, "mid_chg");
	if (IS_ERR(chip->mid_v_chan)) {
		if (PTR_ERR(chip->mid_v_chan) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_dbg(chip->dev,
			"mid_chg IIO unavailable (%pe), falling back to usb_in_v_div_16\n",
			chip->mid_v_chan);
		chip->mid_v_chan = NULL;
	}

	chip->usb_in_v_chan = devm_iio_channel_get(chip->dev, "usb_in_v_div_16");
	if (IS_ERR(chip->usb_in_v_chan)) {
		if (PTR_ERR(chip->usb_in_v_chan) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		if (!chip->mid_v_chan)
			return dev_err_probe(chip->dev,
					     PTR_ERR(chip->usb_in_v_chan),
					     "Couldn't get usb_in_v_div_16 IIO channel\n");
		chip->usb_in_v_chan = NULL;
	}

	chip->usb_in_i_chan = devm_iio_channel_get(chip->dev, "usb_in_i_uv");
	if (IS_ERR(chip->usb_in_i_chan))
		return dev_err_probe(chip->dev, PTR_ERR(chip->usb_in_i_chan),
				     "Couldn't get usb_in_i_uv IIO channel\n");

	chip->chg_temp_chan = devm_iio_channel_get(chip->dev, "chg_temp");
	if (IS_ERR(chip->chg_temp_chan)) {
		if (PTR_ERR(chip->chg_temp_chan) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_dbg(chip->dev, "chg_temp IIO unavailable (%pe), using thermal zone fallback\n",
			chip->chg_temp_chan);
		chip->chg_temp_chan = NULL;
	}

	rc = smb5_init_hw(chip);
	if (rc < 0)
		return rc;

	supply_config.drv_data = chip;
	supply_config.fwnode = dev_fwnode(&pdev->dev);

	desc = devm_kzalloc(chip->dev, sizeof(smb5_psy_desc), GFP_KERNEL);
	if (!desc)
		return -ENOMEM;
	memcpy(desc, &smb5_psy_desc, sizeof(smb5_psy_desc));
	desc->name = devm_kasprintf(chip->dev, GFP_KERNEL, "%s-charger",
				    chip->chip_data->name);
	if (!desc->name)
		return -ENOMEM;

	chip->chg_psy = devm_power_supply_register(chip->dev, desc, &supply_config);
	if (IS_ERR(chip->chg_psy))
		return dev_err_probe(chip->dev, PTR_ERR(chip->chg_psy),
				     "failed to register power supply\n");

	rc = power_supply_get_battery_info(chip->chg_psy, &chip->batt_info);
	if (rc)
		return dev_err_probe(chip->dev, rc, "Failed to get battery info\n");

	if (chip->batt_info->constant_charge_current_max_ua > 0)
		chip->max_fcc_ua = clamp_t(u32,
					   chip->batt_info->constant_charge_current_max_ua,
					   SDP_CURRENT_UA,
					   chip->chip_data->max_fcc_ua);
	else
		chip->max_fcc_ua = min_t(u32, 3000000, chip->chip_data->max_fcc_ua);
	chip->user_fcc_ua = chip->max_fcc_ua;

	rc = devm_delayed_work_autocancel(chip->dev, &chip->status_change_work,
					  smb5_status_change_work);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to init status change work\n");

	rc = devm_delayed_work_autocancel(chip->dev, &chip->thermal_work,
					  smb5_thermal_work);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to init thermal work\n");

	fv_uv = chip->batt_info->voltage_max_design_uv;
	if (fv_uv < PM8150B_FV_MIN_UV || fv_uv > PM8150B_FV_MAX_UV)
		fv_uv = 4400000;
	fv_raw = (fv_uv - PM8150B_FV_MIN_UV) / PM8150B_FV_STEP_UV;
	rc = regmap_update_bits(chip->regmap, chip->base + FLOAT_VOLTAGE_CFG,
				FLOAT_VOLTAGE_SETTING_MASK, fv_raw);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc, "Couldn't set vbat max\n");

	mutex_lock(&chip->lock);
	rc = smb5_apply_fcc_locked(chip);
	mutex_unlock(&chip->lock);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc, "Couldn't set initial FCC\n");

	if (chip->gauge) {
		rc = power_supply_register_extension(chip->gauge, &smb5_gauge_ext,
						     chip->dev, chip);
		if (rc)
			return dev_err_probe(chip->dev, rc,
					     "failed to extend fuel gauge\n");

		rc = devm_add_action_or_reset(chip->dev, smb5_unregister_gauge_ext,
					      chip->gauge);
		if (rc)
			return rc;
	}

	chip->psy_nb.notifier_call = smb5_psy_notifier;
	rc = power_supply_reg_notifier(&chip->psy_nb);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Failed to register psy notifier\n");
	rc = devm_add_action_or_reset(chip->dev, smb5_unreg_psy_notifier, chip);
	if (rc < 0)
		return rc;

	rc = smb5_init_irq(chip, &irq, "bat-ov", smb5_handle_batt_overvoltage);
	if (rc < 0)
		return rc;

	rc = smb5_init_irq(chip, &chip->cable_irq, "usbin-plugin",
			   smb5_handle_usb_plugin);
	if (rc < 0)
		return rc;

	rc = smb5_init_irq(chip, &irq, "usbin-icl-change",
			   smb5_handle_usb_icl_change);
	if (rc < 0)
		return rc;

	rc = smb5_init_irq(chip, &irq, "wdog-bark", smb5_handle_wdog_bark);
	if (rc < 0)
		return rc;

	rc = dev_pm_set_wake_irq(chip->dev, chip->cable_irq);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc, "Couldn't set wake irq\n");

	platform_set_drvdata(pdev, chip);

	/* Initialise charger state */
	schedule_delayed_work(&chip->status_change_work, 0);

	return 0;
}

static const struct smb5_chip_data pm6150_chip_data = {
	.name = "pm6150",
	.thermal_zone = "pm6150-thermal",
	.max_fcc_ua = PM6150_MAX_FCC_UA,
};

static const struct smb5_chip_data pm8150b_chip_data = {
	.name = "pm8150b",
	.thermal_zone = "pm8150b-thermal",
	.max_fcc_ua = SMB5_MAX_FCC_UA,
};

static const struct of_device_id smb5_match_id_table[] = {
	{ .compatible = "qcom,pm6150-charger", .data = &pm6150_chip_data },
	{ .compatible = "qcom,pm8150b-charger", .data = &pm8150b_chip_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, smb5_match_id_table);

static struct platform_driver qcom_spmi_smb5 = {
	.probe = smb5_probe,
	.driver = {
		.name = "qcom-pm8150b-charger",
		.of_match_table = smb5_match_id_table,
	},
};

module_platform_driver(qcom_spmi_smb5);

MODULE_AUTHOR("Caleb Connolly <caleb.connolly@linaro.org>");
MODULE_DESCRIPTION("Qualcomm SMB5 Charger Driver");
MODULE_IMPORT_NS("IIO_CONSUMER");
MODULE_LICENSE("GPL");
