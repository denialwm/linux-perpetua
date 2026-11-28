// SPDX-License-Identifier: GPL-2.0
// BQ256XX Battery Charger Driver
// Copyright (C) 2020 Texas Instruments Incorporated - http://www.ti.com/

#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/lockdep.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/suspend.h>
#include <linux/types.h>
#include <linux/usb/phy.h>
#include <linux/device.h>
#include <linux/extcon-provider.h>
#include <linux/moduleparam.h>
#include <linux/slab.h>
#include <linux/acpi.h>
#include <linux/workqueue.h>

#define BQ256XX_MANUFACTURER "Texas Instruments"

#define BQ256XX_INPUT_CURRENT_LIMIT		0x00
#define BQ256XX_CHARGER_CONTROL_0		0x01
#define BQ256XX_CHARGE_CURRENT_LIMIT		0x02
#define BQ256XX_PRECHG_AND_TERM_CURR_LIM	0x03
#define BQ256XX_BATTERY_VOLTAGE_LIMIT		0x04
#define BQ256XX_CHARGER_CONTROL_1		0x05
#define BQ256XX_CHARGER_CONTROL_2		0x06
#define BQ256XX_CHARGER_CONTROL_3		0x07
#define BQ256XX_CHARGER_STATUS_0		0x08
#define BQ256XX_CHARGER_STATUS_1		0x09
#define BQ256XX_CHARGER_STATUS_2		0x0a
#define BQ256XX_PART_INFORMATION		0x0b
#define BQ256XX_CHARGER_CONTROL_4		0x0c
#define SGM41542_CHARGER_CONTROL_F		0x0f

#define BQ256XX_IINDPM_MASK		GENMASK(4, 0)
#define BQ256XX_IINDPM_STEP_uA		100000
#define BQ256XX_IINDPM_OFFSET_uA	100000
#define BQ256XX_IINDPM_MIN_uA		100000
#define BQ256XX_IINDPM_MAX_uA		3200000
#define BQ256XX_IINDPM_DEF_uA		2400000
/* SGM41542: the last code means 3.8 A, not the next 100 mA step */
#define SGM41542_IINDPM_MAX_uA		3100000
#define SGM41542_IINDPM_CODE_3P8A	0x1f
#define SGM41542_IINDPM_3P8A_uA		3800000

#define BQ256XX_TS_IGNORE		BIT(6)
#define BQ256XX_TS_IGNORE_SHIFT		6

#define BQ256XX_VINDPM_MASK		GENMASK(3, 0)
#define BQ256XX_VINDPM_STEP_uV		100000
#define BQ256XX_VINDPM_OFFSET_uV	3900000
#define BQ256XX_VINDPM_MIN_uV		3900000
#define BQ256XX_VINDPM_MAX_uV		5400000
#define BQ256XX_VINDPM_DEF_uV		4500000

#define BQ256XX_VBATREG_MASK		GENMASK(7, 3)
#define BQ2560X_VBATREG_STEP_uV		32000
#define BQ2560X_VBATREG_OFFSET_uV	3856000
#define BQ2560X_VBATREG_MIN_uV		3856000
#define BQ2560X_VBATREG_MAX_uV		4624000
#define BQ2560X_VBATREG_DEF_uV		4208000
#define BQ25601D_VBATREG_OFFSET_uV	3847000
#define BQ25601D_VBATREG_MIN_uV		3847000
#define BQ25601D_VBATREG_MAX_uV		4615000
#define BQ25601D_VBATREG_DEF_uV		4199000
#define BQ2561X_VBATREG_STEP_uV		10000
#define BQ25611D_VBATREG_MIN_uV		3494000
#define BQ25611D_VBATREG_MAX_uV		4510000
#define BQ25611D_VBATREG_DEF_uV		4190000
#define BQ25618_VBATREG_MIN_uV		3504000
#define BQ25618_VBATREG_MAX_uV		4500000
#define BQ25618_VBATREG_DEF_uV		4200000
#define BQ256XX_VBATREG_BIT_SHIFT	3
/* SGM41542: as BQ2560X, but code 15 is 4.352 V, and REG0F tunes it */
#define SGM41542_VBATREG_CODE_SPECIAL	15
#define SGM41542_VBATREG_SPECIAL_uV	4352000
#define SGM41542_VBATREG_CODE_MAX	24
#define SGM41542_VREG_FT_MASK		GENMASK(7, 6)
#define SGM41542_VREG_FT_SHIFT		6
#define SGM41542_VREG_FT_NUM		4
#define SGM41542_VREG_FT_DN_8mV		2
#define SGM41542_VREG_FT_DN_16mV	3
#define SGM41542_VRECHARGE_200mV	BIT(0)
#define SGM41542_CHARGER_CONTROL_D	0x0d
#define SGM41542_JEITA_EN		BIT(0)
#define SGM41542_VINDPM_OS_MASK		GENMASK(1, 0)
#define BQ2561X_VBATREG_THRESH		0x8
#define BQ25611D_VBATREG_THRESH_uV	4290000
#define BQ25618_VBATREG_THRESH_uV	4300000

#define BQ256XX_CHG_CONFIG_MASK		BIT(4)
#define BQ256XX_CHG_CONFIG_BIT_SHIFT	4

#define BQ256XX_ITERM_MASK		GENMASK(3, 0)
#define BQ256XX_ITERM_STEP_uA		60000
#define BQ256XX_ITERM_OFFSET_uA		60000
#define BQ256XX_ITERM_MIN_uA		60000
#define BQ256XX_ITERM_MAX_uA		780000
#define BQ256XX_ITERM_DEF_uA		180000
#define BQ25618_ITERM_STEP_uA		20000
#define BQ25618_ITERM_OFFSET_uA		20000
#define BQ25618_ITERM_MIN_uA		20000
#define BQ25618_ITERM_MAX_uA		260000
#define BQ25618_ITERM_DEF_uA		60000

#define BQ256XX_IPRECHG_MASK		GENMASK(7, 4)
#define BQ256XX_IPRECHG_STEP_uA		60000
#define BQ256XX_IPRECHG_OFFSET_uA	60000
#define BQ256XX_IPRECHG_MIN_uA		60000
#define BQ256XX_IPRECHG_MAX_uA		780000
#define BQ256XX_IPRECHG_DEF_uA		180000
#define BQ25618_IPRECHG_STEP_uA		20000
#define BQ25618_IPRECHG_OFFSET_uA	20000
#define BQ25618_IPRECHG_MIN_uA		20000
#define BQ25618_IPRECHG_MAX_uA		260000
#define BQ25618_IPRECHG_DEF_uA		40000
#define BQ256XX_IPRECHG_BIT_SHIFT	4

#define BQ256XX_ICHG_MASK		GENMASK(5, 0)
#define BQ256XX_ICHG_STEP_uA		60000
#define BQ256XX_ICHG_MIN_uA		0
#define BQ256XX_ICHG_MAX_uA		3000000
#define BQ2560X_ICHG_DEF_uA		2040000
#define BQ25611D_ICHG_DEF_uA		1020000
#define BQ25618_ICHG_STEP_uA		20000
#define BQ25618_ICHG_MIN_uA		0
#define BQ25618_ICHG_MAX_uA		1500000
#define BQ25618_ICHG_DEF_uA		340000
#define BQ25618_ICHG_THRESH		0x3c
#define BQ25618_ICHG_THRESH_uA		1180000

#define BQ256XX_VBUS_STAT_MASK		GENMASK(7, 5)
#define BQ256XX_VBUS_STAT_NO_INPUT	0
#define BQ256XX_VBUS_STAT_USB_SDP	BIT(5)
#define BQ256XX_VBUS_STAT_USB_CDP	BIT(6)
#define BQ256XX_VBUS_STAT_USB_DCP	(BIT(6) | BIT(5))
#define BQ256XX_VBUS_STAT_USB_OTG	(BIT(7) | BIT(6) | BIT(5))
#define BQ256XX_VBUS_STAT_UNKNOWN	(BIT(7) | BIT(5))
#define BQ256XX_VBUS_STAT_NONSTANDARD	(BIT(7) | BIT(6))

#define BQ256XX_IINDET_EN		BIT(7)

/* CHARGER_STATUS_2: mask the INT pulse on entering/leaving input DPM */
#define BQ256XX_VINDPM_INT_MASK		BIT(1)
#define BQ256XX_IINDPM_INT_MASK		BIT(0)

/* Input current limits per adapter type, as Motorola's charger policy */
#define BQ256XX_NO_INPUT_CURRENT_uA	100000
#define BQ256XX_SDP_CURRENT_uA		500000
#define BQ256XX_CDP_CURRENT_uA		1500000
#define BQ256XX_DCP_CURRENT_uA		2000000
#define BQ256XX_TYPEC_MEDIUM_uA		1500000

/*
 * The charging policy is Motorola's, see mmi_update_charger_status(). Its table
 * starts at -20 degC. The fuel gauge cannot report less than that, which is
 * also what a disconnected sensor reads as: other than for Motorola, that
 * already counts as too cold.
 */
#define MIN_TEMP_C			-20
#define HYSTERESIS_DEGC			2
#define HYST_STEP_MV			50
#define WARM_TEMP			45
#define COOL_TEMP			0
#define TAPER_COUNT			2
#define TAPER_DROP_MA			100
#define MMI_TEMP_ZONE_CELLS		4

#define MAX_NUM_TEMP_ZONE		10
enum mmi_temp_zones {
	ZONE_FIRST = 0,
	/* states 0-9 are reserved for zones */
	ZONE_LAST = MAX_NUM_TEMP_ZONE + ZONE_FIRST - 1,
	ZONE_HOT,
	ZONE_COLD,
	ZONE_NONE,
};

struct mmi_temp_zone {
	int temp_c;
	int norm_mv;
	int fcc_max_ma;
	int fcc_norm_ma;
};

enum mmi_chrg_step {
	STEP_MAX,
	STEP_NORM,
	STEP_FULL,
	STEP_FLOAT,
	STEP_STOP,
	STEP_NONE,
};

/* Motorola's charger heartbeat: 5 s while charging, 100 s otherwise */
#define BQ256XX_POLL_ONLINE_MS		5000
#define BQ256XX_POLL_OFFLINE_MS		100000
#define BQ256XX_POLL_RETRY_MS		2000
#define BQ256XX_DETECT_POLL_MS		100
#define BQ256XX_DETECT_TIMEOUT_MS	3000
/* This many failed readings in a row stop charging */
#define BQ256XX_MAX_FAILURES		3
#define BQ256XX_STOP_TRIES		3

#define BQ256XX_CHRG_STAT_MASK		GENMASK(4, 3)
#define BQ256XX_CHRG_STAT_NOT_CHRGING	0
#define BQ256XX_CHRG_STAT_PRECHRGING	BIT(3)
#define BQ256XX_CHRG_STAT_FAST_CHRGING	BIT(4)
#define BQ256XX_CHRG_STAT_CHRG_TERM	(BIT(4) | BIT(3))

#define BQ256XX_PG_STAT_MASK		BIT(2)
#define BQ256XX_WDT_FAULT_MASK		BIT(7)
#define BQ256XX_CHRG_FAULT_MASK		GENMASK(5, 4)
#define BQ256XX_CHRG_FAULT_NORMAL	0
#define BQ256XX_CHRG_FAULT_INPUT	BIT(4)
#define BQ256XX_CHRG_FAULT_THERM	BIT(5)
#define BQ256XX_CHRG_FAULT_CST_EXPIRE	(BIT(5) | BIT(4))
#define BQ256XX_BAT_FAULT_MASK		BIT(3)
#define BQ256XX_NTC_FAULT_MASK		GENMASK(2, 0)
#define BQ256XX_NTC_FAULT_WARM		BIT(1)
#define BQ256XX_NTC_FAULT_COOL		(BIT(1) | BIT(0))
#define BQ256XX_NTC_FAULT_COLD		(BIT(2) | BIT(0))
#define BQ256XX_NTC_FAULT_HOT		(BIT(2) | BIT(1))

#define BQ256XX_NUM_WD_VAL	4
#define BQ256XX_EN_TERM		BIT(7)
#define BQ256XX_EN_TIMER	BIT(3)
#define BQ256XX_WATCHDOG_MASK	GENMASK(5, 4)
#define BQ256XX_WATCHDOG_MAX	1600000
#define BQ256XX_WATCHDOG_DIS	0
#define BQ256XX_WDT_BIT_SHIFT	4

#define BQ256XX_REG_RST		BIT(7)

/**
 * struct bq256xx_init_data -
 * @ichg: fast charge current
 * @iindpm: input current limit
 * @vbatreg: charge voltage
 * @iterm: termination current
 * @iprechg: precharge current
 * @vindpm: input voltage limit
 * @ichg_max: maximum fast charge current
 * @vbatreg_max: maximum charge voltage
 * @ts_ignore: TS_IGNORE flag
 */
struct bq256xx_init_data {
	u32 ichg;
	u32 iindpm;
	u32 vbatreg;
	u32 iterm;
	u32 iprechg;
	u32 vindpm;
	u32 ichg_max;
	u32 vbatreg_max;
	bool ts_ignore;
};

/**
 * struct bq256xx_state -
 * @vbus_stat: VBUS status according to BQ256XX_CHARGER_STATUS_0
 * @chrg_stat: charging status according to BQ256XX_CHARGER_STATUS_0
 * @online: PG status according to BQ256XX_CHARGER_STATUS_0
 *
 * @wdt_fault: watchdog fault according to BQ256XX_CHARGER_STATUS_1
 * @bat_fault: battery fault according to BQ256XX_CHARGER_STATUS_1
 * @chrg_fault: charging fault according to BQ256XX_CHARGER_STATUS_1
 * @ntc_fault: TS fault according to BQ256XX_CHARGER_STATUS_1
 */
struct bq256xx_state {
	u8 vbus_stat;
	u8 chrg_stat;
	bool online;

	u8 wdt_fault;
	u8 bat_fault;
	u8 chrg_fault;
	u8 ntc_fault;
};

enum bq256xx_id {
	BQ25600,
	BQ25600D,
	BQ25601,
	BQ25601D,
	BQ25618,
	BQ25619,
	BQ25611D,
	SGM41542,
};

/**
 * struct mmi_charger - what Motorola's charging policy works with
 * @temp_zones: up to which temperature, up to which voltage (0: the maximum)
 *	with which current, and with which current above that voltage
 * @num_temp_zones: number of those
 * @max_fv_mv: maximum charge voltage
 * @max_fcc_ma: maximum charge current
 * @chrg_iterm: the battery is full when the current tapered to this
 * @batt_mv: battery voltage
 * @batt_ma: battery current, negative while charging
 * @batt_soc: battery charge in percent
 * @batt_temp: battery temperature in degrees C
 * @pres_temp_zone: index of the temperature zone, or an enum mmi_temp_zones
 * @temp_zone: that temperature zone
 * @pres_chrg_step: enum mmi_chrg_step
 * @chrg_taper_cnt: readings in a row with a tapered current
 * @fcc_ma: charge current programmed last, 0 if charging was off
 * @target_fv: charge voltage to program
 * @target_fcc: charge current to program, negative to turn charging off
 * @taper_kickoff: start over counting @chrg_taper_cnt
 * @charging_reset: turn charging off and on again
 * @full_charged: the battery is full
 */
struct mmi_charger {
	struct mmi_temp_zone temp_zones[MAX_NUM_TEMP_ZONE];
	int num_temp_zones;
	int max_fv_mv;
	int max_fcc_ma;
	int chrg_iterm;

	int batt_mv;
	int batt_ma;
	int batt_soc;
	int batt_temp;

	int pres_temp_zone;
	struct mmi_temp_zone *temp_zone;
	enum mmi_chrg_step pres_chrg_step;

	int chrg_taper_cnt;
	int fcc_ma;

	int target_fv;
	int target_fcc;
	bool taper_kickoff;
	bool charging_reset;
	bool full_charged;
};

/**
 * struct bq256xx_device -
 * @client: i2c client structure
 * @dev: device structure
 * @charger: power supply registered for the charger
 * @lock: protects the fields below and the register sequences
 * @regmap: register map structure
 *
 * @usb2_phy: usb_phy identifier
 * @usb3_phy: usb_phy identifier
 * @usb_nb: notifier block
 * @usb_work: usb work queue
 * @usb_event: usb_event code
 *
 * @model_name: i2c name string
 *
 * @init_data: initialization data
 * @chip_info: device variant information
 * @state: device status and faults
 * @watchdog_timer: watchdog timer value in milliseconds
 *
 * @work: reads the charger and the battery and updates the settings
 * @ready: the charger is set up, updates may run
 * @quiesced: the driver is going away, no more updates
 * @detect_boot: the adapter was there before the driver: detect it again
 * @detect_rerun: the adapter detection was run a second time
 * @detect_done: it ended, or took too long
 * @sdp_seen: the adapter was detected as a USB host since it was connected
 * @detect_timeout: when to stop waiting for that
 *
 * @supervised: charge only while watching the battery's temperature
 * @battery: the battery's firmware node, shared with its fuel gauge
 * @ce_gpio: optional charge enable pin
 * @pm_nb: refuses to sleep with a charger
 * @suspended: the system is (going) asleep: no charging
 * @awake: the wakeup source is held
 * @off_verified: charging was found to be off after turning it off
 * @failures: rounds in a row without a battery temperature, whatever failed
 * @mmi: charging policy
 * @edev: tells when USB may start
 * @usb_started: it may
 *
 * @ichg: fast charge current to program
 * @vbatreg: charge voltage to program
 * @iprechg: precharge current to program
 * @iterm: termination current to program
 * @wd_reg_val: watchdog setting to program
 * @user_ichg: charge current limit set by userspace
 * @user_vbatreg: charge voltage limit set by userspace
 * @user_iindpm: input current limit set by userspace
 * @user_disabled: userspace turned charging off
 */
struct bq256xx_device {
	struct i2c_client *client;
	struct device *dev;
	struct power_supply *charger;
	struct mutex lock;
	struct regmap *regmap;

	struct usb_phy *usb2_phy;
	struct usb_phy *usb3_phy;
	struct notifier_block usb_nb;
	struct work_struct usb_work;
	unsigned long usb_event;

	char model_name[I2C_NAME_SIZE];

	struct bq256xx_init_data init_data;
	const struct bq256xx_chip_info *chip_info;
	struct bq256xx_state state;
	int watchdog_timer;

	struct delayed_work work;
	bool ready;
	bool quiesced;
	bool detect_boot;
	bool detect_rerun;
	bool detect_done;
	bool sdp_seen;
	unsigned long detect_timeout;

	bool supervised;
	struct fwnode_handle *battery;
	struct gpio_desc *ce_gpio;
	struct notifier_block pm_nb;
	bool suspended;
	bool awake;
	bool off_verified;
	unsigned int failures;
	struct mmi_charger mmi;
	struct extcon_dev *edev;
	bool usb_started;

	int ichg;
	int vbatreg;
	int iprechg;
	int iterm;
	unsigned int wd_reg_val;
	int user_ichg;
	int user_vbatreg;
	int user_iindpm;
	bool user_disabled;
};

/**
 * struct bq256xx_chip_info -
 * @model_id: device instance
 *
 * @bq256xx_regmap_config: regmap configuration struct
 * @bq256xx_get_ichg: pointer to instance specific get_ichg function
 * @bq256xx_get_iindpm: pointer to instance specific get_iindpm function
 * @bq256xx_get_vbatreg: pointer to instance specific get_vbatreg function
 * @bq256xx_get_iterm: pointer to instance specific get_iterm function
 * @bq256xx_get_iprechg: pointer to instance specific get_iprechg function
 * @bq256xx_get_vindpm: pointer to instance specific get_vindpm function
 *
 * @bq256xx_set_ichg: pointer to instance specific set_ichg function
 * @bq256xx_set_iindpm: pointer to instance specific set_iindpm function
 * @bq256xx_set_vbatreg: pointer to instance specific set_vbatreg function
 * @bq256xx_set_iterm: pointer to instance specific set_iterm function
 * @bq256xx_set_iprechg: pointer to instance specific set_iprechg function
 * @bq256xx_set_vindpm: pointer to instance specific set_vindpm function
 * @bq256xx_set_charge_type: pointer to instance specific set_charge_type function
 * @bq256xx_set_ts_ignore: pointer to instance specific set_ts_ignore function
 *
 * @bq256xx_def_ichg: default ichg value in microamps
 * @bq256xx_def_iindpm: default iindpm value in microamps
 * @bq256xx_def_vbatreg: default vbatreg value in microvolts
 * @bq256xx_def_iterm: default iterm value in microamps
 * @bq256xx_def_iprechg: default iprechg value in microamps
 * @bq256xx_def_vindpm: default vindpm value in microvolts
 *
 * @bq256xx_max_ichg: maximum charge current in microamps
 * @bq256xx_max_vbatreg: maximum battery regulation voltage in microvolts
 *
 * @has_usb_detect: indicates whether device has BC1.2 detection
 * @needs_supervision: without battery temperature sensing of its own, the
 *	device may only charge while the fuel gauge's reading is watched
 */
struct bq256xx_chip_info {
	int model_id;

	const struct regmap_config *bq256xx_regmap_config;

	int (*bq256xx_get_ichg)(struct bq256xx_device *bq);
	int (*bq256xx_get_iindpm)(struct bq256xx_device *bq);
	int (*bq256xx_get_vbatreg)(struct bq256xx_device *bq);
	int (*bq256xx_get_iterm)(struct bq256xx_device *bq);
	int (*bq256xx_get_iprechg)(struct bq256xx_device *bq);
	int (*bq256xx_get_vindpm)(struct bq256xx_device *bq);

	int (*bq256xx_set_ichg)(struct bq256xx_device *bq, int ichg);
	int (*bq256xx_set_iindpm)(struct bq256xx_device *bq, int iindpm);
	int (*bq256xx_set_vbatreg)(struct bq256xx_device *bq, int vbatreg);
	int (*bq256xx_set_iterm)(struct bq256xx_device *bq, int iterm);
	int (*bq256xx_set_iprechg)(struct bq256xx_device *bq, int iprechg);
	int (*bq256xx_set_vindpm)(struct bq256xx_device *bq, int vindpm);
	int (*bq256xx_set_charge_type)(struct bq256xx_device *bq, int type);
	int (*bq256xx_set_ts_ignore)(struct bq256xx_device *bq, bool ts_ignore);

	int bq256xx_def_ichg;
	int bq256xx_def_iindpm;
	int bq256xx_def_vbatreg;
	int bq256xx_def_iterm;
	int bq256xx_def_iprechg;
	int bq256xx_def_vindpm;

	int bq256xx_max_ichg;
	int bq256xx_max_vbatreg;

	bool has_usb_detect;
	bool needs_supervision;
};

static int bq256xx_watchdog_time[BQ256XX_NUM_WD_VAL] = {
	0, 40000, 80000, 1600000
};

static const int bq25611d_vbatreg_values[] = {
	3494000, 3590000, 3686000, 3790000, 3894000, 3990000, 4090000, 4140000,
	4190000
};

static const int bq25618_619_vbatreg_values[] = {
	3504000, 3600000, 3696000, 3800000, 3904000, 4000000, 4100000, 4150000,
	4200000
};

static const int bq25618_619_ichg_values[] = {
	1290000, 1360000, 1430000, 1500000
};

static int bq256xx_array_parse(int array_size, int val, const int array[])
{
	int i = 0;

	if (val < array[i])
		return i - 1;

	if (val >= array[array_size - 1])
		return array_size - 1;

	for (i = 1; i < array_size; i++) {
		if (val == array[i])
			return i;

		if (val > array[i - 1] && val < array[i])
			return i - 1;
	}
	return -EINVAL;
}

static int bq256xx_usb_notifier(struct notifier_block *nb, unsigned long val,
				void *priv)
{
	struct bq256xx_device *bq =
			container_of(nb, struct bq256xx_device, usb_nb);

	bq->usb_event = val;
	queue_work(system_power_efficient_wq, &bq->usb_work);

	return NOTIFY_OK;
}

static void bq256xx_usb_work(struct work_struct *data)
{
	struct bq256xx_device *bq =
			container_of(data, struct bq256xx_device, usb_work);

	switch (bq->usb_event) {
	case USB_EVENT_ID:
		break;
	case USB_EVENT_NONE:
		power_supply_changed(bq->charger);
		break;
	default:
		dev_err(bq->dev, "Error switching to charger mode.\n");
		break;
	}
}

static const struct reg_default bq25611d_reg_defs[] = {
	{BQ256XX_INPUT_CURRENT_LIMIT, 0x17},
	{BQ256XX_CHARGER_CONTROL_0, 0x1a},
	{BQ256XX_CHARGE_CURRENT_LIMIT, 0x91},
	{BQ256XX_PRECHG_AND_TERM_CURR_LIM, 0x12},
	{BQ256XX_BATTERY_VOLTAGE_LIMIT, 0x40},
	{BQ256XX_CHARGER_CONTROL_1, 0x9e},
	{BQ256XX_CHARGER_CONTROL_2, 0xe6},
	{BQ256XX_CHARGER_CONTROL_3, 0x4c},
	{BQ256XX_PART_INFORMATION, 0x54},
	{BQ256XX_CHARGER_CONTROL_4, 0x75},
};

static const struct reg_default bq25618_619_reg_defs[] = {
	{BQ256XX_INPUT_CURRENT_LIMIT, 0x17},
	{BQ256XX_CHARGER_CONTROL_0, 0x1a},
	{BQ256XX_CHARGE_CURRENT_LIMIT, 0x91},
	{BQ256XX_PRECHG_AND_TERM_CURR_LIM, 0x12},
	{BQ256XX_BATTERY_VOLTAGE_LIMIT, 0x40},
	{BQ256XX_CHARGER_CONTROL_1, 0x9e},
	{BQ256XX_CHARGER_CONTROL_2, 0xe6},
	{BQ256XX_CHARGER_CONTROL_3, 0x4c},
	{BQ256XX_PART_INFORMATION, 0x2c},
	{BQ256XX_CHARGER_CONTROL_4, 0x75},
};

static int bq256xx_get_state(struct bq256xx_device *bq,
				struct bq256xx_state *state)
{
	unsigned int charger_status_0;
	unsigned int charger_status_1;
	int ret;

	ret = regmap_read(bq->regmap, BQ256XX_CHARGER_STATUS_0,
						&charger_status_0);
	if (ret)
		return ret;

	ret = regmap_read(bq->regmap, BQ256XX_CHARGER_STATUS_1,
						&charger_status_1);
	if (ret)
		return ret;

	state->vbus_stat = charger_status_0 & BQ256XX_VBUS_STAT_MASK;
	state->chrg_stat = charger_status_0 & BQ256XX_CHRG_STAT_MASK;
	state->online = charger_status_0 & BQ256XX_PG_STAT_MASK;

	state->wdt_fault = charger_status_1 & BQ256XX_WDT_FAULT_MASK;
	state->bat_fault = charger_status_1 & BQ256XX_BAT_FAULT_MASK;
	state->chrg_fault = charger_status_1 & BQ256XX_CHRG_FAULT_MASK;
	state->ntc_fault = charger_status_1 & BQ256XX_NTC_FAULT_MASK;

	return 0;
}

static int bq256xx_set_charge_type(struct bq256xx_device *bq, int type)
{
	int chg_config = 0;

	switch (type) {
	case POWER_SUPPLY_CHARGE_TYPE_NONE:
		chg_config = 0x0;
		break;
	case POWER_SUPPLY_CHARGE_TYPE_TRICKLE:
	case POWER_SUPPLY_CHARGE_TYPE_FAST:
		chg_config = 0x1;
		break;
	default:
		return -EINVAL;
	}

	return regmap_update_bits(bq->regmap, BQ256XX_CHARGER_CONTROL_0,
				BQ256XX_CHG_CONFIG_MASK,
				(chg_config ? 1 : 0) << BQ256XX_CHG_CONFIG_BIT_SHIFT);
}

static int bq256xx_get_ichg_curr(struct bq256xx_device *bq)
{
	unsigned int charge_current_limit;
	unsigned int ichg_reg_code;
	int ret;

	ret = regmap_read(bq->regmap, BQ256XX_CHARGE_CURRENT_LIMIT,
						&charge_current_limit);
	if (ret)
		return ret;

	ichg_reg_code = charge_current_limit & BQ256XX_ICHG_MASK;

	return ichg_reg_code * BQ256XX_ICHG_STEP_uA;
}

static int bq25618_619_get_ichg_curr(struct bq256xx_device *bq)
{
	unsigned int charge_current_limit;
	unsigned int ichg_reg_code;
	int ret;

	ret = regmap_read(bq->regmap, BQ256XX_CHARGE_CURRENT_LIMIT,
						&charge_current_limit);
	if (ret)
		return ret;

	ichg_reg_code = charge_current_limit & BQ256XX_ICHG_MASK;

	if (ichg_reg_code < BQ25618_ICHG_THRESH)
		return ichg_reg_code * BQ25618_ICHG_STEP_uA;

	return bq25618_619_ichg_values[ichg_reg_code - BQ25618_ICHG_THRESH];
}

static int bq256xx_set_ichg_curr(struct bq256xx_device *bq, int ichg)
{
	unsigned int ichg_reg_code;
	int ichg_max = bq->init_data.ichg_max;

	ichg = clamp(ichg, BQ256XX_ICHG_MIN_uA, ichg_max);
	ichg_reg_code = ichg / BQ256XX_ICHG_STEP_uA;

	return regmap_update_bits(bq->regmap, BQ256XX_CHARGE_CURRENT_LIMIT,
					BQ256XX_ICHG_MASK, ichg_reg_code);
}

static int bq25618_619_set_ichg_curr(struct bq256xx_device *bq, int ichg)
{
	int array_size = ARRAY_SIZE(bq25618_619_ichg_values);
	unsigned int ichg_reg_code;
	int ichg_max = bq->init_data.ichg_max;

	ichg = clamp(ichg, BQ25618_ICHG_MIN_uA, ichg_max);

	if (ichg <= BQ25618_ICHG_THRESH_uA) {
		ichg_reg_code = ichg / BQ25618_ICHG_STEP_uA;
	} else {
		ichg_reg_code = bq256xx_array_parse(array_size, ichg,
			bq25618_619_ichg_values) + BQ25618_ICHG_THRESH;
	}

	return regmap_update_bits(bq->regmap, BQ256XX_CHARGE_CURRENT_LIMIT,
					BQ256XX_ICHG_MASK, ichg_reg_code);
}

static int bq25618_619_get_chrg_volt(struct bq256xx_device *bq)
{
	unsigned int battery_volt_lim;
	unsigned int vbatreg_reg_code;
	int ret;

	ret = regmap_read(bq->regmap, BQ256XX_BATTERY_VOLTAGE_LIMIT,
							&battery_volt_lim);

	if (ret)
		return ret;

	vbatreg_reg_code = (battery_volt_lim & BQ256XX_VBATREG_MASK) >>
						BQ256XX_VBATREG_BIT_SHIFT;

	if (vbatreg_reg_code > BQ2561X_VBATREG_THRESH)
		return ((vbatreg_reg_code - BQ2561X_VBATREG_THRESH) *
					BQ2561X_VBATREG_STEP_uV) +
					BQ25618_VBATREG_THRESH_uV;

	return bq25618_619_vbatreg_values[vbatreg_reg_code];
}

static int bq25611d_get_chrg_volt(struct bq256xx_device *bq)
{
	unsigned int battery_volt_lim;
	unsigned int vbatreg_reg_code;
	int ret;

	ret = regmap_read(bq->regmap, BQ256XX_BATTERY_VOLTAGE_LIMIT,
							&battery_volt_lim);
	if (ret)
		return ret;

	vbatreg_reg_code = (battery_volt_lim & BQ256XX_VBATREG_MASK) >>
						BQ256XX_VBATREG_BIT_SHIFT;

	if (vbatreg_reg_code > BQ2561X_VBATREG_THRESH)
		return ((vbatreg_reg_code - BQ2561X_VBATREG_THRESH) *
					BQ2561X_VBATREG_STEP_uV) +
					BQ25611D_VBATREG_THRESH_uV;

	return bq25611d_vbatreg_values[vbatreg_reg_code];
}

static int bq2560x_get_chrg_volt(struct bq256xx_device *bq)
{
	unsigned int battery_volt_lim;
	unsigned int vbatreg_reg_code;
	int ret;

	ret = regmap_read(bq->regmap, BQ256XX_BATTERY_VOLTAGE_LIMIT,
							&battery_volt_lim);
	if (ret)
		return ret;

	vbatreg_reg_code = (battery_volt_lim & BQ256XX_VBATREG_MASK) >>
						BQ256XX_VBATREG_BIT_SHIFT;

	return (vbatreg_reg_code * BQ2560X_VBATREG_STEP_uV)
					+ BQ2560X_VBATREG_OFFSET_uV;
}

static int bq25601d_get_chrg_volt(struct bq256xx_device *bq)
{
	unsigned int battery_volt_lim;
	unsigned int vbatreg_reg_code;
	int ret;

	ret = regmap_read(bq->regmap, BQ256XX_BATTERY_VOLTAGE_LIMIT,
							&battery_volt_lim);
	if (ret)
		return ret;

	vbatreg_reg_code = (battery_volt_lim & BQ256XX_VBATREG_MASK) >>
						BQ256XX_VBATREG_BIT_SHIFT;

	return (vbatreg_reg_code * BQ2560X_VBATREG_STEP_uV)
					+ BQ25601D_VBATREG_OFFSET_uV;
}

static int bq25618_619_set_chrg_volt(struct bq256xx_device *bq, int vbatreg)
{
	int array_size = ARRAY_SIZE(bq25618_619_vbatreg_values);
	unsigned int vbatreg_reg_code;
	int vbatreg_max = bq->init_data.vbatreg_max;

	vbatreg = clamp(vbatreg, BQ25618_VBATREG_MIN_uV, vbatreg_max);

	if (vbatreg > BQ25618_VBATREG_THRESH_uV)
		vbatreg_reg_code = ((vbatreg -
		BQ25618_VBATREG_THRESH_uV) /
		(BQ2561X_VBATREG_STEP_uV)) + BQ2561X_VBATREG_THRESH;
	else {
		vbatreg_reg_code = bq256xx_array_parse(array_size, vbatreg,
						bq25618_619_vbatreg_values);
	}

	return regmap_update_bits(bq->regmap, BQ256XX_BATTERY_VOLTAGE_LIMIT,
				BQ256XX_VBATREG_MASK, vbatreg_reg_code <<
						BQ256XX_VBATREG_BIT_SHIFT);
}

static int bq25611d_set_chrg_volt(struct bq256xx_device *bq, int vbatreg)
{
	int array_size = ARRAY_SIZE(bq25611d_vbatreg_values);
	unsigned int vbatreg_reg_code;
	int vbatreg_max = bq->init_data.vbatreg_max;

	vbatreg = clamp(vbatreg, BQ25611D_VBATREG_MIN_uV, vbatreg_max);

	if (vbatreg > BQ25611D_VBATREG_THRESH_uV)
		vbatreg_reg_code = ((vbatreg -
		BQ25611D_VBATREG_THRESH_uV) /
		(BQ2561X_VBATREG_STEP_uV)) + BQ2561X_VBATREG_THRESH;
	else {
		vbatreg_reg_code = bq256xx_array_parse(array_size, vbatreg,
						bq25611d_vbatreg_values);
	}

	return regmap_update_bits(bq->regmap, BQ256XX_BATTERY_VOLTAGE_LIMIT,
				BQ256XX_VBATREG_MASK, vbatreg_reg_code <<
						BQ256XX_VBATREG_BIT_SHIFT);
}

static int bq2560x_set_chrg_volt(struct bq256xx_device *bq, int vbatreg)
{
	unsigned int vbatreg_reg_code;
	int vbatreg_max = bq->init_data.vbatreg_max;

	vbatreg = clamp(vbatreg, BQ2560X_VBATREG_MIN_uV, vbatreg_max);

	vbatreg_reg_code = (vbatreg - BQ2560X_VBATREG_OFFSET_uV) /
						BQ2560X_VBATREG_STEP_uV;

	return regmap_update_bits(bq->regmap, BQ256XX_BATTERY_VOLTAGE_LIMIT,
				BQ256XX_VBATREG_MASK, vbatreg_reg_code <<
						BQ256XX_VBATREG_BIT_SHIFT);
}

static int bq25601d_set_chrg_volt(struct bq256xx_device *bq, int vbatreg)
{
	unsigned int vbatreg_reg_code;
	int vbatreg_max = bq->init_data.vbatreg_max;

	vbatreg = clamp(vbatreg, BQ25601D_VBATREG_MIN_uV, vbatreg_max);

	vbatreg_reg_code = (vbatreg - BQ25601D_VBATREG_OFFSET_uV) /
						BQ2560X_VBATREG_STEP_uV;

	return regmap_update_bits(bq->regmap, BQ256XX_BATTERY_VOLTAGE_LIMIT,
				BQ256XX_VBATREG_MASK, vbatreg_reg_code <<
						BQ256XX_VBATREG_BIT_SHIFT);
}

/* Charge voltage for a REG04 code and a REG0F fine tuning setting */
static int sgm41542_vbatreg_uv(unsigned int code, unsigned int ft)
{
	static const int ft_uv[SGM41542_VREG_FT_NUM] = { 0, 8000, -8000, -16000 };
	int uv = BQ2560X_VBATREG_OFFSET_uV + code * BQ2560X_VBATREG_STEP_uV;

	if (code == SGM41542_VBATREG_CODE_SPECIAL)
		uv = SGM41542_VBATREG_SPECIAL_uV;

	return uv + ft_uv[ft];
}

static int sgm41542_get_chrg_volt(struct bq256xx_device *bq)
{
	unsigned int volt, ctrl;
	int ret;

	ret = regmap_read(bq->regmap, BQ256XX_BATTERY_VOLTAGE_LIMIT, &volt);
	if (ret)
		return ret;
	ret = regmap_read(bq->regmap, SGM41542_CHARGER_CONTROL_F, &ctrl);
	if (ret)
		return ret;

	return sgm41542_vbatreg_uv((volt & BQ256XX_VBATREG_MASK) >>
						BQ256XX_VBATREG_BIT_SHIFT,
				   (ctrl & SGM41542_VREG_FT_MASK) >>
						SGM41542_VREG_FT_SHIFT);
}

/*
 * As Motorola's sgm4154x_set_chrg_volt(): the voltages its policy uses are
 * fine tuned, others are rounded down.
 */
static int sgm41542_set_chrg_volt(struct bq256xx_device *bq, int vbatreg)
{
	unsigned int code, ft = 0;
	int ret;

	vbatreg = clamp_t(int, vbatreg, BQ2560X_VBATREG_OFFSET_uV,
			  bq->init_data.vbatreg_max);
	code = (vbatreg - BQ2560X_VBATREG_OFFSET_uV) / BQ2560X_VBATREG_STEP_uV;
	code = min_t(unsigned int, code, SGM41542_VBATREG_CODE_MAX);

	switch (vbatreg) {
	case 4512000:
	case 4480000:
	case 4450000:
		code++;
		ft = SGM41542_VREG_FT_DN_16mV;
		break;
	case 4200000:
		code++;
		ft = SGM41542_VREG_FT_DN_8mV;
		break;
	default:
		/* Userspace may want less than what this code stands for */
		if (code == SGM41542_VBATREG_CODE_SPECIAL &&
		    vbatreg < SGM41542_VBATREG_SPECIAL_uV)
			code--;
		break;
	}

	ret = regmap_update_bits(bq->regmap, SGM41542_CHARGER_CONTROL_F,
				 SGM41542_VREG_FT_MASK,
				 ft << SGM41542_VREG_FT_SHIFT);
	if (ret)
		return ret;

	return regmap_update_bits(bq->regmap, BQ256XX_BATTERY_VOLTAGE_LIMIT,
				  BQ256XX_VBATREG_MASK,
				  code << BQ256XX_VBATREG_BIT_SHIFT);
}

static int bq256xx_set_ts_ignore(struct bq256xx_device *bq, bool ts_ignore)
{
	return regmap_update_bits(bq->regmap, BQ256XX_INPUT_CURRENT_LIMIT,
				BQ256XX_TS_IGNORE, (ts_ignore ? 1 : 0) << BQ256XX_TS_IGNORE_SHIFT);
}

static int bq256xx_get_prechrg_curr(struct bq256xx_device *bq)
{
	unsigned int prechg_and_term_curr_lim;
	unsigned int iprechg_reg_code;
	int ret;

	ret = regmap_read(bq->regmap, BQ256XX_PRECHG_AND_TERM_CURR_LIM,
						&prechg_and_term_curr_lim);
	if (ret)
		return ret;

	iprechg_reg_code = (prechg_and_term_curr_lim & BQ256XX_IPRECHG_MASK)
						>> BQ256XX_IPRECHG_BIT_SHIFT;

	return (iprechg_reg_code * BQ256XX_IPRECHG_STEP_uA) +
						BQ256XX_IPRECHG_OFFSET_uA;
}

static int bq256xx_set_prechrg_curr(struct bq256xx_device *bq, int iprechg)
{
	unsigned int iprechg_reg_code;

	iprechg = clamp(iprechg, BQ256XX_IPRECHG_MIN_uA,
						BQ256XX_IPRECHG_MAX_uA);

	iprechg_reg_code = ((iprechg - BQ256XX_IPRECHG_OFFSET_uA) /
			BQ256XX_IPRECHG_STEP_uA) << BQ256XX_IPRECHG_BIT_SHIFT;

	return regmap_update_bits(bq->regmap, BQ256XX_PRECHG_AND_TERM_CURR_LIM,
				BQ256XX_IPRECHG_MASK, iprechg_reg_code);
}

static int bq25618_619_get_prechrg_curr(struct bq256xx_device *bq)
{
	unsigned int prechg_and_term_curr_lim;
	unsigned int iprechg_reg_code;
	int ret;

	ret = regmap_read(bq->regmap, BQ256XX_PRECHG_AND_TERM_CURR_LIM,
						&prechg_and_term_curr_lim);
	if (ret)
		return ret;

	iprechg_reg_code = (prechg_and_term_curr_lim & BQ256XX_IPRECHG_MASK)
						>> BQ256XX_IPRECHG_BIT_SHIFT;

	return (iprechg_reg_code * BQ25618_IPRECHG_STEP_uA) +
						BQ25618_IPRECHG_OFFSET_uA;
}

static int bq25618_619_set_prechrg_curr(struct bq256xx_device *bq, int iprechg)
{
	unsigned int iprechg_reg_code;

	iprechg = clamp(iprechg, BQ25618_IPRECHG_MIN_uA,
						BQ25618_IPRECHG_MAX_uA);

	iprechg_reg_code = ((iprechg - BQ25618_IPRECHG_OFFSET_uA) /
			BQ25618_IPRECHG_STEP_uA) << BQ256XX_IPRECHG_BIT_SHIFT;

	return regmap_update_bits(bq->regmap, BQ256XX_PRECHG_AND_TERM_CURR_LIM,
				BQ256XX_IPRECHG_MASK, iprechg_reg_code);
}

static int bq256xx_get_term_curr(struct bq256xx_device *bq)
{
	unsigned int prechg_and_term_curr_lim;
	unsigned int iterm_reg_code;
	int ret;

	ret = regmap_read(bq->regmap, BQ256XX_PRECHG_AND_TERM_CURR_LIM,
						&prechg_and_term_curr_lim);
	if (ret)
		return ret;

	iterm_reg_code = prechg_and_term_curr_lim & BQ256XX_ITERM_MASK;

	return (iterm_reg_code * BQ256XX_ITERM_STEP_uA) +
						BQ256XX_ITERM_OFFSET_uA;
}

static int bq256xx_set_term_curr(struct bq256xx_device *bq, int iterm)
{
	unsigned int iterm_reg_code;

	iterm = clamp(iterm, BQ256XX_ITERM_MIN_uA, BQ256XX_ITERM_MAX_uA);

	iterm_reg_code = (iterm - BQ256XX_ITERM_OFFSET_uA) /
							BQ256XX_ITERM_STEP_uA;

	return regmap_update_bits(bq->regmap, BQ256XX_PRECHG_AND_TERM_CURR_LIM,
				BQ256XX_ITERM_MASK, iterm_reg_code);
}

static int bq25618_619_get_term_curr(struct bq256xx_device *bq)
{
	unsigned int prechg_and_term_curr_lim;
	unsigned int iterm_reg_code;
	int ret;

	ret = regmap_read(bq->regmap, BQ256XX_PRECHG_AND_TERM_CURR_LIM,
						&prechg_and_term_curr_lim);
	if (ret)
		return ret;

	iterm_reg_code = prechg_and_term_curr_lim & BQ256XX_ITERM_MASK;

	return (iterm_reg_code * BQ25618_ITERM_STEP_uA) +
						BQ25618_ITERM_OFFSET_uA;
}

static int bq25618_619_set_term_curr(struct bq256xx_device *bq, int iterm)
{
	unsigned int iterm_reg_code;

	iterm = clamp(iterm, BQ25618_ITERM_MIN_uA, BQ25618_ITERM_MAX_uA);

	iterm_reg_code = (iterm - BQ25618_ITERM_OFFSET_uA) /
							BQ25618_ITERM_STEP_uA;

	return regmap_update_bits(bq->regmap, BQ256XX_PRECHG_AND_TERM_CURR_LIM,
				BQ256XX_ITERM_MASK, iterm_reg_code);
}

static int bq256xx_get_input_volt_lim(struct bq256xx_device *bq)
{
	unsigned int charger_control_2;
	unsigned int vindpm_reg_code;
	int ret;

	ret = regmap_read(bq->regmap, BQ256XX_CHARGER_CONTROL_2,
						&charger_control_2);
	if (ret)
		return ret;

	vindpm_reg_code = charger_control_2 & BQ256XX_VINDPM_MASK;

	return (vindpm_reg_code * BQ256XX_VINDPM_STEP_uV) +
						BQ256XX_VINDPM_OFFSET_uV;
}

static int bq256xx_set_input_volt_lim(struct bq256xx_device *bq, int vindpm)
{
	unsigned int vindpm_reg_code;

	vindpm = clamp(vindpm, BQ256XX_VINDPM_MIN_uV, BQ256XX_VINDPM_MAX_uV);

	vindpm_reg_code = (vindpm - BQ256XX_VINDPM_OFFSET_uV) /
						BQ256XX_VINDPM_STEP_uV;

	return regmap_update_bits(bq->regmap, BQ256XX_CHARGER_CONTROL_2,
					BQ256XX_VINDPM_MASK, vindpm_reg_code);
}

static int bq256xx_get_input_curr_lim(struct bq256xx_device *bq)
{
	unsigned int input_current_limit;
	unsigned int iindpm_reg_code;
	int ret;

	ret = regmap_read(bq->regmap, BQ256XX_INPUT_CURRENT_LIMIT,
						&input_current_limit);
	if (ret)
		return ret;

	iindpm_reg_code = input_current_limit & BQ256XX_IINDPM_MASK;

	return (iindpm_reg_code * BQ256XX_IINDPM_STEP_uA) +
						BQ256XX_IINDPM_OFFSET_uA;
}

static int bq256xx_set_input_curr_lim(struct bq256xx_device *bq, int iindpm)
{
	unsigned int iindpm_reg_code;

	iindpm = clamp(iindpm, BQ256XX_IINDPM_MIN_uA, BQ256XX_IINDPM_MAX_uA);

	iindpm_reg_code = (iindpm - BQ256XX_IINDPM_OFFSET_uA) /
							BQ256XX_IINDPM_STEP_uA;

	return regmap_update_bits(bq->regmap, BQ256XX_INPUT_CURRENT_LIMIT,
					BQ256XX_IINDPM_MASK, iindpm_reg_code);
}

/* The VINDPM range starts at 3.9 V only without the offset in REG0F */
static int sgm41542_set_input_volt_lim(struct bq256xx_device *bq, int vindpm)
{
	int ret;

	ret = regmap_update_bits(bq->regmap, SGM41542_CHARGER_CONTROL_F,
				 SGM41542_VINDPM_OS_MASK, 0);
	if (ret)
		return ret;

	return bq256xx_set_input_volt_lim(bq, vindpm);
}

static int sgm41542_get_input_curr_lim(struct bq256xx_device *bq)
{
	unsigned int val;
	int ret;

	ret = regmap_read(bq->regmap, BQ256XX_INPUT_CURRENT_LIMIT, &val);
	if (ret)
		return ret;

	if ((val & BQ256XX_IINDPM_MASK) == SGM41542_IINDPM_CODE_3P8A)
		return SGM41542_IINDPM_3P8A_uA;

	return bq256xx_get_input_curr_lim(bq);
}

static int sgm41542_set_input_curr_lim(struct bq256xx_device *bq, int iindpm)
{
	return bq256xx_set_input_curr_lim(bq,
				min(iindpm, SGM41542_IINDPM_MAX_uA));
}

static void bq256xx_charger_reset(void *data)
{
	struct bq256xx_device *bq = data;

	/*
	 * A reset turns charging on, with the chip's default limits: leave a
	 * supervised charger as it is, with charging off.
	 */
	if (!bq->supervised)
		regmap_update_bits(bq->regmap, BQ256XX_PART_INFORMATION,
				   BQ256XX_REG_RST, BQ256XX_REG_RST);

	if (!IS_ERR_OR_NULL(bq->usb2_phy))
		usb_unregister_notifier(bq->usb2_phy, &bq->usb_nb);

	if (!IS_ERR_OR_NULL(bq->usb3_phy))
		usb_unregister_notifier(bq->usb3_phy, &bq->usb_nb);

	cancel_work_sync(&bq->usb_work);
}

static void bq256xx_kick(struct bq256xx_device *bq)
{
	lockdep_assert_held(&bq->lock);

	if (bq->ready && !bq->quiesced)
		mod_delayed_work(system_freezable_power_efficient_wq,
				 &bq->work, 0);
}

/*
 * Under supervision, requests from userspace can only lower the limits or turn
 * charging off. They are kept and applied together with the battery's own.
 */
static int bq256xx_set_supervised_property(struct bq256xx_device *bq,
		enum power_supply_property prop,
		const union power_supply_propval *val)
{
	switch (prop) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		if (val->intval < 0)
			return -EINVAL;
		bq->user_iindpm = val->intval;
		break;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		if (val->intval < 0)
			return -EINVAL;
		bq->user_vbatreg = val->intval;
		break;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		if (val->intval < 0)
			return -EINVAL;
		bq->user_ichg = val->intval;
		break;

	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		switch (val->intval) {
		case POWER_SUPPLY_CHARGE_TYPE_NONE:
			bq->user_disabled = true;
			break;
		case POWER_SUPPLY_CHARGE_TYPE_TRICKLE:
		case POWER_SUPPLY_CHARGE_TYPE_FAST:
			bq->user_disabled = false;
			break;
		default:
			return -EINVAL;
		}
		break;

	default:
		return -EINVAL;
	}

	bq256xx_kick(bq);

	return 0;
}

static int bq256xx_set_charger_property(struct power_supply *psy,
		enum power_supply_property prop,
		const union power_supply_propval *val)
{
	struct bq256xx_device *bq = power_supply_get_drvdata(psy);
	int ret = -EINVAL;

	guard(mutex)(&bq->lock);

	if (bq->supervised)
		return bq256xx_set_supervised_property(bq, prop, val);

	switch (prop) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = bq->chip_info->bq256xx_set_iindpm(bq, val->intval);
		if (ret)
			return ret;
		break;

	case POWER_SUPPLY_PROP_STATUS:
		break;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = bq->chip_info->bq256xx_set_vbatreg(bq, val->intval);
		if (ret)
			return ret;
		break;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = bq->chip_info->bq256xx_set_ichg(bq, val->intval);
		if (ret)
			return ret;
		break;

	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
		ret = bq->chip_info->bq256xx_set_iprechg(bq, val->intval);
		if (ret)
			return ret;
		break;

	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		ret = bq->chip_info->bq256xx_set_iterm(bq, val->intval);
		if (ret)
			return ret;
		break;

	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		ret = bq->chip_info->bq256xx_set_vindpm(bq, val->intval);
		if (ret)
			return ret;
		break;

	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = bq->chip_info->bq256xx_set_charge_type(bq, val->intval);
		if (ret)
			return ret;
		break;

	default:
		break;
	}

	return ret;
}

static int bq256xx_get_health(struct bq256xx_device *bq,
			      const struct bq256xx_state *state)
{
	if (state->wdt_fault)
		return POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE;

	if (state->bat_fault)
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;

	switch (state->chrg_fault) {
	case BQ256XX_CHRG_FAULT_INPUT:
		return POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
	case BQ256XX_CHRG_FAULT_THERM:
		return POWER_SUPPLY_HEALTH_OVERHEAT;
	case BQ256XX_CHRG_FAULT_CST_EXPIRE:
		return POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
	default:
		break;
	}

	/* As Motorola's mmi_get_battery_health() */
	if (bq->supervised && state->online) {
		const struct mmi_charger *mmi = &bq->mmi;

		if (bq->failures >= BQ256XX_MAX_FAILURES)
			return POWER_SUPPLY_HEALTH_UNKNOWN;
		if (mmi->pres_temp_zone == ZONE_HOT)
			return POWER_SUPPLY_HEALTH_OVERHEAT;
		if (mmi->pres_temp_zone == ZONE_COLD)
			return POWER_SUPPLY_HEALTH_COLD;
		if (mmi->batt_temp >= WARM_TEMP &&
		    mmi->pres_chrg_step == STEP_STOP)
			return POWER_SUPPLY_HEALTH_OVERHEAT;
		if (mmi->batt_temp <= COOL_TEMP &&
		    mmi->pres_chrg_step == STEP_STOP)
			return POWER_SUPPLY_HEALTH_COLD;
	}

	switch (state->ntc_fault) {
	case BQ256XX_NTC_FAULT_WARM:
		return POWER_SUPPLY_HEALTH_WARM;
	case BQ256XX_NTC_FAULT_COOL:
		return POWER_SUPPLY_HEALTH_COOL;
	case BQ256XX_NTC_FAULT_COLD:
		return POWER_SUPPLY_HEALTH_COLD;
	case BQ256XX_NTC_FAULT_HOT:
		return POWER_SUPPLY_HEALTH_HOT;
	default:
		return POWER_SUPPLY_HEALTH_GOOD;
	}
}

static int bq256xx_get_charger_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct bq256xx_device *bq = power_supply_get_drvdata(psy);
	struct bq256xx_state state;
	int ret = 0;

	/* Battery limits, served here: a separate battery supply without a
	 * capacity reads as an empty second battery to userspace (UPower). */
	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = bq->init_data.ichg_max;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = bq->init_data.vbatreg_max;
		return 0;
	default:
		break;
	}

	guard(mutex)(&bq->lock);

	ret = bq256xx_get_state(bq, &state);
	if (ret)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		if (state.vbus_stat == BQ256XX_VBUS_STAT_NO_INPUT ||
		    state.vbus_stat == BQ256XX_VBUS_STAT_USB_OTG)
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (bq->supervised && bq->mmi.pres_chrg_step == STEP_FULL)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if (state.chrg_stat == BQ256XX_CHRG_STAT_NOT_CHRGING)
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		else if (state.chrg_stat == BQ256XX_CHRG_STAT_CHRG_TERM)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		break;

	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = bq256xx_get_health(bq, &state);
		break;

	case POWER_SUPPLY_PROP_USB_TYPE:
		if (bq->chip_info->has_usb_detect) {
			switch (state.vbus_stat) {
			case BQ256XX_VBUS_STAT_USB_SDP:
				val->intval = POWER_SUPPLY_USB_TYPE_SDP;
				break;
			case BQ256XX_VBUS_STAT_USB_CDP:
				val->intval = POWER_SUPPLY_USB_TYPE_CDP;
				break;
			case BQ256XX_VBUS_STAT_USB_DCP:
				val->intval = POWER_SUPPLY_USB_TYPE_DCP;
				break;
			case BQ256XX_VBUS_STAT_USB_OTG:
				val->intval = POWER_SUPPLY_USB_TYPE_ACA;
				break;
			default:
				val->intval = POWER_SUPPLY_USB_TYPE_UNKNOWN;
				break;
			}
		} else {
			switch (state.vbus_stat) {
			case BQ256XX_VBUS_STAT_USB_SDP:
				val->intval = POWER_SUPPLY_USB_TYPE_SDP;
				break;
			case BQ256XX_VBUS_STAT_USB_OTG:
				val->intval = POWER_SUPPLY_USB_TYPE_ACA;
				break;
			default:
				val->intval = POWER_SUPPLY_USB_TYPE_UNKNOWN;
				break;
			}
		}
		break;

	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		switch (state.chrg_stat) {
		case BQ256XX_CHRG_STAT_NOT_CHRGING:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_NONE;
			break;
		case BQ256XX_CHRG_STAT_PRECHRGING:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
			break;
		case BQ256XX_CHRG_STAT_FAST_CHRGING:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_FAST;
			break;
		case BQ256XX_CHRG_STAT_CHRG_TERM:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
			break;
		default:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;
		}
		break;

	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = BQ256XX_MANUFACTURER;
		break;

	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = bq->model_name;
		break;

	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = state.online;
		break;

	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		ret = bq->chip_info->bq256xx_get_vindpm(bq);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;

	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = bq->chip_info->bq256xx_get_iindpm(bq);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = bq->chip_info->bq256xx_get_vbatreg(bq);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = bq->chip_info->bq256xx_get_ichg(bq);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;

	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
		ret = bq->chip_info->bq256xx_get_iprechg(bq);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;

	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		ret = bq->chip_info->bq256xx_get_iterm(bq);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;

	default:
		return -EINVAL;
	}

	return ret;
}

/*
 * Pick the input current limit from the adapter type, like Motorola's charger
 * policy: a Type-C source advertising 1.5 A or 3 A wins; otherwise BC1.2:
 * SDP 500 mA, CDP 1.5 A, DCP 2 A. SDP, unknown and non-standard results get
 * one detection rerun first. Adapters that still are unknown or non-standard
 * ("float" chargers) get 500 mA: there may be a USB host behind them.
 *
 * Other than in Motorola's policy, what was an SDP once stays one until it is
 * disconnected: another result is not certain then, and a PC should not be
 * asked for more than it offers. A wall charger mistaken for one charges
 * slowly until it is connected again.
 *
 * Returns true while the detection is running.
 */
static bool bq256xx_update_input_current(struct bq256xx_device *bq)
{
	u8 vbus_stat = bq->state.vbus_stat;
	union power_supply_propval val;
	int iindpm, typec_ua = 0;
	bool rerun = bq->detect_boot;
	unsigned int ctrl;

	switch (vbus_stat) {
	case BQ256XX_VBUS_STAT_NO_INPUT:
	case BQ256XX_VBUS_STAT_USB_OTG:
		/* Connected, and about to have a type (again) */
		if (bq->state.online && bq->detect_rerun && !bq->detect_done &&
		    time_before(jiffies, bq->detect_timeout))
			return true;
		if (!bq->state.online)
			bq->detect_boot = false;
		bq->detect_rerun = false;
		bq->sdp_seen = false;
		/* Until the next adapter's type is known */
		if (bq->supervised)
			bq->chip_info->bq256xx_set_iindpm(bq,
						BQ256XX_NO_INPUT_CURRENT_uA);
		return false;
	case BQ256XX_VBUS_STAT_USB_SDP:
		bq->sdp_seen = true;
		fallthrough;
	case BQ256XX_VBUS_STAT_UNKNOWN:
	case BQ256XX_VBUS_STAT_NONSTANDARD:
		rerun = true;
		break;
	default:
		/* Final, except for what the bootloader may have detected */
		break;
	}

	if (rerun && !bq->detect_rerun) {
		bq->detect_boot = false;
		bq->detect_rerun = true;
		bq->detect_done = false;
		bq->detect_timeout = jiffies +
				msecs_to_jiffies(BQ256XX_DETECT_TIMEOUT_MS);
		if (!regmap_update_bits(bq->regmap, BQ256XX_CHARGER_CONTROL_3,
					BQ256XX_IINDET_EN, BQ256XX_IINDET_EN))
			return true;
	}

	/* The chip sets its own limit when the detection ends: wait for it */
	if (bq->detect_rerun && !bq->detect_done) {
		bq->detect_done = !time_before(jiffies, bq->detect_timeout);
		if (!bq->detect_done) {
			if (!regmap_read(bq->regmap, BQ256XX_CHARGER_CONTROL_3,
					 &ctrl) &&
			    !(ctrl & BQ256XX_IINDET_EN))
				bq->detect_done = true;
			/* The type may have been read before the end */
			return true;
		}
	}

	if (!power_supply_get_property_from_supplier(bq->charger,
					POWER_SUPPLY_PROP_CURRENT_MAX, &val))
		typec_ua = val.intval;

	if (typec_ua >= BQ256XX_TYPEC_MEDIUM_uA)
		iindpm = typec_ua;
	else if (bq->sdp_seen)
		iindpm = BQ256XX_SDP_CURRENT_uA;
	else if (vbus_stat == BQ256XX_VBUS_STAT_USB_CDP)
		iindpm = BQ256XX_CDP_CURRENT_uA;
	else if (vbus_stat == BQ256XX_VBUS_STAT_USB_DCP)
		iindpm = BQ256XX_DCP_CURRENT_uA;
	else
		iindpm = BQ256XX_SDP_CURRENT_uA;
	iindpm = min(iindpm, bq->user_iindpm);

	dev_dbg(bq->dev, "vbus_stat 0x%02x, Type-C %d uA: input limit %d uA\n",
		vbus_stat, typec_ua, iindpm);
	bq->chip_info->bq256xx_set_iindpm(bq, iindpm);

	return false;
}

static void bq256xx_external_power_changed(struct power_supply *psy)
{
	struct bq256xx_device *bq = power_supply_get_drvdata(psy);

	guard(mutex)(&bq->lock);
	bq256xx_kick(bq);
}

/*
 * Motorola's charging policy, from drivers/power/mmi_charger/mmi_charger.c and
 * drivers/power/mmi_discrete_charger/mmi_discrete_charger_core.c, without what
 * this battery does not use: fast charging profiles for more than 25 W, demo
 * mode, and the factory's charging limit.
 */
static const char * const stepchg_str[] = {
	[STEP_MAX]		= "MAX",
	[STEP_NORM]		= "NORMAL",
	[STEP_FULL]		= "FULL",
	[STEP_FLOAT]		= "FLOAT",
	[STEP_STOP]		= "STOP",
	[STEP_NONE]		= "NONE",
};

static bool mmi_discrete_has_current_tapered(struct mmi_charger *chg,
					     int taper_ma)
{
	bool change_state = false;
	int allowed_fcc, target_ma;
	int batt_ma;

	allowed_fcc = chg->fcc_ma;

	if (allowed_fcc >= taper_ma)
		target_ma = taper_ma;
	else
		target_ma = allowed_fcc - TAPER_DROP_MA;

	batt_ma = chg->batt_ma;
	if (batt_ma < 0) {
		batt_ma *= -1;
		if (batt_ma <= target_ma) {
			if (chg->chrg_taper_cnt >= TAPER_COUNT) {
				change_state = true;
				chg->chrg_taper_cnt = 0;
			} else {
				chg->chrg_taper_cnt++;
			}
		} else {
			chg->chrg_taper_cnt = 0;
		}
	} else {
		if (chg->chrg_taper_cnt >= TAPER_COUNT) {
			change_state = true;
			chg->chrg_taper_cnt = 0;
		} else {
			chg->chrg_taper_cnt++;
		}
	}

	return change_state;
}

static bool mmi_discrete_charge_halted(struct bq256xx_device *bq)
{
	return bq->state.chrg_stat == BQ256XX_CHRG_STAT_NOT_CHRGING ||
	       bq->state.chrg_stat == BQ256XX_CHRG_STAT_CHRG_TERM;
}

static int mmi_find_colder_temp_zone(int pres_zone, int vbat,
				     struct mmi_temp_zone *zones,
				     int num_zones)
{
	int i;
	int colder_zone;
	int target_zone;

	if (pres_zone == ZONE_HOT) {
		colder_zone = num_zones - 1;
	} else if (pres_zone == ZONE_COLD ||
		   zones[pres_zone].temp_c == zones[ZONE_FIRST].temp_c) {
		return ZONE_COLD;
	} else {
		for (i = pres_zone - 1; i >= ZONE_FIRST; i--) {
			if (zones[pres_zone].temp_c > zones[i].temp_c) {
				colder_zone = i;
				break;
			}
		}
		if (i < 0)
			return ZONE_COLD;
	}

	target_zone = colder_zone;
	for (i = ZONE_FIRST; i < colder_zone; i++) {
		if (zones[colder_zone].temp_c == zones[i].temp_c) {
			target_zone = i;
			if (vbat < zones[i].norm_mv)
				break;
		}
	}

	return target_zone;
}

static int mmi_find_hotter_temp_zone(int pres_zone, int vbat,
				     struct mmi_temp_zone *zones,
				     int num_zones)
{
	int i;
	int hotter_zone;
	int target_zone;

	if (pres_zone == ZONE_COLD) {
		hotter_zone = ZONE_FIRST;
	} else if (pres_zone == ZONE_HOT ||
		   zones[pres_zone].temp_c == zones[num_zones - 1].temp_c) {
		return ZONE_HOT;
	} else {
		for (i = pres_zone + 1; i < num_zones; i++) {
			if (zones[pres_zone].temp_c < zones[i].temp_c) {
				hotter_zone = i;
				break;
			}
		}
		if (i >= num_zones)
			return ZONE_HOT;
	}

	target_zone = hotter_zone;
	for (i = hotter_zone; i < num_zones; i++) {
		if (zones[hotter_zone].temp_c == zones[i].temp_c) {
			target_zone = i;
			if (vbat < zones[i].norm_mv)
				break;
		}
	}

	return target_zone;
}

static int mmi_refresh_temp_zone(int pres_zone, int vbat,
				 struct mmi_temp_zone *zones,
				 int num_zones)
{
	int i;
	int target_zone;

	if (pres_zone == ZONE_COLD || pres_zone == ZONE_HOT)
		return pres_zone;

	target_zone = pres_zone;
	for (i = ZONE_FIRST; i < num_zones; i++) {
		if (zones[pres_zone].temp_c == zones[i].temp_c) {
			target_zone = i;
			if (vbat < zones[i].norm_mv)
				break;
		}
	}

	return target_zone;
}

static void mmi_get_temp_zone(struct mmi_charger *charger)
{
	int i;
	int temp_c;
	int vbat_mv;
	int max_temp;
	int prev_zone, num_zones;
	int hotter_zone, colder_zone;
	struct mmi_temp_zone *zones;
	int hotter_t, hotter_fcc;
	int colder_t, colder_fcc;

	temp_c = charger->batt_temp;
	vbat_mv = charger->batt_mv;
	prev_zone = charger->pres_temp_zone;
	num_zones = charger->num_temp_zones;
	zones = charger->temp_zones;
	max_temp = zones[num_zones - 1].temp_c;

	if (prev_zone == ZONE_NONE) {
		for (i = num_zones - 1; i >= 0; i--) {
			if (temp_c >= zones[i].temp_c) {
				charger->pres_temp_zone =
					mmi_find_hotter_temp_zone(i, vbat_mv,
								  zones,
								  num_zones);
				goto exit;
			}
		}
		if (temp_c < MIN_TEMP_C)
			charger->pres_temp_zone = ZONE_COLD;
		else
			charger->pres_temp_zone =
				mmi_find_hotter_temp_zone(ZONE_COLD, vbat_mv,
							  zones, num_zones);
		goto exit;
	}

	if (prev_zone == ZONE_COLD) {
		if (temp_c >= MIN_TEMP_C + HYSTERESIS_DEGC)
			charger->pres_temp_zone =
				mmi_find_hotter_temp_zone(prev_zone, vbat_mv,
							  zones, num_zones);
	} else if (prev_zone == ZONE_HOT) {
		if (temp_c <= max_temp - HYSTERESIS_DEGC)
			charger->pres_temp_zone =
				mmi_find_colder_temp_zone(prev_zone, vbat_mv,
							  zones, num_zones);
	} else {
		hotter_zone = mmi_find_hotter_temp_zone(prev_zone, vbat_mv,
							zones, num_zones);
		colder_zone = mmi_find_colder_temp_zone(prev_zone, vbat_mv,
							zones, num_zones);
		if (hotter_zone == ZONE_HOT) {
			hotter_fcc = 0;
			hotter_t = zones[prev_zone].temp_c;
		} else {
			hotter_fcc = zones[hotter_zone].fcc_max_ma;
			hotter_t = zones[prev_zone].temp_c;
		}

		if (colder_zone == ZONE_COLD) {
			colder_fcc = 0;
			colder_t = MIN_TEMP_C;
		} else {
			colder_fcc = zones[colder_zone].fcc_max_ma;
			colder_t = zones[colder_zone].temp_c;
		}

		if (zones[prev_zone].fcc_max_ma < hotter_fcc)
			hotter_t += HYSTERESIS_DEGC;

		if (zones[prev_zone].fcc_max_ma < colder_fcc)
			colder_t -= HYSTERESIS_DEGC;

		if (temp_c < MIN_TEMP_C)
			charger->pres_temp_zone = ZONE_COLD;
		else if (temp_c >= max_temp)
			charger->pres_temp_zone = ZONE_HOT;
		else if (temp_c >= hotter_t)
			charger->pres_temp_zone = hotter_zone;
		else if (temp_c < colder_t)
			charger->pres_temp_zone = colder_zone;
		else
			charger->pres_temp_zone =
				mmi_refresh_temp_zone(prev_zone, vbat_mv,
						      zones, num_zones);
	}

exit:
	if (charger->pres_temp_zone == ZONE_COLD ||
	    charger->pres_temp_zone == ZONE_HOT)
		charger->temp_zone = NULL;
	else
		charger->temp_zone = &zones[charger->pres_temp_zone];
}

static void mmi_reset_charger_configure(struct mmi_charger *charger)
{
	charger->target_fv = charger->max_fv_mv;
	charger->target_fcc = -EINVAL;
	charger->taper_kickoff = false;
	charger->charging_reset = false;
	charger->full_charged = false;
}

static void mmi_update_charger_status(struct bq256xx_device *bq,
				      struct mmi_charger *status)
{
	int stop_recharge_hyst;
	int batt_mv = status->batt_mv;
	int max_fv_mv = status->max_fv_mv;
	int norm_mv = 0, fcc_norm_ma = 0;

	mmi_get_temp_zone(status);
	if (status->temp_zone) {
		norm_mv = status->temp_zone->norm_mv;
		fcc_norm_ma = status->temp_zone->fcc_norm_ma;
	}

	if (!bq->state.online) {
		status->pres_chrg_step = STEP_NONE;
	} else if (status->pres_temp_zone == ZONE_HOT ||
		   status->pres_temp_zone == ZONE_COLD) {
		status->pres_chrg_step = STEP_STOP;
	} else if (status->pres_chrg_step == STEP_NONE) {
		if (norm_mv && (batt_mv + HYST_STEP_MV) >= norm_mv) {
			if (fcc_norm_ma)
				status->pres_chrg_step = STEP_NORM;
			else
				status->pres_chrg_step = STEP_STOP;
		} else {
			status->pres_chrg_step = STEP_MAX;
		}
	} else if (status->pres_chrg_step == STEP_STOP) {
		if (status->batt_temp > COOL_TEMP)
			stop_recharge_hyst = 2 * HYST_STEP_MV;
		else
			stop_recharge_hyst = 5 * HYST_STEP_MV;
		if (norm_mv && (batt_mv + stop_recharge_hyst) >= norm_mv) {
			if (fcc_norm_ma)
				status->pres_chrg_step = STEP_NORM;
			else
				status->pres_chrg_step = STEP_STOP;
		} else {
			status->pres_chrg_step = STEP_MAX;
		}
	} else if (status->pres_chrg_step == STEP_MAX) {
		if (!norm_mv) {
			/* No Step in this Zone */
			status->taper_kickoff = true;
			if ((batt_mv + HYST_STEP_MV) >= max_fv_mv)
				status->pres_chrg_step = STEP_NORM;
			else
				status->pres_chrg_step = STEP_MAX;
		} else if ((batt_mv + HYST_STEP_MV) < norm_mv) {
			status->taper_kickoff = true;
			status->pres_chrg_step = STEP_MAX;
		} else if (!fcc_norm_ma) {
			status->pres_chrg_step = STEP_FLOAT;
		} else if (mmi_discrete_has_current_tapered(status, fcc_norm_ma)) {
			status->taper_kickoff = true;
			if (mmi_discrete_charge_halted(bq)) {
				status->charging_reset = true;
				dev_warn_ratelimited(bq->dev,
						     "Charge Halt..Toggle\n");
			}
			status->pres_chrg_step = STEP_NORM;
		}
	} else if (status->pres_chrg_step == STEP_NORM) {
		if (!fcc_norm_ma) {
			status->pres_chrg_step = STEP_FLOAT;
		} else if (status->batt_soc < 100 ||
			   (batt_mv + HYST_STEP_MV) < max_fv_mv) {
			status->taper_kickoff = true;
			status->pres_chrg_step = STEP_NORM;
		} else if (mmi_discrete_has_current_tapered(status,
							    status->chrg_iterm)) {
			status->pres_chrg_step = STEP_FULL;
		}
	} else if (status->pres_chrg_step == STEP_FULL) {
		/* CONFIG_MMI_RECHARGER_HAWAO_MODE */
		if (status->batt_soc <= 98 || batt_mv < (max_fv_mv - 100 * 2)) {
			status->taper_kickoff = true;
			status->pres_chrg_step = STEP_NORM;
		}
	} else if (status->pres_chrg_step == STEP_FLOAT) {
		if (fcc_norm_ma || (batt_mv + HYST_STEP_MV) < norm_mv)
			status->pres_chrg_step = STEP_MAX;
		else if (mmi_discrete_has_current_tapered(status,
							  status->chrg_iterm))
			status->pres_chrg_step = STEP_STOP;
	}
}

static void mmi_configure_charger(struct mmi_charger *status)
{
	switch (status->pres_chrg_step) {
	case STEP_FLOAT:
	case STEP_MAX:
		if (!status->temp_zone || !status->temp_zone->norm_mv)
			status->target_fv = status->max_fv_mv;
		else
			status->target_fv = status->temp_zone->norm_mv;
		if (!status->temp_zone)
			status->target_fcc = status->max_fcc_ma;
		else
			status->target_fcc = status->temp_zone->fcc_max_ma;
		break;
	case STEP_FULL:
		status->target_fv = status->max_fv_mv;
		status->target_fcc = -EINVAL;
		status->full_charged = true;
		break;
	case STEP_NORM:
		status->target_fv = status->max_fv_mv;
		if (!status->temp_zone)
			status->target_fcc = status->max_fcc_ma;
		else
			status->target_fcc = status->temp_zone->fcc_norm_ma;
		break;
	case STEP_STOP:
		status->target_fv = status->max_fv_mv;
		status->target_fcc = -EINVAL;
		break;
	case STEP_NONE:
	default:
		status->target_fv = status->max_fv_mv;
		if (!status->temp_zone)
			status->target_fcc = status->max_fcc_ma;
		else
			status->target_fcc = status->temp_zone->fcc_norm_ma;
		break;
	}

	status->target_fcc = min(status->target_fcc, status->max_fcc_ma);
}

static const unsigned int bq256xx_extcon_cable[] = {
	EXTCON_USB,
	EXTCON_USB_HOST,	/* never set, users expect it along with USB */
	EXTCON_NONE,
};

/*
 * USB pulls up D+, which the adapter detection does not work with: a PC is
 * detected as a CDP then, and a DCP as unknown. As with Motorola's
 * rt_pd_manager, USB starts when it ended with a type that can have a USB
 * host, and stops when the adapter is disconnected.
 */
static void bq256xx_update_usb(struct bq256xx_device *bq, bool detecting)
{
	bool usb = bq->usb_started;

	if (!bq->edev)
		return;

	if (!bq->state.online) {
		usb = false;
	} else if (!detecting) {
		switch (bq->state.vbus_stat) {
		case BQ256XX_VBUS_STAT_USB_SDP:
		case BQ256XX_VBUS_STAT_USB_CDP:
		case BQ256XX_VBUS_STAT_UNKNOWN:
		case BQ256XX_VBUS_STAT_NONSTANDARD:
			usb = true;
			break;
		default:
			break;
		}
	}

	if (usb == bq->usb_started)
		return;

	if (!extcon_set_state_sync(bq->edev, EXTCON_USB, usb))
		bq->usb_started = usb;
}

struct bq256xx_battery_info {
	struct fwnode_handle *battery;
	int ret;
	int voltage;
	int current_now;
	int capacity;
	int temp;
};

/* The fuel gauge: the battery supply that monitors the same battery node */
static int bq256xx_read_gauge(struct power_supply *psy, void *data)
{
	struct bq256xx_battery_info *info = data;
	union power_supply_propval val;
	struct fwnode_handle *fwnode;
	bool match;

	if (psy->desc->type != POWER_SUPPLY_TYPE_BATTERY)
		return 0;

	fwnode = fwnode_find_reference(dev_fwnode(&psy->dev),
				       "monitored-battery", 0);
	if (IS_ERR(fwnode))
		return 0;
	match = fwnode == info->battery;
	fwnode_handle_put(fwnode);
	if (!match)
		return 0;

	info->ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val);
	if (info->ret)
		return 1;
	info->temp = val.intval;

	info->ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW,
					      &val);
	if (info->ret)
		return 1;
	info->voltage = val.intval;

	info->ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_CURRENT_NOW,
					      &val);
	if (info->ret)
		return 1;
	info->current_now = val.intval;

	info->ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_CAPACITY,
					      &val);
	if (!info->ret)
		info->capacity = val.intval;

	return 1;
}

/*
 * Nothing about the gauge is kept between two readings: it may be probed later
 * than the charger, or go away.
 */
static int bq256xx_read_battery(struct bq256xx_device *bq)
{
	struct bq256xx_battery_info info = {
		.battery = bq->battery,
		.ret = -ENODEV,
	};
	struct mmi_charger *mmi = &bq->mmi;

	power_supply_for_each_psy(&info, bq256xx_read_gauge);
	if (info.ret)
		return info.ret;

	mmi->batt_mv = info.voltage / 1000;
	mmi->batt_ma = -info.current_now / 1000;
	mmi->batt_soc = info.capacity;
	mmi->batt_temp = info.temp / 10;
	if (info.temp <= MIN_TEMP_C * 10)
		mmi->batt_temp = MIN_TEMP_C - 1;

	return 0;
}

/* Until the next good reading the temperature counts as unknown: no charging */
static void bq256xx_forget_temp(struct bq256xx_device *bq)
{
	bq->failures = BQ256XX_MAX_FAILURES;
}

/*
 * One more round without a temperature. A single one may be just a glitch on
 * the bus; returns true when it has become too many.
 */
static bool bq256xx_count_failure(struct bq256xx_device *bq)
{
	if (bq->failures < BQ256XX_MAX_FAILURES)
		bq->failures++;
	if (bq->failures < BQ256XX_MAX_FAILURES)
		return false;

	bq256xx_forget_temp(bq);

	return true;
}

static bool bq256xx_battery_known(struct bq256xx_device *bq)
{
	return bq->failures < BQ256XX_MAX_FAILURES;
}

/* Returns true if it became known or unknown how the battery is */
static bool bq256xx_update_battery(struct bq256xx_device *bq)
{
	bool was_known = bq256xx_battery_known(bq);
	int ret;

	ret = bq256xx_read_battery(bq);
	if (!ret) {
		bq->failures = 0;
		return !was_known;
	}

	if (!bq256xx_count_failure(bq) || !was_known)
		return false;
	if (bq->state.online)
		dev_warn_ratelimited(bq->dev,
				     "no battery temperature (%d): charging stopped\n",
				     ret);
	return true;
}

/*
 * As Motorola's mmi_charger_heartbeat_work(). Returns true if there is
 * something new for userspace.
 */
static bool bq256xx_update_policy(struct bq256xx_device *bq)
{
	struct mmi_charger *mmi = &bq->mmi;
	enum mmi_chrg_step old_step = mmi->pres_chrg_step;
	int old_zone = mmi->pres_temp_zone;

	mmi_reset_charger_configure(mmi);
	mmi_update_charger_status(bq, mmi);
	mmi_configure_charger(mmi);

	if (mmi->taper_kickoff)
		mmi->chrg_taper_cnt = 0;

	/* The zone follows the temperature by one zone in each round only */
	if (mmi->batt_temp < MIN_TEMP_C ||
	    mmi->batt_temp >= mmi->temp_zones[mmi->num_temp_zones - 1].temp_c)
		mmi->target_fcc = -EINVAL;

	if (mmi->pres_chrg_step == old_step && mmi->pres_temp_zone == old_zone)
		return false;

	dev_info_ratelimited(bq->dev,
			     "battery at %d degC, %d mV, %d%%: zone %d, step %s\n",
			     mmi->batt_temp, mmi->batt_mv, mmi->batt_soc,
			     mmi->pres_temp_zone,
			     stepchg_str[mmi->pres_chrg_step]);

	return true;
}

/* Program everything but the input current limit, and charging itself */
static int bq256xx_program(struct bq256xx_device *bq)
{
	const struct bq256xx_chip_info *info = bq->chip_info;
	int vbatreg = bq->vbatreg;
	int ichg = bq->ichg;
	bool was_lost;
	int ret;

	if (bq->supervised) {
		ichg = min3(ichg, bq->user_ichg,
			    max(bq->mmi.target_fcc, 0) * 1000);
		vbatreg = min3(vbatreg, bq->user_vbatreg,
			       bq->mmi.target_fv * 1000);
		bq->mmi.fcc_ma = ichg / 1000;
	}

	/* The watchdog would bring back the defaults, with charging enabled */
	ret = regmap_update_bits_check(bq->regmap, BQ256XX_CHARGER_CONTROL_1,
				       BQ256XX_WATCHDOG_MASK,
				       bq->wd_reg_val << BQ256XX_WDT_BIT_SHIFT,
				       &was_lost);
	if (ret)
		return ret;
	if (was_lost && bq->ready)
		dev_warn_ratelimited(bq->dev,
				     "the charger was reset, setting it up again\n");

	/* Stop when full, and after too long: both are on by default */
	if (bq->supervised) {
		ret = regmap_update_bits(bq->regmap, BQ256XX_CHARGER_CONTROL_1,
					 BQ256XX_EN_TERM | BQ256XX_EN_TIMER,
					 BQ256XX_EN_TERM | BQ256XX_EN_TIMER);
		if (ret)
			return ret;
	}

	ret = info->bq256xx_set_vindpm(bq, bq->init_data.vindpm);
	if (ret)
		return ret;

	/*
	 * A weak adapter keeps the charger going in and out of input DPM,
	 * pulsing INT each time (~17/s seen); nothing here acts on DPM.
	 */
	ret = regmap_update_bits(bq->regmap, BQ256XX_CHARGER_STATUS_2,
				 BQ256XX_VINDPM_INT_MASK | BQ256XX_IINDPM_INT_MASK,
				 BQ256XX_VINDPM_INT_MASK | BQ256XX_IINDPM_INT_MASK);
	if (ret)
		return ret;

	ret = info->bq256xx_set_ichg(bq, ichg);
	if (ret)
		return ret;

	ret = info->bq256xx_set_iprechg(bq, bq->iprechg);
	if (ret)
		return ret;

	ret = info->bq256xx_set_vbatreg(bq, vbatreg);
	if (ret)
		return ret;

	ret = info->bq256xx_set_iterm(bq, bq->iterm);
	if (ret)
		return ret;

	if (info->bq256xx_set_ts_ignore)
		return info->bq256xx_set_ts_ignore(bq, bq->init_data.ts_ignore);

	/* As Motorola's: recharge 200 mV below, no temperature control on chip */
	if (info->model_id == SGM41542) {
		ret = regmap_update_bits(bq->regmap,
					 BQ256XX_BATTERY_VOLTAGE_LIMIT,
					 SGM41542_VRECHARGE_200mV,
					 SGM41542_VRECHARGE_200mV);
		if (ret)
			return ret;

		return regmap_update_bits(bq->regmap, SGM41542_CHARGER_CONTROL_D,
					  SGM41542_JEITA_EN, 0);
	}

	return 0;
}

static int bq256xx_try_stop_charging(struct bq256xx_device *bq)
{
	unsigned int val;
	int ret;

	ret = regmap_update_bits(bq->regmap, BQ256XX_CHARGER_CONTROL_1,
				 BQ256XX_WATCHDOG_MASK, 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(bq->regmap, BQ256XX_CHARGER_CONTROL_0,
				 BQ256XX_CHG_CONFIG_MASK, 0);
	if (ret)
		return ret;

	ret = regmap_read(bq->regmap, BQ256XX_CHARGER_CONTROL_0, &val);
	if (ret)
		return ret;

	return val & BQ256XX_CHG_CONFIG_MASK ? -EIO : 0;
}

/*
 * Turn charging off, and make sure of it. The charge enable pin comes first:
 * it works even when the registers cannot be reached.
 */
static int bq256xx_stop_charging(struct bq256xx_device *bq)
{
	int i, ret;

	gpiod_set_value_cansleep(bq->ce_gpio, 0);

	for (i = 0; i < BQ256XX_STOP_TRIES; i++) {
		ret = bq256xx_try_stop_charging(bq);
		if (!ret)
			break;
	}
	bq->off_verified = !ret;
	if (ret)
		dev_err_ratelimited(bq->dev, "failed to stop charging: %d\n",
				    ret);

	return ret;
}

static int bq256xx_start_charging(struct bq256xx_device *bq)
{
	int ret;

	/* Limits first */
	ret = bq256xx_program(bq);
	if (ret)
		return ret;

	bq->off_verified = false;
	gpiod_set_value_cansleep(bq->ce_gpio, 1);

	return bq->chip_info->bq256xx_set_charge_type(bq,
					POWER_SUPPLY_CHARGE_TYPE_FAST);
}

/* Charging is allowed only here, and only under these conditions */
static int bq256xx_supervise(struct bq256xx_device *bq)
{
	struct mmi_charger *mmi = &bq->mmi;
	int ret;

	if (bq->state.online && !bq->suspended && !bq->user_disabled &&
	    bq256xx_battery_known(bq) && mmi->target_fcc > 0) {
		if (mmi->charging_reset && mmi->fcc_ma) {
			bq256xx_stop_charging(bq);
			msleep(50);
		}
		ret = bq256xx_start_charging(bq);
		if (!ret)
			return 0;
		dev_err_ratelimited(bq->dev, "failed to set up charging: %d\n",
				    ret);
		bq256xx_stop_charging(bq);
		mmi->fcc_ma = 0;
		return ret;
	}

	mmi->fcc_ma = 0;

	return bq256xx_stop_charging(bq);
}

/* The charger can't be read: stop charging if it stays like that */
static void bq256xx_status_failed(struct bq256xx_device *bq, int err)
{
	dev_err_ratelimited(bq->dev, "failed to read the charger: %d\n", err);

	if (!bq->supervised)
		return;

	/* Perhaps a charger was plugged in: don't sleep over it */
	if (bq->suspended)
		pm_wakeup_hard_event(bq->dev);

	if (bq256xx_count_failure(bq))
		bq256xx_stop_charging(bq);

	mod_delayed_work(system_freezable_power_efficient_wq, &bq->work,
			 msecs_to_jiffies(BQ256XX_POLL_RETRY_MS));
}

/* Stay awake to watch over charging, like Motorola's charger driver */
static void bq256xx_update_wakeup(struct bq256xx_device *bq, bool was_online)
{
	if (bq->state.online) {
		/* Abort a suspend that is under way */
		if (!was_online || bq->suspended)
			pm_wakeup_hard_event(bq->dev);
		if (!bq->awake || bq->suspended)
			pm_stay_awake(bq->dev);
	} else if (bq->awake) {
		pm_relax(bq->dev);
	}
	bq->awake = bq->state.online;
}

/*
 * Read the charger and the battery, and apply what follows from that. Returns
 * true if there is something new for userspace.
 */
static bool bq256xx_update(struct bq256xx_device *bq)
{
	bool was_online = bq->state.online;
	struct bq256xx_state state;
	unsigned int delay_ms;
	bool changed, detecting;
	int ret = 0;

	lockdep_assert_held(&bq->lock);

	if (!bq->ready || bq->quiesced)
		return false;

	ret = bq256xx_get_state(bq, &state);
	if (ret) {
		bq256xx_status_failed(bq, ret);
		return false;
	}

	changed = memcmp(&bq->state, &state, sizeof(state)) != 0;
	bq->state = state;

	if (bq->supervised) {
		/* Each plugging-in starts with a fresh temperature reading */
		if (state.online != was_online)
			bq256xx_forget_temp(bq);
		bq256xx_update_wakeup(bq, was_online);
	}

	detecting = bq256xx_update_input_current(bq);

	if (bq->supervised) {
		if (!bq->suspended) {
			changed |= bq256xx_update_battery(bq);
			if (bq256xx_battery_known(bq))
				changed |= bq256xx_update_policy(bq);
		}
		ret = bq256xx_supervise(bq);

		if (ret || (state.online && bq->failures))
			delay_ms = BQ256XX_POLL_RETRY_MS;
		else if (state.online && bq->mmi.pres_chrg_step != STEP_FULL)
			delay_ms = BQ256XX_POLL_ONLINE_MS;
		else
			delay_ms = BQ256XX_POLL_OFFLINE_MS;
	}

	/* Charging does not wait for USB to be stopped */
	bq256xx_update_usb(bq, detecting);

	if (detecting)
		delay_ms = BQ256XX_DETECT_POLL_MS;
	if (bq->supervised || detecting)
		mod_delayed_work(system_freezable_power_efficient_wq, &bq->work,
				 msecs_to_jiffies(delay_ms));

	return changed;
}

static void bq256xx_refresh(struct bq256xx_device *bq)
{
	bool changed;

	mutex_lock(&bq->lock);
	changed = bq256xx_update(bq);
	mutex_unlock(&bq->lock);

	if (changed)
		power_supply_changed(bq->charger);
}

static void bq256xx_work(struct work_struct *work)
{
	bq256xx_refresh(container_of(to_delayed_work(work),
				     struct bq256xx_device, work));
}

static irqreturn_t bq256xx_irq_handler_thread(int irq, void *private)
{
	bq256xx_refresh(private);

	return IRQ_HANDLED;
}

/* No more updates from here on, and no more charging */
static void bq256xx_quiesce(void *data)
{
	struct bq256xx_device *bq = data;

	if (bq->supervised)
		unregister_pm_notifier(&bq->pm_nb);

	mutex_lock(&bq->lock);
	bq->quiesced = true;
	mutex_unlock(&bq->lock);

	cancel_delayed_work_sync(&bq->work);

	if (!bq->supervised)
		return;

	mutex_lock(&bq->lock);
	bq256xx_stop_charging(bq);
	if (bq->awake)
		pm_relax(bq->dev);
	bq->awake = false;
	mutex_unlock(&bq->lock);
}

static enum power_supply_property bq256xx_power_supply_props[] = {
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_PRECHARGE_CURRENT,
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
};

static int bq256xx_property_is_writeable(struct power_supply *psy,
					 enum power_supply_property prop)
{
	struct bq256xx_device *bq = power_supply_get_drvdata(psy);

	switch (prop) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		return true;
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
	case POWER_SUPPLY_PROP_STATUS:
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		return !bq->supervised;
	default:
		return false;
	}
}

static const struct power_supply_desc bq256xx_power_supply_desc = {
	.name = "bq256xx-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_ACA) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.properties = bq256xx_power_supply_props,
	.num_properties = ARRAY_SIZE(bq256xx_power_supply_props),
	.get_property = bq256xx_get_charger_property,
	.set_property = bq256xx_set_charger_property,
	.property_is_writeable = bq256xx_property_is_writeable,
	.external_power_changed = bq256xx_external_power_changed,
};

static bool bq256xx_is_volatile_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case BQ256XX_INPUT_CURRENT_LIMIT:
	case BQ256XX_CHARGER_CONTROL_3:	/* IINDET_EN self-clears */
	case BQ256XX_CHARGER_STATUS_0...BQ256XX_CHARGER_STATUS_2:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config bq25600_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,

	.max_register = BQ256XX_PART_INFORMATION,
	/*
	 * Seed the cache from the chip, not from its power-on defaults: a
	 * bootloader may hand over a configured charger (Motorola ABL clears
	 * CHG_CONFIG), and writes that match a stale default would be skipped.
	 */
	.num_reg_defaults_raw = BQ256XX_PART_INFORMATION + 1,
	.cache_type = REGCACHE_FLAT,
	.volatile_reg = bq256xx_is_volatile_reg,
};

/*
 * No cache: what the chip does is checked against its registers, and has to
 * be found even if it changed them by itself.
 */
static const struct regmap_config sgm41542_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,

	.max_register = SGM41542_CHARGER_CONTROL_F,
};

static const struct regmap_config bq25611d_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,

	.max_register = BQ256XX_CHARGER_CONTROL_4,
	.reg_defaults	= bq25611d_reg_defs,
	.num_reg_defaults = ARRAY_SIZE(bq25611d_reg_defs),
	.cache_type = REGCACHE_FLAT,
	.volatile_reg = bq256xx_is_volatile_reg,
};

static const struct regmap_config bq25618_619_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,

	.max_register = BQ256XX_CHARGER_CONTROL_4,
	.reg_defaults	= bq25618_619_reg_defs,
	.num_reg_defaults = ARRAY_SIZE(bq25618_619_reg_defs),
	.cache_type = REGCACHE_FLAT,
	.volatile_reg = bq256xx_is_volatile_reg,
};

static const struct bq256xx_chip_info bq256xx_chip_info_tbl[] = {
	[BQ25600] = {
		.model_id = BQ25600,
		.bq256xx_regmap_config = &bq25600_regmap_config,
		.bq256xx_get_ichg = bq256xx_get_ichg_curr,
		.bq256xx_get_iindpm = bq256xx_get_input_curr_lim,
		.bq256xx_get_vbatreg = bq2560x_get_chrg_volt,
		.bq256xx_get_iterm = bq256xx_get_term_curr,
		.bq256xx_get_iprechg = bq256xx_get_prechrg_curr,
		.bq256xx_get_vindpm = bq256xx_get_input_volt_lim,
		.bq256xx_set_ts_ignore = NULL,

		.bq256xx_set_ichg = bq256xx_set_ichg_curr,
		.bq256xx_set_iindpm = bq256xx_set_input_curr_lim,
		.bq256xx_set_vbatreg = bq2560x_set_chrg_volt,
		.bq256xx_set_iterm = bq256xx_set_term_curr,
		.bq256xx_set_iprechg = bq256xx_set_prechrg_curr,
		.bq256xx_set_vindpm = bq256xx_set_input_volt_lim,
		.bq256xx_set_charge_type = bq256xx_set_charge_type,

		.bq256xx_def_ichg = BQ2560X_ICHG_DEF_uA,
		.bq256xx_def_iindpm = BQ256XX_IINDPM_DEF_uA,
		.bq256xx_def_vbatreg = BQ2560X_VBATREG_DEF_uV,
		.bq256xx_def_iterm = BQ256XX_ITERM_DEF_uA,
		.bq256xx_def_iprechg = BQ256XX_IPRECHG_DEF_uA,
		.bq256xx_def_vindpm = BQ256XX_VINDPM_DEF_uV,

		.bq256xx_max_ichg = BQ256XX_ICHG_MAX_uA,
		.bq256xx_max_vbatreg = BQ2560X_VBATREG_MAX_uV,

		.has_usb_detect = false,
	},

	[BQ25600D] = {
		.model_id = BQ25600D,
		.bq256xx_regmap_config = &bq25600_regmap_config,
		.bq256xx_get_ichg = bq256xx_get_ichg_curr,
		.bq256xx_get_iindpm = bq256xx_get_input_curr_lim,
		.bq256xx_get_vbatreg = bq2560x_get_chrg_volt,
		.bq256xx_get_iterm = bq256xx_get_term_curr,
		.bq256xx_get_iprechg = bq256xx_get_prechrg_curr,
		.bq256xx_get_vindpm = bq256xx_get_input_volt_lim,

		.bq256xx_set_ichg = bq256xx_set_ichg_curr,
		.bq256xx_set_iindpm = bq256xx_set_input_curr_lim,
		.bq256xx_set_vbatreg = bq2560x_set_chrg_volt,
		.bq256xx_set_iterm = bq256xx_set_term_curr,
		.bq256xx_set_iprechg = bq256xx_set_prechrg_curr,
		.bq256xx_set_vindpm = bq256xx_set_input_volt_lim,
		.bq256xx_set_charge_type = bq256xx_set_charge_type,
		.bq256xx_set_ts_ignore = NULL,

		.bq256xx_def_ichg = BQ2560X_ICHG_DEF_uA,
		.bq256xx_def_iindpm = BQ256XX_IINDPM_DEF_uA,
		.bq256xx_def_vbatreg = BQ2560X_VBATREG_DEF_uV,
		.bq256xx_def_iterm = BQ256XX_ITERM_DEF_uA,
		.bq256xx_def_iprechg = BQ256XX_IPRECHG_DEF_uA,
		.bq256xx_def_vindpm = BQ256XX_VINDPM_DEF_uV,

		.bq256xx_max_ichg = BQ256XX_ICHG_MAX_uA,
		.bq256xx_max_vbatreg = BQ2560X_VBATREG_MAX_uV,

		.has_usb_detect = true,
	},

	[BQ25601] = {
		.model_id = BQ25601,
		.bq256xx_regmap_config = &bq25600_regmap_config,
		.bq256xx_get_ichg = bq256xx_get_ichg_curr,
		.bq256xx_get_iindpm = bq256xx_get_input_curr_lim,
		.bq256xx_get_vbatreg = bq2560x_get_chrg_volt,
		.bq256xx_get_iterm = bq256xx_get_term_curr,
		.bq256xx_get_iprechg = bq256xx_get_prechrg_curr,
		.bq256xx_get_vindpm = bq256xx_get_input_volt_lim,

		.bq256xx_set_ichg = bq256xx_set_ichg_curr,
		.bq256xx_set_iindpm = bq256xx_set_input_curr_lim,
		.bq256xx_set_vbatreg = bq2560x_set_chrg_volt,
		.bq256xx_set_iterm = bq256xx_set_term_curr,
		.bq256xx_set_iprechg = bq256xx_set_prechrg_curr,
		.bq256xx_set_vindpm = bq256xx_set_input_volt_lim,
		.bq256xx_set_charge_type = bq256xx_set_charge_type,
		.bq256xx_set_ts_ignore = NULL,

		.bq256xx_def_ichg = BQ2560X_ICHG_DEF_uA,
		.bq256xx_def_iindpm = BQ256XX_IINDPM_DEF_uA,
		.bq256xx_def_vbatreg = BQ2560X_VBATREG_DEF_uV,
		.bq256xx_def_iterm = BQ256XX_ITERM_DEF_uA,
		.bq256xx_def_iprechg = BQ256XX_IPRECHG_DEF_uA,
		.bq256xx_def_vindpm = BQ256XX_VINDPM_DEF_uV,

		.bq256xx_max_ichg = BQ256XX_ICHG_MAX_uA,
		.bq256xx_max_vbatreg = BQ2560X_VBATREG_MAX_uV,

		.has_usb_detect = false,
	},

	/* BQ25601 register compatible, with BC1.2 D+/D- detection, no NTC */
	[SGM41542] = {
		.model_id = SGM41542,
		.bq256xx_regmap_config = &sgm41542_regmap_config,
		.bq256xx_get_ichg = bq256xx_get_ichg_curr,
		.bq256xx_get_iindpm = sgm41542_get_input_curr_lim,
		.bq256xx_get_vbatreg = sgm41542_get_chrg_volt,
		.bq256xx_get_iterm = bq256xx_get_term_curr,
		.bq256xx_get_iprechg = bq256xx_get_prechrg_curr,
		.bq256xx_get_vindpm = bq256xx_get_input_volt_lim,

		.bq256xx_set_ichg = bq256xx_set_ichg_curr,
		.bq256xx_set_iindpm = sgm41542_set_input_curr_lim,
		.bq256xx_set_vbatreg = sgm41542_set_chrg_volt,
		.bq256xx_set_iterm = bq256xx_set_term_curr,
		.bq256xx_set_iprechg = bq256xx_set_prechrg_curr,
		.bq256xx_set_vindpm = sgm41542_set_input_volt_lim,
		.bq256xx_set_charge_type = bq256xx_set_charge_type,
		.bq256xx_set_ts_ignore = NULL,

		.bq256xx_def_ichg = BQ2560X_ICHG_DEF_uA,
		.bq256xx_def_iindpm = BQ256XX_IINDPM_DEF_uA,
		.bq256xx_def_vbatreg = BQ2560X_VBATREG_DEF_uV,
		.bq256xx_def_iterm = BQ256XX_ITERM_DEF_uA,
		.bq256xx_def_iprechg = BQ256XX_IPRECHG_DEF_uA,
		.bq256xx_def_vindpm = BQ256XX_VINDPM_DEF_uV,

		.bq256xx_max_ichg = BQ256XX_ICHG_MAX_uA,
		.bq256xx_max_vbatreg = BQ2560X_VBATREG_MAX_uV,

		.has_usb_detect = true,
		.needs_supervision = true,
	},

	[BQ25601D] = {
		.model_id = BQ25601D,
		.bq256xx_regmap_config = &bq25600_regmap_config,
		.bq256xx_get_ichg = bq256xx_get_ichg_curr,
		.bq256xx_get_iindpm = bq256xx_get_input_curr_lim,
		.bq256xx_get_vbatreg = bq25601d_get_chrg_volt,
		.bq256xx_get_iterm = bq256xx_get_term_curr,
		.bq256xx_get_iprechg = bq256xx_get_prechrg_curr,
		.bq256xx_get_vindpm = bq256xx_get_input_volt_lim,

		.bq256xx_set_ichg = bq256xx_set_ichg_curr,
		.bq256xx_set_iindpm = bq256xx_set_input_curr_lim,
		.bq256xx_set_vbatreg = bq25601d_set_chrg_volt,
		.bq256xx_set_iterm = bq256xx_set_term_curr,
		.bq256xx_set_iprechg = bq256xx_set_prechrg_curr,
		.bq256xx_set_vindpm = bq256xx_set_input_volt_lim,
		.bq256xx_set_charge_type = bq256xx_set_charge_type,
		.bq256xx_set_ts_ignore = NULL,

		.bq256xx_def_ichg = BQ2560X_ICHG_DEF_uA,
		.bq256xx_def_iindpm = BQ256XX_IINDPM_DEF_uA,
		.bq256xx_def_vbatreg = BQ2560X_VBATREG_DEF_uV,
		.bq256xx_def_iterm = BQ256XX_ITERM_DEF_uA,
		.bq256xx_def_iprechg = BQ256XX_IPRECHG_DEF_uA,
		.bq256xx_def_vindpm = BQ256XX_VINDPM_DEF_uV,

		.bq256xx_max_ichg = BQ256XX_ICHG_MAX_uA,
		.bq256xx_max_vbatreg = BQ2560X_VBATREG_MAX_uV,

		.has_usb_detect = true,
	},

	[BQ25611D] = {
		.model_id = BQ25611D,
		.bq256xx_regmap_config = &bq25611d_regmap_config,
		.bq256xx_get_ichg = bq256xx_get_ichg_curr,
		.bq256xx_get_iindpm = bq256xx_get_input_curr_lim,
		.bq256xx_get_vbatreg = bq25611d_get_chrg_volt,
		.bq256xx_get_iterm = bq256xx_get_term_curr,
		.bq256xx_get_iprechg = bq256xx_get_prechrg_curr,
		.bq256xx_get_vindpm = bq256xx_get_input_volt_lim,

		.bq256xx_set_ichg = bq256xx_set_ichg_curr,
		.bq256xx_set_iindpm = bq256xx_set_input_curr_lim,
		.bq256xx_set_vbatreg = bq25611d_set_chrg_volt,
		.bq256xx_set_iterm = bq256xx_set_term_curr,
		.bq256xx_set_iprechg = bq256xx_set_prechrg_curr,
		.bq256xx_set_vindpm = bq256xx_set_input_volt_lim,
		.bq256xx_set_charge_type = bq256xx_set_charge_type,
		.bq256xx_set_ts_ignore = bq256xx_set_ts_ignore,

		.bq256xx_def_ichg = BQ25611D_ICHG_DEF_uA,
		.bq256xx_def_iindpm = BQ256XX_IINDPM_DEF_uA,
		.bq256xx_def_vbatreg = BQ25611D_VBATREG_DEF_uV,
		.bq256xx_def_iterm = BQ256XX_ITERM_DEF_uA,
		.bq256xx_def_iprechg = BQ256XX_IPRECHG_DEF_uA,
		.bq256xx_def_vindpm = BQ256XX_VINDPM_DEF_uV,

		.bq256xx_max_ichg = BQ256XX_ICHG_MAX_uA,
		.bq256xx_max_vbatreg = BQ25611D_VBATREG_MAX_uV,

		.has_usb_detect = true,
	},

	[BQ25618] = {
		.model_id = BQ25618,
		.bq256xx_regmap_config = &bq25618_619_regmap_config,
		.bq256xx_get_ichg = bq25618_619_get_ichg_curr,
		.bq256xx_get_iindpm = bq256xx_get_input_curr_lim,
		.bq256xx_get_vbatreg = bq25618_619_get_chrg_volt,
		.bq256xx_get_iterm = bq25618_619_get_term_curr,
		.bq256xx_get_iprechg = bq25618_619_get_prechrg_curr,
		.bq256xx_get_vindpm = bq256xx_get_input_volt_lim,

		.bq256xx_set_ichg = bq25618_619_set_ichg_curr,
		.bq256xx_set_iindpm = bq256xx_set_input_curr_lim,
		.bq256xx_set_vbatreg = bq25618_619_set_chrg_volt,
		.bq256xx_set_iterm = bq25618_619_set_term_curr,
		.bq256xx_set_iprechg = bq25618_619_set_prechrg_curr,
		.bq256xx_set_vindpm = bq256xx_set_input_volt_lim,
		.bq256xx_set_charge_type = bq256xx_set_charge_type,
		.bq256xx_set_ts_ignore = bq256xx_set_ts_ignore,

		.bq256xx_def_ichg = BQ25618_ICHG_DEF_uA,
		.bq256xx_def_iindpm = BQ256XX_IINDPM_DEF_uA,
		.bq256xx_def_vbatreg = BQ25618_VBATREG_DEF_uV,
		.bq256xx_def_iterm = BQ25618_ITERM_DEF_uA,
		.bq256xx_def_iprechg = BQ25618_IPRECHG_DEF_uA,
		.bq256xx_def_vindpm = BQ256XX_VINDPM_DEF_uV,

		.bq256xx_max_ichg = BQ25618_ICHG_MAX_uA,
		.bq256xx_max_vbatreg = BQ25618_VBATREG_MAX_uV,

		.has_usb_detect = false,
	},

	[BQ25619] = {
		.model_id = BQ25619,
		.bq256xx_regmap_config = &bq25618_619_regmap_config,
		.bq256xx_get_ichg = bq25618_619_get_ichg_curr,
		.bq256xx_get_iindpm = bq256xx_get_input_curr_lim,
		.bq256xx_get_vbatreg = bq25618_619_get_chrg_volt,
		.bq256xx_get_iterm = bq25618_619_get_term_curr,
		.bq256xx_get_iprechg = bq25618_619_get_prechrg_curr,
		.bq256xx_get_vindpm = bq256xx_get_input_volt_lim,

		.bq256xx_set_ichg = bq25618_619_set_ichg_curr,
		.bq256xx_set_iindpm = bq256xx_set_input_curr_lim,
		.bq256xx_set_vbatreg = bq25618_619_set_chrg_volt,
		.bq256xx_set_iterm = bq25618_619_set_term_curr,
		.bq256xx_set_iprechg = bq25618_619_set_prechrg_curr,
		.bq256xx_set_vindpm = bq256xx_set_input_volt_lim,
		.bq256xx_set_charge_type = bq256xx_set_charge_type,
		.bq256xx_set_ts_ignore = bq256xx_set_ts_ignore,

		.bq256xx_def_ichg = BQ25618_ICHG_DEF_uA,
		.bq256xx_def_iindpm = BQ256XX_IINDPM_DEF_uA,
		.bq256xx_def_vbatreg = BQ25618_VBATREG_DEF_uV,
		.bq256xx_def_iterm = BQ25618_ITERM_DEF_uA,
		.bq256xx_def_iprechg = BQ25618_IPRECHG_DEF_uA,
		.bq256xx_def_vindpm = BQ256XX_VINDPM_DEF_uV,

		.bq256xx_max_ichg = BQ25618_ICHG_MAX_uA,
		.bq256xx_max_vbatreg = BQ25618_VBATREG_MAX_uV,

		.has_usb_detect = false,
	},
};

static int bq256xx_power_supply_init(struct bq256xx_device *bq,
		struct power_supply_config *psy_cfg, struct device *dev)
{
	bq->charger = devm_power_supply_register(bq->dev,
						 &bq256xx_power_supply_desc,
						 psy_cfg);
	if (IS_ERR(bq->charger)) {
		dev_err(dev, "power supply register charger failed\n");
		return PTR_ERR(bq->charger);
	}

	return 0;
}

static int bq256xx_hw_init(struct bq256xx_device *bq)
{
	const struct bq256xx_chip_info *info = bq->chip_info;
	struct power_supply_battery_info *bat_info;
	int ret;
	int i;

	bq->wd_reg_val = BQ256XX_WATCHDOG_DIS;
	for (i = 0; i < BQ256XX_NUM_WD_VAL; i++) {
		if (bq->watchdog_timer == bq256xx_watchdog_time[i]) {
			bq->wd_reg_val = i;
			break;
		}
		if (i + 1 < BQ256XX_NUM_WD_VAL &&
		    bq->watchdog_timer > bq256xx_watchdog_time[i] &&
		    bq->watchdog_timer < bq256xx_watchdog_time[i + 1])
			bq->wd_reg_val = i;
	}
	/* An expired watchdog turns charging on */
	if (bq->supervised)
		bq->wd_reg_val = BQ256XX_WATCHDOG_DIS;

	bq->ichg = info->bq256xx_def_ichg;
	bq->vbatreg = info->bq256xx_def_vbatreg;
	bq->iprechg = info->bq256xx_def_iprechg;
	bq->iterm = info->bq256xx_def_iterm;
	bq->init_data.ichg_max = info->bq256xx_max_ichg;
	bq->init_data.vbatreg_max = info->bq256xx_max_vbatreg;

	ret = power_supply_get_battery_info(bq->charger, &bat_info);
	if (ret == -ENOMEM)
		return ret;

	if (ret) {
		/* A supervised device has a battery: something is wrong */
		if (bq->supervised)
			return ret;
		dev_warn(bq->dev, "battery info missing, default values will be applied\n");
	} else {
		/*
		 * Program the battery's own limits: the chip defaults
		 * (e.g. 2.04 A) can exceed what the battery allows.
		 */
		if (bat_info->constant_charge_current_max_ua > 0) {
			bq->ichg = bat_info->constant_charge_current_max_ua;
			bq->init_data.ichg_max = bq->ichg;
		}
		if (bat_info->constant_charge_voltage_max_uv > 0) {
			bq->vbatreg = bat_info->constant_charge_voltage_max_uv;
			bq->init_data.vbatreg_max = bq->vbatreg;
		}
		bq->iprechg = bat_info->precharge_current_ua;
		bq->iterm = bat_info->charge_term_current_ua;
		power_supply_put_battery_info(bq->charger, bat_info);
	}

	ret = bq256xx_program(bq);
	if (ret)
		return ret;

	ret = info->bq256xx_set_iindpm(bq, bq->init_data.iindpm);
	if (ret)
		return ret;

	/* Supervised devices start when the battery temperature is known */
	if (bq->supervised)
		return 0;

	/* Bootloaders (Motorola ABL) may hand over with charging disabled */
	return info->bq256xx_set_charge_type(bq, POWER_SUPPLY_CHARGE_TYPE_FAST);
}

static int bq256xx_parse_dt(struct bq256xx_device *bq,
		struct power_supply_config *psy_cfg, struct device *dev)
{
	int ret = 0;

	psy_cfg->drv_data = bq;
	psy_cfg->fwnode = dev_fwnode(dev);

	ret = device_property_read_u32(bq->dev, "ti,watchdog-timeout-ms",
				       &bq->watchdog_timer);
	if (ret)
		bq->watchdog_timer = BQ256XX_WATCHDOG_DIS;

	if (bq->watchdog_timer > BQ256XX_WATCHDOG_MAX ||
	    bq->watchdog_timer < BQ256XX_WATCHDOG_DIS)
		return -EINVAL;

	ret = device_property_read_u32(bq->dev,
				       "input-voltage-limit-microvolt",
				       &bq->init_data.vindpm);
	if (ret)
		bq->init_data.vindpm = bq->chip_info->bq256xx_def_vindpm;

	ret = device_property_read_u32(bq->dev,
				       "input-current-limit-microamp",
				       &bq->init_data.iindpm);
	if (ret)
		bq->init_data.iindpm = bq->chip_info->bq256xx_def_iindpm;

	bq->init_data.ts_ignore = device_property_read_bool(bq->dev, "ti,no-thermistor");

	return 0;
}

static void bq256xx_put_battery(void *data)
{
	fwnode_handle_put(data);
}

/* The properties are those of Motorola's charger drivers */
static int mmi_get_charger_profile(struct bq256xx_device *bq)
{
	struct mmi_charger *mmi = &bq->mmi;
	struct device *dev = bq->dev;
	int cells, ret;

	cells = device_property_count_u32(dev, "mmi,mmi-temp-zones");
	if (cells <= 0 || cells % MMI_TEMP_ZONE_CELLS ||
	    cells > MMI_TEMP_ZONE_CELLS * MAX_NUM_TEMP_ZONE)
		return -EINVAL;

	ret = device_property_read_u32_array(dev, "mmi,mmi-temp-zones",
					     (u32 *)mmi->temp_zones, cells);
	if (ret)
		return ret;
	mmi->num_temp_zones = cells / MMI_TEMP_ZONE_CELLS;

	ret = device_property_read_u32(dev, "mmi,max-fv-mv",
				       (u32 *)&mmi->max_fv_mv);
	if (ret)
		return ret;

	ret = device_property_read_u32(dev, "mmi,max-fcc-ma",
				       (u32 *)&mmi->max_fcc_ma);
	if (ret)
		return ret;

	ret = device_property_read_u32(dev, "mmi,chrg-iterm-ma",
				       (u32 *)&mmi->chrg_iterm);
	if (ret)
		mmi->chrg_iterm = 300;

	mmi->pres_temp_zone = ZONE_NONE;
	mmi->pres_chrg_step = STEP_NONE;
	mmi->target_fv = mmi->max_fv_mv;
	mmi->target_fcc = -EINVAL;

	return 0;
}

/* From here on nothing but the supervision turns charging on */
static int bq256xx_init_supervision(struct bq256xx_device *bq)
{
	struct fwnode_handle *battery;
	struct device *dev = bq->dev;
	struct gpio_desc *ce_gpio;
	int ret = 0;

	bq256xx_forget_temp(bq);
	bq->user_ichg = INT_MAX;
	bq->user_vbatreg = INT_MAX;
	bq->user_iindpm = INT_MAX;

	battery = fwnode_find_reference(dev_fwnode(dev), "monitored-battery", 0);
	if (!IS_ERR(battery)) {
		ret = devm_add_action_or_reset(dev, bq256xx_put_battery, battery);
		if (ret)
			return ret;
		bq->battery = battery;
		bq->supervised = bq->chip_info->needs_supervision;
	}

	/* Both ways, whatever becomes of the other one */
	ce_gpio = devm_gpiod_get_optional(dev, "ce", bq->supervised ?
					  GPIOD_OUT_LOW : GPIOD_OUT_HIGH);
	if (!IS_ERR(ce_gpio))
		bq->ce_gpio = ce_gpio;

	if (bq->supervised)
		ret = bq256xx_stop_charging(bq);

	if (IS_ERR(ce_gpio))
		return dev_err_probe(dev, PTR_ERR(ce_gpio),
				     "failed to get the charge enable pin\n");
	if (ret || !bq->supervised)
		return ret;

	ret = mmi_get_charger_profile(bq);
	if (ret)
		return dev_err_probe(dev, ret, "no valid charging profile\n");

	if (!IS_ENABLED(CONFIG_EXTCON))
		return 0;

	bq->edev = devm_extcon_dev_allocate(dev, bq256xx_extcon_cable);
	if (IS_ERR(bq->edev))
		return PTR_ERR(bq->edev);

	return devm_extcon_dev_register(dev, bq->edev);
}

/*
 * Nothing watches the battery during sleep: don't sleep with a charger, like
 * Motorola's charger driver, and make sure that one that gets plugged in
 * during sleep does not charge until we are up again.
 */
static int bq256xx_check_asleep(struct bq256xx_device *bq)
{
	struct bq256xx_state state;
	int ret;

	ret = bq256xx_get_state(bq, &state);
	if (ret ? bq->state.online : state.online) {
		dev_dbg(bq->dev, "charger connected, not going to sleep\n");
		return -EBUSY;
	}

	/* Not reachable, but charging is known to be off: can't do better */
	if (ret && bq->off_verified)
		return 0;

	return bq256xx_stop_charging(bq);
}

/* Before anything gets frozen: a refused sleep shall not disturb anyone */
static int bq256xx_pm_notify(struct notifier_block *nb, unsigned long action,
			     void *data)
{
	struct bq256xx_device *bq = container_of(nb, struct bq256xx_device,
						 pm_nb);

	if (action != PM_SUSPEND_PREPARE && action != PM_HIBERNATION_PREPARE)
		return NOTIFY_DONE;

	guard(mutex)(&bq->lock);

	return notifier_from_errno(bq256xx_check_asleep(bq));
}

static int bq256xx_probe(struct i2c_client *client)
{
	const struct i2c_device_id *id = i2c_client_get_device_id(client);
	struct device *dev = &client->dev;
	struct bq256xx_device *bq;
	struct power_supply_config psy_cfg = { };

	int ret;

	bq = devm_kzalloc(dev, sizeof(*bq), GFP_KERNEL);
	if (!bq)
		return -ENOMEM;

	bq->client = client;
	bq->dev = dev;
	bq->chip_info = i2c_get_match_data(client);

	mutex_init(&bq->lock);
	INIT_DELAYED_WORK(&bq->work, bq256xx_work);

	strscpy(bq->model_name, id->name, sizeof(bq->model_name));

	bq->regmap = devm_regmap_init_i2c(client,
					bq->chip_info->bq256xx_regmap_config);

	if (IS_ERR(bq->regmap)) {
		dev_err(dev, "Failed to allocate register map\n");
		return PTR_ERR(bq->regmap);
	}

	i2c_set_clientdata(client, bq);

	ret = bq256xx_init_supervision(bq);
	if (ret)
		return ret;

	ret = bq256xx_parse_dt(bq, &psy_cfg, dev);
	if (ret) {
		dev_err(dev, "Failed to read device tree properties%d\n", ret);
		return ret;
	}

	INIT_WORK(&bq->usb_work, bq256xx_usb_work);
	bq->usb_nb.notifier_call = bq256xx_usb_notifier;

	/* OTG reporting */
	bq->usb2_phy = devm_usb_get_phy(dev, USB_PHY_TYPE_USB2);
	bq->usb3_phy = devm_usb_get_phy(dev, USB_PHY_TYPE_USB3);

	ret = bq256xx_power_supply_init(bq, &psy_cfg, dev);
	if (ret) {
		dev_err(dev, "Failed to register power supply\n");
		return ret;
	}

	/*
	 * Between the power supply, which the updates use, and the IRQ, which
	 * starts them: released after the IRQ and before the power supply.
	 */
	ret = devm_add_action_or_reset(dev, bq256xx_quiesce, bq);
	if (ret)
		return ret;

	mutex_lock(&bq->lock);
	ret = bq256xx_hw_init(bq);
	bq->detect_boot = bq->supervised;
	if (!ret)
		bq->ready = true;
	mutex_unlock(&bq->lock);
	if (ret) {
		dev_err(dev, "Cannot initialize the chip.\n");
		return ret;
	}

	/* Register after the power supplies so devm runs it first. */
	ret = devm_add_action_or_reset(dev, bq256xx_charger_reset, bq);
	if (ret)
		return ret;

	if (!IS_ERR_OR_NULL(bq->usb2_phy))
		usb_register_notifier(bq->usb2_phy, &bq->usb_nb);

	if (!IS_ERR_OR_NULL(bq->usb3_phy))
		usb_register_notifier(bq->usb3_phy, &bq->usb_nb);

	if (client->irq) {
		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						bq256xx_irq_handler_thread,
						IRQF_TRIGGER_FALLING |
						IRQF_ONESHOT,
						dev_name(&client->dev), bq);
		if (ret < 0)
			return ret;
	}

	if (bq->supervised) {
		bq->pm_nb.notifier_call = bq256xx_pm_notify;
		ret = register_pm_notifier(&bq->pm_nb);
		if (ret)
			return ret;
	}

	/* An adapter may already be plugged in */
	bq256xx_refresh(bq);

	return 0;
}

/* Whatever follows may not watch the battery: leave with charging off */
static void bq256xx_shutdown(struct i2c_client *client)
{
	struct bq256xx_device *bq = i2c_get_clientdata(client);

	if (client->irq)
		disable_irq(client->irq);

	bq256xx_quiesce(bq);
}

static int bq256xx_suspend(struct device *dev)
{
	struct bq256xx_device *bq = dev_get_drvdata(dev);
	int ret;

	if (!bq->supervised)
		return 0;

	guard(mutex)(&bq->lock);

	ret = bq256xx_check_asleep(bq);
	if (!ret)
		bq->suspended = true;

	return ret;
}

static int bq256xx_resume(struct device *dev)
{
	struct bq256xx_device *bq = dev_get_drvdata(dev);

	if (!bq->supervised)
		return 0;

	guard(mutex)(&bq->lock);

	bq->suspended = false;
	bq256xx_kick(bq);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(bq256xx_pm_ops, bq256xx_suspend, bq256xx_resume);

static const struct i2c_device_id bq256xx_i2c_ids[] = {
	{ .name = "bq25600", .driver_data = (kernel_ulong_t)&bq256xx_chip_info_tbl[BQ25600] },
	{ .name = "bq25600d", .driver_data = (kernel_ulong_t)&bq256xx_chip_info_tbl[BQ25600D] },
	{ .name = "bq25601", .driver_data = (kernel_ulong_t)&bq256xx_chip_info_tbl[BQ25601] },
	{ .name = "bq25601d", .driver_data = (kernel_ulong_t)&bq256xx_chip_info_tbl[BQ25601D] },
	{ .name = "bq25611d", .driver_data = (kernel_ulong_t)&bq256xx_chip_info_tbl[BQ25611D] },
	{ .name = "bq25618", .driver_data = (kernel_ulong_t)&bq256xx_chip_info_tbl[BQ25618] },
	{ .name = "bq25619", .driver_data = (kernel_ulong_t)&bq256xx_chip_info_tbl[BQ25619] },
	{ .name = "sgm41542", .driver_data = (kernel_ulong_t)&bq256xx_chip_info_tbl[SGM41542] },
	{ }
};
MODULE_DEVICE_TABLE(i2c, bq256xx_i2c_ids);

static const struct of_device_id bq256xx_of_match[] = {
	{ .compatible = "ti,bq25600", .data = &bq256xx_chip_info_tbl[BQ25600] },
	{ .compatible = "ti,bq25600d", .data = &bq256xx_chip_info_tbl[BQ25600D] },
	{ .compatible = "ti,bq25601", .data = &bq256xx_chip_info_tbl[BQ25601] },
	{ .compatible = "ti,bq25601d", .data = &bq256xx_chip_info_tbl[BQ25601D] },
	{ .compatible = "ti,bq25611d", .data = &bq256xx_chip_info_tbl[BQ25611D] },
	{ .compatible = "ti,bq25618", .data = &bq256xx_chip_info_tbl[BQ25618] },
	{ .compatible = "ti,bq25619", .data = &bq256xx_chip_info_tbl[BQ25619] },
	{ .compatible = "sgmicro,sgm41542", .data = &bq256xx_chip_info_tbl[SGM41542] },
	{}
};
MODULE_DEVICE_TABLE(of, bq256xx_of_match);

static const struct acpi_device_id bq256xx_acpi_match[] = {
	{ "bq25600", (kernel_ulong_t)&bq256xx_chip_info_tbl[BQ25600] },
	{ "bq25600d", (kernel_ulong_t)&bq256xx_chip_info_tbl[BQ25600D] },
	{ "bq25601", (kernel_ulong_t)&bq256xx_chip_info_tbl[BQ25601] },
	{ "bq25601d", (kernel_ulong_t)&bq256xx_chip_info_tbl[BQ25601D] },
	{ "bq25611d", (kernel_ulong_t)&bq256xx_chip_info_tbl[BQ25611D] },
	{ "bq25618", (kernel_ulong_t)&bq256xx_chip_info_tbl[BQ25618] },
	{ "bq25619", (kernel_ulong_t)&bq256xx_chip_info_tbl[BQ25619] },
	{}
};
MODULE_DEVICE_TABLE(acpi, bq256xx_acpi_match);

static struct i2c_driver bq256xx_driver = {
	.driver = {
		.name = "bq256xx-charger",
		.of_match_table = bq256xx_of_match,
		.acpi_match_table = bq256xx_acpi_match,
		.pm = pm_sleep_ptr(&bq256xx_pm_ops),
	},
	.probe = bq256xx_probe,
	.shutdown = bq256xx_shutdown,
	.id_table = bq256xx_i2c_ids,
};
module_i2c_driver(bq256xx_driver);

MODULE_AUTHOR("Ricardo Rivera-Matos <r-rivera-matos@ti.com>");
MODULE_DESCRIPTION("bq256xx charger driver");
MODULE_LICENSE("GPL v2");
