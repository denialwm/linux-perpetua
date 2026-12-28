// SPDX-License-Identifier: GPL-2.0-only
/*
 * Southchip SC8541 dual 2:1 switched-capacitor charge pump driver.
 *
 * Probe programs the hardware protection thresholds, watchdog state, OVP gate,
 * and 2:1 mode with direct charging left disabled, then logs an initial ADC
 * telemetry snapshot.
 *
 * On the master instance (nodes without "southchip,slave-mode"), probe arms a
 * one-second delayed work loop implementing 2:1 USB PD PPS direct charging on
 * top of the coordination helpers exported by xiaomi_mca_chg. When a slave
 * SC8541 instance is present, the master brings it online in parallel for
 * higher PPS power (up to 67W MiPPS) and steps back cleanly to single-pump
 * mode during CV taper before handing off to the main buck charger.
 */
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/power/sc8541.h>
#include <linux/power/xiaomi_mca_chg.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/string.h>
#include <linux/timekeeping.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#define SC8541_REG_DEVICE_ID		0x22
#define SC8541_DEVICE_ID		0x41

#define SC8541_REG_VBAT_OVP		0x00
#define SC8541_REG_VBAT_OVP_ALARM	0x01
#define SC8541_REG_02			0x02
#define SC8541_REG_03			0x03
#define SC8541_REG_05			0x05
#define SC8541_REG_BUS_OVP		0x06
#define SC8541_REG_07			0x07
#define SC8541_REG_BUS_OCP		0x08
#define SC8541_REG_0A			0x0a
#define SC8541_REG_0B			0x0b
#define SC8541_REG_0C			0x0c
#define SC8541_REG_0D			0x0d
#define SC8541_REG_USB_OVP		0x0e
#define SC8541_REG_CHARGE_CTRL		0x0f
#define SC8541_REG_WDT_CTRL		0x10
#define SC8541_REG_11			0x11
#define SC8541_REG_12			0x12
#define SC8541_REG_13			0x13
#define SC8541_REG_14			0x14
#define SC8541_REG_16			0x16
#define SC8541_REG_1C			0x1c
#define SC8541_REG_20			0x20
#define SC8541_REG_21			0x21
#define SC8541_REG_ADC_CTRL		0x23
#define SC8541_REG_24			0x24

#define SC8541_REG_IBUS_ADC_H		0x25
#define SC8541_REG_IBUS_ADC_L		0x26
#define SC8541_REG_VBUS_ADC_H		0x27
#define SC8541_REG_VBUS_ADC_L		0x28
#define SC8541_REG_VAC1_ADC_H		0x29
#define SC8541_REG_VAC1_ADC_L		0x2a
#define SC8541_REG_VAC2_ADC_H		0x2b
#define SC8541_REG_VAC2_ADC_L		0x2c
#define SC8541_REG_VOUT_ADC_H		0x2d
#define SC8541_REG_VOUT_ADC_L		0x2e
#define SC8541_REG_VBAT_ADC_H		0x2f
#define SC8541_REG_VBAT_ADC_L		0x30
#define SC8541_REG_IBAT_ADC_H		0x31
#define SC8541_REG_IBAT_ADC_L		0x32
#define SC8541_REG_TSBUS_ADC_H		0x33
#define SC8541_REG_TSBUS_ADC_L		0x34
#define SC8541_REG_TSBAT_ADC_H		0x35
#define SC8541_REG_TSBAT_ADC_L		0x36
#define SC8541_REG_TDIE_ADC_H		0x37
#define SC8541_REG_TDIE_ADC_L		0x38
#define SC8541_REG_OVPGATE_CTRL		0x40
#define SC8541_REG_41			0x41

#define SC8541_REG_FAULT_15		0x15
#define SC8541_REG_FAULT_17		0x17
#define SC8541_REG_FAULT_18		0x18
#define SC8541_REG_FAULT_19		0x19
#define SC8541_REG_FAULT_1A		0x1a
#define SC8541_REG_FAULT_1B		0x1b
#define SC8541_REG_FAULT_1D		0x1d
#define SC8541_REG_FAULT_1E		0x1e

#define SC8541_CHARGE_ENABLE		0x10
#define SC8541_CHARGE_PUMP_ENABLE	0x80
#define SC8541_ADC_ENABLE		0x80
#define SC8541_OVPGATE_MANUAL_EN	0x40
#define SC8541_OVPGATE_EN		0x20
#define SC8541_BUSUCP_DISABLE		0x80
#define SC8541_CP_SWITCHING_STAT	BIT(6)
#define SC8541_VBUS_ERRORHI		0x10
#define SC8541_VBUS_ERRORLO		0x08

/* 0x10 WDT_CTRL bits[4:2]: bit2=WDT_DIS, bits[4:3]=WDT_TIME (2 -> 5 s). */
#define SC8541_WDT_MASK			0x1c
#define SC8541_WDT_DISABLE		0x04
#define SC8541_WDT_5S			0x10
#define SC8541_FAULT_1B_WD_TIMEOUT	BIT(0)

#define SC8541_STOP_RETRIES		3U
/* Allow 1 s margin past the 5 s hardware watchdog before touching I2C again. */
#define SC8541_WDT_EXPIRE_GUARD_S	6U

/*
 * Fatal fault masks:
 * 0x18: bit7=VBAT_OVP | bit4=IBAT_OCP | bit1=VBUS_OVP (ignore VBAT_OVP_ALARM).
 * 0x19: bit7=IBUS_OCP | bit5=IBUS_UCP_FALL.
 */
#define SC8541_FAULT_18_MASK		0x92
#define SC8541_FAULT_19_MASK		0xa0

#define SC8541_POLL_INTERVAL_MS		1000U
#define SC8541_IDLE_POLL_INTERVAL_MS	30000U
#define SC8541_TELEMETRY_TICKS		5U
#define SC8541_ADC_SETTLE_MS		300U
#define SC8541_OPEN_PATH_SETTLE_MS	100U
#define SC8541_RESTART_COOLDOWN_TICKS	5U
#define SC8541_SELF_STOP_MAX_RETRIES	3U
#define SC8541_SELF_STOP_BACKOFF_STEP_S	15U
#define SC8541_SELF_STOP_BACKOFF_MAX_TICKS	60U
#define SC8541_STABLE_TICKS		30U
#define SC8541_SLAVE_RETRY_TICKS	5U
#define SC8541_BUSUCP_ENABLE_IBUS_MA	600U
#define SC8541_DUAL_MIN_TARGET_MA	2500U
#define SC8541_DUAL_MASTER_MIN_IBUS_MA	1800U
#define SC8541_SLAVE_ENABLE_WAIT_MS	150U
#define SC8541_OPEN_PATH_CURRENT_MA	2000U
#define SC8541_VBUS_TUNE_STEP_MV	40U
#define SC8541_VBUS_TUNE_FLOOR_MV	6800U
#define SC8541_VBUS_TUNE_ATTEMPTS	10U
#define SC8541_VBUS_TUNE_SETTLE_MS	200U
#define SC8541_OPEN_PATH_ATTEMPTS	10U
#define SC8541_OPEN_PATH_BUSUCP_RETRY	5U
#define SC8541_OPEN_PATH_WAIT_MS	300U
#define SC8541_OPEN_PATH_STEP_MV	40U
#define SC8541_OPEN_PATH_RETRY_MS	200U
#define SC8541_VBUS_WINDOW_LOW_MV	120U
#define SC8541_VBUS_WINDOW_HIGH_MV	280U

/*
 * 6100 mA combined IBUS target matches Xiaomi MIX Flip 2 (bixi) 67 W MiPPS
 * stock charge-pump ceiling; single-pump ceiling is bounded by per-pump OCP.
 */
#define SC8541_TARGET_IBUS_MIN_MA	1500U
#define SC8541_TARGET_IBUS_MAX_MA	6100U
#define SC8541_PPS_REQ_SINGLE_MAX_MA	3500U
#define SC8541_PPS_REQ_DUAL_MAX_MA	6100U
#define SC8541_PPS_MIN_VOLTAGE_MV	9000U
#define SC8541_PPS_MIN_CURRENT_MA	2000U
#define SC8541_PPS_LOOP_FLOOR_MV	7000U
#define SC8541_PPS_CEIL_MV		10800U
#define SC8541_PPS_STEP_MV		20U
#define SC8541_PPS_START_OFFSET_MV	200U
#define SC8541_PPS_LOOP_STEP_MV		40U
#define SC8541_PPS_LOOP_FAST_STEP_MV	60U
#define SC8541_PPS_LOOP_FAST_ERR_MA	800U

/* DT hardware-protection register bounds and default non-battery thresholds. */
#define SC8541_VBAT_OVP_MIN_MV		3840U
#define SC8541_VBAT_OVP_MAX_MV		5000U
#define SC8541_VBAT_OVP_STEP_MV		10U
#define SC8541_VBAT_OVP_MARGIN_MIN_MV	50U
#define SC8541_VBAT_OVP_MARGIN_MAX_MV	250U

#define SC8541_VBUS_OVP_MIN_MV		7000U
#define SC8541_VBUS_OVP_MAX_MV		13350U
#define SC8541_VBUS_OVP_STEP_MV		50U
#define SC8541_VBUS_OVP_DEFAULT_MV	13000U

#define SC8541_IBUS_OCP_MIN_MA		1000U
#define SC8541_IBUS_OCP_MAX_MA		8750U
#define SC8541_IBUS_OCP_STEP_MA		250U
#define SC8541_IBUS_OCP_DEFAULT_MA	4000U

#define SC8541_VUSB_OVP_MIN_MV		11000U
#define SC8541_VUSB_OVP_MAX_MV		18000U
#define SC8541_VUSB_OVP_STEP_MV		1000U
#define SC8541_VUSB_OVP_DEFAULT_MV	14000U

#define SC8541_CELL_VMIN_FLOOR_MV	3000U
#define SC8541_CELL_VMAX_MIN_MV		4000U
#define SC8541_CELL_VMAX_MAX_MV		4650U

#define SC8541_CHARGE_TIMEOUT_MIN_S	600U
#define SC8541_CHARGE_TIMEOUT_MAX_S	21600U
#define SC8541_CHARGE_TIMEOUT_DEFAULT_S	10800U
#define SC8541_MAX_STEP_POINTS		8U

#define SC8541_OVP_GUARD_TICKS		3U

#define SC8541_CELL_SOC_START_MAX	100
#define SC8541_CELL_SOC_MAX		100
#define SC8541_TAPER_RECHARGE_SOC	97
#define SC8541_CELL_TEMP_MIN		130
#define SC8541_CELL_TEMP_COOL_MAX	180
#define SC8541_CELL_TEMP_WARM_LOW	230
#define SC8541_CELL_TEMP_MAX		450

#define SC8541_TAPER_MIN_IBUS_MA	220U
#define SC8541_TAPER_LOW_IBUS_TICKS	5U
#define SC8541_ZERO_IBUS_MA		100U
#define SC8541_ZERO_IBUS_TICKS		5U

#define SC8541_VBUS_MIN_MV		6500U
#define SC8541_VBUS_MAX_MV		11500U
#define SC8541_TDIE_SOFT_LIMIT_C	82U
#define SC8541_TDIE_MAX_C		90U

struct sc8541_field_update {
	u8 reg;
	u8 mask;
	u8 val;
};

/*
 * Baseline SC8541 register initialization sequence matching Xiaomi MIX Flip 2
 * (bixi) stock SC8541 charger configuration. Battery/bus OVP and OCP limits
 * (0x00, 0x01, 0x06, 0x08, 0x0e) are programmed separately from DT.
 */
static const struct sc8541_field_update sc8541_base_init[] = {
	/* 0x0F CHG_CTRL: clear REG_RST (bit 7) and CHARGE_ENABLE (bit 4). */
	{ SC8541_REG_CHARGE_CTRL, SC8541_CHARGE_PUMP_ENABLE | SC8541_CHARGE_ENABLE, 0x00 },
	/* 0x10 WDT_CTRL: keep watchdog disabled while idle; armed (5 s) when switching. */
	{ SC8541_REG_WDT_CTRL, SC8541_WDT_MASK, SC8541_WDT_DISABLE },
	/* 0x23/0x24 ADC_CTRL: continuous ADC mode (bit 6 = 0), unmask all channels. */
	{ SC8541_REG_ADC_CTRL, 0x43, 0x00 },
	{ SC8541_REG_24, 0x7f, 0x00 },
	/* 0x02/0x03 IBAT_OCP / IBAT_OCP_ALARM: stock bixi secondary-side IBAT protection. */
	{ SC8541_REG_02, 0xff, 0xd0 },
	{ SC8541_REG_03, 0xff, 0xc4 },
	/* 0x05 IBUS_UCP: clear bit 7 to enable under-current protection. */
	{ SC8541_REG_05, SC8541_BUSUCP_DISABLE, 0x00 },
	/* 0x07 VBUS_OVP_ALARM: stock bixi alarm threshold and enable bits. */
	{ SC8541_REG_07, 0xff, 0xa2 },
	/* 0x08 BUS_OCP: clear bit 7 to enable hardware IBUS OCP comparator. */
	{ SC8541_REG_BUS_OCP, 0x80, 0x00 },
	/* 0x0A/0x0B/0x0C/0x0D: stock bixi switching frequency, SS timeout, and regulation. */
	{ SC8541_REG_0A, 0x0c, 0x0c },
	{ SC8541_REG_0B, 0xff, 0x82 },
	{ SC8541_REG_0C, 0xff, 0x00 },
	{ SC8541_REG_0D, 0xff, 0x00 },
	/* 0x11/0x12/0x20: stock bixi PMID2OUT/sense-resistor/misc protection controls. */
	{ SC8541_REG_11, 0x0c, 0x0c },
	{ SC8541_REG_11, 0x70, 0x70 },
	{ SC8541_REG_12, 0x80, 0x80 },
	{ SC8541_REG_20, 0x20, 0x20 },
	/* 0x0F CHG_CTRL: clear bit 3 -> 2:1 switched-capacitor mode. */
	{ SC8541_REG_CHARGE_CTRL, 0x08, 0x00 },
};

struct sc8541_battery_limits {
	u32 v_min_mv;
	u32 v_max_mv;
	u32 vbat_ovp_mv;
	u32 vbat_ovp_alarm_mv;
	u32 vbus_ovp_mv;
	u32 ibus_ocp_ma;
	u32 vusb_ovp_mv;
	u32 charge_timeout_s;

	/* Derived CV / taper / hard-guard thresholds anchored to v_max_mv. */
	u32 slow_ramp_mv;
	u32 dual_enter_mv;
	u32 dual_exit_mv;
	u32 cv_hold_mv;
	u32 cv_taper_mv;
	u32 cv_fast_mv;
	u32 cool_taper_mv;
	u32 start_max_mv;
	u32 stop_mv;
	u32 hard_stop_mv;
	u32 recharge_mv;
	u32 adc_slow_ramp_mv;
	u32 adc_cv_hold_mv;
	u32 adc_cv_taper_mv;
	u32 adc_cv_fast_mv;
	u32 adc_hard_stop_mv;

	u32 step_count;
	u32 step_mv[SC8541_MAX_STEP_POINTS];
	u32 step_ma[SC8541_MAX_STEP_POINTS];
};

struct sc8541_telemetry {
	u32 vbus_mv;
	u32 ibus_ma;
	u32 vbat_mv;
	u32 ibat_ma;
	u16 tdie_c;
};

struct sc8541_pps_status {
	u32 min_mv;
	u32 max_mv;
	u32 max_ma;
	u32 vbus_uv;
	int t_min;
	int t_max;
};

struct sc8541_cells {
	u32 vbat_min_mv;
	u32 vbat_max_mv;
	int soc_max;
};

struct sc8541_admission {
	struct sc8541_pps_status pps;
	struct sc8541_cells cells;
};

struct sc8541_data {
	struct i2c_client *client;
	struct delayed_work work;
	struct notifier_block psy_nb;
	/* Serializes pump state, work loop, and hardware I2C operations. */
	struct mutex lock;

	bool is_slave;
	bool enable_dual;
	u32 target_ibus_ma;
	struct sc8541_battery_limits lim;

	bool psy_nb_reg;
	bool awake_held;
	bool suspended;
	bool stopped;
	bool started;
	bool active;
	bool busucp_enabled;
	bool slave_active;
	bool slave_busucp_enabled;
	u32 slave_cooldown_ticks;
	u32 taper_low_ibus_ticks;
	u32 zero_ibus_ticks;
	bool taper_handoff_done;
	bool self_stop_latched;
	bool stop_fault_latched;
	time64_t fault_boottime_s;
	bool timeout_latched;
	bool cp_timer_running;
	time64_t cp_session_start_s;
	u32 self_stop_count;
	u32 stable_ticks;
	u32 ovp_guard_ticks;
	u32 v_req_mv;
	u32 ticks;
	u32 cooldown_ticks;
	const char *last_idle_reason;
};

static struct i2c_driver sc8541_driver;
static DEFINE_MUTEX(sc8541_slave_lock);
static struct i2c_client *sc8541_slave_client;

static void sc8541_register_slave(struct i2c_client *client)
{
	mutex_lock(&sc8541_slave_lock);
	if (sc8541_slave_client)
		put_device(&sc8541_slave_client->dev);
	get_device(&client->dev);
	sc8541_slave_client = client;
	mutex_unlock(&sc8541_slave_lock);
}

static void sc8541_unregister_slave(struct i2c_client *client)
{
	mutex_lock(&sc8541_slave_lock);
	if (sc8541_slave_client == client) {
		put_device(&sc8541_slave_client->dev);
		sc8541_slave_client = NULL;
	}
	mutex_unlock(&sc8541_slave_lock);
}

static struct i2c_client *sc8541_get_slave(void)
{
	struct i2c_client *slave = NULL;

	mutex_lock(&sc8541_slave_lock);
	if (sc8541_slave_client) {
		get_device(&sc8541_slave_client->dev);
		slave = sc8541_slave_client;
	}
	mutex_unlock(&sc8541_slave_lock);

	return slave;
}

static int sc8541_read_u8(struct i2c_client *client, u8 reg, u8 *val)
{
	int ret = i2c_smbus_read_byte_data(client, reg);

	if (ret < 0)
		return ret;
	*val = (u8)ret;
	return 0;
}

static int sc8541_update_bits(struct i2c_client *client, u8 reg, u8 mask,
			      u8 val)
{
	u8 old, next;
	int ret;

	ret = sc8541_read_u8(client, reg, &old);
	if (ret)
		return ret;
	next = (old & ~mask) | (val & mask);
	return i2c_smbus_write_byte_data(client, reg, next);
}

static int sc8541_set_bits(struct i2c_client *client, u8 reg, u8 bits)
{
	return sc8541_update_bits(client, reg, bits, bits);
}

static int sc8541_clear_bits(struct i2c_client *client, u8 reg, u8 bits)
{
	return sc8541_update_bits(client, reg, bits, 0);
}

static int sc8541_set_ovpgate(struct i2c_client *client, bool enable)
{
	u8 val;
	int ret;

	ret = sc8541_set_bits(client, SC8541_REG_OVPGATE_CTRL,
			      SC8541_OVPGATE_MANUAL_EN);
	if (ret)
		return ret;

	if (enable)
		ret = sc8541_set_bits(client, SC8541_REG_OVPGATE_CTRL,
				      SC8541_OVPGATE_EN);
	else
		ret = sc8541_clear_bits(client, SC8541_REG_OVPGATE_CTRL,
					SC8541_OVPGATE_EN);
	if (ret)
		return ret;

	ret = sc8541_read_u8(client, SC8541_REG_OVPGATE_CTRL, &val);
	if (ret)
		return ret;

	if (!!(val & SC8541_OVPGATE_EN) != enable) {
		dev_warn(&client->dev,
			 "SC8541: OVPGATE readback mismatch: 0x40=0x%02x, expected=%d\n",
			 val, enable);
		return -EIO;
	}

	return 0;
}

/**
 * sc8541_ext_set_ovpgate - toggle a bound SC8541's OVPGATE under its locks
 * @client: I2C client resolved from the companion device's DT phandle
 * @enable: true to close USB-IN path (normal charging), false to isolate
 */
int sc8541_ext_set_ovpgate(struct i2c_client *client, bool enable)
{
	struct sc8541_data *data;
	int ret;

	if (!client)
		return -EINVAL;

	device_lock(&client->dev);
	if (client->dev.driver != &sc8541_driver.driver) {
		device_unlock(&client->dev);
		return -ENODEV;
	}
	data = i2c_get_clientdata(client);
	if (!data) {
		device_unlock(&client->dev);
		return -ENODEV;
	}
	mutex_lock(&data->lock);
	if (READ_ONCE(data->stopped)) {
		mutex_unlock(&data->lock);
		device_unlock(&client->dev);
		return -ESHUTDOWN;
	}
	if (data->active || data->stop_fault_latched) {
		mutex_unlock(&data->lock);
		device_unlock(&client->dev);
		return -EBUSY;
	}
	ret = sc8541_set_ovpgate(client, enable);
	mutex_unlock(&data->lock);
	device_unlock(&client->dev);

	return ret;
}
EXPORT_SYMBOL_GPL(sc8541_ext_set_ovpgate);

static int sc8541_wdt_set(struct i2c_client *client, bool enable)
{
	u8 expected = enable ? SC8541_WDT_5S : SC8541_WDT_DISABLE;
	u8 val = 0;
	int ret;

	ret = sc8541_update_bits(client, SC8541_REG_WDT_CTRL,
				 SC8541_WDT_MASK, expected);
	if (ret)
		return ret;

	ret = sc8541_read_u8(client, SC8541_REG_WDT_CTRL, &val);
	if (ret)
		return ret;

	if ((val & SC8541_WDT_MASK) != expected) {
		dev_err(&client->dev,
			"SC8541: WDT readback mismatch: 0x10=0x%02x, expected=0x%02x\n",
			val, expected);
		return -EIO;
	}

	return 0;
}

static int sc8541_wdt_kick(struct i2c_client *client)
{
	u8 f1b = 0;
	int ret;

	ret = sc8541_read_u8(client, SC8541_REG_FAULT_1B, &f1b);
	if (ret)
		return ret;
	if (f1b & SC8541_FAULT_1B_WD_TIMEOUT) {
		dev_err(&client->dev,
			"SC8541 at 0x%02x: hardware watchdog expired (0x1b=0x%02x)\n",
			client->addr, f1b);
		return -ETIMEDOUT;
	}

	return sc8541_wdt_set(client, true);
}

static int sc8541_program_safety_limits(struct sc8541_data *data)
{
	struct i2c_client *client = data->client;
	const struct sc8541_battery_limits *lim = &data->lim;
	u8 vbat_ovp_reg, vbat_alm_reg, vbus_ovp_reg, ibus_ocp_reg, vusb_ovp_reg;
	unsigned int i;
	int ret;

	vbat_ovp_reg = (u8)((lim->vbat_ovp_mv - SC8541_VBAT_OVP_MIN_MV) /
			    SC8541_VBAT_OVP_STEP_MV);
	vbat_alm_reg = (u8)((lim->vbat_ovp_alarm_mv - SC8541_VBAT_OVP_MIN_MV) /
			    SC8541_VBAT_OVP_STEP_MV);
	vbus_ovp_reg = (u8)((lim->vbus_ovp_mv - SC8541_VBUS_OVP_MIN_MV) /
			    SC8541_VBUS_OVP_STEP_MV);
	ibus_ocp_reg = (u8)((lim->ibus_ocp_ma - SC8541_IBUS_OCP_MIN_MA) /
			    SC8541_IBUS_OCP_STEP_MA);
	vusb_ovp_reg = (u8)(((lim->vusb_ovp_mv - SC8541_VUSB_OVP_MIN_MV) /
			     SC8541_VUSB_OVP_STEP_MV) << 5);

	for (i = 0; i < ARRAY_SIZE(sc8541_base_init); i++) {
		const struct sc8541_field_update *u = &sc8541_base_init[i];

		ret = sc8541_update_bits(client, u->reg, u->mask, u->val);
		if (ret)
			return ret;
	}

	ret = sc8541_update_bits(client, SC8541_REG_VBAT_OVP, 0xff,
				 vbat_ovp_reg);
	if (ret)
		return ret;
	ret = sc8541_update_bits(client, SC8541_REG_VBAT_OVP_ALARM, 0xff,
				 vbat_alm_reg);
	if (ret)
		return ret;
	ret = sc8541_update_bits(client, SC8541_REG_BUS_OVP, 0xff,
				 vbus_ovp_reg);
	if (ret)
		return ret;
	ret = sc8541_update_bits(client, SC8541_REG_BUS_OCP, 0x1f,
				 ibus_ocp_reg);
	if (ret)
		return ret;
	ret = sc8541_update_bits(client, SC8541_REG_USB_OVP, 0xe0,
				 vusb_ovp_reg);
	if (ret)
		return ret;

	/*
	 * Open OVPGATE right after safety thresholds are programmed: it sits
	 * in series between USB-IN and the main buck charger.
	 */
	return sc8541_set_ovpgate(client, true);
}

static int sc8541_read_adc(struct i2c_client *client, u8 hi_reg, u8 lo_reg,
			   u16 *out)
{
	u8 hi, lo;
	int ret;

	ret = sc8541_read_u8(client, hi_reg, &hi);
	if (ret)
		return ret;
	ret = sc8541_read_u8(client, lo_reg, &lo);
	if (ret)
		return ret;

	*out = ((u16)hi << 8) | lo;
	return 0;
}

static int sc8541_read_telemetry(struct i2c_client *client,
				 struct sc8541_telemetry *tel)
{
	u16 vbus, ibus, vbat, ibat, tdie;
	int ret;

	ret = sc8541_read_adc(client, SC8541_REG_VBUS_ADC_H,
			      SC8541_REG_VBUS_ADC_L, &vbus);
	if (ret)
		return ret;
	ret = sc8541_read_adc(client, SC8541_REG_IBUS_ADC_H,
			      SC8541_REG_IBUS_ADC_L, &ibus);
	if (ret)
		return ret;
	ret = sc8541_read_adc(client, SC8541_REG_VBAT_ADC_H,
			      SC8541_REG_VBAT_ADC_L, &vbat);
	if (ret)
		return ret;
	ret = sc8541_read_adc(client, SC8541_REG_IBAT_ADC_H,
			      SC8541_REG_IBAT_ADC_L, &ibat);
	if (ret)
		return ret;
	ret = sc8541_read_adc(client, SC8541_REG_TDIE_ADC_H,
			      SC8541_REG_TDIE_ADC_L, &tdie);
	if (ret)
		return ret;

	tel->vbus_mv = (u32)vbus * 375U / 100U;
	tel->ibus_ma = (u32)ibus * 25U / 10U;
	tel->vbat_mv = (u32)vbat * 125U / 100U;
	tel->ibat_ma = (u32)ibat * 3125U / 1000U;
	tel->tdie_c = tdie >> 1;
	return 0;
}

static int sc8541_read_faults(struct i2c_client *client, u8 faults[4])
{
	int ret;

	ret = sc8541_read_u8(client, SC8541_REG_FAULT_15, &faults[0]);
	if (ret)
		return ret;
	ret = sc8541_read_u8(client, SC8541_REG_FAULT_17, &faults[1]);
	if (ret)
		return ret;
	ret = sc8541_read_u8(client, SC8541_REG_FAULT_18, &faults[2]);
	if (ret)
		return ret;
	return sc8541_read_u8(client, SC8541_REG_FAULT_19, &faults[3]);
}

static void sc8541_dump_cp_diagnostics(struct i2c_client *client,
				       u32 v_req_mv, u32 ma)
{
	static const u8 regs[16] = {
		SC8541_REG_FAULT_15, SC8541_REG_FAULT_17, SC8541_REG_FAULT_18,
		SC8541_REG_FAULT_19, SC8541_REG_FAULT_1A, SC8541_REG_FAULT_1B,
		SC8541_REG_05, SC8541_REG_0B, SC8541_REG_CHARGE_CTRL,
		SC8541_REG_WDT_CTRL, SC8541_REG_13, SC8541_REG_14,
		SC8541_REG_16, SC8541_REG_1C, SC8541_REG_21,
		SC8541_REG_OVPGATE_CTRL,
	};
	struct sc8541_telemetry tel = {};
	u8 vals[16];
	u8 low[19];
	u8 r1d = 0xff, r1e = 0xff, r20 = 0xff, r22 = 0xff;
	u8 r23 = 0xff, r24 = 0xff, r41 = 0xff;
	u16 vout_raw = 0, vac1_raw = 0, vac2_raw = 0;
	u16 tsbus_raw = 0, tsbat_raw = 0;
	unsigned int i;

	memset(vals, 0xff, sizeof(vals));
	memset(low, 0xff, sizeof(low));

	for (i = 0; i < ARRAY_SIZE(regs); i++)
		sc8541_read_u8(client, regs[i], &vals[i]);
	sc8541_read_telemetry(client, &tel);
	sc8541_read_adc(client, SC8541_REG_VOUT_ADC_H, SC8541_REG_VOUT_ADC_L,
			&vout_raw);

	dev_warn(&client->dev,
		 "SC8541: CP mismatch: PPS %u mV/%u mA, VBUS=%u VBAT=%u VOUT=%u mV, 15=%02x 17=%02x 18=%02x 19=%02x 1a=%02x 1b=%02x 05=%02x 0b=%02x 0f=%02x 10=%02x 13=%02x 14=%02x 16=%02x 1c=%02x 21=%02x 40=%02x\n",
		 v_req_mv, ma, tel.vbus_mv, tel.vbat_mv,
		 (u32)vout_raw * 125U / 100U,
		 vals[0], vals[1], vals[2], vals[3], vals[4], vals[5],
		 vals[6], vals[7], vals[8], vals[9], vals[10], vals[11],
		 vals[12], vals[13], vals[14], vals[15]);

	for (i = 0; i < ARRAY_SIZE(low); i++)
		sc8541_read_u8(client, (u8)i, &low[i]);
	sc8541_read_u8(client, SC8541_REG_FAULT_1D, &r1d);
	sc8541_read_u8(client, SC8541_REG_FAULT_1E, &r1e);
	sc8541_read_u8(client, SC8541_REG_20, &r20);
	sc8541_read_u8(client, SC8541_REG_DEVICE_ID, &r22);
	sc8541_read_u8(client, SC8541_REG_ADC_CTRL, &r23);
	sc8541_read_u8(client, SC8541_REG_24, &r24);
	sc8541_read_u8(client, SC8541_REG_41, &r41);
	sc8541_read_adc(client, SC8541_REG_VAC1_ADC_H, SC8541_REG_VAC1_ADC_L,
			&vac1_raw);
	sc8541_read_adc(client, SC8541_REG_VAC2_ADC_H, SC8541_REG_VAC2_ADC_L,
			&vac2_raw);
	sc8541_read_adc(client, SC8541_REG_TSBUS_ADC_H, SC8541_REG_TSBUS_ADC_L,
			&tsbus_raw);
	sc8541_read_adc(client, SC8541_REG_TSBAT_ADC_H, SC8541_REG_TSBAT_ADC_L,
			&tsbat_raw);

	dev_warn(&client->dev,
		 "SC8541: regs 00..12: %*ph | 1d=%02x 1e=%02x 20=%02x 22=%02x 23=%02x 24=%02x 41=%02x\n",
		 (int)sizeof(low), low, r1d, r1e, r20, r22, r23, r24, r41);
	dev_warn(&client->dev,
		 "SC8541: extra ADCs: VAC1=%u mV, VAC2=%u mV, TSBUS=0x%04x, TSBAT=0x%04x\n",
		 (u32)vac1_raw * 5U, (u32)vac2_raw * 5U, tsbus_raw, tsbat_raw);
}

static int sc8541_report_telemetry(struct i2c_client *client, u8 id)
{
	struct sc8541_telemetry tel;
	u8 faults[4];
	int ret, f_ret, off_ret;

	ret = sc8541_set_bits(client, SC8541_REG_ADC_CTRL, SC8541_ADC_ENABLE);
	if (ret)
		return ret;

	ret = sc8541_read_telemetry(client, &tel);
	f_ret = sc8541_read_faults(client, faults);
	off_ret = sc8541_clear_bits(client, SC8541_REG_ADC_CTRL,
				    SC8541_ADC_ENABLE);
	if (ret)
		return ret;
	if (f_ret)
		return f_ret;
	if (off_ret)
		return off_ret;

	dev_dbg(&client->dev,
		 "SC8541 at 0x%02x: id=0x%02x, VBUS=%u mV, IBUS=%u mA, VBAT=%u mV, IBAT=%u mA, TDIE=%u C, faults 0x15=0x%02x 0x17=0x%02x 0x18=0x%02x 0x19=0x%02x\n",
		 client->addr, id, tel.vbus_mv, tel.ibus_ma, tel.vbat_mv,
		 tel.ibat_ma, tel.tdie_c, faults[0], faults[1], faults[2],
		 faults[3]);

	return 0;
}

/*
 * Stop one SC8541 converter with retry and readback verification of both
 * CHARGE_ENABLE (0x0f bit 4) and CP_SWITCHING_STAT (0x17 bit 6).
 *
 * Only disables the 5 s hardware watchdog after the stop is confirmed. If
 * all attempts fail, returns -EIO without issuing further I2C traffic so the
 * hardware watchdog is not refreshed and trips within 5 seconds.
 */
static int sc8541_stop_one_pump(struct i2c_client *client, const char *role)
{
	u8 r0f = SC8541_CHARGE_ENABLE, r17 = SC8541_CP_SWITCHING_STAT;
	unsigned int attempt;
	bool confirmed = false;
	int ret = -EIO;

	for (attempt = 1; attempt <= SC8541_STOP_RETRIES; attempt++) {
		ret = sc8541_clear_bits(client, SC8541_REG_CHARGE_CTRL,
					SC8541_CHARGE_ENABLE);
		if (ret) {
			dev_warn(&client->dev,
				 "SC8541 %s: disable charge write failed (attempt %u/%u): %d\n",
				 role, attempt, SC8541_STOP_RETRIES, ret);
			usleep_range(5000, 8000);
			continue;
		}
		usleep_range(5000, 8000);
		ret = sc8541_read_u8(client, SC8541_REG_CHARGE_CTRL, &r0f);
		if (!ret)
			ret = sc8541_read_u8(client, SC8541_REG_FAULT_17, &r17);
		if (!ret && !(r0f & SC8541_CHARGE_ENABLE) &&
		    !(r17 & SC8541_CP_SWITCHING_STAT)) {
			confirmed = true;
			break;
		}
		dev_warn(&client->dev,
			 "SC8541 %s: stop not confirmed (attempt %u/%u): ret=%d 0x0f=0x%02x 0x17=0x%02x\n",
			 role, attempt, SC8541_STOP_RETRIES, ret, r0f, r17);
	}

	if (!confirmed) {
		dev_crit(&client->dev,
			 "SC8541 %s at 0x%02x: FAILED TO STOP PUMP after %u retries (0x0f=0x%02x 0x17=0x%02x); leaving 5s WDT armed\n",
			 role, client->addr, SC8541_STOP_RETRIES, r0f, r17);
		return -EIO;
	}

	ret = sc8541_clear_bits(client, SC8541_REG_05, SC8541_BUSUCP_DISABLE);
	if (ret)
		dev_warn(&client->dev,
			 "SC8541 %s: failed to re-enable BUSUCP: %d\n",
			 role, ret);

	ret = sc8541_clear_bits(client, SC8541_REG_ADC_CTRL,
				SC8541_ADC_ENABLE);
	if (ret)
		dev_warn(&client->dev,
			 "SC8541 %s: failed to disable ADC: %d\n", role, ret);

	ret = sc8541_wdt_set(client, false);
	if (ret)
		dev_warn(&client->dev,
			 "SC8541 %s: failed to disable WDT after stop: %d\n",
			 role, ret);

	return 0;
}

static int sc8541_quiesce(struct i2c_client *client, const char *role)
{
	return sc8541_stop_one_pump(client, role);
}

static u32 sc8541_stage_ibus_cap_ma(const struct sc8541_data *data,
				    u32 vbat_max_mv, int t_min, int t_max,
				    u16 max_tdie_c)
{
	const struct sc8541_battery_limits *lim = &data->lim;
	u32 cap = data->target_ibus_ma;

	if (lim->step_count > 0) {
		unsigned int i;

		cap = lim->step_ma[lim->step_count - 1];
		for (i = 0; i < lim->step_count; i++) {
			if (vbat_max_mv < lim->step_mv[i]) {
				cap = lim->step_ma[i];
				break;
			}
		}
	} else {
		/* Conservative default taper anchored to DT v_max_mv. */
		if (vbat_max_mv < lim->v_max_mv - 405U)
			cap = min(data->target_ibus_ma, 6100U);
		else if (vbat_max_mv < lim->v_max_mv - 305U)
			cap = min(data->target_ibus_ma, 5650U);
		else if (vbat_max_mv < lim->dual_enter_mv)
			cap = min(data->target_ibus_ma, 4950U);
		else if (vbat_max_mv < lim->dual_exit_mv)
			cap = min(data->target_ibus_ma, 3250U);
		else if (vbat_max_mv < lim->cv_hold_mv)
			cap = min(data->target_ibus_ma, 2970U);
		else
			cap = min(data->target_ibus_ma, 2500U);
	}

	if (t_min < SC8541_CELL_TEMP_COOL_MAX)
		cap = min(cap, 2400U);
	else if (t_min < SC8541_CELL_TEMP_WARM_LOW)
		cap = min(cap, 4450U);

	if (t_max >= 430)
		cap = min(cap, 3200U);
	else if (t_max >= 415)
		cap = min(cap, 4500U);

	if (max_tdie_c >= SC8541_TDIE_SOFT_LIMIT_C)
		cap = min(cap, 3500U);

	return cap;
}

static u32 sc8541_round_down_pps(u32 mv)
{
	return mv - (mv % SC8541_PPS_STEP_MV);
}

static u32 sc8541_sat_sub(u32 a, u32 b)
{
	return a > b ? a - b : 0;
}

static u32 sc8541_near_full_vbat_mv(const struct sc8541_battery_limits *lim,
				   int t_min)
{
	return t_min < SC8541_CELL_TEMP_COOL_MAX ?
	       lim->cool_taper_mv - 10U :
	       lim->slow_ramp_mv;
}

static void sc8541_clear_latched_flags(struct i2c_client *client)
{
	static const u8 regs[] = {
		SC8541_REG_FAULT_1A, SC8541_REG_FAULT_1B, SC8541_REG_1C,
		SC8541_REG_FAULT_1D, SC8541_REG_FAULT_1E,
	};
	u8 dummy;
	unsigned int round, i;

	for (round = 0; round < 2; round++) {
		for (i = 0; i < ARRAY_SIZE(regs); i++)
			sc8541_read_u8(client, regs[i], &dummy);
	}
}

static const char *sc8541_check_admission(const struct sc8541_data *data,
					  struct sc8541_admission *adm,
					  bool *idle_backoff, bool *handoff)
{
	const struct sc8541_battery_limits *lim = &data->lim;
	int ret;

	*idle_backoff = false;
	*handoff = false;
	ret = xiamca_pps_get_status(&adm->pps.min_mv, &adm->pps.max_mv,
				    &adm->pps.max_ma, &adm->pps.vbus_uv,
				    &adm->pps.t_min, &adm->pps.t_max);
	if (ret == -EALREADY) {
		*idle_backoff = true;
		return "pack full or charging inhibited";
	}
	if (ret == -ENODEV) {
		*idle_backoff = true;
		return "no PPS charger online";
	}
	if (ret)
		return "xiamca_pps_get_status failed";
	if (adm->pps.max_mv < SC8541_PPS_MIN_VOLTAGE_MV) {
		*idle_backoff = true;
		return "PPS max voltage < 9000 mV";
	}
	if (adm->pps.max_ma < SC8541_PPS_MIN_CURRENT_MA) {
		*idle_backoff = true;
		return "PPS max current < 2000 mA";
	}

	if (xiamca_read_cells(&adm->cells.vbat_min_mv, &adm->cells.vbat_max_mv,
			      &adm->cells.soc_max))
		return "xiamca_read_cells failed";
	if (adm->cells.vbat_min_mv < lim->v_min_mv)
		return "vbat_min below DT minimum";
	if (adm->cells.vbat_max_mv > lim->start_max_mv) {
		*idle_backoff = true;
		*handoff = true;
		return "vbat_max above DT start ceiling";
	}
	if (adm->cells.vbat_max_mv >=
	    sc8541_near_full_vbat_mv(lim, adm->pps.t_min)) {
		*idle_backoff = true;
		*handoff = true;
		return "vbat_max near full, handoff to main buck";
	}
	if (adm->cells.soc_max >= SC8541_CELL_SOC_START_MAX) {
		*idle_backoff = true;
		*handoff = true;
		return "weighted soc >= 100%";
	}

	if (adm->pps.t_min < SC8541_CELL_TEMP_MIN)
		return "cell temp < 13 C";
	if (adm->pps.t_max > SC8541_CELL_TEMP_MAX)
		return "cell temp > 45 C";

	return NULL;
}

static void sc8541_latch_stop_fault(struct sc8541_data *data)
{
	data->stop_fault_latched = true;
	data->fault_boottime_s = ktime_get_boottime_seconds();
}

/*
 * Caller must hold master->lock, device_lock(&slave->dev), and sdata->lock.
 */
static int __sc8541_disable_slave_locked(struct sc8541_data *data,
					 struct i2c_client *slave,
					 struct sc8541_data *sdata,
					 const char *reason)
{
	struct device *dev = &data->client->dev;
	bool was_active;
	int ret;

	ret = sc8541_stop_one_pump(slave, "slave");
	if (ret)
		sc8541_latch_stop_fault(sdata);
	data->slave_busucp_enabled = true;
	was_active = data->slave_active;
	data->slave_active = false;
	if (was_active)
		dev_warn(dev, "SC8541: slave 0x%02x stopped (%d): %s\n",
			 slave->addr, ret, reason);

	return ret;
}

static int sc8541_disable_slave(struct sc8541_data *data,
				struct i2c_client *slave, const char *reason)
{
	struct sc8541_data *sdata;
	int ret = 0;

	device_lock(&slave->dev);
	if (slave->dev.driver != &sc8541_driver.driver) {
		data->slave_active = false;
		data->slave_busucp_enabled = true;
		goto out_unlock_dev;
	}
	sdata = i2c_get_clientdata(slave);
	if (!sdata || !sdata->is_slave) {
		data->slave_active = false;
		data->slave_busucp_enabled = true;
		goto out_unlock_dev;
	}

	mutex_lock(&sdata->lock);
	if (READ_ONCE(sdata->stopped)) {
		data->slave_active = false;
		data->slave_busucp_enabled = true;
		if (sdata->stop_fault_latched)
			ret = -EIO;
	} else {
		ret = __sc8541_disable_slave_locked(data, slave, sdata, reason);
	}
	mutex_unlock(&sdata->lock);

out_unlock_dev:
	device_unlock(&slave->dev);
	return ret;
}

/*
 * Attempt to bring the companion slave pump online in parallel under
 * device_lock(&slave->dev) + sdata->lock so concurrent slave remove/shutdown
 * cannot interleave with WDT/CHARGE_ENABLE programming.
 *
 * Returns 0 on success or safe fallback to single-pump mode (including when
 * the slave is rejected for an out-of-range vbat-ovp), or a negative errno if
 * disabling the slave during rollback fails (caller must latch a stop fault
 * and abort direct charging immediately).
 */
static int sc8541_try_enable_slave(struct sc8541_data *data,
				   struct i2c_client *slave,
				   struct sc8541_telemetry *s_tel,
				   bool *have_s_tel)
{
	struct i2c_client *master = data->client;
	struct device *dev = &master->dev;
	const struct sc8541_battery_limits *lim = &data->lim;
	struct sc8541_data *sdata;
	const char *fail_msg = NULL;
	u8 r0f, r17;
	int ret = 0, stop_ret;

	*have_s_tel = false;

	device_lock(&slave->dev);
	if (slave->dev.driver != &sc8541_driver.driver) {
		data->slave_cooldown_ticks = SC8541_SLAVE_RETRY_TICKS;
		goto out_unlock_dev;
	}
	sdata = i2c_get_clientdata(slave);
	if (!sdata || !sdata->is_slave) {
		data->slave_cooldown_ticks = SC8541_SLAVE_RETRY_TICKS;
		goto out_unlock_dev;
	}

	mutex_lock(&sdata->lock);
	if (READ_ONCE(sdata->stopped) || READ_ONCE(sdata->suspended)) {
		data->slave_cooldown_ticks = SC8541_SLAVE_RETRY_TICKS;
		goto out_unlock_slave;
	}
	if (sdata->stop_fault_latched) {
		dev_err(dev,
			"SC8541: slave 0x%02x has latched stop fault; aborting direct charge\n",
			slave->addr);
		ret = -EIO;
		goto out_unlock_slave;
	}
	if (sdata->lim.vbat_ovp_mv < lim->v_max_mv + SC8541_VBAT_OVP_MARGIN_MIN_MV ||
	    sdata->lim.vbat_ovp_mv > lim->v_max_mv + SC8541_VBAT_OVP_MARGIN_MAX_MV) {
		dev_err(dev,
			"SC8541: slave 0x%02x vbat-ovp (%u mV) outside master battery safe window %u..%u mV; disabling dual pump\n",
			slave->addr, sdata->lim.vbat_ovp_mv,
			lim->v_max_mv + SC8541_VBAT_OVP_MARGIN_MIN_MV,
			lim->v_max_mv + SC8541_VBAT_OVP_MARGIN_MAX_MV);
		data->enable_dual = false;
		goto out_unlock_slave;
	}

	ret = sc8541_set_ovpgate(slave, true);
	if (ret) {
		dev_warn(dev, "SC8541: slave 0x%02x: OVPGATE enable failed: %d\n",
			 slave->addr, ret);
		fail_msg = "OVPGATE enable failed";
		goto out_fail;
	}

	ret = sc8541_set_bits(slave, SC8541_REG_ADC_CTRL, SC8541_ADC_ENABLE);
	if (ret) {
		dev_warn(dev, "SC8541: slave 0x%02x: ADC enable failed: %d\n",
			 slave->addr, ret);
		fail_msg = "ADC enable failed";
		goto out_fail;
	}

	ret = sc8541_set_bits(slave, SC8541_REG_05, SC8541_BUSUCP_DISABLE);
	if (ret) {
		dev_warn(dev, "SC8541: slave 0x%02x: BUSUCP disable failed: %d\n",
			 slave->addr, ret);
		fail_msg = "BUSUCP disable failed";
		goto out_fail;
	}
	data->slave_busucp_enabled = false;

	sc8541_clear_latched_flags(slave);

	ret = sc8541_wdt_set(slave, true);
	if (ret) {
		dev_warn(dev, "SC8541: slave 0x%02x: 5s WDT enable failed: %d\n",
			 slave->addr, ret);
		fail_msg = "WDT enable failed";
		goto out_fail;
	}

	/*
	 * Temporarily mask BUSUCP on the master pump before closing the slave
	 * path so the instant 50/50 load split cannot trip master BUSUCP.
	 */
	if (!sc8541_set_bits(master, SC8541_REG_05, SC8541_BUSUCP_DISABLE))
		data->busucp_enabled = false;

	ret = sc8541_set_bits(slave, SC8541_REG_CHARGE_CTRL,
			      SC8541_CHARGE_ENABLE);
	if (ret) {
		dev_warn(dev, "SC8541: slave 0x%02x: CHARGE_ENABLE failed: %d\n",
			 slave->addr, ret);
		fail_msg = "CHARGE_ENABLE failed";
		goto out_fail;
	}
	msleep(SC8541_SLAVE_ENABLE_WAIT_MS);

	ret = sc8541_read_u8(slave, SC8541_REG_CHARGE_CTRL, &r0f);
	if (ret) {
		dev_warn(dev, "SC8541: slave 0x%02x: 0x0f readback failed: %d\n",
			 slave->addr, ret);
		fail_msg = "0x0f readback failed";
		goto out_fail;
	}
	ret = sc8541_read_u8(slave, SC8541_REG_FAULT_17, &r17);
	if (ret) {
		dev_warn(dev, "SC8541: slave 0x%02x: 0x17 readback failed: %d\n",
			 slave->addr, ret);
		fail_msg = "0x17 readback failed";
		goto out_fail;
	}

	if (r0f & SC8541_CHARGE_ENABLE) {
		data->slave_active = true;
		data->slave_busucp_enabled = false;
		data->slave_cooldown_ticks = 0;
		if (!sc8541_read_telemetry(slave, s_tel))
			*have_s_tel = true;
		dev_dbg(dev,
			"SC8541: slave 0x%02x joined dual 2:1 mode: 0x0f=0x%02x 0x17=0x%02x\n",
			slave->addr, r0f, r17);
		ret = 0;
		goto out_unlock_slave;
	}

	dev_warn(dev,
		 "SC8541: slave 0x%02x enable rejected: 0x0f=0x%02x 0x17=0x%02x\n",
		 slave->addr, r0f, r17);
	fail_msg = "CHARGE_ENABLE readback clear";

out_fail:
	stop_ret = __sc8541_disable_slave_locked(data, slave, sdata, fail_msg);
	if (stop_ret) {
		dev_crit(dev,
			 "SC8541: slave 0x%02x rollback stop FAILED (%d) after %s; aborting direct charge\n",
			 slave->addr, stop_ret, fail_msg);
		ret = stop_ret;
		goto out_unlock_slave;
	}
	data->slave_cooldown_ticks = SC8541_SLAVE_RETRY_TICKS;
	dev_warn(dev,
		 "SC8541: slave 0x%02x enable failed (continuing single-pump): %s\n",
		 slave->addr, fail_msg);
	ret = 0;

out_unlock_slave:
	mutex_unlock(&sdata->lock);
out_unlock_dev:
	device_unlock(&slave->dev);
	return ret;
}

/*
 * Service an active companion slave pump for one 1 s tick under
 * device_lock(&slave->dev) + sdata->lock. Returns 0 on normal operation or
 * clean single-pump fallback, or a negative errno if stopping a faulty slave
 * fails (caller must latch a stop fault and trigger emergency 5 V shutdown).
 */
static int sc8541_service_slave_tick(struct sc8541_data *data,
				     struct i2c_client *slave,
				     struct sc8541_telemetry *s_tel,
				     bool *have_s_tel, u8 *slave_f18,
				     u8 *slave_f19)
{
	struct device *dev = &data->client->dev;
	struct sc8541_data *sdata;
	u8 sf18, sf19, s0f;
	int sret, stop_ret = 0;

	device_lock(&slave->dev);
	if (slave->dev.driver != &sc8541_driver.driver) {
		dev_warn(dev,
			 "SC8541: slave 0x%02x unbound, falling back to single-pump\n",
			 slave->addr);
		data->slave_active = false;
		data->slave_busucp_enabled = true;
		goto out_unlock_dev;
	}
	sdata = i2c_get_clientdata(slave);
	if (!sdata || !sdata->is_slave) {
		data->slave_active = false;
		data->slave_busucp_enabled = true;
		goto out_unlock_dev;
	}

	mutex_lock(&sdata->lock);
	if (READ_ONCE(sdata->stopped)) {
		data->slave_active = false;
		data->slave_busucp_enabled = true;
		if (sdata->stop_fault_latched) {
			stop_ret = -EIO;
		} else {
			dev_warn(dev,
				 "SC8541: slave 0x%02x stopped during teardown, falling back to single-pump\n",
				 slave->addr);
		}
		goto out_unlock_slave;
	}
	if (READ_ONCE(sdata->suspended)) {
		stop_ret = __sc8541_disable_slave_locked(data, slave, sdata,
							 "slave suspended");
		data->slave_cooldown_ticks = SC8541_SLAVE_RETRY_TICKS;
		goto out_unlock_slave;
	}

	sret = sc8541_wdt_kick(slave);
	if (!sret)
		sret = sc8541_read_telemetry(slave, s_tel);
	if (!sret)
		sret = sc8541_read_u8(slave, SC8541_REG_FAULT_18, &sf18);
	if (!sret)
		sret = sc8541_read_u8(slave, SC8541_REG_FAULT_19, &sf19);
	if (!sret)
		sret = sc8541_read_u8(slave, SC8541_REG_CHARGE_CTRL, &s0f);

	if (sret) {
		dev_warn(dev,
			 "SC8541: slave 0x%02x WDT/telemetry read failed: %d\n",
			 slave->addr, sret);
		stop_ret = __sc8541_disable_slave_locked(data, slave, sdata,
							 "slave WDT or read failed");
		data->slave_cooldown_ticks = SC8541_SLAVE_RETRY_TICKS;
	} else if (s_tel->tdie_c >= SC8541_TDIE_MAX_C) {
		stop_ret = __sc8541_disable_slave_locked(data, slave, sdata,
							 "slave TDIE >= 90 C");
		data->slave_cooldown_ticks = SC8541_SLAVE_RETRY_TICKS;
	} else if ((sf18 & SC8541_FAULT_18_MASK) ||
		   (sf19 & SC8541_FAULT_19_MASK)) {
		dev_warn(dev,
			 "SC8541: slave 0x%02x fault: 0x18=0x%02x 0x19=0x%02x\n",
			 slave->addr, sf18, sf19);
		stop_ret = __sc8541_disable_slave_locked(data, slave, sdata,
							 "slave fault register non-zero");
		data->slave_cooldown_ticks = SC8541_SLAVE_RETRY_TICKS;
	} else if (!(s0f & SC8541_CHARGE_ENABLE)) {
		stop_ret = __sc8541_disable_slave_locked(data, slave, sdata,
							 "slave CHARGE_ENABLE cleared");
		data->slave_cooldown_ticks = SC8541_SLAVE_RETRY_TICKS;
	} else {
		if (!data->slave_busucp_enabled &&
		    s_tel->ibus_ma >= SC8541_BUSUCP_ENABLE_IBUS_MA) {
			if (!sc8541_clear_bits(slave, SC8541_REG_05,
					       SC8541_BUSUCP_DISABLE)) {
				data->slave_busucp_enabled = true;
				dev_dbg(dev,
					"SC8541: slave 0x%02x: BUSUCP re-enabled: IBUS=%u mA >= %u mA\n",
					slave->addr, s_tel->ibus_ma,
					SC8541_BUSUCP_ENABLE_IBUS_MA);
			}
		}
		*slave_f18 = sf18;
		*slave_f19 = sf19;
		*have_s_tel = true;
	}

out_unlock_slave:
	mutex_unlock(&sdata->lock);
out_unlock_dev:
	device_unlock(&slave->dev);
	return stop_ret;
}

static int sc8541_stop_cp(struct sc8541_data *data, const char *reason)
{
	struct i2c_client *client = data->client;
	struct device *dev = &client->dev;
	bool was_active;
	int slave_ret = 0, master_ret = 0, ret;

	if (data->slave_active) {
		struct i2c_client *slave = sc8541_get_slave();

		if (slave) {
			slave_ret = sc8541_disable_slave(data, slave, reason);
			put_device(&slave->dev);
		} else {
			data->slave_active = false;
			data->slave_busucp_enabled = true;
		}
	}

	master_ret = sc8541_stop_one_pump(client, "master");
	data->busucp_enabled = true;

	was_active = data->active;
	data->active = false;
	data->slave_cooldown_ticks = 0;
	data->taper_low_ibus_ticks = 0;
	data->zero_ibus_ticks = 0;
	data->ovp_guard_ticks = 0;
	data->v_req_mv = 0;
	data->last_idle_reason = "";
	data->stable_ticks = 0;

	if (master_ret || slave_ret || data->stop_fault_latched) {
		if (!data->stop_fault_latched)
			sc8541_latch_stop_fault(data);
		data->cooldown_ticks = 0;
		xiamca_pps_emergency_5v();
		xiamca_report_cp_fault(true);
		if (data->awake_held) {
			pm_relax(dev);
			data->awake_held = false;
		}
		dev_crit(dev,
			 "SC8541: charge pump stop FAILED (master=%d slave=%d latched=%d, reason=%s); forced 5V and latched fault until unplug\n",
			 master_ret, slave_ret, data->stop_fault_latched,
			 reason);
		if (master_ret)
			return master_ret;
		return slave_ret ? slave_ret : -EIO;
	}

	/* Leave OVPGATE enabled so VBUS remains available to the main buck. */
	ret = xiamca_buck_hold(false);
	if (ret)
		dev_warn(dev, "SC8541: failed to release main buck: %d\n", ret);

	if (data->awake_held) {
		pm_relax(dev);
		data->awake_held = false;
	}

	if (data->self_stop_latched || data->taper_handoff_done ||
	    data->timeout_latched)
		data->cooldown_ticks = 0;
	else
		data->cooldown_ticks = max(data->cooldown_ticks,
					   SC8541_RESTART_COOLDOWN_TICKS);

	if (was_active &&
	    (data->self_stop_latched || data->timeout_latched ||
	     !data->taper_handoff_done))
		dev_warn(dev, "SC8541: 2:1 charge pump stopped: %s\n", reason);
	else
		dev_dbg(dev, "SC8541: 2:1 charge pump stopped: %s\n", reason);

	return 0;
}

static const char *sc8541_start_cp(struct sc8541_data *data,
				   const struct sc8541_admission *adm)
{
	struct i2c_client *client = data->client;
	struct device *dev = &client->dev;
	struct sc8541_telemetry tel;
	u8 faults[4], f17;
	u32 hi, v_req, ma, window_low, window_high, target_ma;
	u16 vout_raw = 0;
	bool enabled = false;
	u8 enabled_r0f = 0, enabled_r17 = 0;
	unsigned int attempt, enabled_attempt = 0;
	int ret;

	ret = xiamca_buck_hold(true);
	if (ret) {
		dev_warn(dev, "SC8541: buck hold failed: %d\n", ret);
		sc8541_stop_cp(data, "failed to hold main buck");
		return "failed to hold main buck";
	}

	ret = sc8541_set_ovpgate(client, true);
	if (ret) {
		dev_warn(dev, "SC8541: failed to enable OVPGATE: %d\n", ret);
		sc8541_stop_cp(data, "OVPGATE enable failed");
		return "OVPGATE enable failed";
	}

	ret = sc8541_set_bits(client, SC8541_REG_ADC_CTRL, SC8541_ADC_ENABLE);
	if (ret) {
		dev_warn(dev, "SC8541: failed to enable ADC: %d\n", ret);
		sc8541_stop_cp(data, "ADC enable failed");
		return "ADC enable failed";
	}
	msleep(SC8541_OPEN_PATH_SETTLE_MS);

	ret = sc8541_read_telemetry(client, &tel);
	if (ret) {
		dev_warn(dev, "SC8541: ADC read failed during start: %d\n", ret);
		sc8541_stop_cp(data, "ADC read failed during start");
		return "ADC read failed during start";
	}
	if (tel.vbat_mv >= data->lim.adc_slow_ramp_mv) {
		if (adm->cells.vbat_max_mv >= data->lim.recharge_mv) {
			data->taper_handoff_done = true;
			sc8541_stop_cp(data,
				       "VBAT(adc) near full, handoff to main buck");
			return "VBAT(adc) near full, handoff to main buck";
		}

		data->self_stop_count++;
		if (data->self_stop_count >= SC8541_SELF_STOP_MAX_RETRIES) {
			data->self_stop_latched = true;
			data->cooldown_ticks = 0;
			dev_warn(dev,
				 "SC8541: VBAT(adc) %u mV diverges from cell %u mV %u times; latching handoff until replug\n",
				 tel.vbat_mv, adm->cells.vbat_max_mv,
				 data->self_stop_count);
		} else {
			data->cooldown_ticks = min(SC8541_SELF_STOP_BACKOFF_STEP_S *
						   (1U << min(data->self_stop_count - 1U, 2U)),
						   SC8541_SELF_STOP_BACKOFF_MAX_TICKS);
		}
		sc8541_stop_cp(data, "VBAT(adc) diverges from cell voltage");
		return "VBAT(adc) diverges from cell voltage";
	}

	hi = min(adm->pps.max_mv, SC8541_PPS_CEIL_MV);
	v_req = sc8541_round_down_pps(clamp(2U * tel.vbat_mv +
					    SC8541_PPS_START_OFFSET_MV,
					    SC8541_VBUS_TUNE_FLOOR_MV, hi));
	ma = min(adm->pps.max_ma, SC8541_OPEN_PATH_CURRENT_MA);
	ret = xiamca_pps_select(v_req, ma);
	if (ret) {
		dev_warn(dev, "SC8541: initial PPS select (%u mV/%u mA) failed: %d\n",
			 v_req, ma, ret);
		sc8541_stop_cp(data, "initial PPS select failed");
		return "initial PPS select failed";
	}
	msleep(SC8541_ADC_SETTLE_MS);

	ret = sc8541_read_u8(client, SC8541_REG_FAULT_17, &f17);
	if (ret) {
		dev_warn(dev, "SC8541: 0x17 read failed during start: %d\n", ret);
		sc8541_stop_cp(data, "0x17 read failed during start");
		return "0x17 read failed during start";
	}

	for (attempt = 0; attempt < SC8541_VBUS_TUNE_ATTEMPTS; attempt++) {
		window_low = 2U * tel.vbat_mv + SC8541_VBUS_WINDOW_LOW_MV;
		window_high = 2U * tel.vbat_mv + SC8541_VBUS_WINDOW_HIGH_MV;
		if (!(f17 & (SC8541_VBUS_ERRORHI | SC8541_VBUS_ERRORLO)) &&
		    tel.vbus_mv >= window_low && tel.vbus_mv <= window_high)
			break;

		if ((f17 & SC8541_VBUS_ERRORHI) || tel.vbus_mv > window_high)
			v_req = sc8541_sat_sub(v_req, SC8541_VBUS_TUNE_STEP_MV);
		else if ((f17 & SC8541_VBUS_ERRORLO) || tel.vbus_mv < window_low)
			v_req += SC8541_VBUS_TUNE_STEP_MV;

		v_req = sc8541_round_down_pps(clamp(v_req,
						    SC8541_VBUS_TUNE_FLOOR_MV,
						    hi));
		ret = xiamca_pps_select(v_req, ma);
		if (ret) {
			dev_warn(dev,
				 "SC8541: PPS select during VBUS tune (%u mV/%u mA) failed: %d\n",
				 v_req, ma, ret);
			sc8541_stop_cp(data, "PPS select during VBUS window tuning failed");
			return "PPS select during VBUS window tuning failed";
		}
		msleep(SC8541_VBUS_TUNE_SETTLE_MS);

		ret = sc8541_read_telemetry(client, &tel);
		if (ret) {
			dev_warn(dev, "SC8541: ADC read failed during VBUS tune: %d\n",
				 ret);
			sc8541_stop_cp(data, "ADC read failed during VBUS window tuning");
			return "ADC read failed during VBUS window tuning";
		}
		ret = sc8541_read_u8(client, SC8541_REG_FAULT_17, &f17);
		if (ret) {
			dev_warn(dev, "SC8541: 0x17 read failed during VBUS tune: %d\n",
				 ret);
			sc8541_stop_cp(data, "0x17 read failed during VBUS window tuning");
			return "0x17 read failed during VBUS window tuning";
		}

		dev_dbg(dev,
			 "SC8541: VBUS window tune %u/%u: PPS %u mV, VBUS=%u mV, VBAT=%u mV (window %u..%u mV), 0x17=0x%02x\n",
			 attempt + 1, SC8541_VBUS_TUNE_ATTEMPTS, v_req,
			 tel.vbus_mv, tel.vbat_mv,
			 2U * tel.vbat_mv + SC8541_VBUS_WINDOW_LOW_MV,
			 2U * tel.vbat_mv + SC8541_VBUS_WINDOW_HIGH_MV, f17);
	}

	window_low = 2U * tel.vbat_mv + SC8541_VBUS_WINDOW_LOW_MV;
	window_high = 2U * tel.vbat_mv + SC8541_VBUS_WINDOW_HIGH_MV;
	if ((f17 & (SC8541_VBUS_ERRORHI | SC8541_VBUS_ERRORLO)) ||
	    tel.vbus_mv < window_low || tel.vbus_mv > window_high) {
		dev_warn(dev,
			 "SC8541: VBUS window tuning failed after %u attempts: PPS %u mV, VBUS=%u mV, VBAT=%u mV, 0x17=0x%02x\n",
			 SC8541_VBUS_TUNE_ATTEMPTS, v_req, tel.vbus_mv,
			 tel.vbat_mv, f17);
		sc8541_stop_cp(data, "VBUS window tuning failed");
		return "VBUS window tuning failed";
	}

	ret = sc8541_read_faults(client, faults);
	if (ret) {
		dev_warn(dev, "SC8541: fault read failed during start: %d\n", ret);
		sc8541_stop_cp(data, "fault read failed during start");
		return "fault read failed during start";
	}
	if ((faults[2] & SC8541_FAULT_18_MASK) ||
	    (faults[3] & SC8541_FAULT_19_MASK)) {
		dev_warn(dev,
			 "SC8541: fault after OVPGATE enable: 0x17=0x%02x 0x18=0x%02x 0x19=0x%02x\n",
			 faults[1], faults[2], faults[3]);
		sc8541_stop_cp(data, "fault register non-zero before charge enable");
		return "fault register non-zero before charge enable";
	}
	if (tel.tdie_c >= SC8541_TDIE_MAX_C) {
		dev_warn(dev, "SC8541: TDIE %u C >= 90 C before charge enable\n",
			 tel.tdie_c);
		sc8541_stop_cp(data, "TDIE too hot before charge enable");
		return "TDIE too hot before charge enable";
	}
	if (tel.vbus_mv < SC8541_VBUS_MIN_MV || tel.vbus_mv > SC8541_VBUS_MAX_MV) {
		dev_warn(dev,
			 "SC8541: VBUS %u mV outside 6500..11500 mV before charge enable\n",
			 tel.vbus_mv);
		sc8541_stop_cp(data, "VBUS out of range before charge enable");
		return "VBUS out of range before charge enable";
	}

	ret = sc8541_set_bits(client, SC8541_REG_05, SC8541_BUSUCP_DISABLE);
	if (ret) {
		dev_warn(dev, "SC8541: failed to disable BUSUCP: %d\n", ret);
		sc8541_stop_cp(data, "BUSUCP disable failed");
		return "BUSUCP disable failed";
	}
	data->busucp_enabled = false;

	sc8541_clear_latched_flags(client);

	ret = sc8541_wdt_set(client, true);
	if (ret) {
		dev_warn(dev, "SC8541: failed to enable 5s WDT: %d\n", ret);
		sc8541_stop_cp(data, "5s WDT enable failed");
		return "5s WDT enable failed";
	}

	for (attempt = 0; attempt < SC8541_OPEN_PATH_ATTEMPTS; attempt++) {
		struct sc8541_telemetry fresh;
		u8 r0f, r17;

		if (attempt == SC8541_OPEN_PATH_BUSUCP_RETRY) {
			ret = sc8541_clear_bits(client, SC8541_REG_05,
						SC8541_BUSUCP_DISABLE);
			if (ret) {
				dev_warn(dev,
					 "SC8541: failed to restore BUSUCP for retry %u/%u: %d\n",
					 attempt + 1, SC8541_OPEN_PATH_ATTEMPTS,
					 ret);
				sc8541_stop_cp(data, "BUSUCP restore failed during retry");
				return "BUSUCP restore failed during retry";
			}
			data->busucp_enabled = true;
			dev_dbg(dev,
				 "SC8541: open_path retry %u/%u: restoring BUSUCP (0x05=0x00)\n",
				 attempt + 1, SC8541_OPEN_PATH_ATTEMPTS);
		}

		ret = sc8541_wdt_set(client, true);
		if (ret) {
			dev_warn(dev, "SC8541: WDT refresh failed during open_path: %d\n",
				 ret);
			sc8541_stop_cp(data, "WDT refresh failed during open_path");
			return "WDT refresh failed during open_path";
		}

		ret = sc8541_set_bits(client, SC8541_REG_CHARGE_CTRL,
				      SC8541_CHARGE_ENABLE);
		if (ret) {
			dev_warn(dev,
				 "SC8541: failed to enable charge path (attempt %u/%u): %d\n",
				 attempt + 1, SC8541_OPEN_PATH_ATTEMPTS, ret);
			sc8541_stop_cp(data, "charge enable failed");
			return "charge enable failed";
		}
		msleep(SC8541_OPEN_PATH_WAIT_MS);

		ret = sc8541_read_u8(client, SC8541_REG_CHARGE_CTRL, &r0f);
		if (ret) {
			dev_warn(dev,
				 "SC8541: charge enable readback failed (attempt %u/%u): %d\n",
				 attempt + 1, SC8541_OPEN_PATH_ATTEMPTS, ret);
			sc8541_stop_cp(data, "charge enable readback failed");
			return "charge enable readback failed";
		}
		ret = sc8541_read_u8(client, SC8541_REG_FAULT_17, &r17);
		if (ret) {
			dev_warn(dev,
				 "SC8541: 0x17 readback failed (attempt %u/%u): %d\n",
				 attempt + 1, SC8541_OPEN_PATH_ATTEMPTS, ret);
			sc8541_stop_cp(data, "0x17 readback failed");
			return "0x17 readback failed";
		}

		if (!sc8541_read_telemetry(client, &fresh))
			tel = fresh;

		if (r0f & SC8541_CHARGE_ENABLE) {
			enabled = true;
			enabled_r0f = r0f;
			enabled_r17 = r17;
			enabled_attempt = attempt + 1;
			break;
		}

		dev_dbg(dev,
			 "SC8541: open_path retry %u/%u: PPS %u mV, VBUS=%u mV, VBAT=%u mV, 0x0f=0x%02x, 0x17=0x%02x, busucp=%d\n",
			 attempt + 1, SC8541_OPEN_PATH_ATTEMPTS, v_req,
			 tel.vbus_mv, tel.vbat_mv, r0f, r17,
			 data->busucp_enabled);

		if (attempt + 1 < SC8541_OPEN_PATH_ATTEMPTS) {
			v_req = sc8541_round_down_pps(clamp(v_req +
							    SC8541_OPEN_PATH_STEP_MV,
							    SC8541_VBUS_TUNE_FLOOR_MV,
							    hi));
			ret = xiamca_pps_select(v_req, ma);
			if (ret) {
				dev_warn(dev,
					 "SC8541: PPS select during open_path retry (%u mV/%u mA) failed: %d\n",
					 v_req, ma, ret);
				sc8541_stop_cp(data,
					       "PPS select during open_path retry failed");
				return "PPS select during open_path retry failed";
			}
			msleep(SC8541_OPEN_PATH_RETRY_MS);
		}
	}

	if (!enabled) {
		dev_warn(dev,
			 "SC8541: charge enable readback mismatch after %u attempts\n",
			 SC8541_OPEN_PATH_ATTEMPTS);
		sc8541_dump_cp_diagnostics(client, v_req, ma);
		sc8541_stop_cp(data, "charge enable readback mismatch");
		return "charge enable readback mismatch";
	}

	sc8541_read_adc(client, SC8541_REG_VOUT_ADC_H, SC8541_REG_VOUT_ADC_L,
			&vout_raw);

	target_ma = min(data->target_ibus_ma,
			min(adm->pps.max_ma, SC8541_PPS_REQ_SINGLE_MAX_MA));

	data->active = true;
	if (!data->cp_timer_running) {
		data->cp_timer_running = true;
		data->cp_session_start_s = ktime_get_boottime_seconds();
	}
	if (!data->awake_held) {
		pm_stay_awake(dev);
		data->awake_held = true;
	}
	data->taper_low_ibus_ticks = 0;
	data->zero_ibus_ticks = 0;
	data->ovp_guard_ticks = 0;
	data->v_req_mv = v_req;
	data->ticks = 0;
	data->last_idle_reason = "";

	dev_dbg(dev,
		 "SC8541: 2:1 charge pump started (attempt %u/%u): 0x0f=0x%02x 0x17=0x%02x busucp=%d, PPS %u mV/%u mA (range %u..%u mV, max %u mA), VBUS=%u mV (ADSP %u uV), IBUS=%u mA, VBAT(adc)=%u mV, VOUT=%u mV, IBAT=%u mA, TDIE=%u C, cells %u..%u mV, SOC=%d%%, temp %d..%d (0.1C), target IBUS=%u mA\n",
		 enabled_attempt, SC8541_OPEN_PATH_ATTEMPTS, enabled_r0f,
		 enabled_r17, data->busucp_enabled, v_req, ma,
		 adm->pps.min_mv, adm->pps.max_mv, adm->pps.max_ma,
		 tel.vbus_mv, adm->pps.vbus_uv, tel.ibus_ma, tel.vbat_mv,
		 (u32)vout_raw * 125U / 100U, tel.ibat_ma, tel.tdie_c,
		 adm->cells.vbat_min_mv, adm->cells.vbat_max_mv,
		 adm->cells.soc_max, adm->pps.t_min, adm->pps.t_max,
		 target_ma);

	return NULL;
}

static const char *sc8541_active_tick(struct sc8541_data *data)
{
	struct i2c_client *client = data->client;
	struct device *dev = &client->dev;
	const struct sc8541_battery_limits *lim = &data->lim;
	struct i2c_client *slave = NULL;
	struct sc8541_pps_status pps;
	struct sc8541_cells cells;
	struct sc8541_telemetry tel, s_tel = {};
	bool have_s_tel = false, in_cv_low_ibus;
	u8 r0f, f18, f19, slave_f18 = 0, slave_f19 = 0;
	u32 pre_stage_cap, stage_cap_ma, pps_ma, target_ma, total_ibus;
	u32 slave_ibus_ma, cv_hold_mv, cv_taper_mv, v_req, pps_hi, step;
	u16 slave_tdie_c, max_tdie_c;

	if (data->cp_timer_running &&
	    ktime_get_boottime_seconds() - data->cp_session_start_s >=
	    lim->charge_timeout_s) {
		data->timeout_latched = true;
		return "fast-charge safety timer expired";
	}

	if (sc8541_wdt_kick(client))
		return "master watchdog fault or timeout";

	if (xiamca_pps_get_status(&pps.min_mv, &pps.max_mv, &pps.max_ma,
				  &pps.vbus_uv, &pps.t_min, &pps.t_max))
		return "xiamca_pps_get_status failed";
	if (pps.max_mv < SC8541_PPS_MIN_VOLTAGE_MV)
		return "PPS max voltage < 9000 mV";
	if (pps.max_ma < SC8541_PPS_MIN_CURRENT_MA)
		return "PPS max current < 2000 mA";

	if (xiamca_read_cells(&cells.vbat_min_mv, &cells.vbat_max_mv,
			      &cells.soc_max))
		return "xiamca_read_cells failed";
	if (sc8541_read_telemetry(client, &tel))
		return "ADC read failed";
	if (sc8541_read_u8(client, SC8541_REG_CHARGE_CTRL, &r0f))
		return "reg 0x0f read failed";
	if (sc8541_read_u8(client, SC8541_REG_FAULT_18, &f18))
		return "fault 0x18 read failed";
	if (sc8541_read_u8(client, SC8541_REG_FAULT_19, &f19))
		return "fault 0x19 read failed";

	if (!(r0f & SC8541_CHARGE_ENABLE)) {
		bool near_full = cells.soc_max >= SC8541_CELL_SOC_MAX ||
				 cells.vbat_max_mv >= sc8541_near_full_vbat_mv(lim, pps.t_min) ||
				 (tel.vbat_mv >= lim->adc_slow_ramp_mv &&
				  cells.vbat_max_mv >= lim->recharge_mv);

		if (near_full) {
			data->taper_handoff_done = true;
			data->self_stop_count = 0;
			data->self_stop_latched = false;
			return "master converter stopped near full (0x0f clear)";
		}

		data->self_stop_count++;
		if (data->self_stop_count >= SC8541_SELF_STOP_MAX_RETRIES) {
			data->self_stop_latched = true;
			data->cooldown_ticks = 0;
			dev_warn(dev,
				 "SC8541: master stopped switching %u times (soc=%d%%, vbat=%u/%u mV); latching handoff until replug\n",
				 data->self_stop_count, cells.soc_max,
				 cells.vbat_max_mv, tel.vbat_mv);
			return "master converter repeated self-stop, latched to main buck";
		}
		data->cooldown_ticks = min(SC8541_SELF_STOP_BACKOFF_STEP_S *
					   (1U << min(data->self_stop_count - 1U, 2U)),
					   SC8541_SELF_STOP_BACKOFF_MAX_TICKS);
		return "master converter stopped switching (0x0f CHARGE_ENABLE clear)";
	}
	if (cells.vbat_max_mv >= lim->hard_stop_mv ||
	    tel.vbat_mv >= lim->adc_hard_stop_mv) {
		if (cells.soc_max > SC8541_TAPER_RECHARGE_SOC)
			data->taper_handoff_done = true;
		return "vbat_max hit hard guard";
	}
	if (cells.vbat_max_mv >= lim->stop_mv) {
		data->ovp_guard_ticks++;
		if (data->ovp_guard_ticks >= SC8541_OVP_GUARD_TICKS) {
			if (cells.soc_max > SC8541_TAPER_RECHARGE_SOC)
				data->taper_handoff_done = true;
			return "vbat_max sustained overvoltage guard";
		}
	} else {
		data->ovp_guard_ticks = 0;
	}
	if (cells.soc_max >= SC8541_CELL_SOC_MAX) {
		data->taper_handoff_done = true;
		return "weighted soc >= 100%, handoff to 5V maintenance";
	}
	if (pps.t_min < SC8541_CELL_TEMP_MIN)
		return "cell temp < 13 C";
	if (pps.t_max >= SC8541_CELL_TEMP_MAX)
		return "cell temp >= 45 C";
	if (tel.tdie_c >= SC8541_TDIE_MAX_C)
		return "TDIE >= 90 C";
	if ((f18 & SC8541_FAULT_18_MASK) || (f19 & SC8541_FAULT_19_MASK))
		return "fault register non-zero";
	if (tel.vbus_mv < SC8541_VBUS_MIN_MV || tel.vbus_mv > SC8541_VBUS_MAX_MV)
		return "VBUS out of 6500..11500 mV";

	/*
	 * In high-voltage CV taper as IBUS decays below 780 mA toward 220 mA,
	 * mask BUSUCP so hardware under-current protection does not trip early.
	 */
	in_cv_low_ibus = (cells.vbat_max_mv >= lim->cv_hold_mv - 35U ||
			  tel.vbat_mv >= lim->v_max_mv + 25U) &&
			 tel.ibus_ma < 780U;
	if (in_cv_low_ibus && data->busucp_enabled) {
		if (!sc8541_set_bits(client, SC8541_REG_05,
				     SC8541_BUSUCP_DISABLE))
			data->busucp_enabled = false;
	} else if (!in_cv_low_ibus && !data->busucp_enabled &&
		   tel.ibus_ma >= SC8541_BUSUCP_ENABLE_IBUS_MA) {
		if (sc8541_clear_bits(client, SC8541_REG_05,
				      SC8541_BUSUCP_DISABLE))
			return "failed to re-enable BUSUCP";
		data->busucp_enabled = true;
		dev_dbg(dev, "SC8541: BUSUCP re-enabled: IBUS=%u mA >= %u mA\n",
			 tel.ibus_ma, SC8541_BUSUCP_ENABLE_IBUS_MA);
	}

	pre_stage_cap = sc8541_stage_ibus_cap_ma(data, cells.vbat_max_mv,
						 pps.t_min, pps.t_max,
						 tel.tdie_c);
	slave = sc8541_get_slave();

	if (data->slave_cooldown_ticks > 0)
		data->slave_cooldown_ticks--;

	if (data->slave_active) {
		int s_stop_ret = 0;

		if (!data->enable_dual) {
			if (slave) {
				s_stop_ret = sc8541_disable_slave(data, slave,
								  "dual pump disabled");
			} else {
				data->slave_active = false;
				data->slave_busucp_enabled = true;
			}
		} else if (cells.vbat_max_mv >= lim->dual_exit_mv ||
			   tel.vbat_mv >= lim->adc_cv_hold_mv ||
			   pre_stage_cap <= SC8541_DUAL_MIN_TARGET_MA) {
			if (slave) {
				s_stop_ret = sc8541_disable_slave(data, slave,
								  "CV taper single-pump stage");
			} else {
				data->slave_active = false;
				data->slave_busucp_enabled = true;
			}
			data->slave_cooldown_ticks = SC8541_SLAVE_RETRY_TICKS;
		} else if (slave) {
			s_stop_ret = sc8541_service_slave_tick(data, slave,
							       &s_tel,
							       &have_s_tel,
							       &slave_f18,
							       &slave_f19);
		} else {
			dev_warn(dev,
				 "SC8541: slave disappeared, falling back to single-pump\n");
			data->slave_active = false;
			data->slave_busucp_enabled = true;
		}
		if (s_stop_ret) {
			if (slave)
				put_device(&slave->dev);
			sc8541_latch_stop_fault(data);
			return "slave pump failed to stop";
		}
	} else if (data->enable_dual && data->slave_cooldown_ticks == 0 &&
		   cells.vbat_max_mv < lim->dual_enter_mv &&
		   tel.vbat_mv < lim->adc_cv_hold_mv &&
		   tel.ibus_ma >= SC8541_DUAL_MASTER_MIN_IBUS_MA) {
		u32 desired = min(data->target_ibus_ma,
				  min(pps.max_ma, pre_stage_cap));

		if (desired > SC8541_DUAL_MIN_TARGET_MA && slave) {
			if (sc8541_try_enable_slave(data, slave, &s_tel,
						    &have_s_tel)) {
				put_device(&slave->dev);
				sc8541_latch_stop_fault(data);
				return "slave pump failed to stop after enable failure";
			}
		}
	}

	if (slave)
		put_device(&slave->dev);

	slave_ibus_ma = have_s_tel ? s_tel.ibus_ma : 0;
	slave_tdie_c = have_s_tel ? s_tel.tdie_c : 0;
	max_tdie_c = max(tel.tdie_c, slave_tdie_c);
	stage_cap_ma = sc8541_stage_ibus_cap_ma(data, cells.vbat_max_mv,
						pps.t_min, pps.t_max,
						max_tdie_c);

	pps_ma = min(pps.max_ma,
		     data->slave_active ? SC8541_PPS_REQ_DUAL_MAX_MA
					: SC8541_PPS_REQ_SINGLE_MAX_MA);
	target_ma = min(data->target_ibus_ma, min(pps_ma, stage_cap_ma));
	total_ibus = tel.ibus_ma + (data->slave_active ? slave_ibus_ma : 0);

	cv_hold_mv = pps.t_min < SC8541_CELL_TEMP_COOL_MAX ?
		     lim->cool_taper_mv - 10U :
		     lim->cv_hold_mv;
	cv_taper_mv = pps.t_min < SC8541_CELL_TEMP_COOL_MAX ?
		      lim->cool_taper_mv :
		      lim->cv_taper_mv;

	if (total_ibus < SC8541_ZERO_IBUS_MA) {
		data->zero_ibus_ticks++;
		if (data->zero_ibus_ticks >= SC8541_ZERO_IBUS_TICKS)
			return "charge pump zero-current stall (<100 mA)";
	} else {
		data->zero_ibus_ticks = 0;
	}

	if ((cells.vbat_max_mv >= cv_hold_mv ||
	     (tel.vbat_mv >= lim->adc_cv_hold_mv &&
	      cells.vbat_max_mv >= lim->recharge_mv)) &&
	    total_ibus < SC8541_TAPER_MIN_IBUS_MA) {
		data->taper_low_ibus_ticks++;
		if (data->taper_low_ibus_ticks >= SC8541_TAPER_LOW_IBUS_TICKS) {
			data->taper_handoff_done = true;
			return "CV taper complete (<220 mA), handoff to main buck";
		}
	} else {
		data->taper_low_ibus_ticks = 0;
	}

	v_req = data->v_req_mv;
	/*
	 * Lead-compensated CV control: combine zero-latency SC8541 VBAT(adc)
	 * with fuel-gauge cell voltage and pace final approach to +20 mV/s.
	 */
	if (cells.vbat_max_mv >= lim->cv_fast_mv ||
	    tel.vbat_mv >= lim->adc_cv_fast_mv) {
		v_req = sc8541_sat_sub(v_req, SC8541_PPS_LOOP_STEP_MV);
	} else if (cells.vbat_max_mv >= cv_taper_mv ||
		   tel.vbat_mv >= lim->adc_cv_taper_mv) {
		v_req = sc8541_sat_sub(v_req, SC8541_PPS_STEP_MV);
	} else if (cells.vbat_max_mv >= cv_hold_mv ||
		   tel.vbat_mv >= lim->adc_cv_hold_mv) {
		if (total_ibus > target_ma)
			v_req = sc8541_sat_sub(v_req, SC8541_PPS_STEP_MV);
	} else if (total_ibus < target_ma) {
		if (cells.vbat_max_mv >= lim->slow_ramp_mv ||
		    tel.vbat_mv >= lim->adc_slow_ramp_mv) {
			v_req += SC8541_PPS_STEP_MV;
		} else {
			step = (target_ma - total_ibus > SC8541_PPS_LOOP_FAST_ERR_MA) ?
			       SC8541_PPS_LOOP_FAST_STEP_MV :
			       SC8541_PPS_LOOP_STEP_MV;
			v_req += step;
		}
	} else if (total_ibus > target_ma) {
		step = (total_ibus - target_ma > SC8541_PPS_LOOP_FAST_ERR_MA) ?
		       SC8541_PPS_LOOP_FAST_STEP_MV :
		       SC8541_PPS_LOOP_STEP_MV;
		v_req = sc8541_sat_sub(v_req, step);
	}

	pps_hi = min(pps.max_mv, SC8541_PPS_CEIL_MV);
	v_req = sc8541_round_down_pps(clamp(v_req, SC8541_PPS_LOOP_FLOOR_MV,
					    pps_hi));
	data->v_req_mv = v_req;

	if (xiamca_pps_select(v_req, pps_ma))
		return "xiamca_pps_select failed";

	if (data->stable_ticks < SC8541_STABLE_TICKS) {
		data->stable_ticks++;
		if (data->stable_ticks == SC8541_STABLE_TICKS)
			data->self_stop_count = 0;
	}

	if (data->ticks % SC8541_TELEMETRY_TICKS == 0) {
		dev_dbg(dev,
			 "SC8541: CP telemetry: PPS %u mV/%u mA (range %u..%u mV, max %u mA), VBUS=%u mV (ADSP %u uV), IBUS=%u mA (M=%u + S=%u, target %u, stage_cap %u, dual=%d), VBAT(adc)=%u mV, IBAT=%u mA, M_TDIE=%u C / S_TDIE=%u C, cells %u..%u mV, weighted_SOC=%d%%, temp %d..%d (0.1C), faults M 0x18=0x%02x 0x19=0x%02x S 0x18=0x%02x 0x19=0x%02x\n",
			 v_req, pps_ma, pps.min_mv, pps.max_mv, pps.max_ma,
			 tel.vbus_mv, pps.vbus_uv, total_ibus, tel.ibus_ma,
			 data->slave_active ? slave_ibus_ma : 0, target_ma,
			 stage_cap_ma, data->slave_active, tel.vbat_mv,
			 tel.ibat_ma, tel.tdie_c, slave_tdie_c,
			 cells.vbat_min_mv, cells.vbat_max_mv, cells.soc_max,
			 pps.t_min, pps.t_max, f18, f19, slave_f18, slave_f19);
	}

	return NULL;
}

static int sc8541_reprogram_slave_limits(struct i2c_client *slave)
{
	struct sc8541_data *sdata;
	int ret = 0;

	device_lock(&slave->dev);
	if (slave->dev.driver == &sc8541_driver.driver) {
		sdata = i2c_get_clientdata(slave);
		if (sdata && sdata->is_slave) {
			mutex_lock(&sdata->lock);
			if (!READ_ONCE(sdata->stopped)) {
				ret = sc8541_program_safety_limits(sdata);
				if (!ret) {
					sdata->stop_fault_latched = false;
					sdata->fault_boottime_s = 0;
				}
			}
			mutex_unlock(&sdata->lock);
		}
	}
	device_unlock(&slave->dev);

	return ret;
}

static void sc8541_reset_session_latches(struct sc8541_data *data)
{
	if (data->stop_fault_latched) {
		struct i2c_client *slave;
		int master_ret, slave_ret = 0;

		master_ret = sc8541_program_safety_limits(data);
		if (!master_ret) {
			slave = sc8541_get_slave();
			if (slave) {
				slave_ret = sc8541_reprogram_slave_limits(slave);
				put_device(&slave->dev);
			}
		}
		if (master_ret || slave_ret) {
			dev_err(&data->client->dev,
				"SC8541: failed to reprogram safety limits after unplug (master=%d slave=%d); keeping fault latched\n",
				master_ret, slave_ret);
			return;
		}
		data->stop_fault_latched = false;
		data->fault_boottime_s = 0;
		xiamca_report_cp_fault(false);
	}

	data->taper_handoff_done = false;
	data->self_stop_latched = false;
	data->timeout_latched = false;
	data->cp_timer_running = false;
	data->cp_session_start_s = 0;
	data->self_stop_count = 0;
}

static void sc8541_cp_work(struct work_struct *work)
{
	struct sc8541_data *data = container_of(to_delayed_work(work),
						struct sc8541_data, work);
	struct device *dev = &data->client->dev;
	unsigned int next_ms = SC8541_POLL_INTERVAL_MS;

	mutex_lock(&data->lock);
	if (READ_ONCE(data->stopped) || READ_ONCE(data->suspended))
		goto out_unlock;

	if (data->active) {
		const char *reason = sc8541_active_tick(data);

		if (reason) {
			sc8541_stop_cp(data, reason);
			if (data->taper_handoff_done ||
			    data->self_stop_latched ||
			    data->stop_fault_latched ||
			    data->timeout_latched)
				next_ms = SC8541_IDLE_POLL_INTERVAL_MS;
		}
	} else if (data->stop_fault_latched) {
		time64_t elapsed = ktime_get_boottime_seconds() -
				   data->fault_boottime_s;

		/*
		 * Never touch pump I2C while a stop fault is latched until the
		 * 5 s hardware watchdog has had time to expire and ADSP
		 * explicitly confirms physical unplug (return == 0, never < 0).
		 */
		if (elapsed >= SC8541_WDT_EXPIRE_GUARD_S &&
		    xiaomi_mca_is_usb_online() == 0)
			sc8541_reset_session_latches(data);
		else
			next_ms = elapsed < SC8541_WDT_EXPIRE_GUARD_S ?
				  SC8541_POLL_INTERVAL_MS :
				  SC8541_IDLE_POLL_INTERVAL_MS;
	} else if (data->cooldown_ticks > 0) {
		data->cooldown_ticks--;
	} else {
		if (data->taper_handoff_done || data->self_stop_latched ||
		    data->timeout_latched) {
			struct sc8541_pps_status pps;
			struct sc8541_cells cells;
			int pps_ret;

			pps_ret = xiamca_pps_get_status(&pps.min_mv,
							&pps.max_mv,
							&pps.max_ma,
							&pps.vbus_uv,
							&pps.t_min,
							&pps.t_max);
			if (pps_ret == -ENODEV &&
			    xiaomi_mca_is_usb_online() == 0) {
				sc8541_reset_session_latches(data);
			} else if (pps_ret == 0 &&
				   data->taper_handoff_done &&
				   !data->self_stop_latched &&
				   !data->timeout_latched &&
				   !xiamca_read_cells(&cells.vbat_min_mv,
						      &cells.vbat_max_mv,
						      &cells.soc_max)) {
				u32 rearm_vbat_mv =
					sc8541_near_full_vbat_mv(&data->lim,
								 pps.t_min) - 20U;

				if ((cells.soc_max <= SC8541_TAPER_RECHARGE_SOC &&
				     cells.vbat_max_mv < rearm_vbat_mv) ||
				    (cells.soc_max < SC8541_CELL_SOC_MAX &&
				     cells.vbat_max_mv < data->lim.recharge_mv))
					data->taper_handoff_done = false;
			}
		}

		if (data->taper_handoff_done || data->self_stop_latched ||
		    data->timeout_latched) {
			const char *reason = data->timeout_latched ?
				"fast-charge safety timer latched until unplug" :
				data->self_stop_latched ?
				"repeated self-stop latched to main buck" :
				"CV taper handed off to main buck";

			if (strcmp(data->last_idle_reason, reason) != 0) {
				dev_dbg(dev,
					"SC8541: waiting to start 2:1 charge pump: %s\n",
					reason);
				data->last_idle_reason = reason;
			}
			next_ms = SC8541_IDLE_POLL_INTERVAL_MS;
		} else {
			struct sc8541_admission adm;
			bool idle_backoff = false, handoff = false;
			const char *reason = sc8541_check_admission(data, &adm,
								    &idle_backoff,
								    &handoff);

			if (!reason) {
				reason = sc8541_start_cp(data, &adm);
				if (reason) {
					data->last_idle_reason = reason;
					if (data->taper_handoff_done ||
					    data->self_stop_latched ||
					    data->stop_fault_latched ||
					    data->timeout_latched)
						next_ms = SC8541_IDLE_POLL_INTERVAL_MS;
				}
			} else {
				if (idle_backoff &&
				    xiaomi_mca_is_usb_online() == 0)
					sc8541_reset_session_latches(data);
				if (handoff)
					data->taper_handoff_done = true;
				if (strcmp(data->last_idle_reason, reason) != 0) {
					dev_dbg(dev,
						"SC8541: waiting to start 2:1 charge pump: %s\n",
						reason);
					data->last_idle_reason = reason;
				}
				if (idle_backoff)
					next_ms = SC8541_IDLE_POLL_INTERVAL_MS;
			}
		}
	}

	data->ticks++;

	if (!READ_ONCE(data->stopped) && !READ_ONCE(data->suspended))
		queue_delayed_work(system_dfl_wq, &data->work,
				   msecs_to_jiffies(next_ms));

out_unlock:
	mutex_unlock(&data->lock);
}

static int sc8541_psy_notifier_cb(struct notifier_block *nb,
				  unsigned long action, void *ptr)
{
	struct sc8541_data *data = container_of(nb, struct sc8541_data, psy_nb);
	struct power_supply *psy = ptr;

	if (action == PSY_EVENT_PROP_CHANGED && psy && psy->desc &&
	    psy->desc->name && !strcmp(psy->desc->name, "xiaomi-mca-usb") &&
	    !READ_ONCE(data->stopped) && !READ_ONCE(data->suspended))
		mod_delayed_work(system_dfl_wq, &data->work,
				 msecs_to_jiffies(200));

	return NOTIFY_OK;
}

static void sc8541_teardown(struct i2c_client *client, const char *reason)
{
	struct sc8541_data *data = i2c_get_clientdata(client);
	bool started, psy_nb_reg;

	mutex_lock(&data->lock);
	WRITE_ONCE(data->stopped, true);
	started = data->started;
	psy_nb_reg = data->psy_nb_reg;
	data->psy_nb_reg = false;
	mutex_unlock(&data->lock);

	if (psy_nb_reg)
		power_supply_unreg_notifier(&data->psy_nb);
	if (started)
		cancel_delayed_work_sync(&data->work);

	mutex_lock(&data->lock);
	data->started = false;
	if (data->is_slave)
		sc8541_unregister_slave(client);
	if (data->active) {
		sc8541_stop_cp(data, reason);
	} else if (!data->stop_fault_latched) {
		if (sc8541_quiesce(client, data->is_slave ? "slave" : "idle")) {
			sc8541_latch_stop_fault(data);
			dev_crit(&client->dev,
				 "SC8541: quiesce FAILED during %s (slave=%d); latched stop fault\n",
				 reason, data->is_slave);
		}
	}
	if (data->awake_held) {
		pm_relax(&client->dev);
		data->awake_held = false;
	}
	mutex_unlock(&data->lock);
}

static int sc8541_parse_dt(struct sc8541_data *data)
{
	struct device *dev = &data->client->dev;
	struct sc8541_battery_limits *lim = &data->lim;
	u32 val_uv, val_ua, timeout_s;
	int ret;

	data->is_slave = device_property_read_bool(dev, "southchip,slave-mode");
	data->enable_dual = !device_property_read_bool(dev,
						       "southchip,disable-dual-pump");
	data->target_ibus_ma = SC8541_TARGET_IBUS_MAX_MA;
	if (!device_property_read_u32(dev, "southchip,target-ibus-microamp",
				      &val_ua))
		data->target_ibus_ma = clamp(val_ua / 1000U,
					     SC8541_TARGET_IBUS_MIN_MA,
					     SC8541_TARGET_IBUS_MAX_MA);

	ret = device_property_read_u32(dev, "southchip,vbat-ovp-microvolt",
				       &val_uv);
	if (ret)
		return dev_err_probe(dev, -EINVAL,
				     "missing required southchip,vbat-ovp-microvolt\n");
	if (val_uv % 10000U || val_uv / 1000U < SC8541_VBAT_OVP_MIN_MV ||
	    val_uv / 1000U > SC8541_VBAT_OVP_MAX_MV)
		return dev_err_probe(dev, -EINVAL,
				     "invalid southchip,vbat-ovp-microvolt %u\n",
				     val_uv);
	lim->vbat_ovp_mv = val_uv / 1000U;

	lim->vbus_ovp_mv = SC8541_VBUS_OVP_DEFAULT_MV;
	if (!device_property_read_u32(dev, "southchip,vbus-ovp-microvolt",
				      &val_uv)) {
		if (val_uv % 50000U ||
		    val_uv / 1000U < SC8541_VBUS_OVP_MIN_MV ||
		    val_uv / 1000U > SC8541_VBUS_OVP_MAX_MV)
			return dev_err_probe(dev, -EINVAL,
					     "invalid southchip,vbus-ovp-microvolt %u\n",
					     val_uv);
		lim->vbus_ovp_mv = val_uv / 1000U;
	}

	lim->ibus_ocp_ma = SC8541_IBUS_OCP_DEFAULT_MA;
	if (!device_property_read_u32(dev, "southchip,ibus-ocp-microamp",
				      &val_ua)) {
		if (val_ua % 250000U ||
		    val_ua / 1000U < SC8541_IBUS_OCP_MIN_MA ||
		    val_ua / 1000U > SC8541_IBUS_OCP_MAX_MA)
			return dev_err_probe(dev, -EINVAL,
					     "invalid southchip,ibus-ocp-microamp %u\n",
					     val_ua);
		lim->ibus_ocp_ma = val_ua / 1000U;
	}

	lim->vusb_ovp_mv = SC8541_VUSB_OVP_DEFAULT_MV;
	if (!device_property_read_u32(dev, "southchip,vusb-ovp-microvolt",
				      &val_uv)) {
		if (val_uv % 1000000U ||
		    val_uv / 1000U < SC8541_VUSB_OVP_MIN_MV ||
		    val_uv / 1000U > SC8541_VUSB_OVP_MAX_MV)
			return dev_err_probe(dev, -EINVAL,
					     "invalid southchip,vusb-ovp-microvolt %u\n",
					     val_uv);
		lim->vusb_ovp_mv = val_uv / 1000U;
	}

	lim->charge_timeout_s = SC8541_CHARGE_TIMEOUT_DEFAULT_S;
	if (!device_property_read_u32(dev, "southchip,charge-timeout-sec",
				      &timeout_s)) {
		if (timeout_s < SC8541_CHARGE_TIMEOUT_MIN_S ||
		    timeout_s > SC8541_CHARGE_TIMEOUT_MAX_S)
			return dev_err_probe(dev, -EINVAL,
					     "invalid southchip,charge-timeout-sec %u\n",
					     timeout_s);
		lim->charge_timeout_s = timeout_s;
	}

	if (data->is_slave) {
		lim->vbat_ovp_alarm_mv = max(lim->vbat_ovp_mv - 150U,
					     SC8541_VBAT_OVP_MIN_MV);
		return 0;
	}

	/* Master pump requires monitored-battery; never fall back to constants. */
	{
		struct device_node *bat_np;
		u32 vmin_uv = 0, vmax_uv = 0;

		bat_np = of_parse_phandle(dev->of_node, "monitored-battery", 0);
		if (!bat_np)
			return dev_err_probe(dev, -EINVAL,
					     "missing required monitored-battery phandle\n");
		if (!of_device_is_compatible(bat_np, "simple-battery")) {
			of_node_put(bat_np);
			return dev_err_probe(dev, -EINVAL,
					     "monitored-battery is not simple-battery\n");
		}
		ret = of_property_read_u32(bat_np,
					   "voltage-min-design-microvolt",
					   &vmin_uv);
		if (ret) {
			of_node_put(bat_np);
			return dev_err_probe(dev, -EINVAL,
					     "monitored-battery lacks voltage-min-design-microvolt\n");
		}
		ret = of_property_read_u32(bat_np,
					   "constant-charge-voltage-max-microvolt",
					   &vmax_uv);
		if (ret)
			ret = of_property_read_u32(bat_np,
						   "voltage-max-design-microvolt",
						   &vmax_uv);
		of_node_put(bat_np);
		if (ret)
			return dev_err_probe(dev, -EINVAL,
					     "monitored-battery lacks constant-charge-voltage-max-microvolt\n");

		lim->v_min_mv = vmin_uv / 1000U;
		lim->v_max_mv = vmax_uv / 1000U;
	}

	if (lim->v_min_mv < SC8541_CELL_VMIN_FLOOR_MV ||
	    lim->v_max_mv < SC8541_CELL_VMAX_MIN_MV ||
	    lim->v_max_mv > SC8541_CELL_VMAX_MAX_MV ||
	    lim->v_min_mv >= lim->v_max_mv)
		return dev_err_probe(dev, -EINVAL,
				     "invalid monitored-battery voltages (%u..%u mV)\n",
				     lim->v_min_mv, lim->v_max_mv);

	if (lim->vbat_ovp_mv < lim->v_max_mv + SC8541_VBAT_OVP_MARGIN_MIN_MV ||
	    lim->vbat_ovp_mv > lim->v_max_mv + SC8541_VBAT_OVP_MARGIN_MAX_MV)
		return dev_err_probe(dev, -EINVAL,
				     "vbat-ovp (%u mV) must be %u..%u mV above battery v_max (%u mV)\n",
				     lim->vbat_ovp_mv,
				     SC8541_VBAT_OVP_MARGIN_MIN_MV,
				     SC8541_VBAT_OVP_MARGIN_MAX_MV,
				     lim->v_max_mv);

	/* Derive all CV/taper/guard thresholds strictly from DT v_max_mv. */
	lim->vbat_ovp_alarm_mv = clamp(min(lim->vbat_ovp_mv - 100U,
					   lim->v_max_mv + 50U),
				       SC8541_VBAT_OVP_MIN_MV,
				       SC8541_VBAT_OVP_MAX_MV);
	lim->slow_ramp_mv = lim->v_max_mv - 20U;
	lim->dual_enter_mv = lim->v_max_mv - 105U;
	lim->dual_exit_mv = lim->v_max_mv - 5U;
	lim->cv_hold_mv = lim->v_max_mv;
	lim->cv_taper_mv = lim->v_max_mv + 5U;
	lim->cv_fast_mv = lim->v_max_mv + 10U;
	lim->cool_taper_mv = lim->v_max_mv - 10U;
	lim->start_max_mv = lim->v_max_mv;
	lim->stop_mv = lim->v_max_mv + 25U;
	lim->hard_stop_mv = min(lim->vbat_ovp_mv - 50U, lim->v_max_mv + 45U);
	lim->recharge_mv = lim->v_max_mv - 130U;

	lim->adc_slow_ramp_mv = lim->v_max_mv + 115U;
	lim->adc_cv_hold_mv = lim->v_max_mv + 150U;
	lim->adc_cv_taper_mv = lim->v_max_mv + 165U;
	lim->adc_cv_fast_mv = lim->v_max_mv + 180U;
	lim->adc_hard_stop_mv = min(lim->vbat_ovp_mv, lim->v_max_mv + 200U);

	if (device_property_present(dev, "southchip,step-charge-microvolt") ||
	    device_property_present(dev, "southchip,step-charge-microamp")) {
		int nv = device_property_count_u32(dev,
						   "southchip,step-charge-microvolt");
		int na = device_property_count_u32(dev,
						   "southchip,step-charge-microamp");
		u32 raw_v[SC8541_MAX_STEP_POINTS];
		u32 raw_a[SC8541_MAX_STEP_POINTS];
		int i;

		if (nv <= 0 || nv != na || nv > SC8541_MAX_STEP_POINTS)
			return dev_err_probe(dev, -EINVAL,
					     "invalid step-charge table sizes (%d/%d)\n",
					     nv, na);
		ret = device_property_read_u32_array(dev,
						     "southchip,step-charge-microvolt",
						     raw_v, nv);
		if (ret)
			return ret;
		ret = device_property_read_u32_array(dev,
						     "southchip,step-charge-microamp",
						     raw_a, na);
		if (ret)
			return ret;
		for (i = 0; i < nv; i++) {
			u32 mv = raw_v[i] / 1000U;
			u32 ma = raw_a[i] / 1000U;

			if (mv <= lim->v_min_mv || mv > lim->v_max_mv ||
			    (i > 0 && mv <= lim->step_mv[i - 1]) ||
			    ma < 500U || ma > data->target_ibus_ma)
				return dev_err_probe(dev, -EINVAL,
						     "invalid step-charge entry %d (%u mV, %u mA)\n",
						     i, mv, ma);
			lim->step_mv[i] = mv;
			lim->step_ma[i] = ma;
		}
		lim->step_count = nv;
	}

	return 0;
}

static int sc8541_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc8541_data *data;
	u8 id;
	int ret;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->client = client;
	ret = sc8541_parse_dt(data);
	if (ret)
		return ret;

	if (!data->is_slave) {
		struct device *mca_dev;

		/*
		 * Defer until xiaomi_mca_chg is bound and link to it so DPM
		 * always suspends SC8541 before xiaomi_mca_chg and resumes
		 * xiaomi_mca_chg before SC8541.
		 */
		mca_dev = xiaomi_mca_get_device();
		if (!mca_dev)
			return dev_err_probe(dev, -EPROBE_DEFER,
					     "waiting for xiaomi_mca_chg\n");
		if (!device_is_bound(mca_dev)) {
			put_device(mca_dev);
			return dev_err_probe(dev, -EPROBE_DEFER,
					     "xiaomi_mca_chg not yet bound\n");
		}
		if (!device_link_add(dev, mca_dev,
				     DL_FLAG_AUTOREMOVE_CONSUMER)) {
			put_device(mca_dev);
			return dev_err_probe(dev, -EPROBE_DEFER,
					     "failed to link to xiaomi_mca_chg\n");
		}
		put_device(mca_dev);
	}

	ret = sc8541_read_u8(client, SC8541_REG_DEVICE_ID, &id);
	if (ret)
		return ret;
	if (id != SC8541_DEVICE_ID) {
		dev_err(dev, "SC8541: unexpected device id 0x%02x at 0x%02x\n",
			id, client->addr);
		return -ENODEV;
	}

	ret = sc8541_program_safety_limits(data);
	if (ret)
		return ret;

	ret = sc8541_report_telemetry(client, id);
	if (ret)
		return ret;

	data->busucp_enabled = true;
	data->slave_busucp_enabled = true;
	data->last_idle_reason = "";

	mutex_init(&data->lock);
	INIT_DELAYED_WORK(&data->work, sc8541_cp_work);
	i2c_set_clientdata(client, data);

	if (data->is_slave) {
		sc8541_register_slave(client);
		dev_dbg(dev,
			"SC8541 at 0x%02x: registered as slave pump (vbat_ovp=%u mV)\n",
			client->addr, data->lim.vbat_ovp_mv);
	} else {
		device_init_wakeup(dev, true);
		data->psy_nb.notifier_call = sc8541_psy_notifier_cb;
		ret = power_supply_reg_notifier(&data->psy_nb);
		if (ret)
			dev_warn(dev, "SC8541: failed to register psy notifier: %d\n",
				 ret);
		else
			data->psy_nb_reg = true;
		mutex_lock(&data->lock);
		data->started = true;
		queue_delayed_work(system_dfl_wq, &data->work,
				   msecs_to_jiffies(SC8541_POLL_INTERVAL_MS));
		mutex_unlock(&data->lock);
		dev_dbg(dev,
			"SC8541 at 0x%02x: 2:1 charge pump armed (dual=%d, target_ibus=%u mA, vmax=%u mV, vbat_ovp=%u mV, timeout=%u s)\n",
			client->addr, data->enable_dual, data->target_ibus_ma,
			data->lim.v_max_mv, data->lim.vbat_ovp_mv,
			data->lim.charge_timeout_s);
	}

	return 0;
}

static void sc8541_remove(struct i2c_client *client)
{
	struct sc8541_data *data = i2c_get_clientdata(client);

	sc8541_teardown(client, "remove");
	if (!data->is_slave)
		device_init_wakeup(&client->dev, false);
}

static void sc8541_shutdown(struct i2c_client *client)
{
	sc8541_teardown(client, "shutdown");
}

static int sc8541_suspend(struct device *dev)
{
	struct sc8541_data *data = dev_get_drvdata(dev);
	int ret = 0;

	if (data->is_slave) {
		u8 r0f = 0;

		mutex_lock(&data->lock);
		if (data->stop_fault_latched) {
			dev_warn(dev,
				 "SC8541 slave: refusing suspend with stop fault latched\n");
			ret = -EBUSY;
		} else if (sc8541_read_u8(data->client, SC8541_REG_CHARGE_CTRL,
					  &r0f) ||
			   (r0f & SC8541_CHARGE_ENABLE)) {
			dev_warn(dev,
				 "SC8541 slave: refusing suspend while converter enabled or unreadable (0x0f=0x%02x)\n",
				 r0f);
			ret = -EBUSY;
		} else {
			WRITE_ONCE(data->suspended, true);
		}
		mutex_unlock(&data->lock);
		return ret;
	}

	WRITE_ONCE(data->suspended, true);
	cancel_delayed_work_sync(&data->work);
	mutex_lock(&data->lock);
	if (data->stop_fault_latched) {
		ret = -EBUSY;
	} else if (data->active) {
		if (sc8541_stop_cp(data, "system suspend"))
			ret = -EBUSY;
	}
	if (ret) {
		WRITE_ONCE(data->suspended, false);
		if (data->started && !READ_ONCE(data->stopped))
			queue_delayed_work(system_dfl_wq, &data->work,
					   msecs_to_jiffies(SC8541_POLL_INTERVAL_MS));
	}
	mutex_unlock(&data->lock);
	return ret;
}

static int sc8541_resume(struct device *dev)
{
	struct sc8541_data *data = dev_get_drvdata(dev);

	if (data->is_slave) {
		mutex_lock(&data->lock);
		WRITE_ONCE(data->suspended, false);
		mutex_unlock(&data->lock);
		return 0;
	}

	WRITE_ONCE(data->suspended, false);
	mutex_lock(&data->lock);
	if (data->started && !READ_ONCE(data->stopped))
		queue_delayed_work(system_dfl_wq, &data->work,
				   msecs_to_jiffies(SC8541_POLL_INTERVAL_MS));
	mutex_unlock(&data->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sc8541_pm_ops, sc8541_suspend, sc8541_resume);

static const struct of_device_id sc8541_of_match[] = {
	{ .compatible = "southchip,sc8541" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc8541_of_match);

static const struct i2c_device_id sc8541_id_table[] = {
	{ "sc8541" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sc8541_id_table);

static struct i2c_driver sc8541_driver = {
	.driver = {
		.name = "sc8541-charger",
		.of_match_table = sc8541_of_match,
		.pm = pm_sleep_ptr(&sc8541_pm_ops),
	},
	.probe = sc8541_probe,
	.remove = sc8541_remove,
	.shutdown = sc8541_shutdown,
	.id_table = sc8541_id_table,
};
module_i2c_driver(sc8541_driver);

MODULE_DESCRIPTION("Southchip SC8541 dual 2:1 charge pump driver");
MODULE_LICENSE("GPL");
