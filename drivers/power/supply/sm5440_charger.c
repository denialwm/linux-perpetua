// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5440 2:1 direct charger, next to an SM5714.
 *
 * TCPM owns the USB Power Delivery policy. This driver asks it for a PPS
 * contract, takes the battery over from the SM5714 and runs the pump. Every
 * failure turns the pump off and gives the battery back to the switching
 * charger. The register sequence is that of Samsung's sm5440_charger.c.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/power/sm5714.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>

#define SM5440_REG_INT1			0x00
#define SM5440_REG_STATUS1		0x08
#define SM5440_REG_STATUS3		0x0a
#define  SM5440_STATUS3_VBUSPOK		BIT(5)
#define SM5440_REG_CNTL1		0x0c
#define  SM5440_CNTL1_SW_RESET		BIT(0)
#define  SM5440_CNTL1_WDT_30S		(4 << 4)
#define  SM5440_CNTL1_WDT_EN		BIT(7)
#define SM5440_REG_CNTL2		0x0d
#define SM5440_REG_CNTL3		0x0e
#define SM5440_REG_CNTL4		0x0f
#define SM5440_REG_CNTL5		0x10
#define  SM5440_CNTL5_OP_MODE_MASK	GENMASK(3, 2)
#define  SM5440_CNTL5_CHG_ON		BIT(2)
#define SM5440_REG_CNTL6		0x11
#define SM5440_REG_CNTL7		0x12
#define SM5440_REG_VBUSCNTL		0x13
#define SM5440_REG_VBATCNTL		0x14
#define SM5440_REG_VOUTCNTL		0x15
#define SM5440_REG_IBUSCNTL		0x16
#define SM5440_REG_PRTNCNTL		0x19
#define SM5440_REG_THEMCNTL1		0x1a
#define SM5440_REG_ADCCNTL1		0x1c
#define  SM5440_ADCCNTL1_ENABLE		BIT(0)
#define  SM5440_ADCCNTL1_CONTINUOUS	BIT(1)
#define  SM5440_ADCCNTL1_AVG_32		BIT(3)
#define SM5440_REG_ADCCNTL2		0x1d
#define SM5440_REG_ADC_VBUS1		0x1e
#define SM5440_REG_ADC_IBUS1		0x22
#define SM5440_REG_ADC_DIETEMP		0x26
#define SM5440_REG_ADC_VBAT1		0x27
#define SM5440_REG_DEVICEID		0x2b
#define  SM5440_DEVICEID_MASK		GENMASK(3, 0)

#define SM5440_POLL_MS			1000
#define SM5440_RETRY_MS			30000
#define SM5440_FIRST_START_MS		10000

/*
 * How many refreshes in a row may meet a busy port. One goes out every other
 * second and a source waits about ten seconds for it.
 */
#define SM5440_MAX_MISSES		3

/* After so many stops, wait for an unplug. */
#define SM5440_MAX_FAULTS		3

#define SM5440_FREQUENCY_KHZ		450
#define SM5440_VBATREG_MV		4400
#define SM5440_IBUS_LIMIT_MA		3000

/*
 * What the loop aims for at the input, and the current that the Request asks
 * for. Above 3400 mA the input current still rises, but the power into the
 * battery does not: the rest is heat in the pump.
 */
#define SM5440_TARGET_IBUS_MA		2200
#define SM5440_IBUS_TOLERANCE_MA	150
#define SM5440_REQUEST_MA		3400

/*
 * The bus has to stay above twice the battery, or the current turns round and
 * the chip stops. The cable takes about 400 mV of the headroom at 1.8 A.
 */
#define SM5440_HEADROOM_MV		1100
#define SM5440_MAX_HEADROOM_MV		2000
#define SM5440_MIN_BUS_MV		8200
#define SM5440_MAX_BUS_MV		10500
#define SM5440_STEP_MV			40

/* The values of ONLINE of a TCPM power supply */
#define TCPM_ONLINE_FIXED		1
#define TCPM_ONLINE_PPS			2

struct sm5440 {
	struct device *dev;
	struct i2c_client *client;
	struct power_supply *tcpm;
	struct power_supply *battery;
	struct delayed_work work;
	int target_mv;
	int target_ma;
	unsigned int ticks;
	unsigned int misses;
	unsigned int faults;
	bool start_failed;
	bool active;		/* the pump may run, or the battery is ours */
	bool restoring;		/* on the way back to the switching charger */
};

static int sm5440_update_bits(struct sm5440 *sm, u8 reg, u8 mask, u8 val)
{
	int old;

	old = i2c_smbus_read_byte_data(sm->client, reg);
	if (old < 0)
		return old;

	return i2c_smbus_write_byte_data(sm->client, reg,
					 (old & ~mask) | (val & mask));
}

static int sm5440_read_adc_pair(struct sm5440 *sm, u8 reg)
{
	int high, low;

	high = i2c_smbus_read_byte_data(sm->client, reg);
	if (high < 0)
		return high;
	low = i2c_smbus_read_byte_data(sm->client, reg + 1);
	if (low < 0)
		return low;

	return (high << 5) | (low >> 3);
}

static int sm5440_adc_vbus_mv(struct sm5440 *sm)
{
	int raw = sm5440_read_adc_pair(sm, SM5440_REG_ADC_VBUS1);

	return raw < 0 ? raw : 4096 + raw;
}

static int sm5440_adc_ibus_ma(struct sm5440 *sm)
{
	int raw = sm5440_read_adc_pair(sm, SM5440_REG_ADC_IBUS1);

	return raw < 0 ? raw : raw * 625 / 1000;
}

static int sm5440_adc_vbat_mv(struct sm5440 *sm)
{
	int raw = sm5440_read_adc_pair(sm, SM5440_REG_ADC_VBAT1);

	return raw < 0 ? raw : 2048 + raw / 2;
}

/* In tenths of a degree, like the battery's temperature */
static int sm5440_adc_die_temp(struct sm5440 *sm)
{
	int raw = i2c_smbus_read_byte_data(sm->client, SM5440_REG_ADC_DIETEMP);

	return raw < 0 ? raw : 225 + raw * 5;
}

static int sm5440_psy_get(struct power_supply *psy,
			  enum power_supply_property prop)
{
	union power_supply_propval val;
	int ret;

	ret = power_supply_get_property(psy, prop, &val);

	return ret ? ret : val.intval;
}

static int sm5440_psy_set(struct power_supply *psy,
			  enum power_supply_property prop, int value)
{
	union power_supply_propval val = { .intval = value };

	return power_supply_set_property(psy, prop, &val);
}

/* What TCPM's least power of 15 W needs at this voltage, in steps of 50 mA */
static int sm5440_floor_ma(int mv)
{
	return DIV_ROUND_UP(DIV_ROUND_UP(15000000, mv), 50) * 50;
}

/*
 * Fit a Request into what the source offers, in the steps of the message. A
 * source that ends below min_mv would lose the headroom of the pump, and one
 * that cannot give 15 W at every voltage of the bus would be refused as soon
 * as the battery sags. The switching charger does as well on those.
 */
static int sm5440_fit_request(int max_mv, int max_ma, int min_mv, int *mv,
			      int *ma)
{
	if (max_mv < min_mv || max_ma < sm5440_floor_ma(SM5440_MIN_BUS_MV))
		return -ERANGE;

	*mv = rounddown(min(*mv, max_mv), 20);
	*ma = rounddown(min(SM5440_REQUEST_MA, max_ma), 50);

	return 0;
}

/*
 * TCPM knows the limits of the source only while PPS is active, and may move
 * to another profile later, so read them for every Request.
 */
static int sm5440_send_request(struct sm5440 *sm, int min_mv)
{
	int max_ua, max_uv, online, ret;

	online = sm5440_psy_get(sm->tcpm, POWER_SUPPLY_PROP_ONLINE);
	if (online != TCPM_ONLINE_PPS)
		return online < 0 ? online : -ENOLINK;
	max_uv = sm5440_psy_get(sm->tcpm, POWER_SUPPLY_PROP_VOLTAGE_MAX);
	if (max_uv < 0)
		return max_uv;
	max_ua = sm5440_psy_get(sm->tcpm, POWER_SUPPLY_PROP_CURRENT_MAX);
	if (max_ua < 0)
		return max_ua;

	ret = sm5440_fit_request(max_uv / 1000, max_ua / 1000, min_mv,
				 &sm->target_mv, &sm->target_ma);
	if (ret)
		return ret;

	ret = sm5440_psy_set(sm->tcpm, POWER_SUPPLY_PROP_CURRENT_NOW,
			     sm->target_ma * 1000);
	if (ret)
		return ret;

	return sm5440_psy_set(sm->tcpm, POWER_SUPPLY_PROP_VOLTAGE_NOW,
			      sm->target_mv * 1000);
}

static int sm5440_pump_off(struct sm5440 *sm)
{
	int i, ret;

	for (i = 0; i < 5; i++) {
		ret = sm5440_update_bits(sm, SM5440_REG_CNTL5,
					 SM5440_CNTL5_OP_MODE_MASK, 0);
		if (!ret)
			ret = i2c_smbus_read_byte_data(sm->client,
						       SM5440_REG_CNTL5);
		if (ret >= 0 && !(ret & SM5440_CNTL5_OP_MODE_MASK))
			return 0;
		usleep_range(5000, 10000);
	}

	return ret < 0 ? ret : -EIO;
}

/*
 * Turn the pump off first. The SM5714 gets the bus only when the source is
 * back at its fixed voltage, because PPS may stand at 10.5 V. Returns false
 * while that is not so; the next call goes on.
 */
static bool sm5440_restore(struct sm5440 *sm)
{
	int ret;

	sm->restoring = true;
	ret = sm5440_pump_off(sm);
	if (ret) {
		/* Nobody serves the watchdog now. It ends the pump in 30 s. */
		dev_err_ratelimited(sm->dev, "cannot turn the pump off: %d\n",
				    ret);
		return false;
	}
	sm5440_update_bits(sm, SM5440_REG_CNTL1, SM5440_CNTL1_WDT_EN, 0);
	sm5440_update_bits(sm, SM5440_REG_ADCCNTL1, SM5440_ADCCNTL1_ENABLE, 0);

	if (sm5440_psy_get(sm->tcpm, POWER_SUPPLY_PROP_ONLINE) ==
	    TCPM_ONLINE_PPS) {
		ret = sm5440_psy_set(sm->tcpm, POWER_SUPPLY_PROP_ONLINE,
				     TCPM_ONLINE_FIXED);
		if (ret || sm5440_psy_get(sm->tcpm, POWER_SUPPLY_PROP_ONLINE) ==
			   TCPM_ONLINE_PPS) {
			dev_warn_ratelimited(sm->dev,
					     "the source is still in PPS: %d\n",
					     ret);
			return false;
		}
	}

	ret = sm5714_battery_set_direct_charge(false);
	if (ret)
		dev_err(sm->dev, "cannot restart the switching charger: %d\n",
			ret);
	sm->restoring = false;
	sm->active = false;

	return true;
}

/* For the ways out that have no next poll */
static void sm5440_restore_now(struct sm5440 *sm)
{
	int i;

	/* Longer than the watchdog of the pump and the PPS time of a source */
	for (i = 0; i < 70; i++) {
		if (sm5440_restore(sm))
			return;
		msleep(500);
	}
	sm5714_battery_set_direct_charge(false);
	sm->restoring = false;
	sm->active = false;
}

static int sm5440_reset(struct sm5440 *sm)
{
	int i, ret;

	ret = i2c_smbus_write_byte_data(sm->client, SM5440_REG_CNTL1,
					SM5440_CNTL1_SW_RESET);
	if (ret)
		return ret;

	for (i = 0; i < 255; i++) {
		usleep_range(1000, 2000);
		ret = i2c_smbus_read_byte_data(sm->client, SM5440_REG_CNTL1);
		if (ret < 0)
			return ret;
		if (!(ret & SM5440_CNTL1_SW_RESET))
			return 0;
	}

	return -ETIMEDOUT;
}

static int sm5440_hw_init(struct sm5440 *sm)
{
	static const struct { u8 reg, val; } init[] = {
		{ SM5440_REG_CNTL1, SM5440_CNTL1_WDT_30S },
		{ SM5440_REG_CNTL2, 0xf2 },
		{ SM5440_REG_CNTL3, 0xb8 },
		{ SM5440_REG_CNTL4, 0xff },
		{ SM5440_REG_CNTL6, 0x09 },
		{ SM5440_REG_CNTL7, (SM5440_FREQUENCY_KHZ - 250) / 50 },
		{ SM5440_REG_VBUSCNTL, 0x07 },
		{ SM5440_REG_VBATCNTL, (SM5440_VBATREG_MV - 3800) * 10 / 125 },
		{ SM5440_REG_VOUTCNTL, 0x3f },
		{ SM5440_REG_IBUSCNTL, SM5440_IBUS_LIMIT_MA / 50 },
		{ SM5440_REG_PRTNCNTL, 0xfe },
		{ SM5440_REG_THEMCNTL1, 0x0c },
		{ SM5440_REG_ADCCNTL1, SM5440_ADCCNTL1_AVG_32 |
				       SM5440_ADCCNTL1_CONTINUOUS |
				       SM5440_ADCCNTL1_ENABLE },
		{ SM5440_REG_ADCCNTL2, 0xdf },
	};
	int i, ret;

	ret = sm5440_reset(sm);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(init); i++) {
		ret = i2c_smbus_write_byte_data(sm->client, init[i].reg,
						init[i].val);
		if (ret)
			return ret;
	}

	/* A read clears the four interrupt latches. */
	for (i = 0; i < 4; i++) {
		ret = i2c_smbus_read_byte_data(sm->client, SM5440_REG_INT1 + i);
		if (ret < 0)
			return ret;
	}

	return 0;
}

/* The least the pump needs: twice the battery, and what the cable takes. */
static int sm5440_floor_mv(int battery_mv)
{
	int mv = DIV_ROUND_UP(battery_mv * 2 + SM5440_HEADROOM_MV, 20) * 20;

	return clamp(mv, SM5440_MIN_BUS_MV, SM5440_MAX_BUS_MV);
}

/*
 * A Request ends before the source has reached the voltage. The pump must not
 * load a bus that is still on its way up: it collapses, and the chip stops.
 */
static int sm5440_wait_for_bus(struct sm5440 *sm)
{
	int i, mv;

	for (i = 0; i < 30; i++) {
		msleep(100);
		mv = sm5440_adc_vbus_mv(sm);
		if (mv < 0)
			return mv;
		if (mv >= sm->target_mv - 500)
			return 0;
	}

	return -ETIMEDOUT;
}

static int sm5440_start_pump(struct sm5440 *sm)
{
	int ret;

	ret = sm5440_hw_init(sm);
	if (ret)
		return ret;

	ret = sm5440_psy_set(sm->tcpm, POWER_SUPPLY_PROP_ONLINE,
			     TCPM_ONLINE_PPS);
	if (ret)
		return ret;
	ret = sm5440_send_request(sm, sm->target_mv);
	if (ret)
		return ret;
	ret = sm5440_wait_for_bus(sm);
	if (ret)
		return ret;

	/* The watchdog runs before the pump does. */
	ret = sm5440_update_bits(sm, SM5440_REG_CNTL1, SM5440_CNTL1_WDT_EN,
				 SM5440_CNTL1_WDT_EN);
	if (ret)
		return ret;
	ret = sm5440_update_bits(sm, SM5440_REG_CNTL5,
				 SM5440_CNTL5_OP_MODE_MASK,
				 SM5440_CNTL5_CHG_ON);
	if (ret)
		return ret;

	msleep(100);
	ret = i2c_smbus_read_byte_data(sm->client, SM5440_REG_STATUS3);
	if (ret < 0)
		return ret;

	return ret & SM5440_STATUS3_VBUSPOK ? 0 : -ENOLINK;
}

static int sm5440_start(struct sm5440 *sm)
{
	int battery_uv, ret;

	battery_uv = sm5440_psy_get(sm->battery, POWER_SUPPLY_PROP_VOLTAGE_NOW);
	if (battery_uv < 0)
		return battery_uv;

	sm->target_mv = sm5440_floor_mv(battery_uv / 1000);
	sm->ticks = 0;
	sm->misses = 0;

	/* The switching path opens while the bus is still at its fixed 9 V. */
	ret = sm5714_battery_set_direct_charge(true);
	if (ret)
		return ret;

	sm->active = true;

	ret = sm5440_start_pump(sm);
	if (ret) {
		sm5440_restore(sm);
		return ret;
	}

	dev_dbg(sm->dev, "started: PPS %d mV, %d mA\n", sm->target_mv,
		sm->target_ma);

	return 0;
}

static bool sm5440_eligible(struct sm5440 *sm)
{
	int capacity, online, temp, voltage;

	online = sm5440_psy_get(sm->tcpm, POWER_SUPPLY_PROP_ONLINE);
	if (online <= 0) {
		/* The next source gets a log line of its own. */
		sm->start_failed = false;
		sm->faults = 0;
		return false;
	}
	if (sm->faults >= SM5440_MAX_FAULTS)
		return false;

	capacity = sm5714_battery_get_raw_capacity();
	temp = sm5440_psy_get(sm->battery, POWER_SUPPLY_PROP_TEMP);
	voltage = sm5440_psy_get(sm->battery, POWER_SUPPLY_PROP_VOLTAGE_NOW);

	return capacity >= 5 && capacity < 90 && temp >= 100 && temp < 420 &&
	       voltage >= 3500000 && voltage < 4350000;
}

/*
 * A source leaves PPS when no Request comes for about ten seconds, so send
 * one every other second. The voltage follows the measured input current: the
 * battery rises while it charges, and the current would fall with a voltage
 * that stays the same.
 */
static int sm5440_refresh(struct sm5440 *sm)
{
	int battery_uv, ceil_mv, ibus;
	int floor_mv = sm->target_mv;
	int last_mv = sm->target_mv;
	int ret;

	battery_uv = sm5440_psy_get(sm->battery, POWER_SUPPLY_PROP_VOLTAGE_NOW);
	if (battery_uv > 0) {
		floor_mv = sm5440_floor_mv(battery_uv / 1000);
		ceil_mv = min(battery_uv / 1000 * 2 + SM5440_MAX_HEADROOM_MV,
			      SM5440_MAX_BUS_MV);
		ibus = sm5440_adc_ibus_ma(sm);
		if (ibus >= 0 &&
		    ibus < SM5440_TARGET_IBUS_MA - SM5440_IBUS_TOLERANCE_MA)
			sm->target_mv += SM5440_STEP_MV;
		else if (ibus > SM5440_TARGET_IBUS_MA +
				SM5440_IBUS_TOLERANCE_MA)
			sm->target_mv -= SM5440_STEP_MV;
		sm->target_mv = clamp(sm->target_mv, floor_mv, ceil_mv);
	}

	ret = sm5440_send_request(sm, floor_mv);
	if (!ret) {
		sm->misses = 0;
	} else if (ret == -EAGAIN && sm->misses < SM5440_MAX_MISSES) {
		/* The contract goes on, at the voltage the source still has. */
		sm->misses++;
		sm->target_mv = last_mv;
		ret = 0;
	}

	return ret;
}

/* One second of charging. Returns why it has to end, or NULL. */
static const char *sm5440_run(struct sm5440 *sm)
{
	int capacity, die, ibus, mode, status3, temp, vbat, vbus;

	if (++sm->ticks >= 2) {
		sm->ticks = 0;
		if (sm5440_refresh(sm))
			return "PPS request";
	}

	capacity = sm5714_battery_get_raw_capacity();
	temp = sm5440_psy_get(sm->battery, POWER_SUPPLY_PROP_TEMP);
	mode = i2c_smbus_read_byte_data(sm->client, SM5440_REG_CNTL5);
	status3 = i2c_smbus_read_byte_data(sm->client, SM5440_REG_STATUS3);
	vbus = sm5440_adc_vbus_mv(sm);
	ibus = sm5440_adc_ibus_ma(sm);
	vbat = sm5440_adc_vbat_mv(sm);
	die = sm5440_adc_die_temp(sm);

	if (capacity < 0 || mode < 0 || status3 < 0 || vbus < 0 || ibus < 0 ||
	    vbat < 0 || die < 0)
		return "no reading";
	if (!(mode & SM5440_CNTL5_CHG_ON))
		return "the chip stopped";
	if (!(status3 & SM5440_STATUS3_VBUSPOK))
		return "bus not good";
	if (capacity >= 90)
		return "charge level";
	if (temp < 100 || temp >= 420)
		return "battery temperature";
	if (vbus > 10800)
		return "bus voltage";
	if (vbat > 4450)
		return "battery voltage";
	if (die >= 1100)
		return "pump temperature";

	dev_dbg(sm->dev, "battery %d dC, bus %d mV %d mA, vbat %d mV, die %d dC\n",
		temp, vbus, ibus, vbat, die);

	/* A write to CNTL1 serves the watchdog. */
	if (sm5440_update_bits(sm, SM5440_REG_CNTL1, SM5440_CNTL1_WDT_EN,
			       SM5440_CNTL1_WDT_EN))
		return "watchdog";

	return NULL;
}

static void sm5440_stop(struct sm5440 *sm, const char *why)
{
	int i, latch[4];

	/* They say what the chip complained about, and clear on read. */
	for (i = 0; i < 4; i++)
		latch[i] = i2c_smbus_read_byte_data(sm->client,
						    SM5440_REG_INT1 + i);
	dev_info(sm->dev, "stopped: %s, interrupts %#x %#x %#x %#x\n", why,
		 latch[0], latch[1], latch[2], latch[3]);
	/* The end of a charge and an unplug are no faults. */
	if (sm5440_psy_get(sm->tcpm, POWER_SUPPLY_PROP_ONLINE) > 0 &&
	    sm5714_battery_get_raw_capacity() < 90 &&
	    ++sm->faults == SM5440_MAX_FAULTS)
		dev_warn(sm->dev, "no new start until an unplug\n");
	sm5440_restore(sm);
}

static void sm5440_work(struct work_struct *work)
{
	struct sm5440 *sm = container_of(to_delayed_work(work), struct sm5440,
					 work);
	unsigned int delay = SM5440_POLL_MS;
	const char *why;
	int ret;

	if (sm->restoring) {
		if (sm5440_restore(sm))
			delay = SM5440_RETRY_MS;
	} else if (sm->active) {
		why = sm5440_run(sm);
		if (why) {
			sm5440_stop(sm, why);
			if (!sm->restoring)
				delay = SM5440_RETRY_MS;
		}
	} else if (!sm5440_eligible(sm)) {
		delay = SM5440_RETRY_MS;
	} else {
		ret = sm5440_start(sm);
		if (ret) {
			/* Once, not every 30 s for a whole charge */
			if (!sm->start_failed)
				dev_warn(sm->dev, "start failed: %d\n", ret);
			if (!sm->restoring)
				delay = SM5440_RETRY_MS;
		}
		sm->start_failed = ret;
	}

	schedule_delayed_work(&sm->work, msecs_to_jiffies(delay));
}

static void sm5440_put_battery(void *data)
{
	power_supply_put(data);
}

static void sm5440_quiesce(void *data)
{
	struct sm5440 *sm = data;

	cancel_delayed_work_sync(&sm->work);
	if (sm->active)
		sm5440_restore_now(sm);
}

static int sm5440_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sm5440 *sm;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA))
		return -EOPNOTSUPP;

	sm = devm_kzalloc_obj(dev, *sm);
	if (!sm)
		return -ENOMEM;
	sm->dev = dev;
	sm->client = client;
	i2c_set_clientdata(client, sm);

	ret = i2c_smbus_read_byte_data(client, SM5440_REG_DEVICEID);
	if (ret < 0)
		return dev_err_probe(dev, ret, "cannot read the device ID\n");
	if ((ret & SM5440_DEVICEID_MASK) != 1)
		return dev_err_probe(dev, -ENODEV, "unknown device ID %#x\n",
				     ret);

	sm->tcpm = devm_power_supply_get_by_reference(dev, "power-supplies");
	if (IS_ERR(sm->tcpm))
		return dev_err_probe(dev, PTR_ERR(sm->tcpm),
				     "cannot get the USB port\n");
	if (!sm->tcpm)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "the USB port is not there yet\n");

	/* The driver that sm5714_battery_set_direct_charge() talks to */
	sm->battery = power_supply_get_by_name("sm5714-battery");
	if (!sm->battery)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "the battery is not there yet\n");
	ret = devm_add_action_or_reset(dev, sm5440_put_battery, sm->battery);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&sm->work, sm5440_work);
	ret = devm_add_action_or_reset(dev, sm5440_quiesce, sm);
	if (ret)
		return ret;
	schedule_delayed_work(&sm->work,
			      msecs_to_jiffies(SM5440_FIRST_START_MS));

	return 0;
}

/*
 * The work talks to the I2C bus, which the suspend stops, and a failed
 * transfer there costs the port its contract. Give the battery back first.
 */
static int sm5440_suspend(struct device *dev)
{
	sm5440_quiesce(dev_get_drvdata(dev));

	return 0;
}

static int sm5440_resume(struct device *dev)
{
	struct sm5440 *sm = dev_get_drvdata(dev);

	schedule_delayed_work(&sm->work, msecs_to_jiffies(SM5440_RETRY_MS));

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sm5440_pm_ops, sm5440_suspend, sm5440_resume);

static void sm5440_shutdown(struct i2c_client *client)
{
	sm5440_quiesce(i2c_get_clientdata(client));
}

static const struct of_device_id sm5440_of_match[] = {
	{ .compatible = "siliconmitus,sm5440" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5440_of_match);

static struct i2c_driver sm5440_driver = {
	.driver = {
		.name = "sm5440-charger",
		.of_match_table = sm5440_of_match,
		.pm = pm_sleep_ptr(&sm5440_pm_ops),
	},
	.probe = sm5440_probe,
	.shutdown = sm5440_shutdown,
};
module_i2c_driver(sm5440_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5440 direct charger");
MODULE_LICENSE("GPL");
