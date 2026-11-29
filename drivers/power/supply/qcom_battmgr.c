// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2019-2020, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022, Linaro Ltd
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */
#include <linux/auxiliary_bus.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/i2c-of-prober.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/reboot.h>
#include <linux/soc/qcom/pdr.h>
#include <linux/soc/qcom/pmic_glink.h>
#include <linux/spinlock.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/thermal.h>
#include <linux/units.h>

#define BATTMGR_CHEMISTRY_LEN	4
#define BATTMGR_STRING_LEN	128

enum qcom_battmgr_variant {
	QCOM_BATTMGR_SC8280XP,
	QCOM_BATTMGR_SM8350,
	QCOM_BATTMGR_SM8550,
	QCOM_BATTMGR_X1E80100,
	OPLUS_BATTMGR_KAANAPALI,
	OPLUS_BATTMGR_SM8550,
	OPLUS_BATTMGR_SM8750,
	ZTE_BATTMGR_KAANAPALI,
};

#define BATTMGR_BAT_STATUS		0x1

#define BATTMGR_REQUEST_NOTIFICATION	0x4

#define BATTMGR_NOTIFICATION		0x7
#define NOTIF_BAT_PROPERTY		0x30
#define NOTIF_USB_PROPERTY		0x32
#define NOTIF_WLS_PROPERTY		0x34
#define NOTIF_BAT_STATUS		0x80
#define NOTIF_BAT_INFO			0x81
#define NOTIF_BAT_CHARGING_STATE	0x83

#define BATTMGR_BAT_INFO		0x9

#define BATTMGR_BAT_DISCHARGE_TIME	0xc

#define BATTMGR_BAT_CHARGE_TIME		0xd

#define BATTMGR_BAT_PROPERTY_GET	0x30
#define BATTMGR_BAT_PROPERTY_SET	0x31
#define BATT_STATUS			0
#define BATT_HEALTH			1
#define BATT_PRESENT			2
#define BATT_CHG_TYPE			3
#define BATT_CAPACITY			4
#define BATT_SOH			5
#define BATT_VOLT_OCV			6
#define BATT_VOLT_NOW			7
#define BATT_VOLT_MAX			8
#define BATT_CURR_NOW			9
#define BATT_CHG_CTRL_LIM		10
#define BATT_CHG_CTRL_LIM_MAX		11
#define BATT_TEMP			12
#define BATT_TECHNOLOGY			13
#define BATT_CHG_COUNTER		14
#define BATT_CYCLE_COUNT		15
#define BATT_CHG_FULL_DESIGN		16
#define BATT_CHG_FULL			17
#define BATT_MODEL_NAME			18
#define BATT_TTF_AVG			19
#define BATT_TTE_AVG			20
#define BATT_RESISTANCE			21
#define BATT_POWER_NOW			22
#define BATT_POWER_AVG			23
#define BATT_CHG_CTRL_EN		24
#define BATT_CHG_CTRL_START_THR		25
#define BATT_CHG_CTRL_END_THR		26
/* The OnePlus SM8750 firmware numbers its own properties from slot 24. */
#define BATT_OPLUS_CHG_EN		24
#define BATT_OPLUS_SET_PDO		25
/*
 * The ZTE (Nubia) firmware's own property 31 disables the charging of the
 * battery while the buck keeps its input and powers the system: 0 disables
 * it and -1 leaves it to the firmware, as the stock battery_charging_enabled
 * does. The stock kernel suspends the input with a 49 mA input limit.
 */
#define BATT_ZTE_CHG_EN			31
#define ZTE_INPUT_SUSPEND_UA		49000

#define BATTMGR_USB_PROPERTY_GET	0x32
#define BATTMGR_USB_PROPERTY_SET	0x33
#define USB_ONLINE			0
#define USB_VOLT_NOW			1
#define USB_VOLT_MAX			2
#define USB_CURR_NOW			3
#define USB_CURR_MAX			4
#define USB_INPUT_CURR_LIMIT		5
#define USB_TYPE			6
#define USB_ADAP_TYPE			7
#define USB_MOISTURE_DET_EN		8
#define USB_MOISTURE_DET_STS		9
#define USB_VBUS_COLLAPSE_STATUS	14

#define BATTMGR_WLS_PROPERTY_GET	0x34
#define BATTMGR_WLS_PROPERTY_SET	0x35
#define WLS_ONLINE			0
#define WLS_VOLT_NOW			1
#define WLS_VOLT_MAX			2
#define WLS_CURR_NOW			3
#define WLS_CURR_MAX			4
#define WLS_TYPE			5
#define WLS_BOOST_EN			6

#define BATTMGR_CHG_CTRL_LIMIT_EN	0x48
#define CHARGE_CTRL_START_THR_MIN	50
#define CHARGE_CTRL_START_THR_MAX	95
#define CHARGE_CTRL_END_THR_MIN		55
#define CHARGE_CTRL_END_THR_MAX		100
#define CHARGE_CTRL_DELTA_SOC		5


#define NOTIF_OPLUS_OTG_ENABLE				0x50
#define NOTIF_OPLUS_OTG_DISABLE				0x51
#define NOTIF_OPLUS_CID_DETECT				0x53
#define NOTIF_OPLUS_TYPEC_STATE_CHANGE			0x55
#define NOTIF_OPLUS_PLUGIN_IRQ				0x57
#define NOTIF_OPLUS_APSD_DONE				0x58
#define NOTIF_OPLUS_UFCS_DISABLE_MOS			0x73
#define NOTIF_OPLUS_PD_SOURCECAP_DONE			0x79
#define NOTIF_OPLUS_POWER_ROLE_STATUS			0x7d

#define BATTMGR_OPLUS_PROPERTY_SET			0x300
#define BATTMGR_OPLUS_PROPERTY_GET			0x301
#define OPLUS_USB_INPUT_CURRENT_LIMIT			5
#define OPLUS_USB_TYPE					7
#define OPLUS_USB_VBUS_COLLAPSE_STATUS			9
#define OPLUS_USB_OTG_AP_ENABLE				12
#define OPLUS_USB_OTG_VBUS_REGULATOR_ENABLE		19
#define OPLUS_USB_OTG_BOOST_CURRENT			59
#define OPLUS_CHG_EN					70
#define OPLUS_SET_PDO					71

/* Kaanapali: the source capabilities of the PD contract, in a fixed buffer. */
#define BATTMGR_OPLUS_READ_BUFFER			0x10004
#define OPLUS_SOURCE_PDOS				7

struct qcom_battmgr_oplus_buffer_request {
	struct pmic_glink_hdr hdr;
	__le32 data_size;
};

/* The size follows the buffer. The PDOs start at its third word. */
struct qcom_battmgr_oplus_buffer_response {
	struct pmic_glink_hdr hdr;
	__le32 data[128];
	__le32 data_size;
};

struct qcom_battmgr_enable_request {
	struct pmic_glink_hdr hdr;
	__le32 battery_id;
	__le32 power_state;
	__le32 low_capacity;
	__le32 high_capacity;
};

struct qcom_battmgr_property_request {
	struct pmic_glink_hdr hdr;
	__le32 battery;
	__le32 property;
	__le32 value;
};

struct qcom_battmgr_update_request {
	struct pmic_glink_hdr hdr;
	__le32 battery_id;
};

struct qcom_battmgr_charge_time_request {
	struct pmic_glink_hdr hdr;
	__le32 battery_id;
	__le32 percent;
	__le32 reserved;
};

struct qcom_battmgr_discharge_time_request {
	struct pmic_glink_hdr hdr;
	__le32 battery_id;
	__le32 rate; /* 0 for current rate */
	__le32 reserved;
};

struct qcom_battmgr_charge_ctrl_request {
	struct pmic_glink_hdr hdr;
	__le32 enable;
	__le32 target_soc;
	__le32 delta_soc;
};

struct qcom_battmgr_message {
	struct pmic_glink_hdr hdr;
	union {
		struct {
			__le32 property;
			__le32 value;
			__le32 result;
		} intval;
		struct {
			__le32 property;
			char model[BATTMGR_STRING_LEN];
		} strval;
		struct {
			/*
			 * 0: mWh
			 * 1: mAh
			 */
			__le32 power_unit;
			__le32 design_capacity;
			__le32 last_full_capacity;
			/*
			 * 0 nonrechargable
			 * 1 rechargable
			 */
			__le32 battery_tech;
			__le32 design_voltage; /* mV */
			__le32 capacity_low;
			__le32 capacity_warning;
			__le32 cycle_count;
			/* thousandth of percent */
			__le32 accuracy;
			__le32 max_sample_time_ms;
			__le32 min_sample_time_ms;
			__le32 max_average_interval_ms;
			__le32 min_average_interval_ms;
			/* granularity between low and warning */
			__le32 capacity_granularity1;
			/* granularity between warning and full */
			__le32 capacity_granularity2;
			/*
			 * 0: no
			 * 1: cold
			 * 2: hot
			 */
			__le32 swappable;
			__le32 capabilities;
			char model_number[BATTMGR_STRING_LEN];
			char serial_number[BATTMGR_STRING_LEN];
			char battery_type[BATTMGR_STRING_LEN];
			char oem_info[BATTMGR_STRING_LEN];
			char battery_chemistry[BATTMGR_CHEMISTRY_LEN];
			char uid[BATTMGR_STRING_LEN];
			__le32 critical_bias;
			u8 day;
			u8 month;
			__le16 year;
			__le32 battery_id;
		} info;
		struct {
			/*
			 * BIT(0) discharging
			 * BIT(1) charging
			 * BIT(2) critical low
			 */
			__le32 battery_state;
			/* mWh or mAh, based on info->power_unit */
			__le32 capacity;
			__le32 rate;
			/* mv */
			__le32 battery_voltage;
			/*
			 * BIT(0) power online
			 * BIT(1) discharging
			 * BIT(2) charging
			 * BIT(3) battery critical
			 */
			__le32 power_state;
			/*
			 * 1: AC
			 * 2: USB
			 * 3: Wireless
			 */
			__le32 charging_source;
			__le32 temperature;
		} status;
		__le32 time;
		__le32 notification;
	};
};

#define BATTMGR_CHARGING_SOURCE_AC	1
#define BATTMGR_CHARGING_SOURCE_USB	2
#define BATTMGR_CHARGING_SOURCE_WIRELESS 3

enum qcom_battmgr_unit {
	QCOM_BATTMGR_UNIT_mWh = 0,
	QCOM_BATTMGR_UNIT_mAh = 1
};

struct qcom_battmgr_info {
	bool valid;

	bool present;
	unsigned int charge_type;
	unsigned int design_capacity;
	unsigned int last_full_capacity;
	unsigned int voltage_max_design;
	unsigned int voltage_max;
	unsigned int capacity_low;
	unsigned int capacity_warning;
	unsigned int cycle_count;
	unsigned int charge_count;
	unsigned int charge_ctrl_start;
	unsigned int charge_ctrl_end;
	char model_number[BATTMGR_STRING_LEN];
	char serial_number[BATTMGR_STRING_LEN];
	char oem_info[BATTMGR_STRING_LEN];
	unsigned char technology;
	unsigned char day;
	unsigned char month;
	unsigned short year;
};

struct qcom_battmgr_status {
	unsigned int status;
	unsigned int health;
	unsigned int capacity;
	unsigned int percent;
	int current_now;
	int power_now;
	unsigned int voltage_now;
	unsigned int voltage_ocv;
	int temperature;
	unsigned int resistance;
	unsigned int soh_percent;

	unsigned int discharge_time;
	unsigned int charge_time;
};

struct qcom_battmgr_ac {
	bool online;
};

struct qcom_battmgr_usb {
	bool online;
	unsigned int voltage_now;
	unsigned int voltage_max;
	unsigned int current_now;
	unsigned int current_max;
	unsigned int current_limit;
	unsigned int usb_type;
};

struct qcom_battmgr_wireless {
	bool online;
	unsigned int voltage_now;
	unsigned int voltage_max;
	unsigned int current_now;
	unsigned int current_max;
};

struct qcom_battmgr_oplus {
	bool otg_state;
	u32 value;
	/* The host's charge voltage limit in mV, 0 for the firmware's own. */
	u32 voltage_mv;
	/* The source PDOs of the last READ_BUFFER reply, 0 past the last. */
	u32 source_pdos[OPLUS_SOURCE_PDOS];
};

/*
 * The host's charge policy, for firmwares that keep none of their own: the
 * charge behaviour and the charge level thresholds. The firmware only
 * enables or disables charging and suspends the input, which each variant
 * does in qcom_battmgr_set_charging() and qcom_battmgr_set_input_limit().
 * @threshold_hold is set once the level reached the end threshold and until
 * it falls below the start one; @charging is what the host last told the
 * firmware; @input_suspended is whether the host suspended the input;
 * @low_release is set while the charge level is below the hold floor, when
 * no hold or forced discharge applies.
 */
struct qcom_battmgr_policy {
	enum power_supply_charge_behaviour behaviour;
	unsigned int start_threshold;
	unsigned int end_threshold;
	bool threshold_hold;
	bool charging;
	bool input_suspended;
	bool low_release;
};

/*
 * Thermal limit on the battery charge current. State 0 is the firmware's
 * own maximum; state N applies the Nth entry of the board's table.
 */
struct qcom_battmgr_charge_limit {
	u32 *levels_ua;
	unsigned int num_levels;
	unsigned long state;
	/* Read from the firmware once its service is up; 0 until then. */
	u32 max_ua;
	/* What the firmware holds; 0 for its default after a (re)start. */
	u32 applied_ua;
	/* A charger driver's own limit, as for a top-up charge; 0 for none. */
	u32 host_ua;
	/* The firmware charges at 0 uA for a held charge. */
	bool held;
};

struct qcom_battmgr {
	struct device *dev;
	struct pmic_glink_client *client;

	enum qcom_battmgr_variant variant;

	struct power_supply *ac_psy;
	struct power_supply *bat_psy;
	struct power_supply *usb_psy;
	struct power_supply *wls_psy;
	/*
	 * The pack fuel gauge measuring the battery, if the board has one:
	 * then it is the battery, @bat_psy, and the firmware's is not shown.
	 */
	struct power_supply *gauge;
	char *gauge_supplicant[1];

	enum qcom_battmgr_unit unit;

	int error;
	struct completion ack;

	/*
	 * @rx_lock protects the outstanding request below, so that a reply
	 * to another request or an unsolicited message cannot complete it.
	 */
	spinlock_t rx_lock;
	bool pending;
	u32 pending_opcode;
	u32 pending_property;

	bool service_up;
	/* Readers wait for the first service up until @service_deadline. */
	struct completion service_ready;
	unsigned long service_deadline;
	bool service_waitable;

	struct qcom_battmgr_info info;
	struct qcom_battmgr_status status;
	struct qcom_battmgr_ac ac;
	struct qcom_battmgr_usb usb;
	struct qcom_battmgr_wireless wireless;
	struct qcom_battmgr_oplus oplus;
	struct qcom_battmgr_policy policy;
	struct qcom_battmgr_charge_limit charge_limit;
	/*
	 * Charging held off while the charger stays connected: the system
	 * runs from the charger and the battery neither charges nor drains.
	 * Applied as a charge current limit of 0.
	 */
	bool charge_inhibited;

	struct work_struct enable_work;
	struct work_struct oplus_otg_work;
	struct work_struct oplus_charging_work;
	struct delayed_work oplus_poll_work;
	struct delayed_work policy_work;

	/* What the last poll of the OnePlus SM8750 or ZTE firmware saw. */
	int poll_status;
	int poll_percent;
	bool poll_online;
	unsigned int poll_usb_type;
	/* Polls in a row that found the battery below its voltage floor. */
	unsigned int vbat_low;
	bool vbat_poweroff;

	/*
	 * @lock is used to prevent concurrent power supply requests to the
	 * firmware, as it then stops responding.
	 */
	struct mutex lock;
};

/*
 * Firmware loaded from the root filesystem brings the service up seconds
 * after the supplies register, and userspace that enumerates them at boot
 * may read their fixed values only once: UPower then keeps a battery
 * without energy and a USB supply without a type. Let a read in that
 * window wait for the service rather than fail. Reads during probe, such
 * as the uevent of the registration, and reads after a firmware crash
 * still fail at once.
 */
#define QCOM_BATTMGR_SERVICE_WAIT	(15 * HZ)

static bool qcom_battmgr_service_wait(struct qcom_battmgr *battmgr)
{
	unsigned long deadline;

	if (READ_ONCE(battmgr->service_up))
		return true;
	/* Pairs with the release in probe, which sets the deadline first. */
	if (!smp_load_acquire(&battmgr->service_waitable))
		return false;
	deadline = battmgr->service_deadline;
	if (time_after_eq(jiffies, deadline))
		return false;

	wait_for_completion_killable_timeout(&battmgr->service_ready, deadline - jiffies);

	return READ_ONCE(battmgr->service_up);
}

static bool qcom_battmgr_property_opcode(u32 opcode)
{
	switch (opcode) {
	case BATTMGR_BAT_PROPERTY_GET:
	case BATTMGR_BAT_PROPERTY_SET:
	case BATTMGR_USB_PROPERTY_GET:
	case BATTMGR_USB_PROPERTY_SET:
	case BATTMGR_WLS_PROPERTY_GET:
	case BATTMGR_WLS_PROPERTY_SET:
	case BATTMGR_OPLUS_PROPERTY_GET:
	case BATTMGR_OPLUS_PROPERTY_SET:
		return true;
	default:
		return false;
	}
}

/* Called with @battmgr->lock held. */
static int qcom_battmgr_request(struct qcom_battmgr *battmgr, void *data, size_t len)
{
	const struct qcom_battmgr_property_request *request = data;
	unsigned long flags;
	unsigned long left;
	u32 opcode = le32_to_cpu(request->hdr.opcode);
	int ret;

	spin_lock_irqsave(&battmgr->rx_lock, flags);
	reinit_completion(&battmgr->ack);
	battmgr->error = 0;
	battmgr->pending_opcode = opcode;
	if (qcom_battmgr_property_opcode(opcode))
		battmgr->pending_property = le32_to_cpu(request->property);
	battmgr->pending = true;
	spin_unlock_irqrestore(&battmgr->rx_lock, flags);

	ret = pmic_glink_send(battmgr->client, data, len);
	if (!ret) {
		left = wait_for_completion_timeout(&battmgr->ack, HZ);
		ret = left ? battmgr->error : -ETIMEDOUT;
	}

	spin_lock_irqsave(&battmgr->rx_lock, flags);
	battmgr->pending = false;
	spin_unlock_irqrestore(&battmgr->rx_lock, flags);

	/* A firmware result code is not an errno. */
	return ret > 0 ? -EREMOTEIO : ret;
}

/*
 * The battery properties that a pack fuel gauge measures, for a firmware
 * that then has no gauge of its own: the gauge answers them, in the units
 * of the firmware's answers.
 */
static const struct {
	u8 property;
	enum power_supply_property psp;
} qcom_battmgr_gauge_props[] = {
	{ BATT_STATUS, POWER_SUPPLY_PROP_STATUS },
	{ BATT_HEALTH, POWER_SUPPLY_PROP_HEALTH },
	{ BATT_PRESENT, POWER_SUPPLY_PROP_PRESENT },
	{ BATT_CAPACITY, POWER_SUPPLY_PROP_CAPACITY },
	{ BATT_VOLT_NOW, POWER_SUPPLY_PROP_VOLTAGE_NOW },
	{ BATT_CURR_NOW, POWER_SUPPLY_PROP_CURRENT_NOW },
	{ BATT_TEMP, POWER_SUPPLY_PROP_TEMP },
	{ BATT_CHG_COUNTER, POWER_SUPPLY_PROP_CHARGE_NOW },
	{ BATT_CYCLE_COUNT, POWER_SUPPLY_PROP_CYCLE_COUNT },
	{ BATT_CHG_FULL_DESIGN, POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN },
	{ BATT_CHG_FULL, POWER_SUPPLY_PROP_CHARGE_FULL },
	{ BATT_TTF_AVG, POWER_SUPPLY_PROP_TIME_TO_FULL_NOW },
	{ BATT_TTE_AVG, POWER_SUPPLY_PROP_TIME_TO_EMPTY_NOW },
};

/* Called with @battmgr->lock held. Returns 1 for a property it does not measure. */
static int qcom_battmgr_gauge_property(struct qcom_battmgr *battmgr, int property)
{
	union power_supply_propval val;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(qcom_battmgr_gauge_props); i++)
		if (qcom_battmgr_gauge_props[i].property == property)
			break;
	if (i == ARRAY_SIZE(qcom_battmgr_gauge_props))
		return 1;

	/* Directly: the charge controls on the gauge read it as well. */
	ret = power_supply_get_property_direct(battmgr->gauge,
					qcom_battmgr_gauge_props[i].psp, &val);
	if (ret)
		return ret;

	switch (property) {
	case BATT_STATUS:
		battmgr->status.status = val.intval;
		break;
	case BATT_HEALTH:
		battmgr->status.health = val.intval;
		break;
	case BATT_PRESENT:
		battmgr->info.present = val.intval;
		break;
	case BATT_CAPACITY:
		battmgr->status.percent = val.intval;
		break;
	case BATT_VOLT_NOW:
		battmgr->status.voltage_now = val.intval;
		break;
	case BATT_CURR_NOW:
		battmgr->status.current_now = val.intval;
		break;
	case BATT_TEMP:
		battmgr->status.temperature = val.intval;
		break;
	case BATT_CHG_COUNTER:
		battmgr->info.charge_count = val.intval;
		break;
	case BATT_CYCLE_COUNT:
		battmgr->info.cycle_count = val.intval;
		break;
	case BATT_CHG_FULL_DESIGN:
		battmgr->info.design_capacity = val.intval;
		break;
	case BATT_CHG_FULL:
		battmgr->info.last_full_capacity = val.intval;
		break;
	case BATT_TTF_AVG:
		battmgr->status.charge_time = val.intval;
		break;
	case BATT_TTE_AVG:
		battmgr->status.discharge_time = val.intval;
		break;
	}

	return 0;
}

static int qcom_battmgr_request_property(struct qcom_battmgr *battmgr, int opcode,
					 int property, u32 value)
{
	struct qcom_battmgr_property_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(opcode),
		.battery = cpu_to_le32(0),
		.property = cpu_to_le32(property),
		.value = cpu_to_le32(value),
	};
	int ret;

	if (battmgr->gauge && opcode == BATTMGR_BAT_PROPERTY_GET) {
		ret = qcom_battmgr_gauge_property(battmgr, property);
		if (ret <= 0)
			return ret;
	}

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_update_status(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_update_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_BAT_STATUS),
		.battery_id = cpu_to_le32(0),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_update_info(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_update_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_BAT_INFO),
		.battery_id = cpu_to_le32(0),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_update_charge_time(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_charge_time_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_BAT_CHARGE_TIME),
		.battery_id = cpu_to_le32(0),
		.percent = cpu_to_le32(100),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_update_discharge_time(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_discharge_time_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_BAT_DISCHARGE_TIME),
		.battery_id = cpu_to_le32(0),
		.rate = cpu_to_le32(0),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static const u8 sm8350_bat_prop_map[] = {
	[POWER_SUPPLY_PROP_STATUS] = BATT_STATUS,
	[POWER_SUPPLY_PROP_HEALTH] = BATT_HEALTH,
	[POWER_SUPPLY_PROP_PRESENT] = BATT_PRESENT,
	[POWER_SUPPLY_PROP_CHARGE_TYPE] = BATT_CHG_TYPE,
	[POWER_SUPPLY_PROP_CAPACITY] = BATT_CAPACITY,
	[POWER_SUPPLY_PROP_VOLTAGE_OCV] = BATT_VOLT_OCV,
	[POWER_SUPPLY_PROP_VOLTAGE_NOW] = BATT_VOLT_NOW,
	[POWER_SUPPLY_PROP_VOLTAGE_MAX] = BATT_VOLT_MAX,
	[POWER_SUPPLY_PROP_CURRENT_NOW] = BATT_CURR_NOW,
	[POWER_SUPPLY_PROP_TEMP] = BATT_TEMP,
	[POWER_SUPPLY_PROP_TECHNOLOGY] = BATT_TECHNOLOGY,
	[POWER_SUPPLY_PROP_CHARGE_COUNTER] =  BATT_CHG_COUNTER,
	[POWER_SUPPLY_PROP_CYCLE_COUNT] = BATT_CYCLE_COUNT,
	[POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN] =  BATT_CHG_FULL_DESIGN,
	[POWER_SUPPLY_PROP_CHARGE_FULL] = BATT_CHG_FULL,
	[POWER_SUPPLY_PROP_MODEL_NAME] = BATT_MODEL_NAME,
	[POWER_SUPPLY_PROP_TIME_TO_FULL_AVG] = BATT_TTF_AVG,
	[POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG] = BATT_TTE_AVG,
	[POWER_SUPPLY_PROP_INTERNAL_RESISTANCE] = BATT_RESISTANCE,
	[POWER_SUPPLY_PROP_STATE_OF_HEALTH] = BATT_SOH,
	[POWER_SUPPLY_PROP_POWER_NOW] = BATT_POWER_NOW,
	[POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD] = BATT_CHG_CTRL_START_THR,
	[POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD] = BATT_CHG_CTRL_END_THR,
};

static int qcom_battmgr_bat_sm8350_update(struct qcom_battmgr *battmgr,
					  enum power_supply_property psp)
{
	unsigned int prop;
	int ret;

	if (psp >= ARRAY_SIZE(sm8350_bat_prop_map))
		return -EINVAL;

	prop = sm8350_bat_prop_map[psp];

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, prop, 0);
	mutex_unlock(&battmgr->lock);

	return ret;
}

#define QCOM_BATTMGR_POLICY_BEHAVIOURS	(BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |		\
				 BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) |	\
				 BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE))

/*
 * A hold that userspace left behind, or whose service died, must not drain
 * the battery: a variant with the hold floor charges whatever the host asked
 * while the level is below it, and honours holds and forced discharges again
 * CHARGE_HOLD_FLOOR_MARGIN points above it.
 */
#define CHARGE_HOLD_FLOOR_MARGIN	5

/*
 * Read only once loaded: a level written at run time, such as 0, could
 * disable the floor that protects against a hold left behind. It can still be
 * chosen at boot, as qcom_battmgr.charge_hold_floor on the command line.
 */
static unsigned int charge_hold_floor = 15;
module_param(charge_hold_floor, uint, 0444);
MODULE_PARM_DESC(charge_hold_floor,
		 "Charge level in percent below which a charge hold or a forced discharge is ignored");

/* Whether the variant ignores the host's holds below the hold floor. */
static bool qcom_battmgr_policy_has_floor(struct qcom_battmgr *battmgr)
{
	return battmgr->variant == ZTE_BATTMGR_KAANAPALI;
}

/*
 * The hold floor of the battery, which a battery without it does not have:
 * this file is there only when the variant ignores holds below it, so that
 * a charging service can tell a battery it may hold from one it may not.
 */
static ssize_t charge_hold_floor_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(charge_hold_floor));
}
static DEVICE_ATTR_RO(charge_hold_floor);

static struct attribute *qcom_battmgr_floor_attrs[] = {
	&dev_attr_charge_hold_floor.attr,
	NULL
};
ATTRIBUTE_GROUPS(qcom_battmgr_floor);

/* Whether the host keeps the charge policy, which the firmware does not. */
static bool qcom_battmgr_policy_host(struct qcom_battmgr *battmgr)
{
	return battmgr->variant == OPLUS_BATTMGR_SM8750 ||
	       battmgr->variant == ZTE_BATTMGR_KAANAPALI;
}

/*
 * Called with @battmgr->lock held. Whether the host holds charging: by the
 * charge behaviour, or by the charge level thresholds in automatic mode.
 * Only the OnePlus SM8750 battery offers either, so the others never hold.
 */
static bool qcom_battmgr_policy_charge_held(struct qcom_battmgr *battmgr)
{
	return !battmgr->policy.low_release &&
	       (battmgr->policy.behaviour != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO ||
		battmgr->policy.threshold_hold);
}

/* Called with @battmgr->lock held. Whether a source is attached now. */
static bool qcom_battmgr_policy_source_online(struct qcom_battmgr *battmgr)
{
	/* A failed read keeps the state read before. */
	qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET, USB_ONLINE, 0);

	return battmgr->usb.online;
}

/*
 * The Kaanapali Oplus firmware describes only its own buck. While the host
 * holds the buck input at zero an external charger owns charging, and the
 * direction of the battery current tells the status. Its power reading is
 * not voltage times current at all, so compute that.
 *
 * The SM8750 Oplus firmware reports Charging whenever its buck has input,
 * also while the load takes more than a weak source gives. The battery
 * then discharges, and the direction of its current says so. While the
 * host holds charging with a source attached, the battery is not charging
 * whatever the firmware says, which is Discharging for disabled charging
 * even with no load on the battery; also while a direct charger has the
 * buck input, until it gives the input back. A forced discharge suspends the
 * input, and the current tells the status as for any suspended input.
 */
static int qcom_battmgr_bat_oplus_update(struct qcom_battmgr *battmgr,
					 enum power_supply_property psp)
{
	struct qcom_battmgr_status *status = &battmgr->status;
	int ret;

	if (psp != POWER_SUPPLY_PROP_STATUS && psp != POWER_SUPPLY_PROP_POWER_NOW)
		return qcom_battmgr_bat_sm8350_update(battmgr, psp);

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_CURR_NOW, 0);
	if (ret)
		goto out_unlock;

	if (psp == POWER_SUPPLY_PROP_POWER_NOW) {
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET,
						    BATT_VOLT_NOW, 0);
		if (!ret)
			status->power_now = div_s64((s64)status->voltage_now *
						    status->current_now, 1000000);
		goto out_unlock;
	}

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_STATUS, 0);
	if (ret)
		goto out_unlock;

	if (qcom_battmgr_policy_charge_held(battmgr) &&
	    battmgr->policy.behaviour != POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE &&
	    (battmgr->policy.input_suspended || qcom_battmgr_policy_source_online(battmgr)))
		status->status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	else if (battmgr->policy.input_suspended)
		status->status = status->current_now > 0 ? POWER_SUPPLY_STATUS_CHARGING :
							   POWER_SUPPLY_STATUS_DISCHARGING;
	else if (battmgr->variant == OPLUS_BATTMGR_SM8750 &&
		 status->status == POWER_SUPPLY_STATUS_CHARGING &&
		 status->current_now < 0)
		status->status = POWER_SUPPLY_STATUS_DISCHARGING;

out_unlock:
	mutex_unlock(&battmgr->lock);
	return ret;
}

/*
 * The ZTE firmware knows nothing of the host's hold: while the host holds
 * charging with a source attached, the battery is not charging whatever the
 * firmware says. A suspended input is told by the direction of the current.
 */
static int qcom_battmgr_bat_zte_update(struct qcom_battmgr *battmgr,
				       enum power_supply_property psp)
{
	struct qcom_battmgr_status *status = &battmgr->status;
	int ret;

	if (psp != POWER_SUPPLY_PROP_STATUS)
		return qcom_battmgr_bat_sm8350_update(battmgr, psp);

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_CURR_NOW, 0);
	if (ret)
		goto out_unlock;

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_STATUS, 0);
	if (ret)
		goto out_unlock;

	if (qcom_battmgr_policy_charge_held(battmgr) &&
	    battmgr->policy.behaviour != POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE &&
	    (battmgr->policy.input_suspended || qcom_battmgr_policy_source_online(battmgr)))
		status->status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	else if (battmgr->policy.input_suspended)
		status->status = status->current_now > 0 ? POWER_SUPPLY_STATUS_CHARGING :
							   POWER_SUPPLY_STATUS_DISCHARGING;

out_unlock:
	mutex_unlock(&battmgr->lock);
	return ret;
}

static int qcom_battmgr_bat_sc8280xp_update(struct qcom_battmgr *battmgr,
					    enum power_supply_property psp)
{
	int ret;

	mutex_lock(&battmgr->lock);

	if (!battmgr->info.valid) {
		ret = qcom_battmgr_update_info(battmgr);
		if (ret < 0)
			goto out_unlock;
		battmgr->info.valid = true;
	}

	ret = qcom_battmgr_update_status(battmgr);
	if (ret < 0)
		goto out_unlock;

	if (psp == POWER_SUPPLY_PROP_TIME_TO_FULL_AVG) {
		ret = qcom_battmgr_update_charge_time(battmgr);
		if (ret < 0) {
			ret = -ENODATA;
			goto out_unlock;
		}
	}

	if (psp == POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG) {
		ret = qcom_battmgr_update_discharge_time(battmgr);
		if (ret < 0) {
			ret = -ENODATA;
			goto out_unlock;
		}
	}

out_unlock:
	mutex_unlock(&battmgr->lock);
	return ret;
}

static int qcom_battmgr_bat_get(struct qcom_battmgr *battmgr,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	enum qcom_battmgr_unit unit = battmgr->unit;
	int ret;

	/* The host's charge policy, which needs no firmware to read. */
	if (qcom_battmgr_policy_host(battmgr)) {
		switch (psp) {
		case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
			val->intval = READ_ONCE(battmgr->policy.behaviour);
			return 0;
		case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
			val->intval = READ_ONCE(battmgr->policy.start_threshold);
			return 0;
		case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
			val->intval = READ_ONCE(battmgr->policy.end_threshold);
			return 0;
		default:
			break;
		}
	}

	if (!qcom_battmgr_service_wait(battmgr))
		return -EAGAIN;

	/* The host's charge hold, which the firmware does not report back. */
	if (psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR) {
		val->intval = READ_ONCE(battmgr->charge_inhibited) ?
			      POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE :
			      POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		return 0;
	}

	/* The host's own limits, which the firmware does not report back. */
	if (psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT ||
	    psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE) {
		mutex_lock(&battmgr->lock);
		if (psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT)
			val->intval = battmgr->charge_limit.applied_ua;
		else
			val->intval = battmgr->oplus.voltage_mv * 1000;
		mutex_unlock(&battmgr->lock);
		return val->intval ? 0 : -ENODATA;
	}

	if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
	    battmgr->variant == QCOM_BATTMGR_X1E80100)
		ret = qcom_battmgr_bat_sc8280xp_update(battmgr, psp);
	else if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI ||
		 battmgr->variant == OPLUS_BATTMGR_SM8750)
		ret = qcom_battmgr_bat_oplus_update(battmgr, psp);
	else if (battmgr->variant == ZTE_BATTMGR_KAANAPALI)
		ret = qcom_battmgr_bat_zte_update(battmgr, psp);
	else
		ret = qcom_battmgr_bat_sm8350_update(battmgr, psp);
	if (ret < 0)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = battmgr->status.status;
		/* The firmware still counts a held charge as charging. */
		if (READ_ONCE(battmgr->charge_inhibited) &&
		    val->intval == POWER_SUPPLY_STATUS_CHARGING)
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = battmgr->info.charge_type;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = battmgr->status.health;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = battmgr->info.present;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = battmgr->info.technology;
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		val->intval = battmgr->info.cycle_count;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = battmgr->info.voltage_max_design;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = battmgr->info.voltage_max;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = battmgr->status.voltage_now;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		val->intval = battmgr->status.voltage_ocv;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = battmgr->status.current_now;
		break;
	case POWER_SUPPLY_PROP_POWER_NOW:
		val->intval = battmgr->status.power_now;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		if (unit != QCOM_BATTMGR_UNIT_mAh)
			return -ENODATA;
		val->intval = battmgr->info.design_capacity;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		if (unit != QCOM_BATTMGR_UNIT_mAh)
			return -ENODATA;
		val->intval = battmgr->info.last_full_capacity;
		break;
	case POWER_SUPPLY_PROP_CHARGE_EMPTY:
		if (unit != QCOM_BATTMGR_UNIT_mAh)
			return -ENODATA;
		val->intval = battmgr->info.capacity_low;
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		if (unit != QCOM_BATTMGR_UNIT_mAh)
			return -ENODATA;
		val->intval = battmgr->status.capacity;
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		val->intval = battmgr->info.charge_count;
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
		if (unit != QCOM_BATTMGR_UNIT_mWh)
			return -ENODATA;
		val->intval = battmgr->info.design_capacity;
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL:
		if (unit != QCOM_BATTMGR_UNIT_mWh)
			return -ENODATA;
		val->intval = battmgr->info.last_full_capacity;
		break;
	case POWER_SUPPLY_PROP_ENERGY_EMPTY:
		if (unit != QCOM_BATTMGR_UNIT_mWh)
			return -ENODATA;
		val->intval = battmgr->info.capacity_low;
		break;
	case POWER_SUPPLY_PROP_ENERGY_NOW:
		if (unit != QCOM_BATTMGR_UNIT_mWh)
			return -ENODATA;
		val->intval = battmgr->status.capacity;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		if (battmgr->status.percent == (unsigned int)-1)
			return -ENODATA;
		val->intval = battmgr->status.percent;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		/* The firmware answers near absolute zero until it has measured */
		if (battmgr->status.temperature < -2000)
			return -ENODATA;
		val->intval = battmgr->status.temperature;
		break;
	case POWER_SUPPLY_PROP_INTERNAL_RESISTANCE:
		val->intval = battmgr->status.resistance;
		break;
	case POWER_SUPPLY_PROP_STATE_OF_HEALTH:
		val->intval = battmgr->status.soh_percent;
		break;
	case POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG:
		val->intval = battmgr->status.discharge_time;
		break;
	case POWER_SUPPLY_PROP_TIME_TO_FULL_AVG:
		val->intval = battmgr->status.charge_time;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = battmgr->info.charge_ctrl_start;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = battmgr->info.charge_ctrl_end;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_YEAR:
		val->intval = battmgr->info.year;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_MONTH:
		val->intval = battmgr->info.month;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_DAY:
		val->intval = battmgr->info.day;
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = battmgr->info.model_number;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = battmgr->info.oem_info;
		break;
	case POWER_SUPPLY_PROP_SERIAL_NUMBER:
		val->strval = battmgr->info.serial_number;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int qcom_battmgr_bat_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	return qcom_battmgr_bat_get(power_supply_get_drvdata(psy), psp, val);
}

static int qcom_battmgr_set_charge_control(struct qcom_battmgr *battmgr,
					   u32 target_soc, u32 delta_soc)
{
	struct qcom_battmgr_charge_ctrl_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_CHG_CTRL_LIMIT_EN),
		.enable = cpu_to_le32(1),
		.target_soc = cpu_to_le32(target_soc),
		.delta_soc = cpu_to_le32(delta_soc),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_set_charge_start_threshold(struct qcom_battmgr *battmgr, int start_soc)
{
	u32 target_soc, delta_soc;
	int ret;

	start_soc = clamp(start_soc, CHARGE_CTRL_START_THR_MIN, CHARGE_CTRL_START_THR_MAX);

	/*
	 * If the new start threshold is larger than the old end threshold,
	 * move the end threshold one step (DELTA_SOC) after the new start
	 * threshold.
	 */
	if (start_soc > battmgr->info.charge_ctrl_end) {
		target_soc = start_soc + CHARGE_CTRL_DELTA_SOC;
		target_soc = min_t(u32, target_soc, CHARGE_CTRL_END_THR_MAX);
		delta_soc = target_soc - start_soc;
		delta_soc = min_t(u32, delta_soc, CHARGE_CTRL_DELTA_SOC);
	} else {
		target_soc =  battmgr->info.charge_ctrl_end;
		delta_soc = battmgr->info.charge_ctrl_end - start_soc;
	}

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_set_charge_control(battmgr, target_soc, delta_soc);
	mutex_unlock(&battmgr->lock);
	if (!ret) {
		battmgr->info.charge_ctrl_start = start_soc;
		battmgr->info.charge_ctrl_end = target_soc;
	}

	return 0;
}

static int qcom_battmgr_set_charge_end_threshold(struct qcom_battmgr *battmgr, int end_soc)
{
	u32 delta_soc = CHARGE_CTRL_DELTA_SOC;
	int ret;

	end_soc = clamp(end_soc, CHARGE_CTRL_END_THR_MIN, CHARGE_CTRL_END_THR_MAX);

	if (battmgr->info.charge_ctrl_start && end_soc > battmgr->info.charge_ctrl_start)
		delta_soc = end_soc - battmgr->info.charge_ctrl_start;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_set_charge_control(battmgr, end_soc, delta_soc);
	mutex_unlock(&battmgr->lock);
	if (!ret) {
		battmgr->info.charge_ctrl_start = end_soc - delta_soc;
		battmgr->info.charge_ctrl_end = end_soc;
	}

	return 0;
}

static int qcom_battmgr_charge_control_thresholds_init(struct qcom_battmgr *battmgr)
{
	int ret;
	u8 en, end_soc, start_soc, delta_soc;

	ret = nvmem_cell_read_u8(battmgr->dev->parent, "charge_limit_en", &en);
	if (!ret && en != 0) {
		ret = nvmem_cell_read_u8(battmgr->dev->parent, "charge_limit_end", &end_soc);
		if (ret < 0)
			return ret;

		ret = nvmem_cell_read_u8(battmgr->dev->parent, "charge_limit_delta", &delta_soc);
		if (ret < 0)
			return ret;

		if (delta_soc >= end_soc)
			return -EINVAL;

		start_soc = end_soc - delta_soc;
		end_soc = clamp(end_soc, CHARGE_CTRL_END_THR_MIN, CHARGE_CTRL_END_THR_MAX);
		start_soc = clamp(start_soc, CHARGE_CTRL_START_THR_MIN, CHARGE_CTRL_START_THR_MAX);

		battmgr->info.charge_ctrl_start = start_soc;
		battmgr->info.charge_ctrl_end = end_soc;
	}

	return 0;
}

static int qcom_battmgr_apply_charge_limit(struct qcom_battmgr *battmgr);

static int qcom_battmgr_set_charge_behaviour(struct qcom_battmgr *battmgr, int behaviour)
{
	bool inhibited, was;
	int ret;

	switch (behaviour) {
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
		inhibited = false;
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		inhibited = true;
		break;
	default:
		return -EINVAL;
	}

	mutex_lock(&battmgr->lock);
	was = battmgr->charge_inhibited;
	WRITE_ONCE(battmgr->charge_inhibited, inhibited);
	ret = qcom_battmgr_apply_charge_limit(battmgr);
	if (ret)
		WRITE_ONCE(battmgr->charge_inhibited, was);
	mutex_unlock(&battmgr->lock);

	if (!ret)
		power_supply_changed(battmgr->bat_psy);

	return ret;
}

static int qcom_battmgr_bat_is_writeable(struct power_supply *psy,
					 enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return 1;
	default:
		return 0;
	}

	return 0;
}

static int qcom_battmgr_bat_set_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 const union power_supply_propval *pval)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);

	if (!qcom_battmgr_service_wait(battmgr))
		return -EAGAIN;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		return qcom_battmgr_set_charge_start_threshold(battmgr, pval->intval);
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		return qcom_battmgr_set_charge_end_threshold(battmgr, pval->intval);
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return qcom_battmgr_set_charge_behaviour(battmgr, pval->intval);
	default:
		return -EINVAL;
	}

	return 0;
}

static const enum power_supply_property sc8280xp_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_EMPTY,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
	POWER_SUPPLY_PROP_ENERGY_FULL,
	POWER_SUPPLY_PROP_ENERGY_EMPTY,
	POWER_SUPPLY_PROP_ENERGY_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_MANUFACTURE_YEAR,
	POWER_SUPPLY_PROP_MANUFACTURE_MONTH,
	POWER_SUPPLY_PROP_MANUFACTURE_DAY,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_SERIAL_NUMBER,
};

static const struct power_supply_desc sc8280xp_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sc8280xp_bat_props,
	.num_properties = ARRAY_SIZE(sc8280xp_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
};

static const enum power_supply_property x1e80100_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_EMPTY,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
	POWER_SUPPLY_PROP_ENERGY_FULL,
	POWER_SUPPLY_PROP_ENERGY_EMPTY,
	POWER_SUPPLY_PROP_ENERGY_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_MANUFACTURE_YEAR,
	POWER_SUPPLY_PROP_MANUFACTURE_MONTH,
	POWER_SUPPLY_PROP_MANUFACTURE_DAY,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_SERIAL_NUMBER,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc x1e80100_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = x1e80100_bat_props,
	.num_properties = ARRAY_SIZE(x1e80100_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
	.set_property = qcom_battmgr_bat_set_property,
	.property_is_writeable = qcom_battmgr_bat_is_writeable,
};

static const enum power_supply_property sm8350_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_POWER_NOW,
};

static const struct power_supply_desc sm8350_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sm8350_bat_props,
	.num_properties = ARRAY_SIZE(sm8350_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
};

static const enum power_supply_property sm8550_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc sm8550_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sm8550_bat_props,
	.num_properties = ARRAY_SIZE(sm8550_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
	.set_property = qcom_battmgr_bat_set_property,
	.property_is_writeable = qcom_battmgr_bat_is_writeable,
};

/*
 * Qualcomm's own firmware also holds the charge at a charge current of 0, so
 * it offers the charge behaviour.
 */
static const enum power_supply_property qcom_sm8550_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
};

static const struct power_supply_desc qcom_sm8550_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = qcom_sm8550_bat_props,
	.num_properties = ARRAY_SIZE(qcom_sm8550_bat_props),
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
	.get_property = qcom_battmgr_bat_get_property,
	.set_property = qcom_battmgr_bat_set_property,
	.property_is_writeable = qcom_battmgr_bat_is_writeable,
};

/*
 * The OnePlus SM8750 firmware puts its own properties where the charge
 * control thresholds are (battery properties 25 and 26 set the PD voltage
 * and QC), and keeps no charge policy of its own: the host keeps the charge
 * behaviour and thresholds and only enables or disables charging.
 */
static const enum power_supply_property oplus_sm8750_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static int qcom_battmgr_apply_charge_limit(struct qcom_battmgr *battmgr);
static int qcom_battmgr_set_input_limit(struct qcom_battmgr *battmgr, u32 limit_ua);
static int qcom_battmgr_set_charging(struct qcom_battmgr *battmgr);
static bool qcom_battmgr_oplus_host_charging(struct qcom_battmgr *battmgr);

static int qcom_battmgr_bat_oplus_is_writeable(struct power_supply *psy,
					       enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		return 1;
	default:
		return 0;
	}
}

/*
 * Called with @battmgr->lock held. Follow the charge level with the hold
 * floor. A failed read keeps the state read before.
 */
static void qcom_battmgr_policy_update_floor(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_policy *policy = &battmgr->policy;
	unsigned int floor = READ_ONCE(charge_hold_floor);
	unsigned int percent;
	bool low;

	if (!qcom_battmgr_policy_has_floor(battmgr))
		return;

	if (qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_CAPACITY, 0))
		return;
	percent = battmgr->status.percent;
	if (percent == (unsigned int)-1)
		return;

	if (percent < floor)
		low = true;
	else if (percent >= floor + CHARGE_HOLD_FLOOR_MARGIN)
		low = false;
	else
		low = policy->low_release;

	if (low == policy->low_release)
		return;

	policy->low_release = low;
	if (low)
		dev_warn(battmgr->dev, "battery at %u%%, below %u%%: charge holds are ignored\n",
			 percent, floor);
	else
		dev_info(battmgr->dev, "battery at %u%%: charge holds apply again\n", percent);
}

/*
 * Called with @battmgr->lock held. Follow the charge level with the
 * threshold hold: set at the end threshold, cleared below the start one.
 * A start threshold of 0, or at or above the end one, resumes charging
 * CHARGE_CTRL_DELTA_SOC below the end threshold. An end threshold of 100
 * leaves the end of charge to the firmware.
 */
static int qcom_battmgr_policy_update_hold(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_policy *policy = &battmgr->policy;
	unsigned int percent, resume;
	int ret;

	qcom_battmgr_policy_update_floor(battmgr);

	if (policy->end_threshold >= 100) {
		policy->threshold_hold = false;
		return 0;
	}

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_CAPACITY, 0);
	if (ret)
		return ret;
	percent = battmgr->status.percent;
	if (percent == (unsigned int)-1)
		return -ENODATA;

	if (policy->start_threshold && policy->start_threshold < policy->end_threshold)
		resume = policy->start_threshold;
	else
		resume = policy->end_threshold - min(policy->end_threshold, CHARGE_CTRL_DELTA_SOC);

	if (percent >= policy->end_threshold)
		policy->threshold_hold = true;
	else if (percent < resume)
		policy->threshold_hold = false;

	return 0;
}

/*
 * Called with @battmgr->lock held. Tell the firmware whether to charge
 * when the host's decision changed. Returns whether it did.
 */
static bool qcom_battmgr_policy_follow_policy(struct qcom_battmgr *battmgr)
{
	bool charging;

	qcom_battmgr_policy_update_hold(battmgr);
	charging = !qcom_battmgr_policy_charge_held(battmgr);
	if (charging == battmgr->policy.charging)
		return false;

	return !qcom_battmgr_set_charging(battmgr);
}

/*
 * Inhibiting the charge disables only the charging of the battery: the buck
 * keeps its input and its limit and powers the system, as the stock kernel
 * holds a charge (oplus_chg_plc.c, the buck mode: charging disabled, input
 * kept). Forcing a discharge suspends the input as well. A direct charger
 * finds the charge held through the battery status and stops.
 */
static int qcom_battmgr_policy_set_behaviour(struct qcom_battmgr *battmgr, int behaviour)
{
	struct qcom_battmgr_policy *policy = &battmgr->policy;
	enum power_supply_charge_behaviour old;
	bool resume = false;
	int ret = 0;

	if (behaviour < 0 || behaviour >= BITS_PER_TYPE(u8) ||
	    !(QCOM_BATTMGR_POLICY_BEHAVIOURS & BIT(behaviour)))
		return -EINVAL;

	mutex_lock(&battmgr->lock);
	old = policy->behaviour;
	policy->behaviour = behaviour;
	qcom_battmgr_policy_update_floor(battmgr);
	if (behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE &&
	    old != POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE) {
		ret = qcom_battmgr_set_input_limit(battmgr, 0);
		if (!ret)
			policy->input_suspended = true;
	} else if (old == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE &&
		   behaviour != POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE) {
		/*
		 * A limit alone keeps a suspended input suspended: lift the
		 * vote first, as the stock kernel resumes it; the charging
		 * worker then ramps the input.
		 */
		ret = qcom_battmgr_set_input_limit(battmgr, U32_MAX);
		if (!ret) {
			policy->input_suspended = false;
			resume = true;
		}
	}
	if (!ret)
		ret = qcom_battmgr_set_charging(battmgr);
	if (ret && !resume)
		policy->behaviour = old;
	mutex_unlock(&battmgr->lock);

	if (resume && qcom_battmgr_oplus_host_charging(battmgr))
		schedule_work(&battmgr->oplus_charging_work);
	power_supply_changed(battmgr->bat_psy);

	return ret;
}

static int qcom_battmgr_policy_set_threshold(struct qcom_battmgr *battmgr,
					    enum power_supply_property psp, int value)
{
	struct qcom_battmgr_policy *policy = &battmgr->policy;

	if (value < 0 || value > 100)
		return -EINVAL;
	if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD && !value)
		return -EINVAL;

	mutex_lock(&battmgr->lock);
	if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD)
		WRITE_ONCE(policy->start_threshold, value);
	else
		WRITE_ONCE(policy->end_threshold, value);
	qcom_battmgr_policy_follow_policy(battmgr);
	mutex_unlock(&battmgr->lock);

	power_supply_changed(battmgr->bat_psy);

	return 0;
}

/*
 * A charger driver's own charge current and voltage limits, as the stock
 * HAL sets them for a firmware without SOCCP: the current through the
 * charge control limit, in uA, and the voltage through the maximum battery
 * voltage, in mV. A current of 0 or less lifts the driver's limit.
 */
static int qcom_battmgr_bat_oplus_set(struct qcom_battmgr *battmgr,
				      enum power_supply_property psp,
				      const union power_supply_propval *pval)
{
	int ret;

	if (!qcom_battmgr_service_wait(battmgr))
		return -EAGAIN;

	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		mutex_lock(&battmgr->lock);
		battmgr->charge_limit.host_ua = max(pval->intval, 0);
		ret = qcom_battmgr_apply_charge_limit(battmgr);
		mutex_unlock(&battmgr->lock);
		return ret;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		if (pval->intval < 3500000 || pval->intval > 4700000)
			return -EINVAL;
		mutex_lock(&battmgr->lock);
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_SET,
						    BATT_VOLT_MAX, pval->intval / 1000);
		if (!ret)
			battmgr->oplus.voltage_mv = pval->intval / 1000;
		mutex_unlock(&battmgr->lock);
		return ret;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return qcom_battmgr_policy_set_behaviour(battmgr, pval->intval);
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		return qcom_battmgr_policy_set_threshold(battmgr, psp, pval->intval);
	default:
		return -EINVAL;
	}
}

static int qcom_battmgr_bat_oplus_set_property(struct power_supply *psy,
					       enum power_supply_property psp,
					       const union power_supply_propval *pval)
{
	return qcom_battmgr_bat_oplus_set(power_supply_get_drvdata(psy), psp, pval);
}

static const struct power_supply_desc oplus_sm8750_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = oplus_sm8750_bat_props,
	.num_properties = ARRAY_SIZE(oplus_sm8750_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
	.set_property = qcom_battmgr_bat_oplus_set_property,
	.property_is_writeable = qcom_battmgr_bat_oplus_is_writeable,
	.charge_behaviours = QCOM_BATTMGR_POLICY_BEHAVIOURS,
};

static const enum power_supply_property zte_kaanapali_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static int qcom_battmgr_bat_zte_is_writeable(struct power_supply *psy,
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

static int qcom_battmgr_bat_zte_set_property(struct power_supply *psy,
					     enum power_supply_property psp,
					     const union power_supply_propval *pval)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);

	if (!qcom_battmgr_service_wait(battmgr))
		return -EAGAIN;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return qcom_battmgr_policy_set_behaviour(battmgr, pval->intval);
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		return qcom_battmgr_policy_set_threshold(battmgr, psp, pval->intval);
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc zte_kaanapali_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = zte_kaanapali_bat_props,
	.num_properties = ARRAY_SIZE(zte_kaanapali_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
	.set_property = qcom_battmgr_bat_zte_set_property,
	.property_is_writeable = qcom_battmgr_bat_zte_is_writeable,
	.charge_behaviours = QCOM_BATTMGR_POLICY_BEHAVIOURS,
};

/*
 * With a pack gauge the gauge's power supply is the battery, and the
 * firmware's own battery, which only forwards the gauge's measurements, is
 * not registered: the charger's state and controls go onto the gauge's
 * battery, as other charge controls go onto a battery they do not measure.
 */
static const enum power_supply_property oplus_sm8750_gauge_ext_props[] = {
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static int qcom_battmgr_gauge_ext_get(struct power_supply *psy,
				      const struct power_supply_ext *ext, void *data,
				      enum power_supply_property psp,
				      union power_supply_propval *val)
{
	return qcom_battmgr_bat_get(data, psp, val);
}

static int qcom_battmgr_gauge_ext_set(struct power_supply *psy,
				      const struct power_supply_ext *ext, void *data,
				      enum power_supply_property psp,
				      const union power_supply_propval *val)
{
	return qcom_battmgr_bat_oplus_set(data, psp, val);
}

static int qcom_battmgr_gauge_ext_is_writeable(struct power_supply *psy,
					       const struct power_supply_ext *ext,
					       void *data,
					       enum power_supply_property psp)
{
	return qcom_battmgr_bat_oplus_is_writeable(psy, psp);
}

static const struct power_supply_ext oplus_sm8750_gauge_ext = {
	.name = "qcom-battmgr",
	.charge_behaviours = QCOM_BATTMGR_POLICY_BEHAVIOURS,
	.properties = oplus_sm8750_gauge_ext_props,
	.num_properties = ARRAY_SIZE(oplus_sm8750_gauge_ext_props),
	.get_property = qcom_battmgr_gauge_ext_get,
	.set_property = qcom_battmgr_gauge_ext_set,
	.property_is_writeable = qcom_battmgr_gauge_ext_is_writeable,
};

static int qcom_battmgr_ac_get_property(struct power_supply *psy,
					enum power_supply_property psp,
					union power_supply_propval *val)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	int ret;

	if (!qcom_battmgr_service_wait(battmgr))
		return -EAGAIN;

	ret = qcom_battmgr_bat_sc8280xp_update(battmgr, psp);
	if (ret)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = battmgr->ac.online;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const enum power_supply_property sc8280xp_ac_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc sc8280xp_ac_psy_desc = {
	.name = "qcom-battmgr-ac",
	.type = POWER_SUPPLY_TYPE_MAINS,
	.properties = sc8280xp_ac_props,
	.num_properties = ARRAY_SIZE(sc8280xp_ac_props),
	.get_property = qcom_battmgr_ac_get_property,
};

static enum power_supply_usb_type qcom_battmgr_oplus_usb_type(u32 type)
{
	/* Oplus firmware uses the USB type numbers of its Android kernel. */
	if (type <= POWER_SUPPLY_USB_TYPE_PD_PPS)
		return type;
	switch (type) {
	case 9:
		return POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID;
	case 17: /* PD SDP */
		return POWER_SUPPLY_USB_TYPE_PD;
	case 0x80: /* HVDCP */
	case 0x81: /* HVDCP 3 */
	case 0x82: /* HVDCP 3.5 */
		return POWER_SUPPLY_USB_TYPE_DCP;
	default:
		return POWER_SUPPLY_USB_TYPE_UNKNOWN;
	}
}

/* Called with @battmgr->lock held. */
static int qcom_battmgr_oplus_get(struct qcom_battmgr *battmgr, int property, u32 *value)
{
	int ret;

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_GET, property, 0);
	if (!ret)
		*value = battmgr->oplus.value;

	return ret;
}

/*
 * The Kaanapali and SM8750 Oplus firmwares charge only as the host tells
 * them to: the host enables charging and sets the input limit. Kaanapali
 * takes these through the Oplus properties; SM8750, which runs the charger
 * on the ADSP rather than the SOCCP, through the battery and USB ones, as
 * the stock HAL does for a firmware without SOCCP.
 */
static bool qcom_battmgr_oplus_host_charging(struct qcom_battmgr *battmgr)
{
	return battmgr->variant == OPLUS_BATTMGR_KAANAPALI ||
	       battmgr->variant == OPLUS_BATTMGR_SM8750;
}

/* Called with @battmgr->lock held. Enable charging unless the host holds it. */
static int qcom_battmgr_set_charging(struct qcom_battmgr *battmgr)
{
	bool charging = !qcom_battmgr_policy_charge_held(battmgr);
	int ret;

	if (battmgr->variant == ZTE_BATTMGR_KAANAPALI)
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_SET,
						    BATT_ZTE_CHG_EN, charging ? U32_MAX : 0);
	else if (battmgr->variant == OPLUS_BATTMGR_SM8750)
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_SET,
						    BATT_OPLUS_CHG_EN, charging);
	else
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_SET,
						    OPLUS_CHG_EN, charging);
	if (!ret)
		battmgr->policy.charging = charging;

	return ret;
}

/*
 * Called with @battmgr->lock held. 0 suspends the input and U32_MAX lifts the
 * vote; other limits leave a suspended input suspended.
 */
static int qcom_battmgr_set_input_limit(struct qcom_battmgr *battmgr, u32 limit_ua)
{
	/* The ZTE firmware suspends the input at 49 mA, as the stock kernel does. */
	if (battmgr->variant == ZTE_BATTMGR_KAANAPALI)
		return qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_SET,
						     USB_INPUT_CURR_LIMIT,
						     limit_ua ? limit_ua : ZTE_INPUT_SUSPEND_UA);

	if (battmgr->variant == OPLUS_BATTMGR_SM8750)
		return qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_SET,
						     USB_INPUT_CURR_LIMIT, limit_ua);

	return qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_SET,
					     OPLUS_USB_INPUT_CURRENT_LIMIT, limit_ua);
}

/* Called with @battmgr->lock held. */
static int qcom_battmgr_oplus_set_pdo(struct qcom_battmgr *battmgr, u32 mv)
{
	if (battmgr->variant == OPLUS_BATTMGR_SM8750)
		return qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_SET,
						     BATT_OPLUS_SET_PDO, mv);

	return qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_SET,
					     OPLUS_SET_PDO, mv);
}

/* Called with @battmgr->lock held. The firmware's own charger type number. */
static int qcom_battmgr_oplus_charger_type(struct qcom_battmgr *battmgr, u32 *type)
{
	int ret;

	if (battmgr->variant != OPLUS_BATTMGR_SM8750)
		return qcom_battmgr_oplus_get(battmgr, OPLUS_USB_TYPE, type);

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET, USB_ADAP_TYPE, 0);
	if (!ret)
		*type = battmgr->oplus.value;

	return ret;
}

/* Called with @battmgr->lock held. */
static int qcom_battmgr_oplus_vbus_collapsed(struct qcom_battmgr *battmgr, u32 *collapsed)
{
	int ret;

	if (battmgr->variant != OPLUS_BATTMGR_SM8750)
		return qcom_battmgr_oplus_get(battmgr, OPLUS_USB_VBUS_COLLAPSE_STATUS, collapsed);

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
					    USB_VBUS_COLLAPSE_STATUS, 0);
	if (!ret)
		*collapsed = battmgr->oplus.value;

	return ret;
}

static const u8 sm8350_usb_prop_map[] = {
	[POWER_SUPPLY_PROP_ONLINE] = USB_ONLINE,
	[POWER_SUPPLY_PROP_VOLTAGE_NOW] = USB_VOLT_NOW,
	[POWER_SUPPLY_PROP_VOLTAGE_MAX] = USB_VOLT_MAX,
	[POWER_SUPPLY_PROP_CURRENT_NOW] = USB_CURR_NOW,
	[POWER_SUPPLY_PROP_CURRENT_MAX] = USB_CURR_MAX,
	[POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT] = USB_INPUT_CURR_LIMIT,
	[POWER_SUPPLY_PROP_USB_TYPE] = USB_TYPE,
};

static int qcom_battmgr_usb_sm8350_update(struct qcom_battmgr *battmgr,
					  enum power_supply_property psp)
{
	unsigned int prop;
	int ret;

	if (psp >= ARRAY_SIZE(sm8350_usb_prop_map))
		return -EINVAL;

	prop = sm8350_usb_prop_map[psp];
	/* Oplus firmware reports the actual cable classification separately. */
	if ((battmgr->variant == OPLUS_BATTMGR_SM8550 ||
	     battmgr->variant == OPLUS_BATTMGR_SM8750) &&
	    psp == POWER_SUPPLY_PROP_USB_TYPE)
		prop = USB_ADAP_TYPE;

	mutex_lock(&battmgr->lock);
	if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI &&
	    psp == POWER_SUPPLY_PROP_USB_TYPE) {
		u32 type;

		ret = qcom_battmgr_oplus_get(battmgr, OPLUS_USB_TYPE, &type);
		if (!ret)
			battmgr->usb.usb_type = qcom_battmgr_oplus_usb_type(type);
	} else {
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET, prop, 0);
	}
	mutex_unlock(&battmgr->lock);

	return ret;
}

static int qcom_battmgr_usb_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	int ret;

	if (!qcom_battmgr_service_wait(battmgr))
		return -EAGAIN;

	/* Only with a pack gauge, which measures the battery's status. */
	if (psp == POWER_SUPPLY_PROP_STATUS) {
		ret = qcom_battmgr_bat_oplus_update(battmgr, psp);
		if (!ret)
			val->intval = battmgr->status.status;
		return ret;
	}

	if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
	    battmgr->variant == QCOM_BATTMGR_X1E80100)
		ret = qcom_battmgr_bat_sc8280xp_update(battmgr, psp);
	else
		ret = qcom_battmgr_usb_sm8350_update(battmgr, psp);
	if (ret)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = battmgr->usb.online;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = battmgr->usb.voltage_now;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = battmgr->usb.voltage_max;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = battmgr->usb.current_now;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = battmgr->usb.current_max;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = battmgr->usb.current_limit;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = battmgr->usb.usb_type;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int qcom_battmgr_usb_is_writeable(struct power_supply *psy,
					 enum power_supply_property psp)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);

	return (battmgr->variant == QCOM_BATTMGR_SM8550 ||
		battmgr->variant == OPLUS_BATTMGR_SM8550 ||
		battmgr->variant == OPLUS_BATTMGR_SM8750 ||
		battmgr->variant == OPLUS_BATTMGR_KAANAPALI ||
		battmgr->variant == ZTE_BATTMGR_KAANAPALI) &&
	       psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT;
}

/*
 * The charger firmware applies a host input limit only to SDP, CDP and PD
 * sources; it starts an SDP at 100 mA until the gadget is configured.
 * Zero suspends the buck input and -1 restores its automatic limit for
 * any source, including DCP when an external direct charger owns charging.
 *
 * The Kaanapali Oplus firmware takes the host's vote through its own
 * property, for every charger type. Zero suspends the buck input there
 * too. The firmware has no automatic limit of its own, so the driver keeps
 * one: -1 resumes the input and ramps it back to the limit of the attached
 * charger type. A positive limit holds until the next plug event.
 */
static int qcom_battmgr_usb_set_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 const union power_supply_propval *pval)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	u32 limit = pval->intval < 0 ? UINT_MAX : pval->intval;
	int ret;

	if (!qcom_battmgr_service_wait(battmgr))
		return -EAGAIN;

	if (!qcom_battmgr_usb_is_writeable(psy, psp))
		return -EINVAL;

	if (qcom_battmgr_oplus_host_charging(battmgr)) {
		mutex_lock(&battmgr->lock);
		/* A forced discharge keeps the input suspended until it ends. */
		if (battmgr->policy.behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE) {
			mutex_unlock(&battmgr->lock);
			return 0;
		}
		ret = 0;
		/* A limit alone keeps a suspended input suspended. */
		if (battmgr->policy.input_suspended && limit && limit != U32_MAX)
			ret = qcom_battmgr_set_input_limit(battmgr, U32_MAX);
		if (!ret)
			ret = qcom_battmgr_set_input_limit(battmgr, limit);
		if (!ret)
			battmgr->policy.input_suspended = !limit;
		mutex_unlock(&battmgr->lock);

		if (!ret && pval->intval < 0)
			schedule_work(&battmgr->oplus_charging_work);

		return ret;
	}

	if (pval->intval > 0) {
		ret = qcom_battmgr_usb_sm8350_update(battmgr, POWER_SUPPLY_PROP_USB_TYPE);
		if (ret)
			return ret;

		switch (battmgr->usb.usb_type) {
		case POWER_SUPPLY_USB_TYPE_SDP:
		case POWER_SUPPLY_USB_TYPE_CDP:
		case POWER_SUPPLY_USB_TYPE_PD:
			break;
		default:
			return -EINVAL;
		}
	}

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_SET,
					    USB_INPUT_CURR_LIMIT, limit);
	mutex_unlock(&battmgr->lock);

	return ret;
}

static const enum power_supply_property sc8280xp_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc sc8280xp_usb_psy_desc = {
	.name = "qcom-battmgr-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sc8280xp_usb_props,
	.num_properties = ARRAY_SIZE(sc8280xp_usb_props),
	.get_property = qcom_battmgr_usb_get_property,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_ACA)     |
		     BIT(POWER_SUPPLY_USB_TYPE_C)       |
		     BIT(POWER_SUPPLY_USB_TYPE_PD)      |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_DRP)  |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS)  |
		     BIT(POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID),
};

static const enum power_supply_property sm8350_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_USB_TYPE,
};

/*
 * With a pack gauge the battery reports what the gauge measures. The
 * charger reports whether it charges, Not charging while the host holds the
 * charge, as the firmware's battery would have.
 */
static const enum power_supply_property oplus_sm8750_gauge_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static const struct power_supply_desc sm8350_usb_psy_desc = {
	.name = "qcom-battmgr-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sm8350_usb_props,
	.num_properties = ARRAY_SIZE(sm8350_usb_props),
	.get_property = qcom_battmgr_usb_get_property,
	.set_property = qcom_battmgr_usb_set_property,
	.property_is_writeable = qcom_battmgr_usb_is_writeable,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_ACA)     |
		     BIT(POWER_SUPPLY_USB_TYPE_C)       |
		     BIT(POWER_SUPPLY_USB_TYPE_PD)      |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_DRP)  |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS)  |
		     BIT(POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID),
};

static const struct power_supply_desc oplus_sm8750_gauge_usb_psy_desc = {
	.name = "qcom-battmgr-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = oplus_sm8750_gauge_usb_props,
	.num_properties = ARRAY_SIZE(oplus_sm8750_gauge_usb_props),
	.get_property = qcom_battmgr_usb_get_property,
	.set_property = qcom_battmgr_usb_set_property,
	.property_is_writeable = qcom_battmgr_usb_is_writeable,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_ACA)     |
		     BIT(POWER_SUPPLY_USB_TYPE_C)       |
		     BIT(POWER_SUPPLY_USB_TYPE_PD)      |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_DRP)  |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS)  |
		     BIT(POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID),
};

static const u8 sm8350_wls_prop_map[] = {
	[POWER_SUPPLY_PROP_ONLINE] = WLS_ONLINE,
	[POWER_SUPPLY_PROP_VOLTAGE_NOW] = WLS_VOLT_NOW,
	[POWER_SUPPLY_PROP_VOLTAGE_MAX] = WLS_VOLT_MAX,
	[POWER_SUPPLY_PROP_CURRENT_NOW] = WLS_CURR_NOW,
	[POWER_SUPPLY_PROP_CURRENT_MAX] = WLS_CURR_MAX,
};

static int qcom_battmgr_wls_sm8350_update(struct qcom_battmgr *battmgr,
					  enum power_supply_property psp)
{
	unsigned int prop;
	int ret;

	if (psp >= ARRAY_SIZE(sm8350_wls_prop_map))
		return -EINVAL;

	prop = sm8350_wls_prop_map[psp];

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_WLS_PROPERTY_GET, prop, 0);
	mutex_unlock(&battmgr->lock);

	return ret;
}

static int qcom_battmgr_wls_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	int ret;

	if (!qcom_battmgr_service_wait(battmgr))
		return -EAGAIN;

	if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
	    battmgr->variant == QCOM_BATTMGR_X1E80100)
		ret = qcom_battmgr_bat_sc8280xp_update(battmgr, psp);
	else
		ret = qcom_battmgr_wls_sm8350_update(battmgr, psp);
	if (ret < 0)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = battmgr->wireless.online;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = battmgr->wireless.voltage_now;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = battmgr->wireless.voltage_max;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = battmgr->wireless.current_now;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = battmgr->wireless.current_max;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const enum power_supply_property sc8280xp_wls_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc sc8280xp_wls_psy_desc = {
	.name = "qcom-battmgr-wls",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = sc8280xp_wls_props,
	.num_properties = ARRAY_SIZE(sc8280xp_wls_props),
	.get_property = qcom_battmgr_wls_get_property,
};

static const enum power_supply_property sm8350_wls_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static const struct power_supply_desc sm8350_wls_psy_desc = {
	.name = "qcom-battmgr-wls",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = sm8350_wls_props,
	.num_properties = ARRAY_SIZE(sm8350_wls_props),
	.get_property = qcom_battmgr_wls_get_property,
};

static void qcom_battmgr_supplies_changed(struct qcom_battmgr *battmgr)
{
	struct power_supply *supplies[] = {
		battmgr->bat_psy, battmgr->ac_psy, battmgr->usb_psy, battmgr->wls_psy,
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(supplies); i++)
		if (supplies[i])
			power_supply_changed(supplies[i]);
}

static void qcom_battmgr_notification(struct qcom_battmgr *battmgr,
				      const struct qcom_battmgr_message *msg,
				      int len)
{
	size_t payload_len = len - sizeof(struct pmic_glink_hdr);
	unsigned int notification;

	if (payload_len != sizeof(msg->notification)) {
		dev_warn(battmgr->dev, "ignoring notification with invalid length\n");
		return;
	}

	notification = le32_to_cpu(msg->notification);
	notification &= 0xff;

	/* The Oplus events describe the USB input; supplies of it reread it. */
	if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI ||
	    battmgr->variant == OPLUS_BATTMGR_SM8750) {
		switch (notification) {
		case NOTIF_OPLUS_OTG_ENABLE:
		case NOTIF_OPLUS_OTG_DISABLE:
			/* Only the Kaanapali firmware leaves OTG to the host. */
			if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI) {
				battmgr->oplus.otg_state =
					notification == NOTIF_OPLUS_OTG_ENABLE;
				schedule_work(&battmgr->oplus_otg_work);
			}
			power_supply_changed(battmgr->usb_psy);
			return;
		case NOTIF_OPLUS_PLUGIN_IRQ:
		case NOTIF_OPLUS_APSD_DONE:
		case NOTIF_OPLUS_PD_SOURCECAP_DONE:
			if (qcom_battmgr_oplus_host_charging(battmgr))
				schedule_work(&battmgr->oplus_charging_work);
			power_supply_changed(battmgr->usb_psy);
			return;
		case NOTIF_OPLUS_TYPEC_STATE_CHANGE:
		case NOTIF_OPLUS_POWER_ROLE_STATUS:
			power_supply_changed(battmgr->usb_psy);
			return;
		case NOTIF_OPLUS_CID_DETECT:
		case NOTIF_OPLUS_UFCS_DISABLE_MOS:
			return;
		}
	}

	switch (notification) {
	case NOTIF_BAT_INFO:
		battmgr->info.valid = false;
		fallthrough;
	case NOTIF_BAT_STATUS:
	case NOTIF_BAT_PROPERTY:
	case NOTIF_BAT_CHARGING_STATE:
		power_supply_changed(battmgr->bat_psy);
		/* A source may have reset the firmware's charge enable. */
		if (battmgr->variant == ZTE_BATTMGR_KAANAPALI && READ_ONCE(battmgr->service_up))
			mod_delayed_work(system_percpu_wq, &battmgr->policy_work, 0);
		break;
	case NOTIF_USB_PROPERTY:
		power_supply_changed(battmgr->usb_psy);
		if (battmgr->variant == ZTE_BATTMGR_KAANAPALI && READ_ONCE(battmgr->service_up))
			mod_delayed_work(system_percpu_wq, &battmgr->policy_work, 0);
		break;
	case NOTIF_WLS_PROPERTY:
		power_supply_changed(battmgr->wls_psy);
		break;
	default:
		dev_err(battmgr->dev, "unknown notification: %#x\n", notification);
		break;
	}
}

static void qcom_battmgr_sc8280xp_strcpy(char *dest, const char *src)
{
	size_t len = src[0];

	/* Some firmware versions return Pascal-style strings */
	if (len < BATTMGR_STRING_LEN && len == strnlen(src + 1, BATTMGR_STRING_LEN - 1)) {
		memcpy(dest, src + 1, len);
		dest[len] = '\0';
	} else {
		strscpy(dest, src, BATTMGR_STRING_LEN);
	}
}

static unsigned int qcom_battmgr_sc8280xp_parse_technology(const char *chemistry)
{
	if ((!strncmp(chemistry, "LIO", 3)) ||
	    (!strncmp(chemistry, "OOI", 3)))
		return POWER_SUPPLY_TECHNOLOGY_LION;
	if (!strncmp(chemistry, "LIP", 3) ||
	    !strncmp(chemistry, "LiP", 3))
		return POWER_SUPPLY_TECHNOLOGY_LIPO;

	pr_err("Unknown battery technology '%s'\n", chemistry);
	return POWER_SUPPLY_TECHNOLOGY_UNKNOWN;
}

static int qcom_battmgr_sc8280xp_convert_temp(int temperature)
{
	return DIV_ROUND_CLOSEST(temperature, 10);
}

static void qcom_battmgr_sc8280xp_callback(struct qcom_battmgr *battmgr,
					   const struct qcom_battmgr_message *resp,
					   size_t len)
{
	unsigned int opcode = le32_to_cpu(resp->hdr.opcode);
	unsigned int source;
	unsigned int state;
	size_t payload_len = len - sizeof(struct pmic_glink_hdr);

	if (payload_len < sizeof(__le32)) {
		dev_warn(battmgr->dev, "invalid payload length for %#x: %zd\n",
			 opcode, len);
		return;
	}

	switch (opcode) {
	case BATTMGR_REQUEST_NOTIFICATION:
		battmgr->error = 0;
		break;
	case BATTMGR_BAT_INFO:
		/* some firmware versions report an extra __le32 at the end of the payload */
		if (payload_len != sizeof(resp->info) &&
		    payload_len != (sizeof(resp->info) + sizeof(__le32))) {
			dev_warn(battmgr->dev,
				 "invalid payload length for battery information request: %zd\n",
				 payload_len);
			battmgr->error = -ENODATA;
			return;
		}

		battmgr->unit = le32_to_cpu(resp->info.power_unit);

		battmgr->info.present = true;
		battmgr->info.design_capacity = le32_to_cpu(resp->info.design_capacity) * 1000;
		battmgr->info.last_full_capacity = le32_to_cpu(resp->info.last_full_capacity) * 1000;
		battmgr->info.voltage_max_design = le32_to_cpu(resp->info.design_voltage) * 1000;
		battmgr->info.capacity_low = le32_to_cpu(resp->info.capacity_low) * 1000;
		battmgr->info.cycle_count = le32_to_cpu(resp->info.cycle_count);
		qcom_battmgr_sc8280xp_strcpy(battmgr->info.model_number, resp->info.model_number);
		qcom_battmgr_sc8280xp_strcpy(battmgr->info.serial_number, resp->info.serial_number);
		battmgr->info.technology = qcom_battmgr_sc8280xp_parse_technology(resp->info.battery_chemistry);
		qcom_battmgr_sc8280xp_strcpy(battmgr->info.oem_info, resp->info.oem_info);
		battmgr->info.day = resp->info.day;
		battmgr->info.month = resp->info.month;
		battmgr->info.year = le16_to_cpu(resp->info.year);
		break;
	case BATTMGR_BAT_STATUS:
		if (payload_len != sizeof(resp->status)) {
			dev_warn(battmgr->dev,
				 "invalid payload length for battery status request: %zd\n",
				 payload_len);
			battmgr->error = -ENODATA;
			return;
		}

		state = le32_to_cpu(resp->status.battery_state);
		if (state & BIT(0))
			battmgr->status.status = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (state & BIT(1))
			battmgr->status.status = POWER_SUPPLY_STATUS_CHARGING;
		else
			battmgr->status.status = POWER_SUPPLY_STATUS_NOT_CHARGING;

		battmgr->status.capacity = le32_to_cpu(resp->status.capacity) * 1000;
		battmgr->status.power_now = le32_to_cpu(resp->status.rate) * 1000;
		battmgr->status.voltage_now = le32_to_cpu(resp->status.battery_voltage) * 1000;
		battmgr->status.temperature = qcom_battmgr_sc8280xp_convert_temp(le32_to_cpu(resp->status.temperature));

		source = le32_to_cpu(resp->status.charging_source);
		battmgr->ac.online = source == BATTMGR_CHARGING_SOURCE_AC;
		battmgr->usb.online = source == BATTMGR_CHARGING_SOURCE_USB;
		battmgr->wireless.online = source == BATTMGR_CHARGING_SOURCE_WIRELESS;
		if (battmgr->info.last_full_capacity != 0) {
			/*
			 * 100 * battmgr->status.capacity can overflow a 32bit
			 * unsigned integer. FW readings are in m{W/A}h, which
			 * are multiplied by 1000 converting them to u{W/A}h,
			 * the format the power_supply API expects.
			 * To avoid overflow use the original value for dividend
			 * and convert the divider back to m{W/A}h, which can be
			 * done without any loss of precision.
			 */
			battmgr->status.percent =
				(100 * le32_to_cpu(resp->status.capacity)) /
				(battmgr->info.last_full_capacity / 1000);
		} else {
			/*
			 * Let the sysfs handler know no data is available at
			 * this time.
			 */
			battmgr->status.percent = (unsigned int)-1;
		}
		break;
	case BATTMGR_BAT_DISCHARGE_TIME:
		battmgr->status.discharge_time = le32_to_cpu(resp->time);
		break;
	case BATTMGR_BAT_CHARGE_TIME:
		battmgr->status.charge_time = le32_to_cpu(resp->time);
		break;
	case BATTMGR_CHG_CTRL_LIMIT_EN:
		battmgr->error = 0;
		break;
	default:
		dev_warn(battmgr->dev, "unknown message %#x\n", opcode);
		break;
	}

	complete(&battmgr->ack);
}

static void qcom_battmgr_sm8350_callback(struct qcom_battmgr *battmgr,
					 const struct qcom_battmgr_message *resp,
					 size_t len)
{
	unsigned int property;
	unsigned int opcode = le32_to_cpu(resp->hdr.opcode);
	size_t payload_len = len - sizeof(struct pmic_glink_hdr);
	unsigned int val;

	if (payload_len < sizeof(__le32)) {
		dev_warn(battmgr->dev, "invalid payload length for %#x: %zd\n",
			 opcode, len);
		return;
	}

	if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI) {
		switch (opcode) {
		case BATTMGR_OPLUS_READ_BUFFER: {
			const struct qcom_battmgr_oplus_buffer_response *buffer = (const void *)resp;
			unsigned int i;
			u32 size;

			if (len != sizeof(*buffer)) {
				battmgr->error = -ENODATA;
				goto out_complete;
			}
			size = le32_to_cpu(buffer->data_size);
			if (size < (2 + OPLUS_SOURCE_PDOS) * sizeof(__le32) ||
			    size > sizeof(buffer->data)) {
				battmgr->error = -ENODATA;
				goto out_complete;
			}
			for (i = 0; i < OPLUS_SOURCE_PDOS; i++)
				battmgr->oplus.source_pdos[i] = le32_to_cpu(buffer->data[i + 2]);
			battmgr->error = 0;
			goto out_complete;
		}
		case BATTMGR_OPLUS_PROPERTY_SET:
		case BATTMGR_OPLUS_PROPERTY_GET:
			property = le32_to_cpu(resp->intval.property);
			if (payload_len != sizeof(resp->intval)) {
				dev_warn(battmgr->dev,
					"invalid payload length for %#x request: %zd\n",
					property, payload_len);
				battmgr->error = -ENODATA;
				return;
			}

			battmgr->error = le32_to_cpu(resp->intval.result);
			if (battmgr->error)
				goto out_complete;

			if (opcode == BATTMGR_OPLUS_PROPERTY_GET)
				battmgr->oplus.value = le32_to_cpu(resp->intval.value);

			goto out_complete;
		}
	}

	switch (opcode) {
	case BATTMGR_BAT_PROPERTY_GET:
		property = le32_to_cpu(resp->intval.property);
		if (property == BATT_MODEL_NAME) {
			if (payload_len != sizeof(resp->strval)) {
				dev_warn(battmgr->dev,
					 "invalid payload length for BATT_MODEL_NAME request: %zd\n",
					 payload_len);
				battmgr->error = -ENODATA;
				return;
			}
		} else {
			if (payload_len != sizeof(resp->intval)) {
				dev_warn(battmgr->dev,
					 "invalid payload length for %#x request: %zd\n",
					 property, payload_len);
				battmgr->error = -ENODATA;
				return;
			}

			battmgr->error = le32_to_cpu(resp->intval.result);
			if (battmgr->error)
				goto out_complete;
		}

		switch (property) {
		case BATT_STATUS:
			battmgr->status.status = le32_to_cpu(resp->intval.value);
			break;
		case BATT_HEALTH:
			battmgr->status.health = le32_to_cpu(resp->intval.value);
			break;
		case BATT_PRESENT:
			battmgr->info.present = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_TYPE:
			battmgr->info.charge_type = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CAPACITY:
			battmgr->status.percent = le32_to_cpu(resp->intval.value) / 100;
			break;
		case BATT_SOH:
			battmgr->status.soh_percent = le32_to_cpu(resp->intval.value);
			break;
		case BATT_VOLT_OCV:
			battmgr->status.voltage_ocv = le32_to_cpu(resp->intval.value);
			break;
		case BATT_VOLT_NOW:
			battmgr->status.voltage_now = le32_to_cpu(resp->intval.value);
			break;
		case BATT_VOLT_MAX:
			battmgr->info.voltage_max = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CURR_NOW:
			/* Oplus firmware counts discharge as positive. */
			if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI ||
			    battmgr->variant == OPLUS_BATTMGR_SM8750)
				battmgr->status.current_now = -le32_to_cpu(resp->intval.value); /* FG1 + FG2 */
			else
				battmgr->status.current_now = le32_to_cpu(resp->intval.value);
			break;
		case BATT_TEMP:
			val = le32_to_cpu(resp->intval.value);
			battmgr->status.temperature = DIV_ROUND_CLOSEST((int)val, 10);
			break;
		case BATT_TECHNOLOGY:
			battmgr->info.technology = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_COUNTER:
			battmgr->info.charge_count = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CYCLE_COUNT:
			battmgr->info.cycle_count = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_FULL_DESIGN:
			battmgr->info.design_capacity = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_FULL:
			battmgr->info.last_full_capacity = le32_to_cpu(resp->intval.value);
			break;
		case BATT_MODEL_NAME:
			strscpy(battmgr->info.model_number, resp->strval.model, BATTMGR_STRING_LEN);
			break;
		case BATT_TTF_AVG:
			battmgr->status.charge_time = le32_to_cpu(resp->intval.value);
			break;
		case BATT_TTE_AVG:
			battmgr->status.discharge_time = le32_to_cpu(resp->intval.value);
			break;
		case BATT_RESISTANCE:
			battmgr->status.resistance = le32_to_cpu(resp->intval.value);
			break;
		case BATT_POWER_NOW:
			battmgr->status.power_now = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_CTRL_START_THR:
			battmgr->info.charge_ctrl_start = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_CTRL_END_THR:
			battmgr->info.charge_ctrl_end = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_CTRL_LIM_MAX:
			battmgr->charge_limit.max_ua = le32_to_cpu(resp->intval.value);
			break;
		default:
			dev_warn(battmgr->dev, "unknown property %#x\n", property);
			break;
		}
		break;
	case BATTMGR_BAT_PROPERTY_SET:
	case BATTMGR_USB_PROPERTY_SET:
	case BATTMGR_WLS_PROPERTY_SET:
		if (payload_len != sizeof(resp->intval)) {
			dev_warn(battmgr->dev,
				 "invalid payload length for %#x: %zd\n",
				 opcode, payload_len);
			battmgr->error = -ENODATA;
			break;
		}

		/* The firmware acknowledges a write with a nonzero code on failure. */
		battmgr->error = le32_to_cpu(resp->intval.result);
		break;
	case BATTMGR_USB_PROPERTY_GET:
		property = le32_to_cpu(resp->intval.property);
		if (payload_len != sizeof(resp->intval)) {
			dev_warn(battmgr->dev,
				 "invalid payload length for %#x request: %zd\n",
				 property, payload_len);
			battmgr->error = -ENODATA;
			return;
		}

		battmgr->error = le32_to_cpu(resp->intval.result);
		if (battmgr->error)
			goto out_complete;

		switch (property) {
		case USB_ONLINE:
			battmgr->usb.online = le32_to_cpu(resp->intval.value);
			break;
		case USB_VOLT_NOW:
			battmgr->usb.voltage_now = le32_to_cpu(resp->intval.value);
			break;
		case USB_VOLT_MAX:
			battmgr->usb.voltage_max = le32_to_cpu(resp->intval.value);
			break;
		case USB_CURR_NOW:
			battmgr->usb.current_now = le32_to_cpu(resp->intval.value);
			break;
		case USB_CURR_MAX:
			battmgr->usb.current_max = le32_to_cpu(resp->intval.value);
			break;
		case USB_INPUT_CURR_LIMIT:
			battmgr->usb.current_limit = le32_to_cpu(resp->intval.value);
			break;
		case USB_TYPE:
			battmgr->usb.usb_type = le32_to_cpu(resp->intval.value);
			break;
		case USB_ADAP_TYPE:
			battmgr->oplus.value = le32_to_cpu(resp->intval.value);
			battmgr->usb.usb_type = qcom_battmgr_oplus_usb_type(battmgr->oplus.value);
			break;
		case USB_VBUS_COLLAPSE_STATUS:
			battmgr->oplus.value = le32_to_cpu(resp->intval.value);
			break;
		default:
			dev_warn(battmgr->dev, "unknown property %#x\n", property);
			break;
		}
		break;
	case BATTMGR_WLS_PROPERTY_GET:
		property = le32_to_cpu(resp->intval.property);
		if (payload_len != sizeof(resp->intval)) {
			dev_warn(battmgr->dev,
				 "invalid payload length for %#x request: %zd\n",
				 property, payload_len);
			battmgr->error = -ENODATA;
			return;
		}

		battmgr->error = le32_to_cpu(resp->intval.result);
		if (battmgr->error)
			goto out_complete;

		switch (property) {
		case WLS_ONLINE:
			battmgr->wireless.online = le32_to_cpu(resp->intval.value);
			break;
		case WLS_VOLT_NOW:
			battmgr->wireless.voltage_now = le32_to_cpu(resp->intval.value);
			break;
		case WLS_VOLT_MAX:
			battmgr->wireless.voltage_max = le32_to_cpu(resp->intval.value);
			break;
		case WLS_CURR_NOW:
			battmgr->wireless.current_now = le32_to_cpu(resp->intval.value);
			break;
		case WLS_CURR_MAX:
			battmgr->wireless.current_max = le32_to_cpu(resp->intval.value);
			break;
		default:
			dev_warn(battmgr->dev, "unknown property %#x\n", property);
			break;
		}
		break;
	case BATTMGR_REQUEST_NOTIFICATION:
	case BATTMGR_CHG_CTRL_LIMIT_EN:
		battmgr->error = 0;
		break;
	default:
		dev_warn(battmgr->dev, "unknown message %#x\n", opcode);
		break;
	}

out_complete:
	complete(&battmgr->ack);
}

/* Called with @battmgr->rx_lock held. */
static bool qcom_battmgr_expected(struct qcom_battmgr *battmgr,
				  const struct qcom_battmgr_message *resp, size_t len)
{
	u32 opcode = le32_to_cpu(resp->hdr.opcode);

	if (!battmgr->pending || opcode != battmgr->pending_opcode)
		return false;
	if (!qcom_battmgr_property_opcode(opcode))
		return true;

	return len >= sizeof(resp->hdr) + sizeof(resp->intval.property) &&
	       le32_to_cpu(resp->intval.property) == battmgr->pending_property;
}

static void qcom_battmgr_callback(const void *data, size_t len, void *priv)
{
	const struct pmic_glink_hdr *hdr = data;
	struct qcom_battmgr *battmgr = priv;
	unsigned int opcode = le32_to_cpu(hdr->opcode);
	unsigned long flags;

	if (opcode == BATTMGR_NOTIFICATION) {
		qcom_battmgr_notification(battmgr, data, len);
		return;
	}

	/* Drop a late reply to a timed-out request and unsolicited messages. */
	spin_lock_irqsave(&battmgr->rx_lock, flags);
	if (qcom_battmgr_expected(battmgr, data, len)) {
		if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
		    battmgr->variant == QCOM_BATTMGR_X1E80100)
			qcom_battmgr_sc8280xp_callback(battmgr, data, len);
		else
			qcom_battmgr_sm8350_callback(battmgr, data, len);
		battmgr->pending = false;
	}
	spin_unlock_irqrestore(&battmgr->rx_lock, flags);
}

/* Called with @battmgr->lock held. */
static int qcom_battmgr_apply_charge_limit(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_charge_limit *limit = &battmgr->charge_limit;
	bool held = battmgr->charge_inhibited;
	u32 limit_ua;
	int ret;

	/* The enable worker applies the state once the service is up. */
	if (!battmgr->service_up)
		return 0;

	/*
	 * A charge current of 0 holds the charge: the input stays on and
	 * carries the system, and the battery is neither charged nor used
	 * while the charger covers the load.
	 */
	if (held) {
		if (limit->held)
			return 0;
		limit_ua = 0;
		goto apply;
	}

	if (!limit->max_ua) {
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET,
						    BATT_CHG_CTRL_LIM_MAX, 0);
		if (ret)
			return ret;
		if (!limit->max_ua)
			return -ENODATA;
	}

	limit_ua = limit->max_ua;
	if (limit->state)
		limit_ua = min(limit_ua, limit->levels_ua[limit->state - 1]);
	if (limit->host_ua)
		limit_ua = min(limit_ua, limit->host_ua);
	if (!limit->held && limit_ua == limit->applied_ua)
		return 0;

apply:
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_SET,
					    BATT_CHG_CTRL_LIM, limit_ua);
	if (ret) {
		dev_err(battmgr->dev, "failed to limit the charge current to %u uA: %d\n",
			limit_ua, ret);
		return ret;
	}

	limit->held = held;
	limit->applied_ua = limit_ua;

	return 0;
}

static int qcom_battmgr_charge_get_max_state(struct thermal_cooling_device *cdev,
					     unsigned long *state)
{
	struct qcom_battmgr *battmgr = cdev->devdata;

	*state = battmgr->charge_limit.num_levels;

	return 0;
}

static int qcom_battmgr_charge_get_cur_state(struct thermal_cooling_device *cdev,
					     unsigned long *state)
{
	struct qcom_battmgr *battmgr = cdev->devdata;

	*state = battmgr->charge_limit.state;

	return 0;
}

static int qcom_battmgr_charge_set_cur_state(struct thermal_cooling_device *cdev,
					     unsigned long state)
{
	struct qcom_battmgr *battmgr = cdev->devdata;
	int ret;

	if (state > battmgr->charge_limit.num_levels)
		return -EINVAL;

	mutex_lock(&battmgr->lock);
	battmgr->charge_limit.state = state;
	ret = qcom_battmgr_apply_charge_limit(battmgr);
	mutex_unlock(&battmgr->lock);

	return ret;
}

static const struct thermal_cooling_device_ops qcom_battmgr_charge_cooling_ops = {
	.get_max_state = qcom_battmgr_charge_get_max_state,
	.get_cur_state = qcom_battmgr_charge_get_cur_state,
	.set_cur_state = qcom_battmgr_charge_set_cur_state,
};

/*
 * A board that lists charge current limits gets a cooling device on the
 * pmic-glink node, so its thermal zones can throttle charging.
 */
static int qcom_battmgr_charge_limit_init(struct qcom_battmgr *battmgr)
{
	const char *prop = "qcom,charge-current-limits-microamp";
	struct qcom_battmgr_charge_limit *limit = &battmgr->charge_limit;
	struct thermal_cooling_device *cdev;
	struct device *dev = battmgr->dev;
	int count, i, ret;

	if (!device_property_present(dev, prop))
		return 0;

	count = device_property_count_u32(dev, prop);
	if (count <= 0)
		return dev_err_probe(dev, count ?: -EINVAL, "invalid %s\n", prop);

	limit->levels_ua = devm_kcalloc(dev, count, sizeof(*limit->levels_ua), GFP_KERNEL);
	if (!limit->levels_ua)
		return -ENOMEM;

	ret = device_property_read_u32_array(dev, prop, limit->levels_ua, count);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read %s\n", prop);

	for (i = 0; i < count; i++) {
		if (!limit->levels_ua[i] ||
		    (i && limit->levels_ua[i] >= limit->levels_ua[i - 1]))
			return dev_err_probe(dev, -EINVAL,
					     "%s must be positive and descending\n", prop);
	}

	limit->num_levels = count;

	cdev = devm_thermal_of_cooling_device_register(dev, 0, "qcom-battmgr-charge",
						       battmgr, &qcom_battmgr_charge_cooling_ops);
	if (IS_ERR(cdev))
		return dev_err_probe(dev, PTR_ERR(cdev),
				     "failed to register the charge cooling device\n");

	return 0;
}

static void qcom_battmgr_enable_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(work, struct qcom_battmgr, enable_work);
	struct qcom_battmgr_enable_request req = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_NOTIFY),
		.hdr.opcode = cpu_to_le32(BATTMGR_REQUEST_NOTIFICATION),
	};
	int ret;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request(battmgr, &req, sizeof(req));
	if (ret)
		dev_err(battmgr->dev, "failed to request power notifications\n");

	if (battmgr->variant == OPLUS_BATTMGR_KAANAPALI) {
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_SET, OPLUS_USB_OTG_AP_ENABLE, 1);
		if (ret)
			dev_err(battmgr->dev, "failed to enable OTG control from AP\n");
	}

	if (qcom_battmgr_oplus_host_charging(battmgr)) {
		/* A restarted firmware dropped the host's suspend vote. */
		battmgr->policy.input_suspended = false;

		/*
		 * A charger plugged in before the service came up sent its
		 * PlugIn notification to nobody, so enable charging now.
		 */
		schedule_work(&battmgr->oplus_charging_work);
	}

	if (battmgr->variant == ZTE_BATTMGR_KAANAPALI) {
		/* A restarted firmware dropped the host's holds and charges again. */
		battmgr->policy.input_suspended = false;
		battmgr->policy.charging = true;
	}

	if (battmgr->charge_limit.num_levels || battmgr->charge_limit.host_ua ||
	    battmgr->charge_inhibited) {
		/* A restarted firmware holds its defaults again. */
		battmgr->charge_limit.max_ua = 0;
		battmgr->charge_limit.applied_ua = 0;
		battmgr->charge_limit.held = false;
		if (battmgr->charge_limit.state || battmgr->charge_limit.host_ua ||
		    battmgr->charge_inhibited)
			qcom_battmgr_apply_charge_limit(battmgr);
	}
	/* And its own voltage limit. */
	battmgr->oplus.voltage_mv = 0;
	mutex_unlock(&battmgr->lock);

	if (battmgr->variant == OPLUS_BATTMGR_SM8750)
		mod_delayed_work(system_wq, &battmgr->oplus_poll_work, 0);
	else if (battmgr->variant == ZTE_BATTMGR_KAANAPALI)
		mod_delayed_work(system_percpu_wq, &battmgr->policy_work, 0);

	/*
	 * Until now every property read failed with -EAGAIN. Tell userspace
	 * that read the supplies before the firmware came up to read again.
	 */
	qcom_battmgr_supplies_changed(battmgr);
}

static void qcom_battmgr_oplus_otg_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(work, struct qcom_battmgr, oplus_otg_work);
	int ret;

	mutex_lock(&battmgr->lock);
	if (battmgr->oplus.otg_state) {
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_SET, OPLUS_USB_OTG_BOOST_CURRENT, 2000);
		if (ret) {
			dev_err(battmgr->dev, "failed to set OTG boost current\n");
			goto out;
		}
	}

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_OPLUS_PROPERTY_SET, OPLUS_USB_OTG_VBUS_REGULATOR_ENABLE, battmgr->oplus.otg_state);
	if (ret) {
		dev_err(battmgr->dev, "failed to %s OTG VBUS\n", battmgr->oplus.otg_state ? "enable" : "disable");
		goto out;
	}

out:
	mutex_unlock(&battmgr->lock);
	return;
}

/*
 * The stock OnePlus SM8750 tablet budgets 10 W for a wall charger at 5 V
 * (oplus-chg-erhai-common.dtsi, input-power-mw), so 2 A, not the 3 A that
 * Kaanapali takes.
 */
#define OPLUS_SM8750_DCP_LIMIT_MA	2000

static u32 qcom_battmgr_oplus_input_limit_ma(struct qcom_battmgr *battmgr, u32 type)
{
	enum power_supply_usb_type usb_type = qcom_battmgr_oplus_usb_type(type);

	if (battmgr->variant == OPLUS_BATTMGR_SM8750) {
		switch (usb_type) {
		case POWER_SUPPLY_USB_TYPE_DCP:
		case POWER_SUPPLY_USB_TYPE_ACA:
		case POWER_SUPPLY_USB_TYPE_C:
		case POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID:
			return OPLUS_SM8750_DCP_LIMIT_MA;
		default:
			break;
		}
	}

	switch (usb_type) {
	case POWER_SUPPLY_USB_TYPE_CDP:
		return 1500;
	case POWER_SUPPLY_USB_TYPE_PD:
	case POWER_SUPPLY_USB_TYPE_PD_DRP:
	case POWER_SUPPLY_USB_TYPE_PD_PPS:
		return 2000;
	case POWER_SUPPLY_USB_TYPE_DCP:
	case POWER_SUPPLY_USB_TYPE_ACA:
	case POWER_SUPPLY_USB_TYPE_C:
	case POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID:
		return 3000;
	default:
		return 500;
	}
}

static const u32 qcom_battmgr_oplus_input_steps_ma[] = {
	500, 900, 1200, 1350, 1500, 1750, 2000, 2500, 3000,
};

/*
 * Stock limits a PD source to 9 V at 1.5 A, 13.5 W, less than the 5 V ramp
 * takes from a plain wall charger. Kaanapali draws what the source offers
 * at 9 V, up to the 3 A its buck takes at 5 V, and the stock 1.5 A when the
 * offer cannot be read. VBUS above 7.5 V counts as raised.
 */
#define OPLUS_PD_9V_LIMIT_MA		1500
#define OPLUS_PD_9V_MAX_MA		3000
#define OPLUS_PD_9V_MIN_UV		7500000

/* Called with @battmgr->lock held. */
static u32 qcom_battmgr_oplus_pd_9v_limit_ma(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oplus_buffer_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_OPLUS_READ_BUFFER),
		.data_size = cpu_to_le32(512),
	};
	u32 *pdos = battmgr->oplus.source_pdos;
	u32 pdo, offer_ma = 0;
	unsigned int i;
	int ret;

	if (battmgr->variant != OPLUS_BATTMGR_KAANAPALI)
		return OPLUS_PD_9V_LIMIT_MA;

	memset(pdos, 0, sizeof(battmgr->oplus.source_pdos));
	ret = qcom_battmgr_request(battmgr, &request, sizeof(request));
	if (ret) {
		dev_info(battmgr->dev, "PD source offer unreadable (%d), 9 V at %u mA\n",
			 ret, OPLUS_PD_9V_LIMIT_MA);
		return OPLUS_PD_9V_LIMIT_MA;
	}

	/* Fixed supply PDOs: type 0, voltage in 50 mV units, current in 10 mA. */
	for (i = 0; i < OPLUS_SOURCE_PDOS && pdos[i]; i++) {
		pdo = pdos[i];
		if (pdo >> 30 || ((pdo >> 10) & 0x3ff) * 50 != 9000)
			continue;
		offer_ma = (pdo & 0x3ff) * 10;
		break;
	}
	dev_info(battmgr->dev, "PD source PDOs %08x %08x %08x %08x %08x %08x %08x\n",
		 pdos[0], pdos[1], pdos[2], pdos[3], pdos[4], pdos[5], pdos[6]);
	if (offer_ma <= 500)
		return OPLUS_PD_9V_LIMIT_MA;

	return min(offer_ma, OPLUS_PD_9V_MAX_MA);
}

/* A valid 5 V source reads above this even at no load. */
#define OPLUS_VBUS_VALID_UV		4500000

/*
 * A PD source stays at 5 V until the host asks for more, and the firmware
 * then holds the input near 0.9 A. Ask for the fixed 9 V PDO as the stock
 * kernel does: input at 500 mA, request 9 V, wait for VBUS to rise. A source
 * without 9 V stays at 5 V. Returns whether VBUS is at 9 V.
 *
 * Plug and unplug notifications can fire while VBUS is still down, so first
 * wait for the source; with the bus collapsed there is nothing to ask.
 */
static bool qcom_battmgr_oplus_pd_9v(struct qcom_battmgr *battmgr)
{
	bool raised = false, vbus = false;
	unsigned int i;
	int ret;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET, USB_VOLT_NOW, 0);
	if (ret || battmgr->policy.input_suspended)
		goto out;
	/* A repeated plug event finds the contract already raised. */
	raised = battmgr->usb.voltage_now >= OPLUS_PD_9V_MIN_UV;
	vbus = battmgr->usb.voltage_now >= OPLUS_VBUS_VALID_UV;
	if (raised)
		goto out;
	for (i = 0; i < 20 && !vbus; i++) {
		mutex_unlock(&battmgr->lock);
		msleep(100);
		mutex_lock(&battmgr->lock);
		if (battmgr->policy.input_suspended)
			goto out;
		if (qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
						  USB_VOLT_NOW, 0))
			goto out;
		raised = battmgr->usb.voltage_now >= OPLUS_PD_9V_MIN_UV;
		vbus = raised || battmgr->usb.voltage_now >= OPLUS_VBUS_VALID_UV;
	}
	if (!vbus)
		goto out;
	if (raised)
		goto out;
	ret = qcom_battmgr_set_input_limit(battmgr, 500000);
	if (!ret)
		ret = qcom_battmgr_oplus_set_pdo(battmgr, 9000);
	mutex_unlock(&battmgr->lock);
	if (ret)
		return false;

	for (i = 0; i < 30 && !raised; i++) {
		msleep(100);
		mutex_lock(&battmgr->lock);
		ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
						    USB_VOLT_NOW, 0);
		raised = !ret && battmgr->usb.voltage_now >= OPLUS_PD_9V_MIN_UV;
		mutex_unlock(&battmgr->lock);
	}
	if (raised)
		return true;

	dev_info(battmgr->dev, "PD source stayed at %u uV, keeping 5 V\n",
		 battmgr->usb.voltage_now);
	mutex_lock(&battmgr->lock);
	/* A collapsed bus holds no contract to drop. */
	if (battmgr->usb.voltage_now >= OPLUS_VBUS_VALID_UV)
		qcom_battmgr_oplus_set_pdo(battmgr, 5000);
out:
	mutex_unlock(&battmgr->lock);
	return raised;
}

/*
 * The firmware holds every source at 500 mA until the host raises the
 * limit. Ramp to the limit of the charger type as the stock kernel does:
 * one step at a time, stepping back once VBUS collapses or sags below
 * what the battery needs. A wall charger tells nothing of its capacity,
 * so it gets the top step and the ramp stops where it gives out.
 */
static int qcom_battmgr_oplus_ramp_input(struct qcom_battmgr *battmgr)
{
	const u32 *steps = qcom_battmgr_oplus_input_steps_ma;
	unsigned int min_uv, i;
	u32 type, collapsed;
	bool sagged = false;
	u32 limit_ma;
	int ret;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET, USB_ONLINE, 0);
	if (ret || !battmgr->usb.online)
		goto out;
	ret = qcom_battmgr_oplus_charger_type(battmgr, &type);
	if (ret)
		goto out;
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_VOLT_NOW, 0);
	if (ret)
		goto out;
	min_uv = battmgr->status.voltage_now > 4100000 ? 4550000 : 4500000;
	mutex_unlock(&battmgr->lock);

	limit_ma = qcom_battmgr_oplus_input_limit_ma(battmgr, type);
	switch (qcom_battmgr_oplus_usb_type(type)) {
	case POWER_SUPPLY_USB_TYPE_PD:
	case POWER_SUPPLY_USB_TYPE_PD_DRP:
	case POWER_SUPPLY_USB_TYPE_PD_PPS:
		if (qcom_battmgr_oplus_pd_9v(battmgr)) {
			mutex_lock(&battmgr->lock);
			limit_ma = qcom_battmgr_oplus_pd_9v_limit_ma(battmgr);
			mutex_unlock(&battmgr->lock);
			min_uv = OPLUS_PD_9V_MIN_UV;
			dev_info(battmgr->dev, "PD source at 9 V, input up to %u mA\n", limit_ma);
		}
		break;
	default:
		break;
	}
	/* The steps up to the limit, then the limit itself if it falls between. */
	for (i = 0; i < ARRAY_SIZE(qcom_battmgr_oplus_input_steps_ma) &&
		    (i == 0 || steps[i - 1] < limit_ma); i++) {
		mutex_lock(&battmgr->lock);
		if (battmgr->policy.input_suspended)
			goto out;
		ret = qcom_battmgr_set_input_limit(battmgr, min(steps[i], limit_ma) * 1000);
		mutex_unlock(&battmgr->lock);
		if (ret)
			return ret;

		msleep(50);

		mutex_lock(&battmgr->lock);
		ret = qcom_battmgr_oplus_vbus_collapsed(battmgr, &collapsed);
		if (!ret)
			ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
							    USB_VOLT_NOW, 0);
		if (ret)
			goto out;
		sagged = collapsed || battmgr->usb.voltage_now < min_uv;
		mutex_unlock(&battmgr->lock);
		if (sagged)
			break;
	}

	if (!sagged || i == 0)
		return 0;

	mutex_lock(&battmgr->lock);
	if (!battmgr->policy.input_suspended)
		ret = qcom_battmgr_set_input_limit(battmgr, steps[i - 1] * 1000);
out:
	mutex_unlock(&battmgr->lock);
	return ret;
}

static void qcom_battmgr_oplus_charging_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(work, struct qcom_battmgr, oplus_charging_work);
	int ret;

	mutex_lock(&battmgr->lock);
	/* Shouldn't happen, PlugIn notification isn't sent when OTG Enable is sent. */
	if (battmgr->oplus.otg_state) {
		mutex_unlock(&battmgr->lock);
		return;
	}

	qcom_battmgr_policy_update_hold(battmgr);
	ret = qcom_battmgr_set_charging(battmgr);
	if (!ret && battmgr->policy.behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE) {
		/* A plug event or a restarted firmware may have resumed it. */
		ret = qcom_battmgr_set_input_limit(battmgr, 0);
		if (!ret)
			battmgr->policy.input_suspended = true;
		mutex_unlock(&battmgr->lock);
		if (ret)
			dev_err(battmgr->dev, "failed to suspend the input: %d\n", ret);
		return;
	}
	mutex_unlock(&battmgr->lock);
	if (ret) {
		dev_err(battmgr->dev, "failed to enable charging\n");
		return;
	}

	ret = qcom_battmgr_oplus_ramp_input(battmgr);
	if (ret)
		dev_err(battmgr->dev, "failed to set the input limit: %d\n", ret);
}

/*
 * The OnePlus SM8750 firmware sends no battery notification at all, not
 * even when the charge level or the status changes, so userspace learns of
 * a change only when it polls by itself. The stock kernel polls its gauge
 * every 5 s while charging (oplus_mms_gauge.c, CHARGE_UPDATE_INTERVAL):
 * do the same and report a change of the status, the level or the input.
 */
#define OPLUS_SM8750_POLL_ONLINE	(5 * HZ)
#define OPLUS_SM8750_POLL_OFFLINE	(30 * HZ)

/*
 * The battery voltage floor of the stock charger, oplus_spec,vbat_uv_thr_mv
 * and the lower vbat_charging_uv_thr_mv with a source attached: below it
 * the stock kernel runs the reported level down to 0 within minutes, for
 * Android to shut down. Shut down here at the floor, whatever the level: a
 * level that never falls, as a firmware without a gauge of its own
 * reports, would otherwise leave the battery to sag until the system
 * browns out. A few polls in a row keep a load step from tripping it, and
 * a reading below any working battery voltage is no measurement.
 */
#define OPLUS_SM8750_VBAT_FLOOR_UV		3300000
#define OPLUS_SM8750_VBAT_FLOOR_ONLINE_UV	3200000
#define OPLUS_SM8750_VBAT_VALID_UV		2500000
#define OPLUS_SM8750_VBAT_LOW_POLLS		3
#define OPLUS_SM8750_POLL_LOW			(5 * HZ)

static void qcom_battmgr_oplus_check_floor(struct qcom_battmgr *battmgr, bool online)
{
	unsigned int floor_uv, uv;
	int ret;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, BATT_VOLT_NOW, 0);
	uv = battmgr->status.voltage_now;
	mutex_unlock(&battmgr->lock);
	if (ret)
		return;

	floor_uv = online ? OPLUS_SM8750_VBAT_FLOOR_ONLINE_UV : OPLUS_SM8750_VBAT_FLOOR_UV;
	if (uv < OPLUS_SM8750_VBAT_VALID_UV || uv >= floor_uv) {
		battmgr->vbat_low = 0;
		return;
	}

	if (++battmgr->vbat_low < OPLUS_SM8750_VBAT_LOW_POLLS) {
		dev_warn(battmgr->dev, "battery at %u mV, under the %u mV floor\n",
			 uv / 1000, floor_uv / 1000);
		return;
	}

	if (battmgr->vbat_poweroff)
		return;
	battmgr->vbat_poweroff = true;
	dev_crit(battmgr->dev, "battery at %u mV, under the %u mV floor: powering off\n",
		 uv / 1000, floor_uv / 1000);
	orderly_poweroff(true);
}

static void qcom_battmgr_oplus_poll_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr, oplus_poll_work);
	bool bat_changed, usb_changed, policy_changed;
	unsigned int usb_type;
	int status, percent;
	bool online;

	/* The enable worker starts polling again when the service is back. */
	if (!battmgr->service_up)
		return;

	if (qcom_battmgr_bat_oplus_update(battmgr, POWER_SUPPLY_PROP_STATUS) ||
	    qcom_battmgr_bat_sm8350_update(battmgr, POWER_SUPPLY_PROP_CAPACITY) ||
	    qcom_battmgr_usb_sm8350_update(battmgr, POWER_SUPPLY_PROP_ONLINE))
		goto out;

	/*
	 * The firmware may settle on a different adapter class after the
	 * notification that made us read it (BrickID first, SDP later on
	 * the same cable): read it again so the change reaches userspace.
	 * A failed read keeps the class read before.
	 */
	if (battmgr->usb.online)
		qcom_battmgr_usb_sm8350_update(battmgr, POWER_SUPPLY_PROP_USB_TYPE);

	mutex_lock(&battmgr->lock);
	/* The host keeps the charge thresholds: follow the charge level. */
	policy_changed = qcom_battmgr_policy_follow_policy(battmgr);
	status = battmgr->status.status;
	percent = battmgr->status.percent;
	online = battmgr->usb.online;
	usb_type = battmgr->usb.usb_type;
	mutex_unlock(&battmgr->lock);

	usb_changed = online != battmgr->poll_online ||
		      usb_type != battmgr->poll_usb_type;
	bat_changed = usb_changed || policy_changed || status != battmgr->poll_status ||
		      percent != battmgr->poll_percent;
	battmgr->poll_status = status;
	battmgr->poll_percent = percent;
	battmgr->poll_online = online;
	battmgr->poll_usb_type = usb_type;

	if (usb_changed)
		power_supply_changed(battmgr->usb_psy);
	if (bat_changed)
		power_supply_changed(battmgr->bat_psy);

	qcom_battmgr_oplus_check_floor(battmgr, online);

out:
	schedule_delayed_work(&battmgr->oplus_poll_work,
			      battmgr->vbat_low ? OPLUS_SM8750_POLL_LOW :
			      battmgr->poll_online ? OPLUS_SM8750_POLL_ONLINE :
						     OPLUS_SM8750_POLL_OFFLINE);
}

#define ZTE_POLICY_POLL_ONLINE		(5 * HZ)

/*
 * The ZTE firmware keeps no charge policy: follow the charge level and keep
 * the host's holds. The firmware notifies every change of the level and of
 * the source, and each notification runs this work. Without a source there is
 * nothing to keep, and the work waits for the notification of one. With a
 * source it also polls, so that the floor and a lost hold are caught even if
 * a notification is missed, at no cost to a battery that the source powers.
 * Plugging a source resets the firmware's charge enable, and may lift the
 * input suspend of a forced discharge: the work tells the firmware again
 * while the charge is held. The enable is sent as it is, so the request is
 * harmless when it was kept.
 */
static void qcom_battmgr_zte_policy_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr, policy_work);
	bool changed, online;
	int ret;

	/* The enable worker runs this again when the service is back. */
	if (!battmgr->service_up)
		return;

	mutex_lock(&battmgr->lock);
	online = qcom_battmgr_policy_source_online(battmgr);
	if (online && !battmgr->poll_online)
		battmgr->policy.input_suspended = false;
	changed = qcom_battmgr_policy_follow_policy(battmgr);
	if (!changed && online && qcom_battmgr_policy_charge_held(battmgr))
		qcom_battmgr_set_charging(battmgr);

	if (battmgr->policy.behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE) {
		/* The input stays suspended, but not below the hold floor. */
		bool suspend = !battmgr->policy.low_release;

		if (suspend != battmgr->policy.input_suspended) {
			ret = qcom_battmgr_set_input_limit(battmgr, suspend ? 0 : U32_MAX);
			if (!ret)
				battmgr->policy.input_suspended = suspend;
			else
				dev_err(battmgr->dev, "failed to set the input: %d\n", ret);
			changed = true;
		}
	}
	changed |= online != battmgr->poll_online;
	battmgr->poll_online = online;
	mutex_unlock(&battmgr->lock);

	if (changed)
		power_supply_changed(battmgr->bat_psy);

	if (online)
		schedule_delayed_work(&battmgr->policy_work, ZTE_POLICY_POLL_ONLINE);
}

static void qcom_battmgr_pdr_notify(void *priv, int state)
{
	struct qcom_battmgr *battmgr = priv;
	unsigned long flags;

	if (state == SERVREG_SERVICE_STATE_UP) {
		battmgr->service_up = true;
		complete_all(&battmgr->service_ready);
		schedule_work(&battmgr->enable_work);
		return;
	}

	battmgr->service_up = false;

	/* A stopped firmware never answers: fail the waiter now. */
	spin_lock_irqsave(&battmgr->rx_lock, flags);
	if (battmgr->pending) {
		battmgr->error = -ENOTCONN;
		battmgr->pending = false;
		complete(&battmgr->ack);
	}
	spin_unlock_irqrestore(&battmgr->rx_lock, flags);
}

static const struct of_device_id qcom_battmgr_of_variants[] = {
	{ .compatible = "oneplus,sm8550-pmic-glink", .data = (void *)OPLUS_BATTMGR_SM8550 },
	{ .compatible = "oneplus,sm8750-pmic-glink", .data = (void *)OPLUS_BATTMGR_SM8750 },
	{ .compatible = "qcom,glymur-pmic-glink", .data = (void *)QCOM_BATTMGR_X1E80100 },
	{ .compatible = "qcom,kaanapali-pmic-glink", .data = (void *)QCOM_BATTMGR_SM8550 },
	{ .compatible = "qcom,sc8180x-pmic-glink", .data = (void *)QCOM_BATTMGR_SC8280XP },
	{ .compatible = "qcom,sc8280xp-pmic-glink", .data = (void *)QCOM_BATTMGR_SC8280XP },
	{ .compatible = "qcom,sm8550-pmic-glink", .data = (void *)QCOM_BATTMGR_SM8550 },
	{ .compatible = "qcom,x1e80100-pmic-glink", .data = (void *)QCOM_BATTMGR_X1E80100 },
	{ .compatible = "oneplus,kaanapali-pmic-glink", .data = (void *)OPLUS_BATTMGR_KAANAPALI },
	{ .compatible = "nubia,kaanapali-pmic-glink", .data = (void *)ZTE_BATTMGR_KAANAPALI },
	/* Unmatched devices falls back to QCOM_BATTMGR_SM8350 */
	{}
};

static char *qcom_battmgr_battery[] = { "battery" };

static void qcom_battmgr_put_gauge(void *data)
{
	power_supply_put(data);
}

#if IS_ENABLED(CONFIG_I2C) && IS_ENABLED(CONFIG_OF_DYNAMIC)
static int qcom_battmgr_probe_gauge(struct device *dev)
{
	struct i2c_of_probe_cfg cfg = { .type = "fuel-gauge" };

	return i2c_of_probe_component(dev, &cfg, NULL);
}
#else
static int qcom_battmgr_probe_gauge(struct device *dev)
{
	return -ENODEV;
}
#endif

/*
 * Some boards carry a pack fuel gauge in place of the PMIC's, and their
 * firmware then reports a fixed battery state. One description serves
 * both, with the gauge marked to be probed: enable it if it answers, and
 * take the battery state from it.
 */
static int qcom_battmgr_get_gauge(struct qcom_battmgr *battmgr)
{
	struct device *dev = battmgr->dev;
	struct fwnode_handle *fwnode = dev_fwnode(dev->parent);
	struct device_node *np;
	struct power_supply *psy;
	bool fitted;
	int ret;

	if (!IS_ENABLED(CONFIG_I2C) || !IS_ENABLED(CONFIG_OF_DYNAMIC))
		return 0;

	np = of_parse_phandle(to_of_node(fwnode), "oneplus,fuel-gauge", 0);
	if (!np)
		return 0;

	/*
	 * A bus or a gauge driver that never comes must not keep the
	 * charger away: past the deferred probe timeout, go without.
	 */
	ret = qcom_battmgr_probe_gauge(dev);
	fitted = of_device_is_available(np);
	of_node_put(np);
	if (ret == -EPROBE_DEFER) {
		ret = driver_deferred_probe_check_state(dev);
		if (ret == -EPROBE_DEFER)
			return ret;
		dev_warn(dev, "fuel gauge bus not available, not probed\n");
	}
	if (!fitted)
		return 0;

	psy = power_supply_get_by_reference(fwnode, "oneplus,fuel-gauge");
	if (IS_ERR_OR_NULL(psy)) {
		ret = psy ? PTR_ERR(psy) : driver_deferred_probe_check_state(dev);
		if (ret == -EPROBE_DEFER)
			return dev_err_probe(dev, ret, "fuel gauge not registered\n");
		dev_warn(dev, "fuel gauge fitted but not available: %d\n", ret);
		return 0;
	}

	ret = devm_add_action_or_reset(dev, qcom_battmgr_put_gauge, psy);
	if (ret)
		return ret;

	battmgr->gauge = psy;
	dev_info(dev, "battery measured by %s\n", psy->desc->name);

	return 0;
}

static void qcom_battmgr_gauge_unregister_ext(void *data)
{
	power_supply_unregister_extension(data, &oplus_sm8750_gauge_ext);
}

/* Make the pack gauge the battery that the charger supplies and controls. */
static int qcom_battmgr_gauge_battery(struct qcom_battmgr *battmgr,
				      struct power_supply_config *psy_cfg_supply)
{
	struct device *dev = battmgr->dev;
	int ret;

	ret = power_supply_register_extension(battmgr->gauge, &oplus_sm8750_gauge_ext,
					      dev, battmgr);
	if (ret)
		return dev_err_probe(dev, ret, "failed to extend the fuel gauge battery\n");

	ret = devm_add_action_or_reset(dev, qcom_battmgr_gauge_unregister_ext, battmgr->gauge);
	if (ret)
		return ret;

	battmgr->bat_psy = battmgr->gauge;
	battmgr->gauge_supplicant[0] = (char *)battmgr->gauge->desc->name;
	psy_cfg_supply->supplied_to = battmgr->gauge_supplicant;

	return 0;
}

static int qcom_battmgr_probe(struct auxiliary_device *adev,
			      const struct auxiliary_device_id *id)
{
	const struct power_supply_desc *psy_desc;
	struct power_supply_config psy_cfg_supply = {};
	struct power_supply_config psy_cfg = {};
	const struct of_device_id *match;
	struct qcom_battmgr *battmgr;
	struct device *dev = &adev->dev;
	int ret;

	battmgr = devm_kzalloc(dev, sizeof(*battmgr), GFP_KERNEL);
	if (!battmgr)
		return -ENOMEM;

	battmgr->dev = dev;

	psy_cfg.drv_data = battmgr;
	psy_cfg.fwnode = dev_fwnode(&adev->dev);

	psy_cfg_supply.drv_data = battmgr;
	psy_cfg_supply.fwnode = dev_fwnode(&adev->dev);
	psy_cfg_supply.supplied_to = qcom_battmgr_battery;
	psy_cfg_supply.num_supplicants = 1;

	mutex_init(&battmgr->lock);
	spin_lock_init(&battmgr->rx_lock);
	init_completion(&battmgr->ack);
	init_completion(&battmgr->service_ready);

	match = of_match_device(qcom_battmgr_of_variants, dev->parent);
	if (match)
		battmgr->variant = (unsigned long)match->data;
	else
		battmgr->variant = QCOM_BATTMGR_SM8350;

	/* No end threshold: the firmware ends the charge. */
	battmgr->policy.end_threshold = 100;

	if (battmgr->variant == OPLUS_BATTMGR_SM8750) {
		ret = qcom_battmgr_get_gauge(battmgr);
		if (ret)
			return ret;
	}

	ret = qcom_battmgr_charge_control_thresholds_init(battmgr);
	if (ret < 0)
		return dev_err_probe(dev, ret,
				     "failed to init battery charge control thresholds\n");

	if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
	    battmgr->variant == QCOM_BATTMGR_X1E80100) {
		if (battmgr->variant == QCOM_BATTMGR_X1E80100)
			psy_desc = &x1e80100_bat_psy_desc;
		else
			psy_desc = &sc8280xp_bat_psy_desc;

		battmgr->bat_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg);
		if (IS_ERR(battmgr->bat_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->bat_psy),
					     "failed to register battery power supply\n");

		battmgr->ac_psy = devm_power_supply_register(dev, &sc8280xp_ac_psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->ac_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->ac_psy),
					     "failed to register AC power supply\n");

		battmgr->usb_psy = devm_power_supply_register(dev, &sc8280xp_usb_psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->usb_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->usb_psy),
					     "failed to register USB power supply\n");

		battmgr->wls_psy = devm_power_supply_register(dev, &sc8280xp_wls_psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->wls_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->wls_psy),
					     "failed to register wireless charing power supply\n");
	} else {
		/* The property firmware has no unit to ask for: it counts charge. */
		battmgr->unit = QCOM_BATTMGR_UNIT_mAh;

		if (battmgr->gauge)
			psy_desc = NULL;
		else if (battmgr->variant == OPLUS_BATTMGR_SM8750)
			psy_desc = &oplus_sm8750_bat_psy_desc;
		else if (battmgr->variant == ZTE_BATTMGR_KAANAPALI)
			psy_desc = &zte_kaanapali_bat_psy_desc;
		else if (battmgr->variant == QCOM_BATTMGR_SM8550)
			psy_desc = &qcom_sm8550_bat_psy_desc;
		else if (battmgr->variant == OPLUS_BATTMGR_SM8550 ||
			 battmgr->variant == OPLUS_BATTMGR_KAANAPALI)
			psy_desc = &sm8550_bat_psy_desc;
		else
			psy_desc = &sm8350_bat_psy_desc;

		if (psy_desc) {
			if (qcom_battmgr_policy_has_floor(battmgr))
				psy_cfg.attr_grp = qcom_battmgr_floor_groups;
			battmgr->bat_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg);
			if (IS_ERR(battmgr->bat_psy))
				return dev_err_probe(dev, PTR_ERR(battmgr->bat_psy),
						     "failed to register battery power supply\n");
			psy_desc = &sm8350_usb_psy_desc;
		} else {
			ret = qcom_battmgr_gauge_battery(battmgr, &psy_cfg_supply);
			if (ret)
				return ret;
			psy_desc = &oplus_sm8750_gauge_usb_psy_desc;
		}

		battmgr->usb_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->usb_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->usb_psy),
					     "failed to register USB power supply\n");

		battmgr->wls_psy = devm_power_supply_register(dev, &sm8350_wls_psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->wls_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->wls_psy),
					     "failed to register wireless charing power supply\n");
	}

	ret = devm_work_autocancel(dev, &battmgr->enable_work,
				   qcom_battmgr_enable_worker);
	if (ret)
		return ret;

	ret = devm_work_autocancel(dev, &battmgr->oplus_otg_work,
				   qcom_battmgr_oplus_otg_worker);
	if (ret)
		return ret;

	ret = devm_work_autocancel(dev, &battmgr->oplus_charging_work,
				   qcom_battmgr_oplus_charging_worker);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &battmgr->oplus_poll_work,
					   qcom_battmgr_oplus_poll_worker);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &battmgr->policy_work,
					   qcom_battmgr_zte_policy_worker);
	if (ret)
		return ret;

	battmgr->client = devm_pmic_glink_client_alloc(dev, PMIC_GLINK_OWNER_BATTMGR,
						       qcom_battmgr_callback,
						       qcom_battmgr_pdr_notify,
						       battmgr);
	if (IS_ERR(battmgr->client))
		return PTR_ERR(battmgr->client);

	/* After the client, so the cooling device goes away before it. */
	ret = qcom_battmgr_charge_limit_init(battmgr);
	if (ret)
		return ret;

	pmic_glink_client_register(battmgr->client);

	battmgr->service_deadline = jiffies + QCOM_BATTMGR_SERVICE_WAIT;
	smp_store_release(&battmgr->service_waitable, true);

	return 0;
}

static const struct auxiliary_device_id qcom_battmgr_id_table[] = {
	{ .name = "pmic_glink.power-supply", },
	{},
};
MODULE_DEVICE_TABLE(auxiliary, qcom_battmgr_id_table);

static struct auxiliary_driver qcom_battmgr_driver = {
	.name = "pmic_glink_power_supply",
	.probe = qcom_battmgr_probe,
	.id_table = qcom_battmgr_id_table,
};

module_auxiliary_driver(qcom_battmgr_driver);

MODULE_DESCRIPTION("Qualcomm PMIC GLINK battery manager driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("I2C_OF_PROBER");
