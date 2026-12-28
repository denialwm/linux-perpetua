// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi MCA PMIC GLINK charger driver for SM8850 (kaanapali) SoCCP firmware.
 *
 * Implements fast charging over Qualcomm PMIH0108 (buck) and Southchip SC8585
 * (2:1 switched-capacitor charge pump) via the Xiaomi MCA fixed-size RPC
 * protocol on GLINK owner 0x800a:
 *   - 9 V USB-PD Fixed PDO buck negotiation (up to 2.5-3.0 A / ~22-27 W)
 *     gated by SC8585 VUSB_OVP >= 14 V, OVPGATE, JEITA, thermals, and AICL
 *   - Standard USB-PD PPS + SC8585 2:1 direct charge pump (no proprietary
 *     handshake, gated by pps_direct module param) with closed-loop 300 ms
 *     voltage/current servo, die/battery/adapter thermal guards, and clean
 *     CV-taper handoff back to buck charging
 *   - 5 V DCP / CDP / Type-C / USB_FLOAT wall charging; PC SDP strictly held
 *     at 5 V / 500 mA to preserve USB ECM / gadget connectivity
 *   - Strict Si-C battery JEITA envelope (FV <= 4500 mV, 4060 mV at 48-55 C,
 *     cut < 0 C or >= 55 C, 4540 mV SW VBAT OVP kill, 432 mA normal ITERM)
 *   - Fuel-gauge power_supply extension exposing charge_behaviour (bypass
 *     charging with 15% safety floor and force-discharge) and charge limits
 *   - Thermal cooling device and OTG boost (notif 3) OVPGATE coordination
 */

#include <linux/auxiliary_bus.h>
#include <linux/bits.h>
#include <linux/build_bug.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/jiffies.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/power/sc8585.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/seq_file.h>
#include <linux/soc/qcom/pdr.h>
#include <linux/soc/qcom/pmic_glink.h>
#include <linux/spinlock.h>
#include <linux/thermal.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

/* Wire protocol framing (verified against mca_adsp_glink.ko) */
#define MCA_GLINK_DATA_SIZE		256
#define MCA_GLINK_MAX_PAYLOAD		255
#define MCA_GLINK_OP_READ		1
#define MCA_GLINK_OP_WRITE		2
#define MCA_RPC_TIMEOUT			msecs_to_jiffies(1000)

/* Primary buck charger and telemetry properties (PMIH0108) */
#define MCA_PROP_CHG_STATUS		0x02001
#define MCA_PROP_CHG_TYPE		0x02002
#define MCA_PROP_ENABLE_CHARGING	0x02003
#define MCA_PROP_CHARGE_CURRENT		0x02005
#define MCA_PROP_TERM_CURRENT		0x02006
#define MCA_PROP_TERM_VOLT		0x02007
#define MCA_PROP_INPUT_CURRENT_LIMIT	0x02008
#define MCA_PROP_VSYS_VOLT		0x0200c
#define MCA_PROP_OTG_BOOST_EN_STATUS	0x0200d
#define MCA_PROP_OTG_GATE_EN_STATUS	0x0200e
#define MCA_PROP_BOOST_SOURCE		0x02010
#define MCA_PROP_CID_CONFIG		0x02011
#define MCA_PROP_AICL_ENABLE		0x02014
#define MCA_PROP_INPUT_SUSPEND		0x0201b
#define MCA_PROP_CP_PRESENT		0x0201c
#define MCA_PROP_PACK_VBAT		0x02026
#define MCA_PROP_PACK_IBAT		0x02027
#define MCA_PROP_EU_MODEL		0x02028
#define MCA_PROP_ICL_STATUS		0x02029
#define MCA_PROP_PACK_TBAT		0x0202a

/* USB telemetry properties */
#define MCA_PROP_USB_ONLINE		0x20001
#define MCA_PROP_BUS_VOLT		0x20002
#define MCA_PROP_USB_SNS_VOLT		0x20003
#define MCA_PROP_BUS_CURR		0x20004
#define MCA_PROP_USB_REAL_TYPE		0x2000c
#define MCA_PROP_USBIN_COLLAPSE		0x2000e
#define MCA_USBIN_COLLAPSE_BIT		BIT(1)

/* USB-PD / PPS properties */
#define MCA_PROP_PDOS			0x21014
#define MCA_PROP_PPS_MAX_CUR		0x21016
#define MCA_PROP_TYPEC_MODE		0x21018
#define MCA_PROP_TYPEC_CC_ORIENT	0x21019
#define MCA_PROP_SELECT_PPS_PDO		0x2101a
#define MCA_PROP_SET_FIXED_PD_VOLT	0x2101b
#define MCA_PROP_PPS_STATUS		0x2101c
#define MCA_PROP_OTG_PLUGIN_STATUS	0x21023
#define MCA_PROP_PPS_PTF		0x21028

/* Asynchronous notification IDs (hdr.type == PMIC_GLINK_NOTIFY) */
#define MCA_NOTIF_USB_STATE		0
#define MCA_NOTIF_PD_CAP_READY		2
#define MCA_NOTIF_OTG_BOOST		3
#define MCA_NOTIF_LPD_STATUS		4
#define MCA_NOTIF_CHG_STATUS		5
#define MCA_NOTIF_CC_SHORT_VBUS		6
#define MCA_NOTIF_PPS_PTF		7
#define MCA_NOTIF_USB_SUSPEND		8
#define MCA_NOTIF_CP_REVERT		9
#define MCA_NOTIF_OTG_CP_CFG		10
#define MCA_NOTIF_SOFT_CID		11

/* Verified usb_real_type values from mca_qcom_sysfs.ko */
#define MCA_USB_TYPE_UNKNOWN		0
#define MCA_USB_TYPE_SDP		1
#define MCA_USB_TYPE_CDP		2
#define MCA_USB_TYPE_DCP		3
#define MCA_USB_TYPE_FLOAT		4
#define MCA_USB_TYPE_HVDCP		5
#define MCA_USB_TYPE_HVDCP_3		6
#define MCA_USB_TYPE_HVDCP_3_B		7
#define MCA_USB_TYPE_HVDCP_3P5		8
#define MCA_USB_TYPE_C			9
#define MCA_USB_TYPE_PD			10
#define MCA_USB_TYPE_PD_PPS		11
#define MCA_USB_TYPE_MI_PPS		12
#define MCA_USB_TYPE_ACA		14
#define MCA_USB_TYPE_DCP_ALT		15

/* PDO types returned by MCA_PROP_PDOS */
#define MCA_MAX_PDOS			7
#define MCA_PDO_TYPE_FIXED		0
#define MCA_PDO_TYPE_PPS		3

/* Strict Phase 2A Si-C battery and buck safety limits */
#define MCA_HARD_MAX_FV_MV		4500U
#define MCA_WARM_FV_MV			4060U
#define MCA_WARM_RECHARGE_MV		4010U
#define MCA_COLD_FV_MV			4100U
#define MCA_SW_VBAT_OVP_MV		4540U
#define MCA_SW_VBAT_OVP_RECOVER_MV	4480U
#define MCA_NORMAL_ITERM_MA		432U

#define MCA_DEFAULT_WALL_ICL_MA		1600U
#define MCA_DEFAULT_PD_9V_ICL_MA	2500U
#define MCA_DEFAULT_PD_9V_FCC_MA	4000U
#define MCA_HARD_MAX_WALL_ICL_MA	2000U
#define MCA_HARD_MAX_PD_9V_ICL_MA	3000U
#define MCA_HARD_MAX_FCC_MA		4000U

/* Standard USB-PD PPS 2:1 direct-charge safety envelope */
#define MCA_PPS_DEFAULT_MAX_IBUS_MA	4500U
#define MCA_PPS_HARD_MAX_IBUS_MA	5000U
#define MCA_PPS_HARD_MIN_IBUS_MA	1500U
#define MCA_PPS_APDO_MIN_COVER_MV	6000U
#define MCA_PPS_APDO_MAX_COVER_MV	9600U
#define MCA_PPS_APDO_MIN_CURR_MA	2000U
#define MCA_PPS_MAX_REQ_MV		10800U
#define MCA_PPS_MIN_REQ_MV		6400U
#define MCA_PPS_HARD_VBUS_MAX_MV	11300U
#define MCA_PPS_HARD_VBUS_MIN_MV	6000U
#define MCA_PPS_HARD_IBUS_KILL_MA	5200
#define MCA_PPS_HARD_VBAT_KILL_MV	4520
#define MCA_PPS_START_VBAT_MIN_MV	3200
#define MCA_PPS_START_VBAT_MAX_MV	4420
#define MCA_PPS_START_MAX_SOC		90
#define MCA_PPS_TAPER_VBAT_MV		4480
#define MCA_PPS_TAPER_IBAT_MA		1500
#define MCA_PPS_TAPER_IBUS_MA		800
#define MCA_PPS_TAPER_TICKS		5
#define MCA_PPS_LOW_IBUS_MA		300
#define MCA_PPS_LOW_IBUS_TICKS		10
#define MCA_PPS_TDIE_START_MAX_DECIC	750
#define MCA_PPS_TDIE_DERATE_DECIC	700
#define MCA_PPS_TDIE_CUTOFF_DECIC	850
#define MCA_PPS_OPEN_PATH_IBUS_MA	500
#define MCA_PPS_POLL_MS			300
#define MCA_PPS_KEEPALIVE_MS		4000
#define MCA_PPS_FSW_START_KHZ		480
#define MCA_PPS_FSW_LOW_KHZ		360
#define MCA_PPS_FSW_HIGH_KHZ		720
#define MCA_PPS_PTF_WARNING		2U
#define MCA_PPS_PTF_OVERTEMP		3U

#define MCA_AICL_9V_MIN_VBUS_MV		8200U
#define MCA_AICL_5V_MIN_VBUS_MV		4500U
#define MCA_AICL_STEP_MA		200U

#define MCA_MIN_SC8585_VUSB_OVP_MV	14000U
#define MCA_PD_9V_VERIFY_MIN_MV		7500U
#define MCA_PD_9V_VERIFY_RETRIES	3
#define MCA_PD_9V_VERIFY_DELAY_MS	200

#define MCA_POLL_ONLINE_MS		5000
#define MCA_NOTIFY_QUEUE_SIZE		32
#define MCA_CHARGE_CTRL_DELTA_SOC	5U
#define MCA_CHARGE_HOLD_FLOOR_MARGIN	5U
#define MCA_HOLD_REASSERT_IBAT_MA	100

#define MCA_CHARGE_BEHAVIOURS \
	(BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) | \
	 BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) | \
	 BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE))

static bool read_only;
module_param(read_only, bool, 0644);
MODULE_PARM_DESC(read_only,
		 "Dry-run mode: perform MCA telemetry reads and sync_cfg, skip all charger control writes");

static bool enable_pd_9v = true;
module_param(enable_pd_9v, bool, 0644);
MODULE_PARM_DESC(enable_pd_9v,
		 "Allow 9 V Fixed USB-PD negotiation when SC8585 VUSB_OVP >= 14 V (default: true)");

static unsigned int pd_9v_max_ma;
module_param(pd_9v_max_ma, uint, 0644);
MODULE_PARM_DESC(pd_9v_max_ma,
		 "Override 9 V PD input current limit in mA (0 = DT default 2500 mA, max 3000 mA)");

static unsigned int pd_9v_fcc_ma;
module_param(pd_9v_fcc_ma, uint, 0644);
MODULE_PARM_DESC(pd_9v_fcc_ma,
		 "Override 9 V PD fast-charge current in mA (0 = DT default 4000 mA, max 4000 mA)");

static bool pps_direct;
module_param(pps_direct, bool, 0644);
MODULE_PARM_DESC(pps_direct,
		 "Enable standard USB-PD PPS + SC8585 2:1 direct charge pump (default: false)");

static unsigned int pps_max_ibus_ma = MCA_PPS_DEFAULT_MAX_IBUS_MA;
module_param(pps_max_ibus_ma, uint, 0644);
MODULE_PARM_DESC(pps_max_ibus_ma,
		 "Maximum SC8585 2:1 PPS input current in mA (1500..5000 mA, default: 4500 mA)");

static unsigned int charge_hold_floor = 15;
module_param(charge_hold_floor, uint, 0444);
MODULE_PARM_DESC(charge_hold_floor,
		 "Battery capacity (%) below which a held charge resumes charging (0 disables, default: 15)");

struct mca_glink_req {
	struct pmic_glink_hdr hdr;
	__le32 prop_id;
	__le32 seq_num;
	u8 data[MCA_GLINK_DATA_SIZE];
} __packed;
static_assert(sizeof(struct mca_glink_req) == 276);

struct mca_glink_resp {
	struct pmic_glink_hdr hdr;
	__le32 prop_id;
	__le32 retcode;
	__le32 seq_num;
	u8 data[MCA_GLINK_DATA_SIZE];
} __packed;
static_assert(sizeof(struct mca_glink_resp) == 280);

struct mca_glink_notify {
	struct pmic_glink_hdr hdr;
	__le32 notif_id;
	u8 data[MCA_GLINK_DATA_SIZE];
} __packed;
static_assert(sizeof(struct mca_glink_notify) == 272);

struct mca_pdo {
	__le32 min_mv;
	__le32 max_mv;
	__le32 max_ma;
	__le32 type;
} __packed;
static_assert(sizeof(struct mca_pdo) == 16);

struct mca_icl_status {
	__le32 max_icl;
	__le32 aicl_icl;
	__le32 thm_icl;
	__le32 icl_status;
} __packed;
static_assert(sizeof(struct mca_icl_status) == 16);

struct mca_notify_event {
	u32 notif_id;
	u8 data[16];
};

enum mca_jeita_zone {
	MCA_JEITA_COLD_STOP = 0,	/* < 0 C */
	MCA_JEITA_COLD_LOW,		/* 0 .. 3 C */
	MCA_JEITA_COOL_1,		/* 3 .. 8 C */
	MCA_JEITA_COOL_2,		/* 8 .. 13 C */
	MCA_JEITA_COOL_3,		/* 13 .. 18 C */
	MCA_JEITA_NORMAL,		/* 18 .. 48 C */
	MCA_JEITA_WARM,			/* 48 .. 55 C */
	MCA_JEITA_HOT_STOP,		/* >= 55 C */
};

struct xiaomi_mca {
	struct device *dev;
	struct pmic_glink_client *client;
	struct power_supply *gauge;
	struct power_supply *usb_psy;
	struct sc8585 *cp;
	struct dentry *debugfs_dir;
	char *gauge_supplicant[1];

	/*
	 * Strict lock ordering: lock -> rpc_lock -> rx_lock.
	 * Never read gauge I2C properties or call power_supply_changed()
	 * while holding @lock.
	 */
	struct mutex lock;
	struct mutex rpc_lock;
	spinlock_t rx_lock;

	/* RPC transaction state (tx_req protected by rpc_lock; rx fields by rx_lock). */
	struct mca_glink_req tx_req;
	struct completion rpc_ack;
	u32 seq_num;
	u32 pending_seq;
	u32 pending_prop;
	u32 pending_opcode;
	bool rpc_pending;
	bool resp_ready;
	s32 resp_retcode;
	u8 resp_data[MCA_GLINK_DATA_SIZE];

	/* Link / lifecycle state (protected by rx_lock). */
	bool service_up;
	bool detached;
	bool suspended;
	bool link_dirty;

	/* Async notification ring buffer (protected by rx_lock). */
	struct mca_notify_event notif_ring[MCA_NOTIFY_QUEUE_SIZE];
	unsigned int notif_head;
	unsigned int notif_tail;

	struct workqueue_struct *wq;
	struct work_struct link_work;
	struct work_struct notify_work;
	struct delayed_work policy_work;
	struct delayed_work pps_work;

	/* DT configuration (immutable after probe). */
	u32 wall_icl_ma;
	u32 dt_pd_9v_icl_ma;
	u32 dt_pd_9v_fcc_ma;
	u32 max_fv_mv;
	bool eu_model;
	u32 *cooling_levels_ua;
	unsigned int cooling_num_levels;

	/* Cached charging policy and telemetry state (protected by lock). */
	bool usb_online;
	u32 usb_real_type;
	u32 raw_bus_volt;
	u32 raw_bus_curr;
	u32 bus_volt_mv;
	u32 bus_curr_ma;
	u32 chg_status;
	u32 boost_source;
	u8 cid_config;

	struct mca_pdo pdos[MCA_MAX_PDOS];
	unsigned int num_pdos;
	bool pdos_valid;
	bool has_pd_9v;
	u32 pd_9v_pdo_ma;
	u32 pd_5v_pdo_ma;
	bool pd_9v_active;
	bool pd_9v_failed;
	bool dry_run_pd9v_logged;
	u32 aicl_icl_ma;

	/* Standard USB-PD PPS 2:1 SC8585 direct-charge state (protected by lock). */
	bool has_pps_apdo;
	u32 pps_apdo_min_mv;
	u32 pps_apdo_max_mv;
	u32 pps_apdo_max_ma;
	bool pps_active;
	bool pps_failed;
	bool pps_taper_done;
	bool pps_cp_revert;
	bool pps_ready_logged;
	u32 pps_ptf;
	u32 pps_req_mv;
	u32 pps_req_ma;
	unsigned int pps_fsw_khz;
	unsigned int pps_taper_cnt;
	unsigned int pps_low_ibus_cnt;
	unsigned long pps_last_req_jiffies;

	enum mca_jeita_zone jeita_zone;
	bool warm_vbat_hold;
	bool vbat_ovp_tripped;
	bool otg_boost;
	bool lpd_fault;
	bool cc_short_fault;

	enum power_supply_charge_behaviour behaviour;
	unsigned int start_threshold;
	unsigned int end_threshold;
	bool soc_limit_holding;
	bool hold_floor_low;
	unsigned int cooling_state;
	unsigned int user_icl_ma;

	/* Last applied hardware settings (delta-suppressed writes). */
	bool applied_valid;
	bool applied_dry_run;
	bool applied_input_suspend;
	bool applied_chg_en;
	u32 applied_fv_mv;
	u32 applied_iterm_ma;
	u32 applied_fcc_ma;
	u32 applied_icl_ma;

	/* Lockless cached values for instant sysfs reads (updated under lock). */
	int cached_online;
	int cached_usb_type;
	int cached_vbus_uv;
	int cached_ibus_ua;
	int cached_icl_ua;
	int cached_fv_uv;
	int cached_fcc_ua;
	int cached_behaviour;
	int cached_start_thr;
	int cached_end_thr;
};

static const char *xiaomi_mca_usb_type_name(u32 type)
{
	switch (type) {
	case MCA_USB_TYPE_UNKNOWN:	return "Unknown";
	case MCA_USB_TYPE_SDP:		return "SDP";
	case MCA_USB_TYPE_CDP:		return "CDP";
	case MCA_USB_TYPE_DCP:		return "DCP";
	case MCA_USB_TYPE_FLOAT:	return "USB_FLOAT";
	case MCA_USB_TYPE_HVDCP:	return "HVDCP";
	case MCA_USB_TYPE_HVDCP_3:	return "HVDCP_3";
	case MCA_USB_TYPE_HVDCP_3_B:	return "HVDCP_3_B";
	case MCA_USB_TYPE_HVDCP_3P5:	return "HVDCP_3P5";
	case MCA_USB_TYPE_C:		return "TYPE_C";
	case MCA_USB_TYPE_PD:		return "PD";
	case MCA_USB_TYPE_PD_PPS:	return "PD_PPS";
	case MCA_USB_TYPE_MI_PPS:	return "MI_PPS";
	case MCA_USB_TYPE_ACA:		return "ACA";
	case MCA_USB_TYPE_DCP_ALT:	return "DCP_ALT";
	default:			return "Other";
	}
}

static enum power_supply_usb_type xiaomi_mca_to_psy_usb_type(u32 type)
{
	switch (type) {
	case MCA_USB_TYPE_SDP:
		return POWER_SUPPLY_USB_TYPE_SDP;
	case MCA_USB_TYPE_CDP:
		return POWER_SUPPLY_USB_TYPE_CDP;
	case MCA_USB_TYPE_DCP:
	case MCA_USB_TYPE_FLOAT:
	case MCA_USB_TYPE_HVDCP:
	case MCA_USB_TYPE_HVDCP_3:
	case MCA_USB_TYPE_HVDCP_3_B:
	case MCA_USB_TYPE_HVDCP_3P5:
	case MCA_USB_TYPE_DCP_ALT:
		return POWER_SUPPLY_USB_TYPE_DCP;
	case MCA_USB_TYPE_C:
		return POWER_SUPPLY_USB_TYPE_C;
	case MCA_USB_TYPE_PD:
		return POWER_SUPPLY_USB_TYPE_PD;
	case MCA_USB_TYPE_PD_PPS:
	case MCA_USB_TYPE_MI_PPS:
		return POWER_SUPPLY_USB_TYPE_PD_PPS;
	case MCA_USB_TYPE_ACA:
		return POWER_SUPPLY_USB_TYPE_ACA;
	case MCA_USB_TYPE_UNKNOWN:
	default:
		return POWER_SUPPLY_USB_TYPE_UNKNOWN;
	}
}

static bool xiaomi_mca_is_pd_type(u32 type)
{
	return type == MCA_USB_TYPE_PD ||
	       type == MCA_USB_TYPE_PD_PPS ||
	       type == MCA_USB_TYPE_MI_PPS;
}

/*
 * SoCCP bus voltage (0x20002) and bus current (0x20004) telemetry are always
 * reported in microvolts / microamps (verified live and in mca_strategy_buckchg).
 */
static u32 xiaomi_mca_raw_volt_to_mv(u32 raw)
{
	return (s32)raw <= 0 ? 0U : raw / 1000U;
}

static u32 xiaomi_mca_raw_curr_to_ma(u32 raw)
{
	return (s32)raw <= 0 ? 0U : raw / 1000U;
}

static int xiaomi_mca_rpc(struct xiaomi_mca *mca, u32 opcode, u32 prop_id,
			  const void *tx_buf, size_t tx_len,
			  void *rx_buf, size_t rx_len)
{
	unsigned long flags, left;
	u32 seq;
	bool ready;
	s32 retcode;
	int ret;

	if (tx_len > MCA_GLINK_MAX_PAYLOAD || rx_len > MCA_GLINK_MAX_PAYLOAD)
		return -EINVAL;

	mutex_lock(&mca->rpc_lock);

	spin_lock_irqsave(&mca->rx_lock, flags);
	if (!mca->service_up || mca->detached) {
		spin_unlock_irqrestore(&mca->rx_lock, flags);
		mutex_unlock(&mca->rpc_lock);
		return -ECONNRESET;
	}

	seq = ++mca->seq_num;
	mca->pending_seq = seq;
	mca->pending_prop = prop_id;
	mca->pending_opcode = opcode;
	mca->rpc_pending = true;
	mca->resp_ready = false;
	mca->resp_retcode = -EIO;
	reinit_completion(&mca->rpc_ack);
	spin_unlock_irqrestore(&mca->rx_lock, flags);

	memset(&mca->tx_req, 0, sizeof(mca->tx_req));
	mca->tx_req.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR);
	mca->tx_req.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP);
	mca->tx_req.hdr.opcode = cpu_to_le32(opcode);
	mca->tx_req.prop_id = cpu_to_le32(prop_id);
	mca->tx_req.seq_num = cpu_to_le32(seq);
	if (tx_buf && tx_len)
		memcpy(mca->tx_req.data, tx_buf, tx_len);

	ret = pmic_glink_send(mca->client, &mca->tx_req, sizeof(mca->tx_req));
	if (ret) {
		spin_lock_irqsave(&mca->rx_lock, flags);
		mca->rpc_pending = false;
		spin_unlock_irqrestore(&mca->rx_lock, flags);
		mutex_unlock(&mca->rpc_lock);
		return ret;
	}

	left = wait_for_completion_timeout(&mca->rpc_ack, MCA_RPC_TIMEOUT);

	spin_lock_irqsave(&mca->rx_lock, flags);
	mca->rpc_pending = false;
	ready = mca->resp_ready;
	retcode = mca->resp_retcode;
	if (ready && !retcode && rx_buf && rx_len)
		memcpy(rx_buf, mca->resp_data, rx_len);
	spin_unlock_irqrestore(&mca->rx_lock, flags);

	mutex_unlock(&mca->rpc_lock);

	if (!left) {
		dev_warn_ratelimited(mca->dev,
				     "MCA RPC timeout (op=%u prop=0x%05x seq=%u)\n",
				     opcode, prop_id, seq);
		return -ETIMEDOUT;
	}
	if (!ready)
		return -ECONNRESET;
	if (retcode) {
		dev_dbg(mca->dev,
			"MCA RPC error (op=%u prop=0x%05x ret=%d)\n",
			opcode, prop_id, retcode);
		return retcode < 0 ? retcode : -EIO;
	}

	return 0;
}

static int xiaomi_mca_read_prop(struct xiaomi_mca *mca, u32 prop_id,
				void *buf, size_t len)
{
	return xiaomi_mca_rpc(mca, MCA_GLINK_OP_READ, prop_id,
			      NULL, 0, buf, len);
}

static int xiaomi_mca_write_prop(struct xiaomi_mca *mca, u32 prop_id,
				 const void *buf, size_t len)
{
	return xiaomi_mca_rpc(mca, MCA_GLINK_OP_WRITE, prop_id,
			      buf, len, NULL, 0);
}

static int xiaomi_mca_read_u32(struct xiaomi_mca *mca, u32 prop_id, u32 *val)
{
	__le32 raw = 0;
	int ret;

	ret = xiaomi_mca_read_prop(mca, prop_id, &raw, sizeof(raw));
	if (!ret)
		*val = le32_to_cpu(raw);
	return ret;
}

static int xiaomi_mca_read_u8(struct xiaomi_mca *mca, u32 prop_id, u8 *val)
{
	return xiaomi_mca_read_prop(mca, prop_id, val, sizeof(*val));
}

static int xiaomi_mca_write_u32(struct xiaomi_mca *mca, u32 prop_id, u32 val)
{
	__le32 raw = cpu_to_le32(val);

	return xiaomi_mca_write_prop(mca, prop_id, &raw, sizeof(raw));
}

static int xiaomi_mca_write_u8(struct xiaomi_mca *mca, u32 prop_id, u8 val)
{
	return xiaomi_mca_write_prop(mca, prop_id, &val, sizeof(val));
}

static void xiaomi_mca_callback(const void *data, size_t len, void *priv)
{
	struct xiaomi_mca *mca = priv;
	const struct pmic_glink_hdr *hdr = data;
	unsigned long flags;
	u32 type;

	if (len < sizeof(*hdr))
		return;

	type = le32_to_cpu(hdr->type);

	if (type == PMIC_GLINK_REQ_RESP) {
		const struct mca_glink_resp *resp = data;
		u32 prop_id, seq_num, opcode;

		if (len != sizeof(*resp)) {
			dev_warn_ratelimited(mca->dev,
					     "unexpected MCA resp length %zu\n", len);
			return;
		}

		prop_id = le32_to_cpu(resp->prop_id);
		seq_num = le32_to_cpu(resp->seq_num);
		opcode = le32_to_cpu(resp->hdr.opcode);

		spin_lock_irqsave(&mca->rx_lock, flags);
		if (mca->rpc_pending &&
		    seq_num == mca->pending_seq &&
		    prop_id == mca->pending_prop) {
			mca->resp_retcode = (s32)le32_to_cpu(resp->retcode);
			if (opcode == MCA_GLINK_OP_READ)
				memcpy(mca->resp_data, resp->data,
				       sizeof(mca->resp_data));
			mca->resp_ready = true;
			mca->rpc_pending = false;
			complete(&mca->rpc_ack);
		}
		spin_unlock_irqrestore(&mca->rx_lock, flags);
		return;
	}

	if (type == PMIC_GLINK_NOTIFY) {
		const struct mca_glink_notify *notif = data;
		size_t data_avail;
		unsigned int next;

		if (len < offsetof(struct mca_glink_notify, data))
			return;

		data_avail = min_t(size_t,
				   len - offsetof(struct mca_glink_notify, data),
				   sizeof(mca->notif_ring[0].data));

		spin_lock_irqsave(&mca->rx_lock, flags);
		if (!mca->detached) {
			next = (mca->notif_head + 1) & (MCA_NOTIFY_QUEUE_SIZE - 1);
			if (next != mca->notif_tail) {
				struct mca_notify_event *ev =
					&mca->notif_ring[mca->notif_head];

				ev->notif_id = le32_to_cpu(notif->notif_id);
				memset(ev->data, 0, sizeof(ev->data));
				if (data_avail)
					memcpy(ev->data, notif->data, data_avail);
				mca->notif_head = next;
				if (!mca->suspended)
					queue_work(mca->wq, &mca->notify_work);
			} else {
				dev_warn_ratelimited(mca->dev,
						     "MCA notify ring full, dropping id=%u\n",
						     le32_to_cpu(notif->notif_id));
			}
		}
		spin_unlock_irqrestore(&mca->rx_lock, flags);
	}
}

static void xiaomi_mca_pdr_notify(void *priv, int state)
{
	struct xiaomi_mca *mca = priv;
	unsigned long flags;
	bool up = (state == SERVREG_SERVICE_STATE_UP);

	spin_lock_irqsave(&mca->rx_lock, flags);
	mca->service_up = up;
	if (!up && mca->rpc_pending) {
		mca->rpc_pending = false;
		mca->resp_ready = false;
		complete(&mca->rpc_ack);
	}
	if (!mca->detached) {
		if (mca->suspended)
			mca->link_dirty = true;
		else
			queue_work(mca->wq, &mca->link_work);
	}
	spin_unlock_irqrestore(&mca->rx_lock, flags);
}

static void xiaomi_mca_sync_cached_locked(struct xiaomi_mca *mca)
{
	WRITE_ONCE(mca->cached_online, mca->usb_online ? 1 : 0);
	WRITE_ONCE(mca->cached_usb_type,
		   xiaomi_mca_to_psy_usb_type(mca->usb_real_type));
	WRITE_ONCE(mca->cached_vbus_uv, (int)(mca->bus_volt_mv * 1000U));
	WRITE_ONCE(mca->cached_ibus_ua, (int)(mca->bus_curr_ma * 1000U));
	WRITE_ONCE(mca->cached_icl_ua,
		   (int)((mca->applied_valid ? mca->applied_icl_ma : 500U) * 1000U));
	WRITE_ONCE(mca->cached_fv_uv,
		   (int)((mca->applied_valid ? mca->applied_fv_mv : mca->max_fv_mv) * 1000U));
	WRITE_ONCE(mca->cached_fcc_ua,
		   (int)((mca->applied_valid ? mca->applied_fcc_ma : 500U) * 1000U));
	WRITE_ONCE(mca->cached_behaviour, (int)mca->behaviour);
	WRITE_ONCE(mca->cached_start_thr, (int)mca->start_threshold);
	WRITE_ONCE(mca->cached_end_thr, (int)mca->end_threshold);
}

static void xiaomi_mca_reset_attach_state_locked(struct xiaomi_mca *mca)
{
	memset(mca->pdos, 0, sizeof(mca->pdos));
	mca->num_pdos = 0;
	mca->pdos_valid = false;
	mca->has_pd_9v = false;
	mca->pd_9v_pdo_ma = 0;
	mca->pd_5v_pdo_ma = 0;
	mca->pd_9v_active = false;
	mca->pd_9v_failed = false;
	mca->dry_run_pd9v_logged = false;
	mca->aicl_icl_ma = 0;
	mca->has_pps_apdo = false;
	mca->pps_apdo_min_mv = 0;
	mca->pps_apdo_max_mv = 0;
	mca->pps_apdo_max_ma = 0;
	mca->pps_active = false;
	mca->pps_failed = false;
	mca->pps_taper_done = false;
	mca->pps_cp_revert = false;
	mca->pps_ready_logged = false;
	mca->pps_ptf = 0;
	mca->pps_req_mv = 0;
	mca->pps_req_ma = 0;
	mca->pps_fsw_khz = 0;
	mca->pps_taper_cnt = 0;
	mca->pps_low_ibus_cnt = 0;
	mca->vbat_ovp_tripped = false;
	mca->warm_vbat_hold = false;
	mca->lpd_fault = false;
	mca->cc_short_fault = false;
	mca->applied_valid = false;
	mca->applied_dry_run = false;
	mca->raw_bus_volt = 0;
	mca->raw_bus_curr = 0;
	mca->bus_volt_mv = 0;
	mca->bus_curr_ma = 0;
	mca->usb_real_type = MCA_USB_TYPE_UNKNOWN;
}

static int xiaomi_mca_read_pdos_locked(struct xiaomi_mca *mca, bool ack_notif)
{
	struct mca_pdo raw[MCA_MAX_PDOS] = {};
	unsigned int i, valid = 0;
	u32 best_9v_ma = 0, best_5v_ma = 0;
	u32 best_pps_min_mv = 0, best_pps_max_mv = 0, best_pps_ma = 0;
	int ret;

	if (ack_notif) {
		ret = xiaomi_mca_write_u32(mca, MCA_PROP_PDOS, 1);
		if (ret)
			dev_dbg(mca->dev, "PDO refresh ack write failed: %d\n", ret);
	}

	ret = xiaomi_mca_read_prop(mca, MCA_PROP_PDOS, raw, sizeof(raw));
	if (ret)
		return ret;

	memcpy(mca->pdos, raw, sizeof(raw));
	for (i = 0; i < MCA_MAX_PDOS; i++) {
		u32 min_mv = le32_to_cpu(raw[i].min_mv);
		u32 max_mv = le32_to_cpu(raw[i].max_mv);
		u32 max_ma = le32_to_cpu(raw[i].max_ma);
		u32 ptype = le32_to_cpu(raw[i].type);

		if (!min_mv || !max_ma || max_mv < min_mv)
			continue;

		valid++;
		dev_dbg(mca->dev, "PDO[%u]: type=%u %u..%u mV %u mA\n",
			i, ptype, min_mv, max_mv, max_ma);

		if (ptype == MCA_PDO_TYPE_FIXED) {
			if (min_mv >= 8500 && min_mv <= 9500 &&
			    max_mv >= 8500 && max_mv <= 9500) {
				if (max_ma > best_9v_ma)
					best_9v_ma = max_ma;
			} else if (min_mv >= 4750 && min_mv <= 5250 &&
				   max_mv >= 4750 && max_mv <= 5250) {
				if (max_ma > best_5v_ma)
					best_5v_ma = max_ma;
			}
		} else if (ptype == MCA_PDO_TYPE_PPS) {
			if (min_mv <= MCA_PPS_APDO_MIN_COVER_MV &&
			    max_mv >= MCA_PPS_APDO_MAX_COVER_MV &&
			    max_ma >= MCA_PPS_APDO_MIN_CURR_MA) {
				bool prefer = (max_ma > best_pps_ma) ||
					      (max_ma == best_pps_ma &&
					       best_pps_max_mv > 11500 &&
					       max_mv <= 11500);
				if (prefer) {
					best_pps_min_mv = min_mv;
					best_pps_max_mv = max_mv;
					best_pps_ma = max_ma;
				}
			}
		}
	}

	mca->num_pdos = valid;
	mca->pdos_valid = (valid > 0);
	mca->has_pd_9v = (best_9v_ma > 0);
	mca->pd_9v_pdo_ma = best_9v_ma;
	mca->pd_5v_pdo_ma = best_5v_ma;
	mca->pd_9v_failed = false;

	mca->has_pps_apdo = (best_pps_ma > 0);
	mca->pps_apdo_min_mv = best_pps_min_mv;
	mca->pps_apdo_max_mv = best_pps_max_mv;
	mca->pps_apdo_max_ma = best_pps_ma;
	if (!mca->pps_active) {
		mca->pps_failed = false;
		mca->pps_ready_logged = false;
	}

	if (valid)
		dev_info(mca->dev,
			 "USB-PD source caps: %u PDOs (5V=%u mA, 9V=%s %u mA, PPS=%s %u..%u mV %u mA)\n",
			 valid, best_5v_ma,
			 mca->has_pd_9v ? "yes" : "no", best_9v_ma,
			 mca->has_pps_apdo ? "yes" : "no",
			 best_pps_min_mv, best_pps_max_mv, best_pps_ma);

	return 0;
}

static int xiaomi_mca_refresh_usb_telemetry_locked(struct xiaomi_mca *mca)
{
	u32 val;
	int ret;

	ret = xiaomi_mca_read_u32(mca, MCA_PROP_USB_ONLINE, &val);
	if (ret)
		return ret;
	mca->usb_online = !!val;

	if (!xiaomi_mca_read_u32(mca, MCA_PROP_USB_REAL_TYPE, &val))
		mca->usb_real_type = val;

	if (!xiaomi_mca_read_u32(mca, MCA_PROP_BUS_VOLT, &val)) {
		mca->raw_bus_volt = val;
		mca->bus_volt_mv = xiaomi_mca_raw_volt_to_mv(val);
	}

	if (!xiaomi_mca_read_u32(mca, MCA_PROP_BUS_CURR, &val)) {
		mca->raw_bus_curr = val;
		mca->bus_curr_ma = xiaomi_mca_raw_curr_to_ma(val);
	}

	if (!xiaomi_mca_read_u32(mca, MCA_PROP_CHG_STATUS, &val))
		mca->chg_status = val;

	xiaomi_mca_sync_cached_locked(mca);
	return 0;
}

/*
 * Stock qcom_subpmic_sync_cfg_work sequence run immediately on link UP so
 * SoCCP accepts charger current/voltage limits and reports OTG/CID state.
 */
static int xiaomi_mca_sync_cfg_locked(struct xiaomi_mca *mca)
{
	u8 cp_present = mca->cp ? 1 : 0;
	u8 eu_model = mca->eu_model ? 1 : 0;
	u32 boost_src = 0;
	u8 cid_cfg = 0;
	int ret;

	ret = xiaomi_mca_write_u8(mca, MCA_PROP_CP_PRESENT, cp_present);
	if (ret) {
		dev_warn(mca->dev, "sync_cfg: cp_present write failed: %d\n", ret);
		return ret;
	}

	ret = xiaomi_mca_read_u32(mca, MCA_PROP_BOOST_SOURCE, &boost_src);
	if (ret) {
		dev_warn(mca->dev, "sync_cfg: boost_source read failed: %d\n", ret);
		return ret;
	}
	mca->boost_source = boost_src;

	ret = xiaomi_mca_read_u8(mca, MCA_PROP_CID_CONFIG, &cid_cfg);
	if (ret) {
		dev_warn(mca->dev, "sync_cfg: cid_config read failed: %d\n", ret);
		return ret;
	}
	mca->cid_config = cid_cfg;

	ret = xiaomi_mca_write_u8(mca, MCA_PROP_EU_MODEL, eu_model);
	if (ret) {
		dev_warn(mca->dev, "sync_cfg: eu_model write failed: %d\n", ret);
		return ret;
	}

	return 0;
}

static int xiaomi_mca_drop_pd_to_5v_locked(struct xiaomi_mca *mca)
{
	int ret;

	if (!mca->pd_9v_active)
		return 0;

	if (READ_ONCE(read_only)) {
		dev_info(mca->dev, "[dry-run] would drop USB-PD back to 5000 mV\n");
		mca->pd_9v_active = false;
		return 0;
	}

	ret = xiaomi_mca_write_u32(mca, MCA_PROP_SET_FIXED_PD_VOLT, 5000);
	if (ret)
		dev_warn(mca->dev, "failed to restore 5 V PD: %d\n", ret);
	mca->pd_9v_active = false;
	mca->applied_valid = false;
	return ret;
}

static int xiaomi_mca_request_pd_9v_locked(struct xiaomi_mca *mca)
{
	unsigned int vusb_ovp_mv = 0;
	bool ovpgate_on = false;
	u32 raw_vbus = 0, vbus_mv = 0;
	int i, ret;

	if (!READ_ONCE(enable_pd_9v) || !mca->has_pd_9v || mca->pd_9v_failed ||
	    mca->otg_boost)
		return 0;

	if (mca->pd_9v_active && mca->bus_volt_mv >= MCA_PD_9V_VERIFY_MIN_MV)
		return 0;

	/*
	 * Mandatory safety gate: SC8585 OVPGATE sits in the USB VBUS path.
	 * Refuse 9 V PD unless SC8585 is bound, VUSB_OVP >= 14 V, and OVPGATE
	 * is conducting.
	 */
	if (!mca->cp) {
		dev_warn_once(mca->dev,
			      "SC8585 charge pump absent, keeping USB-PD at 5 V\n");
		return 0;
	}

	ret = sc8585_get_vusb_ovp_mv(mca->cp, &vusb_ovp_mv);
	if (ret || vusb_ovp_mv < MCA_MIN_SC8585_VUSB_OVP_MV) {
		dev_warn_ratelimited(mca->dev,
				     "SC8585 VUSB_OVP unsafe (%u mV, ret=%d), refusing 9 V PD\n",
				     vusb_ovp_mv, ret);
		return 0;
	}

	ret = sc8585_set_ovpgate(mca->cp, true);
	if (!ret)
		ret = sc8585_get_ovpgate(mca->cp, &ovpgate_on);
	if (ret || !ovpgate_on) {
		dev_warn_ratelimited(mca->dev,
				     "SC8585 OVPGATE not ready (on=%d, ret=%d), refusing 9 V PD\n",
				     ovpgate_on, ret);
		return 0;
	}

	if (READ_ONCE(read_only)) {
		if (!mca->dry_run_pd9v_logged) {
			dev_info(mca->dev,
				 "[dry-run] would request 9000 mV fixed PDO (SC8585 VUSB_OVP=%u mV OVPGATE=1)\n",
				 vusb_ovp_mv);
			mca->dry_run_pd9v_logged = true;
		}
		return 0;
	}
	mca->dry_run_pd9v_logged = false;

	/* Clamp ICL to 500 mA before voltage transition. */
	ret = xiaomi_mca_write_u32(mca, MCA_PROP_INPUT_CURRENT_LIMIT, 500);
	if (ret) {
		dev_warn(mca->dev, "failed to clamp ICL to 500 mA before 9 V PD: %d\n", ret);
		return ret;
	}
	mca->applied_icl_ma = 500;

	ret = xiaomi_mca_write_u32(mca, MCA_PROP_SET_FIXED_PD_VOLT, 9000);
	if (ret) {
		dev_warn(mca->dev, "9 V fixed PDO request failed: %d\n", ret);
		mca->pd_9v_failed = true;
		return ret;
	}

	for (i = 0; i < MCA_PD_9V_VERIFY_RETRIES; i++) {
		msleep(MCA_PD_9V_VERIFY_DELAY_MS);
		if (!xiaomi_mca_read_u32(mca, MCA_PROP_BUS_VOLT, &raw_vbus)) {
			mca->raw_bus_volt = raw_vbus;
			vbus_mv = xiaomi_mca_raw_volt_to_mv(raw_vbus);
			mca->bus_volt_mv = vbus_mv;
			if (vbus_mv >= MCA_PD_9V_VERIFY_MIN_MV) {
				mca->pd_9v_active = true;
				mca->applied_valid = false;
				dev_info(mca->dev,
					 "USB-PD 9 V active (VBUS=%u mV, raw=%u)\n",
					 vbus_mv, raw_vbus);
				return 0;
			}
		}
	}

	dev_warn(mca->dev,
		 "USB-PD 9 V did not settle (VBUS=%u mV), reverting to 5 V\n",
		 vbus_mv);
	xiaomi_mca_write_u32(mca, MCA_PROP_SET_FIXED_PD_VOLT, 5000);
	mca->pd_9v_active = false;
	mca->pd_9v_failed = true;
	return 0;
}

/*
 * EEA 6330 mAh ATL Si-C JEITA policy (2.0 C hysteresis on recovery).
 * Strictly caps FV <= 4500 mV (4060 mV at 48-55 C), cuts < 0 C or >= 55 C,
 * and never enables FFC 4570 mV in Phase 2A.
 */
static void xiaomi_mca_update_jeita_locked(struct xiaomi_mca *mca,
					   int temp_decidegc,
					   int vbat_mv,
					   bool *jeita_en,
					   u32 *jeita_fcc_ma,
					   u32 *jeita_fv_mv)
{
	enum mca_jeita_zone prev = mca->jeita_zone;
	enum mca_jeita_zone zone;

	/* First determine raw zone from temperature. */
	if (temp_decidegc < 0)
		zone = MCA_JEITA_COLD_STOP;
	else if (temp_decidegc < 30)
		zone = MCA_JEITA_COLD_LOW;
	else if (temp_decidegc < 80)
		zone = MCA_JEITA_COOL_1;
	else if (temp_decidegc < 130)
		zone = MCA_JEITA_COOL_2;
	else if (temp_decidegc < 180)
		zone = MCA_JEITA_COOL_3;
	else if (temp_decidegc < 480)
		zone = MCA_JEITA_NORMAL;
	else if (temp_decidegc < 550)
		zone = MCA_JEITA_WARM;
	else
		zone = MCA_JEITA_HOT_STOP;

	/* Apply 2.0 C hysteresis only when recovering toward NORMAL. */
	if (prev < MCA_JEITA_NORMAL && zone > prev) {
		switch (prev) {
		case MCA_JEITA_COLD_STOP:
			if (temp_decidegc < 20)
				zone = prev;
			break;
		case MCA_JEITA_COLD_LOW:
			if (temp_decidegc < 50)
				zone = prev;
			break;
		case MCA_JEITA_COOL_1:
			if (temp_decidegc < 100)
				zone = prev;
			break;
		case MCA_JEITA_COOL_2:
			if (temp_decidegc < 150)
				zone = prev;
			break;
		case MCA_JEITA_COOL_3:
			if (temp_decidegc < 200)
				zone = prev;
			break;
		default:
			break;
		}
	} else if (prev > MCA_JEITA_NORMAL && zone < prev) {
		switch (prev) {
		case MCA_JEITA_HOT_STOP:
			if (temp_decidegc > 530)
				zone = prev;
			break;
		case MCA_JEITA_WARM:
			if (temp_decidegc > 460)
				zone = prev;
			break;
		default:
			break;
		}
	}

	if (zone != prev) {
		dev_info(mca->dev, "JEITA zone %d -> %d (temp=%d.%d C, vbat=%d mV)\n",
			 prev, zone, temp_decidegc / 10, abs(temp_decidegc % 10),
			 vbat_mv);
		mca->jeita_zone = zone;
	}

	switch (zone) {
	case MCA_JEITA_COLD_STOP:
		*jeita_en = false;
		*jeita_fcc_ma = 0;
		*jeita_fv_mv = MCA_COLD_FV_MV;
		mca->warm_vbat_hold = false;
		break;
	case MCA_JEITA_COLD_LOW:
		*jeita_en = true;
		*jeita_fcc_ma = 370;
		*jeita_fv_mv = min(mca->max_fv_mv, MCA_HARD_MAX_FV_MV);
		mca->warm_vbat_hold = false;
		break;
	case MCA_JEITA_COOL_1:
		*jeita_en = true;
		*jeita_fcc_ma = vbat_mv >= 4200 ? 618 : 927;
		*jeita_fv_mv = min(mca->max_fv_mv, MCA_HARD_MAX_FV_MV);
		mca->warm_vbat_hold = false;
		break;
	case MCA_JEITA_COOL_2:
		*jeita_en = true;
		*jeita_fcc_ma = vbat_mv >= 4200 ? 1236 : 1854;
		*jeita_fv_mv = min(mca->max_fv_mv, MCA_HARD_MAX_FV_MV);
		mca->warm_vbat_hold = false;
		break;
	case MCA_JEITA_COOL_3:
		*jeita_en = true;
		*jeita_fcc_ma = vbat_mv >= 4200 ? 2472 : 3708;
		*jeita_fv_mv = min(mca->max_fv_mv, MCA_HARD_MAX_FV_MV);
		mca->warm_vbat_hold = false;
		break;
	case MCA_JEITA_NORMAL:
		*jeita_en = true;
		*jeita_fcc_ma = MCA_HARD_MAX_FCC_MA;
		*jeita_fv_mv = min(mca->max_fv_mv, MCA_HARD_MAX_FV_MV);
		mca->warm_vbat_hold = false;
		break;
	case MCA_JEITA_WARM:
		if (vbat_mv >= (int)MCA_WARM_FV_MV)
			mca->warm_vbat_hold = true;
		else if (vbat_mv <= (int)MCA_WARM_RECHARGE_MV)
			mca->warm_vbat_hold = false;
		*jeita_en = !mca->warm_vbat_hold;
		*jeita_fcc_ma = 3090;
		*jeita_fv_mv = MCA_WARM_FV_MV;
		break;
	case MCA_JEITA_HOT_STOP:
	default:
		*jeita_en = false;
		*jeita_fcc_ma = 0;
		*jeita_fv_mv = MCA_WARM_FV_MV;
		mca->warm_vbat_hold = false;
		break;
	}

	/* Software VBAT OVP kill switch (> 4540 mV). */
	if (vbat_mv > (int)MCA_SW_VBAT_OVP_MV) {
		if (!mca->vbat_ovp_tripped)
			dev_err(mca->dev,
				"SW VBAT OVP tripped (%d mV > %u mV), disabling charging\n",
				vbat_mv, MCA_SW_VBAT_OVP_MV);
		mca->vbat_ovp_tripped = true;
	} else if (mca->vbat_ovp_tripped &&
		   vbat_mv <= (int)MCA_SW_VBAT_OVP_RECOVER_MV) {
		dev_info(mca->dev,
			 "SW VBAT OVP cleared (%d mV <= %u mV)\n",
			 vbat_mv, MCA_SW_VBAT_OVP_RECOVER_MV);
		mca->vbat_ovp_tripped = false;
	}

	if (mca->vbat_ovp_tripped)
		*jeita_en = false;
}

static void xiaomi_mca_update_soc_threshold_locked(struct xiaomi_mca *mca,
						   int soc)
{
	unsigned int start = mca->start_threshold;
	unsigned int end = mca->end_threshold;
	unsigned int resume;
	bool hold = mca->soc_limit_holding;

	if (end >= 100U) {
		hold = false;
	} else if (soc >= 0) {
		if (start > 0 && start < end)
			resume = start;
		else
			resume = end > MCA_CHARGE_CTRL_DELTA_SOC ?
				 end - MCA_CHARGE_CTRL_DELTA_SOC : 0;

		if ((unsigned int)soc >= end)
			hold = true;
		else if ((unsigned int)soc < resume)
			hold = false;
	}

	if (hold != mca->soc_limit_holding) {
		dev_info(mca->dev, "charge limit %s at %d%% (start=%u%% end=%u%%)\n",
			 hold ? "holding" : "resuming", soc, start, end);
		mca->soc_limit_holding = hold;
	}
}

/*
 * A held charge (inhibit-charge bypass or charge limit) keeps the system on
 * USB power only while the charger covers the load. If a heavy load on a weak
 * charger drains the battery below charge_hold_floor, temporarily resume
 * charging until the level climbs MCA_CHARGE_HOLD_FLOOR_MARGIN above the floor.
 */
static void xiaomi_mca_update_hold_floor_locked(struct xiaomi_mca *mca,
						int soc)
{
	unsigned int floor = charge_hold_floor;
	unsigned int resume = floor + MCA_CHARGE_HOLD_FLOOR_MARGIN;
	bool want_hold = (mca->behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) ||
			 mca->soc_limit_holding;
	bool low = mca->hold_floor_low;

	if (!want_hold || !floor) {
		low = false;
	} else if (soc >= 0) {
		if ((unsigned int)soc < floor)
			low = true;
		else if ((unsigned int)soc >= resume)
			low = false;
	}

	if (low != mca->hold_floor_low) {
		dev_info(mca->dev,
			 "charge hold %s at %d%% (floor=%u%%, resume=%u%%)\n",
			 low ? "released below safety floor" : "re-engaged",
			 soc, floor, resume);
		mca->hold_floor_low = low;
	}
}

static u32 xiaomi_mca_cooling_icl_ma_locked(struct xiaomi_mca *mca)
{
	if (!mca->cooling_state || !mca->cooling_num_levels)
		return UINT_MAX;
	if (mca->cooling_state > mca->cooling_num_levels)
		return 0;
	return mca->cooling_levels_ua[mca->cooling_state - 1] / 1000U;
}

static int xiaomi_mca_apply_hw_locked(struct xiaomi_mca *mca,
				      bool input_suspend,
				      bool chg_en,
				      u32 fv_mv,
				      u32 iterm_ma,
				      u32 fcc_ma,
				      u32 icl_ma)
{
	bool dry_run = READ_ONCE(read_only);
	bool force_hw;
	int ret = 0;

	/* Hard driver clamp on every actuation path. */
	fv_mv = clamp(fv_mv, 3800U, MCA_HARD_MAX_FV_MV);
	fcc_ma = min(fcc_ma, MCA_HARD_MAX_FCC_MA);
	icl_ma = min(icl_ma, MCA_HARD_MAX_PD_9V_ICL_MA);

	if (mca->applied_valid &&
	    mca->applied_dry_run == dry_run &&
	    mca->applied_input_suspend == input_suspend &&
	    mca->applied_chg_en == chg_en &&
	    mca->applied_fv_mv == fv_mv &&
	    mca->applied_iterm_ma == iterm_ma &&
	    mca->applied_fcc_ma == fcc_ma &&
	    mca->applied_icl_ma == icl_ma)
		return 0;

	if (dry_run) {
		dev_info(mca->dev,
			 "[dry-run] would apply: suspend=%d chg_en=%d FV=%u mV ITERM=%u mA FCC=%u mA ICL=%u mA\n",
			 input_suspend, chg_en, fv_mv, iterm_ma, fcc_ma, icl_ma);
		mca->applied_valid = true;
		mca->applied_dry_run = true;
		mca->applied_input_suspend = input_suspend;
		mca->applied_chg_en = chg_en;
		mca->applied_fv_mv = fv_mv;
		mca->applied_iterm_ma = iterm_ma;
		mca->applied_fcc_ma = fcc_ma;
		mca->applied_icl_ma = icl_ma;
		xiaomi_mca_sync_cached_locked(mca);
		return 0;
	}

	/*
	 * Force full hardware write on first real apply or after transitioning
	 * out of read_only=1 dry-run mode at runtime.
	 */
	force_hw = !mca->applied_valid || mca->applied_dry_run;

	if (force_hw) {
		ret = xiaomi_mca_write_u8(mca, MCA_PROP_AICL_ENABLE, 1);
		if (ret)
			dev_dbg(mca->dev, "AICL enable write returned %d\n", ret);
	}

	/*
	 * Safe actuation order:
	 * - When suspending or disabling charge, apply disable writes first.
	 * - When enabling, program FV/ITERM/FCC/ICL before releasing suspend
	 *   and enabling charge.
	 */
	if (input_suspend && (force_hw || !mca->applied_input_suspend)) {
		ret = xiaomi_mca_write_u8(mca, MCA_PROP_INPUT_SUSPEND, 1);
		if (ret)
			return ret;
	}
	if (!chg_en && (force_hw || mca->applied_chg_en)) {
		ret = xiaomi_mca_write_u8(mca, MCA_PROP_ENABLE_CHARGING, 0);
		if (ret)
			return ret;
	}

	if (force_hw || mca->applied_fv_mv != fv_mv) {
		ret = xiaomi_mca_write_u32(mca, MCA_PROP_TERM_VOLT, fv_mv);
		if (ret)
			return ret;
	}
	if (force_hw || mca->applied_iterm_ma != iterm_ma) {
		ret = xiaomi_mca_write_u32(mca, MCA_PROP_TERM_CURRENT, iterm_ma);
		if (ret)
			return ret;
	}
	if (force_hw || mca->applied_fcc_ma != fcc_ma) {
		ret = xiaomi_mca_write_u32(mca, MCA_PROP_CHARGE_CURRENT, fcc_ma);
		if (ret)
			return ret;
	}
	if (force_hw || mca->applied_icl_ma != icl_ma) {
		ret = xiaomi_mca_write_u32(mca, MCA_PROP_INPUT_CURRENT_LIMIT, icl_ma);
		if (ret)
			return ret;
	}

	if (!input_suspend && (force_hw || mca->applied_input_suspend)) {
		ret = xiaomi_mca_write_u8(mca, MCA_PROP_INPUT_SUSPEND, 0);
		if (ret)
			return ret;
	}
	if (chg_en && (force_hw || !mca->applied_chg_en)) {
		ret = xiaomi_mca_write_u8(mca, MCA_PROP_ENABLE_CHARGING, 1);
		if (ret)
			return ret;
	}

	mca->applied_valid = true;
	mca->applied_dry_run = false;
	mca->applied_input_suspend = input_suspend;
	mca->applied_chg_en = chg_en;
	mca->applied_fv_mv = fv_mv;
	mca->applied_iterm_ma = iterm_ma;
	mca->applied_fcc_ma = fcc_ma;
	mca->applied_icl_ma = icl_ma;
	xiaomi_mca_sync_cached_locked(mca);

	dev_dbg(mca->dev,
		"applied: suspend=%d chg_en=%d FV=%u mV ITERM=%u mA FCC=%u mA ICL=%u mA\n",
		input_suspend, chg_en, fv_mv, iterm_ma, fcc_ma, icl_ma);

	return 0;
}

static bool xiaomi_mca_read_gauge_telemetry(struct xiaomi_mca *mca,
					    int *vbat_mv,
					    int *temp_decidegc,
					    int *soc,
					    int *ibat_ma,
					    bool *ibat_ok)
{
	union power_supply_propval val;
	bool ok = true;

	if (!power_supply_get_property(mca->gauge, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val))
		*vbat_mv = val.intval / 1000;
	else
		ok = false;

	if (!power_supply_get_property(mca->gauge, POWER_SUPPLY_PROP_TEMP, &val))
		*temp_decidegc = val.intval;
	else
		ok = false;

	if (!power_supply_get_property(mca->gauge, POWER_SUPPLY_PROP_CAPACITY, &val))
		*soc = val.intval;
	else
		*soc = -1;

	if (!power_supply_get_property(mca->gauge, POWER_SUPPLY_PROP_CURRENT_NOW, &val)) {
		*ibat_ma = val.intval / 1000;
		*ibat_ok = true;
	} else {
		*ibat_ma = 0;
		*ibat_ok = false;
	}

	return ok;
}

static bool xiaomi_mca_is_active(struct xiaomi_mca *mca)
{
	unsigned long flags;
	bool active;

	spin_lock_irqsave(&mca->rx_lock, flags);
	active = mca->service_up && !mca->detached && !mca->suspended;
	spin_unlock_irqrestore(&mca->rx_lock, flags);
	return active;
}

/*
 * Send a standard USB-PD PPS Request over MCA_PROP_SELECT_PPS_PDO (0x2101a).
 * Wire format verified against qcom_adsp_pd_protocol.ko:
 *   bits [31:16] = voltage / 20 mV, bits [15:0] = current / 50 mA.
 */
static int xiaomi_mca_request_pps_pdo_locked(struct xiaomi_mca *mca,
					     u32 volt_mv, u32 curr_ma)
{
	u32 packed;
	int ret;

	volt_mv = rounddown(volt_mv, 20U);
	curr_ma = rounddown(curr_ma, 50U);
	packed = ((volt_mv / 20U) << 16) | (curr_ma / 50U);

	ret = xiaomi_mca_write_u32(mca, MCA_PROP_SELECT_PPS_PDO, packed);
	if (!ret) {
		mca->pps_req_mv = volt_mv;
		mca->pps_req_ma = curr_ma;
		mca->pps_last_req_jiffies = jiffies;
	}
	return ret;
}

static void xiaomi_mca_pps_stop_locked(struct xiaomi_mca *mca,
				       const char *reason,
				       bool mark_failed)
{
	bool was_active = mca->pps_active;
	bool link_ok;
	unsigned long flags;
	u32 fallback_mv, raw_vbus = 0, vbus_mv = 0;
	int i, ret;

	cancel_delayed_work(&mca->pps_work);

	if (mca->cp) {
		ret = sc8585_set_charging(mca->cp, false);
		if (ret)
			dev_err(mca->dev, "failed to disable SC8585 CHG_EN: %d\n", ret);
		sc8585_set_busucp(mca->cp, true);
		sc8585_set_fsw(mca->cp, 0);
		sc8585_set_adc_enable(mca->cp, false);
	}

	spin_lock_irqsave(&mca->rx_lock, flags);
	link_ok = mca->service_up && !mca->detached;
	spin_unlock_irqrestore(&mca->rx_lock, flags);

	if (link_ok && !READ_ONCE(read_only)) {
		bool allow_9v = mca->usb_online && mca->has_pd_9v &&
				READ_ONCE(enable_pd_9v) && !mca->otg_boost &&
				!mca->lpd_fault && !mca->cc_short_fault &&
				mca->behaviour != POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;

		fallback_mv = allow_9v ? 9000U : 5000U;
		ret = xiaomi_mca_write_u32(mca, MCA_PROP_SET_FIXED_PD_VOLT,
					   fallback_mv);
		if (ret)
			dev_warn(mca->dev,
				 "PPS stop: failed to restore %u mV fixed PD: %d\n",
				 fallback_mv, ret);

		for (i = 0; i < 3; i++) {
			msleep(150);
			if (!xiaomi_mca_read_u32(mca, MCA_PROP_BUS_VOLT, &raw_vbus)) {
				vbus_mv = xiaomi_mca_raw_volt_to_mv(raw_vbus);
				mca->raw_bus_volt = raw_vbus;
				mca->bus_volt_mv = vbus_mv;
				if (vbus_mv <= 10500U)
					break;
			}
		}

		/* Restore PMIH0108 buck input path; policy_work reprograms limits. */
		xiaomi_mca_write_u8(mca, MCA_PROP_INPUT_SUSPEND, 0);
	}

	mca->pps_active = false;
	mca->pps_req_mv = 0;
	mca->pps_req_ma = 0;
	mca->pps_fsw_khz = 0;
	mca->pps_taper_cnt = 0;
	mca->pps_low_ibus_cnt = 0;
	mca->pd_9v_active = false;
	mca->applied_valid = false;
	if (mark_failed)
		mca->pps_failed = true;
	xiaomi_mca_sync_cached_locked(mca);

	if (was_active)
		dev_info(mca->dev, "USB-PD PPS 2:1 direct charge stopped: %s\n",
			 reason);
	else
		dev_warn(mca->dev, "USB-PD PPS 2:1 start aborted: %s\n", reason);
}

static bool xiaomi_mca_can_start_pps_locked(struct xiaomi_mca *mca,
					    bool telemetry_ok,
					    bool ibat_ok,
					    bool chg_en,
					    bool input_suspend,
					    int vbat_mv,
					    int temp_decidegc,
					    int soc)
{
	if (!mca->cp || !mca->usb_online || !mca->has_pps_apdo ||
	    !xiaomi_mca_is_pd_type(mca->usb_real_type))
		return false;

	if (!READ_ONCE(pps_direct)) {
		mca->pps_failed = false;
		mca->pps_taper_done = false;
		if (!mca->pps_ready_logged) {
			dev_info(mca->dev,
				 "USB-PD PPS APDO ready (%u..%u mV %u mA); enable via pps_direct=1\n",
				 mca->pps_apdo_min_mv, mca->pps_apdo_max_mv,
				 mca->pps_apdo_max_ma);
			mca->pps_ready_logged = true;
		}
		return false;
	}

	if (READ_ONCE(read_only))
		return false;

	if (mca->pps_active || mca->pps_failed || mca->pps_taper_done ||
	    mca->pps_cp_revert || mca->pps_ptf >= MCA_PPS_PTF_OVERTEMP)
		return false;

	if (!chg_en || input_suspend || mca->otg_boost || mca->lpd_fault ||
	    mca->cc_short_fault || mca->vbat_ovp_tripped ||
	    mca->behaviour != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO ||
	    mca->soc_limit_holding || mca->cooling_state > 0 ||
	    mca->user_icl_ma > 0)
		return false;

	if (!telemetry_ok || !ibat_ok)
		return false;

	if (temp_decidegc < 130 || temp_decidegc >= 480)
		return false;

	if (vbat_mv < MCA_PPS_START_VBAT_MIN_MV ||
	    vbat_mv > MCA_PPS_START_VBAT_MAX_MV)
		return false;

	if (soc >= MCA_PPS_START_MAX_SOC)
		return false;

	return true;
}

/*
 * Standard USB-PD PPS + SC8585 2:1 open-path sequence verified against stock
 * mca_strategy_quickchg.ko (mca_quick_charge_open_path) and sc8581.ko.
 */
static bool xiaomi_mca_pps_start_locked(struct xiaomi_mca *mca)
{
	struct sc8585_sample sample = {};
	unsigned int vusb_ovp_mv = 0;
	bool ovpgate_on = false;
	u32 min_req_mv, max_req_mv, req_mv, req_ma;
	u32 vbus_mv = 0, vbat_mv = 0;
	int ibus_ma = 0;
	unsigned long flags;
	int i, ret;

	ret = sc8585_get_vusb_ovp_mv(mca->cp, &vusb_ovp_mv);
	if (ret || vusb_ovp_mv < MCA_MIN_SC8585_VUSB_OVP_MV) {
		dev_warn(mca->dev,
			 "PPS start refused: SC8585 VUSB_OVP unsafe (%u mV, ret=%d)\n",
			 vusb_ovp_mv, ret);
		mca->pps_failed = true;
		return false;
	}

	ret = sc8585_set_ovpgate(mca->cp, true);
	if (!ret)
		ret = sc8585_get_ovpgate(mca->cp, &ovpgate_on);
	if (ret || !ovpgate_on) {
		dev_warn(mca->dev,
			 "PPS start refused: SC8585 OVPGATE not ready (on=%d, ret=%d)\n",
			 ovpgate_on, ret);
		mca->pps_failed = true;
		return false;
	}

	ret = sc8585_set_adc_enable(mca->cp, true);
	if (ret)
		goto fail;
	usleep_range(20000, 25000);

	ret = sc8585_read_telemetry(mca->cp, &sample);
	if (ret)
		goto fail;
	if (sample.tdie_decidegc >= MCA_PPS_TDIE_START_MAX_DECIC) {
		dev_info(mca->dev,
			 "PPS start deferred: SC8585 TDIE=%d.%d C too warm\n",
			 sample.tdie_decidegc / 10, abs(sample.tdie_decidegc % 10));
		sc8585_set_adc_enable(mca->cp, false);
		return false;
	}

	ret = sc8585_set_mode(mca->cp, SC8585_MODE_2_1);
	if (ret)
		goto fail;

	ret = sc8585_set_fsw(mca->cp, MCA_PPS_FSW_START_KHZ);
	if (ret)
		goto fail;

	/* Disable IBUS_UCP during soft-start until charge pump conducts. */
	ret = sc8585_set_busucp(mca->cp, false);
	if (ret)
		goto fail;

	/* Clamp buck ICL to 100 mA during PPS ramp (matches stock open_path). */
	ret = xiaomi_mca_write_u32(mca, MCA_PROP_INPUT_CURRENT_LIMIT, 100);
	if (ret)
		goto fail;
	msleep(300);

	if (!xiaomi_mca_is_active(mca))
		goto fail_abort;

	ret = sc8585_read_telemetry(mca->cp, &sample);
	if (ret)
		goto fail;

	vbat_mv = (u32)(sample.vbat_uv / 1000);
	if (vbat_mv < MCA_PPS_START_VBAT_MIN_MV ||
	    vbat_mv > MCA_PPS_START_VBAT_MAX_MV + 30) {
		xiaomi_mca_pps_stop_locked(mca, "SC8585 VBAT out of start window", true);
		return false;
	}

	min_req_mv = max(mca->pps_apdo_min_mv, MCA_PPS_MIN_REQ_MV);
	max_req_mv = min(mca->pps_apdo_max_mv, MCA_PPS_MAX_REQ_MV);
	if (max_req_mv <= min_req_mv) {
		xiaomi_mca_pps_stop_locked(mca, "invalid PPS APDO voltage window", true);
		return false;
	}

	req_mv = clamp(rounddown(2U * vbat_mv + 300U, 20U), min_req_mv, max_req_mv);
	req_ma = clamp(rounddown(min(2000U, mca->pps_apdo_max_ma), 50U),
		       1000U, 2000U);

	ret = xiaomi_mca_request_pps_pdo_locked(mca, req_mv, req_ma);
	if (ret)
		goto fail;
	msleep(300);

	/* Pre-match VBUS to 2 * VBAT + 300 mV before enabling SC8585 CHG_EN. */
	for (i = 0; i < 15; i++) {
		if (!xiaomi_mca_is_active(mca) || mca->pps_cp_revert)
			goto fail_abort;

		ret = sc8585_read_telemetry(mca->cp, &sample);
		if (ret)
			goto fail;

		vbus_mv = (u32)(sample.vbus_uv / 1000);
		vbat_mv = (u32)(sample.vbat_uv / 1000);
		if (vbus_mv >= req_mv - 50U && vbus_mv <= req_mv + 200U &&
		    vbus_mv >= 2U * vbat_mv + 150U &&
		    vbus_mv <= 2U * vbat_mv + 650U)
			break;

		if (vbus_mv < req_mv - 50U || vbus_mv < 2U * vbat_mv + 150U)
			req_mv = min(req_mv + 40U, max_req_mv);
		else
			req_mv = (req_mv > min_req_mv + 40U) ? req_mv - 40U : min_req_mv;

		ret = xiaomi_mca_request_pps_pdo_locked(mca, req_mv, req_ma);
		if (ret)
			goto fail;
		msleep(300);
	}
	if (i == 15) {
		xiaomi_mca_pps_stop_locked(mca, "PPS VBUS pre-match timed out", true);
		return false;
	}

	/* Enable SC8585 charge pump switching and verify open path. */
	ret = sc8585_set_charging(mca->cp, true);
	if (ret)
		goto fail;
	msleep(300);

	for (i = 0; i < 10; i++) {
		u32 faults;

		if (!xiaomi_mca_is_active(mca) || mca->pps_cp_revert)
			goto fail_abort;

		faults = sc8585_get_and_clear_faults(mca->cp);
		if (faults & SC8585_FAULT_HARD_MASK) {
			dev_warn(mca->dev, "PPS open-path SC8585 fault 0x%x\n", faults);
			xiaomi_mca_pps_stop_locked(mca, "SC8585 fault during start", true);
			return false;
		}

		ret = sc8585_read_telemetry(mca->cp, &sample);
		if (ret)
			goto fail;

		vbus_mv = (u32)(sample.vbus_uv / 1000);
		vbat_mv = (u32)(sample.vbat_uv / 1000);
		ibus_ma = sample.ibus_ua / 1000;

		if (vbat_mv > MCA_HARD_MAX_FV_MV ||
		    vbus_mv > MCA_PPS_HARD_VBUS_MAX_MV ||
		    sample.tdie_decidegc >= MCA_PPS_TDIE_CUTOFF_DECIC) {
			xiaomi_mca_pps_stop_locked(mca, "safety limit hit during start", true);
			return false;
		}

		if (sample.charging && ibus_ma >= MCA_PPS_OPEN_PATH_IBUS_MA)
			break;

		if (!sample.charging) {
			req_mv = clamp(rounddown(max(req_mv + 40U, 2U * vbat_mv + 300U), 20U),
				       min_req_mv, max_req_mv);
			ret = xiaomi_mca_request_pps_pdo_locked(mca, req_mv, req_ma);
			if (ret)
				goto fail;
			msleep(200);
			ret = sc8585_set_charging(mca->cp, true);
			if (ret)
				goto fail;
			msleep(300);
		} else {
			req_mv = min(req_mv + 40U, max_req_mv);
			ret = xiaomi_mca_request_pps_pdo_locked(mca, req_mv, req_ma);
			if (ret)
				goto fail;
			msleep(200);
		}
	}
	if (i == 10) {
		xiaomi_mca_pps_stop_locked(mca, "SC8585 open-path current not reached", true);
		return false;
	}

	/* Path open: re-enable IBUS_UCP and suspend buck input so SC8585 carries load. */
	ret = sc8585_set_busucp(mca->cp, true);
	if (ret)
		goto fail;

	ret = xiaomi_mca_write_u8(mca, MCA_PROP_INPUT_SUSPEND, 1);
	if (ret)
		goto fail;

	mca->pps_active = true;
	mca->pd_9v_active = false;
	mca->applied_valid = false;
	mca->pps_fsw_khz = MCA_PPS_FSW_START_KHZ;
	mca->pps_taper_cnt = 0;
	mca->pps_low_ibus_cnt = 0;
	mca->bus_volt_mv = vbus_mv;
	mca->bus_curr_ma = ibus_ma > 0 ? (u32)ibus_ma : 0;
	xiaomi_mca_sync_cached_locked(mca);

	dev_info(mca->dev,
		 "USB-PD PPS 2:1 direct charge active (req=%u mV/%u mA, VBUS=%u mV, IBUS=%d mA, VBAT=%u mV, TDIE=%d.%d C)\n",
		 mca->pps_req_mv, mca->pps_req_ma, vbus_mv, ibus_ma, vbat_mv,
		 sample.tdie_decidegc / 10, abs(sample.tdie_decidegc % 10));

	spin_lock_irqsave(&mca->rx_lock, flags);
	if (mca->service_up && !mca->detached && !mca->suspended)
		mod_delayed_work(mca->wq, &mca->pps_work,
				 msecs_to_jiffies(MCA_PPS_POLL_MS));
	spin_unlock_irqrestore(&mca->rx_lock, flags);

	return true;

fail_abort:
	xiaomi_mca_pps_stop_locked(mca, "interrupted", false);
	return false;
fail:
	xiaomi_mca_pps_stop_locked(mca, "hardware/RPC error", true);
	return false;
}

static void xiaomi_mca_pps_work(struct work_struct *work)
{
	struct xiaomi_mca *mca = container_of(to_delayed_work(work),
					      struct xiaomi_mca, pps_work);
	struct sc8585_sample sample = {};
	int vbat_mv = 0, temp_decidegc = 250, soc = -1, ibat_ma = 0;
	int eff_vbat_mv, ibus_ma;
	u32 vbus_mv, faults, max_ibus_ma, target_ibus, target_ibat;
	u32 fv_target_mv, min_req_mv, max_req_mv, new_mv, req_ma;
	u32 jeita_fcc_ma = 0, jeita_fv_mv = MCA_HARD_MAX_FV_MV;
	bool gauge_ok, ibat_ok = false, jeita_en = false, need_policy = false;
	unsigned long flags;
	int ret;

	if (!xiaomi_mca_is_active(mca))
		return;

	/* Read fuel gauge over I2C BEFORE taking mca->lock (no lock inversion). */
	gauge_ok = xiaomi_mca_read_gauge_telemetry(mca, &vbat_mv,
						   &temp_decidegc, &soc,
						   &ibat_ma, &ibat_ok);

	mutex_lock(&mca->lock);

	if (!mca->pps_active) {
		mutex_unlock(&mca->lock);
		return;
	}

	if (!READ_ONCE(pps_direct) || READ_ONCE(read_only) ||
	    !mca->usb_online || !mca->cp) {
		xiaomi_mca_pps_stop_locked(mca, "disabled or disconnected", false);
		need_policy = true;
		goto out_unlock;
	}

	if (!gauge_ok || !ibat_ok) {
		xiaomi_mca_pps_stop_locked(mca, "fuel gauge telemetry unavailable", false);
		need_policy = true;
		goto out_unlock;
	}

	xiaomi_mca_update_jeita_locked(mca, temp_decidegc, vbat_mv,
				       &jeita_en, &jeita_fcc_ma, &jeita_fv_mv);
	xiaomi_mca_update_soc_threshold_locked(mca, soc);
	xiaomi_mca_update_hold_floor_locked(mca, soc);

	if (!jeita_en || mca->vbat_ovp_tripped || mca->otg_boost ||
	    mca->lpd_fault || mca->cc_short_fault || mca->pps_cp_revert ||
	    mca->pps_ptf >= MCA_PPS_PTF_OVERTEMP ||
	    mca->behaviour != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO ||
	    mca->soc_limit_holding || mca->cooling_state > 0 ||
	    mca->user_icl_ma > 0 || temp_decidegc < 130 ||
	    temp_decidegc >= 480) {
		xiaomi_mca_pps_stop_locked(mca, "policy/thermal/JEITA exit", false);
		need_policy = true;
		goto out_unlock;
	}

	faults = sc8585_get_and_clear_faults(mca->cp);
	if (faults & SC8585_FAULT_HARD_MASK) {
		dev_err(mca->dev, "PPS servo SC8585 hard fault 0x%x\n", faults);
		xiaomi_mca_pps_stop_locked(mca, "SC8585 hard fault", true);
		if (faults & SC8585_FAULT_POR)
			sc8585_set_mode(mca->cp, SC8585_MODE_2_1);
		need_policy = true;
		goto out_unlock;
	}

	ret = sc8585_read_telemetry(mca->cp, &sample);
	if (ret) {
		xiaomi_mca_pps_stop_locked(mca, "SC8585 telemetry read failed", true);
		need_policy = true;
		goto out_unlock;
	}

	vbus_mv = (u32)(sample.vbus_uv / 1000);
	ibus_ma = sample.ibus_ua / 1000;
	eff_vbat_mv = max(vbat_mv, sample.vbat_uv / 1000);

	if (!sample.charging || (faults & SC8585_FAULT_IBUS_UCP)) {
		if (eff_vbat_mv >= MCA_PPS_TAPER_VBAT_MV - 30) {
			mca->pps_taper_done = true;
			xiaomi_mca_pps_stop_locked(mca,
						   "SC8585 UCP near CV, handoff to buck",
						   false);
		} else {
			xiaomi_mca_pps_stop_locked(mca, "SC8585 stopped switching", true);
		}
		need_policy = true;
		goto out_unlock;
	}

	mca->bus_volt_mv = vbus_mv;
	mca->bus_curr_ma = ibus_ma > 0 ? (u32)ibus_ma : 0;
	xiaomi_mca_sync_cached_locked(mca);

	/* Hard hardware/software safety cutoffs. */
	if (eff_vbat_mv > MCA_PPS_HARD_VBAT_KILL_MV ||
	    vbus_mv > MCA_PPS_HARD_VBUS_MAX_MV ||
	    vbus_mv < MCA_PPS_HARD_VBUS_MIN_MV ||
	    ibus_ma > MCA_PPS_HARD_IBUS_KILL_MA ||
	    sample.tdie_decidegc >= MCA_PPS_TDIE_CUTOFF_DECIC) {
		dev_warn(mca->dev,
			 "PPS hard cutoff: vbat=%d vbus=%u ibus=%d tdie=%d.%d C\n",
			 eff_vbat_mv, vbus_mv, ibus_ma,
			 sample.tdie_decidegc / 10, abs(sample.tdie_decidegc % 10));
		xiaomi_mca_pps_stop_locked(mca, "hard safety cutoff", true);
		need_policy = true;
		goto out_unlock;
	}

	/* Clean CV taper handoff back to 9 V buck for final termination. */
	if (eff_vbat_mv >= MCA_PPS_TAPER_VBAT_MV &&
	    (ibat_ma < MCA_PPS_TAPER_IBAT_MA || ibus_ma < MCA_PPS_TAPER_IBUS_MA)) {
		if (++mca->pps_taper_cnt >= MCA_PPS_TAPER_TICKS) {
			mca->pps_taper_done = true;
			xiaomi_mca_pps_stop_locked(mca,
						   "CV taper complete, handoff to buck",
						   false);
			need_policy = true;
			goto out_unlock;
		}
	} else {
		mca->pps_taper_cnt = 0;
	}

	if (ibus_ma < MCA_PPS_LOW_IBUS_MA) {
		if (++mca->pps_low_ibus_cnt >= MCA_PPS_LOW_IBUS_TICKS) {
			xiaomi_mca_pps_stop_locked(mca, "sustained low IBUS", false);
			need_policy = true;
			goto out_unlock;
		}
	} else {
		mca->pps_low_ibus_cnt = 0;
	}

	/* Conservative temperature-stepped 2:1 current envelope. */
	max_ibus_ma = clamp(READ_ONCE(pps_max_ibus_ma),
			    MCA_PPS_HARD_MIN_IBUS_MA, MCA_PPS_HARD_MAX_IBUS_MA);
	max_ibus_ma = min(max_ibus_ma, mca->pps_apdo_max_ma);

	if (temp_decidegc < 180) {
		target_ibat = 3600;
		target_ibus = 1800;
	} else if (temp_decidegc < 230) {
		target_ibat = 6400;
		target_ibus = 3200;
	} else if (temp_decidegc < 420) {
		target_ibat = 9000;
		target_ibus = 4500;
	} else if (temp_decidegc < 450) {
		target_ibat = 6000;
		target_ibus = 3000;
	} else {
		target_ibat = 4000;
		target_ibus = 2000;
	}

	if (sample.tdie_decidegc >= MCA_PPS_TDIE_DERATE_DECIC) {
		target_ibus = min(target_ibus, 2000U);
		target_ibat = min(target_ibat, 4000U);
	}
	if (mca->pps_ptf >= MCA_PPS_PTF_WARNING) {
		target_ibus = min(target_ibus, 2000U);
		target_ibat = min(target_ibat, 4000U);
	}
	target_ibus = min(target_ibus, max_ibus_ma);
	target_ibat = min(target_ibat, target_ibus * 2U);

	/* Tune SC8585 switching frequency for efficiency at low/high current. */
	if (ibat_ma >= 6000 && mca->pps_fsw_khz != MCA_PPS_FSW_HIGH_KHZ) {
		if (!sc8585_set_fsw(mca->cp, MCA_PPS_FSW_HIGH_KHZ))
			mca->pps_fsw_khz = MCA_PPS_FSW_HIGH_KHZ;
	} else if (ibat_ma < 5000 && mca->pps_fsw_khz != MCA_PPS_FSW_LOW_KHZ) {
		if (!sc8585_set_fsw(mca->cp, MCA_PPS_FSW_LOW_KHZ))
			mca->pps_fsw_khz = MCA_PPS_FSW_LOW_KHZ;
	}

	fv_target_mv = min(mca->max_fv_mv, MCA_HARD_MAX_FV_MV);
	min_req_mv = max(mca->pps_apdo_min_mv, MCA_PPS_MIN_REQ_MV);
	max_req_mv = min(mca->pps_apdo_max_mv, MCA_PPS_MAX_REQ_MV);

	new_mv = mca->pps_req_mv;
	if (eff_vbat_mv > (int)fv_target_mv) {
		new_mv = (new_mv > min_req_mv + 40U) ? new_mv - 40U : min_req_mv;
	} else if (eff_vbat_mv >= (int)fv_target_mv - 10) {
		if (eff_vbat_mv > (int)fv_target_mv - 5 ||
		    ibus_ma > (int)target_ibus + 100 ||
		    ibat_ma > (int)target_ibat + 200)
			new_mv = (new_mv > min_req_mv + 20U) ? new_mv - 20U : min_req_mv;
	} else if (ibus_ma > (int)target_ibus + 150 ||
		   ibat_ma > (int)target_ibat + 300) {
		new_mv = (new_mv > min_req_mv + 20U) ? new_mv - 20U : min_req_mv;
	} else if (eff_vbat_mv < (int)fv_target_mv - 25 &&
		   ibus_ma < (int)target_ibus - 200 &&
		   ibat_ma < (int)target_ibat - 400) {
		u32 step = (ibus_ma + 600 < (int)target_ibus &&
			    eff_vbat_mv < (int)fv_target_mv - 80) ? 40U : 20U;
		new_mv = min(new_mv + step, max_req_mv);
	}

	req_ma = rounddown(min(min(mca->pps_apdo_max_ma, target_ibus + 200U),
			       MCA_PPS_HARD_MAX_IBUS_MA), 50U);
	req_ma = max(req_ma, 1000U);

	/*
	 * Send PPS Request on any setpoint change OR every 4 s to keep the
	 * USB-PD 3.0 PPS tPPSTimeout (10 s) contract alive.
	 */
	if (new_mv != mca->pps_req_mv || req_ma != mca->pps_req_ma ||
	    time_after(jiffies, mca->pps_last_req_jiffies +
		       msecs_to_jiffies(MCA_PPS_KEEPALIVE_MS))) {
		ret = xiaomi_mca_request_pps_pdo_locked(mca, new_mv, req_ma);
		if (ret) {
			xiaomi_mca_pps_stop_locked(mca, "PPS request RPC failed", true);
			need_policy = true;
			goto out_unlock;
		}
	}

out_unlock:
	mutex_unlock(&mca->lock);

	if (need_policy) {
		power_supply_changed(mca->usb_psy);
		spin_lock_irqsave(&mca->rx_lock, flags);
		if (mca->service_up && !mca->detached && !mca->suspended)
			mod_delayed_work(mca->wq, &mca->policy_work, 0);
		spin_unlock_irqrestore(&mca->rx_lock, flags);
		return;
	}

	spin_lock_irqsave(&mca->rx_lock, flags);
	if (mca->service_up && !mca->detached && !mca->suspended)
		mod_delayed_work(mca->wq, &mca->pps_work,
				 msecs_to_jiffies(MCA_PPS_POLL_MS));
	spin_unlock_irqrestore(&mca->rx_lock, flags);
}

static void xiaomi_mca_policy_work(struct work_struct *work)
{
	struct xiaomi_mca *mca = container_of(to_delayed_work(work),
					      struct xiaomi_mca, policy_work);
	int vbat_mv = 0, temp_decidegc = 250, soc = -1, ibat_ma = 0;
	bool gauge_ok, ibat_ok = false, telemetry_ok;
	bool jeita_en = false, input_suspend, chg_en, online, hold_active;
	bool prev_online, prev_pd_9v, prev_pps_active, prev_applied_valid;
	bool prev_applied_suspend, prev_applied_chg_en;
	bool prev_soc_hold, prev_floor_low;
	u32 prev_usb_type, prev_applied_icl, prev_applied_fv, prev_applied_fcc;
	bool usb_changed, gauge_changed;
	u32 jeita_fcc_ma = 500, jeita_fv_mv = MCA_HARD_MAX_FV_MV;
	u32 adapter_icl_ma = 500, adapter_fcc_ma = 500;
	u32 cooling_icl_ma, final_icl_ma, final_fcc_ma;
	u32 eff_pd_9v_icl, eff_pd_9v_fcc;
	unsigned long flags;
	bool up;
	int ret;

	spin_lock_irqsave(&mca->rx_lock, flags);
	up = mca->service_up && !mca->detached && !mca->suspended;
	spin_unlock_irqrestore(&mca->rx_lock, flags);
	if (!up)
		return;

	/* Read fuel gauge over I2C BEFORE taking mca->lock (no lock inversion). */
	gauge_ok = xiaomi_mca_read_gauge_telemetry(mca, &vbat_mv,
						   &temp_decidegc, &soc,
						   &ibat_ma, &ibat_ok);

	mutex_lock(&mca->lock);

	prev_online = mca->usb_online;
	prev_usb_type = mca->usb_real_type;
	prev_pd_9v = mca->pd_9v_active;
	prev_pps_active = mca->pps_active;
	prev_applied_valid = mca->applied_valid;
	prev_applied_suspend = mca->applied_input_suspend;
	prev_applied_chg_en = mca->applied_chg_en;
	prev_applied_icl = mca->applied_icl_ma;
	prev_applied_fv = mca->applied_fv_mv;
	prev_applied_fcc = mca->applied_fcc_ma;
	prev_soc_hold = mca->soc_limit_holding;
	prev_floor_low = mca->hold_floor_low;

	ret = xiaomi_mca_refresh_usb_telemetry_locked(mca);
	if (ret) {
		mutex_unlock(&mca->lock);
		/*
		 * The charger keeps running at the last limits: come back, or
		 * nothing watches the battery until the next notification.
		 */
		spin_lock_irqsave(&mca->rx_lock, flags);
		if (mca->service_up && !mca->detached && !mca->suspended)
			mod_delayed_work(mca->wq, &mca->policy_work,
					 msecs_to_jiffies(MCA_POLL_ONLINE_MS));
		spin_unlock_irqrestore(&mca->rx_lock, flags);
		return;
	}

	online = mca->usb_online;
	if (!online) {
		bool had_9v = mca->pd_9v_active;
		bool had_pps = mca->pps_active;
		bool keep_inhibit =
			(mca->behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) &&
			!mca->hold_floor_low;
		bool want_chg_en = !keep_inhibit;
		bool need_restore;

		if (had_pps)
			xiaomi_mca_pps_stop_locked(mca, "USB disconnected", false);
		if (had_9v)
			xiaomi_mca_drop_pd_to_5v_locked(mca);
		need_restore = mca->applied_valid &&
			       (mca->applied_input_suspend ||
				mca->applied_chg_en != want_chg_en ||
				mca->applied_icl_ma != 500 ||
				mca->applied_fcc_ma != 500);
		if (need_restore)
			xiaomi_mca_apply_hw_locked(mca, false, want_chg_en,
						   mca->max_fv_mv,
						   MCA_NORMAL_ITERM_MA,
						   500, 500);
		xiaomi_mca_reset_attach_state_locked(mca);
		xiaomi_mca_sync_cached_locked(mca);
		usb_changed = prev_online || had_9v || had_pps || prev_applied_valid;
		mutex_unlock(&mca->lock);
		if (usb_changed)
			power_supply_changed(mca->usb_psy);
		return;
	}

	/*
	 * Fallback to SoCCP pack telemetry if bq27z561 had a transient I2C
	 * error. MCA_PROP_PACK_VBAT (0x02026) is in mV and MCA_PROP_PACK_TBAT
	 * (0x0202a) is in whole degrees Celsius (1 C/LSB).
	 */
	telemetry_ok = gauge_ok;
	if (!telemetry_ok) {
		u32 pack_v = 0, pack_t = 0;

		if (!xiaomi_mca_read_u32(mca, MCA_PROP_PACK_VBAT, &pack_v) &&
		    !xiaomi_mca_read_u32(mca, MCA_PROP_PACK_TBAT, &pack_t)) {
			s32 pack_t_c = (s32)pack_t;

			if (pack_v >= 2500U && pack_v <= 5000U &&
			    pack_t_c >= -40 && pack_t_c <= 100) {
				vbat_mv = (int)pack_v;
				temp_decidegc = pack_t_c * 10;
				telemetry_ok = true;
			}
		}
	}

	if (telemetry_ok) {
		xiaomi_mca_update_jeita_locked(mca, temp_decidegc, vbat_mv,
					       &jeita_en, &jeita_fcc_ma,
					       &jeita_fv_mv);
	} else {
		/*
		 * Fail-safe conservative envelope when battery temp/voltage
		 * unknown. A stop stays until a reading clears it, and so does
		 * the warm zone's lower voltage.
		 */
		dev_warn_ratelimited(mca->dev,
				     "battery telemetry unavailable, capping at 500 mA\n");
		jeita_en = mca->jeita_zone != MCA_JEITA_COLD_STOP &&
			   mca->jeita_zone != MCA_JEITA_HOT_STOP &&
			   !mca->warm_vbat_hold && !mca->vbat_ovp_tripped;
		jeita_fcc_ma = 500;
		jeita_fv_mv = min(mca->max_fv_mv,
				  mca->jeita_zone == MCA_JEITA_WARM ?
				  MCA_WARM_FV_MV : MCA_HARD_MAX_FV_MV);
	}

	xiaomi_mca_update_soc_threshold_locked(mca, soc);
	xiaomi_mca_update_hold_floor_locked(mca, soc);

	cooling_icl_ma = xiaomi_mca_cooling_icl_ma_locked(mca);
	input_suspend = (mca->behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE) ||
			(cooling_icl_ma == 0) ||
			mca->lpd_fault ||
			mca->cc_short_fault;

	hold_active = ((mca->behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) ||
		       mca->soc_limit_holding) &&
		      !mca->hold_floor_low;

	chg_en = jeita_en &&
		 !input_suspend &&
		 !hold_active &&
		 (mca->behaviour != POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE);

	/* Keep PPS servo running if still eligible; exit cleanly to buck otherwise. */
	if (mca->pps_active) {
		if (!READ_ONCE(pps_direct) || READ_ONCE(read_only) ||
		    input_suspend || !chg_en || mca->otg_boost ||
		    mca->pps_cp_revert || mca->pps_ptf >= MCA_PPS_PTF_OVERTEMP ||
		    mca->cooling_state > 0 || mca->user_icl_ma > 0) {
			xiaomi_mca_pps_stop_locked(mca, "policy/user override", false);
		} else {
			usb_changed = (mca->usb_online != prev_online) ||
				      (mca->usb_real_type != prev_usb_type);
			mutex_unlock(&mca->lock);
			if (usb_changed)
				power_supply_changed(mca->usb_psy);
			spin_lock_irqsave(&mca->rx_lock, flags);
			if (mca->service_up && !mca->detached && !mca->suspended)
				mod_delayed_work(mca->wq, &mca->policy_work,
						 msecs_to_jiffies(MCA_POLL_ONLINE_MS));
			spin_unlock_irqrestore(&mca->rx_lock, flags);
			return;
		}
	}

	/*
	 * If SoCCP re-enabled charging internally (e.g. after APSD or a PD
	 * source cap update) while we are holding the battery, re-assert
	 * ENABLE_CHARGING = 0 silently without spamming uevents.
	 */
	if (!chg_en && !input_suspend && !READ_ONCE(read_only) &&
	    mca->applied_valid && !mca->applied_chg_en &&
	    ibat_ok && ibat_ma > MCA_HOLD_REASSERT_IBAT_MA) {
		dev_dbg(mca->dev,
			"re-asserting charge hold (gauge ibat=%d mA)\n", ibat_ma);
		mca->applied_valid = false;
	}

	/* Software AICL / VBUS collapse guard for high-current buck charging. */
	if (!input_suspend && !READ_ONCE(read_only) &&
	    mca->applied_valid && mca->applied_icl_ma > 500U) {
		u32 collapse = 0;
		u32 min_vbus = mca->pd_9v_active ?
			       MCA_AICL_9V_MIN_VBUS_MV : MCA_AICL_5V_MIN_VBUS_MV;

		xiaomi_mca_read_u32(mca, MCA_PROP_USBIN_COLLAPSE, &collapse);
		if ((collapse & MCA_USBIN_COLLAPSE_BIT) ||
		    (mca->bus_volt_mv > 0 && mca->bus_volt_mv < min_vbus)) {
			u32 cur = mca->aicl_icl_ma ?
				  min(mca->aicl_icl_ma, mca->applied_icl_ma) :
				  mca->applied_icl_ma;

			mca->aicl_icl_ma = cur > 500U + MCA_AICL_STEP_MA ?
					   cur - MCA_AICL_STEP_MA : 500U;
			dev_warn_ratelimited(mca->dev,
					     "VBUS droop/collapse (vbus=%u mV collapse=0x%x), stepping ICL to %u mA\n",
					     mca->bus_volt_mv, collapse,
					     mca->aicl_icl_ma);
		}
	}

	if (input_suspend) {
		xiaomi_mca_drop_pd_to_5v_locked(mca);
		adapter_icl_ma = 500;
		adapter_fcc_ma = 500;
	} else if (xiaomi_mca_is_pd_type(mca->usb_real_type)) {
		if (!mca->pdos_valid)
			xiaomi_mca_read_pdos_locked(mca, false);

		if (xiaomi_mca_can_start_pps_locked(mca, telemetry_ok, ibat_ok,
						    chg_en, input_suspend,
						    vbat_mv, temp_decidegc, soc) &&
		    xiaomi_mca_pps_start_locked(mca)) {
			mutex_unlock(&mca->lock);
			power_supply_changed(mca->usb_psy);
			spin_lock_irqsave(&mca->rx_lock, flags);
			if (mca->service_up && !mca->detached && !mca->suspended)
				mod_delayed_work(mca->wq, &mca->policy_work,
						 msecs_to_jiffies(MCA_POLL_ONLINE_MS));
			spin_unlock_irqrestore(&mca->rx_lock, flags);
			return;
		}

		if (mca->has_pd_9v && !mca->pd_9v_failed &&
		    telemetry_ok && jeita_fcc_ma > 500)
			xiaomi_mca_request_pd_9v_locked(mca);

		if (mca->pd_9v_active) {
			eff_pd_9v_icl = READ_ONCE(pd_9v_max_ma);
			eff_pd_9v_icl = eff_pd_9v_icl ?
					clamp(eff_pd_9v_icl, 500U, MCA_HARD_MAX_PD_9V_ICL_MA) :
					mca->dt_pd_9v_icl_ma;

			eff_pd_9v_fcc = READ_ONCE(pd_9v_fcc_ma);
			eff_pd_9v_fcc = eff_pd_9v_fcc ?
					clamp(eff_pd_9v_fcc, 500U, MCA_HARD_MAX_FCC_MA) :
					mca->dt_pd_9v_fcc_ma;

			adapter_icl_ma = mca->pd_9v_pdo_ma ?
					 min(mca->pd_9v_pdo_ma, eff_pd_9v_icl) :
					 eff_pd_9v_icl;
			adapter_fcc_ma = eff_pd_9v_fcc;
		} else {
			u32 pd5 = mca->pd_5v_pdo_ma ?: mca->wall_icl_ma;

			adapter_icl_ma = min(pd5, mca->wall_icl_ma);
			adapter_fcc_ma = 2000;
		}
	} else {
		switch (mca->usb_real_type) {
		case MCA_USB_TYPE_SDP:
		case MCA_USB_TYPE_ACA:
		case MCA_USB_TYPE_UNKNOWN:
		default:
			/* Strictly preserve 5 V / 500 mA for PC SDP / USB ECM. */
			adapter_icl_ma = 500;
			adapter_fcc_ma = 500;
			break;
		case MCA_USB_TYPE_CDP:
			adapter_icl_ma = 900;
			adapter_fcc_ma = 1500;
			break;
		case MCA_USB_TYPE_FLOAT:
			adapter_icl_ma = 1000;
			adapter_fcc_ma = 1000;
			break;
		case MCA_USB_TYPE_C:
			adapter_icl_ma = min(1500U, mca->wall_icl_ma);
			adapter_fcc_ma = 2000;
			break;
		case MCA_USB_TYPE_DCP:
		case MCA_USB_TYPE_DCP_ALT:
		case MCA_USB_TYPE_HVDCP:
		case MCA_USB_TYPE_HVDCP_3:
		case MCA_USB_TYPE_HVDCP_3_B:
		case MCA_USB_TYPE_HVDCP_3P5:
			adapter_icl_ma = mca->wall_icl_ma;
			adapter_fcc_ma = 2000;
			break;
		}
	}

	final_icl_ma = min(adapter_icl_ma, cooling_icl_ma);
	if (mca->aicl_icl_ma > 0)
		final_icl_ma = min(final_icl_ma, mca->aicl_icl_ma);
	if (mca->user_icl_ma > 0)
		final_icl_ma = min(final_icl_ma, mca->user_icl_ma);
	if (!telemetry_ok)
		final_icl_ma = min(final_icl_ma, 500U);
	if (input_suspend)
		final_icl_ma = 500;

	final_fcc_ma = min(adapter_fcc_ma, jeita_fcc_ma);

	ret = xiaomi_mca_apply_hw_locked(mca, input_suspend, chg_en,
					 jeita_fv_mv, MCA_NORMAL_ITERM_MA,
					 final_fcc_ma, final_icl_ma);
	if (ret)
		dev_warn_ratelimited(mca->dev, "failed to apply charging limits: %d\n", ret);

	usb_changed = (mca->usb_online != prev_online) ||
		      (mca->usb_real_type != prev_usb_type) ||
		      (mca->pd_9v_active != prev_pd_9v) ||
		      (mca->pps_active != prev_pps_active) ||
		      (!prev_applied_valid && mca->applied_valid) ||
		      (mca->applied_icl_ma != prev_applied_icl) ||
		      (mca->applied_input_suspend != prev_applied_suspend);

	gauge_changed = (mca->soc_limit_holding != prev_soc_hold) ||
			(mca->hold_floor_low != prev_floor_low) ||
			(!prev_applied_valid && mca->applied_valid) ||
			(mca->applied_chg_en != prev_applied_chg_en) ||
			(mca->applied_fv_mv != prev_applied_fv) ||
			(mca->applied_fcc_ma != prev_applied_fcc);

	mutex_unlock(&mca->lock);

	if (usb_changed)
		power_supply_changed(mca->usb_psy);
	if (gauge_changed)
		power_supply_changed(mca->gauge);

	/* Poll every 5 s while USB is online to track JEITA, OVP, and thresholds. */
	spin_lock_irqsave(&mca->rx_lock, flags);
	if (mca->service_up && !mca->detached && !mca->suspended)
		mod_delayed_work(mca->wq, &mca->policy_work,
				 msecs_to_jiffies(MCA_POLL_ONLINE_MS));
	spin_unlock_irqrestore(&mca->rx_lock, flags);
}

static void xiaomi_mca_handle_otg_boost(struct xiaomi_mca *mca, bool enable)
{
	bool prev_otg, want_ovpgate = !enable, cur_ovpgate = false;
	bool ovpgate_changed = false;
	int ret;

	mutex_lock(&mca->lock);
	prev_otg = mca->otg_boost;
	mca->otg_boost = enable;
	if (enable && mca->pps_active)
		xiaomi_mca_pps_stop_locked(mca, "OTG boost active", false);
	if (enable && mca->pd_9v_active)
		xiaomi_mca_drop_pd_to_5v_locked(mca);
	mutex_unlock(&mca->lock);

	if (mca->cp) {
		/* Disable SC8585 OVPGATE while OTG 5 V boost is active; restore when off. */
		ret = sc8585_get_ovpgate(mca->cp, &cur_ovpgate);
		if (ret || cur_ovpgate != want_ovpgate) {
			ret = sc8585_set_ovpgate(mca->cp, want_ovpgate);
			if (ret) {
				dev_err(mca->dev,
					"OTG boost=%d: failed to set SC8585 OVPGATE=%d (%d)\n",
					enable, want_ovpgate, ret);
				return;
			}
			ovpgate_changed = true;
		}
		if (enable != prev_otg || ovpgate_changed)
			dev_info(mca->dev,
				 "OTG boost=%d: SC8585 OVPGATE=%d\n",
				 enable, want_ovpgate);
	}
}

static void xiaomi_mca_notify_work(struct work_struct *work)
{
	struct xiaomi_mca *mca = container_of(work, struct xiaomi_mca, notify_work);
	struct mca_notify_event ev;
	unsigned long flags;
	bool schedule_policy = false;
	bool notify_usb = false;

	for (;;) {
		spin_lock_irqsave(&mca->rx_lock, flags);
		if (mca->suspended || mca->detached ||
		    mca->notif_tail == mca->notif_head) {
			spin_unlock_irqrestore(&mca->rx_lock, flags);
			break;
		}
		ev = mca->notif_ring[mca->notif_tail];
		mca->notif_tail = (mca->notif_tail + 1) & (MCA_NOTIFY_QUEUE_SIZE - 1);
		spin_unlock_irqrestore(&mca->rx_lock, flags);

		switch (ev.notif_id) {
		case MCA_NOTIF_USB_STATE: {
			u32 online = get_unaligned_le32(&ev.data[0]);
			u32 usb_type = get_unaligned_le32(&ev.data[4]);
			bool ensure_ovpgate = false;
			bool state_changed;

			mutex_lock(&mca->lock);
			state_changed = (mca->usb_online != !!online) ||
					(mca->usb_real_type != usb_type);
			if (state_changed)
				dev_info(mca->dev, "USB state: online=%u type=%u (%s)\n",
					 online, usb_type,
					 xiaomi_mca_usb_type_name(usb_type));
			if (!online && mca->usb_online) {
				if (mca->pps_active)
					xiaomi_mca_pps_stop_locked(mca, "USB unplug notify", false);
				xiaomi_mca_reset_attach_state_locked(mca);
			} else if (state_changed) {
				mca->applied_valid = false;
			}
			mca->usb_online = !!online;
			mca->usb_real_type = usb_type;
			if (online && !mca->otg_boost)
				ensure_ovpgate = true;
			xiaomi_mca_sync_cached_locked(mca);
			mutex_unlock(&mca->lock);

			if (ensure_ovpgate && mca->cp)
				sc8585_set_ovpgate(mca->cp, true);

			schedule_policy = true;
			if (state_changed)
				notify_usb = true;
			break;
		}
		case MCA_NOTIF_PD_CAP_READY:
			mutex_lock(&mca->lock);
			xiaomi_mca_read_pdos_locked(mca, true);
			mca->applied_valid = false;
			mutex_unlock(&mca->lock);
			schedule_policy = true;
			break;
		case MCA_NOTIF_OTG_BOOST: {
			u32 enable = get_unaligned_le32(&ev.data[0]);

			xiaomi_mca_handle_otg_boost(mca, !!enable);
			schedule_policy = true;
			break;
		}
		case MCA_NOTIF_LPD_STATUS: {
			u32 lpd = get_unaligned_le32(&ev.data[0]);

			mutex_lock(&mca->lock);
			mca->lpd_fault = !!lpd;
			mutex_unlock(&mca->lock);
			if (lpd)
				dev_warn(mca->dev,
					 "USB-C liquid/moisture detected (lpd=%u), suspending input\n",
					 lpd);
			else
				dev_info(mca->dev, "USB-C liquid/moisture cleared\n");
			schedule_policy = true;
			break;
		}
		case MCA_NOTIF_CHG_STATUS: {
			bool prev_on;
			u32 prev_type, prev_sts;

			mutex_lock(&mca->lock);
			prev_on = mca->usb_online;
			prev_type = mca->usb_real_type;
			prev_sts = mca->chg_status;
			xiaomi_mca_refresh_usb_telemetry_locked(mca);
			if (mca->usb_online != prev_on ||
			    mca->usb_real_type != prev_type)
				notify_usb = true;
			if (mca->chg_status != prev_sts)
				schedule_policy = true;
			mutex_unlock(&mca->lock);
			break;
		}
		case MCA_NOTIF_CC_SHORT_VBUS: {
			u32 cc_short = get_unaligned_le32(&ev.data[0]);

			mutex_lock(&mca->lock);
			mca->cc_short_fault = !!cc_short;
			mutex_unlock(&mca->lock);
			if (cc_short)
				dev_err(mca->dev,
					"Type-C CC-to-VBUS short fault (%u), suspending input\n",
					cc_short);
			else
				dev_info(mca->dev, "Type-C CC-to-VBUS short cleared\n");
			schedule_policy = true;
			break;
		}
		case MCA_NOTIF_PPS_PTF: {
			u32 ptf = get_unaligned_le32(&ev.data[0]);

			mutex_lock(&mca->lock);
			mca->pps_ptf = ptf;
			if (ptf >= MCA_PPS_PTF_OVERTEMP && mca->pps_active) {
				xiaomi_mca_pps_stop_locked(mca,
							   "PPS adapter overtemp (PTF)",
							   false);
				notify_usb = true;
			}
			mutex_unlock(&mca->lock);
			if (ptf >= MCA_PPS_PTF_WARNING)
				dev_warn(mca->dev, "PPS adapter temperature flag PTF=%u\n", ptf);
			schedule_policy = true;
			break;
		}
		case MCA_NOTIF_CP_REVERT: {
			u32 revert = get_unaligned_le32(&ev.data[0]);

			mutex_lock(&mca->lock);
			mca->pps_cp_revert = !!revert;
			if (mca->pps_cp_revert && mca->pps_active) {
				xiaomi_mca_pps_stop_locked(mca, "SoCCP CP_REVERT notify", true);
				notify_usb = true;
			}
			mutex_unlock(&mca->lock);
			dev_warn(mca->dev, "SoCCP CP_REVERT notification (%u)\n", revert);
			schedule_policy = true;
			break;
		}
		default:
			dev_dbg(mca->dev, "MCA notify id=%u data0=0x%08x\n",
				ev.notif_id, get_unaligned_le32(&ev.data[0]));
			break;
		}
	}

	if (notify_usb)
		power_supply_changed(mca->usb_psy);

	if (schedule_policy) {
		spin_lock_irqsave(&mca->rx_lock, flags);
		if (mca->service_up && !mca->detached && !mca->suspended)
			mod_delayed_work(mca->wq, &mca->policy_work, 0);
		spin_unlock_irqrestore(&mca->rx_lock, flags);
	}
}

static void xiaomi_mca_link_work(struct work_struct *work)
{
	struct xiaomi_mca *mca = container_of(work, struct xiaomi_mca, link_work);
	struct mca_icl_status icl_st = {};
	u32 fv_raw = 0, iterm_raw = 0, icl_raw = 0, otg_boost = 0;
	unsigned long flags;
	bool up, susp;
	int ret;

	spin_lock_irqsave(&mca->rx_lock, flags);
	susp = mca->suspended;
	if (susp)
		mca->link_dirty = true;
	up = mca->service_up && !mca->detached;
	spin_unlock_irqrestore(&mca->rx_lock, flags);
	if (susp)
		return;

	if (!up) {
		cancel_delayed_work_sync(&mca->pps_work);
		cancel_delayed_work_sync(&mca->policy_work);
		mutex_lock(&mca->lock);
		if (mca->pps_active)
			xiaomi_mca_pps_stop_locked(mca, "GLINK service down", false);
		mca->usb_online = false;
		xiaomi_mca_reset_attach_state_locked(mca);
		xiaomi_mca_sync_cached_locked(mca);
		mutex_unlock(&mca->lock);
		power_supply_changed(mca->usb_psy);
		return;
	}

	mutex_lock(&mca->lock);
	ret = xiaomi_mca_sync_cfg_locked(mca);
	if (ret) {
		mutex_unlock(&mca->lock);
		return;
	}

	xiaomi_mca_reset_attach_state_locked(mca);
	xiaomi_mca_refresh_usb_telemetry_locked(mca);

	xiaomi_mca_read_u32(mca, MCA_PROP_TERM_VOLT, &fv_raw);
	xiaomi_mca_read_u32(mca, MCA_PROP_TERM_CURRENT, &iterm_raw);
	xiaomi_mca_read_u32(mca, MCA_PROP_INPUT_CURRENT_LIMIT, &icl_raw);
	xiaomi_mca_read_prop(mca, MCA_PROP_ICL_STATUS, &icl_st, sizeof(icl_st));
	xiaomi_mca_read_u32(mca, MCA_PROP_OTG_BOOST_EN_STATUS, &otg_boost);
	mca->otg_boost = !!otg_boost;

	dev_info(mca->dev,
		 "MCA link UP (read_only=%d cp=%d eu=%d): online=%d type=%u(%s) raw_vbus=%u raw_ibus=%u chg_sts=%u fv=%u iterm=%u icl=%u icl_st=[%u,%u,%u,%u] otg=%u\n",
		 READ_ONCE(read_only), !!mca->cp, mca->eu_model,
		 mca->usb_online, mca->usb_real_type,
		 xiaomi_mca_usb_type_name(mca->usb_real_type),
		 mca->raw_bus_volt, mca->raw_bus_curr, mca->chg_status,
		 fv_raw, iterm_raw, icl_raw,
		 le32_to_cpu(icl_st.max_icl), le32_to_cpu(icl_st.aicl_icl),
		 le32_to_cpu(icl_st.thm_icl), le32_to_cpu(icl_st.icl_status),
		 otg_boost);

	if (mca->usb_online && xiaomi_mca_is_pd_type(mca->usb_real_type))
		xiaomi_mca_read_pdos_locked(mca, false);
	mutex_unlock(&mca->lock);

	if (mca->cp)
		sc8585_set_ovpgate(mca->cp, !otg_boost);

	power_supply_changed(mca->usb_psy);

	spin_lock_irqsave(&mca->rx_lock, flags);
	if (mca->service_up && !mca->detached && !mca->suspended)
		mod_delayed_work(mca->wq, &mca->policy_work, 0);
	spin_unlock_irqrestore(&mca->rx_lock, flags);
}

/* Fuel gauge power_supply extension (Denial Settings / UPower integration) */
static const enum power_supply_property xiaomi_mca_gauge_ext_props[] = {
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
};

static int xiaomi_mca_gauge_ext_get(struct power_supply *psy,
				    const struct power_supply_ext *ext,
				    void *data,
				    enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct xiaomi_mca *mca = data;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		val->intval = READ_ONCE(mca->cached_behaviour);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = READ_ONCE(mca->cached_start_thr);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = READ_ONCE(mca->cached_end_thr);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = READ_ONCE(mca->cached_fv_uv);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = READ_ONCE(mca->cached_fcc_ua);
		return 0;
	default:
		return -EINVAL;
	}
}

static int xiaomi_mca_gauge_ext_set(struct power_supply *psy,
				    const struct power_supply_ext *ext,
				    void *data,
				    enum power_supply_property psp,
				    const union power_supply_propval *val)
{
	struct xiaomi_mca *mca = data;
	unsigned long flags;
	bool changed;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		if (val->intval < 0 || val->intval >= BITS_PER_TYPE(u8) ||
		    !(MCA_CHARGE_BEHAVIOURS & BIT(val->intval)))
			return -EINVAL;

		mutex_lock(&mca->lock);
		changed = (mca->behaviour != val->intval);
		mca->behaviour = val->intval;
		if (mca->behaviour != POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE &&
		    !mca->soc_limit_holding)
			mca->hold_floor_low = false;
		if (changed)
			mca->applied_valid = false;
		xiaomi_mca_sync_cached_locked(mca);
		mutex_unlock(&mca->lock);
		break;

	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		if (val->intval < 0 || val->intval > 100)
			return -EINVAL;

		mutex_lock(&mca->lock);
		changed = (mca->start_threshold != (unsigned int)val->intval);
		mca->start_threshold = val->intval;
		xiaomi_mca_sync_cached_locked(mca);
		mutex_unlock(&mca->lock);
		break;

	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		if (val->intval < 1 || val->intval > 100)
			return -EINVAL;

		mutex_lock(&mca->lock);
		changed = (mca->end_threshold != (unsigned int)val->intval);
		mca->end_threshold = val->intval;
		if (mca->end_threshold >= 100U) {
			mca->soc_limit_holding = false;
			if (mca->behaviour != POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE)
				mca->hold_floor_low = false;
		}
		xiaomi_mca_sync_cached_locked(mca);
		mutex_unlock(&mca->lock);
		break;

	default:
		return -EINVAL;
	}

	if (!changed)
		return 0;

	spin_lock_irqsave(&mca->rx_lock, flags);
	if (mca->service_up && !mca->detached && !mca->suspended)
		mod_delayed_work(mca->wq, &mca->policy_work, 0);
	spin_unlock_irqrestore(&mca->rx_lock, flags);

	power_supply_changed(mca->gauge);
	return 0;
}

static int xiaomi_mca_gauge_ext_is_writeable(struct power_supply *psy,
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

static const struct power_supply_ext xiaomi_mca_gauge_ext = {
	.name = "xiaomi-mca",
	.charge_behaviours = MCA_CHARGE_BEHAVIOURS,
	.properties = xiaomi_mca_gauge_ext_props,
	.num_properties = ARRAY_SIZE(xiaomi_mca_gauge_ext_props),
	.get_property = xiaomi_mca_gauge_ext_get,
	.set_property = xiaomi_mca_gauge_ext_set,
	.property_is_writeable = xiaomi_mca_gauge_ext_is_writeable,
};

/* USB power supply ("xiaomi-mca-usb") */
static const enum power_supply_property xiaomi_mca_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_SCOPE,
};

static int xiaomi_mca_usb_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct xiaomi_mca *mca = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = READ_ONCE(mca->cached_online);
		return 0;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = READ_ONCE(mca->cached_usb_type);
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = READ_ONCE(mca->cached_vbus_uv);
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = READ_ONCE(mca->cached_ibus_ua);
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = READ_ONCE(mca->cached_icl_ua);
		return 0;
	case POWER_SUPPLY_PROP_SCOPE:
		val->intval = POWER_SUPPLY_SCOPE_SYSTEM;
		return 0;
	default:
		return -EINVAL;
	}
}

static int xiaomi_mca_usb_set_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       const union power_supply_propval *val)
{
	struct xiaomi_mca *mca = power_supply_get_drvdata(psy);
	unsigned long flags;
	u32 ma;

	if (psp != POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT)
		return -EINVAL;
	if (val->intval < 0)
		return -EINVAL;

	ma = val->intval == 0 ? 0 :
	     clamp((u32)(val->intval / 1000), 100U, MCA_HARD_MAX_PD_9V_ICL_MA);

	mutex_lock(&mca->lock);
	mca->user_icl_ma = ma;
	mutex_unlock(&mca->lock);

	spin_lock_irqsave(&mca->rx_lock, flags);
	if (mca->service_up && !mca->detached && !mca->suspended)
		mod_delayed_work(mca->wq, &mca->policy_work, 0);
	spin_unlock_irqrestore(&mca->rx_lock, flags);

	return 0;
}

static int xiaomi_mca_usb_is_writeable(struct power_supply *psy,
				       enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT;
}

static const struct power_supply_desc xiaomi_mca_usb_desc = {
	.name = "xiaomi-mca-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_ACA) |
		     BIT(POWER_SUPPLY_USB_TYPE_C) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD) |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS),
	.properties = xiaomi_mca_usb_props,
	.num_properties = ARRAY_SIZE(xiaomi_mca_usb_props),
	.get_property = xiaomi_mca_usb_get_property,
	.set_property = xiaomi_mca_usb_set_property,
	.property_is_writeable = xiaomi_mca_usb_is_writeable,
};

/* Thermal cooling device */
static int xiaomi_mca_cooling_get_max_state(struct thermal_cooling_device *cdev,
					    unsigned long *state)
{
	struct xiaomi_mca *mca = cdev->devdata;

	*state = mca->cooling_num_levels;
	return 0;
}

static int xiaomi_mca_cooling_get_cur_state(struct thermal_cooling_device *cdev,
					    unsigned long *state)
{
	struct xiaomi_mca *mca = cdev->devdata;

	*state = READ_ONCE(mca->cooling_state);
	return 0;
}

static int xiaomi_mca_cooling_set_cur_state(struct thermal_cooling_device *cdev,
					    unsigned long state)
{
	struct xiaomi_mca *mca = cdev->devdata;
	unsigned long flags;
	bool changed;

	if (state > mca->cooling_num_levels)
		return -EINVAL;

	mutex_lock(&mca->lock);
	changed = (state != mca->cooling_state);
	WRITE_ONCE(mca->cooling_state, state);
	mutex_unlock(&mca->lock);

	if (changed) {
		spin_lock_irqsave(&mca->rx_lock, flags);
		if (mca->service_up && !mca->detached && !mca->suspended)
			mod_delayed_work(mca->wq, &mca->policy_work, 0);
		spin_unlock_irqrestore(&mca->rx_lock, flags);
	}

	return 0;
}

static const struct thermal_cooling_device_ops xiaomi_mca_cooling_ops = {
	.get_max_state = xiaomi_mca_cooling_get_max_state,
	.get_cur_state = xiaomi_mca_cooling_get_cur_state,
	.set_cur_state = xiaomi_mca_cooling_set_cur_state,
};

static int xiaomi_mca_cooling_init(struct xiaomi_mca *mca)
{
	const char *prop = "xiaomi,input-current-limits-microamp";
	struct thermal_cooling_device *cdev;
	struct device *dev = mca->dev;
	int count, i, ret;

	if (!device_property_present(dev, prop))
		return 0;

	count = device_property_count_u32(dev, prop);
	if (count <= 0)
		return dev_err_probe(dev, count ?: -EINVAL, "invalid %s\n", prop);

	mca->cooling_levels_ua = devm_kcalloc(dev, count,
					      sizeof(*mca->cooling_levels_ua),
					      GFP_KERNEL);
	if (!mca->cooling_levels_ua)
		return -ENOMEM;

	ret = device_property_read_u32_array(dev, prop,
					     mca->cooling_levels_ua, count);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read %s\n", prop);

	for (i = 0; i < count; i++) {
		if ((!mca->cooling_levels_ua[i] && i != count - 1) ||
		    (i && mca->cooling_levels_ua[i] >= mca->cooling_levels_ua[i - 1]))
			return dev_err_probe(dev, -EINVAL,
					     "%s must be descending with 0 only last\n",
					     prop);
	}

	mca->cooling_num_levels = count;

	cdev = devm_thermal_of_cooling_device_register(dev, 0,
						       "xiaomi-mca-charger",
						       mca,
						       &xiaomi_mca_cooling_ops);
	if (IS_ERR(cdev))
		return dev_err_probe(dev, PTR_ERR(cdev),
				     "failed to register thermal cooling device\n");

	return 0;
}

/* Read-only debugfs telemetry dump for first-boot unit verification */
static int xiaomi_mca_debugfs_status_show(struct seq_file *s, void *unused)
{
	struct xiaomi_mca *mca = s->private;
	struct mca_icl_status icl_st = {};
	u32 val = 0;
	u8 val8 = 0;
	unsigned int i, vusb_ovp_mv = 0;
	bool ovpgate = false;
	unsigned long flags;
	bool up;

	spin_lock_irqsave(&mca->rx_lock, flags);
	up = mca->service_up && !mca->detached;
	spin_unlock_irqrestore(&mca->rx_lock, flags);

	mutex_lock(&mca->lock);
	seq_printf(s, "service_up: %d\n", up);
	seq_printf(s, "read_only: %d\n", READ_ONCE(read_only));
	seq_printf(s, "enable_pd_9v: %d pps_direct: %d pps_max_ibus_ma: %u\n",
		   READ_ONCE(enable_pd_9v), READ_ONCE(pps_direct),
		   READ_ONCE(pps_max_ibus_ma));
	seq_printf(s, "dt_limits_ma_mv: wall_icl=%u pd9v_icl=%u pd9v_fcc=%u max_fv=%u\n",
		   mca->wall_icl_ma, mca->dt_pd_9v_icl_ma,
		   mca->dt_pd_9v_fcc_ma, mca->max_fv_mv);
	seq_printf(s, "policy: online=%d type=%u(%s) pd9v_active=%d pd9v_failed=%d aicl_icl_ma=%u jeita_zone=%d\n",
		   mca->usb_online, mca->usb_real_type,
		   xiaomi_mca_usb_type_name(mca->usb_real_type),
		   mca->pd_9v_active, mca->pd_9v_failed, mca->aicl_icl_ma,
		   mca->jeita_zone);
	seq_printf(s, "pps: has_apdo=%d(%u..%u mV %u mA) active=%d req=%u mV/%u mA fsw=%u kHz taper_done=%d failed=%d ptf=%u cp_revert=%d\n",
		   mca->has_pps_apdo, mca->pps_apdo_min_mv, mca->pps_apdo_max_mv,
		   mca->pps_apdo_max_ma, mca->pps_active, mca->pps_req_mv,
		   mca->pps_req_ma, mca->pps_fsw_khz, mca->pps_taper_done,
		   mca->pps_failed, mca->pps_ptf, mca->pps_cp_revert);
	seq_printf(s, "safety: vbat_ovp=%d warm_hold=%d lpd=%d cc_short=%d otg_boost=%d\n",
		   mca->vbat_ovp_tripped, mca->warm_vbat_hold,
		   mca->lpd_fault, mca->cc_short_fault, mca->otg_boost);
	seq_printf(s, "controls: behaviour=%d start_thr=%u end_thr=%u soc_hold=%d hold_floor_low=%d (floor=%u%%) cooling_state=%u/%u user_icl_ma=%u\n",
		   mca->behaviour, mca->start_threshold, mca->end_threshold,
		   mca->soc_limit_holding, mca->hold_floor_low,
		   charge_hold_floor, mca->cooling_state,
		   mca->cooling_num_levels, mca->user_icl_ma);
	seq_printf(s, "applied: valid=%d suspend=%d chg_en=%d fv=%u iterm=%u fcc=%u icl=%u\n",
		   mca->applied_valid, mca->applied_input_suspend,
		   mca->applied_chg_en, mca->applied_fv_mv,
		   mca->applied_iterm_ma, mca->applied_fcc_ma,
		   mca->applied_icl_ma);

	if (mca->cp) {
		int r1 = sc8585_get_vusb_ovp_mv(mca->cp, &vusb_ovp_mv);
		int r2 = sc8585_get_ovpgate(mca->cp, &ovpgate);

		seq_printf(s, "sc8585: bound=1 vusb_ovp_mv=%u(rc=%d) ovpgate=%d(rc=%d)\n",
			   vusb_ovp_mv, r1, ovpgate, r2);
	} else {
		seq_puts(s, "sc8585: bound=0\n");
	}

	if (up) {
		seq_puts(s, "live_mca_props:\n");
		if (!xiaomi_mca_read_u32(mca, MCA_PROP_USB_ONLINE, &val))
			seq_printf(s, "  0x20001 usb_online: %u\n", val);
		if (!xiaomi_mca_read_u32(mca, MCA_PROP_USB_REAL_TYPE, &val))
			seq_printf(s, "  0x2000c usb_real_type: %u (%s)\n",
				   val, xiaomi_mca_usb_type_name(val));
		if (!xiaomi_mca_read_u32(mca, MCA_PROP_BUS_VOLT, &val))
			seq_printf(s, "  0x20002 bus_volt: raw=%u (norm=%u mV)\n",
				   val, xiaomi_mca_raw_volt_to_mv(val));
		if (!xiaomi_mca_read_u32(mca, MCA_PROP_USB_SNS_VOLT, &val))
			seq_printf(s, "  0x20003 usb_sns_volt: raw=%u\n", val);
		if (!xiaomi_mca_read_u32(mca, MCA_PROP_BUS_CURR, &val))
			seq_printf(s, "  0x20004 bus_curr: raw=%u (norm=%u mA)\n",
				   val, xiaomi_mca_raw_curr_to_ma(val));
		if (!xiaomi_mca_read_u32(mca, MCA_PROP_CHG_STATUS, &val))
			seq_printf(s, "  0x02001 chg_status: %u\n", val);
		if (!xiaomi_mca_read_u32(mca, MCA_PROP_CHG_TYPE, &val))
			seq_printf(s, "  0x02002 chg_type: %u\n", val);
		if (!xiaomi_mca_read_u32(mca, MCA_PROP_TERM_VOLT, &val))
			seq_printf(s, "  0x02007 term_volt: %u mV\n", val);
		if (!xiaomi_mca_read_u32(mca, MCA_PROP_TERM_CURRENT, &val))
			seq_printf(s, "  0x02006 term_current: %u mA\n", val);
		if (!xiaomi_mca_read_u32(mca, MCA_PROP_INPUT_CURRENT_LIMIT, &val))
			seq_printf(s, "  0x02008 input_current_limit: %u mA\n", val);
		if (!xiaomi_mca_read_u32(mca, MCA_PROP_VSYS_VOLT, &val))
			seq_printf(s, "  0x0200c vsys_volt: %u\n", val);
		if (!xiaomi_mca_read_u32(mca, MCA_PROP_PACK_VBAT, &val))
			seq_printf(s, "  0x02026 pack_vbat: %u mV\n", val);
		if (!xiaomi_mca_read_u32(mca, MCA_PROP_PACK_IBAT, &val))
			seq_printf(s, "  0x02027 pack_ibat: %d\n", (s32)val);
		if (!xiaomi_mca_read_u32(mca, MCA_PROP_PACK_TBAT, &val))
			seq_printf(s, "  0x0202a pack_tbat: %d C\n", (s32)val);
		if (!xiaomi_mca_read_prop(mca, MCA_PROP_ICL_STATUS, &icl_st, sizeof(icl_st)))
			seq_printf(s, "  0x02029 icl_status: max=%u aicl=%u thm=%u sts=%u\n",
				   le32_to_cpu(icl_st.max_icl),
				   le32_to_cpu(icl_st.aicl_icl),
				   le32_to_cpu(icl_st.thm_icl),
				   le32_to_cpu(icl_st.icl_status));
		if (!xiaomi_mca_read_u32(mca, MCA_PROP_OTG_BOOST_EN_STATUS, &val))
			seq_printf(s, "  0x0200d otg_boost_en: %u\n", val);
		if (!xiaomi_mca_read_u8(mca, MCA_PROP_OTG_PLUGIN_STATUS, &val8))
			seq_printf(s, "  0x21023 otg_plugin: %u\n", val8);
		if (mca->has_pps_apdo &&
		    !xiaomi_mca_read_u32(mca, MCA_PROP_PPS_PTF, &val))
			seq_printf(s, "  0x21028 pps_ptf: %u\n", val);
	}

	seq_printf(s, "pdos (%u valid, has_9v=%d):\n",
		   mca->num_pdos, mca->has_pd_9v);
	if (mca->num_pdos) {
		for (i = 0; i < MCA_MAX_PDOS; i++) {
			u32 min_mv = le32_to_cpu(mca->pdos[i].min_mv);
			u32 max_mv = le32_to_cpu(mca->pdos[i].max_mv);
			u32 max_ma = le32_to_cpu(mca->pdos[i].max_ma);
			u32 ptype = le32_to_cpu(mca->pdos[i].type);

			if (min_mv || max_mv || max_ma)
				seq_printf(s, "  [%u] type=%u %u..%u mV %u mA\n",
					   i, ptype, min_mv, max_mv, max_ma);
		}
	}
	mutex_unlock(&mca->lock);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(xiaomi_mca_debugfs_status);

static void xiaomi_mca_debugfs_remove(void *dir)
{
	debugfs_remove_recursive(dir);
}

static void xiaomi_mca_unregister_gauge_ext(void *gauge)
{
	power_supply_unregister_extension(gauge, &xiaomi_mca_gauge_ext);
}

static void xiaomi_mca_release_hw(void *data)
{
	struct xiaomi_mca *mca = data;
	unsigned long flags;
	bool up, hw_input_fault, hw_chg_fault;

	spin_lock_irqsave(&mca->rx_lock, flags);
	up = mca->service_up && !mca->detached;
	spin_unlock_irqrestore(&mca->rx_lock, flags);
	if (!up || READ_ONCE(read_only))
		return;

	mutex_lock(&mca->lock);
	if (mca->pps_active)
		xiaomi_mca_pps_stop_locked(mca, "driver release", false);
	if (mca->pd_9v_active)
		xiaomi_mca_drop_pd_to_5v_locked(mca);

	/*
	 * Release software holds (bypass/force-discharge/charge-limit) so
	 * offline charging works normally, but never clear an active hardware
	 * safety shutoff (LPD, CC short, SW VBAT OVP, or JEITA stop).
	 */
	hw_input_fault = mca->lpd_fault || mca->cc_short_fault ||
			 (xiaomi_mca_cooling_icl_ma_locked(mca) == 0);
	hw_chg_fault = hw_input_fault || mca->vbat_ovp_tripped ||
		       mca->jeita_zone == MCA_JEITA_COLD_STOP ||
		       mca->jeita_zone == MCA_JEITA_HOT_STOP;

	if (mca->applied_valid && !mca->applied_dry_run) {
		if (mca->applied_input_suspend && !hw_input_fault)
			xiaomi_mca_write_u8(mca, MCA_PROP_INPUT_SUSPEND, 0);
		if (!mca->applied_chg_en && !hw_chg_fault)
			xiaomi_mca_write_u8(mca, MCA_PROP_ENABLE_CHARGING, 1);
	}
	mutex_unlock(&mca->lock);
}

static void xiaomi_mca_destroy_wq(void *wq)
{
	destroy_workqueue(wq);
}

static void xiaomi_mca_abort_rpc(void *data)
{
	struct xiaomi_mca *mca = data;
	unsigned long flags;

	spin_lock_irqsave(&mca->rx_lock, flags);
	mca->detached = true;
	if (mca->rpc_pending) {
		mca->rpc_pending = false;
		mca->resp_ready = false;
		complete(&mca->rpc_ack);
	}
	spin_unlock_irqrestore(&mca->rx_lock, flags);
}

static void xiaomi_mca_parse_dt(struct xiaomi_mca *mca)
{
	struct device *dev = mca->dev;
	u32 val;

	mca->wall_icl_ma = MCA_DEFAULT_WALL_ICL_MA;
	mca->dt_pd_9v_icl_ma = MCA_DEFAULT_PD_9V_ICL_MA;
	mca->dt_pd_9v_fcc_ma = MCA_DEFAULT_PD_9V_FCC_MA;
	mca->max_fv_mv = MCA_HARD_MAX_FV_MV;
	mca->eu_model = !device_property_read_bool(dev, "xiaomi,non-eu-model");

	if (!device_property_read_u32(dev, "xiaomi,wall-input-limit-microamp", &val))
		mca->wall_icl_ma = clamp(val / 1000U, 500U, MCA_HARD_MAX_WALL_ICL_MA);
	if (!device_property_read_u32(dev, "xiaomi,pd-9v-input-limit-microamp", &val))
		mca->dt_pd_9v_icl_ma = clamp(val / 1000U, 500U, MCA_HARD_MAX_PD_9V_ICL_MA);
	if (!device_property_read_u32(dev, "xiaomi,pd-9v-charge-current-microamp", &val))
		mca->dt_pd_9v_fcc_ma = clamp(val / 1000U, 500U, MCA_HARD_MAX_FCC_MA);
	if (!device_property_read_u32(dev, "xiaomi,max-charge-voltage-microvolt", &val))
		mca->max_fv_mv = clamp(val / 1000U, 4000U, MCA_HARD_MAX_FV_MV);
}

static int xiaomi_mca_probe(struct auxiliary_device *adev,
			    const struct auxiliary_device_id *id)
{
	struct power_supply_config usb_cfg = {};
	struct device *dev = &adev->dev;
	struct xiaomi_mca *mca;
	int ret;

	mca = devm_kzalloc(dev, sizeof(*mca), GFP_KERNEL);
	if (!mca)
		return -ENOMEM;

	mca->dev = dev;
	auxiliary_set_drvdata(adev, mca);

	ret = devm_mutex_init(dev, &mca->lock);
	if (ret)
		return ret;
	ret = devm_mutex_init(dev, &mca->rpc_lock);
	if (ret)
		return ret;
	spin_lock_init(&mca->rx_lock);
	init_completion(&mca->rpc_ack);

	mca->jeita_zone = MCA_JEITA_NORMAL;
	mca->behaviour = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
	mca->start_threshold = 0;
	mca->end_threshold = 100;

	xiaomi_mca_parse_dt(mca);
	xiaomi_mca_sync_cached_locked(mca);

	/* Defer until the TI bq27z561 fuel gauge has registered. */
	mca->gauge = devm_power_supply_get_by_reference(dev, "xiaomi,fuel-gauge");
	if (IS_ERR_OR_NULL(mca->gauge)) {
		ret = mca->gauge ? PTR_ERR(mca->gauge) : -EPROBE_DEFER;
		return dev_err_probe(dev, ret, "waiting for fuel gauge\n");
	}
	if (mca->gauge->dev.parent &&
	    !device_link_add(dev, mca->gauge->dev.parent, DL_FLAG_AUTOREMOVE_CONSUMER))
		return dev_err_probe(dev, -EINVAL, "failed to link fuel gauge device\n");

	/* Defer until SC8585 has verified ID 0x85 and programmed VUSB_OVP >= 14 V. */
	mca->cp = sc8585_get_by_fwnode(dev, "xiaomi,charge-pump");
	if (IS_ERR(mca->cp))
		return dev_err_probe(dev, PTR_ERR(mca->cp),
				     "waiting for SC8585 charge pump\n");

	/*
	 * Dedicated freezable workqueue ensures charger work cannot run while
	 * I2C bus/fuel gauge/SC8585 are suspended during s2idle. Registered
	 * before work autocancel so LIFO teardown drains works first.
	 */
	mca->wq = alloc_workqueue("xiaomi-mca",
				  WQ_FREEZABLE | WQ_UNBOUND | WQ_MEM_RECLAIM, 0);
	if (!mca->wq)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, xiaomi_mca_destroy_wq, mca->wq);
	if (ret)
		return ret;

	/*
	 * Register work autocancel and RPC abort BEFORE client allocation so
	 * LIFO devm teardown removes the GLINK client first, aborts any wait,
	 * and then drains all workqueues without any race.
	 */
	ret = devm_delayed_work_autocancel(dev, &mca->pps_work,
					   xiaomi_mca_pps_work);
	if (ret)
		return ret;
	ret = devm_delayed_work_autocancel(dev, &mca->policy_work,
					   xiaomi_mca_policy_work);
	if (ret)
		return ret;
	ret = devm_work_autocancel(dev, &mca->notify_work,
				   xiaomi_mca_notify_work);
	if (ret)
		return ret;
	ret = devm_work_autocancel(dev, &mca->link_work,
				   xiaomi_mca_link_work);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, xiaomi_mca_abort_rpc, mca);
	if (ret)
		return ret;

	mca->client = devm_pmic_glink_client_alloc(dev, PMIC_GLINK_OWNER_BATTMGR,
						   xiaomi_mca_callback,
						   xiaomi_mca_pdr_notify,
						   mca);
	if (IS_ERR(mca->client))
		return dev_err_probe(dev, PTR_ERR(mca->client),
				     "failed to allocate PMIC GLINK client\n");

	ret = devm_add_action_or_reset(dev, xiaomi_mca_release_hw, mca);
	if (ret)
		return ret;

	ret = xiaomi_mca_cooling_init(mca);
	if (ret)
		return ret;

	ret = power_supply_register_extension(mca->gauge, &xiaomi_mca_gauge_ext,
					      dev, mca);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register fuel gauge extension\n");

	ret = devm_add_action_or_reset(dev, xiaomi_mca_unregister_gauge_ext,
				       mca->gauge);
	if (ret)
		return ret;

	mca->gauge_supplicant[0] = (char *)mca->gauge->desc->name;
	usb_cfg.drv_data = mca;
	usb_cfg.fwnode = dev_fwnode(dev);
	usb_cfg.supplied_to = mca->gauge_supplicant;
	usb_cfg.num_supplicants = 1;

	mca->usb_psy = devm_power_supply_register(dev, &xiaomi_mca_usb_desc,
						  &usb_cfg);
	if (IS_ERR(mca->usb_psy))
		return dev_err_probe(dev, PTR_ERR(mca->usb_psy),
				     "failed to register USB power supply\n");

	mca->debugfs_dir = debugfs_create_dir("xiaomi-mca-charger", NULL);
	if (!IS_ERR_OR_NULL(mca->debugfs_dir)) {
		debugfs_create_file("status", 0444, mca->debugfs_dir, mca,
				    &xiaomi_mca_debugfs_status_fops);
		ret = devm_add_action_or_reset(dev, xiaomi_mca_debugfs_remove,
					       mca->debugfs_dir);
		if (ret)
			return ret;
	}

	pmic_glink_client_register(mca->client);

	dev_info(dev, "Xiaomi MCA charger ready (gauge=%s, sc8585=%s, read_only=%d, pd9v=%u/%u mA, pps_direct=%d, max_fv=%u mV)\n",
		 mca->gauge->desc->name, mca->cp ? "yes" : "no",
		 READ_ONCE(read_only), mca->dt_pd_9v_icl_ma,
		 mca->dt_pd_9v_fcc_ma, READ_ONCE(pps_direct), mca->max_fv_mv);

	return 0;
}

static void xiaomi_mca_shutdown(struct auxiliary_device *adev)
{
	struct xiaomi_mca *mca = auxiliary_get_drvdata(adev);

	if (mca)
		xiaomi_mca_release_hw(mca);
}

static int xiaomi_mca_suspend(struct device *dev)
{
	struct xiaomi_mca *mca = dev_get_drvdata(dev);
	unsigned long flags;
	bool had_link_work;

	if (!mca)
		return 0;

	/*
	 * Gate new work before draining in-flight work. Incoming GLINK
	 * notifications stay buffered in notif_ring and link transitions set
	 * link_dirty so resume reconciles every event once I2C is awake.
	 */
	spin_lock_irqsave(&mca->rx_lock, flags);
	mca->suspended = true;
	spin_unlock_irqrestore(&mca->rx_lock, flags);

	cancel_delayed_work_sync(&mca->pps_work);
	cancel_delayed_work_sync(&mca->policy_work);
	cancel_work_sync(&mca->notify_work);
	had_link_work = cancel_work_sync(&mca->link_work);
	if (had_link_work) {
		spin_lock_irqsave(&mca->rx_lock, flags);
		mca->link_dirty = true;
		spin_unlock_irqrestore(&mca->rx_lock, flags);
	}

	/* Never enter s2idle with the SC8585 charge pump switching. */
	mutex_lock(&mca->lock);
	if (mca->pps_active)
		xiaomi_mca_pps_stop_locked(mca, "system suspend", false);
	mutex_unlock(&mca->lock);

	return 0;
}

static int xiaomi_mca_resume(struct device *dev)
{
	struct xiaomi_mca *mca = dev_get_drvdata(dev);
	unsigned long flags;

	if (!mca)
		return 0;

	spin_lock_irqsave(&mca->rx_lock, flags);
	mca->suspended = false;
	if (!mca->detached) {
		if (mca->link_dirty) {
			mca->link_dirty = false;
			queue_work(mca->wq, &mca->link_work);
		}
		if (mca->notif_tail != mca->notif_head)
			queue_work(mca->wq, &mca->notify_work);
		if (mca->service_up)
			mod_delayed_work(mca->wq, &mca->policy_work, 0);
	}
	spin_unlock_irqrestore(&mca->rx_lock, flags);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(xiaomi_mca_pm_ops,
				xiaomi_mca_suspend, xiaomi_mca_resume);

static const struct auxiliary_device_id xiaomi_mca_id_table[] = {
	{ .name = "pmic_glink.xiaomi-mca" },
	{}
};
MODULE_DEVICE_TABLE(auxiliary, xiaomi_mca_id_table);

static struct auxiliary_driver xiaomi_mca_driver = {
	.name = "xiaomi_mca_charger",
	.probe = xiaomi_mca_probe,
	.shutdown = xiaomi_mca_shutdown,
	.driver = {
		.pm = pm_sleep_ptr(&xiaomi_mca_pm_ops),
	},
	.id_table = xiaomi_mca_id_table,
};
module_auxiliary_driver(xiaomi_mca_driver);

MODULE_DESCRIPTION("Xiaomi MCA PMIC GLINK buck and PPS direct-charging driver");
MODULE_LICENSE("GPL");
