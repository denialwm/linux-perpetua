// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PM7250B (SMB5) charger.
 *
 * Exposes the state of the SMB5 charger block and lets userspace stop and
 * resume battery charging through the charge_behaviour property
 * ("auto" / "inhibit-charge"), so a USB powered device can run in bypass
 * mode. The charge enable command bit is the only register touched unless
 * the device tree describes a battery profile.
 *
 * If the device tree names a fuel gauge in "power-supplies" and a
 * simple-battery profile in "monitored-battery", the driver implements
 * the Pixel multi-step charging policy: the battery temperature and voltage
 * pick a charge current and float voltage from the google,chg-temp-limits,
 * google,chg-cv-limits and google,chg-cc-limits tables, charging is stopped
 * outside the temperature range, and a cooling device registered on the
 * charger node applies the google,thermal-mitigation current steps and
 * charge disable from the board thermal zones.
 *
 * The charge limit thresholds (charge_control_start_threshold and
 * charge_control_end_threshold) are still available when a gauge is named.
 */

#include <linux/bits.h>
#include <linux/bitfield.h>
#include <linux/devm-helpers.h>
#include <linux/interrupt.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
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
#define CHGR_FAST_CHARGE_CURRENT_CFG	0x61
#define CHGR_FLOAT_VOLTAGE_CFG		0x70

/* DCDC_CFG_REF_MAX_PSNS_REG: wireless DCIN input current limit */
#define DCDC_CFG_REF_MAX_PSNS_REG	0x18c
#define CHG_DCIN_ICL_STEP_UA		50000
#define CHG_DCIN_ICL_MAX_UA		1500000

/* QG RRADC battery voltage register (charger-side voltage for IR drop) */
#define QG_LAST_ADC_V_DATA0_REG		0xc0

/* DCDC_BASE = CHGR_BASE + 0x100 */
#define AICL_ICL_STATUS			0x108
#define  AICL_ICL_STEP_UA		50000
#define POWER_PATH_STATUS		0x10b
#define  USE_USBIN_BIT			BIT(4)
#define  VALID_INPUT_POWER_SRC_BIT	BIT(0)

/* USBIN_BASE = CHGR_BASE + 0x300 */
#define USBIN_INT_RT_STS		0x310
#define  USBIN_PLUGIN_RT_STS_BIT	BIT(4)
#define CMD_ICL_OVERRIDE		0x342
#define  ICL_OVERRIDE_BIT		BIT(0)
#define USBIN_ICL_OPTIONS		0x366
#define  USBIN_MODE_CHG_BIT		BIT(0)

/* SMB5 charge parameter encoding (PM7250B variant of the SMB5 family) */
#define CHG_FCC_STEP_UA			50000
#define CHG_FCC_MAX_UA			8000000
#define CHG_FV_MIN_UV			3600000
#define CHG_FV_MAX_UV			4790000
#define CHG_FV_STEP_UV			10000

/* Software JEITA tier selection: 3 voltage-tier resolution steps headroom */
#define CHG_FV_RESOLUTION_UV		10000
#define CHG_FV_HEADROOM_STEPS		3
#define CHG_MAX_TEMP_LIMITS		10
#define CHG_MAX_VOLT_LIMITS		10

#define CHG_LIMIT_POLL_MS		20000
/* How long the charger takes to settle on a state after a plug or a request */
#define CHG_STATUS_SETTLE_MS		1500
#define CHG_POLICY_POLL_MS		2000
#define CHG_LIMIT_AUTO_HYST		5	/* resume this far below the end threshold */
#define CHG_POLICY_READ_FAIL_MAX	3

/*
 * Limits programmed while the system is suspended and software cannot watch
 * the battery temperature. They are deliberately conservative; the policy
 * restores the full charging table on resume.
 */
#define CHG_SUSPEND_CC_UA		500000
#define CHG_SUSPEND_FV_UV		4200000

enum pm7250b_msc_state {
	MSC_NONE,
	MSC_SEED,
	MSC_DSG,
	MSC_LAST,
	MSC_VSWITCH,
	MSC_VOVER,
	MSC_PULLBACK,
	MSC_FAST,
	MSC_TYPE,
	MSC_DLY,
	MSC_STEADY,
	MSC_TIERCNTING,
	MSC_RAISE,
	MSC_WAIT,
	MSC_RSTC,
	MSC_NEXT,
	MSC_NYET,
};

static const char * const msc_state_names[] = {
	[MSC_NONE] = "none",
	[MSC_SEED] = "seed",
	[MSC_DSG] = "discharge",
	[MSC_LAST] = "last",
	[MSC_VSWITCH] = "vswitch",
	[MSC_VOVER] = "vover",
	[MSC_PULLBACK] = "pullback",
	[MSC_FAST] = "fast",
	[MSC_TYPE] = "type",
	[MSC_DLY] = "dl",
	[MSC_STEADY] = "steady",
	[MSC_TIERCNTING] = "tiercing",
	[MSC_RAISE] = "raise",
	[MSC_WAIT] = "wait",
	[MSC_RSTC] = "rstc",
	[MSC_NEXT] = "next",
	[MSC_NYET] = "nyet",
};

enum pm7250b_chg_phase {
	CHG_PHASE_NONE,
	CHG_PHASE_TRICKLE,
	CHG_PHASE_FAST,
	CHG_PHASE_TAPER,
};

struct pm7250b_chg {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply *gauge;	/* optional, for the charge limit and policy */
	struct power_supply_battery_info *batinfo;
	struct thermal_cooling_device *cdev;
	struct delayed_work limit_work;
	struct delayed_work policy_work;
	struct mutex lock;	/* protects the fields below and the enable bit */
	bool user_inhibit;	/* userspace asked for inhibit-charge */
	bool limit_hold;	/* charge limit reached */
	bool policy_inhibit;	/* outside battery temperature range or thermal max */
	u8 start_thr;		/* 0 = end threshold minus CHG_LIMIT_AUTO_HYST */
	u8 end_thr;
	u32 base;
	bool sw_ctrl;		/* charge enable is driven by the command bit */
	int last_status;	/* the status userspace was last told about */
	u8 policy_read_failures;

	/* Pixel charging policy */
	bool policy_enabled;
	u32 temp_limits[CHG_MAX_TEMP_LIMITS];
	int temp_nb;
	u32 volt_limits[CHG_MAX_VOLT_LIMITS];
	int volt_nb;
	u32 *cc_limits;		/* (temp_nb - 1) * volt_nb, microamps */
	int cc_nb;
	u32 *thermal_limits;	/* microamps, descending */
	int thermal_nb;
	unsigned int thermal_state;
	int applied_cc;
	int applied_fv;

	/* Multi-step CV and IR-drop compensation state */
	u32 qg_base;
	u32 fv_uv_resolution;
	u32 fv_uv_margin_dpct;
	u32 cv_range_accuracy;
	u32 cv_otv_margin;
	u32 cv_debounce_cnt;
	u32 cv_tier_ov_cnt;
	u32 cv_tier_switch_cnt;
	u32 cv_update_interval;
	s32 zero_ibat_offset;
	int vbatt_idx;
	int temp_idx;
	int target_fv;
	int cc_max;
	int checked_cv_cnt;
	int checked_ov_cnt;
	int checked_tier_switch_cnt;
	int msc_state;
	bool msc_seeded;

	/* Wireless DCIN thermal coupling */
	struct power_supply *wlc_psy;
	struct thermal_cooling_device *wlc_cdev;
	const char *wlc_psy_name;
	u32 *wlc_thermal_limits;
	int wlc_thermal_nb;
	unsigned int wlc_thermal_state;
	bool wlc_override_fcc;
};

static int pm7250b_chg_read(struct pm7250b_chg *chg, unsigned int off,
			    unsigned int *val)
{
	return regmap_read(chg->regmap, chg->base + off, val);
}

static int pm7250b_chg_update_bits(struct pm7250b_chg *chg, unsigned int off,
				   unsigned int mask, unsigned int val)
{
	return regmap_update_bits(chg->regmap, chg->base + off, mask, val);
}

static int pm7250b_chg_read_cc(struct pm7250b_chg *chg, int *ua)
{
	unsigned int raw;
	int ret;

	ret = pm7250b_chg_read(chg, CHGR_FAST_CHARGE_CURRENT_CFG, &raw);
	if (ret)
		return ret;
	*ua = (raw & 0xff) * CHG_FCC_STEP_UA;
	return 0;
}

static int pm7250b_chg_write_cc(struct pm7250b_chg *chg, u32 ua)
{
	u32 raw = min(ua / CHG_FCC_STEP_UA, CHG_FCC_MAX_UA / CHG_FCC_STEP_UA);

	return pm7250b_chg_update_bits(chg, CHGR_FAST_CHARGE_CURRENT_CFG,
				       0xff, raw);
}

static int pm7250b_chg_read_fv(struct pm7250b_chg *chg, int *uv)
{
	unsigned int raw;
	int ret;

	ret = pm7250b_chg_read(chg, CHGR_FLOAT_VOLTAGE_CFG, &raw);
	if (ret)
		return ret;
	*uv = CHG_FV_MIN_UV + (raw & 0xff) * CHG_FV_STEP_UV;
	return 0;
}

static int pm7250b_chg_write_fv(struct pm7250b_chg *chg, u32 uv)
{
	u32 raw;

	if (uv < CHG_FV_MIN_UV)
		uv = CHG_FV_MIN_UV;
	if (uv > CHG_FV_MAX_UV)
		uv = CHG_FV_MAX_UV;
	raw = (uv - CHG_FV_MIN_UV) / CHG_FV_STEP_UV;

	return pm7250b_chg_update_bits(chg, CHGR_FLOAT_VOLTAGE_CFG, 0xff, raw);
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

static int pm7250b_chg_phase(struct pm7250b_chg *chg, int *phase)
{
	unsigned int stat;
	int ret;

	ret = pm7250b_chg_read(chg, CHGR_STATUS_1, &stat);
	if (ret)
		return ret;

	switch (FIELD_GET(CHGR_STATUS_MASK, stat)) {
	case CHGR_TRICKLE:
	case CHGR_PRE:
		*phase = CHG_PHASE_TRICKLE;
		break;
	case CHGR_FULLON:
		*phase = CHG_PHASE_FAST;
		break;
	case CHGR_TAPER:
		*phase = CHG_PHASE_TAPER;
		break;
	default:
		*phase = CHG_PHASE_NONE;
		break;
	}

	return 0;
}

static int pm7250b_chg_qg_voltage(struct pm7250b_chg *chg, int *uv)
{
	u8 data[2];
	u16 raw;
	int ret;

	if (!chg->qg_base)
		return -ENODATA;

	ret = regmap_bulk_read(chg->regmap,
			       chg->qg_base + QG_LAST_ADC_V_DATA0_REG,
			       data, sizeof(data));
	if (ret)
		return ret;

	raw = (u16)data[0] | ((u16)data[1] << 8);
	*uv = div_u64(194637ULL * raw, 1000);
	return 0;
}

static int pm7250b_chg_dcin_icl_write(struct pm7250b_chg *chg, u32 ua)
{
	u32 raw = min(ua / CHG_DCIN_ICL_STEP_UA,
		      CHG_DCIN_ICL_MAX_UA / CHG_DCIN_ICL_STEP_UA);

	return pm7250b_chg_update_bits(chg, DCDC_CFG_REF_MAX_PSNS_REG,
				       0xff, raw);
}

static int pm7250b_chg_dcin_icl_read(struct pm7250b_chg *chg, u32 *ua)
{
	unsigned int raw;
	int ret;

	ret = pm7250b_chg_read(chg, DCDC_CFG_REF_MAX_PSNS_REG, &raw);
	if (ret)
		return ret;
	*ua = (raw & 0xff) * CHG_DCIN_ICL_STEP_UA;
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

/* Write the enable bit from the user, charge limit and policy state, lock held */
static int pm7250b_chg_apply(struct pm7250b_chg *chg)
{
	bool inhibit = chg->user_inhibit || chg->limit_hold || chg->policy_inhibit;
	int ret;

	if (!chg->sw_ctrl)
		return -EOPNOTSUPP;

	ret = pm7250b_chg_update_bits(chg, CHARGING_ENABLE_CMD,
				      CHARGING_ENABLE_CMD_BIT,
				      inhibit ? 0 : CHARGING_ENABLE_CMD_BIT);
	if (!ret)
		dev_dbg(chg->dev, "charging %s\n",
			inhibit ? "inhibited" : "enabled");
	return ret;
}

static int pm7250b_chg_temp_idx(struct pm7250b_chg *chg, int temp_dc)
{
	int idx = 0;

	/* The CC table has temp_nb - 1 rows and the upper edge is allowed */
	while (idx < chg->temp_nb - 2 &&
	       temp_dc >= (int)chg->temp_limits[idx + 1])
		idx++;
	return idx;
}

static int pm7250b_chg_voltage_idx(struct pm7250b_chg *chg, int vbatt)
{
	int idx = 0;

	while (idx < chg->volt_nb - 1 &&
	       vbatt > (int)chg->volt_limits[idx])
		idx++;
	if (idx != chg->volt_nb - 1) {
		int vt = chg->volt_limits[idx];

		if (vt - vbatt < (int)(chg->fv_uv_resolution *
				      CHG_FV_HEADROOM_STEPS))
			idx++;
	}
	return idx;
}

static u32 pm7250b_chg_cc_ua(struct pm7250b_chg *chg, int ti, int vi)
{
	if (ti < 0 || ti >= chg->temp_nb - 1 ||
	    vi < 0 || vi >= chg->volt_nb)
		return 0;
	return chg->cc_limits[ti * chg->volt_nb + vi];
}

static int pm7250b_chg_round_fv(struct pm7250b_chg *chg, int vtier, int fv)
{
	u64 max_uv = (vtier / 1000) * chg->fv_uv_margin_dpct;

	if (max_uv && fv > (int)max_uv)
		fv = max_uv;
	if (chg->fv_uv_resolution)
		fv -= fv % chg->fv_uv_resolution;
	return fv;
}

static void pm7250b_chg_msc_reset(struct pm7250b_chg *chg)
{
	chg->vbatt_idx = -1;
	chg->temp_idx = -1;
	chg->target_fv = -1;
	chg->cc_max = -1;
	chg->checked_cv_cnt = 0;
	chg->checked_ov_cnt = 0;
	chg->checked_tier_switch_cnt = 0;
	chg->msc_state = MSC_NONE;
	chg->msc_seeded = false;
}

static int pm7250b_chg_msc_irdrop(struct pm7250b_chg *chg, int vbatt,
				  int ibatt, int temp_idx, int *vbatt_idx,
				  int *fv, int vchrg, int phase)
{
	const int vtier = chg->volt_limits[*vbatt_idx];
	const int cc_max = pm7250b_chg_cc_ua(chg, temp_idx, *vbatt_idx);
	int state;

	if (vbatt - vtier > (int)chg->cv_otv_margin) {
		int nfv = pm7250b_chg_round_fv(chg, vtier,
					       *fv - chg->fv_uv_resolution);

		if (nfv < vtier)
			nfv = vtier;
		*fv = nfv;
		chg->checked_ov_cnt = chg->cv_tier_ov_cnt;
		chg->checked_cv_cnt = 0;

		if (chg->checked_tier_switch_cnt > 0) {
			state = MSC_VSWITCH;
			*vbatt_idx = chg->vbatt_idx + 1;
		} else if (-ibatt == cc_max) {
			state = MSC_VOVER;
			chg->checked_ov_cnt *= 2;
		} else {
			state = MSC_PULLBACK;
		}
	} else if (phase == CHG_PHASE_FAST) {
		state = MSC_FAST;
		if (vchrg <= 0) {
			*fv = vtier;
		} else if (vchrg > vbatt) {
			*fv = pm7250b_chg_round_fv(chg, vtier,
						   vtier + (vchrg - vbatt));
		}
		if (chg->checked_cv_cnt == 0)
			chg->checked_cv_cnt = 1;
	} else if (phase == CHG_PHASE_TRICKLE) {
		state = MSC_TYPE;
		if (chg->checked_cv_cnt == 0)
			chg->checked_cv_cnt = 1;
	} else if (phase != CHG_PHASE_TAPER) {
		state = MSC_TYPE;
		chg->checked_cv_cnt = 0;
	} else if (chg->checked_ov_cnt) {
		state = MSC_DLY;
		chg->checked_ov_cnt--;
	} else if (vtier - vbatt < (int)chg->cv_range_accuracy) {
		state = MSC_STEADY;
	} else if (chg->checked_tier_switch_cnt >=
		   (int)chg->cv_tier_switch_cnt - 1) {
		state = MSC_TIERCNTING;
	} else {
		state = MSC_RAISE;
		*fv = pm7250b_chg_round_fv(chg, vtier,
					   *fv + chg->fv_uv_resolution);
		chg->checked_cv_cnt = chg->cv_debounce_cnt;
	}

	return state;
}

static int pm7250b_chg_msc_step(struct pm7250b_chg *chg, int vbatt, int ichg,
				int temp_dc, int vchrg, int phase)
{
	int old_state = chg->msc_state;
	int old_idx = chg->vbatt_idx;
	int old_temp_idx = chg->temp_idx;
	int old_fv = chg->target_fv;
	int old_cc = chg->cc_max;
	int ibatt = -ichg;	/* QG convention: positive while discharging */
	int vbatt_idx = chg->vbatt_idx;
	int temp_idx = pm7250b_chg_temp_idx(chg, temp_dc);
	int fv = chg->target_fv;
	int state;

	if (!chg->msc_seeded || temp_idx != chg->temp_idx ||
	    chg->target_fv < 0 || chg->vbatt_idx < 0) {
		state = MSC_SEED;
		if (vbatt_idx < 0)
			vbatt_idx = pm7250b_chg_voltage_idx(chg, vbatt);
		if (chg->checked_tier_switch_cnt == 0)
			chg->checked_cv_cnt = chg->cv_debounce_cnt;
	} else if (ibatt > chg->zero_ibat_offset) {
		state = MSC_DSG;
		vbatt_idx = pm7250b_chg_voltage_idx(chg, vbatt);
	} else if (vbatt_idx == chg->volt_nb - 1) {
		if (phase == CHG_PHASE_FAST)
			state = MSC_FAST;
		else if (phase != CHG_PHASE_TAPER)
			state = MSC_TYPE;
		else
			state = MSC_LAST;
	} else {
		const int cc_next_max = pm7250b_chg_cc_ua(chg, temp_idx,
							  vbatt_idx + 1);
		const int switch_cnt = chg->cv_tier_switch_cnt;

		state = pm7250b_chg_msc_irdrop(chg, vbatt, ibatt, temp_idx,
					       &vbatt_idx, &fv, vchrg, phase);

		if (chg->checked_cv_cnt > 0) {
			state = MSC_WAIT;
			chg->checked_cv_cnt--;
			if (-ibatt > cc_next_max)
				chg->checked_tier_switch_cnt = 0;
		} else if (-ibatt > cc_next_max) {
			state = MSC_RSTC;
			chg->checked_tier_switch_cnt = 0;
		} else if (chg->checked_tier_switch_cnt >= switch_cnt) {
			state = MSC_NEXT;
			vbatt_idx = chg->vbatt_idx + 1;
		} else {
			state = MSC_NYET;
			chg->checked_tier_switch_cnt++;
		}
	}

	if (vbatt_idx != chg->vbatt_idx) {
		fv = chg->volt_limits[vbatt_idx];
		chg->checked_tier_switch_cnt = 0;
		chg->checked_ov_cnt = 0;
	}

	chg->vbatt_idx = vbatt_idx;
	chg->temp_idx = temp_idx;
	chg->target_fv = fv;
	chg->cc_max = pm7250b_chg_cc_ua(chg, temp_idx, vbatt_idx);
	chg->msc_state = state;
	chg->msc_seeded = true;

	if (state != old_state || vbatt_idx != old_idx ||
	    temp_idx != old_temp_idx || fv != old_fv ||
	    chg->cc_max != old_cc)
		dev_dbg(chg->dev,
			"charge step %s: vbatt=%d ichg=%d temp=%d vchrg=%d phase=%d tier=%d temp_idx=%d fv=%d cc=%d\n",
			msc_state_names[state], vbatt, ichg, temp_dc, vchrg,
			phase, vbatt_idx, temp_idx, fv, chg->cc_max);

	return 0;
}

static int pm7250b_chg_wlc_online(struct pm7250b_chg *chg)
{
	union power_supply_propval val;
	int ret;

	if (!chg->wlc_psy && chg->wlc_psy_name)
		chg->wlc_psy = power_supply_get_by_name(chg->wlc_psy_name);
	if (!chg->wlc_psy)
		return 0;

	ret = power_supply_get_property(chg->wlc_psy,
					POWER_SUPPLY_PROP_ONLINE, &val);
	return ret ? 0 : val.intval;
}

/* Apply the temperature/voltage charge table and thermal limit, lock held */
static int pm7250b_chg_policy_apply(struct pm7250b_chg *chg)
{
	union power_supply_propval val;
	u32 fv = 0, fcc = 0;
	bool have_fcc = false;
	bool inhibit = false;
	int vbatt = 0, ichg = 0, temp_dc = 0, vchrg = 0, phase = 0;
	int ret, ret2;

	if (!chg->gauge)
		return 0;

	if (chg->temp_nb) {
		ret = power_supply_get_property(chg->gauge,
						POWER_SUPPLY_PROP_VOLTAGE_NOW,
						&val);
		if (ret)
			goto read_error;
		vbatt = val.intval;

		ret = power_supply_get_property(chg->gauge,
						POWER_SUPPLY_PROP_TEMP, &val);
		if (ret)
			goto read_error;
		temp_dc = val.intval;

		ret = power_supply_get_property(chg->gauge,
						POWER_SUPPLY_PROP_CURRENT_NOW,
						&val);
		if (ret)
			goto read_error;
		ichg = val.intval;

		if (pm7250b_chg_qg_voltage(chg, &vchrg))
			vchrg = 0;
		ret = pm7250b_chg_phase(chg, &phase);
		if (ret)
			goto read_error;

		chg->policy_read_failures = 0;
		if (temp_dc < (int)chg->temp_limits[0] ||
		    temp_dc > (int)chg->temp_limits[chg->temp_nb - 1]) {
			pm7250b_chg_msc_reset(chg);
			inhibit = true;
		} else {
			ret = pm7250b_chg_msc_step(chg, vbatt, ichg, temp_dc,
						   vchrg, phase);
			if (ret)
				return ret;
			fv = chg->target_fv;
			fcc = chg->cc_max;
			have_fcc = true;
		}
	}

	if (chg->thermal_nb) {
		bool wlc_override = chg->wlc_override_fcc &&
				    pm7250b_chg_wlc_online(chg) > 0;

		if (chg->thermal_state >= chg->thermal_nb) {
			inhibit = true;
		} else if (chg->thermal_state > 0 && !wlc_override) {
			u32 lim = chg->thermal_limits[chg->thermal_state];

			if (!have_fcc || lim < fcc)
				fcc = lim;
			have_fcc = true;
		}
	}

	if (have_fcc && !inhibit && (int)fcc != chg->applied_cc) {
		ret = pm7250b_chg_write_cc(chg, fcc);
		if (ret) {
			dev_err(chg->dev, "cannot set charge current %u: %d\n",
				fcc, ret);
			return ret;
		}
		chg->applied_cc = fcc;
		dev_dbg(chg->dev, "charge current %u uA\n", fcc);
	}

	if (fv && (int)fv != chg->applied_fv) {
		ret = pm7250b_chg_write_fv(chg, fv);
		if (ret) {
			dev_err(chg->dev, "cannot set float voltage %u: %d\n",
				fv, ret);
			return ret;
		}
		chg->applied_fv = fv;
		dev_dbg(chg->dev, "float voltage %u uV\n", fv);
	}

	if (inhibit != chg->policy_inhibit) {
		chg->policy_inhibit = inhibit;
		dev_dbg(chg->dev, "charge policy %s\n",
			 inhibit ? "inhibited" : "resumed");
	}

	return pm7250b_chg_apply(chg);

read_error:
	if (chg->policy_read_failures < U8_MAX)
		chg->policy_read_failures++;
	if (chg->policy_read_failures < CHG_POLICY_READ_FAIL_MAX)
		return ret;

	if (!chg->policy_inhibit) {
		pm7250b_chg_msc_reset(chg);
		chg->policy_inhibit = true;
		dev_warn(chg->dev,
			 "cannot read the battery gauge (%d), charging inhibited\n",
			 ret);
	}
	ret2 = pm7250b_chg_apply(chg);
	return ret2 ? ret2 : ret;
}

static int pm7250b_chg_cdev_get_max_state(struct thermal_cooling_device *cdev,
					   unsigned long *state)
{
	struct pm7250b_chg *chg = cdev->devdata;

	*state = chg->thermal_nb;
	return 0;
}

static int pm7250b_chg_cdev_get_cur_state(struct thermal_cooling_device *cdev,
					   unsigned long *state)
{
	struct pm7250b_chg *chg = cdev->devdata;

	*state = chg->thermal_state;
	return 0;
}

static int pm7250b_chg_cdev_set_cur_state(struct thermal_cooling_device *cdev,
					   unsigned long state)
{
	struct pm7250b_chg *chg = cdev->devdata;
	int ret = 0;

	if (state > chg->thermal_nb)
		return -EINVAL;

	mutex_lock(&chg->lock);
	if (chg->thermal_state != state) {
		chg->thermal_state = state;
		ret = pm7250b_chg_policy_apply(chg);
		if (ret)
			dev_err(chg->dev, "cannot apply thermal state %lu: %d\n",
				state, ret);
	}
	mutex_unlock(&chg->lock);

	return ret;
}

static const struct thermal_cooling_device_ops pm7250b_chg_cdev_ops = {
	.get_max_state = pm7250b_chg_cdev_get_max_state,
	.get_cur_state = pm7250b_chg_cdev_get_cur_state,
	.set_cur_state = pm7250b_chg_cdev_set_cur_state,
};

static int pm7250b_chg_wlc_cdev_get_max_state(struct thermal_cooling_device *cdev,
					      unsigned long *state)
{
	struct pm7250b_chg *chg = cdev->devdata;

	*state = chg->wlc_thermal_nb;
	return 0;
}

static int pm7250b_chg_wlc_cdev_get_cur_state(struct thermal_cooling_device *cdev,
					      unsigned long *state)
{
	struct pm7250b_chg *chg = cdev->devdata;

	*state = chg->wlc_thermal_state;
	return 0;
}

static int pm7250b_chg_wlc_cdev_set_cur_state(struct thermal_cooling_device *cdev,
					      unsigned long state)
{
	struct pm7250b_chg *chg = cdev->devdata;
	u32 icl = CHG_DCIN_ICL_MAX_UA, applied = 0;
	int ret;

	if (state > chg->wlc_thermal_nb)
		return -EINVAL;

	if (state == chg->wlc_thermal_nb)
		icl = 0;
	else if (state > 0)
		icl = chg->wlc_thermal_limits[state];

	mutex_lock(&chg->lock);
	ret = pm7250b_chg_dcin_icl_write(chg, icl);
	if (!ret) {
		chg->wlc_thermal_state = state;
		if (!pm7250b_chg_dcin_icl_read(chg, &applied))
			dev_dbg(chg->dev,
				"wireless thermal state %lu: DCIN ICL %u uA\n",
				state, applied);
	}
	mutex_unlock(&chg->lock);

	return ret;
}

static const struct thermal_cooling_device_ops pm7250b_chg_wlc_cdev_ops = {
	.get_max_state = pm7250b_chg_wlc_cdev_get_max_state,
	.get_cur_state = pm7250b_chg_wlc_cdev_get_cur_state,
	.set_cur_state = pm7250b_chg_wlc_cdev_set_cur_state,
};

static int pm7250b_chg_parse_policy(struct pm7250b_chg *chg)
{
	struct device *dev = chg->dev;
	struct device_node *wlc_np;
	u32 *raw_cc, tmp;
	u64 capacity_ma, ua;
	int i, n;

	if (!chg->sw_ctrl)
		return 0;

	chg->qg_base = 0;
	device_property_read_u32(dev, "qcom,qg-base", &chg->qg_base);
	if (device_property_read_u32(dev, "google,fv-uv-resolution",
				     &chg->fv_uv_resolution))
		chg->fv_uv_resolution = CHG_FV_RESOLUTION_UV;
	if (device_property_read_u32(dev, "google,fv-uv-margin-dpct",
				     &chg->fv_uv_margin_dpct))
		chg->fv_uv_margin_dpct = 1020;
	if (device_property_read_u32(dev, "google,cv-range-accuracy",
				     &chg->cv_range_accuracy))
		chg->cv_range_accuracy = chg->fv_uv_resolution / 2;
	if (device_property_read_u32(dev, "google,cv-otv-margin",
				     &chg->cv_otv_margin))
		chg->cv_otv_margin = 110000;
	if (device_property_read_u32(dev, "google,cv-debounce-cnt",
				     &chg->cv_debounce_cnt))
		chg->cv_debounce_cnt = 3;
	if (device_property_read_u32(dev, "google,cv-tier-ov-cnt",
				     &chg->cv_tier_ov_cnt))
		chg->cv_tier_ov_cnt = 1;
	if (device_property_read_u32(dev, "google,cv-tier-switch-cnt",
				     &chg->cv_tier_switch_cnt))
		chg->cv_tier_switch_cnt = 3;
	if (device_property_read_u32(dev, "google,cv-update-interval",
				     &chg->cv_update_interval))
		chg->cv_update_interval = CHG_POLICY_POLL_MS;
	if (!device_property_read_u32(dev, "google,zero-ibat-offset", &tmp))
		chg->zero_ibat_offset = (s32)tmp;

	chg->wlc_override_fcc = device_property_read_bool(dev,
					"google,therm-wlc-overrides-fcc");
	if (device_property_read_string(dev, "google,wlc-psy-name",
					&chg->wlc_psy_name))
		chg->wlc_psy_name = "wireless";

	if (device_property_present(dev, "google,wlc-thermal-mitigation")) {
		n = device_property_count_u32(dev,
					      "google,wlc-thermal-mitigation");
		if (n <= 0 || n > 32)
			return dev_err_probe(dev, -EINVAL,
					     "invalid google,wlc-thermal-mitigation\n");
		chg->wlc_thermal_limits = devm_kcalloc(dev, n,
				sizeof(*chg->wlc_thermal_limits), GFP_KERNEL);
		if (!chg->wlc_thermal_limits)
			return -ENOMEM;
		if (device_property_read_u32_array(dev,
				"google,wlc-thermal-mitigation",
				chg->wlc_thermal_limits, n))
			return dev_err_probe(dev, -EINVAL,
					     "cannot read google,wlc-thermal-mitigation\n");
		for (i = 0; i < n; i++) {
			if (!chg->wlc_thermal_limits[i] ||
			    (i && chg->wlc_thermal_limits[i] >=
				  chg->wlc_thermal_limits[i - 1]))
				return dev_err_probe(dev, -EINVAL,
						     "google,wlc-thermal-mitigation must be positive and descending\n");
		}
		chg->wlc_thermal_nb = n;
	}

	if (device_property_present(dev, "google,thermal-mitigation")) {
		n = device_property_count_u32(dev, "google,thermal-mitigation");
		if (n <= 0 || n > 32)
			return dev_err_probe(dev, -EINVAL,
					     "invalid google,thermal-mitigation\n");
		chg->thermal_limits = devm_kcalloc(dev, n, sizeof(*chg->thermal_limits),
						   GFP_KERNEL);
		if (!chg->thermal_limits)
			return -ENOMEM;
		if (device_property_read_u32_array(dev, "google,thermal-mitigation",
						   chg->thermal_limits, n))
			return dev_err_probe(dev, -EINVAL,
					     "cannot read google,thermal-mitigation\n");
		for (i = 0; i < n; i++) {
			if (!chg->thermal_limits[i] ||
			    (i && chg->thermal_limits[i] >= chg->thermal_limits[i - 1]))
				return dev_err_probe(dev, -EINVAL,
						     "google,thermal-mitigation must be positive and descending\n");
		}
		chg->thermal_nb = n;
	}

	if (!device_property_present(dev, "google,chg-temp-limits"))
		goto out;

	n = device_property_count_u32(dev, "google,chg-temp-limits");
	if (n < 2 || n > CHG_MAX_TEMP_LIMITS)
		return dev_err_probe(dev, -EINVAL,
				     "invalid google,chg-temp-limits\n");
	chg->temp_nb = n;
	if (device_property_read_u32_array(dev, "google,chg-temp-limits",
					   chg->temp_limits, n))
		return dev_err_probe(dev, -EINVAL,
				     "cannot read google,chg-temp-limits\n");
	for (i = 1; i < n; i++) {
		if (chg->temp_limits[i] <= chg->temp_limits[i - 1])
			return dev_err_probe(dev, -EINVAL,
					     "google,chg-temp-limits must be ascending\n");
	}

	n = device_property_count_u32(dev, "google,chg-cv-limits");
	if (n < 1 || n > CHG_MAX_VOLT_LIMITS)
		return dev_err_probe(dev, -EINVAL,
				     "invalid google,chg-cv-limits\n");
	chg->volt_nb = n;
	if (device_property_read_u32_array(dev, "google,chg-cv-limits",
					   chg->volt_limits, n))
		return dev_err_probe(dev, -EINVAL,
				     "cannot read google,chg-cv-limits\n");
	for (i = 1; i < n; i++) {
		if (chg->volt_limits[i] <= chg->volt_limits[i - 1])
			return dev_err_probe(dev, -EINVAL,
					     "google,chg-cv-limits must be ascending\n");
	}

	chg->cc_nb = (chg->temp_nb - 1) * chg->volt_nb;
	if (device_property_count_u32(dev, "google,chg-cc-limits") != chg->cc_nb)
		return dev_err_probe(dev, -EINVAL,
				     "google,chg-cc-limits size does not match the temp and voltage tables\n");

	if (!chg->batinfo || chg->batinfo->charge_full_design_uah <= 0)
		return dev_err_probe(dev, -EINVAL,
				     "charge policy needs monitored-battery design capacity\n");
	capacity_ma = chg->batinfo->charge_full_design_uah / 1000;

	raw_cc = devm_kcalloc(dev, chg->cc_nb, sizeof(*raw_cc), GFP_KERNEL);
	chg->cc_limits = devm_kcalloc(dev, chg->cc_nb,
				      sizeof(*chg->cc_limits), GFP_KERNEL);
	if (!raw_cc || !chg->cc_limits)
		return -ENOMEM;
	if (device_property_read_u32_array(dev, "google,chg-cc-limits",
					   raw_cc, chg->cc_nb))
		return dev_err_probe(dev, -EINVAL,
				     "cannot read google,chg-cc-limits\n");
	for (i = 0; i < chg->cc_nb; i++) {
		/* Percent of C-rate; 100 = capacity * 10 uA per mAh */
		ua = (u64)raw_cc[i] * capacity_ma * 10;
		if (ua > U32_MAX)
			return dev_err_probe(dev, -EINVAL,
					     "google,chg-cc-limits entry overflows\n");
		chg->cc_limits[i] = (u32)ua;
	}
	chg->policy_enabled = true;

out:
	if (chg->thermal_nb) {
		chg->cdev = devm_thermal_of_cooling_device_register(dev, 0,
				"pm7250b-charger", chg,
				&pm7250b_chg_cdev_ops);
		if (IS_ERR(chg->cdev))
			return dev_err_probe(dev, PTR_ERR(chg->cdev),
					     "cannot register charge cooling device\n");
	}

	if (chg->wlc_thermal_nb) {
		wlc_np = of_parse_phandle(dev->of_node, "google,wlc-charger", 0);
		if (!wlc_np)
			return dev_err_probe(dev, -EINVAL,
					     "wireless thermal mitigation needs google,wlc-charger\n");
		chg->wlc_cdev = devm_thermal_of_child_cooling_device_register(dev,
				wlc_np, "pm7250b-wlc", chg,
				&pm7250b_chg_wlc_cdev_ops);
		of_node_put(wlc_np);
		if (IS_ERR(chg->wlc_cdev))
			return dev_err_probe(dev, PTR_ERR(chg->wlc_cdev),
					     "cannot register wireless DCIN cooling device\n");
	}

	return 0;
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
		dev_dbg(chg->dev, "charge limit %s\n",
			 hold ? "reached, charging stopped" : "released");
		pm7250b_chg_apply(chg);
	}
}

/*
 * The charger changes state on its own (charging, full, paused) with no
 * interrupt this driver takes, and only settles some time after a plug-in
 * or a charge request. Tell userspace when the status it reads has changed.
 */
static void pm7250b_chg_limit_work(struct work_struct *work)
{
	struct pm7250b_chg *chg = container_of(to_delayed_work(work),
					       struct pm7250b_chg, limit_work);
	bool changed = false;
	int status;

	mutex_lock(&chg->lock);
	pm7250b_chg_limit_eval(chg);
	if (!pm7250b_chg_status(chg, &status) && status != chg->last_status) {
		chg->last_status = status;
		changed = true;
	}
	mutex_unlock(&chg->lock);

	if (changed)
		power_supply_changed(chg->psy);

	schedule_delayed_work(&chg->limit_work,
			      msecs_to_jiffies(CHG_LIMIT_POLL_MS));
}

static irqreturn_t pm7250b_chg_plugin_irq(int irq, void *data)
{
	struct pm7250b_chg *chg = data;

	power_supply_changed(chg->psy);
	mod_delayed_work(system_wq, &chg->limit_work,
			 msecs_to_jiffies(CHG_STATUS_SETTLE_MS));
	if (chg->policy_enabled || chg->thermal_nb)
		mod_delayed_work(system_wq, &chg->policy_work,
				 msecs_to_jiffies(CHG_STATUS_SETTLE_MS));
	return IRQ_HANDLED;
}

static void pm7250b_chg_policy_work(struct work_struct *work)
{
	struct pm7250b_chg *chg = container_of(to_delayed_work(work),
					       struct pm7250b_chg, policy_work);
	int ret;

	mutex_lock(&chg->lock);
	ret = pm7250b_chg_policy_apply(chg);
	mutex_unlock(&chg->lock);
	if (ret)
		dev_dbg(chg->dev, "charge policy evaluation failed: %d\n", ret);

	schedule_delayed_work(&chg->policy_work,
			      msecs_to_jiffies(chg->cv_update_interval ?:
					       CHG_POLICY_POLL_MS));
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
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return pm7250b_chg_read_cc(chg, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return pm7250b_chg_read_fv(chg, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		/* The limit in force, after the input current limit search */
		ret = pm7250b_chg_read(chg, AICL_ICL_STATUS, &stat);
		if (ret)
			return ret;
		val->intval = stat * AICL_ICL_STEP_UA;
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
				dev_dbg(chg->dev, "charging %s by userspace request\n",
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

	if (!ret)
		mod_delayed_work(system_wq, &chg->limit_work,
				 msecs_to_jiffies(CHG_STATUS_SETTLE_MS));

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
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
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
	int irq, ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
	chg->end_thr = 100;
	chg->applied_cc = -1;
	chg->applied_fv = -1;
	mutex_init(&chg->lock);
	pm7250b_chg_msc_reset(chg);
	platform_set_drvdata(pdev, chg);

	ret = devm_delayed_work_autocancel(dev, &chg->limit_work,
					   pm7250b_chg_limit_work);
	if (ret)
		return ret;
	ret = devm_delayed_work_autocancel(dev, &chg->policy_work,
					   pm7250b_chg_policy_work);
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

	/*
	 * The Pixel 5a's bootloader leaves the input current limit in USB
	 * mode (500 mA), which the charger then keeps whatever is plugged
	 * in. Let the charger set it from the adapter it
	 * detects, as the vendor driver does when nothing asks for a limit:
	 * 500 mA for a USB port, USBIN_CURRENT_LIMIT_CFG for a charger.
	 */
	ret = regmap_set_bits(chg->regmap, chg->base + USBIN_ICL_OPTIONS,
			      USBIN_MODE_CHG_BIT);
	if (!ret)
		ret = regmap_clear_bits(chg->regmap,
					chg->base + CMD_ICL_OVERRIDE,
					ICL_OVERRIDE_BIT);
	if (ret)
		return dev_err_probe(dev, ret,
				     "cannot set the input current limit mode\n");

	dev_dbg(dev,
		"CHGR_CFG2=0x%02x (CHG_EN_SRC=%s, CHG_EN_POLARITY=%s) ENABLE_CMD=0x%02x STATUS_1=0x%02x: %s\n",
		 cfg2, (cfg2 & CHG_EN_SRC_BIT) ? "pin" : "command",
		 (cfg2 & CHG_EN_POLARITY_BIT) ? "1" : "0", cmd, stat,
		 chg->sw_ctrl ? "charge control via command bit (active high)" :
				"pin controlled, charge control disabled");

	if (device_property_present(dev, "power-supplies")) {
		chg->gauge = devm_power_supply_get_by_reference(dev, "power-supplies");
		if (IS_ERR_OR_NULL(chg->gauge))
			return dev_err_probe(dev,
					     IS_ERR(chg->gauge) ? PTR_ERR(chg->gauge) :
					     -EPROBE_DEFER,
					     "cannot get the fuel gauge\n");
	}

	cfg.drv_data = chg;
	cfg.fwnode = dev_fwnode(dev);

	chg->psy = devm_power_supply_register(dev, &pm7250b_chg_desc, &cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "failed to register power supply\n");

	if (device_property_present(dev, "monitored-battery")) {
		ret = power_supply_get_battery_info(chg->psy, &chg->batinfo);
		if (ret)
			return dev_err_probe(dev, ret,
					     "cannot read battery data\n");
	}

	ret = pm7250b_chg_parse_policy(chg);
	if (ret)
		return ret;

	/*
	 * Without it nothing tells userspace about a plug or unplug, and the
	 * state it last read stays on screen.
	 */
	irq = platform_get_irq_byname_optional(pdev, "usb-plugin");
	if (irq > 0) {
		ret = devm_request_threaded_irq(dev, irq, NULL,
						pm7250b_chg_plugin_irq,
						IRQF_ONESHOT, "usb-plugin", chg);
		if (ret)
			return dev_err_probe(dev, ret,
					     "cannot request the plug-in interrupt\n");
	} else if (irq != -ENXIO) {
		return dev_err_probe(dev, irq, "no plug-in interrupt\n");
	}

	if (chg->gauge) {
		schedule_delayed_work(&chg->limit_work,
				      msecs_to_jiffies(CHG_LIMIT_POLL_MS));
		if (chg->policy_enabled || chg->thermal_nb)
			schedule_delayed_work(&chg->policy_work, 0);
	}

	return 0;
}

static void pm7250b_chg_remove(struct platform_device *pdev)
{
	struct pm7250b_chg *chg = platform_get_drvdata(pdev);

	if (chg->wlc_psy)
		power_supply_put(chg->wlc_psy);
}

static int pm7250b_chg_suspend(struct device *dev)
{
	struct pm7250b_chg *chg = dev_get_drvdata(dev);
	int ret = 0;

	cancel_delayed_work_sync(&chg->limit_work);
	cancel_delayed_work_sync(&chg->policy_work);

	if (chg->policy_enabled && chg->sw_ctrl) {
		mutex_lock(&chg->lock);
		ret = pm7250b_chg_policy_apply(chg);
		if (ret) {
			chg->policy_inhibit = true;
			ret = pm7250b_chg_apply(chg);
		} else if (!chg->policy_inhibit) {
			ret = pm7250b_chg_write_cc(chg, CHG_SUSPEND_CC_UA);
			if (!ret) {
				chg->applied_cc = CHG_SUSPEND_CC_UA;
				ret = pm7250b_chg_write_fv(chg,
							   CHG_SUSPEND_FV_UV);
			}
			if (!ret) {
				chg->applied_fv = CHG_SUSPEND_FV_UV;
			} else {
				dev_err(chg->dev,
					"cannot set suspend charge limits: %d\n",
					ret);
				chg->policy_inhibit = true;
				ret = pm7250b_chg_apply(chg);
			}
		}
		mutex_unlock(&chg->lock);
	}

	dev_dbg(chg->dev, "suspend: delayed work quiesced\n");
	return ret;
}

static int pm7250b_chg_resume(struct device *dev)
{
	struct pm7250b_chg *chg = dev_get_drvdata(dev);

	if (chg->gauge) {
		schedule_delayed_work(&chg->limit_work,
				      msecs_to_jiffies(CHG_LIMIT_POLL_MS));
		if (chg->policy_enabled || chg->thermal_nb)
			schedule_delayed_work(&chg->policy_work, 0);
	}
	dev_dbg(chg->dev, "resume: delayed work restarted\n");
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pm7250b_chg_pm_ops, pm7250b_chg_suspend,
				pm7250b_chg_resume);

static const struct of_device_id pm7250b_chg_of_match[] = {
	{ .compatible = "qcom,pm7250b-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, pm7250b_chg_of_match);

static struct platform_driver pm7250b_chg_driver = {
	.probe = pm7250b_chg_probe,
	.remove = pm7250b_chg_remove,
	.driver = {
		.name = "qcom-pm7250b-charger",
		.of_match_table = pm7250b_chg_of_match,
		.pm = pm_sleep_ptr(&pm7250b_chg_pm_ops),
	},
};
module_platform_driver(pm7250b_chg_driver);

MODULE_DESCRIPTION("Qualcomm PM7250B charger status, charge policy and thermal mitigation");
MODULE_LICENSE("GPL");
