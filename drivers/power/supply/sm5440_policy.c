// SPDX-License-Identifier: GPL-2.0-only
/*
 * What the SM5440 direct charger may ask for.
 *
 * The steps and the temperatures are those of Samsung for the battery of the
 * Galaxy Tab S9 Ultra, from its device tree (gts9uwifi_eur_open_w00_r03.dts)
 * and drivers/battery of its kernel. Where the driver had a stricter limit
 * before, that one stays.
 */

#include <linux/array_size.h>
#include <linux/math.h>
#include <linux/minmax.h>

#include "sm5440_policy.h"

#define SM5440_START_MA			2000
#define SM5440_RAMP_MA			150
#define SM5440_NO_TEMP_MA		3000
#define SM5440_TOPOFF_MA		900

/* The chip's own input limit stays this far above the Request. */
#define SM5440_LIMIT_OFFSET_MA		300
#define SM5440_LIMIT_MAX_MA		4800

#define SM5440_VBATREG_OFFSET_MV	50
#define SM5440_VBATREG_MAX_MV		4400

#define SM5440_HEADROOM_MV		1100

/* Stops */
#define SM5440_IBUS_STOP_MA		5000
#define SM5440_VBUS_STOP_MV		10800
#define SM5440_VBAT_STOP_MV		4450
#define SM5440_BATTERY_STOP_MV		4440
#define SM5440_DIE_STOP_DC		1100

/*
 * A step ends when the battery has come near its voltage and takes no more
 * than the current of the next one. The charge picks the first step only.
 */
static const struct {
	int until_mv;
	int input_ma;
	int below_soc;
} sm5440_steps[] = {
	{ 4250, 4500, 62 },
	{ 4420, 4100, 79 },
	{ 4440, 2000, 100 },
};

#define SM5440_LAST_STEP		(ARRAY_SIZE(sm5440_steps) - 1)
#define SM5440_STEP_MARGIN_MV		40
#define SM5440_STEP_CHECKS		3

/* ADC values of the thermistor at the pump, from 90 C down in steps of 5 C */
static const int sm5440_therm_adc[] = {
	116, 138, 163, 193, 228, 269, 317, 374, 440, 515, 597, 690, 790, 895,
	1002, 1114, 1218, 1320, 1412, 1492, 1562, 1617, 1664,
};

int sm5440_therm_dc(int adc)
{
	const int *t = sm5440_therm_adc;
	int last = ARRAY_SIZE(sm5440_therm_adc) - 1;
	int i;

	/* An open or shorted thermistor says nothing about the pump. */
	if (adc < t[0] || adc > t[last])
		return SM5440_NO_TEMP;
	for (i = 1; i < last && adc > t[i]; i++)
		;

	return 900 - 50 * i + 50 * (t[i] - adc) / (t[i] - t[i - 1]);
}

/* What TCPM's least power of 15 W needs at this voltage, in steps of 50 mA */
int sm5440_floor_ma(int mv)
{
	return DIV_ROUND_UP(DIV_ROUND_UP(15000000, mv), 50) * 50;
}

/*
 * How warm the battery is: 0, 1 from 38 C, 2 from 40 C. Samsung has a second,
 * higher set of limits for a dark screen, which is not visible from here.
 */
static int sm5440_warm(int warm, int dc)
{
	switch (warm) {
	case 0:
		return dc >= 400 ? 2 : dc >= 380 ? 1 : 0;
	case 1:
		return dc >= 400 ? 2 : dc <= 370 ? 0 : 1;
	default:
		return dc <= 370 ? 0 : dc <= 390 ? 1 : 2;
	}
}

static int sm5440_target_ma(const struct sm5440_policy *p,
			    const struct sm5440_reading *r)
{
	int ma = sm5440_steps[p->step].input_ma;

	if (p->warm == 1)
		ma = min(ma, 2200);
	if (p->warm == 2 || p->therm_hot || p->die_hot)
		ma = min(ma, 1700);
	if (r->battery_dc < 150)
		ma = min(ma, 1300);
	else if (r->battery_dc < 180)
		ma = min(ma, 3900);
	if (r->therm_dc == SM5440_NO_TEMP)
		ma = min(ma, SM5440_NO_TEMP_MA);

	return rounddown(min(ma, r->source_ma), 50);
}

int sm5440_policy_limit_ma(const struct sm5440_policy *p)
{
	return min(p->request_ma + SM5440_LIMIT_OFFSET_MA, SM5440_LIMIT_MAX_MA);
}

/* The voltage at which the chip itself starts to hold the battery */
int sm5440_policy_vbatreg_mv(const struct sm5440_policy *p)
{
	return min(sm5440_steps[p->step].until_mv + SM5440_VBATREG_OFFSET_MV,
		   SM5440_VBATREG_MAX_MV);
}

void sm5440_policy_begin(struct sm5440_policy *p,
			 const struct sm5440_reading *r)
{
	*p = (struct sm5440_policy){ };

	while (p->step < SM5440_LAST_STEP &&
	       r->soc >= sm5440_steps[p->step].below_soc)
		p->step++;
	p->warm = sm5440_warm(0, r->battery_dc);
	p->target_ma = sm5440_target_ma(p, r);
	p->request_ma = min(p->target_ma, SM5440_START_MA);
	p->bus_mv = clamp(roundup(r->battery_mv * 2 + SM5440_HEADROOM_MV, 20),
			  SM5440_MIN_BUS_MV, SM5440_MAX_BUS_MV);
}

static void sm5440_update_limits(struct sm5440_policy *p,
				 const struct sm5440_reading *r)
{
	p->warm = sm5440_warm(p->warm, r->battery_dc);

	if (r->therm_dc != SM5440_NO_TEMP) {
		if (r->therm_dc >= 650)
			p->therm_hot = true;
		else if (r->therm_dc <= 420 && r->battery_dc <= 390)
			p->therm_hot = false;
	}
	/* Samsung only regulates the die, at 120 C. */
	if (r->die_dc >= 900)
		p->die_hot = true;
	else if (r->die_dc <= 700)
		p->die_hot = false;

	if (p->step < SM5440_LAST_STEP &&
	    r->battery_mv + SM5440_STEP_MARGIN_MV >=
	    sm5440_steps[p->step].until_mv &&
	    r->ibus_ma <= sm5440_steps[p->step + 1].input_ma) {
		if (++p->step_hits >= SM5440_STEP_CHECKS) {
			p->step++;
			p->step_hits = 0;
			p->cv = false;
			p->cv_seen = false;
		}
	} else {
		p->step_hits = 0;
	}

	p->target_ma = sm5440_target_ma(p, r);
	p->request_ma = min(p->request_ma, p->target_ma);
}

/*
 * On the way up the Request holds the current back, not the voltage: either
 * the source gives a little more than it was asked for, or the bus is at its
 * ceiling already.
 */
static bool sm5440_can_ramp(const struct sm5440_policy *p,
			    const struct sm5440_reading *r)
{
	return !p->cv && p->request_ma < p->target_ma &&
	       r->ibus_ma <= p->target_ma &&
	       (r->ibus_ma > p->request_ma + 50 || p->at_ceiling);
}

/*
 * The next voltage of the bus. It rises until the wanted current flows. Once
 * the battery limits the current, more voltage is only heat in the pump, so
 * it falls until the chip lets go of the battery's voltage.
 */
static void sm5440_update_bus(struct sm5440_policy *p,
			      const struct sm5440_reading *r)
{
	int until_mv = sm5440_steps[p->step].until_mv;
	int gain = r->ibus_ma - p->last_ibus_ma;
	bool held = r->regulating || r->battery_mv >= until_mv;

	if (held)
		p->cv = p->cv_seen = true;
	else if (r->battery_mv < until_mv - 15)
		p->cv = false;

	/* Three raises without more current: the voltage does not help. */
	if (p->raised)
		p->flat = gain < 25 ? p->flat + 1 : 0;
	p->raised = false;
	p->last_ibus_ma = r->ibus_ma;

	if (held) {
		p->bus_mv -= r->regulating ? 40 : 20;
		p->flat = 0;
	} else if (sm5440_can_ramp(p, r)) {
		p->flat = 0;
		p->request_ma = min(p->request_ma + SM5440_RAMP_MA,
				    p->target_ma);
	} else if (r->ibus_ma > p->request_ma + 50) {
		p->bus_mv -= r->ibus_ma > p->request_ma + 200 ? 40 : 20;
	} else if (p->flat >= 3 && p->request_ma < p->target_ma) {
		p->flat = 0;
		p->request_ma = min(p->request_ma + SM5440_RAMP_MA,
				    p->target_ma);
	} else if (p->flat >= 3) {
		p->flat = 0;
		p->bus_mv -= 120;
		p->hold = 30;
	} else if (r->ibus_ma >= p->request_ma - 100) {
		if (!p->cv)
			p->request_ma = min(p->request_ma + SM5440_RAMP_MA,
					    p->target_ma);
	} else if (p->hold) {
		p->hold--;
	} else if (!p->cv) {
		p->bus_mv += p->cv_seen ? 20 : 40;
		p->raised = true;
	}
}

/* Keep the bus above twice the battery and inside what the source offers. */
static void sm5440_clamp_bus(struct sm5440_policy *p,
			     const struct sm5440_reading *r)
{
	int floor_mv = max(r->vbat_mv * 2 + 200, SM5440_MIN_BUS_MV);
	int ceil_mv;

	/* 0.5 Ohm from the source to the battery */
	ceil_mv = r->battery_mv * 2 + max(p->target_ma / 2, SM5440_HEADROOM_MV);
	ceil_mv = min3(ceil_mv, SM5440_MAX_BUS_MV, r->source_mv);

	p->at_ceiling = p->bus_mv >= ceil_mv;
	if (p->at_ceiling) {
		p->bus_mv = ceil_mv;
		p->raised = false;
	}
	if (p->bus_mv < floor_mv)
		p->bus_mv = min(floor_mv + 19, ceil_mv);
	p->bus_mv = rounddown(p->bus_mv, 20);
}

/* One second of the loop: sets what to ask for next. */
enum sm5440_verdict sm5440_policy_run(struct sm5440_policy *p,
				      const struct sm5440_reading *r)
{
	sm5440_update_limits(p, r);
	sm5440_update_bus(p, r);
	sm5440_clamp_bus(p, r);

	if (p->cv_seen && r->ibus_ma < SM5440_TOPOFF_MA)
		p->low_hits++;
	else
		p->low_hits = 0;
	if (p->low_hits >= 10)
		return SM5440_DONE;

	p->idle_hits = r->ibus_ma < 200 ? p->idle_hits + 1 : 0;

	return p->idle_hits >= 10 ? SM5440_IDLE : SM5440_RUN;
}

/*
 * The current of a Request that TCPM and the source take, or 0. TCPM checks
 * the new current against the old voltage.
 */
int sm5440_policy_request_ma(const struct sm5440_policy *p, int old_mv,
			     int source_ma)
{
	int ma = max(p->request_ma, sm5440_floor_ma(min(old_mv, p->bus_mv)));

	return ma <= source_ma ? ma : 0;
}

/* Why the pump has to stop, or NULL */
const char *sm5440_policy_fault(const struct sm5440_reading *r)
{
	if (r->ibus_ma > SM5440_IBUS_STOP_MA)
		return "input current";
	if (r->vbus_mv > SM5440_VBUS_STOP_MV)
		return "bus voltage";
	if (r->vbat_mv > SM5440_VBAT_STOP_MV ||
	    r->battery_mv >= SM5440_BATTERY_STOP_MV)
		return "battery voltage";
	if (r->battery_dc >= SM5440_BATTERY_HOT_DC)
		return "battery hot";
	if (r->battery_dc < SM5440_BATTERY_COLD_DC)
		return "battery cold";
	if (r->die_dc >= SM5440_DIE_STOP_DC)
		return "pump hot";
	if (r->soc >= SM5440_SOC_STOP)
		return "charge level";

	return NULL;
}
