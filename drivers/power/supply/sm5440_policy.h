/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * What the SM5440 direct charger may ask for. No I/O here.
 */
#ifndef __SM5440_POLICY_H__
#define __SM5440_POLICY_H__

#include <linux/types.h>

/* No reading of the thermistor at the pump */
#define SM5440_NO_TEMP		(-100000)

#define SM5440_MIN_BUS_MV	8200
#define SM5440_MAX_BUS_MV	10500

/* The charge, as the gauge counts it, between which the pump runs */
#define SM5440_SOC_START	5
#define SM5440_SOC_STOP		90

/* The battery's temperature between which the pump runs, in 0.1 C */
#define SM5440_BATTERY_COLD_DC	100
#define SM5440_BATTERY_HOT_DC	420

enum sm5440_verdict {
	SM5440_RUN,
	SM5440_DONE,		/* the switching charger does the rest */
	SM5440_IDLE,		/* no current flows */
};

/* One reading of everything. Temperatures are in tenths of a degree. */
struct sm5440_reading {
	int battery_mv;		/* fuel gauge */
	int battery_dc;
	int vbat_mv;		/* the pump's ADC */
	int ibus_ma;
	int vbus_mv;
	int die_dc;
	int therm_dc;		/* thermistor at the pump, or SM5440_NO_TEMP */
	int soc;
	bool regulating;	/* the pump holds the battery's voltage */
	int source_mv;		/* what the source offers */
	int source_ma;
};

struct sm5440_policy {
	int step, step_hits;
	int warm;
	bool therm_hot, die_hot;
	bool cv, cv_seen;
	int target_ma;		/* the current the limits allow */
	int request_ma;		/* on its way up to that */
	int bus_mv;
	bool at_ceiling;
	int last_ibus_ma;
	bool raised;
	int flat, hold;
	int low_hits, idle_hits;
};

int sm5440_therm_dc(int adc);
int sm5440_floor_ma(int mv);
void sm5440_policy_begin(struct sm5440_policy *p,
			 const struct sm5440_reading *r);
enum sm5440_verdict sm5440_policy_run(struct sm5440_policy *p,
				      const struct sm5440_reading *r);
int sm5440_policy_limit_ma(const struct sm5440_policy *p);
int sm5440_policy_vbatreg_mv(const struct sm5440_policy *p);
int sm5440_policy_request_ma(const struct sm5440_policy *p, int old_mv,
			     int source_ma);
const char *sm5440_policy_fault(const struct sm5440_reading *r);

#endif /* __SM5440_POLICY_H__ */
