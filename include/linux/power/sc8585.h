/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_POWER_SC8585_H
#define _LINUX_POWER_SC8585_H

#include <linux/bits.h>
#include <linux/err.h>
#include <linux/types.h>

struct device;
struct fwnode_handle;
struct sc8585;

/**
 * enum sc8585_mode - SC8585 charge pump operating modes
 * @SC8585_MODE_4_1: 4:1 forward switched-capacitor mode
 * @SC8585_MODE_2_1: 2:1 forward switched-capacitor mode (default for 9 V PD)
 * @SC8585_MODE_1_1: 1:1 bypass mode
 */
enum sc8585_mode {
	SC8585_MODE_4_1 = 0,
	SC8585_MODE_2_1 = 1,
	SC8585_MODE_1_1 = 2,
};

/* Latched hardware protection faults reported by sc8585_get_and_clear_faults(). */
#define SC8585_FAULT_VBAT_OVP		BIT(0)
#define SC8585_FAULT_VUSB_OVP		BIT(1)
#define SC8585_FAULT_VWPC_OVP		BIT(2)
#define SC8585_FAULT_IBUS_OCP		BIT(3)
#define SC8585_FAULT_IBUS_UCP		BIT(4)
#define SC8585_FAULT_PMID2OUT_OVP	BIT(5)
#define SC8585_FAULT_PMID2OUT_UVP	BIT(6)
#define SC8585_FAULT_POR		BIT(7)
#define SC8585_FAULT_CBOOT		BIT(8)
#define SC8585_FAULT_TSHUT		BIT(9)
#define SC8585_FAULT_VBUS_OVP		BIT(10)

#define SC8585_FAULT_HARD_MASK \
	(SC8585_FAULT_VBAT_OVP | SC8585_FAULT_VUSB_OVP | \
	 SC8585_FAULT_IBUS_OCP | SC8585_FAULT_PMID2OUT_OVP | \
	 SC8585_FAULT_PMID2OUT_UVP | SC8585_FAULT_POR | \
	 SC8585_FAULT_CBOOT | SC8585_FAULT_TSHUT | \
	 SC8585_FAULT_VBUS_OVP)

/**
 * struct sc8585_sample - on-demand ADC and status snapshot of an SC8585
 * @ibus_ua: input current in microamps
 * @vbus_uv: input voltage behind OVPGATE in microvolts
 * @vusb_uv: USB connector-side voltage in microvolts
 * @vwpc_uv: wireless receiver input voltage in microvolts
 * @vout_uv: charge pump output voltage in microvolts
 * @vbat_uv: battery voltage at the pump sense pins in microvolts
 * @ibat_ua: battery current in microamps (0 when not charging or unavailable)
 * @tdie_decidegc: die temperature in tenths of a degree Celsius
 * @ovpgate_on: live OVPGATE conduction status (reg 0x0f bit 7)
 * @charging: live CHG_EN bit (reg 0x0b bit 7)
 * @ibat_valid: true when @ibat_ua reflects a valid hardware IBAT ADC sample
 */
struct sc8585_sample {
	int ibus_ua;
	int vbus_uv;
	int vusb_uv;
	int vwpc_uv;
	int vout_uv;
	int vbat_uv;
	int ibat_ua;
	int tdie_decidegc;
	bool ovpgate_on;
	bool charging;
	bool ibat_valid;
};

#if IS_REACHABLE(CONFIG_CHARGER_SC8585)
struct sc8585 *sc8585_get(struct device *consumer, struct fwnode_handle *fwnode);
struct sc8585 *sc8585_get_by_fwnode(struct device *consumer, const char *prop);
int sc8585_set_ovpgate(struct sc8585 *cp, bool enable);
int sc8585_get_ovpgate(struct sc8585 *cp, bool *enabled);
int sc8585_get_vusb_ovp_mv(struct sc8585 *cp, unsigned int *mv);
int sc8585_read_telemetry(struct sc8585 *cp, struct sc8585_sample *sample);
int sc8585_set_mode(struct sc8585 *cp, enum sc8585_mode mode);
int sc8585_set_adc_enable(struct sc8585 *cp, bool enable);
int sc8585_set_charging(struct sc8585 *cp, bool enable);
int sc8585_get_charging(struct sc8585 *cp, bool *enabled);
int sc8585_set_busucp(struct sc8585 *cp, bool enable);
int sc8585_set_fsw(struct sc8585 *cp, unsigned int khz);
u32 sc8585_get_and_clear_faults(struct sc8585 *cp);
int sc8585_kick_wdt(struct sc8585 *cp);
#else
static inline struct sc8585 *sc8585_get(struct device *consumer,
					struct fwnode_handle *fwnode)
{
	return ERR_PTR(-ENODEV);
}

static inline struct sc8585 *sc8585_get_by_fwnode(struct device *consumer,
						  const char *prop)
{
	return NULL;
}

static inline int sc8585_set_ovpgate(struct sc8585 *cp, bool enable)
{
	return -ENODEV;
}

static inline int sc8585_get_ovpgate(struct sc8585 *cp, bool *enabled)
{
	return -ENODEV;
}

static inline int sc8585_get_vusb_ovp_mv(struct sc8585 *cp, unsigned int *mv)
{
	return -ENODEV;
}

static inline int sc8585_read_telemetry(struct sc8585 *cp,
					struct sc8585_sample *sample)
{
	return -ENODEV;
}

static inline int sc8585_set_mode(struct sc8585 *cp, enum sc8585_mode mode)
{
	return -ENODEV;
}

static inline int sc8585_set_adc_enable(struct sc8585 *cp, bool enable)
{
	return -ENODEV;
}

static inline int sc8585_set_charging(struct sc8585 *cp, bool enable)
{
	return -ENODEV;
}

static inline int sc8585_get_charging(struct sc8585 *cp, bool *enabled)
{
	return -ENODEV;
}

static inline int sc8585_set_busucp(struct sc8585 *cp, bool enable)
{
	return -ENODEV;
}

static inline int sc8585_set_fsw(struct sc8585 *cp, unsigned int khz)
{
	return -ENODEV;
}

static inline u32 sc8585_get_and_clear_faults(struct sc8585 *cp)
{
	return 0;
}

static inline int sc8585_kick_wdt(struct sc8585 *cp)
{
	return -ENODEV;
}
#endif

#endif
