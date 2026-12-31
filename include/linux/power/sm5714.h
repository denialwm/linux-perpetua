/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * What the USB Type-C driver of the Silicon Mitus SM5714 and a direct charger
 * next to it tell the driver of its charger. They are on different buses.
 */
#ifndef __LINUX_POWER_SM5714_H__
#define __LINUX_POWER_SM5714_H__

#include <linux/types.h>

int sm5714_battery_set_pd_contract(unsigned int mv, unsigned int ma);
int sm5714_battery_set_direct_charge(bool active);
int sm5714_battery_set_otg(bool active);
bool sm5714_battery_is_otg_active(void);
int sm5714_battery_get_raw_capacity(void);

#endif /* __LINUX_POWER_SM5714_H__ */
