/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Coordination helpers exported by the Xiaomi MCA ADSP charger driver
 * for companion charge-pump and wireless transceiver drivers.
 */
#ifndef _LINUX_POWER_XIAOMI_MCA_CHG_H
#define _LINUX_POWER_XIAOMI_MCA_CHG_H

#include <linux/types.h>

struct device;

struct device *xiaomi_mca_get_device(void);
int xiamca_pps_get_status(u32 *pps_min_mv, u32 *pps_max_mv, u32 *pps_max_ma,
			  u32 *vbus_uv, int *t_min, int *t_max);
int xiamca_pps_select(u32 mv, u32 ma);
int xiamca_pps_emergency_5v(void);
void xiamca_report_cp_fault(bool fault);
int xiamca_buck_hold(bool hold);
int xiamca_read_cells(u32 *vbat_min_mv, u32 *vbat_max_mv, int *soc_max);
int xiaomi_mca_set_rev_boost_mv(u32 mv);
int xiaomi_mca_set_rev_boost_enable(bool enable);
int xiaomi_mca_get_rev_boost_enable(bool *enabled);
int xiaomi_mca_read_cell_temp(int *t_min, int *t_max);
int xiaomi_mca_is_usb_online(void);

#endif /* _LINUX_POWER_XIAOMI_MCA_CHG_H */
