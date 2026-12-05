/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Shared DVFS voltage-tracking serialization for MediaTek CPU and CCI
 * clusters that share a Vproc/Vsram regulator pair.
 */

#ifndef __LINUX_SOC_MEDIATEK_MTK_DVFS_H
#define __LINUX_SOC_MEDIATEK_MTK_DVFS_H

#include <linux/kconfig.h>

#if IS_REACHABLE(CONFIG_ARM_MEDIATEK_CPUFREQ)
void mtk_dvfs_voltage_lock(void);
void mtk_dvfs_voltage_unlock(void);
#else
static inline void mtk_dvfs_voltage_lock(void) {}
static inline void mtk_dvfs_voltage_unlock(void) {}
#endif

#endif /* __LINUX_SOC_MEDIATEK_MTK_DVFS_H */
