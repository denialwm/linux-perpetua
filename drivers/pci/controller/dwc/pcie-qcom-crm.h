/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef PCIE_QCOM_CRM_H
#define PCIE_QCOM_CRM_H

#include <linux/types.h>

struct device;
struct device_node;
struct crm_hw;

/* CESTA performance levels: off, L1.2 only, then Gen 1 + n - 2 */
#define CRM_PERF_OFF		0
#define CRM_PERF_L1SS		1
#define CRM_PERF_GEN(gen)	((gen) + 1)

#if IS_ENABLED(CONFIG_PCIE_QCOM_CESTA)
struct crm_hw *crm_hw_get(struct device *dev, struct device_node *np);
int crm_hw_vote(struct crm_hw *crm, u32 idle, u32 active);
int crm_hw_wait_perf(struct crm_hw *crm, u32 perf);
#else
static inline struct crm_hw *crm_hw_get(struct device *dev,
					struct device_node *np)
{
	return ERR_PTR(-ENODEV);
}

static inline int crm_hw_vote(struct crm_hw *crm, u32 idle, u32 active)
{
	return -ENODEV;
}

static inline int crm_hw_wait_perf(struct crm_hw *crm, u32 perf)
{
	return -ENODEV;
}
#endif

#endif
