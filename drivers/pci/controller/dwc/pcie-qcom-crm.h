/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef PCIE_QCOM_CRM_H
#define PCIE_QCOM_CRM_H

#include <linux/err.h>
#include <linux/types.h>

struct device;
struct device_node;
struct crm_hw;

/* CESTA performance levels: off, L1.2 only, then Gen 1 + n - 2 */
#define CRM_PERF_OFF		0
#define CRM_PERF_L1SS		1
#define CRM_PERF_GEN(gen)	((gen) + 1)

enum crm_step {
	CRM_DIRECT,	/* Existing unsplit vote, not a transition step */
	CRM_ENTER_MAP,
	CRM_ENTER_BW,
	CRM_EXIT_BW,
	CRM_EXIT_D0,
};

/* ACK confirms the bank switch, not the operating level or RC power. */
enum crm_stage {
	CRM_PRECHECK,
	CRM_GUARD,
	CRM_REQUESTED,
	CRM_ACKED,
};

struct crm_result {
	enum crm_stage stage;
	u32 target;
	u32 busy;
	u32 polls;
	u64 elapsed_ns;
};

#if IS_ENABLED(CONFIG_PCIE_QCOM_CESTA)
struct crm_hw *crm_hw_get(struct device *dev, struct device_node *np);
int crm_hw_vote(struct crm_hw *crm, u32 idle, u32 active);
int crm_hw_vote_result(struct crm_hw *crm, u32 idle, u32 active, u32 expected,
		       struct crm_result *result);
int crm_hw_confirm_bank(struct crm_hw *crm, u32 target);
int crm_hw_wait_perf(struct crm_hw *crm, u32 perf);
int crm_hw_check_d0(struct crm_hw *crm, u32 perf);
int crm_hw_transition(struct crm_hw *crm, enum crm_step step, u32 perf,
		      struct crm_result *result);
#else
static inline struct crm_hw *crm_hw_get(struct device *dev,
					struct device_node *np)
{
	return ERR_PTR(-ENODEV);
}

static inline int crm_hw_vote_result(struct crm_hw *crm, u32 idle, u32 active, u32 expected,
				     struct crm_result *result)
{
	*result = (struct crm_result) { .stage = CRM_PRECHECK };
	return -ENODEV;
}

static inline int crm_hw_confirm_bank(struct crm_hw *crm, u32 target)
{
	return -ENODEV;
}

static inline int crm_hw_vote(struct crm_hw *crm, u32 idle, u32 active)
{
	return -ENODEV;
}

static inline int crm_hw_wait_perf(struct crm_hw *crm, u32 perf)
{
	return -ENODEV;
}

static inline int crm_hw_check_d0(struct crm_hw *crm, u32 perf)
{
	return -ENODEV;
}

static inline int crm_hw_transition(struct crm_hw *crm, enum crm_step step, u32 perf,
				    struct crm_result *result)
{
	*result = (struct crm_result) { .stage = CRM_PRECHECK };
	return -ENODEV;
}
#endif

#endif
