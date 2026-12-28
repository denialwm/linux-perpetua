/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_PINCTRL_WAKE_H
#define QCOM_PINCTRL_WAKE_H

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct device;

#if IS_REACHABLE(CONFIG_PINCTRL_MSM)
int msm_pin_wake(struct device *dev, unsigned int pin, bool enable);
#else
static inline int msm_pin_wake(struct device *dev, unsigned int pin, bool enable)
{
	return -EOPNOTSUPP;
}
#endif
#endif
