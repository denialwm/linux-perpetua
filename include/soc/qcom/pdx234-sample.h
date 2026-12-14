/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef PDX234_SAMPLE_H
#define PDX234_SAMPLE_H

#include <linux/types.h>

struct device;

struct pdx234_sample {
	u32 tcs, addr, msgid, status, first, second;
};
int pdx234_sample_vrm(const struct device *dev, u32 addr, struct pdx234_sample *sample);
#endif
