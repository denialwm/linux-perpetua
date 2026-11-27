/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The gs101 Always-on Compute (AoC) subsystem's services, as rpmsg devices.
 */

#ifndef __LINUX_RPMSG_GS101_AOC_H
#define __LINUX_RPMSG_GS101_AOC_H

#include <linux/types.h>

struct device;
struct rproc_subdev;

/* The control block the firmware publishes once it is up */
#define GS101_AOC_CONTROL_MAGIC		0xa0c00a0c

struct gs101_aoc_control_block {
	u32 magic;
	u32 fw_version;
	u32 hw_version;
	u32 status;
	u64 supported_features;
	u32 services;
	u32 service_size;
	u32 services_offset;
	u8 fw_version_name[48];
	u8 hw_version_name[48];
	u64 system_clock_offset;
} __packed __aligned(4);

/**
 * struct gs101_aoc_rpmsg_ops - what the AoC's services need of its driver.
 * @ipc:	the IPC area, which begins with the control block, and its
 *		size; only called while the AoC is up.
 * @ring:	ring the AoC's doorbell @doorbell.
 */
struct gs101_aoc_rpmsg_ops {
	void *(*ipc)(struct device *dev, size_t *size);
	int (*ring)(struct device *dev, unsigned int doorbell);
};

#if IS_ENABLED(CONFIG_RPMSG_GS101_AOC)

struct rproc_subdev *
gs101_aoc_rpmsg_create_subdev(struct device *dev,
			      const struct gs101_aoc_rpmsg_ops *ops);
void gs101_aoc_rpmsg_destroy_subdev(struct rproc_subdev *subdev);
void gs101_aoc_rpmsg_doorbell(struct rproc_subdev *subdev,
			      unsigned int doorbell);

#else

static inline struct rproc_subdev *
gs101_aoc_rpmsg_create_subdev(struct device *dev,
			      const struct gs101_aoc_rpmsg_ops *ops)
{
	return NULL;
}

static inline void gs101_aoc_rpmsg_destroy_subdev(struct rproc_subdev *subdev)
{
}

static inline void gs101_aoc_rpmsg_doorbell(struct rproc_subdev *subdev,
					    unsigned int doorbell)
{
}

#endif

#endif /* __LINUX_RPMSG_GS101_AOC_H */
