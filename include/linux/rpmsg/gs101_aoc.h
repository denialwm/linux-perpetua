/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The gs101 Always-on Compute (AoC) subsystem's services, as rpmsg devices.
 */

#ifndef __LINUX_RPMSG_GS101_AOC_H
#define __LINUX_RPMSG_GS101_AOC_H

#include <linux/err.h>
#include <linux/rpmsg.h>
#include <linux/types.h>

struct device;
struct iov_iter;
struct rproc_subdev;
struct gs101_aoc_ring;

/* A ring's buffers: the AoC writes the one up, reads the one down. */
#define GS101_AOC_RING_UP		0
#define GS101_AOC_RING_DOWN		1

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

struct rpmsg_endpoint *gs101_aoc_queue_open(struct rpmsg_device *rpdev,
					    const char *name,
					    rpmsg_rx_cb_t cb, void *priv);
void gs101_aoc_queue_close(struct rpmsg_endpoint *ept);

struct gs101_aoc_ring *gs101_aoc_ring_get(struct rpmsg_device *rpdev,
					  const char *name);
size_t gs101_aoc_ring_size(struct gs101_aoc_ring *ring, unsigned int dir);
u32 gs101_aoc_ring_written(struct gs101_aoc_ring *ring, unsigned int dir);
u32 gs101_aoc_ring_taken(struct gs101_aoc_ring *ring, unsigned int dir);
ssize_t gs101_aoc_ring_write(struct gs101_aoc_ring *ring,
			     struct iov_iter *from, size_t len);
ssize_t gs101_aoc_ring_put(struct gs101_aoc_ring *ring, const void *data,
			   size_t len);
ssize_t gs101_aoc_ring_read(struct gs101_aoc_ring *ring, struct iov_iter *to,
			    size_t len);
void gs101_aoc_ring_discard(struct gs101_aoc_ring *ring);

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

static inline struct gs101_aoc_ring *
gs101_aoc_ring_get(struct rpmsg_device *rpdev, const char *name)
{
	return ERR_PTR(-ENODEV);
}

#endif

#endif /* __LINUX_RPMSG_GS101_AOC_H */
