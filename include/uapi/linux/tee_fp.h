/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_TEE_FP_H
#define _UAPI_LINUX_TEE_FP_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* /dev/tee_fp: power, reset and interrupt of a fingerprint sensor whose SPI
 * bus the secure world owns. The numbers are the stock Goodix control
 * ABI's. No SPI or biometric data passes through this node. Closing it
 * removes power.
 * read() returns an interrupt sequence (__u32); poll() waits for changes.
 */
#define TEE_FP_IOC_RESET         _IO('g', 2)
#define TEE_FP_IOC_ENABLE_POWER  _IO('g', 7)
#define TEE_FP_IOC_DISABLE_POWER _IO('g', 8)

struct tee_fp_state {
	__u32 version;
	__u32 powered;
	__u32 irq_sequence;
	__u32 reset_sequence;
	__s32 irq_level;
	__u32 reserved;
};

#define TEE_FP_IOC_GET_STATE _IOR('G', 0, struct tee_fp_state)

/*
 * Level-high sensors only. Arming delivers at most one event. A high
 * line at arm time also fires. This is not a finger-present assertion.
 */
#define TEE_FP_IOC_ARM_HIGH _IO('G', 1)
#define TEE_FP_IOC_DISARM   _IO('G', 2)

/* Egis only. Power up with reset asserted until TEE_FP_IOC_RESET. */
#define TEE_FP_IOC_ENABLE_HELD _IO('G', 3)

#endif
