/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef _UAPI_CITADEL_H
#define _UAPI_CITADEL_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define CITADEL_IOC_MAGIC	0xF7

struct citadel_ioc_tpm_datagram {
	__u64 buf;
	__u32 len;
	__u32 command;
};

#define CITADEL_IOC_TPM_DATAGRAM	_IOW(CITADEL_IOC_MAGIC, 1, \
					     struct citadel_ioc_tpm_datagram)
#define CITADEL_IOC_RESET		_IO(CITADEL_IOC_MAGIC, 2)

#endif /* _UAPI_CITADEL_H */
