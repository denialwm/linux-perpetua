/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef _UAPI_ST54J_SE_H
#define _UAPI_ST54J_SE_H

#include <linux/ioctl.h>

#define ST54J_SE_MAGIC	0xEB
#define ST54J_SE_RESET	_IOR(ST54J_SE_MAGIC, 0x01, unsigned int)

#endif /* _UAPI_ST54J_SE_H */
