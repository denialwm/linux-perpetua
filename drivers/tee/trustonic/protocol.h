/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2019 TRUSTONIC LIMITED
 */

#ifndef _MC_PROTOCOL_H_
#define _MC_PROTOCOL_H_

#include <linux/types.h>
#include "protocol_common.h"

static inline int protocol_early_init(int (*probe)(void), int (*start)(void))
{
	return 0;
}

static inline int protocol_init(void)
{
	return 0;
}

static inline void protocol_exit(void)
{
}

static inline int protocol_start(void)
{
	return 0;
}

static inline void protocol_stop(void)
{
}

static inline const char *protocol_vm_id(void)
{
	return "";
}

static inline bool protocol_is_be(void)
{
	return true;
}

static inline bool protocol_fe_uses_pages_and_vas(void)
{
	return false;
}

#endif /* _MC_PROTOCOL_H_ */
