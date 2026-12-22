/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_INPUT_S6SY79X_H
#define _LINUX_INPUT_S6SY79X_H

#include <linux/kconfig.h>
#include <linux/types.h>

#if IS_REACHABLE(CONFIG_TOUCHSCREEN_S6SY79X)
void s6sy79x_set_display(bool on);
#else
static inline void s6sy79x_set_display(bool on) { }
#endif

#endif /* _LINUX_INPUT_S6SY79X_H */
