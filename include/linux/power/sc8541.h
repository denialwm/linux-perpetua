/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_POWER_SC8541_H
#define __LINUX_POWER_SC8541_H

#include <linux/types.h>

struct i2c_client;

int sc8541_ext_set_ovpgate(struct i2c_client *client, bool enable);

#endif /* __LINUX_POWER_SC8541_H */
