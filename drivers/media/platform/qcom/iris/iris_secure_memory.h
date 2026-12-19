/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _IRIS_SECURE_MEMORY_H_
#define _IRIS_SECURE_MEMORY_H_

struct iris_buffer;
struct iris_core;
struct iris_secure_buffer;
struct platform_driver;

extern struct platform_driver iris_secure_memory_driver;

int iris_secure_memory_init(struct iris_core *core);
int iris_secure_buffer_alloc(struct iris_core *core, struct iris_buffer *buffer);
void iris_secure_buffer_free(struct iris_secure_buffer *secure);

#endif
