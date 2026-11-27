/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Exynos mailbox message.
 *
 * Copyright 2024 Linaro Ltd.
 */

#ifndef _LINUX_EXYNOS_MESSAGE_H_
#define _LINUX_EXYNOS_MESSAGE_H_

#define EXYNOS_MBOX_CHAN_TYPE_DOORBELL		0
#define EXYNOS_MBOX_CHAN_TYPE_DATA		1

struct exynos_mbox_msg {
	unsigned int chan_id;
	unsigned int chan_type;
};

/* Number of shared registers that carry a message, in 32-bit words. */
#define EXYNOS_MBOX_MSG_WORDS			16

/**
 * struct exynos_mbox_data_msg - a message carried in the shared registers.
 * @words:	the words, written from the first shared register on.
 * @count:	how many, at most %EXYNOS_MBOX_MSG_WORDS.
 *
 * On a message channel the client sends this, and receives the
 * %EXYNOS_MBOX_MSG_WORDS shared registers as an array of u32, valid for
 * the duration of its rx_callback.
 */
struct exynos_mbox_data_msg {
	const u32 *words;
	unsigned int count;
};

#endif /* _LINUX_EXYNOS_MESSAGE_H_ */
