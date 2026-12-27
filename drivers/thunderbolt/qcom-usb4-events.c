// SPDX-License-Identifier: GPL-2.0-only
#include <linux/errno.h>
#include <linux/unaligned.h>

#include "qcom-usb4-events.h"

#define QCOM_USB4_EVENTS_HEADER_SIZE 16

int qcom_usb4_events_decode(const u8 *snapshot, size_t size, u32 consumer,
			    struct qcom_usb4_events *events)
{
	struct qcom_usb4_events decoded = {};
	u32 layout, tail, head, i, j;

	if (!snapshot || !events || size < QCOM_USB4_EVENTS_HEADER_SIZE)
		return -EINVAL;

	layout = get_unaligned_le32(snapshot);
	decoded.capacity = layout & 0xffff;
	decoded.stride = layout >> 16;
	decoded.producer = get_unaligned_le32(snapshot + 4);
	if (!decoded.capacity || !decoded.stride ||
	    consumer >= decoded.capacity || decoded.producer >= decoded.capacity)
		return -EINVAL;

	/* Validate the entire ring, not just the unread portion; no size overflow. */
	if (decoded.capacity > (size - QCOM_USB4_EVENTS_HEADER_SIZE) / decoded.stride)
		return -EINVAL;

	decoded.consumer = consumer;
	decoded.auxiliary = get_unaligned_le32(snapshot + 8);
	decoded.reserved = get_unaligned_le32(snapshot + 12);
	if (decoded.producer >= consumer) {
		tail = decoded.producer - consumer;
		head = 0;
	} else {
		tail = decoded.capacity - consumer;
		head = decoded.producer;
	}
	decoded.pending_modulo = tail + head;
	decoded.spans[0].count = tail;
	decoded.spans[1].count = head;
	if (tail)
		decoded.spans[0].data = snapshot + QCOM_USB4_EVENTS_HEADER_SIZE +
			(size_t)consumer * decoded.stride;
	if (head)
		decoded.spans[1].data = snapshot + QCOM_USB4_EVENTS_HEADER_SIZE;
	for (i = 0; i < 2; i++)
		for (j = 0; j < decoded.spans[i].count; j++)
			if (decoded.spans[i].data[(size_t)j * decoded.stride] == 4)
				decoded.type4_records++;

	*events = decoded;
	return 0;
}
