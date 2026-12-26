/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_USB4_EVENTS_H
#define QCOM_USB4_EVENTS_H

#include <linux/types.h>

struct qcom_usb4_event_span {
	const u8 *data;
	u32 count;
};

struct qcom_usb4_events {
	u32 capacity;
	u32 stride;
	u32 producer;
	u32 consumer;
	u32 pending_modulo;
	u32 auxiliary;
	u32 reserved;
	u32 type4_records;
	/* Unread records in order: tail, then head. Empty spans have NULL data. */
	struct qcom_usb4_event_span spans[2];
};

/*
 * Decode the recovered MCU event format from a stable, ordinary-memory copy.
 * snapshot must remain immutable and alive while the returned spans are used;
 * it must not overlap events. This does not capture live shared RAM or MMIO.
 * size is the accessible snapshot length. On error, events is unchanged.
 *
 * A caller must separately establish coherent publication and no producer
 * overwrite. Every modulo count can conceal complete laps, including zero.
 * producer is the next private cursor only after the caller consumes the
 * spans; this helper neither updates a cursor nor writes a shared reader.
 * auxiliary and reserved have unknown semantics and are left uninterpreted.
 * Type 4 signals a Windows stop waiter, but supplies no proven freshness token
 * or MCU/DMA halt guarantee. type4_records is only a record count.
 */
int qcom_usb4_events_decode(const u8 *snapshot, size_t size, u32 consumer,
			    struct qcom_usb4_events *events);

#endif
