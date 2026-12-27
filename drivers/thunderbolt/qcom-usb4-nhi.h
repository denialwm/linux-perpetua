/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_USB4_NHI_H
#define QCOM_USB4_NHI_H

#include <linux/idr.h>
#include <linux/mutex.h>

#include "nhi.h"
#include "qcom-usb4-irq.h"

#define QCOM_USB4_NHI_MESSAGE_IDS 16

/* One lifetime, initially zeroed; the frontend owns the surrounding object. */
struct qcom_usb4_nhi {
	struct tb_nhi nhi;
	struct qcom_usb4_irq transport;
	struct ida message_ids;
	struct mutex ownership_lock;
	struct tb_ring *owners[QCOM_USB4_NHI_MESSAGE_IDS];
	int irq;
	bool prepared;
	bool core_ready;
	bool init_attempted;
	bool irq_requested;
	bool accept_rearm;
	bool released;
};

/*
 * Set nhi.dev and nhi.iobase first. Validate the caller-supplied capabilities
 * and initialize ownership before common probe; no MMIO or IRQ registration.
 * Prepare, init, controller disable and shutdown must be serialized by the
 * frontend. Repeating prepare is rejected, including after shutdown. This is
 * not a platform driver or a complete tb_nhi_ops implementation.
 */
int qcom_usb4_nhi_prepare(struct qcom_usb4_nhi *qnhi, size_t mapping_size,
			 unsigned int paths, enum qcom_usb4_irq_width width,
			 int irq);

/*
 * Individual callbacks for a frontend's tb_nhi_ops. They require the embedded
 * NHI above. Common probe must initialize its lock and ring arrays before
 * init_interrupts; its earlier disable_interrupts call is supported.
 *
 * The single physical IRQ uses IRQF_NO_SUSPEND for the control rings. Its
 * handler accesses MMIO only while accept_rearm is true; the owner must close
 * that gate while registers remain accessible before removing power. This
 * flag is not system wake enablement. The separate MCU event IRQ is not owned.
 * Request/release callbacks run in sleepable context without the NHI lock.
 * Their ownership mutex is always acquired before the NHI spinlock.
 */
int qcom_usb4_nhi_init_interrupts(struct tb_nhi *nhi);
int qcom_usb4_nhi_request_ring_irq(struct tb_ring *ring, bool no_suspend);
void qcom_usb4_nhi_release_ring_irq(struct tb_ring *ring);
void qcom_usb4_nhi_ring_interrupt_mask(struct tb_nhi *nhi, unsigned int cause,
				     bool mask);
void qcom_usb4_nhi_disable_interrupts(struct tb_nhi *nhi);

/*
 * Idempotent final cleanup, also usable after failed probe. The owner must
 * release every ring first. Mask/ack under the NHI lock, then free the physical
 * IRQ outside it (waiting for handlers) before destroying the ID allocator.
 * There is no adapter workqueue. Core ring work and domain lifetime must be
 * drained by their owner; this callback does not stop MCU, DMA or power.
 * An ownership mutex serializes complete allocation/release callbacks against
 * allocator destruction. Before freeing the surrounding object, the caller
 * must also exclude every future callback and complete all existing callers.
 */
void qcom_usb4_nhi_shutdown(struct tb_nhi *nhi);

/*
 * Return a shut-down interface to its unprepared state so the frontend can
 * prepare and probe it again after restarting the router. Rejected before
 * shutdown has released ring ownership. Frees the common layer's ring tables.
 */
int qcom_usb4_nhi_reset(struct qcom_usb4_nhi *qnhi);

#endif
