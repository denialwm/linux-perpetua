// SPDX-License-Identifier: GPL-2.0-only
#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/interrupt.h>
#include <linux/lockdep.h>

#include "qcom-usb4-nhi.h"

static struct qcom_usb4_nhi *to_qcom_nhi(struct tb_nhi *nhi)
{
	return container_of(nhi, struct qcom_usb4_nhi, nhi);
}

static struct tb_ring *qcom_usb4_nhi_owned_ring(struct qcom_usb4_nhi *qnhi,
					     unsigned int cause)
{
	struct tb_nhi *nhi = &qnhi->nhi;
	struct tb_ring *ring;

	lockdep_assert_held(&nhi->lock);
	if (cause >= 2 * nhi->hop_count)
		return NULL;
	if (cause < nhi->hop_count)
		ring = nhi->tx_rings[cause];
	else
		ring = nhi->rx_rings[cause - nhi->hop_count];
	if (!ring || (ring->flags & RING_FLAG_NO_INTERRUPT) ||
	    ring->irq != qnhi->irq || ring->vector >= QCOM_USB4_NHI_MESSAGE_IDS ||
	    qnhi->owners[ring->vector] != ring)
		return NULL;
	return ring;
}

int qcom_usb4_nhi_prepare(struct qcom_usb4_nhi *qnhi, size_t mapping_size,
			 unsigned int paths, enum qcom_usb4_irq_width width,
			 int irq)
{
	struct qcom_usb4_irq transport;
	int ret;

	if (!qnhi || !qnhi->nhi.dev || irq <= 0)
		return -EINVAL;
	if (qnhi->prepared)
		return -EBUSY;
	ret = qcom_usb4_irq_init(&transport, qnhi->nhi.iobase, mapping_size,
			       paths, width);
	if (ret)
		return ret;
	qnhi->transport = transport;
	qnhi->irq = irq;
	ida_init(&qnhi->message_ids);
	mutex_init(&qnhi->ownership_lock);
	qnhi->prepared = true;
	return 0;
}

static irqreturn_t qcom_usb4_nhi_interrupt(int irq, void *data)
{
	struct qcom_usb4_nhi *qnhi = data;
	struct tb_nhi *nhi = &qnhi->nhi;
	unsigned long flags;
	unsigned int cause;
	u64 pending;
	int ret = 0;

	spin_lock_irqsave(&nhi->lock, flags);
	if (!qnhi->accept_rearm || nhi->going_away)
		goto unlock;
	ret = qcom_usb4_irq_capture(&qnhi->transport, &pending);
	if (ret <= 0)
		goto unlock;
	for (cause = 0; cause < 3 * qnhi->transport.paths; cause++) {
		if (!(pending & BIT_ULL(cause)))
			continue;
		if (cause < 2 * nhi->hop_count &&
		    !qcom_usb4_nhi_owned_ring(qnhi, cause))
			continue;
		if (nhi_handle_interrupt(nhi, cause))
			qcom_usb4_irq_set_mask(&qnhi->transport, cause, false);
	}
unlock:
	spin_unlock_irqrestore(&nhi->lock, flags);
	return ret > 0 ? IRQ_HANDLED : IRQ_NONE;
}

int qcom_usb4_nhi_init_interrupts(struct tb_nhi *nhi)
{
	struct qcom_usb4_nhi *qnhi = to_qcom_nhi(nhi);
	unsigned long flags;
	int ret;

	if (!qnhi->prepared || qnhi->released)
		return -EINVAL;
	if (qnhi->init_attempted)
		return -EBUSY;
	if (!nhi->tx_rings || !nhi->rx_rings ||
	    nhi->hop_count != qnhi->transport.paths ||
	    (nhi->quirks & QUIRK_AUTO_CLEAR_INT))
		return -EINVAL;
	qnhi->core_ready = true;
	qnhi->init_attempted = true;
	spin_lock_irqsave(&nhi->lock, flags);
	qnhi->accept_rearm = false;
	ret = qcom_usb4_irq_configure(&qnhi->transport);
	if (!ret)
		ret = qcom_usb4_irq_disable(&qnhi->transport);
	spin_unlock_irqrestore(&nhi->lock, flags);
	if (ret)
		return ret;

	/* Control rings require NO_SUSPEND; this is one controller-owned IRQ. */
	ret = request_irq(qnhi->irq, qcom_usb4_nhi_interrupt, IRQF_NO_SUSPEND,
			 dev_name(nhi->dev), qnhi);
	if (ret)
		return ret;
	spin_lock_irqsave(&nhi->lock, flags);
	qnhi->irq_requested = true;
	qnhi->accept_rearm = true;
	spin_unlock_irqrestore(&nhi->lock, flags);
	return 0;
}

int qcom_usb4_nhi_request_ring_irq(struct tb_ring *ring, bool no_suspend)
{
	struct qcom_usb4_nhi *qnhi = to_qcom_nhi(ring->nhi);
	unsigned long flags;
	int id, ret = 0;

	if (!qnhi->prepared)
		return -EINVAL;
	mutex_lock(&qnhi->ownership_lock);
	if (!qnhi->core_ready || qnhi->released ||
	    (ring->flags & RING_FLAG_NO_INTERRUPT)) {
		ret = -EINVAL;
		goto unlock;
	}
	/* All rings share the NO_SUSPEND physical IRQ, including these requests. */
	(void)no_suspend;
	id = ida_alloc_max(&qnhi->message_ids, QCOM_USB4_NHI_MESSAGE_IDS - 1,
			   GFP_KERNEL);
	if (id < 0) {
		ret = id;
		goto unlock;
	}
	spin_lock_irqsave(&ring->nhi->lock, flags);
	if (!qnhi->accept_rearm || ring->nhi->going_away)
		ret = -ESHUTDOWN;
	else if (ring->irq)
		ret = -EBUSY;
	else {
		qnhi->owners[id] = ring;
		ring->vector = id;
		ring->irq = qnhi->irq;
		/* Match the captured default of 125 units, each nominally 256 ns. */
		ring->interval_nsec = 32000;
	}
	spin_unlock_irqrestore(&ring->nhi->lock, flags);
	if (ret)
		ida_free(&qnhi->message_ids, id);
unlock:
	mutex_unlock(&qnhi->ownership_lock);
	return ret;
}

void qcom_usb4_nhi_release_ring_irq(struct tb_ring *ring)
{
	struct qcom_usb4_nhi *qnhi = to_qcom_nhi(ring->nhi);
	unsigned long flags;
	int id = -1;

	if (!qnhi->prepared)
		return;
	mutex_lock(&qnhi->ownership_lock);
	if (!qnhi->core_ready || qnhi->released)
		goto unlock;
	spin_lock_irqsave(&ring->nhi->lock, flags);
	if (ring->irq == qnhi->irq && ring->vector < QCOM_USB4_NHI_MESSAGE_IDS &&
	    qnhi->owners[ring->vector] == ring) {
		id = ring->vector;
		qnhi->owners[id] = NULL;
		ring->irq = 0;
		ring->vector = 0;
	}
	spin_unlock_irqrestore(&ring->nhi->lock, flags);
	if (id >= 0)
		ida_free(&qnhi->message_ids, id);
	/* No cause MMIO: the old hop can already belong to another ring. */
unlock:
	mutex_unlock(&qnhi->ownership_lock);
}

void qcom_usb4_nhi_ring_interrupt_mask(struct tb_nhi *nhi, unsigned int cause,
				     bool mask)
{
	struct qcom_usb4_nhi *qnhi = to_qcom_nhi(nhi);
	struct tb_ring *ring;

	lockdep_assert_held(&nhi->lock);
	if (!qnhi->accept_rearm || nhi->going_away || cause >= 2 * nhi->hop_count)
		return;
	ring = qcom_usb4_nhi_owned_ring(qnhi, cause);
	if (!ring)
		return;
	/* Start precedes running=true. Poll rearm must preserve new pending bits. */
	if (!mask && !ring->running &&
	    qcom_usb4_irq_clear_cause(&qnhi->transport, cause))
		return;
	qcom_usb4_irq_set_mask(&qnhi->transport, cause, mask);
}

void qcom_usb4_nhi_disable_interrupts(struct tb_nhi *nhi)
{
	struct qcom_usb4_nhi *qnhi = to_qcom_nhi(nhi);
	unsigned long flags;

	if (!qnhi->prepared || qnhi->released)
		return;
	/* The common caller initializes the lock before its first disable call. */
	if (!qnhi->core_ready)
		qnhi->core_ready = true;
	spin_lock_irqsave(&nhi->lock, flags);
	qnhi->accept_rearm = false;
	qcom_usb4_irq_disable(&qnhi->transport);
	spin_unlock_irqrestore(&nhi->lock, flags);
}

void qcom_usb4_nhi_shutdown(struct tb_nhi *nhi)
{
	struct qcom_usb4_nhi *qnhi = to_qcom_nhi(nhi);
	unsigned int id;

	if (!qnhi->prepared)
		return;
	mutex_lock(&qnhi->ownership_lock);
	if (qnhi->released)
		goto unlock;
	if (qnhi->core_ready)
		qcom_usb4_nhi_disable_interrupts(nhi);
	if (qnhi->irq_requested) {
		free_irq(qnhi->irq, qnhi);
		qnhi->irq_requested = false;
	}
	/* Keep ownership intact if the caller has not yet drained its rings. */
	for (id = 0; id < QCOM_USB4_NHI_MESSAGE_IDS; id++) {
		if (WARN_ON(qnhi->owners[id]))
			goto unlock;
	}
	ida_destroy(&qnhi->message_ids);
	qnhi->released = true;
unlock:
	mutex_unlock(&qnhi->ownership_lock);
}

int qcom_usb4_nhi_reset(struct qcom_usb4_nhi *qnhi)
{
	struct tb_nhi *nhi = &qnhi->nhi;

	if (qnhi->prepared && !qnhi->released)
		return -EBUSY;
	if (nhi->dev && nhi->tx_rings)
		devm_kfree(nhi->dev, nhi->tx_rings);
	if (nhi->dev && nhi->rx_rings)
		devm_kfree(nhi->dev, nhi->rx_rings);
	if (qnhi->prepared)
		mutex_destroy(&qnhi->ownership_lock);
	memset(qnhi, 0, sizeof(*qnhi));
	return 0;
}
