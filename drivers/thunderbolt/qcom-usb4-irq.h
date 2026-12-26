/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_USB4_IRQ_H
#define QCOM_USB4_IRQ_H

#include <linux/io.h>
#include <linux/types.h>

enum qcom_usb4_irq_width {
	QCOM_USB4_IRQ_32,
	QCOM_USB4_IRQ_NATIVE_64,
	QCOM_USB4_IRQ_SPLIT_64,
};

/* Initialized layout, immutable while in use. This object does not own MMIO. */
struct qcom_usb4_irq {
	void __iomem *base;
	unsigned int paths;
	enum qcom_usb4_irq_width width;
};

/*
 * The caller supplies verified capabilities and the NHI-relative mapping.
 * Only the normal acknowledgment layout at 0x37808 is supported. Width is
 * 32 bits for up to ten paths, otherwise native or split 64-bit access.
 * The base must be aligned to eight bytes for native 64-bit access, otherwise
 * four bytes. Initialization checks bounds without touching hardware.
 */
int qcom_usb4_irq_init(struct qcom_usb4_irq *irq, void __iomem *base,
		      size_t mapping_size, unsigned int paths,
		      enum qcom_usb4_irq_width width);

/*
 * All following operations require exclusive/serialized ownership of the
 * registers and a powered, accessible mapping. They do not manage IRQs,
 * clocks, work, vectors or ring lifetime. Configure clear-on-read off before
 * capturing causes, including after any reset that loses this configuration.
 */
int qcom_usb4_irq_configure(struct qcom_usb4_irq *irq);

/*
 * Capture, mask and acknowledge the entire pending bank, in that order.
 * Returns 1 for a captured snapshot, 0 for an empty bank, or a negative error
 * before MMIO for invalid arguments. On error *pending is unchanged.
 * The caller must consume the snapshot while maintaining ring/lifetime locks;
 * this helper does not queue or accumulate it. Filter unsupported causes only
 * after capture: even reserved pending bits must be masked and acknowledged.
 * A repeated same-bit event before W1C may coalesce; the snapshot is not an
 * event counter and does not establish descriptor DMA completion.
 */
int qcom_usb4_irq_capture(struct qcom_usb4_irq *irq, u64 *pending);

/* Mask or reenable one valid cause through the write-one mask/set registers. */
int qcom_usb4_irq_set_mask(struct qcom_usb4_irq *irq, unsigned int cause,
			  bool mask);

/*
 * Init/shutdown only: mask the line pool's 63 slots (all 32 bits for a 32-bit
 * bank), including quiet causes, then discard all pending status. The reserved
 * bit 63 is excluded from this fixed mask but included in the full-bank ACK,
 * matching the recovered teardown sequence. A DMA-misc readback follows.
 * The owner must quiesce ring producers and serialize this operation against
 * handlers/poll completion, preventing subsequent rearm. This does not release
 * or synchronize the physical IRQ, drain work, or stop MCU/DMA/power. In
 * particular, the separate MCU completion IRQ remains outside this helper.
 */
int qcom_usb4_irq_disable(struct qcom_usb4_irq *irq);

/*
 * Discard one stopped cause before reuse: mask, ACK that bit, then read back.
 * Other causes are untouched; the selected cause stays masked. The caller
 * must own the cause under the NHI lock and prevent new descriptor submissions.
 * Do not use during polling completion: a new completion could be discarded.
 */
int qcom_usb4_irq_clear_cause(struct qcom_usb4_irq *irq, unsigned int cause);

#endif
