// SPDX-License-Identifier: GPL-2.0-only
/* Original transport for the recovered Qualcomm NHI line-interrupt layout. */

#include <linux/bits.h>
#include <linux/errno.h>

#include "qcom-usb4-irq.h"

#define QCOM_USB4_IRQ_PENDING		0x37800
#define QCOM_USB4_IRQ_ACK			0x37808
#define QCOM_USB4_IRQ_MASK		0x38208
#define QCOM_USB4_IRQ_ENABLE		0x38210
#define QCOM_USB4_IRQ_DMA_MISC		0x39864
#define QCOM_USB4_IRQ_DISABLE_CLEAR_ON_READ	BIT(17)

static bool qcom_usb4_irq_valid(const struct qcom_usb4_irq *irq)
{
	if (!irq || !irq->base || !irq->paths || irq->paths > 21)
		return false;
	if ((unsigned long)irq->base &
	    (irq->width == QCOM_USB4_IRQ_NATIVE_64 ? 7 : 3))
		return false;
	if (irq->paths <= 10)
		return irq->width == QCOM_USB4_IRQ_32;
	return irq->width == QCOM_USB4_IRQ_NATIVE_64 ||
	       irq->width == QCOM_USB4_IRQ_SPLIT_64;
}

int qcom_usb4_irq_init(struct qcom_usb4_irq *irq, void __iomem *base,
		      size_t mapping_size, unsigned int paths,
		      enum qcom_usb4_irq_width width)
{
	struct qcom_usb4_irq layout = {
		.base = base,
		.paths = paths,
		.width = width,
	};

	if (!irq)
		return -EINVAL;
	*irq = (struct qcom_usb4_irq) { 0 };
	if (mapping_size < QCOM_USB4_IRQ_DMA_MISC + sizeof(u32) ||
	    !qcom_usb4_irq_valid(&layout))
		return -EINVAL;
	*irq = layout;
	return 0;
}

static u64 qcom_usb4_irq_read(const struct qcom_usb4_irq *irq)
{
	u32 low, high;

	if (irq->width == QCOM_USB4_IRQ_NATIVE_64)
		return readq(irq->base + QCOM_USB4_IRQ_PENDING);
	low = readl(irq->base + QCOM_USB4_IRQ_PENDING);
	if (irq->width == QCOM_USB4_IRQ_32)
		return low;
	high = readl(irq->base + QCOM_USB4_IRQ_PENDING + sizeof(u32));
	return low | (u64)high << 32;
}

static void qcom_usb4_irq_write(const struct qcom_usb4_irq *irq, u32 offset,
			       u64 value)
{
	if (irq->width == QCOM_USB4_IRQ_NATIVE_64) {
		writeq(value, irq->base + offset);
		return;
	}
	writel((u32)value, irq->base + offset);
	if (irq->width == QCOM_USB4_IRQ_SPLIT_64)
		writel((u32)(value >> 32), irq->base + offset + sizeof(u32));
}

int qcom_usb4_irq_configure(struct qcom_usb4_irq *irq)
{
	u32 value;

	if (!qcom_usb4_irq_valid(irq))
		return -EINVAL;
	value = readl(irq->base + QCOM_USB4_IRQ_DMA_MISC);
	writel(value | QCOM_USB4_IRQ_DISABLE_CLEAR_ON_READ,
	       irq->base + QCOM_USB4_IRQ_DMA_MISC);
	return 0;
}

int qcom_usb4_irq_capture(struct qcom_usb4_irq *irq, u64 *pending)
{
	u64 value;

	if (!pending || !qcom_usb4_irq_valid(irq))
		return -EINVAL;
	value = qcom_usb4_irq_read(irq);
	if (value) {
		qcom_usb4_irq_write(irq, QCOM_USB4_IRQ_MASK, value);
		qcom_usb4_irq_write(irq, QCOM_USB4_IRQ_ACK, value);
	}
	*pending = value;
	return value ? 1 : 0;
}

int qcom_usb4_irq_set_mask(struct qcom_usb4_irq *irq, unsigned int cause,
			  bool mask)
{
	if (!qcom_usb4_irq_valid(irq) || cause >= 3 * irq->paths)
		return -EINVAL;
	qcom_usb4_irq_write(irq, mask ? QCOM_USB4_IRQ_MASK : QCOM_USB4_IRQ_ENABLE,
			    BIT_ULL(cause));
	return 0;
}

int qcom_usb4_irq_disable(struct qcom_usb4_irq *irq)
{
	if (!qcom_usb4_irq_valid(irq))
		return -EINVAL;
	/* The line pool implements 63 slots; 32-bit access truncates this mask. */
	qcom_usb4_irq_write(irq, QCOM_USB4_IRQ_MASK, BIT_ULL(63) - 1);
	qcom_usb4_irq_write(irq, QCOM_USB4_IRQ_ACK, ~0ULL);
	/* Flush the mask/ack writes before the owner proceeds with teardown. */
	readl(irq->base + QCOM_USB4_IRQ_DMA_MISC);
	return 0;
}

int qcom_usb4_irq_clear_cause(struct qcom_usb4_irq *irq, unsigned int cause)
{
	if (!qcom_usb4_irq_valid(irq) || cause >= 3 * irq->paths)
		return -EINVAL;
	qcom_usb4_irq_write(irq, QCOM_USB4_IRQ_MASK, BIT_ULL(cause));
	qcom_usb4_irq_write(irq, QCOM_USB4_IRQ_ACK, BIT_ULL(cause));
	readl(irq->base + QCOM_USB4_IRQ_DMA_MISC);
	return 0;
}
