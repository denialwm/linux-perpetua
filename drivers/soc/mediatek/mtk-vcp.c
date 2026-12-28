// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6897 Video Co-Processor (VCP) boot and mailbox IPI driver.
 *
 * On MT6897, the bootloader (LK) preloads and authenticates the RV55 VCP
 * firmware from the vcp_b partition into reserved DRAM. This driver manages:
 *  - Shared DRAM allocation in the VCP IOMMU aperture (VIDEO_UP_DOM1)
 *  - MMUP clock mux configuration and SPM MM_PROC_DORMANT power control
 *  - ATF DAPC and VCP reset SMCs
 *  - Hardware mailbox IPI transport (mbox0..mbox3)
 */

#include <linux/arm-smccc.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk-vcp.h>
#include <linux/workqueue.h>

/* ATF SiP and GenieZone SMCs */
#define MTK_SIP_TINYSYS_VCP_CONTROL		0xc200052cU
#define  VCP_SMC_OP_RESET_SET			2
#define  VCP_SMC_OP_RESET_RELEASE		3
#define MTK_SIP_KERNEL_DAPC_MMUP_CONTROL	0xc200052eU
#define HYP_PMM_IOVA_TO_PHYS			0xbb00ffa6U

/* VCP cfgreg (0x1ec24000) offsets */
#define VCP_SEMAPHORE				0x0018
#define VCP_TO_SPM_REG				0x0094
#define VCP_R_GIPC_IN_SET			0x0098
#define  VCP_GIPC_HALT				BIT(13)
#define VCP_R_GIPC_IN_CLR			0x009c
#define VCP_GPR_DEBUG_HINT			0x0140
#define VCP_BUS_DEBUG_OUT			0x0150

/* VCP cfgreg_core0 (0x1ec30000) offsets */
#define VCP_CORE0_SW_RSTN_CLR			0x0000
#define VCP_CORE0_SW_RSTN_SET			0x0004
#define VCP_CORE0_WDT_IRQ			0x0030
#define  VCP_WDT_IRQ_CLR			BIT(0)
#define VCP_CORE0_WDT_CFG			0x0034
#define VCP_DRAM_RESV_ADDR_REG			0x0044
#define VCP_DRAM_RESV_SIZE_REG			0x0048
#define VCP_GPR_C0_H0_REBOOT			0x0054
#define VCP_GPR_C0_H1_REBOOT			0x0058
#define  VCP_CORE_RDY_TO_REBOOT			0x34U
#define VCP_CORE0_STATUS			0x0070
#define  VCP_CORE_HALT_MASK			(BIT(0) | BIT(1) | BIT(2))
#define VCP_CORE0_MON_PC			0x0080
#define VCP_CORE0_MON_LR			0x0084
#define VCP_CORE0_MON_SP			0x0088
#define VCP_CORE0_MON_PC_LATCH			0x00d0
#define VCP_CORE0_MON_LR_LATCH			0x00d4
#define VCP_CORE0_MON_SP_LATCH			0x00d8
#define VCP_CORE0_T1_MON_PC			0x0160
#define VCP_CORE0_T1_MON_LR			0x0164
#define VCP_CORE0_T1_MON_SP			0x0168
#define VCP_CORE0_T1_MON_PC_LATCH		0x0170
#define VCP_CORE0_T1_MON_LR_LATCH		0x0174
#define VCP_CORE0_T1_MON_SP_LATCH		0x0178

#define VCP_MAX_SMI_LINKS			4

/* TOPCKGEN (0x10000000) MMUP (CLK_CFG_20) clock mux */
#define TOP_CLK_CFG_UPDATE2			0x000c
#define  TOP_MUX_MMUP_UPD_BIT			BIT(19)
#define TOP_CLK_CFG_20				0x0150
#define TOP_CLK_CFG_20_SET			0x0154
#define TOP_CLK_CFG_20_CLR			0x0158
#define  TOP_MMUP_SEL_SHIFT			8
#define  TOP_MMUP_SEL_MASK			(0x7U << TOP_MMUP_SEL_SHIFT)
#define  TOP_MMUP_SEL_26M			(0U << TOP_MMUP_SEL_SHIFT)
#define  TOP_MMUP_SEL_MAINPLL_D3		(5U << TOP_MMUP_SEL_SHIFT)
#define  TOP_MMUP_PDN_BIT			BIT(15)

/* Mailbox layout (is64d = 1, 64 x 32-bit slots per mbox, 2 slots per pin bit) */
#define VCP_MBOX_COUNT				4
#define VCP_MBOX_SLOT_BYTES			4

/* mbox0: VDEC channel */
#define VCP_MBOX0_VDEC_TX_SLOT			0
#define VCP_MBOX0_VDEC_TX_PIN			0
#define VCP_MBOX0_VDEC_TX_WORDS			18
#define VCP_MBOX0_VDEC_RX_SLOT			18
#define VCP_MBOX0_VDEC_RX_PIN			9
#define VCP_MBOX0_VDEC_RX_WORDS			18

/* mbox1: Core0 RTOS / READY_0 channels */
#define VCP_MBOX1_READY_RX_SLOT			26
#define VCP_MBOX1_READY_RX_PIN			13
#define VCP_MBOX1_READY_RX_WORDS		1
#define VCP_MBOX1_ERR_RX_SLOT			16
#define VCP_MBOX1_ERR_RX_PIN			8
#define VCP_MBOX1_ERR_RX_WORDS			10

/* mbox3: Core1 RTOS / LOGGER / READY_1 channels */
#define VCP_MBOX3_ERR_RX_SLOT			14
#define VCP_MBOX3_ERR_RX_PIN			7
#define VCP_MBOX3_ERR_RX_WORDS			10
#define VCP_MBOX3_LOGGER_RX_SLOT		24
#define VCP_MBOX3_LOGGER_RX_PIN			12
#define VCP_MBOX3_LOGGER_RX_WORDS		6
#define VCP_LOGGER_IPI_INIT			0x4c4f4701U
#define VCP_TCM_LOG_DUMP_MAX			4096U
#define VCP_TCM_LOG_LINE_MAX			240U
#define VCP_MBOX3_READY_RX_SLOT			30
#define VCP_MBOX3_READY_RX_PIN			15
#define VCP_MBOX3_READY_RX_WORDS		1

struct vcp_mem_region {
	void *virt;
	dma_addr_t iova;
	size_t size;
};

struct mtk_vcp;

struct vcp_mbox {
	struct mtk_vcp *vcp;
	unsigned int id;
	void __iomem *base;
	void __iomem *set;
	void __iomem *clr;
	int irq;
	struct mutex tx_lock;
};

struct mtk_vcp {
	struct device *dev;
	void __iomem *sram;
	void __iomem *cfg;
	void __iomem *cfg_core0;
	struct regmap *topckgen;
	int wdt_irq;
	struct vcp_mbox mbox[VCP_MBOX_COUNT];
	struct device *smi_devs[VCP_MAX_SMI_LINKS];
	unsigned int smi_dev_nr;

	struct vcp_mem_region mem[MTK_VCP_MEM_MAX];
	void *dram_virt_base;
	dma_addr_t dram_iova_base;
	size_t dram_iova_size;

	struct mutex power_lock;
	unsigned int power_refcnt;
	bool ready;
	bool wedged;
	unsigned int generation;
	u32 tcm_size;
	struct completion ready_comp;

	spinlock_t wdt_lock;	/* protects wdt_irq_enabled and wdt_sta */
	bool wdt_irq_enabled;
	u32 wdt_sta;
	struct work_struct wdt_work;

	bool log_info_valid;
	u32 log_buf_addr;
	u32 log_end_addr;
	u32 log_buf_maxlen;

	spinlock_t rx_lock;
	mtk_vcp_ipi_cb_t vdec_rx_cb;
	void *vdec_rx_priv;
	mtk_vcp_wdt_cb_t vdec_wdt_cb;
	void *vdec_wdt_priv;
};

/* Matches MT6897 vcp-mem-tbl sizes; IDs 0..2 share one contiguous block. */
static const size_t vcp_mem_sizes[MTK_VCP_MEM_MAX] = {
	[MTK_VCP_MEM_VDEC]      = 0x078000,
	[MTK_VCP_MEM_VENC]      = 0x012000,
	[MTK_VCP_MEM_LOGGER]    = 0x180000,
	[MTK_VCP_MEM_VDEC_PROP] = 0x000400,
	[MTK_VCP_MEM_VENC_PROP] = 0x000400,
	[MTK_VCP_MEM_VDEC_LOG]  = 0x000400,
	[MTK_VCP_MEM_VENC_LOG]  = 0x000400,
	[MTK_VCP_MEM_GCE]       = 0x100000,
	[MTK_VCP_MEM_MMDVFS]    = 0x001000,
	[MTK_VCP_MEM_MMQOS]     = 0x001000,
};

static void mtk_vcp_mmup_clk_enable(struct mtk_vcp *vcp)
{
	if (!vcp->topckgen)
		return;

	/* Un-gate mmup_sel, sync via 26M, then select mainpll_d3 (728 MHz). */
	regmap_write(vcp->topckgen, TOP_CLK_CFG_20_CLR, TOP_MMUP_PDN_BIT);
	regmap_write(vcp->topckgen, TOP_CLK_CFG_20_CLR, TOP_MMUP_SEL_MASK);
	regmap_write(vcp->topckgen, TOP_CLK_CFG_20_SET, TOP_MMUP_SEL_26M);
	regmap_write(vcp->topckgen, TOP_CLK_CFG_UPDATE2, TOP_MUX_MMUP_UPD_BIT);
	udelay(5);

	regmap_write(vcp->topckgen, TOP_CLK_CFG_20_CLR, TOP_MMUP_SEL_MASK);
	regmap_write(vcp->topckgen, TOP_CLK_CFG_20_SET, TOP_MMUP_SEL_MAINPLL_D3);
	regmap_write(vcp->topckgen, TOP_CLK_CFG_UPDATE2, TOP_MUX_MMUP_UPD_BIT);
	udelay(5);
}

static void mtk_vcp_mmup_clk_disable(struct mtk_vcp *vcp)
{
	if (!vcp->topckgen)
		return;

	regmap_write(vcp->topckgen, TOP_CLK_CFG_20_SET, TOP_MMUP_PDN_BIT);
	regmap_write(vcp->topckgen, TOP_CLK_CFG_UPDATE2, TOP_MUX_MMUP_UPD_BIT);
}

static void mtk_vcp_mbox_write_words(void __iomem *dst, const void *src,
				     size_t len_bytes)
{
	const u8 *p = src;
	size_t full_words = len_bytes / VCP_MBOX_SLOT_BYTES;
	size_t tail = len_bytes & (VCP_MBOX_SLOT_BYTES - 1);
	size_t i;

	for (i = 0; i < full_words; i++) {
		u32 word;

		memcpy(&word, p + i * VCP_MBOX_SLOT_BYTES, sizeof(word));
		writel(word, dst + i * VCP_MBOX_SLOT_BYTES);
	}
	if (tail) {
		u32 word = 0;

		memcpy(&word, p + full_words * VCP_MBOX_SLOT_BYTES, tail);
		writel(word, dst + full_words * VCP_MBOX_SLOT_BYTES);
	}
}

static void mtk_vcp_mbox_read_words(void *dst, void __iomem *src,
				    unsigned int words)
{
	u32 *out = dst;
	unsigned int i;

	for (i = 0; i < words; i++)
		out[i] = readl(src + i * VCP_MBOX_SLOT_BYTES);
}

static int mtk_vcp_mbox_send(struct mtk_vcp *vcp, unsigned int mbox_id,
			     unsigned int slot, unsigned int pin,
			     const void *data, size_t len_bytes,
			     unsigned int max_words, unsigned int timeout_ms)
{
	struct vcp_mbox *mb = &vcp->mbox[mbox_id];
	u32 val, pin_mask = BIT(pin);
	size_t aligned_len = ALIGN(len_bytes, VCP_MBOX_SLOT_BYTES);
	int ret;

	if (aligned_len > max_words * VCP_MBOX_SLOT_BYTES)
		return -EMSGSIZE;

	mutex_lock(&mb->tx_lock);

	ret = readl_poll_timeout(mb->set, val, !(val & pin_mask),
				 10, timeout_ms * 1000U);
	if (ret) {
		dev_err(vcp->dev, "mbox%u pin%u busy timeout (set=0x%x)\n",
			mbox_id, pin, val);
		mutex_unlock(&mb->tx_lock);
		return -EBUSY;
	}

	mtk_vcp_mbox_write_words(mb->base + slot * VCP_MBOX_SLOT_BYTES,
				 data, len_bytes);
	/* Flush mailbox payload before ringing the VCP doorbell. */
	wmb();
	writel(pin_mask, mb->set);

	mutex_unlock(&mb->tx_lock);
	return 0;
}

static void mtk_vcp_handle_ready(struct mtk_vcp *vcp, unsigned int mbox_id,
				 u32 img_sz)
{
	vcp->ready = true;
	complete_all(&vcp->ready_comp);
	dev_info(vcp->dev, "VCP ready on mbox%u (img_size=0x%x, expected=0x%x)\n",
		 mbox_id, img_sz, vcp->tcm_size);
}

static irqreturn_t mtk_vcp_mbox_isr(int irq, void *dev_id)
{
	struct vcp_mbox *mb = dev_id;
	struct mtk_vcp *vcp = mb->vcp;
	u32 sta;

	sta = readl(mb->clr);
	if (!sta)
		return IRQ_NONE;

	switch (mb->id) {
	case 0:
		if (sta & BIT(VCP_MBOX0_VDEC_RX_PIN)) {
			u32 buf[VCP_MBOX0_VDEC_RX_WORDS];
			mtk_vcp_ipi_cb_t cb;
			void *priv;
			unsigned long flags;

			mtk_vcp_mbox_read_words(buf,
						mb->base +
						VCP_MBOX0_VDEC_RX_SLOT *
						VCP_MBOX_SLOT_BYTES,
						VCP_MBOX0_VDEC_RX_WORDS);

			spin_lock_irqsave(&vcp->rx_lock, flags);
			cb = vcp->vdec_rx_cb;
			priv = vcp->vdec_rx_priv;
			spin_unlock_irqrestore(&vcp->rx_lock, flags);

			if (cb)
				cb(priv, buf, sizeof(buf));
		}
		break;
	case 1:
		if (sta & BIT(VCP_MBOX1_READY_RX_PIN)) {
			u32 img_sz = readl(mb->base +
					   VCP_MBOX1_READY_RX_SLOT *
					   VCP_MBOX_SLOT_BYTES);

			mtk_vcp_handle_ready(vcp, mb->id, img_sz);
		}
		if (sta & BIT(VCP_MBOX1_ERR_RX_PIN)) {
			u32 err_buf[VCP_MBOX1_ERR_RX_WORDS];

			mtk_vcp_mbox_read_words(err_buf,
						mb->base +
						VCP_MBOX1_ERR_RX_SLOT *
						VCP_MBOX_SLOT_BYTES,
						VCP_MBOX1_ERR_RX_WORDS);
			dev_err(vcp->dev, "VCP mbox1 err_info: case=%u sensor=%u\n",
				err_buf[0], err_buf[1]);
		}
		break;
	case 3:
		if (sta & BIT(VCP_MBOX3_READY_RX_PIN)) {
			u32 img_sz = readl(mb->base +
					   VCP_MBOX3_READY_RX_SLOT *
					   VCP_MBOX_SLOT_BYTES);

			mtk_vcp_handle_ready(vcp, mb->id, img_sz);
		}
		if (sta & BIT(VCP_MBOX3_ERR_RX_PIN)) {
			u32 err_buf[VCP_MBOX3_ERR_RX_WORDS];

			mtk_vcp_mbox_read_words(err_buf,
						mb->base +
						VCP_MBOX3_ERR_RX_SLOT *
						VCP_MBOX_SLOT_BYTES,
						VCP_MBOX3_ERR_RX_WORDS);
			dev_err(vcp->dev, "VCP mbox3 err_info: case=%u sensor=%u\n",
				err_buf[0], err_buf[1]);
		}
		if (sta & BIT(VCP_MBOX3_LOGGER_RX_PIN)) {
			u32 log_msg[VCP_MBOX3_LOGGER_RX_WORDS];

			mtk_vcp_mbox_read_words(log_msg,
						mb->base +
						VCP_MBOX3_LOGGER_RX_SLOT *
						VCP_MBOX_SLOT_BYTES,
						VCP_MBOX3_LOGGER_RX_WORDS);
			if (log_msg[0] == VCP_LOGGER_IPI_INIT &&
			    log_msg[4] <= vcp->tcm_size - sizeof(u32) &&
			    log_msg[5] > 0 &&
			    log_msg[2] <= vcp->tcm_size &&
			    log_msg[5] <= vcp->tcm_size - log_msg[2]) {
				vcp->log_buf_addr = log_msg[2];
				vcp->log_end_addr = log_msg[4];
				vcp->log_buf_maxlen = log_msg[5];
				/* Publish log metadata before log_info_valid. */
				smp_wmb();
				vcp->log_info_valid = true;
			}
			dev_dbg(vcp->dev,
				"VCP logger init msg: cmd=0x%x buf=0x%x end=0x%x len=0x%x\n",
				log_msg[0], log_msg[2], log_msg[4], log_msg[5]);
		}
		break;
	default:
		break;
	}

	writel(sta, mb->clr);
	writel(0x1, vcp->cfg + VCP_TO_SPM_REG);
	return IRQ_HANDLED;
}

static void mtk_vcp_wdt_irq_enable(struct mtk_vcp *vcp)
{
	unsigned long flags;
	bool need_enable = false;

	if (vcp->wdt_irq <= 0)
		return;

	spin_lock_irqsave(&vcp->wdt_lock, flags);
	if (!vcp->wdt_irq_enabled) {
		vcp->wdt_irq_enabled = true;
		need_enable = true;
	}
	spin_unlock_irqrestore(&vcp->wdt_lock, flags);

	if (need_enable)
		enable_irq(vcp->wdt_irq);
}

static void mtk_vcp_wdt_irq_disable(struct mtk_vcp *vcp)
{
	unsigned long flags;
	bool need_disable = false;

	if (vcp->wdt_irq <= 0)
		return;

	spin_lock_irqsave(&vcp->wdt_lock, flags);
	if (vcp->wdt_irq_enabled) {
		vcp->wdt_irq_enabled = false;
		need_disable = true;
	}
	spin_unlock_irqrestore(&vcp->wdt_lock, flags);

	if (need_disable)
		disable_irq(vcp->wdt_irq);
	else
		synchronize_irq(vcp->wdt_irq);
}

static void mtk_vcp_dump_tcm_log(struct mtk_vcp *vcp)
{
	u32 buf_addr, end_addr, maxlen, end_idx, start_idx, count, i;
	char *raw, *line;
	size_t lpos = 0;

	if (!vcp->log_info_valid)
		return;
	/* Pair with smp_wmb() in the mbox3 logger init handler. */
	smp_rmb();

	buf_addr = vcp->log_buf_addr;
	end_addr = vcp->log_end_addr;
	maxlen = vcp->log_buf_maxlen;

	end_idx = readl(vcp->sram + end_addr);
	if (end_idx >= maxlen)
		end_idx = 0;

	raw = kmalloc(maxlen, GFP_KERNEL);
	line = kmalloc(VCP_TCM_LOG_LINE_MAX + 1, GFP_KERNEL);
	if (!raw || !line) {
		kfree(line);
		kfree(raw);
		return;
	}

	memcpy_fromio(raw, vcp->sram + buf_addr, maxlen);

	if (raw[end_idx] == '\0') {
		count = min(end_idx, VCP_TCM_LOG_DUMP_MAX);
		start_idx = end_idx - count;
	} else {
		count = min(maxlen, VCP_TCM_LOG_DUMP_MAX);
		start_idx = (end_idx + maxlen - count) % maxlen;
	}

	dev_err(vcp->dev, "VCP TCM log tail (end=0x%x len=0x%x dump=%u):\n",
		end_idx, maxlen, count);

	for (i = 0; i < count; i++) {
		unsigned char ch = raw[(start_idx + i) % maxlen];

		if (ch == '\0' || ch == '\r')
			continue;
		if (ch == '\n' || lpos >= VCP_TCM_LOG_LINE_MAX) {
			if (lpos > 0) {
				line[lpos] = '\0';
				dev_err(vcp->dev, "VCP log: %s\n", line);
				lpos = 0;
			}
			if (ch == '\n')
				continue;
		}
		if (ch == '\t' || (ch >= 0x20 && ch <= 0x7e))
			line[lpos++] = ch;
	}
	if (lpos > 0) {
		line[lpos] = '\0';
		dev_err(vcp->dev, "VCP log: %s\n", line);
	}

	kfree(line);
	kfree(raw);
}

static void mtk_vcp_wdt_work_fn(struct work_struct *work)
{
	struct mtk_vcp *vcp = container_of(work, struct mtk_vcp, wdt_work);
	mtk_vcp_wdt_cb_t cb;
	void *priv;
	unsigned long flags;

	dev_err(vcp->dev,
		"VCP WDT IRQ! wdt=0x%x status=0x%x hint=0x%x bus_dbg=0x%x h0=0x%x h1=0x%x\n",
		vcp->wdt_sta,
		readl(vcp->cfg_core0 + VCP_CORE0_STATUS),
		readl(vcp->cfg + VCP_GPR_DEBUG_HINT),
		readl(vcp->cfg + VCP_BUS_DEBUG_OUT),
		readl(vcp->cfg_core0 + VCP_GPR_C0_H0_REBOOT),
		readl(vcp->cfg_core0 + VCP_GPR_C0_H1_REBOOT));
	dev_err(vcp->dev,
		"VCP H0 pc=0x%x lr=0x%x sp=0x%x (latch pc=0x%x lr=0x%x sp=0x%x)\n",
		readl(vcp->cfg_core0 + VCP_CORE0_MON_PC),
		readl(vcp->cfg_core0 + VCP_CORE0_MON_LR),
		readl(vcp->cfg_core0 + VCP_CORE0_MON_SP),
		readl(vcp->cfg_core0 + VCP_CORE0_MON_PC_LATCH),
		readl(vcp->cfg_core0 + VCP_CORE0_MON_LR_LATCH),
		readl(vcp->cfg_core0 + VCP_CORE0_MON_SP_LATCH));
	dev_err(vcp->dev,
		"VCP H1 pc=0x%x lr=0x%x sp=0x%x (latch pc=0x%x lr=0x%x sp=0x%x)\n",
		readl(vcp->cfg_core0 + VCP_CORE0_T1_MON_PC),
		readl(vcp->cfg_core0 + VCP_CORE0_T1_MON_LR),
		readl(vcp->cfg_core0 + VCP_CORE0_T1_MON_SP),
		readl(vcp->cfg_core0 + VCP_CORE0_T1_MON_PC_LATCH),
		readl(vcp->cfg_core0 + VCP_CORE0_T1_MON_LR_LATCH),
		readl(vcp->cfg_core0 + VCP_CORE0_T1_MON_SP_LATCH));

	mtk_vcp_dump_tcm_log(vcp);

	spin_lock_irqsave(&vcp->rx_lock, flags);
	cb = vcp->vdec_wdt_cb;
	priv = vcp->vdec_wdt_priv;
	spin_unlock_irqrestore(&vcp->rx_lock, flags);

	if (cb)
		cb(priv);
}

static irqreturn_t mtk_vcp_wdt_isr(int irq, void *dev_id)
{
	struct mtk_vcp *vcp = dev_id;
	unsigned long flags;
	u32 wdt_sta = readl(vcp->cfg_core0 + VCP_CORE0_WDT_IRQ);

	/* WDT status bit is write-1-to-clear; keep IRQ masked until reboot. */
	writel(VCP_WDT_IRQ_CLR, vcp->cfg_core0 + VCP_CORE0_WDT_IRQ);

	spin_lock_irqsave(&vcp->wdt_lock, flags);
	if (vcp->wdt_irq_enabled) {
		disable_irq_nosync(irq);
		vcp->wdt_irq_enabled = false;
	}
	vcp->wdt_sta = wdt_sta;
	spin_unlock_irqrestore(&vcp->wdt_lock, flags);

	vcp->ready = false;
	schedule_work(&vcp->wdt_work);
	return IRQ_HANDLED;
}

static u64 mtk_vcp_hyp_iova_to_phys(dma_addr_t iova)
{
	struct arm_smccc_res res;
	u32 ns_res;

	arm_smccc_smc(HYP_PMM_IOVA_TO_PHYS, lower_32_bits(iova),
		      upper_32_bits(iova), 0, 0, 0, 0, 0, &res);
	ns_res = (u32)res.a0;
	return (((u64)(ns_res & 0x7)) << 32) | (ns_res & ~0xfffU);
}

static int mtk_vcp_alloc_shared_mem(struct mtk_vcp *vcp)
{
	size_t off = 0, total_size;
	void *base_virt;
	dma_addr_t base_iova;
	int i;

	/*
	 * VCP firmware expects VDEC_MEM_ID, VENC_MEM_ID, and LOGGER_MEM_ID
	 * back-to-back, and programs one MPU region covering [dram_iova_base,
	 * dram_iova_base + dram_iova_size). Allocate one contiguous IOVA
	 * buffer for all reserved regions so there are no gaps.
	 */
	total_size = PAGE_ALIGN(vcp_mem_sizes[MTK_VCP_MEM_VDEC] +
				vcp_mem_sizes[MTK_VCP_MEM_VENC] +
				vcp_mem_sizes[MTK_VCP_MEM_LOGGER]);
	for (i = MTK_VCP_MEM_VDEC_PROP; i < MTK_VCP_MEM_MAX; i++)
		total_size += PAGE_ALIGN(vcp_mem_sizes[i]);

	base_virt = dma_alloc_coherent(vcp->dev, total_size, &base_iova,
				       GFP_KERNEL);
	if (!base_virt)
		return -ENOMEM;

	vcp->dram_virt_base = base_virt;
	vcp->dram_iova_base = base_iova;
	vcp->dram_iova_size = total_size;

	for (i = MTK_VCP_MEM_VDEC; i <= MTK_VCP_MEM_LOGGER; i++) {
		vcp->mem[i] = (struct vcp_mem_region) {
			.virt = (u8 *)base_virt + off,
			.iova = base_iova + off,
			.size = vcp_mem_sizes[i],
		};
		off += vcp_mem_sizes[i];
	}
	off = PAGE_ALIGN(off);

	for (i = MTK_VCP_MEM_VDEC_PROP; i < MTK_VCP_MEM_MAX; i++) {
		vcp->mem[i] = (struct vcp_mem_region) {
			.virt = (u8 *)base_virt + off,
			.iova = base_iova + off,
			.size = vcp_mem_sizes[i],
		};
		off += PAGE_ALIGN(vcp_mem_sizes[i]);
	}

	dev_info(vcp->dev,
		 "VCP shared IOVA range %pad + 0x%zx (packed=0x%x, hyp_pa=0x%llx, VDEC SHM %pad)\n",
		 &vcp->dram_iova_base, vcp->dram_iova_size,
		 mtk_vcp_pack_iova(vcp->dram_iova_base),
		 mtk_vcp_hyp_iova_to_phys(vcp->dram_iova_base),
		 &vcp->mem[MTK_VCP_MEM_VDEC].iova);
	return 0;
}

static void mtk_vcp_free_shared_mem(struct mtk_vcp *vcp)
{
	if (vcp->dram_virt_base) {
		dma_free_coherent(vcp->dev, vcp->dram_iova_size,
				  vcp->dram_virt_base, vcp->dram_iova_base);
		vcp->dram_virt_base = NULL;
	}
	memset(vcp->mem, 0, sizeof(vcp->mem));
}

static int mtk_vcp_boot_locked(struct mtk_vcp *vcp)
{
	struct arm_smccc_res res;
	unsigned long timeout;
	int ret, i;

	if (vcp->wedged) {
		dev_err(vcp->dev, "VCP wedged after previous halt failure\n");
		return -EIO;
	}

	mtk_vcp_mmup_clk_enable(vcp);

	ret = pm_runtime_resume_and_get(vcp->dev);
	if (ret < 0) {
		dev_err(vcp->dev, "pm_runtime_resume_and_get failed: %d\n", ret);
		mtk_vcp_mmup_clk_disable(vcp);
		return ret;
	}

	/* Enable MMuP DEVAPC access */
	arm_smccc_smc(MTK_SIP_KERNEL_DAPC_MMUP_CONTROL, 1,
		      0, 0, 0, 0, 0, 0, &res);

	/* Program shared DRAM window for VCP MPU setup */
	writel(mtk_vcp_pack_iova(vcp->dram_iova_base),
	       vcp->cfg_core0 + VCP_DRAM_RESV_ADDR_REG);
	writel((u32)vcp->dram_iova_size,
	       vcp->cfg_core0 + VCP_DRAM_RESV_SIZE_REG);

	mtk_vcp_mmup_clk_enable(vcp);

	vcp->ready = false;
	vcp->log_info_valid = false;
	reinit_completion(&vcp->ready_comp);

	writel(VCP_WDT_IRQ_CLR, vcp->cfg_core0 + VCP_CORE0_WDT_IRQ);

	for (i = 0; i < VCP_MBOX_COUNT; i++)
		enable_irq(vcp->mbox[i].irq);
	mtk_vcp_wdt_irq_enable(vcp);

	/* Release VCP RV55 core from reset (cold boot) */
	arm_smccc_smc(MTK_SIP_TINYSYS_VCP_CONTROL, VCP_SMC_OP_RESET_RELEASE,
		      1, 0, 0, 0, 0, 0, &res);
	dsb(sy);

	timeout = wait_for_completion_timeout(&vcp->ready_comp,
					      msecs_to_jiffies(3000));
	if (!timeout) {
		u32 pc1 = readl(vcp->cfg_core0 + VCP_CORE0_MON_PC);
		u32 t1_pc1 = readl(vcp->cfg_core0 + VCP_CORE0_T1_MON_PC);
		u32 pc2, t1_pc2, clk20 = 0;

		udelay(100);
		pc2 = readl(vcp->cfg_core0 + VCP_CORE0_MON_PC);
		t1_pc2 = readl(vcp->cfg_core0 + VCP_CORE0_T1_MON_PC);
		if (vcp->topckgen)
			regmap_read(vcp->topckgen, TOP_CLK_CFG_20, &clk20);

		dev_err(vcp->dev,
			"VCP boot timeout! rstn_clr=0x%x status=0x%x pc=0x%x->0x%x lr=0x%x sp=0x%x t1_pc=0x%x->0x%x h0=0x%x h1=0x%x smc=%lu\n",
			readl(vcp->cfg_core0 + VCP_CORE0_SW_RSTN_CLR),
			readl(vcp->cfg_core0 + VCP_CORE0_STATUS),
			pc1, pc2,
			readl(vcp->cfg_core0 + VCP_CORE0_MON_LR),
			readl(vcp->cfg_core0 + VCP_CORE0_MON_SP),
			t1_pc1, t1_pc2,
			readl(vcp->cfg_core0 + VCP_GPR_C0_H0_REBOOT),
			readl(vcp->cfg_core0 + VCP_GPR_C0_H1_REBOOT),
			res.a0);
		dev_err(vcp->dev,
			"VCP diag: wdt=0x%x dram=0x%x+0x%x bus_dbg=0x%x spm=0x%x mb_clr=%x/%x/%x/%x clk20=0x%x hyp_pa=0x%llx sram=%08x/%08x/%08x\n",
			readl(vcp->cfg_core0 + VCP_CORE0_WDT_IRQ),
			readl(vcp->cfg_core0 + VCP_DRAM_RESV_ADDR_REG),
			readl(vcp->cfg_core0 + VCP_DRAM_RESV_SIZE_REG),
			readl(vcp->cfg + VCP_BUS_DEBUG_OUT),
			readl(vcp->cfg + VCP_TO_SPM_REG),
			readl(vcp->mbox[0].clr),
			readl(vcp->mbox[1].clr),
			readl(vcp->mbox[2].clr),
			readl(vcp->mbox[3].clr),
			clk20,
			mtk_vcp_hyp_iova_to_phys(vcp->dram_iova_base),
			readl(vcp->sram),
			readl(vcp->sram + 0x300),
			readl(vcp->sram + 0x2000));
		ret = -ETIMEDOUT;
		goto err_shutdown;
	}

	/* Clear pending SPM interrupt latched during VCP boot. */
	writel(0xff, vcp->cfg + VCP_TO_SPM_REG);
	vcp->generation++;
	return 0;

err_shutdown:
	mtk_vcp_wdt_irq_disable(vcp);
	flush_work(&vcp->wdt_work);
	for (i = 0; i < VCP_MBOX_COUNT; i++)
		disable_irq(vcp->mbox[i].irq);

	writel(VCP_GIPC_HALT, vcp->cfg + VCP_R_GIPC_IN_SET);
	arm_smccc_smc(MTK_SIP_TINYSYS_VCP_CONTROL, VCP_SMC_OP_RESET_SET,
		      0, 0, 0, 0, 0, 0, &res);
	dsb(sy);
	arm_smccc_smc(MTK_SIP_KERNEL_DAPC_MMUP_CONTROL, 0,
		      0, 0, 0, 0, 0, 0, &res);
	pm_runtime_put_sync(vcp->dev);
	mtk_vcp_mmup_clk_disable(vcp);
	return ret;
}

static int mtk_vcp_halt_for_reset(struct mtk_vcp *vcp)
{
	u32 h0 = 0, h1 = 0, status = 0;
	bool rdy = false, halted = false;
	int i;

	/* Trigger VCP halt ISR so both harts flush and park in WFI. */
	writel(VCP_GIPC_HALT, vcp->cfg + VCP_R_GIPC_IN_SET);

	for (i = 0; i < 200; i++) {
		h0 = readl(vcp->cfg_core0 + VCP_GPR_C0_H0_REBOOT);
		h1 = readl(vcp->cfg_core0 + VCP_GPR_C0_H1_REBOOT);
		if (h0 == VCP_CORE_RDY_TO_REBOOT &&
		    h1 == VCP_CORE_RDY_TO_REBOOT) {
			rdy = true;
			break;
		}
		usleep_range(500, 1000);
	}

	for (i = 0; i < 500; i++) {
		status = readl(vcp->cfg_core0 + VCP_CORE0_STATUS);
		if ((status & VCP_CORE_HALT_MASK) == VCP_CORE_HALT_MASK) {
			halted = true;
			break;
		}
		usleep_range(500, 1000);
	}

	if (!rdy || !halted) {
		dev_warn(vcp->dev,
			 "VCP halt timeout (h0=0x%x h1=0x%x status=0x%x t0_pc=0x%x t1_pc=0x%x)\n",
			 h0, h1, status,
			 readl(vcp->cfg_core0 + VCP_CORE0_MON_PC),
			 readl(vcp->cfg_core0 + VCP_CORE0_T1_MON_PC));
		return -ETIMEDOUT;
	}

	return 0;
}

static void mtk_vcp_shutdown_locked(struct mtk_vcp *vcp)
{
	struct arm_smccc_res res;
	int i;

	vcp->ready = false;

	mtk_vcp_wdt_irq_disable(vcp);
	flush_work(&vcp->wdt_work);
	for (i = 0; i < VCP_MBOX_COUNT; i++)
		disable_irq(vcp->mbox[i].irq);

	if (mtk_vcp_halt_for_reset(vcp)) {
		/*
		 * Keep MM_PROC_DORMANT powered if either RV55 hart failed to
		 * park in WFI so in-flight bus transactions cannot wedge the
		 * SoC interconnect on power-down.
		 */
		dev_err(vcp->dev,
			"VCP failed to halt cleanly; keeping MMuP powered\n");
		vcp->wedged = true;
		return;
	}

	arm_smccc_smc(MTK_SIP_TINYSYS_VCP_CONTROL, VCP_SMC_OP_RESET_SET,
		      1, 0, 0, 0, 0, 0, &res);
	if (res.a0)
		dev_warn(vcp->dev, "VCP reset_set returned %ld\n",
			 (long)res.a0);
	dsb(sy);
	arm_smccc_smc(MTK_SIP_KERNEL_DAPC_MMUP_CONTROL, 0,
		      0, 0, 0, 0, 0, 0, &res);

	pm_runtime_put_sync(vcp->dev);
	mtk_vcp_mmup_clk_disable(vcp);
}

int mtk_vcp_power_get(struct mtk_vcp *vcp)
{
	int ret = 0;

	if (!vcp)
		return -ENODEV;

	mutex_lock(&vcp->power_lock);
	if (vcp->power_refcnt == 0) {
		ret = mtk_vcp_boot_locked(vcp);
		if (ret) {
			mutex_unlock(&vcp->power_lock);
			return ret;
		}
	}
	vcp->power_refcnt++;
	mutex_unlock(&vcp->power_lock);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_vcp_power_get);

void mtk_vcp_power_put(struct mtk_vcp *vcp)
{
	if (!vcp)
		return;

	mutex_lock(&vcp->power_lock);
	if (WARN_ON(!vcp->power_refcnt)) {
		mutex_unlock(&vcp->power_lock);
		return;
	}
	if (--vcp->power_refcnt == 0)
		mtk_vcp_shutdown_locked(vcp);
	mutex_unlock(&vcp->power_lock);
}
EXPORT_SYMBOL_GPL(mtk_vcp_power_put);

bool mtk_vcp_is_ready(struct mtk_vcp *vcp)
{
	return vcp && vcp->ready;
}
EXPORT_SYMBOL_GPL(mtk_vcp_is_ready);

unsigned int mtk_vcp_get_generation(struct mtk_vcp *vcp)
{
	return vcp ? vcp->generation : 0;
}
EXPORT_SYMBOL_GPL(mtk_vcp_get_generation);

struct device *mtk_vcp_get_dma_dev(struct mtk_vcp *vcp)
{
	return vcp ? vcp->dev : NULL;
}
EXPORT_SYMBOL_GPL(mtk_vcp_get_dma_dev);

void *mtk_vcp_get_mem_virt(struct mtk_vcp *vcp, enum mtk_vcp_mem_id id)
{
	if (!vcp || id >= MTK_VCP_MEM_MAX)
		return NULL;
	return vcp->mem[id].virt;
}
EXPORT_SYMBOL_GPL(mtk_vcp_get_mem_virt);

dma_addr_t mtk_vcp_get_mem_iova(struct mtk_vcp *vcp, enum mtk_vcp_mem_id id)
{
	if (!vcp || id >= MTK_VCP_MEM_MAX)
		return 0;
	return vcp->mem[id].iova;
}
EXPORT_SYMBOL_GPL(mtk_vcp_get_mem_iova);

size_t mtk_vcp_get_mem_size(struct mtk_vcp *vcp, enum mtk_vcp_mem_id id)
{
	if (!vcp || id >= MTK_VCP_MEM_MAX)
		return 0;
	return vcp->mem[id].size;
}
EXPORT_SYMBOL_GPL(mtk_vcp_get_mem_size);

int mtk_vcp_register_vdec_rx(struct mtk_vcp *vcp, mtk_vcp_ipi_cb_t cb, void *priv)
{
	unsigned long flags;

	if (!vcp)
		return -ENODEV;

	spin_lock_irqsave(&vcp->rx_lock, flags);
	vcp->vdec_rx_cb = cb;
	vcp->vdec_rx_priv = priv;
	spin_unlock_irqrestore(&vcp->rx_lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_vcp_register_vdec_rx);

void mtk_vcp_unregister_vdec_rx(struct mtk_vcp *vcp)
{
	unsigned long flags;

	if (!vcp)
		return;

	spin_lock_irqsave(&vcp->rx_lock, flags);
	vcp->vdec_rx_cb = NULL;
	vcp->vdec_rx_priv = NULL;
	spin_unlock_irqrestore(&vcp->rx_lock, flags);
}
EXPORT_SYMBOL_GPL(mtk_vcp_unregister_vdec_rx);

int mtk_vcp_register_wdt_cb(struct mtk_vcp *vcp, mtk_vcp_wdt_cb_t cb, void *priv)
{
	unsigned long flags;

	if (!vcp)
		return -ENODEV;

	spin_lock_irqsave(&vcp->rx_lock, flags);
	vcp->vdec_wdt_cb = cb;
	vcp->vdec_wdt_priv = priv;
	spin_unlock_irqrestore(&vcp->rx_lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(mtk_vcp_register_wdt_cb);

void mtk_vcp_unregister_wdt_cb(struct mtk_vcp *vcp)
{
	unsigned long flags;

	if (!vcp)
		return;

	spin_lock_irqsave(&vcp->rx_lock, flags);
	vcp->vdec_wdt_cb = NULL;
	vcp->vdec_wdt_priv = NULL;
	spin_unlock_irqrestore(&vcp->rx_lock, flags);
}
EXPORT_SYMBOL_GPL(mtk_vcp_unregister_wdt_cb);

int mtk_vcp_send_vdec_ipi(struct mtk_vcp *vcp, const void *data, size_t len,
			  unsigned int timeout_ms)
{
	if (!vcp || !vcp->ready)
		return -ENODEV;

	return mtk_vcp_mbox_send(vcp, 0, VCP_MBOX0_VDEC_TX_SLOT,
				 VCP_MBOX0_VDEC_TX_PIN, data, len,
				 VCP_MBOX0_VDEC_TX_WORDS, timeout_ms);
}
EXPORT_SYMBOL_GPL(mtk_vcp_send_vdec_ipi);

struct mtk_vcp *mtk_vcp_get_by_phandle(struct device *dev, const char *prop)
{
	struct device_node *np;
	struct platform_device *pdev;
	struct mtk_vcp *vcp;

	np = of_parse_phandle(dev->of_node, prop, 0);
	if (!np)
		return ERR_PTR(-ENODEV);

	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	vcp = platform_get_drvdata(pdev);
	if (!vcp) {
		put_device(&pdev->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}

	return vcp;
}
EXPORT_SYMBOL_GPL(mtk_vcp_get_by_phandle);

void mtk_vcp_put_handle(struct mtk_vcp *vcp)
{
	if (vcp)
		put_device(vcp->dev);
}
EXPORT_SYMBOL_GPL(mtk_vcp_put_handle);

/* Diagnostic sysfs attribute to test VCP boot/shutdown standalone. */
static ssize_t power_state_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct mtk_vcp *vcp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "ready=%d refcnt=%u gen=%u\n",
			  vcp->ready, vcp->power_refcnt, vcp->generation);
}

static ssize_t power_state_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct mtk_vcp *vcp = dev_get_drvdata(dev);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	if (on) {
		ret = mtk_vcp_power_get(vcp);
		if (ret)
			return ret;
	} else {
		mtk_vcp_power_put(vcp);
	}

	return count;
}
static DEVICE_ATTR_RW(power_state);

static void mtk_vcp_unlink_smi(struct mtk_vcp *vcp)
{
	while (vcp->smi_dev_nr > 0) {
		struct device *smi_dev = vcp->smi_devs[--vcp->smi_dev_nr];

		device_link_remove(vcp->dev, smi_dev);
		put_device(smi_dev);
		vcp->smi_devs[vcp->smi_dev_nr] = NULL;
	}
}

static int mtk_vcp_link_smi(struct mtk_vcp *vcp)
{
	struct device *dev = vcp->dev;
	int count, i;

	count = of_count_phandle_with_args(dev->of_node, "mediatek,smi", NULL);
	if (count <= 0)
		return 0;
	if (count > VCP_MAX_SMI_LINKS)
		return -EINVAL;

	for (i = 0; i < count; i++) {
		struct device_node *smi_node;
		struct platform_device *smi_pdev;
		struct device_link *link;

		smi_node = of_parse_phandle(dev->of_node, "mediatek,smi", i);
		if (!smi_node) {
			mtk_vcp_unlink_smi(vcp);
			return -EINVAL;
		}
		smi_pdev = of_find_device_by_node(smi_node);
		of_node_put(smi_node);
		if (!smi_pdev) {
			mtk_vcp_unlink_smi(vcp);
			return -EPROBE_DEFER;
		}
		if (!platform_get_drvdata(smi_pdev)) {
			put_device(&smi_pdev->dev);
			mtk_vcp_unlink_smi(vcp);
			return -EPROBE_DEFER;
		}
		link = device_link_add(dev, &smi_pdev->dev,
				       DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME);
		if (!link) {
			put_device(&smi_pdev->dev);
			mtk_vcp_unlink_smi(vcp);
			return -ENODEV;
		}
		vcp->smi_devs[vcp->smi_dev_nr++] = &smi_pdev->dev;
	}

	return 0;
}

static int mtk_vcp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_vcp *vcp;
	int i, ret;

	vcp = devm_kzalloc(dev, sizeof(*vcp), GFP_KERNEL);
	if (!vcp)
		return -ENOMEM;

	vcp->dev = dev;
	mutex_init(&vcp->power_lock);
	spin_lock_init(&vcp->wdt_lock);
	spin_lock_init(&vcp->rx_lock);
	INIT_WORK(&vcp->wdt_work, mtk_vcp_wdt_work_fn);
	init_completion(&vcp->ready_comp);

	vcp->sram = devm_platform_ioremap_resource_byname(pdev, "sram");
	if (IS_ERR(vcp->sram))
		return PTR_ERR(vcp->sram);

	vcp->cfg = devm_platform_ioremap_resource_byname(pdev, "cfg");
	if (IS_ERR(vcp->cfg))
		return PTR_ERR(vcp->cfg);

	vcp->cfg_core0 = devm_platform_ioremap_resource_byname(pdev, "cfg_core0");
	if (IS_ERR(vcp->cfg_core0))
		return PTR_ERR(vcp->cfg_core0);

	vcp->topckgen = syscon_regmap_lookup_by_phandle(dev->of_node,
							"mediatek,topckgen");
	if (IS_ERR(vcp->topckgen))
		return dev_err_probe(dev, PTR_ERR(vcp->topckgen),
				     "failed to get topckgen regmap\n");

	of_property_read_u32(dev->of_node, "mediatek,vcp-sram-size", &vcp->tcm_size);
	if (!vcp->tcm_size)
		vcp->tcm_size = 0x40000;

	for (i = 0; i < VCP_MBOX_COUNT; i++) {
		static const char * const irq_names[VCP_MBOX_COUNT] = {
			"vcp-mbox0", "vcp-mbox1", "vcp-mbox2", "vcp-mbox3",
		};
		char name[20];

		vcp->mbox[i].vcp = vcp;
		vcp->mbox[i].id = i;
		mutex_init(&vcp->mbox[i].tx_lock);

		snprintf(name, sizeof(name), "mbox%d_base", i);
		vcp->mbox[i].base = devm_platform_ioremap_resource_byname(pdev, name);
		if (IS_ERR(vcp->mbox[i].base))
			return PTR_ERR(vcp->mbox[i].base);

		snprintf(name, sizeof(name), "mbox%d_set", i);
		vcp->mbox[i].set = devm_platform_ioremap_resource_byname(pdev, name);
		if (IS_ERR(vcp->mbox[i].set))
			return PTR_ERR(vcp->mbox[i].set);

		snprintf(name, sizeof(name), "mbox%d_clr", i);
		vcp->mbox[i].clr = devm_platform_ioremap_resource_byname(pdev, name);
		if (IS_ERR(vcp->mbox[i].clr))
			return PTR_ERR(vcp->mbox[i].clr);

		snprintf(name, sizeof(name), "mbox%d", i);
		vcp->mbox[i].irq = platform_get_irq_byname(pdev, name);
		if (vcp->mbox[i].irq < 0)
			return vcp->mbox[i].irq;

		ret = devm_request_irq(dev, vcp->mbox[i].irq,
				       mtk_vcp_mbox_isr, IRQF_NO_AUTOEN,
				       irq_names[i], &vcp->mbox[i]);
		if (ret)
			return ret;
	}

	vcp->wdt_irq = platform_get_irq_byname_optional(pdev, "wdt");
	if (vcp->wdt_irq > 0) {
		ret = devm_request_irq(dev, vcp->wdt_irq, mtk_vcp_wdt_isr,
				       IRQF_NO_AUTOEN, "vcp-wdt", vcp);
		if (ret)
			return ret;
	}

	ret = mtk_vcp_link_smi(vcp);
	if (ret)
		return dev_err_probe(dev, ret, "failed to link VCP SMI suppliers\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34));
	if (ret) {
		mtk_vcp_unlink_smi(vcp);
		return ret;
	}

	ret = mtk_vcp_alloc_shared_mem(vcp);
	if (ret) {
		mtk_vcp_unlink_smi(vcp);
		return dev_err_probe(dev, ret, "failed to allocate VCP shared DRAM\n");
	}

	pm_runtime_enable(dev);
	platform_set_drvdata(pdev, vcp);

	ret = device_create_file(dev, &dev_attr_power_state);
	if (ret)
		dev_warn(dev, "failed to create power_state sysfs attr: %d\n", ret);

	return 0;
}

static void mtk_vcp_remove(struct platform_device *pdev)
{
	struct mtk_vcp *vcp = platform_get_drvdata(pdev);

	device_remove_file(&pdev->dev, &dev_attr_power_state);

	mutex_lock(&vcp->power_lock);
	if (vcp->power_refcnt) {
		vcp->power_refcnt = 0;
		mtk_vcp_shutdown_locked(vcp);
	}
	mutex_unlock(&vcp->power_lock);

	cancel_work_sync(&vcp->wdt_work);

	pm_runtime_disable(&pdev->dev);
	mtk_vcp_free_shared_mem(vcp);
	mtk_vcp_unlink_smi(vcp);
}

static const struct of_device_id mtk_vcp_of_match[] = {
	{ .compatible = "mediatek,mt6897-vcp" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_vcp_of_match);

static struct platform_driver mtk_vcp_driver = {
	.probe = mtk_vcp_probe,
	.remove = mtk_vcp_remove,
	.driver = {
		.name = "mtk-vcp",
		.of_match_table = mtk_vcp_of_match,
	},
};
module_platform_driver(mtk_vcp_driver);

MODULE_DESCRIPTION("MediaTek MT6897 Video Co-Processor (VCP) driver");
MODULE_LICENSE("GPL");
