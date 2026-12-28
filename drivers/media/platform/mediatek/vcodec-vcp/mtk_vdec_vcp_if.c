// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6897 VCP stateful video decoder IPI, power/clock, and IRQ layer.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/kthread.h>
#include <linux/moduleparam.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "mtk_vdec_vcp.h"

#define MTK_VDEC_IPI_SEND_TIMEOUT_MS	1000U
#define MTK_VDEC_IPI_ACK_TIMEOUT_MS	5000U
#define MTK_VDEC_FIRST_START_TIMEOUT_MS	15000U
#define MTK_VDEC_WAIT_ISR_TIMEOUT_MS	2000U
#define MTK_VDEC_VCP_CACHE_LINE		128U
#define MTK_VDEC_MAX_ALLOC_SIZE		(128U * 1024U * 1024U)
#define MTK_VDEC_VCP_STR_LEN		256U

static char vcp_property[MTK_VDEC_VCP_STR_LEN] =
	"vendor.mtk.vdec.frame.layout.debug 1 vendor.mtk.vdec.frame.layout.mode 0";
module_param_string(vcp_property, vcp_property, sizeof(vcp_property), 0644);
MODULE_PARM_DESC(vcp_property,
		 "VCP VDEC property string (defaults to uncompressed MM21 layout)");

static char vcp_log[MTK_VDEC_VCP_STR_LEN];
module_param_string(vcp_log, vcp_log, sizeof(vcp_log), 0644);
MODULE_PARM_DESC(vcp_log, "Optional VCP VDEC log configuration string");

/* Hardware register offsets */
#define MTK_VDEC_HW_ACTIVE		0x10U
#define MTK_VDEC_MCORE_ENABLE_DEC	0x60U
#define MTK_VDEC_IRQ_CFG_REG		0xa4U
#define  MTK_VDEC_IRQ_CFG		0x11U
#define  MTK_VDEC_IRQ_CLR		0x10U
#define  MTK_VDEC_IRQ_STATUS_SUCCESS	0x10000U
#define MTK_VDEC_MISC_RDMA_CRC_REG	(103U * 4U)
#define MTK_VDEC_SOC_GCON_MCORE_IRQ	(9U * 4U)
#define MTK_VDEC_RACING_INFO_OFFSET	0x100U

static int mtk_vdec_ipi_status_to_errno(s32 status)
{
	switch (status) {
	case MTK_VDEC_IPI_OK:
		return 0;
	case MTK_VDEC_IPI_MAX_INST:
		return -EBUSY;
	case MTK_VDEC_IPI_ILSEQ:
		return -EILSEQ;
	case MTK_VDEC_IPI_INVALID_ID:
		return -EINVAL;
	case MTK_VDEC_IPI_DMA_FAIL:
		return -ENOMEM;
	case MTK_VDEC_IPI_FAIL:
	default:
		return -EINVAL;
	}
}

static enum mtk_vdec_codec_id mtk_vdec_fourcc_to_codec_id(u32 fourcc)
{
	switch (mtk_v4l2_to_vcp_fourcc(fourcc)) {
	case V4L2_PIX_FMT_H264:
		return MTK_VDEC_CODEC_H264;
	case MTK_VCP_FOURCC_H265:
		return MTK_VDEC_CODEC_H265;
	case MTK_VCP_FOURCC_HEIF:
		return MTK_VDEC_CODEC_HEIF;
	case V4L2_PIX_FMT_VP8:
		return MTK_VDEC_CODEC_VP8;
	case V4L2_PIX_FMT_VP9:
		return MTK_VDEC_CODEC_VP9;
	case V4L2_PIX_FMT_MPEG4:
		return MTK_VDEC_CODEC_MPEG4;
	case V4L2_PIX_FMT_H263:
		return MTK_VDEC_CODEC_H263;
	case V4L2_PIX_FMT_MPEG1:
	case V4L2_PIX_FMT_MPEG2:
		return MTK_VDEC_CODEC_MPEG12;
	case MTK_VCP_FOURCC_WMV1:
	case MTK_VCP_FOURCC_WMV2:
	case MTK_VCP_FOURCC_WMV3:
	case MTK_VCP_FOURCC_WMVA:
	case MTK_VCP_FOURCC_WVC1:
		return MTK_VDEC_CODEC_WMV;
	case MTK_VCP_FOURCC_RV30:
		return MTK_VDEC_CODEC_RV30;
	case MTK_VCP_FOURCC_RV40:
		return MTK_VDEC_CODEC_RV40;
	case MTK_VCP_FOURCC_AV1:
		return MTK_VDEC_CODEC_AV1;
	default:
		return MTK_VDEC_CODEC_UNKNOWN;
	}
}

static void mtk_vdec_vcp_pw_on(struct mtk_vdec_vcp_dev *dev)
{
	unsigned int i;
	int ret;

	mutex_lock(&dev->pw_lock);
	if (dev->pw_refcnt++ == 0) {
		ret = clk_prepare_enable(dev->clk_sel);
		if (ret)
			dev_warn(dev->dev, "vdec_sel enable failed: %d\n", ret);
	}
	for (i = 0; i < dev->num_larbs; i++) {
		ret = pm_runtime_resume_and_get(dev->larbs[i]);
		if (ret < 0)
			dev_err(dev->dev, "larb%u resume failed: %d\n", i, ret);
	}
	mutex_unlock(&dev->pw_lock);
}

static void mtk_vdec_vcp_pw_off(struct mtk_vdec_vcp_dev *dev)
{
	unsigned int i;

	mutex_lock(&dev->pw_lock);
	for (i = 0; i < dev->num_larbs; i++)
		pm_runtime_put_sync(dev->larbs[i]);
	if (dev->pw_refcnt && --dev->pw_refcnt == 0)
		clk_disable_unprepare(dev->clk_sel);
	mutex_unlock(&dev->pw_lock);
}

static void mtk_vdec_vcp_clk_on(struct mtk_vdec_vcp_dev *dev,
				enum mtk_vdec_hw_id hw_id)
{
	int i, ret;

	mtk_vdec_vcp_pw_on(dev);

	ret = clk_prepare_enable(dev->clk_soc);
	if (ret)
		dev_err(dev->dev, "clk_soc enable failed: %d\n", ret);

	if (hw_id == MTK_VDEC_HW_CORE) {
		ret = clk_prepare_enable(dev->clk_core);
		if (ret)
			dev_err(dev->dev, "clk_core enable failed: %d\n", ret);
	} else {
		ret = clk_prepare_enable(dev->clk_lat);
		if (ret)
			dev_err(dev->dev, "clk_lat enable failed: %d\n", ret);
	}

	if (dev->reg_racing_ctrl) {
		mutex_lock(&dev->racing_lock);
		if (dev->active_cnt++ == 0) {
			void __iomem *base = dev->reg_racing_ctrl +
					     MTK_VDEC_RACING_INFO_OFFSET;

			for (i = 0; i < MTK_VDEC_VCP_RACING_REGS; i++)
				writel(dev->racing_info[i], base + i * 4);
		}
		mutex_unlock(&dev->racing_lock);
	}
}

static void mtk_vdec_vcp_clk_off(struct mtk_vdec_vcp_dev *dev,
				 enum mtk_vdec_hw_id hw_id)
{
	int i;

	if (dev->reg_racing_ctrl) {
		mutex_lock(&dev->racing_lock);
		if (dev->active_cnt && --dev->active_cnt == 0) {
			void __iomem *base = dev->reg_racing_ctrl +
					     MTK_VDEC_RACING_INFO_OFFSET;

			for (i = 0; i < MTK_VDEC_VCP_RACING_REGS; i++)
				dev->racing_info[i] = readl(base + i * 4);
		}
		mutex_unlock(&dev->racing_lock);
	}

	clk_disable_unprepare(dev->clk_soc);
	if (hw_id == MTK_VDEC_HW_CORE)
		clk_disable_unprepare(dev->clk_core);
	else
		clk_disable_unprepare(dev->clk_lat);

	mtk_vdec_vcp_pw_off(dev);
}

static void mtk_vdec_vcp_hw_lock(struct mtk_vdec_vcp_ctx *ctx,
				 enum mtk_vdec_hw_id hw_id)
{
	struct mtk_vdec_vcp_dev *dev = ctx->dev;
	unsigned long flags;

	if (hw_id >= MTK_VDEC_HW_NUM)
		return;

	down(&dev->hw_sem[hw_id]);

	spin_lock_irqsave(&dev->curr_ctx_lock, flags);
	dev->curr_ctx[hw_id] = ctx;
	ctx->irq_cond[hw_id] = false;
	spin_unlock_irqrestore(&dev->curr_ctx_lock, flags);

	ctx->hw_locked[hw_id] = true;
	mtk_vdec_vcp_clk_on(dev, hw_id);
	/*
	 * VCP owns the VDEC LAT and CORE interrupts directly through its own
	 * INTC. Keep the AP GIC lines masked unless VCP requests WAITISR.
	 */
	dev_dbg(dev->dev, "[%u] HW lock hw=%d\n", ctx->id, hw_id);
}

static void mtk_vdec_vcp_hw_unlock(struct mtk_vdec_vcp_ctx *ctx,
				   enum mtk_vdec_hw_id hw_id)
{
	struct mtk_vdec_vcp_dev *dev = ctx->dev;
	unsigned long flags;

	if (hw_id >= MTK_VDEC_HW_NUM || !ctx->hw_locked[hw_id])
		return;

	dev_dbg(dev->dev, "[%u] HW unlock hw=%d\n", ctx->id, hw_id);
	mtk_vdec_vcp_clk_off(dev, hw_id);

	spin_lock_irqsave(&dev->curr_ctx_lock, flags);
	if (dev->curr_ctx[hw_id] == ctx)
		dev->curr_ctx[hw_id] = NULL;
	spin_unlock_irqrestore(&dev->curr_ctx_lock, flags);

	ctx->hw_locked[hw_id] = false;
	up(&dev->hw_sem[hw_id]);
}

irqreturn_t mtk_vdec_vcp_core_irq(int irq, void *priv)
{
	struct mtk_vdec_vcp_dev *dev = priv;
	struct mtk_vdec_vcp_ctx *ctx;
	void __iomem *misc_irq = dev->reg_misc + MTK_VDEC_IRQ_CFG_REG;
	unsigned long flags;
	u32 cg_status, dec_done;

	spin_lock_irqsave(&dev->curr_ctx_lock, flags);
	ctx = dev->curr_ctx[MTK_VDEC_HW_CORE];
	spin_unlock_irqrestore(&dev->curr_ctx_lock, flags);
	if (!ctx)
		return IRQ_HANDLED;

	cg_status = readl(dev->reg_base);
	if (cg_status & MTK_VDEC_HW_ACTIVE) {
		dev_err_ratelimited(dev->dev,
				    "CORE ISR while VDEC active (0x%08x)\n",
				    cg_status);
		return IRQ_HANDLED;
	}

	dec_done = readl(misc_irq);
	if ((dec_done & MTK_VDEC_IRQ_STATUS_SUCCESS) !=
	    MTK_VDEC_IRQ_STATUS_SUCCESS)
		return IRQ_HANDLED;

	/* Ignore RDMA CRC interrupt. */
	if (readl(dev->reg_misc + MTK_VDEC_MISC_RDMA_CRC_REG) & 0x10U)
		return IRQ_HANDLED;

	if (dev->reg_soc_gcon &&
	    (readl(dev->reg_base + MTK_VDEC_MCORE_ENABLE_DEC) & 0x1U)) {
		void __iomem *gcon = dev->reg_soc_gcon +
				     MTK_VDEC_SOC_GCON_MCORE_IRQ;

		writel(readl(gcon) | 0x10000U, gcon);
		writel(readl(gcon) & ~0x10000U, gcon);
	} else {
		writel(readl(misc_irq) | MTK_VDEC_IRQ_CFG, misc_irq);
		writel(readl(misc_irq) & ~MTK_VDEC_IRQ_CLR, misc_irq);
	}

	ctx->irq_cond[MTK_VDEC_HW_CORE] = true;
	wake_up_interruptible(&ctx->irq_wq[MTK_VDEC_HW_CORE]);
	return IRQ_HANDLED;
}

irqreturn_t mtk_vdec_vcp_lat_irq(int irq, void *priv)
{
	struct mtk_vdec_vcp_dev *dev = priv;
	struct mtk_vdec_vcp_ctx *ctx;
	void __iomem *lat_irq = dev->reg_lat_misc + MTK_VDEC_IRQ_CFG_REG;
	unsigned long flags;
	u32 cg_status, dec_done;

	spin_lock_irqsave(&dev->curr_ctx_lock, flags);
	ctx = dev->curr_ctx[MTK_VDEC_HW_LAT];
	spin_unlock_irqrestore(&dev->curr_ctx_lock, flags);
	if (!ctx)
		return IRQ_HANDLED;

	cg_status = readl(dev->reg_base);
	if (cg_status & MTK_VDEC_HW_ACTIVE) {
		dev_err_ratelimited(dev->dev,
				    "LAT ISR while VDEC active (0x%08x)\n",
				    cg_status);
		return IRQ_HANDLED;
	}

	dec_done = readl(lat_irq);
	if ((dec_done & MTK_VDEC_IRQ_STATUS_SUCCESS) !=
	    MTK_VDEC_IRQ_STATUS_SUCCESS)
		return IRQ_HANDLED;

	writel(readl(lat_irq) | MTK_VDEC_IRQ_CFG, lat_irq);
	writel(readl(lat_irq) & ~MTK_VDEC_IRQ_CLR, lat_irq);

	ctx->irq_cond[MTK_VDEC_HW_LAT] = true;
	wake_up_interruptible(&ctx->irq_wq[MTK_VDEC_HW_LAT]);
	return IRQ_HANDLED;
}

static int mtk_vdec_vcp_wait_isr(struct mtk_vdec_vcp_ctx *ctx, int hw_id)
{
	struct mtk_vdec_vcp_dev *dev = ctx->dev;
	long ret;

	if (hw_id < 0 || hw_id >= MTK_VDEC_HW_NUM)
		return -1;

	enable_irq(dev->irq[hw_id]);
	ret = wait_event_interruptible_timeout(ctx->irq_wq[hw_id],
					       ctx->irq_cond[hw_id],
					       msecs_to_jiffies(MTK_VDEC_WAIT_ISR_TIMEOUT_MS));
	disable_irq(dev->irq[hw_id]);
	ctx->irq_cond[hw_id] = false;
	if (!ret) {
		dev_err(ctx->dev->dev, "[%u] WAITISR hw=%d timeout\n",
			ctx->id, hw_id);
		return -1;
	}
	if (ret == -ERESTARTSYS)
		return -2;
	dev_dbg(ctx->dev->dev, "[%u] WAITISR hw=%d done\n", ctx->id, hw_id);
	return 0;
}

static struct device *mtk_vdec_mem_dev(struct mtk_vdec_vcp_dev *dev, u32 type)
{
	switch (type) {
	case MEM_TYPE_FOR_SW:
		return mtk_vcp_get_dma_dev(dev->vcp);
	case MEM_TYPE_FOR_HW:
	case MEM_TYPE_FOR_UBE_HW:
		return dev->dev;
	default:
		return NULL;
	}
}

static void mtk_vdec_copy_vcp_str(struct mtk_vdec_vcp_dev *dev,
				  enum mtk_vcp_mem_id id, const char *src)
{
	void *va = mtk_vcp_get_mem_virt(dev->vcp, id);
	size_t sz = mtk_vcp_get_mem_size(dev->vcp, id);
	size_t len;

	if (!va || !sz)
		return;

	len = strnlen(src, MTK_VDEC_VCP_STR_LEN - 1);
	while (len > 0 && (src[len - 1] == '\n' || src[len - 1] == '\r'))
		len--;
	if (len >= sz)
		len = sz - 1;

	memset(va, 0, sz);
	if (len)
		memcpy(va, src, len);
	dma_wmb();
}

static void mtk_vdec_sync_vcp_strings(struct mtk_vdec_vcp_dev *dev)
{
	mtk_vdec_copy_vcp_str(dev, MTK_VCP_MEM_VDEC_PROP, vcp_property);
	mtk_vdec_copy_vcp_str(dev, MTK_VCP_MEM_VDEC_LOG, vcp_log);
}

static void mtk_vdec_handle_mem_alloc(struct mtk_vdec_vcp_dev *dev,
				      struct mtk_vdec_vcp_inst *inst,
				      struct mtk_vdec_vcu_ipi_mem_op *msg)
{
	struct mtk_vdec_vcp_mem_node *node;
	struct device *dma_dev;
	size_t alloc_len;

	if (msg->mem.type == MEM_TYPE_FOR_SHM) {
		void *va = mtk_vcp_get_mem_virt(dev->vcp, MTK_VCP_MEM_VDEC);
		dma_addr_t iova = mtk_vcp_get_mem_iova(dev->vcp, MTK_VCP_MEM_VDEC);
		size_t sz = mtk_vcp_get_mem_size(dev->vcp, MTK_VCP_MEM_VDEC);

		if (!va || !iova || !sz) {
			msg->status = -ENOMEM;
			msg->mem.pa = 0;
			msg->mem.iova = 0;
			return;
		}
		mtk_vdec_sync_vcp_strings(dev);
		msg->status = 0;
		msg->mem.va = (u64)(uintptr_t)va;
		msg->mem.pa = (u64)iova;
		msg->mem.iova = (u64)iova;
		msg->mem.len = (u32)sz;
		msg->vcp_addr[0] = mtk_vcp_pack_iova(
			mtk_vcp_get_mem_iova(dev->vcp, MTK_VCP_MEM_VDEC_PROP));
		msg->vcp_addr[1] = mtk_vcp_pack_iova(
			mtk_vcp_get_mem_iova(dev->vcp, MTK_VCP_MEM_VDEC_LOG));
		return;
	}

	if (!inst || !msg->mem.len || msg->mem.len > MTK_VDEC_MAX_ALLOC_SIZE) {
		msg->status = -EINVAL;
		msg->mem.pa = 0;
		msg->mem.iova = 0;
		return;
	}

	dma_dev = mtk_vdec_mem_dev(dev, msg->mem.type);
	if (!dma_dev) {
		dev_err(dev->dev, "unsupported MEM_ALLOC type=%u len=%u\n",
			msg->mem.type, msg->mem.len);
		msg->status = -EOPNOTSUPP;
		msg->mem.pa = 0;
		msg->mem.iova = 0;
		return;
	}

	node = kzalloc_obj(*node);
	if (!node) {
		msg->status = -ENOMEM;
		msg->mem.pa = 0;
		msg->mem.iova = 0;
		return;
	}

	alloc_len = msg->mem.len;
	if (msg->mem.type == MEM_TYPE_FOR_SW)
		alloc_len = ALIGN(alloc_len, MTK_VDEC_VCP_CACHE_LINE) +
			    MTK_VDEC_VCP_CACHE_LINE;
	alloc_len = PAGE_ALIGN(alloc_len);

	node->virt = dma_alloc_coherent(dma_dev, alloc_len, &node->dma_addr,
					GFP_KERNEL);
	if (!node->virt) {
		kfree(node);
		msg->status = -ENOMEM;
		msg->mem.pa = 0;
		msg->mem.iova = 0;
		return;
	}

	node->dma_dev = dma_dev;
	node->alloc_len = alloc_len;

	msg->status = 0;
	msg->mem.va = (u64)(uintptr_t)node;
	msg->mem.pa = (u64)node->dma_addr;
	msg->mem.iova = (u64)node->dma_addr;
	node->mem = msg->mem;

	mutex_lock(&inst->mem_lock);
	list_add_tail(&node->list, &inst->mem_list);
	mutex_unlock(&inst->mem_lock);

	dev_dbg(dev->dev, "[%u] MEM_ALLOC type=%u len=%u alloc=%zu iova=%pad\n",
		inst->ctx->id, msg->mem.type, msg->mem.len, alloc_len,
		&node->dma_addr);
}

static void mtk_vdec_handle_mem_free(struct mtk_vdec_vcp_dev *dev,
				     struct mtk_vdec_vcp_inst *inst,
				     struct mtk_vdec_vcu_ipi_mem_op *msg)
{
	struct mtk_vdec_vcp_mem_node *node, *found = NULL;

	if (!inst) {
		msg->status = -EINVAL;
		return;
	}

	mutex_lock(&inst->mem_lock);
	list_for_each_entry(node, &inst->mem_list, list) {
		if (!memcmp(&node->mem, &msg->mem, sizeof(node->mem))) {
			list_del(&node->list);
			found = node;
			break;
		}
	}
	mutex_unlock(&inst->mem_lock);

	if (!found) {
		dev_warn(dev->dev, "MEM_FREE not found iova=0x%llx len=%u type=%u\n",
			 msg->mem.iova, msg->mem.len, msg->mem.type);
		msg->status = -ENOENT;
		return;
	}

	dma_free_coherent(found->dma_dev, found->alloc_len,
			  found->virt, found->dma_addr);
	kfree(found);
	msg->status = 0;
}

static void mtk_vdec_free_all_mem(struct mtk_vdec_vcp_inst *inst)
{
	struct mtk_vdec_vcp_mem_node *node, *tmp;

	mutex_lock(&inst->mem_lock);
	list_for_each_entry_safe(node, tmp, &inst->mem_list, list) {
		list_del(&node->list);
		dma_free_coherent(node->dma_dev, node->alloc_len,
				  node->virt, node->dma_addr);
		kfree(node);
	}
	mutex_unlock(&inst->mem_lock);
}

static int mtk_vdec_send_ack(struct mtk_vdec_vcp_dev *dev,
			     const void *msg, size_t len)
{
	struct mtk_vdec_share_obj obj;

	if (len > sizeof(obj.share_buf))
		return -EMSGSIZE;

	memset(&obj, 0, sizeof(obj));
	obj.id = MTK_VDEC_IPI_COMMON;
	obj.len = len;
	memcpy(obj.share_buf, msg, len);

	return mtk_vcp_send_vdec_ipi(dev->vcp, &obj,
				     offsetof(struct mtk_vdec_share_obj, share_buf) +
				     ALIGN(len, 4),
				     MTK_VDEC_IPI_SEND_TIMEOUT_MS);
}

static int mtk_vdec_vcp_ipi_send(struct mtk_vdec_vcp_inst *inst,
				 const void *msg, size_t len, bool is_res)
{
	struct mtk_vdec_vcp_dev *dev = inst->ctx->dev;
	struct mtk_vdec_share_obj obj;
	struct mutex *lock;
	wait_queue_head_t *wq;
	bool *signaled;
	unsigned long timeout;
	const struct mtk_vdec_ap_ipi_cmd *cmd = msg;
	long wret;
	int ret;

	if (len > sizeof(obj.share_buf))
		return -EMSGSIZE;

	lock = is_res ? &dev->ipi_mutex_res : &dev->ipi_mutex;
	wq = is_res ? &inst->wq_res : &inst->wq;
	signaled = is_res ? &inst->signaled_res : &inst->signaled;

	mutex_lock(lock);

	if (inst->abort || !mtk_vcp_is_ready(dev->vcp) ||
	    inst->vcp_gen != mtk_vcp_get_generation(dev->vcp)) {
		mutex_unlock(lock);
		return -EIO;
	}

	memset(&obj, 0, sizeof(obj));
	obj.id = is_res ? MTK_VDEC_IPI_RESOURCE : MTK_VDEC_IPI_COMMON;
	obj.len = len;
	memcpy(obj.share_buf, msg, len);

	*signaled = false;
	if (!is_res)
		inst->failure = 0;

	ret = mtk_vcp_send_vdec_ipi(dev->vcp, &obj,
				    offsetof(struct mtk_vdec_share_obj, share_buf) +
				    ALIGN(len, 4),
				    MTK_VDEC_IPI_SEND_TIMEOUT_MS);
	if (ret) {
		dev_err(dev->dev, "[%u] IPI send 0x%x failed: %d\n",
			inst->ctx->id, cmd->msg_id, ret);
		inst->abort = true;
		mutex_unlock(lock);
		return -EIO;
	}

	if (cmd->msg_id == AP_IPIMSG_DEC_START &&
	    inst->ctx->state == MTK_VDEC_STATE_INIT)
		timeout = msecs_to_jiffies(MTK_VDEC_FIRST_START_TIMEOUT_MS);
	else
		timeout = msecs_to_jiffies(MTK_VDEC_IPI_ACK_TIMEOUT_MS);

	wret = wait_event_timeout(*wq, *signaled || inst->abort, timeout);
	*signaled = false;

	if (wret == 0 || inst->abort) {
		dev_err(dev->dev, "[%u] IPI 0x%x ack timeout/abort (wret=%ld fail=%d)\n",
			inst->ctx->id, cmd->msg_id, wret, inst->failure);
		inst->abort = true;
		mutex_unlock(lock);
		return -EIO;
	}

	ret = is_res ? 0 : inst->failure;
	mutex_unlock(lock);
	return ret;
}

static void mtk_vdec_handle_init_ack(struct mtk_vdec_vcp_dev *dev,
				     struct mtk_vdec_vcp_inst *inst,
				     const struct mtk_vdec_vcu_ipi_init_ack *msg)
{
	void *shm_va = mtk_vcp_get_mem_virt(dev->vcp, MTK_VCP_MEM_VDEC);
	dma_addr_t shm_iova = mtk_vcp_get_mem_iova(dev->vcp, MTK_VCP_MEM_VDEC);
	size_t shm_sz = mtk_vcp_get_mem_size(dev->vcp, MTK_VCP_MEM_VDEC);
	u64 off;

	off = (msg->vcu_inst_addr & 0x0fffffffULL) - (shm_iova & 0x0fffffffULL);
	if (!shm_va || off + sizeof(struct mtk_vdec_vsi) > shm_sz) {
		dev_err(dev->dev, "bad vcu_inst_addr 0x%llx (shm %pad + 0x%zx)\n",
			msg->vcu_inst_addr, &shm_iova, shm_sz);
		inst->failure = -EFAULT;
		return;
	}

	inst->vsi = (struct mtk_vdec_vsi *)((u8 *)shm_va + off);
	inst->vcu_inst_addr = msg->vcu_inst_addr;
}

static void mtk_vdec_handle_query_cap_ack(struct mtk_vdec_vcp_dev *dev,
					  struct mtk_vdec_vcp_inst *inst,
					  const struct mtk_vdec_vcu_ipi_query_cap_ack *msg)
{
	void *shm_va = mtk_vcp_get_mem_virt(dev->vcp, MTK_VCP_MEM_VDEC);
	dma_addr_t shm_iova = mtk_vcp_get_mem_iova(dev->vcp, MTK_VCP_MEM_VDEC);
	size_t shm_sz = mtk_vcp_get_mem_size(dev->vcp, MTK_VCP_MEM_VDEC);
	size_t copy_len = 0;
	u64 off;

	if (msg->id == GET_PARAM_VDEC_CAP_SUPPORTED_FORMATS)
		copy_len = sizeof(struct mtk_vdec_video_fmt) *
			   MTK_VDEC_VCP_MAX_CODECS;
	else if (msg->id == GET_PARAM_VDEC_CAP_FRAME_SIZES)
		copy_len = sizeof(struct mtk_vdec_framesizes) *
			   MTK_VDEC_VCP_MAX_CODECS;
	else
		return;

	off = (msg->vcu_data_addr & 0x0fffffffULL) - (shm_iova & 0x0fffffffULL);
	if (!shm_va || !msg->ap_data_addr || off + copy_len > shm_sz) {
		dev_err(dev->dev, "bad query_cap addr 0x%llx (off=0x%llx len=0x%zx)\n",
			msg->vcu_data_addr, off, copy_len);
		inst->failure = -EFAULT;
		return;
	}

	memcpy((void *)(uintptr_t)msg->ap_data_addr, (u8 *)shm_va + off, copy_len);
}

static void mtk_vdec_free_mq_node(struct mtk_vdec_vcp_dev *dev,
				  struct mtk_vdec_vcp_mq_node *node)
{
	unsigned long flags;

	spin_lock_irqsave(&dev->mq_lock, flags);
	list_add(&node->list, &dev->mq_free);
	spin_unlock_irqrestore(&dev->mq_lock, flags);
}

static void mtk_vdec_vcp_wdt_cb(void *priv)
{
	struct mtk_vdec_vcp_dev *dev = priv;
	struct mtk_vdec_vcp_ctx *ctx;

	mutex_lock(&dev->ctx_mutex);
	list_for_each_entry(ctx, &dev->ctx_list, list) {
		if (ctx->inst) {
			ctx->inst->abort = true;
			wake_up_all(&ctx->inst->wq);
			wake_up_all(&ctx->inst->wq_res);
		}
		if (ctx->m2m_ctx) {
			vb2_queue_error(v4l2_m2m_get_src_vq(ctx->m2m_ctx));
			vb2_queue_error(v4l2_m2m_get_dst_vq(ctx->m2m_ctx));
		}
	}
	mutex_unlock(&dev->ctx_mutex);
}

static void mtk_vdec_vcp_rx_cb(void *priv, const void *data, size_t len)
{
	struct mtk_vdec_vcp_dev *dev = priv;
	struct mtk_vdec_vcp_mq_node *node;
	unsigned long flags;

	if (len > sizeof(node->obj))
		len = sizeof(node->obj);

	spin_lock_irqsave(&dev->mq_lock, flags);
	if (list_empty(&dev->mq_free)) {
		spin_unlock_irqrestore(&dev->mq_lock, flags);
		dev_err_ratelimited(dev->dev, "VDEC IPI message queue overflow\n");
		return;
	}
	node = list_first_entry(&dev->mq_free, struct mtk_vdec_vcp_mq_node, list);
	list_move_tail(&node->list, &dev->mq_head);
	memset(&node->obj, 0, sizeof(node->obj));
	memcpy(&node->obj, data, len);
	atomic_inc(&dev->mq_cnt);
	spin_unlock_irqrestore(&dev->mq_lock, flags);

	wake_up(&dev->mq_wq);
}

static int mtk_vdec_vcp_ipi_thread(void *arg)
{
	struct mtk_vdec_vcp_dev *dev = arg;

	BUILD_BUG_ON(sizeof(struct mtk_vdec_ap_ipi_cmd) > MTK_VDEC_VCP_SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct mtk_vdec_ap_ipi_init) > MTK_VDEC_VCP_SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct mtk_vdec_ap_ipi_dec_start) > MTK_VDEC_VCP_SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct mtk_vdec_ap_ipi_set_param) > MTK_VDEC_VCP_SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct mtk_vdec_ap_ipi_query_cap) > MTK_VDEC_VCP_SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct mtk_vdec_vcu_ipi_ack) > MTK_VDEC_VCP_SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct mtk_vdec_vcu_ipi_init_ack) > MTK_VDEC_VCP_SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct mtk_vdec_vcu_ipi_query_cap_ack) > MTK_VDEC_VCP_SHARE_BUF_SIZE);
	BUILD_BUG_ON(sizeof(struct mtk_vdec_vcu_ipi_mem_op) > MTK_VDEC_VCP_SHARE_BUF_SIZE);

	while (!kthread_should_stop()) {
		struct mtk_vdec_vcp_mq_node *node = NULL;
		struct mtk_vdec_vcu_ipi_ack *msg;
		struct mtk_vdec_vcp_ctx *ctx = NULL, *tmp_ctx;
		struct mtk_vdec_vcp_inst *inst = NULL, *target_inst;
		unsigned long flags;
		int ret;

		wait_event_interruptible(dev->mq_wq,
					 atomic_read(&dev->mq_cnt) > 0 ||
					 kthread_should_stop());
		if (kthread_should_stop() && atomic_read(&dev->mq_cnt) == 0)
			break;

		spin_lock_irqsave(&dev->mq_lock, flags);
		if (!list_empty(&dev->mq_head)) {
			node = list_first_entry(&dev->mq_head,
						struct mtk_vdec_vcp_mq_node, list);
			list_del(&node->list);
			atomic_dec(&dev->mq_cnt);
		}
		spin_unlock_irqrestore(&dev->mq_lock, flags);
		if (!node)
			continue;

		msg = (struct mtk_vdec_vcu_ipi_ack *)node->obj.share_buf;

		/*
		 * VCP requests the VDEC shared memory region once on service
		 * startup before any decoder instance exists.
		 */
		if (msg->msg_id == VCU_IPIMSG_DEC_MEM_ALLOC) {
			struct mtk_vdec_vcu_ipi_mem_op *mem_msg =
				(struct mtk_vdec_vcu_ipi_mem_op *)node->obj.share_buf;

			if (mem_msg->mem.type == MEM_TYPE_FOR_SHM) {
				mtk_vdec_handle_mem_alloc(dev, NULL, mem_msg);
				mem_msg->msg_id = AP_IPIMSG_DEC_MEM_ALLOC_DONE;
				ret = mtk_vdec_send_ack(dev, mem_msg, sizeof(*mem_msg));
				if (ret)
					dev_err(dev->dev, "SHM MEM_ALLOC_DONE send fail: %d\n",
						ret);
				mtk_vdec_free_mq_node(dev, node);
				continue;
			}
		}

		target_inst = (struct mtk_vdec_vcp_inst *)(uintptr_t)msg->ap_inst_addr;
		if (!target_inst) {
			dev_warn(dev->dev, "IPI 0x%x with null ap_inst_addr\n",
				 msg->msg_id);
			mtk_vdec_free_mq_node(dev, node);
			continue;
		}

		mutex_lock(&dev->ctx_mutex);
		list_for_each_entry(tmp_ctx, &dev->ctx_list, list) {
			if (tmp_ctx->inst && tmp_ctx->inst == target_inst) {
				ctx = tmp_ctx;
				inst = tmp_ctx->inst;
				mutex_lock(&ctx->ipi_use_lock);
				break;
			}
		}
		mutex_unlock(&dev->ctx_mutex);

		if (!ctx || !inst) {
			dev_warn(dev->dev, "IPI 0x%x for unknown inst %p\n",
				 msg->msg_id, target_inst);
			mtk_vdec_free_mq_node(dev, node);
			continue;
		}

		if (inst->abort || inst->vcp_gen != mtk_vcp_get_generation(dev->vcp)) {
			mutex_unlock(&ctx->ipi_use_lock);
			mtk_vdec_free_mq_node(dev, node);
			continue;
		}

		/*
		 * Handle VCP->AP requests that carry non-zero values in
		 * msg->status (CHECK_CODEC_ID carries svp flag, WAITISR
		 * carries hw_id: 0 = CORE, 1 = LAT).
		 */
		if (msg->msg_id == VCU_IPIMSG_DEC_CHECK_CODEC_ID) {
			enum mtk_vdec_codec_id cid =
				mtk_vdec_fourcc_to_codec_id(ctx->q_data[MTK_VDEC_Q_SRC].fmt.fourcc);
			bool match = cid != MTK_VDEC_CODEC_UNKNOWN &&
				     msg->codec_id == cid &&
				     msg->status == 0;

			if (msg->codec_id >= 0 && msg->codec_id < 32)
				inst->checked_codecs |= BIT(msg->codec_id);
			if (match)
				inst->codec_matched = true;

			msg->status = match ? 0 : -1;
			msg->msg_id = AP_IPIMSG_DEC_CHECK_CODEC_ID_DONE;
			msg->ctx_id = ctx->id;
			mtk_vdec_send_ack(dev, msg, sizeof(*msg));
		} else if (msg->msg_id == VCU_IPIMSG_DEC_WAITISR) {
			int hw_id = msg->status;

			ret = mtk_vdec_vcp_wait_isr(ctx, hw_id);
			msg->msg_id = AP_IPIMSG_DEC_WAITISR_DONE;
			msg->ctx_id = ctx->id;
			msg->status = ret;
			mtk_vdec_send_ack(dev, msg, sizeof(*msg));
		} else if (msg->status == MTK_VDEC_IPI_OK) {
			if ((msg->msg_id & 0xf000U) == VCU_IPIMSG_VDEC_SEND_BASE)
				msg->ctx_id = ctx->id;

			switch (msg->msg_id) {
			case VCU_IPIMSG_DEC_DONE:
				inst->signaled_res = true;
				wake_up(&inst->wq_res);
				break;
			case VCU_IPIMSG_DEC_INIT_DONE:
				mtk_vdec_handle_init_ack(dev, inst,
							 (const void *)node->obj.share_buf);
				inst->signaled = true;
				wake_up(&inst->wq);
				break;
			case VCU_IPIMSG_DEC_QUERY_CAP_DONE:
				mtk_vdec_handle_query_cap_ack(dev, inst,
							      (const void *)node->obj.share_buf);
				inst->signaled = true;
				wake_up(&inst->wq);
				break;
			case VCU_IPIMSG_DEC_DEINIT_DONE:
			case VCU_IPIMSG_DEC_START_DONE:
			case VCU_IPIMSG_DEC_RESET_DONE:
			case VCU_IPIMSG_DEC_SET_PARAM_DONE:
			case VCU_IPIMSG_DEC_BACKUP_DONE:
			case VCU_IPIMSG_DEC_RESUME_DONE:
				inst->signaled = true;
				wake_up(&inst->wq);
				break;
			case VCU_IPIMSG_DEC_PUT_FRAME_BUFFER:
				mtk_vdec_vcp_put_fb(ctx, true, msg->no_need_put != 0);
				msg->msg_id = AP_IPIMSG_DEC_PUT_FRAME_BUFFER_DONE;
				mtk_vdec_send_ack(dev, msg, sizeof(*msg));
				break;
			case VCU_IPIMSG_DEC_MEM_ALLOC: {
				struct mtk_vdec_vcu_ipi_mem_op *mem_msg =
					(struct mtk_vdec_vcu_ipi_mem_op *)node->obj.share_buf;

				mtk_vdec_handle_mem_alloc(dev, inst, mem_msg);
				mem_msg->msg_id = AP_IPIMSG_DEC_MEM_ALLOC_DONE;
				mtk_vdec_send_ack(dev, mem_msg, sizeof(*mem_msg));
				break;
			}
			case VCU_IPIMSG_DEC_MEM_FREE: {
				struct mtk_vdec_vcu_ipi_mem_op *mem_msg =
					(struct mtk_vdec_vcu_ipi_mem_op *)node->obj.share_buf;

				mtk_vdec_handle_mem_free(dev, inst, mem_msg);
				mem_msg->msg_id = AP_IPIMSG_DEC_MEM_FREE_DONE;
				mtk_vdec_send_ack(dev, mem_msg, sizeof(*mem_msg));
				break;
			}
			case VCU_IPIMSG_DEC_LOCK_LAT:
				mtk_vdec_vcp_hw_lock(ctx, MTK_VDEC_HW_LAT);
				msg->msg_id = AP_IPIMSG_DEC_LOCK_LAT_DONE;
				mtk_vdec_send_ack(dev, msg, sizeof(*msg));
				break;
			case VCU_IPIMSG_DEC_UNLOCK_LAT:
				mtk_vdec_vcp_hw_unlock(ctx, MTK_VDEC_HW_LAT);
				msg->msg_id = AP_IPIMSG_DEC_UNLOCK_LAT_DONE;
				mtk_vdec_send_ack(dev, msg, sizeof(*msg));
				break;
			case VCU_IPIMSG_DEC_LOCK_CORE:
				if (msg->payload) {
					mtk_vdec_vcp_pw_on(dev);
					dev->ao_pw_cnt++;
				} else {
					mtk_vdec_vcp_hw_lock(ctx, MTK_VDEC_HW_CORE);
				}
				msg->msg_id = AP_IPIMSG_DEC_LOCK_CORE_DONE;
				mtk_vdec_send_ack(dev, msg, sizeof(*msg));
				break;
			case VCU_IPIMSG_DEC_UNLOCK_CORE:
				if (msg->payload) {
					if (dev->ao_pw_cnt) {
						dev->ao_pw_cnt--;
						mtk_vdec_vcp_pw_off(dev);
					}
				} else {
					mtk_vdec_vcp_hw_unlock(ctx, MTK_VDEC_HW_CORE);
				}
				msg->msg_id = AP_IPIMSG_DEC_UNLOCK_CORE_DONE;
				mtk_vdec_send_ack(dev, msg, sizeof(*msg));
				break;
			default:
				dev_warn(dev->dev, "[%u] unhandled VCP IPI 0x%x\n",
					 ctx->id, msg->msg_id);
				break;
			}
		} else {
			switch (msg->msg_id) {
			case VCU_IPIMSG_DEC_DONE:
				inst->signaled_res = true;
				wake_up(&inst->wq_res);
				break;
			case VCU_IPIMSG_DEC_INIT_DONE:
			case VCU_IPIMSG_DEC_START_DONE:
			case VCU_IPIMSG_DEC_DEINIT_DONE:
			case VCU_IPIMSG_DEC_RESET_DONE:
			case VCU_IPIMSG_DEC_SET_PARAM_DONE:
			case VCU_IPIMSG_DEC_QUERY_CAP_DONE:
			case VCU_IPIMSG_DEC_BACKUP_DONE:
			case VCU_IPIMSG_DEC_RESUME_DONE:
				inst->failure = mtk_vdec_ipi_status_to_errno(msg->status);
				inst->signaled = true;
				wake_up(&inst->wq);
				break;
			default:
				dev_warn(dev->dev, "[%u] VCP IPI 0x%x err status=%d\n",
					 ctx->id, msg->msg_id, msg->status);
				break;
			}
		}

		mutex_unlock(&ctx->ipi_use_lock);
		mtk_vdec_free_mq_node(dev, node);
	}

	return 0;
}

int mtk_vdec_vcp_if_probe(struct mtk_vdec_vcp_dev *dev)
{
	struct mtk_vdec_vcp_mq_node *node;
	int i, ret;

	spin_lock_init(&dev->mq_lock);
	INIT_LIST_HEAD(&dev->mq_head);
	INIT_LIST_HEAD(&dev->mq_free);
	init_waitqueue_head(&dev->mq_wq);
	atomic_set(&dev->mq_cnt, 0);

	for (i = 0; i < MTK_VDEC_VCP_MQ_DEPTH; i++) {
		node = kzalloc_obj(*node);
		if (!node) {
			ret = -ENOMEM;
			goto err_free_mq;
		}
		list_add(&node->list, &dev->mq_free);
	}

	dev->ipi_thread = kthread_run(mtk_vdec_vcp_ipi_thread, dev,
				      "mtk_vdec_vcp_ipi");
	if (IS_ERR(dev->ipi_thread)) {
		ret = PTR_ERR(dev->ipi_thread);
		dev->ipi_thread = NULL;
		goto err_free_mq;
	}

	ret = mtk_vcp_register_vdec_rx(dev->vcp, mtk_vdec_vcp_rx_cb, dev);
	if (ret) {
		kthread_stop(dev->ipi_thread);
		dev->ipi_thread = NULL;
		goto err_free_mq;
	}
	mtk_vcp_register_wdt_cb(dev->vcp, mtk_vdec_vcp_wdt_cb, dev);

	return 0;

err_free_mq:
	while (!list_empty(&dev->mq_free)) {
		node = list_first_entry(&dev->mq_free,
					struct mtk_vdec_vcp_mq_node, list);
		list_del(&node->list);
		kfree(node);
	}
	return ret;
}

void mtk_vdec_vcp_if_remove(struct mtk_vdec_vcp_dev *dev)
{
	struct mtk_vdec_vcp_mq_node *node, *tmp;

	mtk_vcp_unregister_wdt_cb(dev->vcp);
	mtk_vcp_unregister_vdec_rx(dev->vcp);

	if (dev->ipi_thread) {
		kthread_stop(dev->ipi_thread);
		dev->ipi_thread = NULL;
	}

	list_for_each_entry_safe(node, tmp, &dev->mq_head, list) {
		list_del(&node->list);
		kfree(node);
	}
	list_for_each_entry_safe(node, tmp, &dev->mq_free, list) {
		list_del(&node->list);
		kfree(node);
	}

	while (dev->ao_pw_cnt) {
		dev->ao_pw_cnt--;
		mtk_vdec_vcp_pw_off(dev);
	}
}

static unsigned int mtk_vdec_cap_fmt_rank(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_MM21:
		return 0;
	case V4L2_PIX_FMT_NV12M:
		return 1;
	case V4L2_PIX_FMT_NV12:
		return 2;
	case V4L2_PIX_FMT_NV21M:
		return 3;
	case V4L2_PIX_FMT_NV21:
		return 4;
	case V4L2_PIX_FMT_YUV420M:
		return 5;
	case V4L2_PIX_FMT_YUV420:
		return 6;
	case V4L2_PIX_FMT_YVU420M:
		return 7;
	case V4L2_PIX_FMT_YVU420:
		return 8;
	case V4L2_PIX_FMT_MT21C:
		return 9;
	case V4L2_PIX_FMT_MT2110T:
		return 10;
	case V4L2_PIX_FMT_MT2110R:
		return 11;
	case V4L2_PIX_FMT_P010:
		return 12;
	default:
		return 100;
	}
}

/*
 * Stable-sort capture formats so 2-plane uncompressed MM21 and standard
 * mainline V4L2 formats are enumerated before MediaTek vendor fourccs.
 */
static void mtk_vdec_sort_cap_fmts(struct mtk_vdec_vcp_dev *dev)
{
	unsigned int i;

	for (i = 0; i < dev->num_fmts; i++) {
		struct mtk_vdec_video_fmt cur;
		unsigned int cur_rank, pos;

		if (dev->fmts[i].type != MTK_VDEC_FMT_FRAME)
			continue;

		cur = dev->fmts[i];
		cur_rank = mtk_vdec_cap_fmt_rank(cur.fourcc);
		pos = i;
		while (pos > 0) {
			unsigned int prev = pos;

			while (prev > 0 &&
			       dev->fmts[prev - 1].type != MTK_VDEC_FMT_FRAME)
				prev--;
			if (prev == 0)
				break;
			prev--;
			if (mtk_vdec_cap_fmt_rank(dev->fmts[prev].fourcc) <= cur_rank)
				break;
			dev->fmts[pos] = dev->fmts[prev];
			pos = prev;
		}
		dev->fmts[pos] = cur;
	}
}

int mtk_vdec_vcp_query_cap(struct mtk_vdec_vcp_ctx *ctx)
{
	struct mtk_vdec_vcp_dev *dev = ctx->dev;
	struct mtk_vdec_vcp_inst *tmp_inst;
	struct mtk_vdec_video_fmt *raw_fmts = NULL;
	struct mtk_vdec_framesizes *raw_fs = NULL;
	struct mtk_vdec_ap_ipi_query_cap msg;
	unsigned int i, nf = 0, nfs = 0;
	int ret;

	mutex_lock(&dev->cap_lock);
	if (dev->cap_queried) {
		mutex_unlock(&dev->cap_lock);
		return 0;
	}

	tmp_inst = kzalloc_obj(*tmp_inst);
	raw_fmts = kcalloc(MTK_VDEC_VCP_MAX_CODECS, sizeof(*raw_fmts), GFP_KERNEL);
	raw_fs = kcalloc(MTK_VDEC_VCP_MAX_CODECS, sizeof(*raw_fs), GFP_KERNEL);
	if (!tmp_inst || !raw_fmts || !raw_fs) {
		ret = -ENOMEM;
		goto out_free;
	}

	tmp_inst->ctx = ctx;
	tmp_inst->vcp_gen = mtk_vcp_get_generation(dev->vcp);
	init_waitqueue_head(&tmp_inst->wq);
	init_waitqueue_head(&tmp_inst->wq_res);
	mutex_init(&tmp_inst->mem_lock);
	INIT_LIST_HEAD(&tmp_inst->mem_list);

	mutex_lock(&dev->ctx_mutex);
	ctx->inst = tmp_inst;
	list_add_tail(&ctx->list, &dev->ctx_list);
	mutex_unlock(&dev->ctx_mutex);

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_DEC_QUERY_CAP;
	msg.ctx_id = ctx->id;
	msg.ap_inst_addr = (u64)(uintptr_t)tmp_inst;
	msg.ap_data_addr = (u64)(uintptr_t)raw_fmts;
	msg.id = GET_PARAM_VDEC_CAP_SUPPORTED_FORMATS;
	ret = mtk_vdec_vcp_ipi_send(tmp_inst, &msg, sizeof(msg), false);

	if (!ret) {
		memset(&msg, 0, sizeof(msg));
		msg.msg_id = AP_IPIMSG_DEC_QUERY_CAP;
		msg.ctx_id = ctx->id;
		msg.ap_inst_addr = (u64)(uintptr_t)tmp_inst;
		msg.ap_data_addr = (u64)(uintptr_t)raw_fs;
		msg.id = GET_PARAM_VDEC_CAP_FRAME_SIZES;
		ret = mtk_vdec_vcp_ipi_send(tmp_inst, &msg, sizeof(msg), false);
	}

	mutex_lock(&dev->ctx_mutex);
	list_del_init(&ctx->list);
	ctx->inst = NULL;
	mutex_unlock(&dev->ctx_mutex);

	/* Ensure ipi_thread has finished using tmp_inst. */
	mutex_lock(&ctx->ipi_use_lock);
	mutex_unlock(&ctx->ipi_use_lock);

	if (!ret) {
		for (i = 0; i < MTK_VDEC_VCP_MAX_CODECS && raw_fmts[i].fourcc; i++) {
			struct mtk_vdec_video_fmt f = raw_fmts[i];

			f.fourcc = mtk_vcp_to_v4l2_fourcc(f.fourcc);
			if (f.num_planes == 0)
				f.num_planes = 1;
			if (f.num_planes > MTK_VDEC_VCP_MAX_PLANES)
				continue;
			dev->fmts[nf++] = f;
		}
		for (i = 0; i < MTK_VDEC_VCP_MAX_CODECS && raw_fs[i].fourcc; i++) {
			struct mtk_vdec_framesizes fs = raw_fs[i];

			fs.fourcc = mtk_vcp_to_v4l2_fourcc(fs.fourcc);
			dev->framesizes[nfs++] = fs;
		}
		if (nf > 0) {
			dev->num_fmts = nf;
			mtk_vdec_sort_cap_fmts(dev);
			dev->num_framesizes = nfs;
			dev->cap_queried = true;
			dev_info(dev->dev,
				 "VCP queried %u formats and %u framesize entries\n",
				 nf, nfs);
		}
	}

	mtk_vdec_free_all_mem(tmp_inst);
	mutex_destroy(&tmp_inst->mem_lock);

out_free:
	kfree(raw_fs);
	kfree(raw_fmts);
	kfree(tmp_inst);
	mutex_unlock(&dev->cap_lock);
	return ret;
}

int mtk_vdec_vcp_if_init(struct mtk_vdec_vcp_ctx *ctx)
{
	struct mtk_vdec_vcp_dev *dev = ctx->dev;
	struct mtk_vdec_vcp_inst *inst;
	struct mtk_vdec_ap_ipi_init msg;
	int ret;

	inst = kzalloc_obj(*inst);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;
	inst->vcp_gen = mtk_vcp_get_generation(dev->vcp);
	init_waitqueue_head(&inst->wq);
	init_waitqueue_head(&inst->wq_res);
	mutex_init(&inst->mem_lock);
	INIT_LIST_HEAD(&inst->mem_list);

	mutex_lock(&dev->ctx_mutex);
	ctx->inst = inst;
	list_add_tail(&ctx->list, &dev->ctx_list);
	mutex_unlock(&dev->ctx_mutex);

	mtk_vdec_sync_vcp_strings(dev);

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_DEC_INIT;
	msg.ctx_id = ctx->id;
	msg.ap_inst_addr = (u64)(uintptr_t)inst;

	ret = mtk_vdec_vcp_ipi_send(inst, &msg, sizeof(msg), false);
	if (ret || !inst->vsi) {
		u32 fourcc = ctx->q_data[MTK_VDEC_Q_SRC].fmt.fourcc;

		dev_err(dev->dev,
			"[%u] AP_IPIMSG_DEC_INIT failed for %p4cc (cid=%u matched=%u probed=0x%x): %d\n",
			ctx->id, &fourcc, mtk_vdec_fourcc_to_codec_id(fourcc),
			inst->codec_matched, inst->checked_codecs, ret);
		mutex_lock(&dev->ctx_mutex);
		list_del_init(&ctx->list);
		ctx->inst = NULL;
		mutex_unlock(&dev->ctx_mutex);
		mutex_lock(&ctx->ipi_use_lock);
		mutex_unlock(&ctx->ipi_use_lock);
		mtk_vdec_free_all_mem(inst);
		mutex_destroy(&inst->mem_lock);
		kfree(inst);
		return ret ? ret : -EIO;
	}

	ctx->input_driven = inst->vsi->input_driven;
	ctx->output_async = inst->vsi->output_async != 0;
	inst->vsi->ipi_blocked = 0;
	inst->vsi->dec.fb_num_planes = ctx->q_data[MTK_VDEC_Q_DST].fmt.num_planes;

	dev_dbg(dev->dev, "[%u] VDEC inst init ok (input_driven=%u output_async=%d)\n",
		ctx->id, ctx->input_driven, ctx->output_async);
	return 0;
}

void mtk_vdec_vcp_if_deinit(struct mtk_vdec_vcp_ctx *ctx)
{
	struct mtk_vdec_vcp_dev *dev = ctx->dev;
	struct mtk_vdec_vcp_inst *inst = ctx->inst;
	struct mtk_vdec_ap_ipi_cmd msg;
	int i;

	if (!inst)
		return;

	if (!inst->abort && inst->vcu_inst_addr) {
		memset(&msg, 0, sizeof(msg));
		msg.msg_id = AP_IPIMSG_DEC_DEINIT;
		msg.ctx_id = ctx->id;
		msg.vcu_inst_addr = inst->vcu_inst_addr;
		mtk_vdec_vcp_ipi_send(inst, &msg, sizeof(msg), false);
	}

	mutex_lock(&dev->ctx_mutex);
	list_del_init(&ctx->list);
	ctx->inst = NULL;
	mutex_unlock(&dev->ctx_mutex);

	/* Wait for any in-flight ipi_thread callback on this ctx. */
	mutex_lock(&ctx->ipi_use_lock);
	for (i = 0; i < MTK_VDEC_HW_NUM; i++)
		mtk_vdec_vcp_hw_unlock(ctx, i);
	mutex_unlock(&ctx->ipi_use_lock);

	mtk_vdec_free_all_mem(inst);
	mutex_destroy(&inst->mem_lock);
	kfree(inst);
}

int mtk_vdec_vcp_if_reset(struct mtk_vdec_vcp_ctx *ctx,
			  enum mtk_vdec_reset_type type, u8 flush_type)
{
	struct mtk_vdec_vcp_inst *inst = ctx->inst;
	struct mtk_vdec_ap_ipi_cmd msg;
	int ret;

	if (!inst || !inst->vcu_inst_addr)
		return 0;

	if (inst->vsi)
		inst->vsi->flush_type = flush_type;

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_DEC_RESET;
	msg.ctx_id = ctx->id;
	msg.vcu_inst_addr = inst->vcu_inst_addr;
	msg.drain_type = type;

	ret = mtk_vdec_vcp_ipi_send(inst, &msg, sizeof(msg), false);
	if (!ret && inst->vsi) {
		ctx->input_driven = inst->vsi->input_driven;
		ctx->output_async = inst->vsi->output_async != 0;
	}
	return ret;
}

int mtk_vdec_vcp_if_set_param(struct mtk_vdec_vcp_ctx *ctx,
			      enum mtk_vdec_set_param_type type,
			      const void *in)
{
	struct mtk_vdec_vcp_inst *inst = ctx->inst;
	struct mtk_vdec_ap_ipi_set_param msg;

	if (!inst || !inst->vsi)
		return -EINVAL;

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_DEC_SET_PARAM;
	msg.ctx_id = ctx->id;
	msg.vcu_inst_addr = inst->vcu_inst_addr;
	msg.id = type;

	switch (type) {
	case SET_PARAM_FB_NUM_PLANES:
		inst->vsi->dec.fb_num_planes = *(const u32 *)in;
		return 0;
	case SET_PARAM_FRAME_SIZE: {
		const u32 *sz = in;

		inst->vsi->dec_params.frame_size_width = sz[0];
		inst->vsi->dec_params.frame_size_height = sz[1];
		inst->vsi->dec_params.dec_param_change |= MTK_DEC_PARAM_FRAME_SIZE;
		return 0;
	}
	case SET_PARAM_DEC_PARAMS: {
		int ret;

		ret = mtk_vdec_vcp_ipi_send(inst, &msg, sizeof(msg), false);
		if (!ret)
			inst->vsi->dec_params.dec_param_change = 0;
		return ret;
	}
	case SET_PARAM_TOTAL_FRAME_BUFQ_COUNT:
		msg.data[0] = *(const u32 *)in;
		return mtk_vdec_vcp_ipi_send(inst, &msg, sizeof(msg), false);
	default:
		return -EINVAL;
	}
}

int mtk_vdec_vcp_if_send_fb(struct mtk_vdec_vcp_ctx *ctx,
			    struct mtk_vdec_vcp_fb *fb)
{
	struct mtk_vdec_vcp_inst *inst = ctx->inst;
	struct mtk_vdec_ap_ipi_set_param msg;
	struct mtk_vdec_ipi_fb ipi_fb;

	if (!inst || !inst->vcu_inst_addr)
		return -EINVAL;

	memset(&msg, 0, sizeof(msg));
	memset(&ipi_fb, 0, sizeof(ipi_fb));

	msg.msg_id = AP_IPIMSG_DEC_FRAME_BUFFER;
	msg.ctx_id = ctx->id;
	msg.vcu_inst_addr = inst->vcu_inst_addr;

	if (fb) {
		ipi_fb.vdec_fb_va = (u64)(uintptr_t)fb;
		ipi_fb.y_fb_dma = (u64)fb->planes[0].dma_addr;
		if (fb->num_planes > 1)
			ipi_fb.c_fb_dma = (u64)fb->planes[1].dma_addr;
		ipi_fb.dma_general_addr = (u64)-1LL;
		ipi_fb.reserved = fb->index;
	}

	BUILD_BUG_ON(sizeof(ipi_fb) > sizeof(msg.data));
	memcpy(msg.data, &ipi_fb, sizeof(ipi_fb));

	return mtk_vdec_vcp_ipi_send(inst, &msg, sizeof(msg), true);
}

static void mtk_vdec_put_fb_to_free(struct mtk_vdec_vcp_inst *inst,
				    struct mtk_vdec_vcp_fb *fb)
{
	struct mtk_vdec_ring_fb_list *list;

	if (!fb || !inst->vsi)
		return;

	list = &inst->vsi->list_free;
	if (list->count >= MTK_VDEC_VCP_MAX_FB_NUM)
		return;

	list->fb_list[list->write_idx].vdec_fb_va = (u64)(uintptr_t)fb;
	list->fb_list[list->write_idx].reserved = 0;
	list->write_idx = (list->write_idx + 1U) % MTK_VDEC_VCP_MAX_FB_NUM;
	list->count++;
}

int mtk_vdec_vcp_if_decode(struct mtk_vdec_vcp_ctx *ctx,
			   struct mtk_vdec_vcp_bs *bs,
			   struct mtk_vdec_vcp_fb *fb,
			   unsigned int *src_chg)
{
	struct mtk_vdec_vcp_inst *inst = ctx->inst;
	struct mtk_vdec_ap_ipi_dec_start msg;
	unsigned int i, num_planes;
	int ret;

	if (!inst || !inst->vsi)
		return -EINVAL;

	if (!bs) {
		u8 flush = MTK_VDEC_FLUSH_BITSTREAM | MTK_VDEC_FLUSH_FRAME;

		if (!fb)
			return mtk_vdec_vcp_if_reset(ctx, MTK_VDEC_FLUSH, flush);
		return mtk_vdec_vcp_if_reset(ctx,
					     fb->status ? MTK_VDEC_DRAIN_EOS :
					     MTK_VDEC_DRAIN, flush);
	}

	inst->vsi->dec.vdec_bs_va = (u64)(uintptr_t)bs;
	inst->vsi->dec.bs_dma = (u64)bs->dma_addr;
	inst->vsi->dec.timestamp = ctx->timestamp;

	num_planes = fb ? inst->vsi->dec.fb_num_planes : 0;
	if (num_planes > MTK_VDEC_VCP_MAX_PLANES)
		num_planes = MTK_VDEC_VCP_MAX_PLANES;
	for (i = 0; i < num_planes; i++)
		inst->vsi->dec.fb_dma[i] = (u64)fb->planes[i].dma_addr;

	if (inst->vsi->input_driven == MTK_VDEC_NON_INPUT_DRIVEN) {
		inst->vsi->dec.vdec_fb_va = 0;
		inst->vsi->dec.index = 0xff;
	}
	if (fb) {
		inst->vsi->dec.vdec_fb_va = (u64)(uintptr_t)fb;
		inst->vsi->dec.index = fb->index;
		inst->vsi->general_buf_fd = -1;
		inst->vsi->general_buf_size = 0;
	}

	memset(&msg, 0, sizeof(msg));
	msg.msg_id = AP_IPIMSG_DEC_START;
	msg.ctx_id = ctx->id;
	msg.vcu_inst_addr = inst->vcu_inst_addr;
	msg.data[0] = (u32)bs->size;
	msg.data[1] = (u32)bs->length;
	msg.data[2] = bs->flags;

	ret = mtk_vdec_vcp_ipi_send(inst, &msg, sizeof(msg), false);
	*src_chg = inst->vsi->dec.vdec_changed_info;

	if (ret != 0)
		*src_chg |= MTK_VDEC_HW_NOT_SUPPORT;

	if (ret < 0 ||
	    (*src_chg & (MTK_VDEC_HW_NOT_SUPPORT | MTK_VDEC_NEED_SEQ_HEADER))) {
		mtk_vdec_put_fb_to_free(inst, fb);
		return ret;
	}

	ctx->input_driven = inst->vsi->input_driven;
	ctx->output_async = inst->vsi->output_async != 0;
	return 0;
}

static bool mtk_vdec_valid_ptr(uintptr_t ptr, const uintptr_t *table)
{
	unsigned int i;

	if (!ptr)
		return false;
	for (i = 1; i <= VB2_MAX_FRAME; i++) {
		if (table[i] == ptr)
			return true;
	}
	return false;
}

static struct mtk_vdec_vcp_fb *mtk_vdec_pop_fb(struct mtk_vdec_vcp_ctx *ctx,
					       struct mtk_vdec_ring_fb_list *list,
					       bool is_disp)
{
	while (list->count > 0) {
		struct mtk_vdec_fb_entry *ent;
		struct mtk_vdec_vcp_fb *fb;
		u32 ridx;

		if (list->read_idx >= MTK_VDEC_VCP_MAX_FB_NUM)
			list->read_idx = 0;
		ridx = list->read_idx;
		ent = &list->fb_list[ridx];
		list->read_idx = (ridx + 1U) % MTK_VDEC_VCP_MAX_FB_NUM;
		list->count--;

		if (!mtk_vdec_valid_ptr((uintptr_t)ent->vdec_fb_va, ctx->fb_list))
			continue;

		fb = (struct mtk_vdec_vcp_fb *)(uintptr_t)ent->vdec_fb_va;
		fb->timestamp = ent->timestamp;
		fb->field = ent->field;
		fb->frame_type = ent->frame_type;
		if (is_disp) {
			fb->status |= MTK_FB_ST_DISPLAY;
			if (ent->reserved)
				fb->status |= MTK_FB_ST_NO_GENERATED;
		} else {
			fb->status |= MTK_FB_ST_FREE;
			if (ent->reserved)
				fb->status |= MTK_FB_ST_EOS;
		}
		return fb;
	}
	return NULL;
}

struct mtk_vdec_vcp_fb *mtk_vdec_vcp_pop_disp_fb(struct mtk_vdec_vcp_ctx *ctx)
{
	if (!ctx->inst || !ctx->inst->vsi)
		return NULL;
	return mtk_vdec_pop_fb(ctx, &ctx->inst->vsi->list_disp, true);
}

struct mtk_vdec_vcp_fb *mtk_vdec_vcp_pop_free_fb(struct mtk_vdec_vcp_ctx *ctx)
{
	if (!ctx->inst || !ctx->inst->vsi)
		return NULL;
	return mtk_vdec_pop_fb(ctx, &ctx->inst->vsi->list_free, false);
}

struct mtk_vdec_vcp_bs *mtk_vdec_vcp_pop_free_bs(struct mtk_vdec_vcp_ctx *ctx)
{
	struct mtk_vdec_ring_bs_list *list;

	if (!ctx->inst || !ctx->inst->vsi)
		return NULL;

	list = &ctx->inst->vsi->list_free_bs;
	while (list->count > 0) {
		uintptr_t va;
		u32 ridx;

		if (list->read_idx >= MTK_VDEC_VCP_MAX_BS_NUM)
			list->read_idx = 0;
		ridx = list->read_idx;
		va = (uintptr_t)list->vdec_bs_va_list[ridx];
		list->read_idx = (ridx + 1U) % MTK_VDEC_VCP_MAX_BS_NUM;
		list->count--;

		if (mtk_vdec_valid_ptr(va, ctx->bs_list))
			return (struct mtk_vdec_vcp_bs *)va;
	}
	return NULL;
}
