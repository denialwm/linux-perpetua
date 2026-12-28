/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6897 VCP stateful video decoder driver internals.
 */

#ifndef __MTK_VDEC_VCP_H__
#define __MTK_VDEC_VCP_H__

#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/kthread.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/semaphore.h>
#include <linux/soc/mediatek/mtk-vcp.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>

#include "mtk_vdec_vcp_abi.h"

#define MTK_VDEC_VCP_NAME		"mtk-vdec-vcp"
#define MTK_VDEC_VCP_MAX_LARBS		2
#define MTK_VDEC_VCP_MQ_DEPTH		64
#define MTK_VDEC_VCP_RACING_REGS	128
#define MTK_VDEC_VCP_MAX_PLANES		2

enum mtk_vdec_ctx_state {
	MTK_VDEC_STATE_FREE = 0,
	MTK_VDEC_STATE_INIT,
	MTK_VDEC_STATE_HEADER,
	MTK_VDEC_STATE_FLUSH,
	MTK_VDEC_STATE_ABORT,
};

enum mtk_vdec_q_idx {
	MTK_VDEC_Q_SRC = 0,
	MTK_VDEC_Q_DST = 1,
};

enum mtk_vdec_fb_st {
	MTK_FB_ST_INIT = 0,
	MTK_FB_ST_DISPLAY = BIT(0),
	MTK_FB_ST_FREE = BIT(1),
	MTK_FB_ST_EOS = BIT(2),
	MTK_FB_ST_NO_GENERATED = BIT(3),
};

struct mtk_vdec_vcp_dev;
struct mtk_vdec_vcp_ctx;

struct mtk_vdec_vcp_bs {
	dma_addr_t dma_addr;
	size_t size;
	size_t length;
	u32 flags;
	u32 index;
};

struct mtk_vdec_vcp_fb_plane {
	dma_addr_t dma_addr;
	size_t size;
};

struct mtk_vdec_vcp_fb {
	struct mtk_vdec_vcp_fb_plane planes[MTK_VDEC_VCP_MAX_PLANES];
	unsigned int num_planes;
	unsigned int index;
	unsigned int status;
	u64 timestamp;
	u16 field;
	u16 frame_type;
};

struct mtk_vdec_vcp_buf {
	struct v4l2_m2m_buffer m2m_buf;
	struct mtk_vdec_vcp_bs bs;
	struct mtk_vdec_vcp_fb fb;
	bool lastframe;
	bool used;
	bool ready_to_display;
	bool queued_in_vb2;
	bool queued_in_v4l2;
	bool in_rdy_q;
};

struct mtk_vdec_vcp_q_data {
	unsigned int visible_width;
	unsigned int visible_height;
	unsigned int coded_width;
	unsigned int coded_height;
	unsigned int bytesperline[MTK_VDEC_VCP_MAX_PLANES];
	unsigned int sizeimage[MTK_VDEC_VCP_MAX_PLANES];
	struct mtk_vdec_video_fmt fmt;
};

struct mtk_vdec_vcp_mem_node {
	struct list_head list;
	struct device *dma_dev;
	void *virt;
	dma_addr_t dma_addr;
	size_t alloc_len;
	struct mtk_vdec_mem_obj mem;
};

struct mtk_vdec_vcp_inst {
	struct mtk_vdec_vcp_ctx *ctx;
	struct mtk_vdec_vsi *vsi;
	u64 vcu_inst_addr;
	unsigned int vcp_gen;
	u32 checked_codecs;
	bool codec_matched;
	bool abort;

	wait_queue_head_t wq;
	bool signaled;
	int failure;

	wait_queue_head_t wq_res;
	bool signaled_res;

	struct mutex mem_lock;
	struct list_head mem_list;
};

struct mtk_vdec_vcp_mq_node {
	struct list_head list;
	struct mtk_vdec_share_obj obj;
};

struct mtk_vdec_vcp_dev {
	struct device *dev;
	struct platform_device *pdev;
	struct mtk_vcp *vcp;

	void __iomem *reg_base;
	void __iomem *reg_misc;
	void __iomem *reg_lat_misc;
	void __iomem *reg_soc_gcon;
	void __iomem *reg_racing_ctrl;

	int irq[MTK_VDEC_HW_NUM];
	struct clk *clk_sel;
	struct clk *clk_soc;
	struct clk *clk_lat;
	struct clk *clk_core;
	struct device *larbs[MTK_VDEC_VCP_MAX_LARBS];
	unsigned int num_larbs;

	struct v4l2_device v4l2_dev;
	struct video_device *vfd;
	struct v4l2_m2m_dev *m2m_dev;
	struct workqueue_struct *decode_wq;
	struct workqueue_struct *set_frame_wq;

	struct mutex dev_mutex;
	struct mutex ipi_mutex;
	struct mutex ipi_mutex_res;
	struct mutex ctx_mutex;
	struct list_head ctx_list;
	unsigned int next_ctx_id;

	/* Hardware locks, power/clock refcounts, and racing-ctrl backup */
	struct semaphore hw_sem[MTK_VDEC_HW_NUM];
	struct mtk_vdec_vcp_ctx *curr_ctx[MTK_VDEC_HW_NUM];
	spinlock_t curr_ctx_lock;
	struct mutex pw_lock;
	unsigned int pw_refcnt;
	unsigned int ao_pw_cnt;
	struct mutex racing_lock;
	unsigned int active_cnt;
	u32 racing_info[MTK_VDEC_VCP_RACING_REGS];

	/* VCP RX message queue + handler thread */
	spinlock_t mq_lock;
	struct list_head mq_head;
	struct list_head mq_free;
	wait_queue_head_t mq_wq;
	atomic_t mq_cnt;
	struct task_struct *ipi_thread;
	bool stopping;

	/* Cached capabilities from VCP QUERY_CAP */
	struct mutex cap_lock;
	bool cap_queried;
	struct mtk_vdec_video_fmt fmts[MTK_VDEC_VCP_MAX_CODECS];
	unsigned int num_fmts;
	struct mtk_vdec_framesizes framesizes[MTK_VDEC_VCP_MAX_CODECS];
	unsigned int num_framesizes;
};

struct mtk_vdec_vcp_ctx {
	struct mtk_vdec_vcp_dev *dev;
	struct list_head list;
	struct v4l2_fh fh;
	struct v4l2_ctrl_handler ctrl_hdl;
	struct v4l2_m2m_ctx *m2m_ctx;
	unsigned int id;

	enum mtk_vdec_ctx_state state;
	struct mutex state_lock;
	struct mutex ipi_use_lock;
	struct mutex buf_lock;
	struct mutex worker_lock;

	struct mtk_vdec_vcp_inst *inst;
	struct mtk_vdec_vcp_q_data q_data[2];
	struct mtk_vdec_pic_info picinfo;
	struct v4l2_rect crop;
	unsigned int dpb_size;
	u8 input_driven;
	bool output_async;
	bool is_flushing;
	bool need_more_output;
	bool res_chg_pending;
	atomic_t fb_seq;
	bool hw_locked[MTK_VDEC_HW_NUM];

	enum v4l2_colorspace colorspace;
	enum v4l2_ycbcr_encoding ycbcr_enc;
	enum v4l2_quantization quantization;
	enum v4l2_xfer_func xfer_func;

	u64 timestamp;
	uintptr_t bs_list[VB2_MAX_FRAME + 1];
	uintptr_t fb_list[VB2_MAX_FRAME + 1];
	struct mtk_vdec_vcp_buf *flush_buf;

	wait_queue_head_t irq_wq[MTK_VDEC_HW_NUM];
	bool irq_cond[MTK_VDEC_HW_NUM];

	struct work_struct decode_work;
	struct work_struct set_frame_work;
};

/* mtk_vdec_vcp_if.c */
int mtk_vdec_vcp_if_probe(struct mtk_vdec_vcp_dev *dev);
void mtk_vdec_vcp_if_remove(struct mtk_vdec_vcp_dev *dev);
irqreturn_t mtk_vdec_vcp_core_irq(int irq, void *priv);
irqreturn_t mtk_vdec_vcp_lat_irq(int irq, void *priv);
int mtk_vdec_vcp_query_cap(struct mtk_vdec_vcp_ctx *ctx);
int mtk_vdec_vcp_if_init(struct mtk_vdec_vcp_ctx *ctx);
void mtk_vdec_vcp_if_deinit(struct mtk_vdec_vcp_ctx *ctx);
int mtk_vdec_vcp_if_decode(struct mtk_vdec_vcp_ctx *ctx,
			   struct mtk_vdec_vcp_bs *bs,
			   struct mtk_vdec_vcp_fb *fb,
			   unsigned int *src_chg);
int mtk_vdec_vcp_if_reset(struct mtk_vdec_vcp_ctx *ctx,
			  enum mtk_vdec_reset_type type, u8 flush_type);
int mtk_vdec_vcp_if_set_param(struct mtk_vdec_vcp_ctx *ctx,
			      enum mtk_vdec_set_param_type type,
			      const void *in);
int mtk_vdec_vcp_if_send_fb(struct mtk_vdec_vcp_ctx *ctx,
			    struct mtk_vdec_vcp_fb *fb);
struct mtk_vdec_vcp_fb *mtk_vdec_vcp_pop_disp_fb(struct mtk_vdec_vcp_ctx *ctx);
struct mtk_vdec_vcp_fb *mtk_vdec_vcp_pop_free_fb(struct mtk_vdec_vcp_ctx *ctx);
struct mtk_vdec_vcp_bs *mtk_vdec_vcp_pop_free_bs(struct mtk_vdec_vcp_ctx *ctx);

/* mtk_vdec_vcp.c */
extern const struct v4l2_ioctl_ops mtk_vdec_vcp_ioctl_ops;
extern const struct v4l2_m2m_ops mtk_vdec_vcp_m2m_ops;
void mtk_vdec_vcp_init_default_caps(struct mtk_vdec_vcp_dev *dev);
void mtk_vdec_vcp_set_default_fmts(struct mtk_vdec_vcp_ctx *ctx);
int mtk_vdec_vcp_ctx_init(struct mtk_vdec_vcp_ctx *ctx);
void mtk_vdec_vcp_ctx_release(struct mtk_vdec_vcp_ctx *ctx);
int mtk_vdec_vcp_queue_init(void *priv, struct vb2_queue *src_vq,
			    struct vb2_queue *dst_vq);
void mtk_vdec_vcp_put_fb(struct mtk_vdec_vcp_ctx *ctx, bool from_callback,
			 bool no_need_put);

#endif /* __MTK_VDEC_VCP_H__ */
