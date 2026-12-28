// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6897 VCP V4L2 stateful video decoder (M2M / VB2 / ioctl layer).
 */

#include <linux/slab.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "mtk_vdec_vcp.h"

#define MTK_VDEC_MIN_W		64U
#define MTK_VDEC_MIN_H		64U
#define MTK_VDEC_MAX_W		4096U
#define MTK_VDEC_MAX_H		2176U
#define MTK_VDEC_DFT_W		1920U
#define MTK_VDEC_DFT_H		1080U
#define MTK_VDEC_DFT_BS_SZ	SZ_2M
#define MTK_VDEC_MIN_DPB	4U

/* Fallback capabilities used before VCP QUERY_CAP completes. */
static const struct mtk_vdec_video_fmt mtk_vdec_default_fmts[] = {
	{ .fourcc = V4L2_PIX_FMT_H264,  .type = MTK_VDEC_FMT_DEC,   .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_HEVC,  .type = MTK_VDEC_FMT_DEC,   .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_VP8,   .type = MTK_VDEC_FMT_DEC,   .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_VP9,   .type = MTK_VDEC_FMT_DEC,   .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_AV1,   .type = MTK_VDEC_FMT_DEC,   .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_MPEG4, .type = MTK_VDEC_FMT_DEC,   .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_MPEG2, .type = MTK_VDEC_FMT_DEC,   .num_planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_MM21,  .type = MTK_VDEC_FMT_FRAME, .num_planes = 2 },
	{ .fourcc = V4L2_PIX_FMT_NV12M, .type = MTK_VDEC_FMT_FRAME, .num_planes = 2 },
	{ .fourcc = V4L2_PIX_FMT_NV12,  .type = MTK_VDEC_FMT_FRAME, .num_planes = 1 },
};

static inline struct mtk_vdec_vcp_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct mtk_vdec_vcp_ctx, fh);
}

static inline struct mtk_vdec_vcp_buf *vb_to_mtk_buf(struct vb2_v4l2_buffer *vb)
{
	return container_of(vb, struct mtk_vdec_vcp_buf, m2m_buf.vb);
}

void mtk_vdec_vcp_init_default_caps(struct mtk_vdec_vcp_dev *dev)
{
	unsigned int i, nfs = 0;

	dev->num_fmts = ARRAY_SIZE(mtk_vdec_default_fmts);
	memcpy(dev->fmts, mtk_vdec_default_fmts, sizeof(mtk_vdec_default_fmts));

	for (i = 0; i < dev->num_fmts; i++) {
		if (dev->fmts[i].type != MTK_VDEC_FMT_DEC)
			continue;
		dev->framesizes[nfs++] = (struct mtk_vdec_framesizes) {
			.fourcc = dev->fmts[i].fourcc,
			.stepwise = {
				.min_width = MTK_VDEC_MIN_W,
				.max_width = MTK_VDEC_MAX_W,
				.step_width = 16,
				.min_height = MTK_VDEC_MIN_H,
				.max_height = MTK_VDEC_MAX_H,
				.step_height = 16,
			},
		};
	}
	dev->num_framesizes = nfs;
}

static const struct mtk_vdec_video_fmt *
mtk_vdec_find_fmt(struct mtk_vdec_vcp_dev *dev, u32 fourcc,
		  enum mtk_vdec_fmt_type type)
{
	unsigned int i;

	for (i = 0; i < dev->num_fmts; i++) {
		if (dev->fmts[i].type == type && dev->fmts[i].fourcc == fourcc)
			return &dev->fmts[i];
	}
	return NULL;
}

static const struct mtk_vdec_video_fmt *
mtk_vdec_first_fmt(struct mtk_vdec_vcp_dev *dev, enum mtk_vdec_fmt_type type)
{
	unsigned int i;

	for (i = 0; i < dev->num_fmts; i++) {
		if (dev->fmts[i].type == type)
			return &dev->fmts[i];
	}
	return &mtk_vdec_default_fmts[0];
}

static struct mtk_vdec_vcp_q_data *
mtk_vdec_get_q_data(struct mtk_vdec_vcp_ctx *ctx, enum v4l2_buf_type type)
{
	if (V4L2_TYPE_IS_OUTPUT(type))
		return &ctx->q_data[MTK_VDEC_Q_SRC];
	return &ctx->q_data[MTK_VDEC_Q_DST];
}

static void mtk_vdec_queue_res_chg_event(struct mtk_vdec_vcp_ctx *ctx)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	};

	v4l2_event_queue_fh(&ctx->fh, &ev);
}

static void mtk_vdec_queue_eos_event(struct mtk_vdec_vcp_ctx *ctx)
{
	static const struct v4l2_event ev = {
		.type = V4L2_EVENT_EOS,
	};

	v4l2_event_queue_fh(&ctx->fh, &ev);
}

static void mtk_vdec_clean_free_bs(struct mtk_vdec_vcp_ctx *ctx,
				   struct mtk_vdec_vcp_bs *skip_bs)
{
	struct mtk_vdec_vcp_bs *bs;

	while ((bs = mtk_vdec_vcp_pop_free_bs(ctx)) != NULL) {
		struct mtk_vdec_vcp_buf *buf;

		if (bs == skip_bs)
			continue;

		buf = container_of(bs, struct mtk_vdec_vcp_buf, bs);
		if (buf != ctx->flush_buf &&
		    buf->m2m_buf.vb.vb2_buf.state == VB2_BUF_STATE_ACTIVE)
			v4l2_m2m_buf_done(&buf->m2m_buf.vb, VB2_BUF_STATE_DONE);
	}
}

static void mtk_vdec_prepare_fb(struct mtk_vdec_vcp_ctx *ctx,
				struct mtk_vdec_vcp_buf *dst_buf)
{
	struct vb2_buffer *vb = &dst_buf->m2m_buf.vb.vb2_buf;
	struct mtk_vdec_vcp_fb *pfb = &dst_buf->fb;
	unsigned int i;

	pfb->num_planes = min_t(unsigned int, vb->num_planes,
				MTK_VDEC_VCP_MAX_PLANES);
	pfb->index = vb->index;
	pfb->status = MTK_FB_ST_INIT;

	for (i = 0; i < pfb->num_planes; i++) {
		unsigned int sz = (pfb->num_planes == 1) ?
				  (ctx->picinfo.fb_sz[0] + ctx->picinfo.fb_sz[1]) :
				  ctx->picinfo.fb_sz[i];

		pfb->planes[i].dma_addr = vb2_dma_contig_plane_dma_addr(vb, i);
		pfb->planes[i].size = sz ? sz : vb->planes[i].length;
	}

	dst_buf->used = true;
	dst_buf->ready_to_display = false;
	ctx->fb_list[pfb->index + 1] = (uintptr_t)pfb;
}

static void mtk_vdec_mark_fb_avail(struct mtk_vdec_vcp_ctx *ctx)
{
	atomic_inc(&ctx->fb_seq);
	WRITE_ONCE(ctx->need_more_output, false);
}

static bool mtk_vdec_dst_bufs_fit(struct mtk_vdec_vcp_ctx *ctx,
				  struct vb2_queue *dst_vq)
{
	struct mtk_vdec_vcp_q_data *dst_q = &ctx->q_data[MTK_VDEC_Q_DST];
	unsigned int i, p, nbufs = vb2_get_num_buffers(dst_vq);

	if (!nbufs)
		return false;

	for (i = 0; i < dst_vq->max_num_buffers; i++) {
		struct vb2_buffer *b = vb2_get_buffer(dst_vq, i);

		if (!b)
			continue;
		if (b->num_planes != dst_q->fmt.num_planes)
			return false;
		for (p = 0; p < dst_q->fmt.num_planes; p++) {
			if (vb2_plane_size(b, p) < dst_q->sizeimage[p])
				return false;
		}
	}
	return true;
}

static void mtk_vdec_set_frame_work(struct work_struct *work)
{
	struct mtk_vdec_vcp_ctx *ctx =
		container_of(work, struct mtk_vdec_vcp_ctx, set_frame_work);
	struct vb2_v4l2_buffer *dst_vb;
	bool sent = false;

	if (ctx->input_driven != MTK_VDEC_INPUT_DRIVEN_PUT_FRM ||
	    READ_ONCE(ctx->is_flushing) || ctx->res_chg_pending ||
	    READ_ONCE(ctx->state) != MTK_VDEC_STATE_HEADER)
		return;

	while (!READ_ONCE(ctx->is_flushing) && !ctx->res_chg_pending &&
	       READ_ONCE(ctx->state) == MTK_VDEC_STATE_HEADER) {
		struct mtk_vdec_vcp_buf *dst_buf;

		mutex_lock(&ctx->buf_lock);
		dst_vb = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);
		if (!dst_vb) {
			mutex_unlock(&ctx->buf_lock);
			break;
		}
		dst_buf = vb_to_mtk_buf(dst_vb);
		dst_buf->in_rdy_q = false;
		mtk_vdec_prepare_fb(ctx, dst_buf);
		mutex_unlock(&ctx->buf_lock);

		if (mtk_vdec_vcp_if_send_fb(ctx, &dst_buf->fb) < 0)
			break;
		mtk_vdec_mark_fb_avail(ctx);
		sent = true;
	}

	if (sent && !READ_ONCE(ctx->is_flushing) && !ctx->res_chg_pending &&
	    READ_ONCE(ctx->state) == MTK_VDEC_STATE_HEADER)
		v4l2_m2m_try_schedule(ctx->m2m_ctx);
}

static void mtk_vdec_trigger_set_frame(struct mtk_vdec_vcp_ctx *ctx)
{
	struct vb2_queue *dst_vq =
		v4l2_m2m_get_vq(ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	if (ctx->input_driven == MTK_VDEC_INPUT_DRIVEN_PUT_FRM &&
	    !READ_ONCE(ctx->is_flushing) && !ctx->res_chg_pending &&
	    READ_ONCE(ctx->state) == MTK_VDEC_STATE_HEADER &&
	    vb2_start_streaming_called(dst_vq))
		queue_work(ctx->dev->set_frame_wq, &ctx->set_frame_work);
}

static void mtk_vdec_drain_disp_fbs(struct mtk_vdec_vcp_ctx *ctx)
{
	struct mtk_vdec_vcp_fb *pfb;

	mutex_lock(&ctx->buf_lock);
	while ((pfb = mtk_vdec_vcp_pop_disp_fb(ctx)) != NULL) {
		struct mtk_vdec_vcp_buf *dst_buf =
			container_of(pfb, struct mtk_vdec_vcp_buf, fb);
		struct vb2_v4l2_buffer *vb = &dst_buf->m2m_buf.vb;
		bool no_output = !!(pfb->status & MTK_FB_ST_NO_GENERATED);
		unsigned int i;

		pfb->status &= ~MTK_FB_ST_NO_GENERATED;
		if (!dst_buf->used)
			continue;

		for (i = 0; i < vb->vb2_buf.num_planes; i++) {
			unsigned int pic_sz = (vb->vb2_buf.num_planes == 1) ?
					      (ctx->picinfo.fb_sz[0] +
					       ctx->picinfo.fb_sz[1]) :
					      ctx->picinfo.fb_sz[i];
			unsigned int sz = pic_sz ? pic_sz :
					  ctx->q_data[MTK_VDEC_Q_DST].sizeimage[i];

			vb2_set_plane_payload(&vb->vb2_buf, i, no_output ? 0 : sz);
		}

		dst_buf->ready_to_display = true;
		vb->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			       V4L2_BUF_FLAG_BFRAME);
		if (pfb->frame_type == MTK_VDEC_FRAME_I)
			vb->flags |= V4L2_BUF_FLAG_KEYFRAME;
		else if (pfb->frame_type == MTK_VDEC_FRAME_P)
			vb->flags |= V4L2_BUF_FLAG_PFRAME;
		else if (pfb->frame_type == MTK_VDEC_FRAME_B)
			vb->flags |= V4L2_BUF_FLAG_BFRAME;

		vb->vb2_buf.timestamp = pfb->timestamp;
		vb->field = pfb->field ? pfb->field : V4L2_FIELD_NONE;

		if (vb->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
			v4l2_m2m_buf_done(vb, VB2_BUF_STATE_DONE);
	}
	mutex_unlock(&ctx->buf_lock);
}

static bool mtk_vdec_drain_free_fbs(struct mtk_vdec_vcp_ctx *ctx)
{
	struct mtk_vdec_vcp_fb *pfb;
	bool saw_eos = false;
	bool requeued = false;

	mutex_lock(&ctx->buf_lock);
	while ((pfb = mtk_vdec_vcp_pop_free_fb(ctx)) != NULL) {
		struct mtk_vdec_vcp_buf *dst_buf =
			container_of(pfb, struct mtk_vdec_vcp_buf, fb);
		struct vb2_v4l2_buffer *vb = &dst_buf->m2m_buf.vb;
		unsigned int i;

		if (pfb->status & MTK_FB_ST_EOS)
			saw_eos = true;

		if (ctx->input_driven == MTK_VDEC_INPUT_DRIVEN_PUT_FRM &&
		    !READ_ONCE(ctx->is_flushing) && !dst_buf->ready_to_display &&
		    !(pfb->status & MTK_FB_ST_EOS)) {
			pfb->status &= ~MTK_FB_ST_FREE;
			continue;
		}

		if (!dst_buf->used)
			continue;
		dst_buf->used = false;

		if (dst_buf->queued_in_vb2 && dst_buf->queued_in_v4l2) {
			if (pfb->status & MTK_FB_ST_EOS) {
				pfb->status &= ~MTK_FB_ST_EOS;
				vb->flags |= V4L2_BUF_FLAG_LAST;
				vb->vb2_buf.timestamp = 0;
				for (i = 0; i < vb->vb2_buf.num_planes; i++)
					vb2_set_plane_payload(&vb->vb2_buf, i, 0);
				if (vb->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
					v4l2_m2m_buf_done(vb, VB2_BUF_STATE_DONE);
			} else if (!dst_buf->in_rdy_q &&
				   pfb->status == MTK_FB_ST_FREE &&
				   vb->vb2_buf.state == VB2_BUF_STATE_ACTIVE) {
				dst_buf->in_rdy_q = true;
				v4l2_m2m_buf_queue(ctx->m2m_ctx, vb);
				requeued = true;
			}
		} else if (!dst_buf->queued_in_vb2 && dst_buf->queued_in_v4l2 &&
			   !dst_buf->in_rdy_q &&
			   vb->vb2_buf.state == VB2_BUF_STATE_ACTIVE) {
			dst_buf->queued_in_vb2 = true;
			dst_buf->in_rdy_q = true;
			v4l2_m2m_buf_queue(ctx->m2m_ctx, vb);
			requeued = true;
		}
	}
	mutex_unlock(&ctx->buf_lock);

	if (requeued) {
		mtk_vdec_mark_fb_avail(ctx);
		mtk_vdec_trigger_set_frame(ctx);
	}
	return saw_eos;
}

static void mtk_vdec_return_eos_capture_buf(struct mtk_vdec_vcp_ctx *ctx)
{
	struct vb2_v4l2_buffer *dst_vb;
	unsigned int i;

	mutex_lock(&ctx->buf_lock);
	dst_vb = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);
	if (dst_vb) {
		vb_to_mtk_buf(dst_vb)->in_rdy_q = false;
		dst_vb->flags |= V4L2_BUF_FLAG_LAST;
		for (i = 0; i < dst_vb->vb2_buf.num_planes; i++)
			vb2_set_plane_payload(&dst_vb->vb2_buf, i, 0);
		v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_DONE);
	}
	mutex_unlock(&ctx->buf_lock);
	mtk_vdec_queue_eos_event(ctx);
}

void mtk_vdec_vcp_put_fb(struct mtk_vdec_vcp_ctx *ctx, bool from_callback,
			 bool no_need_put)
{
	bool saw_eos;

	if (ctx->state < MTK_VDEC_STATE_HEADER || ctx->state == MTK_VDEC_STATE_ABORT)
		return;

	if (!no_need_put) {
		mtk_vdec_drain_disp_fbs(ctx);
		saw_eos = mtk_vdec_drain_free_fbs(ctx);
		if (from_callback && saw_eos)
			mtk_vdec_queue_eos_event(ctx);
	}

	if (no_need_put || ctx->input_driven != MTK_VDEC_NON_INPUT_DRIVEN) {
		mtk_vdec_mark_fb_avail(ctx);
		v4l2_m2m_try_schedule(ctx->m2m_ctx);
	}
}

static void mtk_vdec_update_pic_info(struct mtk_vdec_vcp_ctx *ctx)
{
	struct mtk_vdec_vsi *vsi;
	struct mtk_vdec_vcp_q_data *dst_q = &ctx->q_data[MTK_VDEC_Q_DST];
	const struct mtk_vdec_video_fmt *fmt;
	u32 v4l2_fourcc;
	unsigned int i;

	if (!ctx->inst || !ctx->inst->vsi)
		return;

	vsi = ctx->inst->vsi;
	ctx->picinfo = vsi->pic;
	ctx->crop = vsi->crop;
	if (!ctx->crop.width || !ctx->crop.height) {
		ctx->crop.left = 0;
		ctx->crop.top = 0;
		ctx->crop.width = ctx->picinfo.pic_w;
		ctx->crop.height = ctx->picinfo.pic_h;
	}
	ctx->dpb_size = vsi->dec.dpb_sz ? vsi->dec.dpb_sz : MTK_VDEC_MIN_DPB;

	v4l2_fourcc = mtk_vcp_to_v4l2_fourcc(ctx->picinfo.fourcc);
	fmt = mtk_vdec_find_fmt(ctx->dev, v4l2_fourcc, MTK_VDEC_FMT_FRAME);
	if (fmt)
		dst_q->fmt = *fmt;
	else if (v4l2_fourcc)
		dst_q->fmt.fourcc = v4l2_fourcc;

	dst_q->visible_width = ctx->picinfo.pic_w;
	dst_q->visible_height = ctx->picinfo.pic_h;
	dst_q->coded_width = ctx->picinfo.buf_w;
	dst_q->coded_height = ctx->picinfo.buf_h;

	for (i = 0; i < dst_q->fmt.num_planes && i < MTK_VDEC_VCP_MAX_PLANES; i++) {
		dst_q->bytesperline[i] = ctx->picinfo.buf_w;
		dst_q->sizeimage[i] = (dst_q->fmt.num_planes == 1) ?
				      (ctx->picinfo.fb_sz[0] +
				       ctx->picinfo.fb_sz[1]) :
				      ctx->picinfo.fb_sz[i];
	}
	vsi->dec.fb_num_planes = dst_q->fmt.num_planes;

	dev_info(ctx->dev->dev,
		 "[%u] header: pic=%ux%u buf=%ux%u crop=%ux%u fourcc=%p4cc planes=%u fb_sz=%u/%u dpb=%u bpp=%u lo=%u in_drv=%u async=%d\n",
		 ctx->id, ctx->picinfo.pic_w, ctx->picinfo.pic_h,
		 ctx->picinfo.buf_w, ctx->picinfo.buf_h,
		 ctx->crop.width, ctx->crop.height, &dst_q->fmt.fourcc,
		 dst_q->fmt.num_planes, ctx->picinfo.fb_sz[0],
		 ctx->picinfo.fb_sz[1], ctx->dpb_size, ctx->picinfo.bitdepth,
		 ctx->picinfo.layout_mode, ctx->input_driven, ctx->output_async);
}

static void mtk_vdec_decode_work(struct work_struct *work)
{
	struct mtk_vdec_vcp_ctx *ctx =
		container_of(work, struct mtk_vdec_vcp_ctx, decode_work);
	struct vb2_v4l2_buffer *src_vb, *dst_vb = NULL;
	struct mtk_vdec_vcp_buf *src_buf, *dst_buf = NULL;
	struct mtk_vdec_vcp_fb *pfb = NULL;
	unsigned int src_chg = 0;
	int fb_seq, ret;

	mutex_lock(&ctx->worker_lock);

	if (ctx->state != MTK_VDEC_STATE_HEADER)
		goto finish;

	src_vb = v4l2_m2m_next_src_buf(ctx->m2m_ctx);
	if (!src_vb)
		goto finish;
	src_buf = vb_to_mtk_buf(src_vb);

	if (src_buf->lastframe) {
		struct mtk_vdec_vcp_fb drain_fb = { .status = MTK_FB_ST_EOS };

		mtk_vdec_vcp_if_decode(ctx, NULL, &drain_fb, &src_chg);
		if (!ctx->output_async) {
			mtk_vdec_vcp_put_fb(ctx, false, false);
			mtk_vdec_return_eos_capture_buf(ctx);
		} else if (ctx->input_driven == MTK_VDEC_NON_INPUT_DRIVEN) {
			mtk_vdec_return_eos_capture_buf(ctx);
		}
		v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
		src_buf->lastframe = false;
		if (src_buf != ctx->flush_buf) {
			src_vb->flags |= V4L2_BUF_FLAG_LAST;
			v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_DONE);
		}
		mtk_vdec_clean_free_bs(ctx, NULL);
		goto finish;
	}

	if (ctx->input_driven == MTK_VDEC_NON_INPUT_DRIVEN) {
		mutex_lock(&ctx->buf_lock);
		dst_vb = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx);
		if (!dst_vb) {
			mutex_unlock(&ctx->buf_lock);
			goto finish;
		}
		dst_buf = vb_to_mtk_buf(dst_vb);
		dst_buf->in_rdy_q = false;
		mtk_vdec_prepare_fb(ctx, dst_buf);
		mutex_unlock(&ctx->buf_lock);
		pfb = &dst_buf->fb;
	}

	src_buf->bs.dma_addr = vb2_dma_contig_plane_dma_addr(&src_vb->vb2_buf, 0);
	src_buf->bs.size = src_vb->vb2_buf.planes[0].bytesused;
	src_buf->bs.length = src_vb->vb2_buf.planes[0].length;
	src_buf->bs.flags = src_vb->flags;
	src_buf->bs.index = src_vb->vb2_buf.index;
	ctx->bs_list[src_buf->bs.index + 1] = (uintptr_t)&src_buf->bs;
	ctx->timestamp = src_vb->vb2_buf.timestamp;

	fb_seq = atomic_read(&ctx->fb_seq);
	ret = mtk_vdec_vcp_if_decode(ctx, &src_buf->bs, pfb, &src_chg);
	dev_dbg(ctx->dev->dev,
		"[%u] dec idx=%u dma=%pad sz=%zu ret=%d src_chg=0x%x\n",
		ctx->id, src_buf->bs.index, &src_buf->bs.dma_addr,
		src_buf->bs.size, ret, src_chg);

	if (!ctx->output_async)
		mtk_vdec_vcp_put_fb(ctx, false, false);

	if (ret < 0 || (src_chg & MTK_VDEC_HW_NOT_SUPPORT)) {
		v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
		mtk_vdec_clean_free_bs(ctx, &src_buf->bs);
		v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_ERROR);
		if (ret == -EIO) {
			WRITE_ONCE(ctx->state, MTK_VDEC_STATE_ABORT);
			vb2_queue_error(v4l2_m2m_get_src_vq(ctx->m2m_ctx));
			vb2_queue_error(v4l2_m2m_get_dst_vq(ctx->m2m_ctx));
		}
	} else if (src_chg & MTK_VDEC_RES_CHANGE) {
		mtk_vdec_clean_free_bs(ctx, &src_buf->bs);
		mtk_vdec_update_pic_info(ctx);
		ctx->res_chg_pending = true;
		mtk_vdec_vcp_if_reset(ctx, MTK_VDEC_DRAIN,
				      MTK_VDEC_FLUSH_FRAME);
		if (!ctx->output_async)
			mtk_vdec_vcp_put_fb(ctx, false, false);
		if (ctx->input_driven != MTK_VDEC_NON_INPUT_DRIVEN &&
		    ctx->inst && ctx->inst->vsi)
			ctx->inst->vsi->ipi_blocked = 1;
		mtk_vdec_queue_res_chg_event(ctx);
	} else if (src_chg & MTK_VDEC_NEED_MORE_OUTPUT_BUF) {
		mtk_vdec_clean_free_bs(ctx, &src_buf->bs);
		if (atomic_read(&ctx->fb_seq) == fb_seq)
			WRITE_ONCE(ctx->need_more_output, true);
	} else {
		v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
		mtk_vdec_clean_free_bs(ctx, NULL);
		if (src_vb->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
			v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_DONE);
	}

finish:
	mutex_unlock(&ctx->worker_lock);
	v4l2_m2m_job_finish(ctx->dev->m2m_dev, ctx->m2m_ctx);
}

static void mtk_vdec_device_run(void *priv)
{
	struct mtk_vdec_vcp_ctx *ctx = priv;

	queue_work(ctx->dev->decode_wq, &ctx->decode_work);
}

static int mtk_vdec_job_ready(void *priv)
{
	struct mtk_vdec_vcp_ctx *ctx = priv;
	struct vb2_v4l2_buffer *src_vb;

	if (ctx->state != MTK_VDEC_STATE_HEADER || ctx->res_chg_pending)
		return 0;
	if (ctx->input_driven != MTK_VDEC_NON_INPUT_DRIVEN &&
	    ctx->inst && ctx->inst->vsi && ctx->inst->vsi->ipi_blocked)
		return 0;
	src_vb = v4l2_m2m_next_src_buf(ctx->m2m_ctx);
	if (!src_vb)
		return 0;
	if (READ_ONCE(ctx->need_more_output) && !vb_to_mtk_buf(src_vb)->lastframe)
		return 0;
	if (ctx->input_driven == MTK_VDEC_NON_INPUT_DRIVEN &&
	    !v4l2_m2m_num_dst_bufs_ready(ctx->m2m_ctx) &&
	    !vb_to_mtk_buf(src_vb)->lastframe)
		return 0;
	return 1;
}

static void mtk_vdec_job_abort(void *priv)
{
	struct mtk_vdec_vcp_ctx *ctx = priv;

	if (ctx->input_driven == MTK_VDEC_INPUT_DRIVEN_PUT_FRM)
		mtk_vdec_vcp_if_send_fb(ctx, NULL);
	flush_work(&ctx->decode_work);
}

const struct v4l2_m2m_ops mtk_vdec_vcp_m2m_ops = {
	.device_run = mtk_vdec_device_run,
	.job_ready = mtk_vdec_job_ready,
	.job_abort = mtk_vdec_job_abort,
};

static int mtk_vdec_ensure_inst(struct mtk_vdec_vcp_ctx *ctx)
{
	int ret;

	if (ctx->state != MTK_VDEC_STATE_FREE)
		return 0;

	ret = mtk_vdec_vcp_if_init(ctx);
	if (ret)
		return ret;

	ctx->state = MTK_VDEC_STATE_INIT;
	v4l2_m2m_set_dst_buffered(ctx->m2m_ctx,
				  ctx->input_driven != MTK_VDEC_NON_INPUT_DRIVEN);
	return 0;
}

static int mtk_vdec_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
				unsigned int *nplanes, unsigned int sizes[],
				struct device *alloc_devs[])
{
	struct mtk_vdec_vcp_ctx *ctx = vb2_get_drv_priv(vq);
	struct mtk_vdec_vcp_q_data *q_data = mtk_vdec_get_q_data(ctx, vq->type);
	unsigned int i;

	if (*nplanes) {
		if (*nplanes != q_data->fmt.num_planes)
			return -EINVAL;
		for (i = 0; i < *nplanes; i++) {
			if (sizes[i] < q_data->sizeimage[i])
				return -EINVAL;
		}
		return 0;
	}

	*nplanes = q_data->fmt.num_planes;
	for (i = 0; i < *nplanes; i++)
		sizes[i] = q_data->sizeimage[i];

	if (!V4L2_TYPE_IS_OUTPUT(vq->type)) {
		unsigned int min_bufs = max(ctx->dpb_size + 2U, MTK_VDEC_MIN_DPB);

		if (*nbuffers < min_bufs)
			*nbuffers = min_bufs;
	}

	return 0;
}

static int mtk_vdec_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_vdec_vcp_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_vdec_vcp_q_data *q_data =
		mtk_vdec_get_q_data(ctx, vb->vb2_queue->type);
	unsigned int i;

	for (i = 0; i < q_data->fmt.num_planes; i++) {
		if (vb2_plane_size(vb, i) < q_data->sizeimage[i])
			return -EINVAL;
	}
	return 0;
}

static void mtk_vdec_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct mtk_vdec_vcp_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_vdec_vcp_buf *buf = vb_to_mtk_buf(vbuf);
	struct vb2_queue *dst_vq;
	unsigned int src_chg = 0;
	u32 frame_sz[2];
	int ret;

	if (ctx->state == MTK_VDEC_STATE_ABORT) {
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		return;
	}

	if (!V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type)) {
		mutex_lock(&ctx->buf_lock);
		buf->queued_in_v4l2 = true;
		buf->ready_to_display = false;
		if (!buf->used ||
		    ctx->input_driven == MTK_VDEC_INPUT_DRIVEN_PUT_FRM) {
			buf->queued_in_vb2 = true;
			if (!buf->in_rdy_q) {
				buf->in_rdy_q = true;
				v4l2_m2m_buf_queue(ctx->m2m_ctx, vbuf);
			}
			mutex_unlock(&ctx->buf_lock);
			mtk_vdec_mark_fb_avail(ctx);
			mtk_vdec_trigger_set_frame(ctx);
		} else {
			buf->queued_in_vb2 = false;
			mutex_unlock(&ctx->buf_lock);
		}
		return;
	}

	v4l2_m2m_buf_queue(ctx->m2m_ctx, vbuf);

	if (ctx->state == MTK_VDEC_STATE_FREE) {
		ret = mtk_vdec_ensure_inst(ctx);
		if (ret) {
			v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
			return;
		}
	}

	if (ctx->state != MTK_VDEC_STATE_INIT)
		return;

	/* Parse initial sequence header (SPS/PPS/etc.) with fb == NULL. */
	buf->bs.dma_addr = vb2_dma_contig_plane_dma_addr(vb, 0);
	buf->bs.size = vb->planes[0].bytesused;
	buf->bs.length = vb->planes[0].length;
	buf->bs.flags = vbuf->flags;
	buf->bs.index = vb->index;
	ctx->bs_list[buf->bs.index + 1] = (uintptr_t)&buf->bs;
	ctx->timestamp = vb->timestamp;

	frame_sz[0] = 0;
	frame_sz[1] = 0;
	mtk_vdec_vcp_if_set_param(ctx, SET_PARAM_FRAME_SIZE, frame_sz);
	mtk_vdec_vcp_if_set_param(ctx, SET_PARAM_DEC_PARAMS, NULL);

	ret = mtk_vdec_vcp_if_decode(ctx, &buf->bs, NULL, &src_chg);
	dev_dbg(ctx->dev->dev,
		"[%u] hdr parse idx=%u dma=%pad sz=%zu ret=%d src_chg=0x%x\n",
		ctx->id, vb->index, &buf->bs.dma_addr, buf->bs.size,
		ret, src_chg);
	if (ret || !(src_chg & MTK_VDEC_RES_CHANGE) ||
	    (src_chg & (MTK_VDEC_HW_NOT_SUPPORT | MTK_VDEC_NEED_SEQ_HEADER))) {
		v4l2_m2m_src_buf_remove(ctx->m2m_ctx);
		mtk_vdec_clean_free_bs(ctx, NULL);
		if (vbuf->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
			v4l2_m2m_buf_done(vbuf,
					  (ret || (src_chg & MTK_VDEC_HW_NOT_SUPPORT)) ?
					  VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
		if (ret == -EIO) {
			WRITE_ONCE(ctx->state, MTK_VDEC_STATE_ABORT);
			vb2_queue_error(v4l2_m2m_get_src_vq(ctx->m2m_ctx));
			vb2_queue_error(v4l2_m2m_get_dst_vq(ctx->m2m_ctx));
		}
		return;
	}

	mtk_vdec_clean_free_bs(ctx, &buf->bs);
	mtk_vdec_update_pic_info(ctx);
	WRITE_ONCE(ctx->state, MTK_VDEC_STATE_HEADER);
	v4l2_m2m_set_dst_buffered(ctx->m2m_ctx,
				  ctx->input_driven != MTK_VDEC_NON_INPUT_DRIVEN);
	dst_vq = v4l2_m2m_get_vq(ctx->m2m_ctx,
				 V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	if (vb2_is_streaming(dst_vq)) {
		if (!mtk_vdec_dst_bufs_fit(ctx, dst_vq)) {
			ctx->res_chg_pending = true;
			if (ctx->input_driven != MTK_VDEC_NON_INPUT_DRIVEN &&
			    ctx->inst && ctx->inst->vsi)
				ctx->inst->vsi->ipi_blocked = 1;
		} else {
			mtk_vdec_trigger_set_frame(ctx);
		}
	}
	mtk_vdec_queue_res_chg_event(ctx);
}

static void mtk_vdec_buf_finish(struct vb2_buffer *vb)
{
	struct mtk_vdec_vcp_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_vdec_vcp_buf *buf = vb_to_mtk_buf(to_vb2_v4l2_buffer(vb));

	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		return;

	mutex_lock(&ctx->buf_lock);
	buf->queued_in_v4l2 = false;
	buf->queued_in_vb2 = false;
	buf->in_rdy_q = false;
	mutex_unlock(&ctx->buf_lock);
}

static int mtk_vdec_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mtk_vdec_vcp_ctx *ctx = vb2_get_drv_priv(q);

	if (ctx->state == MTK_VDEC_STATE_FLUSH)
		WRITE_ONCE(ctx->state, MTK_VDEC_STATE_HEADER);

	if (!V4L2_TYPE_IS_OUTPUT(q->type)) {
		u32 num_bufs = vb2_get_num_buffers(q);

		WRITE_ONCE(ctx->is_flushing, false);
		ctx->res_chg_pending = false;
		mtk_vdec_mark_fb_avail(ctx);
		if (ctx->inst && ctx->inst->vsi) {
			ctx->inst->vsi->ipi_blocked = 0;
			mtk_vdec_vcp_if_set_param(ctx, SET_PARAM_FB_NUM_PLANES,
						  &ctx->q_data[MTK_VDEC_Q_DST].fmt.num_planes);
			mtk_vdec_vcp_if_set_param(ctx, SET_PARAM_TOTAL_FRAME_BUFQ_COUNT,
						  &num_bufs);
		}
		v4l2_m2m_set_dst_buffered(ctx->m2m_ctx,
					  ctx->input_driven != MTK_VDEC_NON_INPUT_DRIVEN);
		mtk_vdec_trigger_set_frame(ctx);
	} else {
		struct vb2_queue *dst_vq =
			v4l2_m2m_get_vq(ctx->m2m_ctx,
					V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

		if (vb2_is_streaming(dst_vq))
			mtk_vdec_trigger_set_frame(ctx);
	}

	return 0;
}

static void mtk_vdec_stop_streaming(struct vb2_queue *q)
{
	struct mtk_vdec_vcp_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vb;
	bool is_out = V4L2_TYPE_IS_OUTPUT(q->type);
	unsigned int i;

	WRITE_ONCE(ctx->is_flushing, true);
	if (!is_out) {
		ctx->res_chg_pending = false;
		WRITE_ONCE(ctx->need_more_output, false);
	}

	/*
	 * Stop in-flight capture frame pushes before sending RESET so
	 * AP_IPIMSG_DEC_FRAME_BUFFER cannot repopulate VCP's frame queue
	 * while either queue is flushing.
	 */
	flush_work(&ctx->set_frame_work);

	mutex_lock(&ctx->worker_lock);
	if (ctx->state == MTK_VDEC_STATE_HEADER ||
	    ctx->state == MTK_VDEC_STATE_FLUSH) {
		u8 flush = is_out ? MTK_VDEC_FLUSH_BITSTREAM :
				    MTK_VDEC_FLUSH_FRAME;

		WRITE_ONCE(ctx->state, MTK_VDEC_STATE_FLUSH);
		if (ctx->input_driven == MTK_VDEC_INPUT_DRIVEN_PUT_FRM)
			mtk_vdec_vcp_if_send_fb(ctx, NULL);
		mtk_vdec_vcp_if_reset(ctx, MTK_VDEC_FLUSH, flush);
	}
	mutex_unlock(&ctx->worker_lock);

	mtk_vdec_clean_free_bs(ctx, NULL);
	mtk_vdec_drain_disp_fbs(ctx);
	mtk_vdec_drain_free_fbs(ctx);

	if (is_out) {
		while ((vb = v4l2_m2m_src_buf_remove(ctx->m2m_ctx)) != NULL) {
			if (vb_to_mtk_buf(vb) != ctx->flush_buf &&
			    vb->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
				v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
		}
		for (i = 0; i < q->max_num_buffers; i++) {
			struct vb2_buffer *b = vb2_get_buffer(q, i);

			if (b && b->state == VB2_BUF_STATE_ACTIVE)
				v4l2_m2m_buf_done(to_vb2_v4l2_buffer(b),
						  VB2_BUF_STATE_ERROR);
		}
		ctx->flush_buf->lastframe = false;
	} else {
		mutex_lock(&ctx->buf_lock);
		while ((vb = v4l2_m2m_dst_buf_remove(ctx->m2m_ctx)) != NULL) {
			vb_to_mtk_buf(vb)->in_rdy_q = false;
			if (vb->vb2_buf.state == VB2_BUF_STATE_ACTIVE)
				v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
		}
		for (i = 0; i < q->max_num_buffers; i++) {
			struct vb2_buffer *b = vb2_get_buffer(q, i);

			if (!b)
				continue;
			vb = to_vb2_v4l2_buffer(b);
			vb_to_mtk_buf(vb)->used = false;
			vb_to_mtk_buf(vb)->queued_in_vb2 = false;
			vb_to_mtk_buf(vb)->queued_in_v4l2 = false;
			vb_to_mtk_buf(vb)->in_rdy_q = false;
			if (b->state == VB2_BUF_STATE_ACTIVE)
				v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
		}
		mutex_unlock(&ctx->buf_lock);
	}

	WRITE_ONCE(ctx->is_flushing, false);
}

static const struct vb2_ops mtk_vdec_vb2_ops = {
	.queue_setup = mtk_vdec_queue_setup,
	.buf_prepare = mtk_vdec_buf_prepare,
	.buf_queue = mtk_vdec_buf_queue,
	.buf_finish = mtk_vdec_buf_finish,
	.start_streaming = mtk_vdec_start_streaming,
	.stop_streaming = mtk_vdec_stop_streaming,
};

int mtk_vdec_vcp_queue_init(void *priv, struct vb2_queue *src_vq,
			    struct vb2_queue *dst_vq)
{
	struct mtk_vdec_vcp_ctx *ctx = priv;
	struct device *vcp_dma_dev = mtk_vcp_get_dma_dev(ctx->dev->vcp);
	int ret;

	/*
	 * Allocate OUTPUT bitstream buffers in VCP's VIDEO_UP_DOM1 IOMMU
	 * aperture so the RV55 VCP CPU can parse sequence headers directly
	 * while VDEC hardware reads them through the shared MM-IOMMU table.
	 */
	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_DMABUF | VB2_MMAP;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct mtk_vdec_vcp_buf);
	src_vq->ops = &mtk_vdec_vb2_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->dev->dev_mutex;
	src_vq->dev = vcp_dma_dev ? vcp_dma_dev : ctx->dev->dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_DMABUF | VB2_MMAP;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct mtk_vdec_vcp_buf);
	dst_vq->ops = &mtk_vdec_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->dev->dev_mutex;
	dst_vq->dev = ctx->dev->dev;

	return vb2_queue_init(dst_vq);
}

static int mtk_vdec_g_volatile_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mtk_vdec_vcp_ctx *ctx =
		container_of(ctrl->handler, struct mtk_vdec_vcp_ctx, ctrl_hdl);

	if (ctrl->id == V4L2_CID_MIN_BUFFERS_FOR_CAPTURE) {
		ctrl->val = max(ctx->dpb_size + 2U, MTK_VDEC_MIN_DPB);
		return 0;
	}
	return -EINVAL;
}

static const struct v4l2_ctrl_ops mtk_vdec_ctrl_ops = {
	.g_volatile_ctrl = mtk_vdec_g_volatile_ctrl,
};

void mtk_vdec_vcp_set_default_fmts(struct mtk_vdec_vcp_ctx *ctx)
{
	struct mtk_vdec_vcp_dev *dev = ctx->dev;
	const struct mtk_vdec_video_fmt *src_fmt, *dst_fmt;

	src_fmt = mtk_vdec_find_fmt(dev, V4L2_PIX_FMT_H264, MTK_VDEC_FMT_DEC);
	if (!src_fmt)
		src_fmt = mtk_vdec_first_fmt(dev, MTK_VDEC_FMT_DEC);

	dst_fmt = mtk_vdec_find_fmt(dev, V4L2_PIX_FMT_MM21, MTK_VDEC_FMT_FRAME);
	if (!dst_fmt)
		dst_fmt = mtk_vdec_find_fmt(dev, V4L2_PIX_FMT_NV12M,
					    MTK_VDEC_FMT_FRAME);
	if (!dst_fmt)
		dst_fmt = mtk_vdec_find_fmt(dev, V4L2_PIX_FMT_NV12,
					    MTK_VDEC_FMT_FRAME);
	if (!dst_fmt)
		dst_fmt = mtk_vdec_first_fmt(dev, MTK_VDEC_FMT_FRAME);

	ctx->q_data[MTK_VDEC_Q_SRC] = (struct mtk_vdec_vcp_q_data) {
		.fmt = *src_fmt,
		.visible_width = MTK_VDEC_DFT_W,
		.visible_height = MTK_VDEC_DFT_H,
		.coded_width = MTK_VDEC_DFT_W,
		.coded_height = MTK_VDEC_DFT_H,
		.sizeimage = { MTK_VDEC_DFT_BS_SZ, 0 },
	};

	ctx->q_data[MTK_VDEC_Q_DST] = (struct mtk_vdec_vcp_q_data) {
		.fmt = *dst_fmt,
		.visible_width = MTK_VDEC_DFT_W,
		.visible_height = MTK_VDEC_DFT_H,
		.coded_width = ALIGN(MTK_VDEC_DFT_W, 16),
		.coded_height = ALIGN(MTK_VDEC_DFT_H, 32),
	};
	ctx->q_data[MTK_VDEC_Q_DST].bytesperline[0] =
		ctx->q_data[MTK_VDEC_Q_DST].coded_width;
	if (dst_fmt->num_planes == 2) {
		ctx->q_data[MTK_VDEC_Q_DST].bytesperline[1] =
			ctx->q_data[MTK_VDEC_Q_DST].coded_width;
		ctx->q_data[MTK_VDEC_Q_DST].sizeimage[0] =
			ctx->q_data[MTK_VDEC_Q_DST].coded_width *
			ctx->q_data[MTK_VDEC_Q_DST].coded_height;
		ctx->q_data[MTK_VDEC_Q_DST].sizeimage[1] =
			ctx->q_data[MTK_VDEC_Q_DST].sizeimage[0] / 2;
	} else {
		ctx->q_data[MTK_VDEC_Q_DST].sizeimage[0] =
			ctx->q_data[MTK_VDEC_Q_DST].coded_width *
			ctx->q_data[MTK_VDEC_Q_DST].coded_height * 3 / 2;
	}
}

int mtk_vdec_vcp_ctx_init(struct mtk_vdec_vcp_ctx *ctx)
{
	struct v4l2_ctrl *ctrl;
	int i;

	mutex_init(&ctx->state_lock);
	mutex_init(&ctx->ipi_use_lock);
	mutex_init(&ctx->buf_lock);
	mutex_init(&ctx->worker_lock);
	atomic_set(&ctx->fb_seq, 0);
	INIT_LIST_HEAD(&ctx->list);
	INIT_WORK(&ctx->decode_work, mtk_vdec_decode_work);
	INIT_WORK(&ctx->set_frame_work, mtk_vdec_set_frame_work);
	for (i = 0; i < MTK_VDEC_HW_NUM; i++)
		init_waitqueue_head(&ctx->irq_wq[i]);

	ctx->flush_buf = kzalloc_obj(*ctx->flush_buf);
	if (!ctx->flush_buf)
		return -ENOMEM;

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, 1);
	ctrl = v4l2_ctrl_new_std(&ctx->ctrl_hdl, &mtk_vdec_ctrl_ops,
				 V4L2_CID_MIN_BUFFERS_FOR_CAPTURE,
				 1, 32, 1, MTK_VDEC_MIN_DPB);
	if (ctx->ctrl_hdl.error) {
		int err = ctx->ctrl_hdl.error;

		v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
		kfree(ctx->flush_buf);
		return err;
	}
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_VOLATILE;
	ctx->fh.ctrl_handler = &ctx->ctrl_hdl;

	mtk_vdec_vcp_set_default_fmts(ctx);

	ctx->dpb_size = MTK_VDEC_MIN_DPB;
	ctx->colorspace = V4L2_COLORSPACE_DEFAULT;
	ctx->crop.width = MTK_VDEC_DFT_W;
	ctx->crop.height = MTK_VDEC_DFT_H;
	return 0;
}

void mtk_vdec_vcp_ctx_release(struct mtk_vdec_vcp_ctx *ctx)
{
	WRITE_ONCE(ctx->is_flushing, true);
	cancel_work_sync(&ctx->set_frame_work);
	cancel_work_sync(&ctx->decode_work);
	if (ctx->state == MTK_VDEC_STATE_HEADER) {
		WRITE_ONCE(ctx->state, MTK_VDEC_STATE_FLUSH);
		if (ctx->input_driven == MTK_VDEC_INPUT_DRIVEN_PUT_FRM)
			mtk_vdec_vcp_if_send_fb(ctx, NULL);
		mtk_vdec_vcp_if_reset(ctx, MTK_VDEC_FLUSH,
				      MTK_VDEC_FLUSH_BITSTREAM |
				      MTK_VDEC_FLUSH_FRAME);
	}
	mtk_vdec_vcp_if_deinit(ctx);
	WRITE_ONCE(ctx->state, MTK_VDEC_STATE_FREE);
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	kfree(ctx->flush_buf);
}

static int vidioc_querycap(struct file *file, void *priv,
			   struct v4l2_capability *cap)
{
	strscpy(cap->driver, MTK_VDEC_VCP_NAME, sizeof(cap->driver));
	strscpy(cap->card, "MT6897 VCP Video Decoder", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:mt6897-vdec", sizeof(cap->bus_info));
	return 0;
}

static bool mtk_vdec_is_std_v4l2_fourcc(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_H264:
	case V4L2_PIX_FMT_HEVC:
	case V4L2_PIX_FMT_VP8:
	case V4L2_PIX_FMT_VP9:
	case V4L2_PIX_FMT_AV1:
	case V4L2_PIX_FMT_MPEG4:
	case V4L2_PIX_FMT_MPEG2:
	case V4L2_PIX_FMT_MPEG1:
	case V4L2_PIX_FMT_H263:
	case V4L2_PIX_FMT_RV30:
	case V4L2_PIX_FMT_RV40:
	case V4L2_PIX_FMT_VC1_ANNEX_G:
	case V4L2_PIX_FMT_VC1_ANNEX_L:
	case V4L2_PIX_FMT_MJPEG:
	case V4L2_PIX_FMT_NV12:
	case V4L2_PIX_FMT_NV12M:
	case V4L2_PIX_FMT_NV21:
	case V4L2_PIX_FMT_NV21M:
	case V4L2_PIX_FMT_YUV420:
	case V4L2_PIX_FMT_YUV420M:
	case V4L2_PIX_FMT_YVU420:
	case V4L2_PIX_FMT_YVU420M:
	case V4L2_PIX_FMT_MM21:
	case V4L2_PIX_FMT_MT21C:
	case V4L2_PIX_FMT_MT2110T:
	case V4L2_PIX_FMT_MT2110R:
	case V4L2_PIX_FMT_P010:
		return true;
	default:
		return false;
	}
}

static const char *mtk_vdec_vendor_fmt_desc(u32 fourcc)
{
	switch (fourcc) {
	case MTK_VCP_FOURCC_HEIF:
		return "HEIF";
	case MTK_VCP_FOURCC_WMV1:
		return "WMV1";
	case MTK_VCP_FOURCC_WMV2:
		return "WMV2";
	case MTK_VCP_FOURCC_WMV3:
		return "WMV3";
	case MTK_VCP_FOURCC_WMVA:
		return "WMVA";
	case MTK_VCP_FOURCC_WVC1:
		return "VC-1";
	case MTK_VCP_FOURCC_RV30:
		return "RealVideo 8";
	case MTK_VCP_FOURCC_RV40:
		return "RealVideo 9/10";
	case MTK_VCP_FOURCC_N12H:
		return "8-bit YUV 4:2:0 HyFBC";
	case MTK_VCP_FOURCC_P01H:
		return "10-bit YUV 4:2:0 HyFBC";
	case MTK_VCP_FOURCC_M21S:
		return "MediaTek 8-bit Block Single";
	case MTK_VCP_FOURCC_M2CS:
		return "MediaTek 8-bit Comp Single";
	default:
		return NULL;
	}
}

static int vidioc_enum_fmt(struct mtk_vdec_vcp_dev *dev,
			   struct v4l2_fmtdesc *f, enum mtk_vdec_fmt_type type)
{
	unsigned int i, idx = 0;

	for (i = 0; i < dev->num_fmts; i++) {
		if (dev->fmts[i].type != type)
			continue;
		if (idx == f->index) {
			f->pixelformat = dev->fmts[i].fourcc;
			if (type == MTK_VDEC_FMT_DEC)
				f->flags |= V4L2_FMT_FLAG_DYN_RESOLUTION;
			if (!mtk_vdec_is_std_v4l2_fourcc(f->pixelformat)) {
				const char *desc =
					mtk_vdec_vendor_fmt_desc(f->pixelformat);

				if (type == MTK_VDEC_FMT_DEC)
					f->flags |= V4L2_FMT_FLAG_COMPRESSED;
				if (desc)
					strscpy(f->description, desc,
						sizeof(f->description));
				else
					snprintf(f->description,
						 sizeof(f->description),
						 "MediaTek %c%c%c%c",
						 f->pixelformat & 0xff,
						 (f->pixelformat >> 8) & 0xff,
						 (f->pixelformat >> 16) & 0xff,
						 (f->pixelformat >> 24) & 0xff);
			}
			return 0;
		}
		idx++;
	}
	return -EINVAL;
}

static int vidioc_enum_fmt_vid_out(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	struct mtk_vdec_vcp_dev *dev = video_drvdata(file);

	return vidioc_enum_fmt(dev, f, MTK_VDEC_FMT_DEC);
}

static int vidioc_enum_fmt_vid_cap(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	struct mtk_vdec_vcp_dev *dev = video_drvdata(file);

	return vidioc_enum_fmt(dev, f, MTK_VDEC_FMT_FRAME);
}

static int vidioc_enum_framesizes(struct file *file, void *priv,
				  struct v4l2_frmsizeenum *fsize)
{
	struct mtk_vdec_vcp_dev *dev = video_drvdata(file);
	unsigned int i;

	if (fsize->index != 0)
		return -EINVAL;

	for (i = 0; i < dev->num_framesizes; i++) {
		if (dev->framesizes[i].fourcc == fsize->pixel_format) {
			fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
			fsize->stepwise = dev->framesizes[i].stepwise;
			return 0;
		}
	}
	return -EINVAL;
}

static int vidioc_try_fmt_common(struct mtk_vdec_vcp_ctx *ctx,
				 struct v4l2_format *f,
				 const struct mtk_vdec_video_fmt **out_fmt)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	enum mtk_vdec_fmt_type type = V4L2_TYPE_IS_OUTPUT(f->type) ?
				      MTK_VDEC_FMT_DEC : MTK_VDEC_FMT_FRAME;
	const struct mtk_vdec_video_fmt *fmt;

	fmt = mtk_vdec_find_fmt(ctx->dev, pix->pixelformat, type);
	if (!fmt)
		fmt = mtk_vdec_first_fmt(ctx->dev, type);

	pix->pixelformat = fmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = fmt->num_planes;

	if (type == MTK_VDEC_FMT_DEC) {
		pix->plane_fmt[0].bytesperline = 0;
		if (!pix->plane_fmt[0].sizeimage)
			pix->plane_fmt[0].sizeimage = MTK_VDEC_DFT_BS_SZ;
	} else {
		unsigned int w = clamp(pix->width, MTK_VDEC_MIN_W, MTK_VDEC_MAX_W);
		unsigned int h = clamp(pix->height, MTK_VDEC_MIN_H, MTK_VDEC_MAX_H);

		pix->width = ALIGN(w, 16);
		pix->height = ALIGN(h, 32);
		if (ctx->state >= MTK_VDEC_STATE_HEADER && ctx->picinfo.buf_w) {
			pix->width = max(pix->width, ctx->picinfo.buf_w);
			pix->height = max(pix->height, ctx->picinfo.buf_h);
		}
		pix->plane_fmt[0].bytesperline = pix->width;
		if (fmt->num_planes == 2) {
			pix->plane_fmt[1].bytesperline = pix->width;
			pix->plane_fmt[0].sizeimage = pix->width * pix->height;
			pix->plane_fmt[1].sizeimage = pix->plane_fmt[0].sizeimage / 2;
			if (ctx->state >= MTK_VDEC_STATE_HEADER) {
				pix->plane_fmt[0].sizeimage =
					max(pix->plane_fmt[0].sizeimage,
					    ctx->picinfo.fb_sz[0]);
				pix->plane_fmt[1].sizeimage =
					max(pix->plane_fmt[1].sizeimage,
					    ctx->picinfo.fb_sz[1]);
			}
		} else {
			pix->plane_fmt[0].sizeimage = pix->width * pix->height * 3 / 2;
			if (ctx->state >= MTK_VDEC_STATE_HEADER)
				pix->plane_fmt[0].sizeimage =
					max(pix->plane_fmt[0].sizeimage,
					    ctx->picinfo.fb_sz[0] +
					    ctx->picinfo.fb_sz[1]);
		}
	}

	if (out_fmt)
		*out_fmt = fmt;
	return 0;
}

static int vidioc_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	return vidioc_try_fmt_common(file_to_ctx(file), f, NULL);
}

static int vidioc_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mtk_vdec_vcp_ctx *ctx = file_to_ctx(file);
	struct mtk_vdec_vcp_q_data *q_data = mtk_vdec_get_q_data(ctx, f->type);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	unsigned int i;

	pix->pixelformat = q_data->fmt.fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = q_data->fmt.num_planes;
	pix->width = q_data->coded_width;
	pix->height = q_data->coded_height;
	pix->colorspace = ctx->colorspace;
	pix->ycbcr_enc = ctx->ycbcr_enc;
	pix->quantization = ctx->quantization;
	pix->xfer_func = ctx->xfer_func;

	for (i = 0; i < pix->num_planes && i < MTK_VDEC_VCP_MAX_PLANES; i++) {
		pix->plane_fmt[i].bytesperline = q_data->bytesperline[i];
		pix->plane_fmt[i].sizeimage = q_data->sizeimage[i];
	}
	return 0;
}

static int vidioc_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mtk_vdec_vcp_ctx *ctx = file_to_ctx(file);
	struct mtk_vdec_vcp_q_data *q_data = mtk_vdec_get_q_data(ctx, f->type);
	struct mtk_vdec_vcp_q_data prev_q = *q_data;
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->m2m_ctx, f->type);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	const struct mtk_vdec_video_fmt *fmt;
	unsigned int i;
	int ret;

	if (vb2_is_busy(vq))
		return -EBUSY;

	vidioc_try_fmt_common(ctx, f, &fmt);
	q_data->fmt = *fmt;
	q_data->coded_width = pix->width;
	q_data->coded_height = pix->height;

	for (i = 0; i < fmt->num_planes && i < MTK_VDEC_VCP_MAX_PLANES; i++) {
		q_data->bytesperline[i] = pix->plane_fmt[i].bytesperline;
		q_data->sizeimage[i] = pix->plane_fmt[i].sizeimage;
	}

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->colorspace = pix->colorspace;
		ctx->ycbcr_enc = pix->ycbcr_enc;
		ctx->quantization = pix->quantization;
		ctx->xfer_func = pix->xfer_func;
		if (ctx->state != MTK_VDEC_STATE_FREE &&
		    prev_q.fmt.fourcc != fmt->fourcc) {
			mtk_vdec_vcp_if_deinit(ctx);
			ctx->state = MTK_VDEC_STATE_FREE;
		}
		ret = mtk_vdec_ensure_inst(ctx);
		if (ret)
			*q_data = prev_q;
		return ret;
	}

	if (ctx->inst && ctx->inst->vsi)
		mtk_vdec_vcp_if_set_param(ctx, SET_PARAM_FB_NUM_PLANES,
					  &q_data->fmt.num_planes);
	return 0;
}

static int vidioc_g_selection(struct file *file, void *priv,
			      struct v4l2_selection *s)
{
	struct mtk_vdec_vcp_ctx *ctx = file_to_ctx(file);
	struct mtk_vdec_vcp_q_data *q_data = &ctx->q_data[MTK_VDEC_Q_DST];

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
		s->r = ctx->crop;
		return 0;
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_PADDED:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = q_data->coded_width;
		s->r.height = q_data->coded_height;
		return 0;
	default:
		return -EINVAL;
	}
}

static int vidioc_try_decoder_cmd(struct file *file, void *priv,
				  struct v4l2_decoder_cmd *cmd)
{
	return v4l2_m2m_ioctl_try_decoder_cmd(file, priv, cmd);
}

static int vidioc_decoder_cmd(struct file *file, void *priv,
			      struct v4l2_decoder_cmd *cmd)
{
	struct mtk_vdec_vcp_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *src_vq, *dst_vq;
	int ret;

	ret = vidioc_try_decoder_cmd(file, priv, cmd);
	if (ret)
		return ret;

	src_vq = v4l2_m2m_get_vq(ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
	dst_vq = v4l2_m2m_get_vq(ctx->m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	switch (cmd->cmd) {
	case V4L2_DEC_CMD_STOP:
		if (!vb2_is_streaming(src_vq))
			return 0;
		if (!vb2_is_streaming(dst_vq))
			return 0;
		if (!ctx->flush_buf->lastframe) {
			ctx->flush_buf->lastframe = true;
			ctx->flush_buf->m2m_buf.vb.vb2_buf.vb2_queue = src_vq;
			v4l2_m2m_buf_queue(ctx->m2m_ctx,
					   &ctx->flush_buf->m2m_buf.vb);
			v4l2_m2m_try_schedule(ctx->m2m_ctx);
		}
		return 0;
	case V4L2_DEC_CMD_START:
		vb2_clear_last_buffer_dequeued(dst_vq);
		return 0;
	default:
		return -EINVAL;
	}
}

static int vidioc_subscribe_event(struct v4l2_fh *fh,
				  const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_src_change_event_subscribe(fh, sub);
	default:
		return v4l2_ctrl_subscribe_event(fh, sub);
	}
}

const struct v4l2_ioctl_ops mtk_vdec_vcp_ioctl_ops = {
	.vidioc_querycap = vidioc_querycap,
	.vidioc_enum_fmt_vid_out = vidioc_enum_fmt_vid_out,
	.vidioc_enum_fmt_vid_cap = vidioc_enum_fmt_vid_cap,
	.vidioc_enum_framesizes = vidioc_enum_framesizes,
	.vidioc_try_fmt_vid_out_mplane = vidioc_try_fmt,
	.vidioc_try_fmt_vid_cap_mplane = vidioc_try_fmt,
	.vidioc_g_fmt_vid_out_mplane = vidioc_g_fmt,
	.vidioc_g_fmt_vid_cap_mplane = vidioc_g_fmt,
	.vidioc_s_fmt_vid_out_mplane = vidioc_s_fmt,
	.vidioc_s_fmt_vid_cap_mplane = vidioc_s_fmt,
	.vidioc_g_selection = vidioc_g_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_decoder_cmd = vidioc_try_decoder_cmd,
	.vidioc_decoder_cmd = vidioc_decoder_cmd,
	.vidioc_subscribe_event = vidioc_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};
