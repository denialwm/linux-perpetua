// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6897 ISP 7sp standalone CAMSV raw Bayer capture driver.
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/videodev2.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "mtk_isp7sp.h"
#include "mtk_camsv7sp_regs.h"

/*
 * Unpacked 10-bit Bayer modes (16-bit LE, bits 9..0) default to V4L2_PIX_FMT_S*10;
 * V4L2_PIX_FMT_S*14 (ISP 6s / braun alias) and packed S*10P are also offered.
 */
static const struct mtk_camsv_fmt_info camsv_formats[] = {
	{
		.fourcc = V4L2_PIX_FMT_SGRBG10,
		.mbus_code = MEDIA_BUS_FMT_SGRBG10_1X10,
		.hw_fmt = SV_TG_FMT_RAW10,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2b,
		.bpp = 16,
		.unpack = true,
	}, {
		.fourcc = V4L2_PIX_FMT_SBGGR10,
		.mbus_code = MEDIA_BUS_FMT_SBGGR10_1X10,
		.hw_fmt = SV_TG_FMT_RAW10,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2b,
		.bpp = 16,
		.unpack = true,
	}, {
		.fourcc = V4L2_PIX_FMT_SGBRG10,
		.mbus_code = MEDIA_BUS_FMT_SGBRG10_1X10,
		.hw_fmt = SV_TG_FMT_RAW10,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2b,
		.bpp = 16,
		.unpack = true,
	}, {
		.fourcc = V4L2_PIX_FMT_SRGGB10,
		.mbus_code = MEDIA_BUS_FMT_SRGGB10_1X10,
		.hw_fmt = SV_TG_FMT_RAW10,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2b,
		.bpp = 16,
		.unpack = true,
	}, {
		.fourcc = V4L2_PIX_FMT_SGRBG14,
		.mbus_code = MEDIA_BUS_FMT_SGRBG10_1X10,
		.hw_fmt = SV_TG_FMT_RAW10,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2b,
		.bpp = 16,
		.unpack = true,
	}, {
		.fourcc = V4L2_PIX_FMT_SBGGR14,
		.mbus_code = MEDIA_BUS_FMT_SBGGR10_1X10,
		.hw_fmt = SV_TG_FMT_RAW10,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2b,
		.bpp = 16,
		.unpack = true,
	}, {
		.fourcc = V4L2_PIX_FMT_SGBRG14,
		.mbus_code = MEDIA_BUS_FMT_SGBRG10_1X10,
		.hw_fmt = SV_TG_FMT_RAW10,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2b,
		.bpp = 16,
		.unpack = true,
	}, {
		.fourcc = V4L2_PIX_FMT_SRGGB14,
		.mbus_code = MEDIA_BUS_FMT_SRGGB10_1X10,
		.hw_fmt = SV_TG_FMT_RAW10,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2b,
		.bpp = 16,
		.unpack = true,
	}, {
		.fourcc = V4L2_PIX_FMT_SGRBG10P,
		.mbus_code = MEDIA_BUS_FMT_SGRBG10_1X10,
		.hw_fmt = SV_TG_FMT_RAW10,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2b,
		.bpp = 10,
		.unpack = false,
	}, {
		.fourcc = V4L2_PIX_FMT_SBGGR10P,
		.mbus_code = MEDIA_BUS_FMT_SBGGR10_1X10,
		.hw_fmt = SV_TG_FMT_RAW10,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2b,
		.bpp = 10,
		.unpack = false,
	}, {
		.fourcc = V4L2_PIX_FMT_SGBRG10P,
		.mbus_code = MEDIA_BUS_FMT_SGBRG10_1X10,
		.hw_fmt = SV_TG_FMT_RAW10,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2b,
		.bpp = 10,
		.unpack = false,
	}, {
		.fourcc = V4L2_PIX_FMT_SRGGB10P,
		.mbus_code = MEDIA_BUS_FMT_SRGGB10_1X10,
		.hw_fmt = SV_TG_FMT_RAW10,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2b,
		.bpp = 10,
		.unpack = false,
	}, {
		.fourcc = V4L2_PIX_FMT_SGRBG12,
		.mbus_code = MEDIA_BUS_FMT_SGRBG12_1X12,
		.hw_fmt = SV_TG_FMT_RAW12,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2c,
		.bpp = 16,
		.unpack = true,
	}, {
		.fourcc = V4L2_PIX_FMT_SBGGR12,
		.mbus_code = MEDIA_BUS_FMT_SBGGR12_1X12,
		.hw_fmt = SV_TG_FMT_RAW12,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2c,
		.bpp = 16,
		.unpack = true,
	}, {
		.fourcc = V4L2_PIX_FMT_SGBRG12,
		.mbus_code = MEDIA_BUS_FMT_SGBRG12_1X12,
		.hw_fmt = SV_TG_FMT_RAW12,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2c,
		.bpp = 16,
		.unpack = true,
	}, {
		.fourcc = V4L2_PIX_FMT_SRGGB12,
		.mbus_code = MEDIA_BUS_FMT_SRGGB12_1X12,
		.hw_fmt = SV_TG_FMT_RAW12,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2c,
		.bpp = 16,
		.unpack = true,
	}, {
		.fourcc = V4L2_PIX_FMT_SGRBG8,
		.mbus_code = MEDIA_BUS_FMT_SGRBG8_1X8,
		.hw_fmt = SV_TG_FMT_RAW8,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2a,
		.bpp = 8,
		.unpack = false,
	}, {
		.fourcc = V4L2_PIX_FMT_SBGGR8,
		.mbus_code = MEDIA_BUS_FMT_SBGGR8_1X8,
		.hw_fmt = SV_TG_FMT_RAW8,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2a,
		.bpp = 8,
		.unpack = false,
	}, {
		.fourcc = V4L2_PIX_FMT_SGBRG8,
		.mbus_code = MEDIA_BUS_FMT_SGBRG8_1X8,
		.hw_fmt = SV_TG_FMT_RAW8,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2a,
		.bpp = 8,
		.unpack = false,
	}, {
		.fourcc = V4L2_PIX_FMT_SRGGB8,
		.mbus_code = MEDIA_BUS_FMT_SRGGB8_1X8,
		.hw_fmt = SV_TG_FMT_RAW8,
		.hw_swap = SV_TG_SW_UYVY,
		.csi_dt = 0x2a,
		.bpp = 8,
		.unpack = false,
	},
};

static const u32 camsv_mbus_codes[] = {
	MEDIA_BUS_FMT_SBGGR10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SBGGR12_1X12,
	MEDIA_BUS_FMT_SGBRG12_1X12,
	MEDIA_BUS_FMT_SGRBG12_1X12,
	MEDIA_BUS_FMT_SRGGB12_1X12,
	MEDIA_BUS_FMT_SBGGR8_1X8,
	MEDIA_BUS_FMT_SGBRG8_1X8,
	MEDIA_BUS_FMT_SGRBG8_1X8,
	MEDIA_BUS_FMT_SRGGB8_1X8,
};

static inline struct mtk_camsv_dev *sd_to_camsv(struct v4l2_subdev *sd)
{
	return container_of(sd, struct mtk_camsv_dev, sd);
}

static inline struct mtk_camsv_buf *vb_to_camsv_buf(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct mtk_camsv_buf, vb);
}

static inline void camsv_rmw(void __iomem *base, u32 reg, u32 mask, u32 val)
{
	u32 tmp = readl_relaxed(base + reg);

	tmp = (tmp & ~mask) | (val & mask);
	writel_relaxed(tmp, base + reg);
}

static const struct mtk_camsv_fmt_info *camsv_find_fourcc(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(camsv_formats); i++) {
		if (camsv_formats[i].fourcc == fourcc)
			return &camsv_formats[i];
	}

	return &camsv_formats[0];
}

static const struct mtk_camsv_fmt_info *camsv_find_code(u32 code,
							unsigned int index)
{
	unsigned int i, match = 0;

	for (i = 0; i < ARRAY_SIZE(camsv_formats); i++) {
		if (camsv_formats[i].mbus_code == code) {
			if (match == index)
				return &camsv_formats[i];
			match++;
		}
	}

	return NULL;
}

static void camsv_calc_pix_mp(const struct mtk_camsv_fmt_info *info,
			      struct v4l2_pix_format_mplane *pix_mp)
{
	u32 min_bpl, bpl;

	pix_mp->width = clamp_t(u32, pix_mp->width,
				MTK_ISP7SP_MIN_WIDTH, MTK_ISP7SP_MAX_WIDTH);
	pix_mp->height = clamp_t(u32, pix_mp->height,
				 MTK_ISP7SP_MIN_HEIGHT, MTK_ISP7SP_MAX_HEIGHT);
	pix_mp->pixelformat = info->fourcc;
	pix_mp->field = V4L2_FIELD_NONE;
	pix_mp->colorspace = V4L2_COLORSPACE_RAW;
	pix_mp->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix_mp->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	pix_mp->xfer_func = V4L2_XFER_FUNC_NONE;
	pix_mp->num_planes = 1;

	min_bpl = ALIGN(DIV_ROUND_UP(pix_mp->width * info->bpp, 8), 16);
	bpl = max_t(u32, ALIGN(pix_mp->plane_fmt[0].bytesperline, 16), min_bpl);
	bpl = min_t(u32, bpl, 0xfff0);

	pix_mp->plane_fmt[0].bytesperline = bpl;
	pix_mp->plane_fmt[0].sizeimage = bpl * pix_mp->height;
}

/* -----------------------------------------------------------------------------
 * SMI LARB / Sub-common Setup + MT6897 CAMSV Hardware Programming
 */

#define CAMSV_FIFO_TH(sz, hi_num, lo_num) \
	((((((sz) * (hi_num)) / 10) & 0xfffU) << 16) | \
	 ((((sz) * (lo_num)) / 10) & 0xfffU))

static void camsv_setup_smi(struct mtk_camsv_dev *camsv)
{
	static const u8 larb13_ostdl[] = { 0x6, 0x24, 0x16, 0x8, 0x1 };
	static const u8 larb14_ostdl[] = { 0x6, 0x24, 0x16, 0x1 };
	const u8 *ostdl;
	unsigned int i, nports;

	for (i = 0; i < camsv->num_subcomms; i++) {
		writel_relaxed(0xa, camsv->subcomm_base[i] + SMI_SUBCOMM_L1LEN);
		writel_relaxed(0x2146,
			       camsv->subcomm_base[i] + SMI_SUBCOMM_PREULTRA_MASK1);
		writel_relaxed(0x1, camsv->subcomm_base[i] + SMI_SUBCOMM_DUMMY);
	}

	if (!camsv->larb_base)
		return;

	if (camsv->larb_id == 13) {
		ostdl = larb13_ostdl;
		nports = ARRAY_SIZE(larb13_ostdl);
	} else {
		ostdl = larb14_ostdl;
		nports = ARRAY_SIZE(larb14_ostdl);
	}

	writel_relaxed(0x370223, camsv->larb_base + SMI_LARB_CMD_THRT_CON);
	writel_relaxed(0x370223, camsv->larb_base + INT_SMI_LARB_CMD_THRT_CON);
	writel_relaxed(0x1, camsv->larb_base + SMI_LARB_SW_FLAG);

	/*
	 * Program port OSTDL limits without touching SMI_LARB_NONSEC_CON:
	 * MT6897 hardware/TF-A defaults own MMU_EN and dual-common PATH_SEL.
	 */
	for (i = 0; i < nports; i++)
		writel_relaxed(ostdl[i],
			       camsv->larb_base + SMI_LARB_OSTDL_PORT(i));
	wmb(); /* ensure LARB OSTDL and sub-common writes finish before DMA */
}

static void camsv_hw_toggle_db(struct mtk_camsv_dev *camsv)
{
	camsv_rmw(camsv->base, CAMSVCENTRAL_MODULE_DB,
		  CAMSVCENTRAL_MODULE_DB_EN, 0);
	camsv_rmw(camsv->base, CAMSVCENTRAL_MODULE_DB,
		  CAMSVCENTRAL_MODULE_DB_EN, CAMSVCENTRAL_MODULE_DB_EN);
}

static void camsv_hw_toggle_tg_db(struct mtk_camsv_dev *camsv)
{
	camsv_rmw(camsv->base, CAMSVCENTRAL_PATH_CFG,
		  CAMSVCENTRAL_PATH_CFG_SYNC_VF_DB_DIS,
		  CAMSVCENTRAL_PATH_CFG_SYNC_VF_DB_DIS);
	camsv_rmw(camsv->base, CAMSVCENTRAL_PATH_CFG,
		  CAMSVCENTRAL_PATH_CFG_SYNC_VF_DB_DIS, 0);
}

static void camsv_hw_reset(struct mtk_camsv_dev *camsv)
{
	u32 val;
	int ret;

	writel_relaxed(0, camsv->base_dma + CAMSVDMATOP_SW_RST_CTL);
	writel_relaxed(1, camsv->base_dma + CAMSVDMATOP_SW_RST_CTL);
	wmb(); /* commit reset request */

	ret = readl_poll_timeout_atomic(camsv->base_dma + CAMSVDMATOP_SW_RST_CTL,
					val, val & BIT(1), 5, 100000);
	if (ret)
		dev_warn(camsv->dev, "DMA reset timeout (ctl=0x%08x)\n", val);

	writel_relaxed(0, camsv->base + CAMSVCENTRAL_DCM_DIS);
	writel_relaxed(0, camsv->base + CAMSVCENTRAL_SW_CTL);
	writel_relaxed(1, camsv->base + CAMSVCENTRAL_SW_CTL);
	writel_relaxed(0, camsv->base_dma + CAMSVDMATOP_SW_RST_CTL);
	writel_relaxed(0, camsv->base + CAMSVCENTRAL_SW_CTL);
	wmb(); /* commit central reset */

	if (camsv->base_scq) {
		writel_relaxed(0, camsv->base_scq + CAMSVCQTOP_SW_RST_CTL);
		writel_relaxed(1, camsv->base_scq + CAMSVCQTOP_SW_RST_CTL);
		wmb(); /* commit SCQ reset */
		readl_poll_timeout_atomic(camsv->base_scq +
					  CAMSVCQTOP_SW_RST_CTL,
					  val, val & BIT(1), 5, 50000);
		writel_relaxed(0, camsv->base_scq + CAMSVCQTOP_SW_RST_CTL);
		camsv_rmw(camsv->base_scq, CAMSVCQ_CQ_EN,
			  CAMSVCQ_CQ_RESET, CAMSVCQ_CQ_RESET);
		camsv_rmw(camsv->base_scq, CAMSVCQ_CQ_SUB_EN,
			  CAMSVCQ_CQ_SUB_RESET, CAMSVCQ_CQ_SUB_RESET);
		camsv_rmw(camsv->base_scq, CAMSVCQ_CQ_SUB_EN,
			  CAMSVCQ_CQ_SUB_RESET, 0);
		camsv_rmw(camsv->base_scq, CAMSVCQ_CQ_EN, CAMSVCQ_CQ_RESET, 0);
		wmb(); /* commit SCQ release */
	}
}

static void camsv_hw_dmao_config(struct mtk_camsv_dev *camsv)
{
	/* MT6897 CAMSV0/CAMSV1 FIFO depths: img_p1=2729, img_p2=1706, len=128/64 */
	const u32 img_p1 = 2729;
	const u32 img_p2 = 1706;
	const u32 len_p1 = 128;
	const u32 len_p2 = 64;

	writel_relaxed(BIT(31) | CAMSV_FIFO_TH(img_p1, 4, 3),
		       camsv->base_dma + CAMSVDMATOP_CON3_IMG);
	writel_relaxed(BIT(28) | CAMSV_FIFO_TH(img_p1, 2, 1),
		       camsv->base_dma + CAMSVDMATOP_CON2_IMG);
	writel_relaxed(BIT(28) | CAMSV_FIFO_TH(img_p1, 2, 1),
		       camsv->base_dma + CAMSVDMATOP_CON1_IMG);
	writel_relaxed(BIT(31) | CAMSV_FIFO_TH(img_p1, 1, 0),
		       camsv->base_dma + CAMSVDMATOP_CON4_IMG);

	writel_relaxed(BIT(31) | CAMSV_FIFO_TH(len_p1, 4, 3),
		       camsv->base_dma + CAMSVDMATOP_CON3_LEN);
	writel_relaxed(BIT(28) | CAMSV_FIFO_TH(len_p1, 2, 1),
		       camsv->base_dma + CAMSVDMATOP_CON2_LEN);
	writel_relaxed(BIT(28) | CAMSV_FIFO_TH(len_p1, 2, 1),
		       camsv->base_dma + CAMSVDMATOP_CON1_LEN);
	writel_relaxed(BIT(31) | CAMSV_FIFO_TH(len_p1, 1, 0),
		       camsv->base_dma + CAMSVDMATOP_CON4_LEN);

	writel_relaxed(BIT(31) | CAMSV_FIFO_TH(img_p2, 4, 3),
		       camsv->base_dma + CAMSVDMATOP_CON3_IMG2);
	writel_relaxed(BIT(28) | CAMSV_FIFO_TH(img_p2, 2, 1),
		       camsv->base_dma + CAMSVDMATOP_CON2_IMG2);
	writel_relaxed(BIT(28) | CAMSV_FIFO_TH(img_p2, 2, 1),
		       camsv->base_dma + CAMSVDMATOP_CON1_IMG2);
	writel_relaxed(BIT(31) | CAMSV_FIFO_TH(img_p2, 1, 0),
		       camsv->base_dma + CAMSVDMATOP_CON4_IMG2);

	writel_relaxed(BIT(31) | CAMSV_FIFO_TH(len_p2, 4, 3),
		       camsv->base_dma + CAMSVDMATOP_CON3_LEN2);
	writel_relaxed(BIT(28) | CAMSV_FIFO_TH(len_p2, 2, 1),
		       camsv->base_dma + CAMSVDMATOP_CON2_LEN2);
	writel_relaxed(BIT(28) | CAMSV_FIFO_TH(len_p2, 2, 1),
		       camsv->base_dma + CAMSVDMATOP_CON1_LEN2);
	writel_relaxed(BIT(31) | CAMSV_FIFO_TH(len_p2, 1, 0),
		       camsv->base_dma + CAMSVDMATOP_CON4_LEN2);

	writel_relaxed(0xfff, camsv->base_dma + CAMSVSTG1_EN_CTRL);
	writel_relaxed(0xfff, camsv->base_dma + CAMSVSTG1_INIT_MODE_CTRL);
	writel_relaxed(0xfff, camsv->base_dma + CAMSVSTG2_EN_CTRL);
	writel_relaxed(0xfff, camsv->base_dma + CAMSVSTG2_INIT_MODE_CTRL);
}

static void camsv_hw_enque_buf(struct mtk_camsv_dev *camsv,
			       struct mtk_camsv_buf *buf, u32 seq)
{
	writel_relaxed(seq, camsv->base + CAMSVCENTRAL_FH_SPARE_TAG1);
	writel_relaxed(lower_32_bits(buf->daddr),
		       camsv->base_dma + CAMSVDMATOP_WDMA_BASE_ADDR_IMG1);
	writel_relaxed(upper_32_bits(buf->daddr) & 0xfU,
		       camsv->base_dma + CAMSVDMATOP_WDMA_BASE_ADDR_MSB_IMG1);
	camsv_rmw(camsv->base, CAMSVCENTRAL_FBC0_TAG1,
		  CAMSVCENTRAL_FBC0_RCNT_INC, CAMSVCENTRAL_FBC0_RCNT_INC);
}

static void camsv_hw_setup(struct mtk_camsv_dev *camsv)
{
	const struct mtk_camsv_fmt_info *info = camsv->fmt_info;
	u32 width = camsv->pix_mp.width;
	u32 height = camsv->pix_mp.height;
	u32 stride = camsv->pix_mp.plane_fmt[0].bytesperline;
	u32 fmt_val, basic;

	/* Timestamp & trigger mode */
	camsv_rmw(camsv->base, CAMSVCENTRAL_TIME_STAMP_CTL,
		  CAMSVCENTRAL_TIME_STAMP_SEL | CAMSVCENTRAL_TIME_STP_EN,
		  CAMSVCENTRAL_TIME_STAMP_SEL | CAMSVCENTRAL_TIME_STP_EN);
	camsv_rmw(camsv->base, CAMSVCENTRAL_VF_CON,
		  CAMSVCENTRAL_VF_CON_SINGLE_MODE, 0);
	camsv_rmw(camsv->base, CAMSVCENTRAL_PATH_CFG,
		  CAMSVCENTRAL_PATH_CFG_SYNC_VF_DB_DIS, 0);

	camsv_hw_reset(camsv);

	/* Keep DB off while staging initial configuration */
	camsv_rmw(camsv->base, CAMSVCENTRAL_MODULE_DB,
		  CAMSVCENTRAL_MODULE_DB_EN, 0);

	/* Disable subsampling, clear TG_MODE_OFF */
	camsv_rmw(camsv->base, CAMSVCENTRAL_SEN_MODE,
		  CAMSVCENTRAL_SEN_MODE_TG_MODE_OFF |
		  CAMSVCENTRAL_SEN_MODE_CAM_SUB_EN |
		  CAMSVCENTRAL_SEN_MODE_VS_SUB_EN |
		  CAMSVCENTRAL_SEN_MODE_SOF_SUB_EN |
		  CAMSVCENTRAL_SEN_MODE_DOWN_SAMPLE_EN, 0);
	writel_relaxed(0, camsv->base + CAMSVCENTRAL_SUB_PERIOD);

	/* Group 0 owns TAG1 (bit 0) as both first and last tag */
	writel_relaxed(BIT(0), camsv->base + CAMSVCENTRAL_GROUP_TAG0);
	writel_relaxed(BIT(0), camsv->base + CAMSVCENTRAL_FIRST_TAG);
	writel_relaxed(BIT(0), camsv->base + CAMSVCENTRAL_LAST_TAG);
	writel_relaxed(0, camsv->base + CAMSVCENTRAL_DCIF_SET);
	writel_relaxed(0, camsv->base + CAMSVCENTRAL_DCIF_SEL);

	/* Grab window for TAG1 */
	writel_relaxed(width << 16, camsv->base + CAMSVCENTRAL_GRAB_PXL_TAG1);
	writel_relaxed(height << 16, camsv->base + CAMSVCENTRAL_GRAB_LIN_TAG1);

	/* Pixel format, unpack/pack mode, UFE off */
	fmt_val = (info->hw_fmt & CAMSVCENTRAL_FMT_MASK) |
		  (info->unpack ? CAMSVCENTRAL_UNPACK_MODE : 0) |
		  ((info->hw_swap << CAMSVCENTRAL_DATA_SWAP_SHIFT) &
		   CAMSVCENTRAL_DATA_SWAP_MASK);
	writel_relaxed(fmt_val, camsv->base + CAMSVCENTRAL_FORMAT_TAG1);

	/* Enable IMG1 DMA channel for TAG1 */
	writel_relaxed(BIT(0), camsv->base + CAMSVCENTRAL_DMA_EN_IMG);

	/* DMATOP FIFO thresholds & stride */
	camsv_hw_dmao_config(camsv);
	basic = readl_relaxed(camsv->base_dma + CAMSVDMATOP_WDMA_BASIC_IMG1);
	if ((basic & CAMSVDMATOP_WDMA_BURST_MASK) == 0)
		basic |= 0x10; /* 16-beat AXI burst */
	basic = (basic & ~CAMSVDMATOP_WDMA_STRIDE_MASK) |
		((stride << CAMSVDMATOP_WDMA_STRIDE_SHIFT) &
		 CAMSVDMATOP_WDMA_STRIDE_MASK);
	writel_relaxed(basic, camsv->base_dma + CAMSVDMATOP_WDMA_BASIC_IMG1);

	/* FBC reset then enable on TAG1 */
	writel_relaxed(0, camsv->base + CAMSVCENTRAL_FBC0_TAG1);
	writel_relaxed(CAMSVCENTRAL_FBC0_EN,
		       camsv->base + CAMSVCENTRAL_FBC0_TAG1);

	/* Interrupt enables: group 0 done, TAG1 SOF, TAG1 errors + SRAM full */
	camsv_rmw(camsv->base, CAMSVCENTRAL_ERR_CTL,
		  CAMSVCENTRAL_ERR_CTL_GRAB_ERR_EN,
		  CAMSVCENTRAL_ERR_CTL_GRAB_ERR_EN);
	writel_relaxed(CAMSVCENTRAL_GP_PASS1_DONE_0_ST |
		       CAMSVCENTRAL_SW_GP_PASS1_DONE_0_ST,
		       camsv->base + CAMSVCENTRAL_DONE_STATUS_EN);
	writel_relaxed(CAMSVCENTRAL_DMA_SRAM_FULL_ST |
		       CAMSVCENTRAL_GRAB_ERR_TAG1 |
		       CAMSVCENTRAL_OVRUN_ERR_TAG1 |
		       CAMSVCENTRAL_DB_LOAD_ERR_TAG1,
		       camsv->base + CAMSVCENTRAL_ERR_STATUS_EN);
	writel_relaxed(CAMSVCENTRAL_SOF_TAG1_ST,
		       camsv->base + CAMSVCENTRAL_SOF_STATUS_EN);
}

static void camsv_hw_enable(struct mtk_camsv_dev *camsv)
{
	camsv_hw_toggle_db(camsv);
	camsv_hw_toggle_tg_db(camsv);

	camsv_rmw(camsv->base, CAMSVCENTRAL_SEN_MODE,
		  CAMSVCENTRAL_SEN_MODE_CMOS_EN, CAMSVCENTRAL_SEN_MODE_CMOS_EN);
	camsv_rmw(camsv->base, CAMSVCENTRAL_VF_CON,
		  CAMSVCENTRAL_VF_CON_VFDATA_EN, CAMSVCENTRAL_VF_CON_VFDATA_EN);
	wmb(); /* ensure VF enable is posted before sensor streams */
}

static void camsv_hw_disable(struct mtk_camsv_dev *camsv)
{
	unsigned int i;

	writel_relaxed(1, camsv->base + CAMSVCENTRAL_DCM_DIS);
	writel_relaxed(0, camsv->base + CAMSVCENTRAL_DONE_STATUS_EN);
	writel_relaxed(0, camsv->base + CAMSVCENTRAL_ERR_STATUS_EN);
	writel_relaxed(0, camsv->base + CAMSVCENTRAL_SOF_STATUS_EN);

	for (i = 0; i < 8; i++) {
		writel_relaxed(0, camsv->base_inner +
			       CAMSVCENTRAL_GRAB_PXL_TAG1 +
			       CAMSVCENTRAL_TAG_STRIDE * i);
		writel_relaxed(0, camsv->base_inner +
			       CAMSVCENTRAL_GRAB_LIN_TAG1 +
			       CAMSVCENTRAL_TAG_STRIDE * i);
	}

	camsv_rmw(camsv->base, CAMSVCENTRAL_SEN_MODE,
		  CAMSVCENTRAL_SEN_MODE_TG_MODE_OFF,
		  CAMSVCENTRAL_SEN_MODE_TG_MODE_OFF);
	camsv_rmw(camsv->base, CAMSVCENTRAL_VF_CON,
		  CAMSVCENTRAL_VF_CON_VFDATA_EN, 0);
	camsv_hw_toggle_tg_db(camsv);
	camsv_rmw(camsv->base, CAMSVCENTRAL_SEN_MODE,
		  CAMSVCENTRAL_SEN_MODE_CMOS_EN, 0);

	camsv_hw_reset(camsv);
	writel_relaxed(0, camsv->base + CAMSVCENTRAL_DMA_EN_IMG);
	writel_relaxed(0, camsv->base + CAMSVCENTRAL_DCIF_SET);
	writel_relaxed(0, camsv->base + CAMSVCENTRAL_DCIF_SEL);
	writel_relaxed(0, camsv->base + CAMSVCENTRAL_FBC0_TAG1);
	camsv_hw_toggle_db(camsv);
}

/* -----------------------------------------------------------------------------
 * IRQ Handlers
 */

static void camsv_stage_next_locked(struct mtk_camsv_dev *camsv)
{
	struct mtk_camsv_buf *next;

	if (camsv->buf_staged || list_empty(&camsv->buf_list))
		return;

	next = list_first_entry(&camsv->buf_list, struct mtk_camsv_buf, list);
	list_del_init(&next->list);
	camsv->buf_staged = next;
	camsv_hw_enque_buf(camsv, next, camsv->enque_seq++);
}

static void camsv_complete_buf_locked(struct mtk_camsv_dev *camsv,
				      struct mtk_camsv_buf *buf)
{
	buf->vb.vb2_buf.timestamp = ktime_get_ns();
	buf->vb.sequence = camsv->sequence++;
	buf->vb.field = V4L2_FIELD_NONE;
	vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
}

static irqreturn_t camsv_irq_done(int irq, void *data)
{
	struct mtk_camsv_dev *camsv = data;
	struct mtk_camsv_buf *done_buf = NULL;
	unsigned long flags;
	u32 status;

	status = readl_relaxed(camsv->base + CAMSVCENTRAL_DONE_STATUS);
	if (!(status & (CAMSVCENTRAL_GP_PASS1_DONE_0_ST |
			CAMSVCENTRAL_SW_GP_PASS1_DONE_0_ST)))
		return IRQ_HANDLED;

	spin_lock_irqsave(&camsv->irq_lock, flags);
	camsv->done_count++;
	if (camsv->buf_completing) {
		done_buf = camsv->buf_completing;
		camsv->buf_completing = NULL;
	} else if (camsv->buf_active) {
		done_buf = camsv->buf_active;
		camsv->buf_active = NULL;
	}
	if (done_buf)
		camsv_complete_buf_locked(camsv, done_buf);
	/* Only fill the outer slot if nothing is already staged for next SOF */
	if (!camsv->buf_staged)
		camsv_stage_next_locked(camsv);
	spin_unlock_irqrestore(&camsv->irq_lock, flags);

	return IRQ_HANDLED;
}

static irqreturn_t camsv_irq_sof(int irq, void *data)
{
	struct mtk_camsv_dev *camsv = data;
	unsigned long flags;
	u32 status;

	status = readl_relaxed(camsv->base + CAMSVCENTRAL_SOF_STATUS);
	readl_relaxed(camsv->base + CAMSVCENTRAL_CHANNEL_STATUS);
	if (!(status & CAMSVCENTRAL_SOF_TAG1_ST))
		return IRQ_HANDLED;

	spin_lock_irqsave(&camsv->irq_lock, flags);
	camsv->sof_count++;
	/*
	 * Hardware just latched the outer WDMA address (buf_staged) into inner
	 * for the frame starting now. Promote buf_staged -> buf_active and
	 * stage the following buffer into outer while DB=1 protects inner.
	 */
	if (camsv->buf_completing) {
		camsv_complete_buf_locked(camsv, camsv->buf_completing);
		camsv->buf_completing = NULL;
	}
	if (camsv->buf_active) {
		camsv->buf_completing = camsv->buf_active;
		camsv->buf_active = NULL;
	}
	if (camsv->buf_staged) {
		camsv->buf_active = camsv->buf_staged;
		camsv->buf_staged = NULL;
	}
	camsv_stage_next_locked(camsv);
	spin_unlock_irqrestore(&camsv->irq_lock, flags);

	return IRQ_HANDLED;
}

static irqreturn_t camsv_irq_err(int irq, void *data)
{
	struct mtk_camsv_dev *camsv = data;
	u32 err_st, frm_st, frm_st_r, fbc1, dma_dbg;

	err_st = readl_relaxed(camsv->base_inner + CAMSVCENTRAL_ERR_STATUS);
	if (!err_st)
		err_st = readl_relaxed(camsv->base + CAMSVCENTRAL_ERR_STATUS);

	camsv->err_count++;
	frm_st = readl_relaxed(camsv->base_inner + CAMSVCENTRAL_FRMSIZE_ST);
	frm_st_r = readl_relaxed(camsv->base_inner + CAMSVCENTRAL_FRMSIZE_ST_R);
	fbc1 = readl_relaxed(camsv->base_inner + CAMSVCENTRAL_FBC1_TAG1);
	writel_relaxed(0x0001010b,
		       camsv->base_dma + CAMSVDMATOP_DMA_DEBUG_SEL);
	dma_dbg = readl_relaxed(camsv->base_dma + CAMSVDMATOP_DMA_DEBUG_PORT);

	dev_warn_ratelimited(camsv->dev,
			     "camsv%u err=0x%08x frm=0x%08x/0x%08x fbc1=0x%08x dma_dbg=0x%08x (sof=%u done=%u)\n",
			     camsv->camsv_id, err_st, frm_st, frm_st_r, fbc1,
			     dma_dbg, camsv->sof_count, camsv->done_count);

	return IRQ_HANDLED;
}

/* -----------------------------------------------------------------------------
 * VB2 Queue Operations
 */

static void camsv_return_all_buffers(struct mtk_camsv_dev *camsv,
				     enum vb2_buffer_state state)
{
	struct mtk_camsv_buf *buf, *tmp;
	unsigned long flags;

	spin_lock_irqsave(&camsv->irq_lock, flags);
	if (camsv->buf_completing) {
		vb2_buffer_done(&camsv->buf_completing->vb.vb2_buf, state);
		camsv->buf_completing = NULL;
	}
	if (camsv->buf_active) {
		vb2_buffer_done(&camsv->buf_active->vb.vb2_buf, state);
		camsv->buf_active = NULL;
	}
	if (camsv->buf_staged) {
		vb2_buffer_done(&camsv->buf_staged->vb.vb2_buf, state);
		camsv->buf_staged = NULL;
	}
	list_for_each_entry_safe(buf, tmp, &camsv->buf_list, list) {
		list_del_init(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
	spin_unlock_irqrestore(&camsv->irq_lock, flags);
}

static int camsv_vb2_queue_setup(struct vb2_queue *vq,
				 unsigned int *num_buffers,
				 unsigned int *num_planes,
				 unsigned int sizes[],
				 struct device *alloc_devs[])
{
	struct mtk_camsv_dev *camsv = vb2_get_drv_priv(vq);
	u32 size = camsv->pix_mp.plane_fmt[0].sizeimage;

	if (*num_planes) {
		if (*num_planes != 1 || sizes[0] < size)
			return -EINVAL;
		return 0;
	}

	*num_planes = 1;
	sizes[0] = size;
	return 0;
}

static int camsv_vb2_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_camsv_dev *camsv = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_camsv_buf *buf = vb_to_camsv_buf(vb);
	u32 size = camsv->pix_mp.plane_fmt[0].sizeimage;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, size);
	buf->daddr = vb2_dma_contig_plane_dma_addr(vb, 0);
	return 0;
}

static void camsv_vb2_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_camsv_dev *camsv = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_camsv_buf *buf = vb_to_camsv_buf(vb);
	unsigned long flags;

	spin_lock_irqsave(&camsv->irq_lock, flags);
	list_add_tail(&buf->list, &camsv->buf_list);
	if (camsv->streaming)
		camsv_stage_next_locked(camsv);
	spin_unlock_irqrestore(&camsv->irq_lock, flags);
}

static int camsv_verify_format(struct mtk_camsv_dev *camsv)
{
	if (camsv->fmt_info->mbus_code != camsv->sd_fmt.code ||
	    camsv->pix_mp.width != camsv->sd_fmt.width ||
	    camsv->pix_mp.height != camsv->sd_fmt.height) {
		dev_err(camsv->dev,
			"format mismatch: subdev 0x%04x %ux%u vs video 0x%04x %ux%u\n",
			camsv->sd_fmt.code, camsv->sd_fmt.width,
			camsv->sd_fmt.height, camsv->fmt_info->mbus_code,
			camsv->pix_mp.width, camsv->pix_mp.height);
		return -EPIPE;
	}

	return 0;
}

static int camsv_vb2_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct mtk_camsv_dev *camsv = vb2_get_drv_priv(vq);
	struct media_pad *remote;
	dma_addr_t buf0_daddr = 0;
	unsigned long flags;
	int ret;

	mutex_lock(&camsv->op_lock);

	ret = camsv_verify_format(camsv);
	if (ret)
		goto err_unlock;

	remote = media_pad_remote_pad_first(&camsv->sd_pads[MTK_CAMSV_PAD_SINK]);
	if (!remote || !is_media_entity_v4l2_subdev(remote->entity)) {
		dev_err(camsv->dev, "no SENINF subdev linked to camsv%u\n",
			camsv->camsv_id);
		ret = -ENOLINK;
		goto err_unlock;
	}
	camsv->seninf_sd = media_entity_to_v4l2_subdev(remote->entity);

	if (camsv->vmm_supply) {
		ret = regulator_enable(camsv->vmm_supply);
		if (ret) {
			dev_err(camsv->dev, "failed to enable vmm supply: %d\n",
				ret);
			goto err_unlock;
		}
	}

	ret = pm_runtime_resume_and_get(camsv->dev);
	if (ret < 0) {
		dev_err(camsv->dev, "failed to resume camsv power domain: %d\n",
			ret);
		goto err_vmm;
	}

	ret = clk_bulk_prepare_enable(camsv->num_clks, camsv->clks);
	if (ret) {
		dev_err(camsv->dev, "failed to enable camsv clocks: %d\n", ret);
		goto err_pm;
	}

	camsv->pixel_mode = (camsv->pix_mp.width % 8 == 0) ? 3 : 2;
	mtk_seninf7sp_set_target_cammux(camsv->seninf_sd, camsv->cammux_id,
					camsv->pixel_mode);

	camsv_setup_smi(camsv);
	camsv_hw_setup(camsv);

	spin_lock_irqsave(&camsv->irq_lock, flags);
	camsv->sequence = 0;
	camsv->enque_seq = 0;
	camsv->sof_count = 0;
	camsv->done_count = 0;
	camsv->err_count = 0;
	camsv->buf_active = NULL;
	camsv->buf_staged = NULL;
	camsv->buf_completing = NULL;
	/*
	 * Stage exactly one initial buffer while DB=0 so camsv_hw_enable()
	 * latches buf0 for the first frame without overwriting it with buf1.
	 */
	camsv_stage_next_locked(camsv);
	if (camsv->buf_staged)
		buf0_daddr = camsv->buf_staged->daddr;
	camsv->streaming = true;
	spin_unlock_irqrestore(&camsv->irq_lock, flags);

	dev_info(camsv->dev,
		 "camsv%u: stream on %ux%u fourcc=%p4cc stride=%u buf0=%pad\n",
		 camsv->camsv_id + 1, camsv->pix_mp.width, camsv->pix_mp.height,
		 &camsv->pix_mp.pixelformat,
		 camsv->pix_mp.plane_fmt[0].bytesperline, &buf0_daddr);

	camsv_hw_enable(camsv);

	ret = video_device_pipeline_start(&camsv->vdev, &camsv->pipe);
	if (ret) {
		dev_err(camsv->dev, "pipeline start failed: %d\n", ret);
		goto err_hw;
	}

	ret = v4l2_subdev_call(camsv->seninf_sd, video, s_stream, 1);
	if (ret) {
		dev_err(camsv->dev, "seninf stream on failed: %d\n", ret);
		goto err_pipe;
	}

	mutex_unlock(&camsv->op_lock);
	return 0;

err_pipe:
	video_device_pipeline_stop(&camsv->vdev);
err_hw:
	camsv->streaming = false;
	camsv_hw_disable(camsv);
	clk_bulk_disable_unprepare(camsv->num_clks, camsv->clks);
err_pm:
	pm_runtime_put_sync(camsv->dev);
err_vmm:
	if (camsv->vmm_supply)
		regulator_disable(camsv->vmm_supply);
err_unlock:
	mutex_unlock(&camsv->op_lock);
	camsv_return_all_buffers(camsv, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void camsv_vb2_stop_streaming(struct vb2_queue *vq)
{
	struct mtk_camsv_dev *camsv = vb2_get_drv_priv(vq);

	mutex_lock(&camsv->op_lock);

	if (camsv->seninf_sd)
		v4l2_subdev_call(camsv->seninf_sd, video, s_stream, 0);

	video_device_pipeline_stop(&camsv->vdev);
	camsv->streaming = false;
	camsv_hw_disable(camsv);

	if (camsv->irq_done > 0)
		synchronize_irq(camsv->irq_done);
	if (camsv->irq_sof > 0)
		synchronize_irq(camsv->irq_sof);
	if (camsv->irq_err > 0)
		synchronize_irq(camsv->irq_err);

	camsv_return_all_buffers(camsv, VB2_BUF_STATE_ERROR);

	clk_bulk_disable_unprepare(camsv->num_clks, camsv->clks);
	pm_runtime_put_sync(camsv->dev);
	if (camsv->vmm_supply)
		regulator_disable(camsv->vmm_supply);

	mutex_unlock(&camsv->op_lock);
}

static const struct vb2_ops camsv_vb2_ops = {
	.queue_setup = camsv_vb2_queue_setup,
	.buf_prepare = camsv_vb2_buf_prepare,
	.buf_queue = camsv_vb2_buf_queue,
	.start_streaming = camsv_vb2_start_streaming,
	.stop_streaming = camsv_vb2_stop_streaming,
};

/* -----------------------------------------------------------------------------
 * V4L2 Video Node IOCTLs
 */

static int camsv_vidioc_querycap(struct file *file, void *fh,
				 struct v4l2_capability *cap)
{
	struct mtk_camsv_dev *camsv = video_drvdata(file);

	strscpy(cap->driver, MTK_ISP7SP_MEDIA_DRIVER, sizeof(cap->driver));
	strscpy(cap->card, camsv->vdev.name, sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(camsv->dev));
	return 0;
}

static int camsv_vidioc_enum_fmt(struct file *file, void *fh,
				 struct v4l2_fmtdesc *f)
{
	const struct mtk_camsv_fmt_info *info;

	if (f->mbus_code) {
		info = camsv_find_code(f->mbus_code, f->index);
		if (!info)
			return -EINVAL;
		f->pixelformat = info->fourcc;
		return 0;
	}

	if (f->index >= ARRAY_SIZE(camsv_formats))
		return -EINVAL;

	f->pixelformat = camsv_formats[f->index].fourcc;
	return 0;
}

static int camsv_vidioc_g_fmt(struct file *file, void *fh,
			      struct v4l2_format *f)
{
	struct mtk_camsv_dev *camsv = video_drvdata(file);

	f->fmt.pix_mp = camsv->pix_mp;
	return 0;
}

static int camsv_vidioc_try_fmt(struct file *file, void *fh,
				struct v4l2_format *f)
{
	const struct mtk_camsv_fmt_info *info =
		camsv_find_fourcc(f->fmt.pix_mp.pixelformat);

	camsv_calc_pix_mp(info, &f->fmt.pix_mp);
	return 0;
}

static int camsv_vidioc_s_fmt(struct file *file, void *fh,
			      struct v4l2_format *f)
{
	struct mtk_camsv_dev *camsv = video_drvdata(file);
	const struct mtk_camsv_fmt_info *info;

	if (vb2_is_busy(&camsv->vbq))
		return -EBUSY;

	info = camsv_find_fourcc(f->fmt.pix_mp.pixelformat);
	camsv_calc_pix_mp(info, &f->fmt.pix_mp);
	camsv->fmt_info = info;
	camsv->pix_mp = f->fmt.pix_mp;
	return 0;
}

static const struct v4l2_ioctl_ops camsv_ioctl_ops = {
	.vidioc_querycap = camsv_vidioc_querycap,
	.vidioc_enum_fmt_vid_cap = camsv_vidioc_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane = camsv_vidioc_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane = camsv_vidioc_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane = camsv_vidioc_s_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations camsv_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

/* -----------------------------------------------------------------------------
 * CAMSV Subdev Operations
 */

static int camsv_sd_enum_mbus_code(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index >= ARRAY_SIZE(camsv_mbus_codes))
		return -EINVAL;

	code->code = camsv_mbus_codes[code->index];
	return 0;
}

static int camsv_sd_get_fmt(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *sd_state,
			    struct v4l2_subdev_format *fmt)
{
	struct mtk_camsv_dev *camsv = sd_to_camsv(sd);
	struct v4l2_mbus_framefmt *mf;

	if (fmt->pad >= MTK_CAMSV_NUM_PADS)
		return -EINVAL;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
		mf = v4l2_subdev_state_get_format(sd_state, fmt->pad);
		if (!mf)
			return -EINVAL;
		fmt->format = *mf;
		return 0;
	}

	fmt->format = camsv->sd_fmt;
	return 0;
}

static void camsv_sync_subdev_state(struct v4l2_subdev_state *sd_state,
				    const struct v4l2_mbus_framefmt *fmt)
{
	struct v4l2_mbus_framefmt *mf;

	if (!sd_state)
		return;

	mf = v4l2_subdev_state_get_format(sd_state, MTK_CAMSV_PAD_SINK);
	if (mf)
		*mf = *fmt;
	mf = v4l2_subdev_state_get_format(sd_state, MTK_CAMSV_PAD_SRC);
	if (mf)
		*mf = *fmt;
}

void mtk_camsv7sp_sync_format(struct mtk_camsv_dev *camsv,
			      const struct v4l2_mbus_framefmt *fmt)
{
	struct v4l2_subdev_state *sd_state;
	const struct mtk_camsv_fmt_info *info;
	struct v4l2_mbus_framefmt new_fmt = *fmt;
	unsigned int i;
	bool valid = false;

	for (i = 0; i < ARRAY_SIZE(camsv_mbus_codes); i++) {
		if (camsv_mbus_codes[i] == new_fmt.code) {
			valid = true;
			break;
		}
	}
	if (!valid)
		new_fmt.code = MEDIA_BUS_FMT_SGRBG10_1X10;

	new_fmt.width = clamp_t(u32, new_fmt.width,
				MTK_ISP7SP_MIN_WIDTH, MTK_ISP7SP_MAX_WIDTH);
	new_fmt.height = clamp_t(u32, new_fmt.height,
				 MTK_ISP7SP_MIN_HEIGHT, MTK_ISP7SP_MAX_HEIGHT);
	new_fmt.field = V4L2_FIELD_NONE;
	new_fmt.colorspace = V4L2_COLORSPACE_RAW;

	info = camsv_find_code(new_fmt.code, 0);
	if (!info)
		info = &camsv_formats[0];

	mutex_lock(&camsv->lock);
	if (vb2_is_busy(&camsv->vbq)) {
		mutex_unlock(&camsv->lock);
		return;
	}

	camsv->sd_fmt = new_fmt;
	camsv->fmt_info = info;
	camsv->pix_mp.width = new_fmt.width;
	camsv->pix_mp.height = new_fmt.height;
	camsv->pix_mp.plane_fmt[0].bytesperline = 0;
	camsv_calc_pix_mp(info, &camsv->pix_mp);
	mutex_unlock(&camsv->lock);

	sd_state = v4l2_subdev_lock_and_get_active_state(&camsv->sd);
	if (sd_state) {
		camsv_sync_subdev_state(sd_state, &new_fmt);
		v4l2_subdev_unlock_state(sd_state);
	}
}

static int camsv_sd_set_fmt(struct v4l2_subdev *sd,
			    const struct v4l2_subdev_client_info *ci,
			    struct v4l2_subdev_state *sd_state,
			    struct v4l2_subdev_format *fmt)
{
	struct mtk_camsv_dev *camsv = sd_to_camsv(sd);
	unsigned int i;
	bool valid = false;

	if (fmt->pad >= MTK_CAMSV_NUM_PADS)
		return -EINVAL;

	if (fmt->pad == MTK_CAMSV_PAD_SRC)
		return camsv_sd_get_fmt(sd, sd_state, fmt);

	for (i = 0; i < ARRAY_SIZE(camsv_mbus_codes); i++) {
		if (camsv_mbus_codes[i] == fmt->format.code) {
			valid = true;
			break;
		}
	}
	if (!valid)
		fmt->format.code = MEDIA_BUS_FMT_SGRBG10_1X10;

	fmt->format.width = clamp_t(u32, fmt->format.width,
				    MTK_ISP7SP_MIN_WIDTH, MTK_ISP7SP_MAX_WIDTH);
	fmt->format.height = clamp_t(u32, fmt->format.height,
				     MTK_ISP7SP_MIN_HEIGHT,
				     MTK_ISP7SP_MAX_HEIGHT);
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;

	camsv_sync_subdev_state(sd_state, &fmt->format);
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	camsv->sd_fmt = fmt->format;
	return 0;
}

static int camsv_sd_init_state(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *sd_state)
{
	static const struct v4l2_mbus_framefmt def_fmt = {
		.width = MTK_ISP7SP_DEF_WIDTH,
		.height = MTK_ISP7SP_DEF_HEIGHT,
		.code = MEDIA_BUS_FMT_SGRBG10_1X10,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
	};
	unsigned int i;

	for (i = 0; i < MTK_CAMSV_NUM_PADS; i++) {
		struct v4l2_mbus_framefmt *mf =
			v4l2_subdev_state_get_format(sd_state, i);

		if (mf)
			*mf = def_fmt;
	}

	return 0;
}

static const struct v4l2_subdev_pad_ops camsv_sd_pad_ops = {
	.enum_mbus_code = camsv_sd_enum_mbus_code,
	.get_fmt = camsv_sd_get_fmt,
	.set_fmt = camsv_sd_set_fmt,
	.link_validate = v4l2_subdev_link_validate_default,
};

static const struct v4l2_subdev_ops camsv_sd_ops = {
	.pad = &camsv_sd_pad_ops,
};

static const struct v4l2_subdev_internal_ops camsv_sd_internal_ops = {
	.init_state = camsv_sd_init_state,
};

static const struct media_entity_operations camsv_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

/* -----------------------------------------------------------------------------
 * Component Bind / Unbind & Platform Probe
 */

static int camsv_comp_bind(struct device *dev, struct device *master,
			   void *data)
{
	struct mtk_seninf_core *core = data;
	struct mtk_camsv_dev *camsv = dev_get_drvdata(dev);
	struct v4l2_device *v4l2_dev = &core->v4l2_dev;
	struct v4l2_subdev *sd = &camsv->sd;
	struct video_device *vdev = &camsv->vdev;
	struct vb2_queue *vq = &camsv->vbq;
	struct device_node *ep = NULL;
	unsigned int i;
	int ret;

	camsv->seninf_core = core;

	/* Initialize default formats */
	camsv->sd_fmt.width = MTK_ISP7SP_DEF_WIDTH;
	camsv->sd_fmt.height = MTK_ISP7SP_DEF_HEIGHT;
	camsv->sd_fmt.code = MEDIA_BUS_FMT_SGRBG10_1X10;
	camsv->sd_fmt.field = V4L2_FIELD_NONE;
	camsv->sd_fmt.colorspace = V4L2_COLORSPACE_RAW;

	camsv->fmt_info = &camsv_formats[0];
	camsv->pix_mp.width = MTK_ISP7SP_DEF_WIDTH;
	camsv->pix_mp.height = MTK_ISP7SP_DEF_HEIGHT;
	camsv_calc_pix_mp(camsv->fmt_info, &camsv->pix_mp);

	/* Register CAMSV subdev */
	v4l2_subdev_init(sd, &camsv_sd_ops);
	sd->owner = THIS_MODULE;
	sd->dev = dev;
	sd->flags = V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->entity.function = MEDIA_ENT_F_PROC_VIDEO_PIXEL_FORMATTER;
	sd->entity.ops = &camsv_entity_ops;
	sd->internal_ops = &camsv_sd_internal_ops;
	snprintf(sd->name, sizeof(sd->name), "camsv%u", camsv->camsv_id + 1);
	v4l2_set_subdevdata(sd, camsv);

	camsv->sd_pads[MTK_CAMSV_PAD_SINK].flags = MEDIA_PAD_FL_SINK;
	camsv->sd_pads[MTK_CAMSV_PAD_SRC].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sd->entity, MTK_CAMSV_NUM_PADS,
				     camsv->sd_pads);
	if (ret)
		return ret;

	ret = v4l2_subdev_init_finalize(sd);
	if (ret)
		goto err_sd_entity;

	ret = v4l2_device_register_subdev(v4l2_dev, sd);
	if (ret)
		goto err_sd_cleanup;

	/* Initialize vb2 queue */
	vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	vq->io_modes = VB2_MMAP | VB2_DMABUF;
	vq->drv_priv = camsv;
	vq->buf_struct_size = sizeof(struct mtk_camsv_buf);
	vq->ops = &camsv_vb2_ops;
	vq->mem_ops = &vb2_dma_contig_memops;
	vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	vq->lock = &camsv->lock;
	vq->dev = dev;
	vq->min_queued_buffers = 1;
	vq->allow_cache_hints = 1;

	ret = vb2_queue_init(vq);
	if (ret)
		goto err_sd_unreg;

	/* Register capture video device */
	snprintf(vdev->name, sizeof(vdev->name), "camsv%u-video",
		 camsv->camsv_id + 1);
	vdev->v4l2_dev = v4l2_dev;
	vdev->queue = vq;
	vdev->fops = &camsv_fops;
	vdev->ioctl_ops = &camsv_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &camsv->lock;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE_MPLANE | V4L2_CAP_STREAMING |
			    V4L2_CAP_IO_MC;
	video_set_drvdata(vdev, camsv);

	camsv->vdev_pad.flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&vdev->entity, 1, &camsv->vdev_pad);
	if (ret)
		goto err_vb2;

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_vdev_entity;

	ret = media_create_pad_link(&sd->entity, MTK_CAMSV_PAD_SRC,
				    &vdev->entity, 0,
				    MEDIA_LNK_FL_IMMUTABLE |
				    MEDIA_LNK_FL_ENABLED);
	if (ret)
		goto err_vdev_unreg;

	/* Link remote SENINF CSI port -> CAMSV sink and sync initial format */
	for_each_endpoint_of_node(dev->of_node, ep) {
		struct device_node *remote_np;
		struct mtk_seninf_port *port;
		struct v4l2_mbus_framefmt port_fmt;

		remote_np = of_graph_get_remote_port_parent(ep);
		if (!remote_np)
			continue;
		port = mtk_seninf7sp_find_port(core, remote_np);
		of_node_put(remote_np);
		if (!port)
			continue;

		ret = media_create_pad_link(&port->sd.entity,
					    MTK_SENINF_PAD_SRC,
					    &sd->entity, MTK_CAMSV_PAD_SINK,
					    MEDIA_LNK_FL_ENABLED);
		if (ret) {
			of_node_put(ep);
			goto err_clear_links;
		}

		mutex_lock(&core->sync_lock);
		port->camsv = camsv;
		if (camsv->camsv_id < MTK_CAMSV_MAX_DEVS)
			core->camsvs[camsv->camsv_id] = camsv;
		mutex_lock(&port->lock);
		port_fmt = port->fmt;
		mutex_unlock(&port->lock);
		mtk_camsv7sp_sync_format(camsv, &port_fmt);
		mutex_unlock(&core->sync_lock);
	}

	dev_info(dev, "bound %s (cammux=%u, larb=%u, iommu=%s, %ux%u code=0x%04x)\n",
		 sd->name, camsv->cammux_id, camsv->larb_id,
		 iommu_get_domain_for_dev(dev) ? "yes" : "no",
		 camsv->sd_fmt.width, camsv->sd_fmt.height, camsv->sd_fmt.code);
	return 0;

err_clear_links:
	mutex_lock(&core->sync_lock);
	if (camsv->camsv_id < MTK_CAMSV_MAX_DEVS &&
	    core->camsvs[camsv->camsv_id] == camsv)
		core->camsvs[camsv->camsv_id] = NULL;
	for (i = 0; i < core->num_ports; i++) {
		if (core->ports[i].camsv == camsv)
			core->ports[i].camsv = NULL;
	}
	mutex_unlock(&core->sync_lock);
err_vdev_unreg:
	video_unregister_device(vdev);
err_vdev_entity:
	media_entity_cleanup(&vdev->entity);
err_vb2:
	vb2_queue_release(vq);
err_sd_unreg:
	v4l2_device_unregister_subdev(sd);
err_sd_cleanup:
	v4l2_subdev_cleanup(sd);
err_sd_entity:
	media_entity_cleanup(&sd->entity);
	return ret;
}

static void camsv_comp_unbind(struct device *dev, struct device *master,
			      void *data)
{
	struct mtk_seninf_core *core = data;
	struct mtk_camsv_dev *camsv = dev_get_drvdata(dev);
	unsigned int i;

	mutex_lock(&core->sync_lock);
	if (camsv->camsv_id < MTK_CAMSV_MAX_DEVS &&
	    core->camsvs[camsv->camsv_id] == camsv)
		core->camsvs[camsv->camsv_id] = NULL;
	for (i = 0; i < core->num_ports; i++) {
		if (core->ports[i].camsv == camsv)
			core->ports[i].camsv = NULL;
	}
	mutex_unlock(&core->sync_lock);

	video_unregister_device(&camsv->vdev);
	media_entity_cleanup(&camsv->vdev.entity);
	vb2_queue_release(&camsv->vbq);
	v4l2_device_unregister_subdev(&camsv->sd);
	v4l2_subdev_cleanup(&camsv->sd);
	media_entity_cleanup(&camsv->sd.entity);
}

static const struct component_ops camsv_comp_ops = {
	.bind = camsv_comp_bind,
	.unbind = camsv_comp_unbind,
};

static int camsv_probe(struct platform_device *pdev)
{
	static const char *const subcomm_names[] = {
		"smi-subcomm0", "smi-subcomm1", "smi-subcomm2",
	};
	struct device *dev = &pdev->dev;
	struct mtk_camsv_dev *camsv;
	struct resource *res;
	unsigned int i;
	int ret;

	camsv = devm_kzalloc(dev, sizeof(*camsv), GFP_KERNEL);
	if (!camsv)
		return -ENOMEM;

	camsv->dev = dev;
	mutex_init(&camsv->lock);
	mutex_init(&camsv->op_lock);
	spin_lock_init(&camsv->irq_lock);
	INIT_LIST_HEAD(&camsv->buf_list);
	platform_set_drvdata(pdev, camsv);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set 34-bit DMA mask\n");

	ret = of_property_read_u32(dev->of_node, "mediatek,camsv-id",
				   &camsv->camsv_id);
	if (ret)
		return dev_err_probe(dev, ret, "missing mediatek,camsv-id\n");

	ret = of_property_read_u32(dev->of_node, "mediatek,cammux-id",
				   &camsv->cammux_id);
	if (ret)
		return dev_err_probe(dev, ret, "missing mediatek,cammux-id\n");

	camsv->larb_id = (camsv->camsv_id == 0) ? 14 : 13;

	camsv->base = devm_platform_ioremap_resource_byname(pdev, "base");
	if (IS_ERR(camsv->base))
		return PTR_ERR(camsv->base);

	camsv->base_dma = devm_platform_ioremap_resource_byname(pdev, "dma");
	if (IS_ERR(camsv->base_dma))
		return PTR_ERR(camsv->base_dma);

	camsv->base_inner = devm_platform_ioremap_resource_byname(pdev, "inner");
	if (IS_ERR(camsv->base_inner))
		return PTR_ERR(camsv->base_inner);

	camsv->base_dma_inner =
		devm_platform_ioremap_resource_byname(pdev, "dma-inner");
	if (IS_ERR(camsv->base_dma_inner))
		return PTR_ERR(camsv->base_dma_inner);

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "scq");
	if (res) {
		camsv->base_scq = devm_ioremap_resource(dev, res);
		if (IS_ERR(camsv->base_scq))
			return PTR_ERR(camsv->base_scq);
	}

	/* Optional direct SMI LARB and sub-common windows (shared via ioremap) */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "smi-larb");
	if (res) {
		camsv->larb_base = devm_ioremap(dev, res->start,
						resource_size(res));
		if (!camsv->larb_base)
			return -ENOMEM;
	}

	for (i = 0; i < ARRAY_SIZE(subcomm_names); i++) {
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM,
						   subcomm_names[i]);
		if (!res)
			continue;
		camsv->subcomm_base[camsv->num_subcomms] =
			devm_ioremap(dev, res->start, resource_size(res));
		if (!camsv->subcomm_base[camsv->num_subcomms])
			return -ENOMEM;
		camsv->num_subcomms++;
	}

	camsv->vmm_supply = devm_regulator_get_optional(dev, "vmm");
	if (IS_ERR(camsv->vmm_supply)) {
		if (PTR_ERR(camsv->vmm_supply) == -ENODEV)
			camsv->vmm_supply = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(camsv->vmm_supply),
					     "failed to get vmm supply\n");
	}

	camsv->num_clks = devm_clk_bulk_get_all(dev, &camsv->clks);
	if (camsv->num_clks < 0)
		return dev_err_probe(dev, camsv->num_clks,
				     "failed to get camsv clocks\n");

	camsv->irq_done = platform_get_irq_byname(pdev, "done");
	if (camsv->irq_done < 0)
		return camsv->irq_done;
	ret = devm_request_irq(dev, camsv->irq_done, camsv_irq_done, 0,
			       dev_name(dev), camsv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request done irq\n");

	camsv->irq_err = platform_get_irq_byname(pdev, "err");
	if (camsv->irq_err < 0)
		return camsv->irq_err;
	ret = devm_request_irq(dev, camsv->irq_err, camsv_irq_err, 0,
			       dev_name(dev), camsv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request err irq\n");

	camsv->irq_sof = platform_get_irq_byname(pdev, "sof");
	if (camsv->irq_sof < 0)
		return camsv->irq_sof;
	ret = devm_request_irq(dev, camsv->irq_sof, camsv_irq_sof, 0,
			       dev_name(dev), camsv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request sof irq\n");

	pm_runtime_enable(dev);

	ret = component_add(dev, &camsv_comp_ops);
	if (ret) {
		pm_runtime_disable(dev);
		return ret;
	}

	return 0;
}

static void camsv_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &camsv_comp_ops);
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id mtk_camsv7sp_of_match[] = {
	{ .compatible = "mediatek,mt6897-camsv" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_camsv7sp_of_match);

struct platform_driver mtk_camsv7sp_driver = {
	.probe = camsv_probe,
	.remove = camsv_remove,
	.driver = {
		.name = "mtk-camsv7sp",
		.of_match_table = mtk_camsv7sp_of_match,
	},
};
