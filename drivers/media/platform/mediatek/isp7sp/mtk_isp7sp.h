/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6897 ISP 7sp SENINF + CAMSV raw capture driver.
 */

#ifndef __MTK_ISP7SP_H__
#define __MTK_ISP7SP_H__

#include <linux/clk.h>
#include <linux/device.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/spinlock.h>
#include <media/media-device.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-v4l2.h>

#define MTK_ISP7SP_MEDIA_DRIVER		"mtk-seninf"

#define MTK_SENINF_MAX_PORTS		2
#define MTK_SENINF_MAX_SENSORS		4
#define MTK_CAMSV_MAX_DEVS		2

#define MTK_SENINF_PAD_SINK		0
#define MTK_SENINF_PAD_SRC		1
#define MTK_SENINF_NUM_PADS		2

#define MTK_CAMSV_PAD_SINK		0
#define MTK_CAMSV_PAD_SRC		1
#define MTK_CAMSV_NUM_PADS		2

#define MTK_ISP7SP_MIN_WIDTH		64
#define MTK_ISP7SP_MAX_WIDTH		8192
#define MTK_ISP7SP_MIN_HEIGHT		64
#define MTK_ISP7SP_MAX_HEIGHT		6144
#define MTK_ISP7SP_DEF_WIDTH		4208
#define MTK_ISP7SP_DEF_HEIGHT		3120

struct mtk_seninf_core;
struct mtk_seninf_port;
struct mtk_camsv_dev;

struct mtk_seninf_sensor_nf {
	struct v4l2_async_notifier nf;
	struct mtk_seninf_port *port;
	u32 num_data_lanes;
};

struct mtk_seninf_port {
	struct mtk_seninf_core *core;
	struct device_node *of_node;
	struct v4l2_subdev sd;
	struct media_pad pads[MTK_SENINF_NUM_PADS];
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_mbus_framefmt fmt;
	struct mutex lock;

	u32 port_id;		/* 0 = CSI_PORT_0 (front), 1 = CSI_PORT_1 (rear) */
	u32 seninf_idx;		/* 0 = SENINF_1, 2 = SENINF_3 */
	u32 mux_idx;		/* 0 = SENINF_MUX1, 2 = SENINF_MUX3 */
	u32 cammux_id;		/* target CAMSV cammux (0 for camsv1, 8 for camsv2) */
	u32 settle_delay_dt;	/* DT data-lane settle override in clock cycles, 0 = auto */
	u32 settle_delay_ck;	/* DT clock-lane settle override in clock cycles, 0 = auto */
	u32 hs_trail_param;	/* DT hs-trail override, 0 = default */

	struct mtk_camsv_dev *camsv;
	struct v4l2_subdev *sensor_sd;
	u32 num_data_lanes;
	u32 test_pattern;
	bool streaming;

	struct mtk_seninf_sensor_nf sensor_nfs[MTK_SENINF_MAX_SENSORS];
	unsigned int num_sensor_nfs;
};

struct mtk_seninf_core {
	struct device *dev;
	void __iomem *base;	/* seninf_top 0x1a00e000 */
	void __iomem *ana_rx;	/* csi_rx ana 0x11c80000 */

	struct regulator *vmm_supply;
	struct device **pd_devs;
	int num_pds;

	struct clk_bulk_data *clks;
	int num_clks;
	struct clk *camtm_clk;

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct mutex lock;
	struct mutex sync_lock; /* serializes port->camsv format sync */
	unsigned int power_refcnt;

	struct mtk_seninf_port ports[MTK_SENINF_MAX_PORTS];
	unsigned int num_ports;
	struct mtk_camsv_dev *camsvs[MTK_CAMSV_MAX_DEVS];
};

struct mtk_camsv_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	dma_addr_t daddr;
};

struct mtk_camsv_fmt_info {
	u32 fourcc;
	u32 mbus_code;
	u32 hw_fmt;
	u32 hw_swap;
	u8 csi_dt;
	u8 bpp;
	bool unpack;
};

struct mtk_camsv_dev {
	struct device *dev;
	struct mtk_seninf_core *seninf_core;
	void __iomem *base;		/* CAMSVCENTRAL outer */
	void __iomem *base_inner;	/* CAMSVCENTRAL inner */
	void __iomem *base_dma;		/* CAMSVDMATOP outer */
	void __iomem *base_dma_inner;	/* CAMSVDMATOP inner */
	void __iomem *base_scq;		/* CAMSVCQTOP outer (optional, reset only) */
	void __iomem *larb_base;	/* SMI LARB13/14 OSTDL & throttle window */
	void __iomem *subcomm_base[3];	/* CAM SMI sub-commons (optional) */
	unsigned int num_subcomms;

	struct regulator *vmm_supply;
	struct clk_bulk_data *clks;
	int num_clks;

	u32 camsv_id;		/* 0 = camsv1, 1 = camsv2 */
	u32 cammux_id;		/* 0 = camsv1, 8 = camsv2 */
	u32 larb_id;		/* 14 for camsv1, 13 for camsv2 */
	u32 pixel_mode;		/* 0=1p, 1=2p, 2=4p, 3=8p */

	int irq_done;
	int irq_err;
	int irq_sof;

	struct v4l2_subdev sd;
	struct media_pad sd_pads[MTK_CAMSV_NUM_PADS];
	struct v4l2_mbus_framefmt sd_fmt;

	struct video_device vdev;
	struct media_pad vdev_pad;
	struct vb2_queue vbq;
	struct v4l2_pix_format_mplane pix_mp;
	const struct mtk_camsv_fmt_info *fmt_info;

	struct mutex lock;
	struct mutex op_lock;
	spinlock_t irq_lock;
	struct list_head buf_list;
	struct mtk_camsv_buf *buf_active;
	struct mtk_camsv_buf *buf_staged;
	struct mtk_camsv_buf *buf_completing;
	struct media_pipeline pipe;
	struct v4l2_subdev *seninf_sd;

	u32 sequence;
	u32 enque_seq;
	u32 sof_count;
	u32 done_count;
	u32 err_count;
	bool streaming;
};

extern struct platform_driver mtk_camsv7sp_driver;

u8 mtk_isp7sp_mbus_to_csi_dt(u32 code);
u8 mtk_isp7sp_mbus_to_bpp(u32 code);
struct mtk_seninf_port *mtk_seninf7sp_find_port(struct mtk_seninf_core *core,
						struct device_node *np);
void mtk_seninf7sp_set_target_cammux(struct v4l2_subdev *sd, u32 cammux_id,
				     u32 pixel_mode);
void mtk_camsv7sp_sync_format(struct mtk_camsv_dev *camsv,
			      const struct v4l2_mbus_framefmt *fmt);

#endif /* __MTK_ISP7SP_H__ */
