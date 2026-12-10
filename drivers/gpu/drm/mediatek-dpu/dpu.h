/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek Dimensity display processor
 */

#ifndef __MEDIATEK_DPU_H__
#define __MEDIATEK_DPU_H__

#include <linux/mutex.h>
#include <linux/types.h>
#include <linux/wait.h>

#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_encoder.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_plane.h>

struct clk;
struct drm_dsc_config;
struct phy;

#define DPU_MAX_PIPES	2
#define DPU_MAX_LAYERS	2
/* The engines take sizes of up to 13 bits. */
#define DPU_MAX_STRIPE	8191

/*
 * A frame is split into one vertical stripe per pipe. Each pipe runs
 * through an OVL subsystem and a display subsystem, and the engines sit at
 * fixed offsets in their subsystem.
 */
struct dpu_soc {
	unsigned int num_pipes;
	unsigned int dma_bits;
	unsigned int ovl_offset;
	unsigned int ovl_2l_offset;
	unsigned int rdma_offset;
	unsigned int postmask_offset;
	unsigned int smi_common_offset;
	unsigned int smi_larb0_offset;
	unsigned int smi_sub0_offset;
	unsigned int smi_sub1_offset;
	unsigned int dsc_offset;
	unsigned int dsi_offset;
	unsigned int cmdq_offset;
	unsigned int vm_cmd_offset;
	u32 ovl_l0_con;
	u32 ovl_l1_con;
	bool afbc;
	bool unified_dispsys;

	/* The display clock and the link buffers, for their thresholds. */
	unsigned int mmsys_mhz;
	unsigned int dsi_buf_size;
	unsigned int dsi_sram_unit;
	unsigned int dsi_buf_unit;
	unsigned int dsi_urgent_high_us;
	unsigned int dsi_urgent_low_us;
};

struct dpu_layer {
	bool enabled;
	bool afbc;
	u32 format;
	dma_addr_t addr[DPU_MAX_PIPES];
	dma_addr_t hdr_addr[DPU_MAX_PIPES];
	u32 pitch;
	u32 hdr_pitch;
	u32 width;
	u32 height;
	u32 aligned_width;
	u32 aligned_height;
	u32 x;
	u32 y;
};

/* What the OVLs scan out, as one update for all pipes. */
struct dpu_scanout {
	struct dpu_layer layers[DPU_MAX_LAYERS];
};

struct dpu {
	struct drm_device drm;
	struct drm_plane plane;
	struct drm_plane overlay;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;

	const struct dpu_soc *soc;
	void __iomem *ovlsys[DPU_MAX_PIPES];
	void __iomem *dispsys[DPU_MAX_PIPES];
	void __iomem *ovl[DPU_MAX_PIPES];
	void __iomem *dsc[DPU_MAX_PIPES];
	void __iomem *dsi[DPU_MAX_PIPES];
	struct clk *dsi_hs[DPU_MAX_PIPES];
	struct phy *dsi_phy[DPU_MAX_PIPES];
	bool dsi_powered;
	int irq;
	int dsi_irq;

	/* The panel on the DSI links; set once, when it attaches. */
	struct mipi_dsi_host dsi_host;
	struct mipi_dsi_device *dsi_device;
	struct drm_panel *panel;
	struct mutex dsi_xfer_lock;
	bool dsi_xfer_busy;
	bool cmd_mode;
	bool attached;

	/*
	 * The OVLs have no shadow registers: a write takes effect at once,
	 * mid-frame. Updates wait in @pending until the frame-done
	 * interrupt, which leaves a short gap before the next frame starts,
	 * and complete at that frame's start. The DRM event lock guards
	 * them.
	 */
	struct dpu_scanout next;
	struct dpu_scanout pending;
	bool has_pending;
	struct drm_pending_vblank_event *pending_event;
	bool armed;
	bool transmitting;
	u64 te_count;
	u64 start_seq;
	u64 armed_seq;
	u64 last_start_ns;
	u64 frame_period_ns;
	struct drm_pending_vblank_event *armed_event;
	wait_queue_head_t applied;
	unsigned int late_updates;
};

static inline struct dpu *to_dpu(struct drm_device *drm)
{
	return container_of(drm, struct dpu, drm);
}

int dpu_bind(struct dpu *dpu, struct mipi_dsi_device *device);
void dpu_unbind(struct dpu *dpu);
void dpu_cmd_kick(struct dpu *dpu);

void dpu_dsc_enable(struct dpu *dpu, const struct drm_dsc_config *cfg);
void dpu_dsc_disable(struct dpu *dpu);

void dpu_route_enable(struct dpu *dpu, const struct drm_display_mode *mode);
void dpu_route_disable(struct dpu *dpu);
void dpu_route_cmd_init(struct dpu *dpu, const struct drm_display_mode *mode);
void dpu_route_postmask_bypass(struct dpu *dpu);
void dpu_route_trigger(struct dpu *dpu);
void dpu_route_clocks_on(struct dpu *dpu);
void dpu_route_clocks_off(struct dpu *dpu);
void dpu_route_clocks_unused_off(struct dpu *dpu);

int dpu_dsi_host_register(struct dpu *dpu);
int dpu_dsi_power_on(struct dpu *dpu);
void dpu_dsi_power_off(struct dpu *dpu);
void dpu_dsi_config(struct dpu *dpu, const struct drm_display_mode *mode);
void dpu_dsi_set_vfp(struct dpu *dpu, const struct drm_display_mode *mode);
bool dpu_dsi_in_video_mode(struct dpu *dpu);
int dpu_dsi_video_stop(struct dpu *dpu);
void dpu_dsi_video_start(struct dpu *dpu);
void dpu_dsi_cmd_enable(struct dpu *dpu);
bool dpu_dsi_idle(struct dpu *dpu);
bool dpu_dsi_te_pending(struct dpu *dpu);
void dpu_dsi_cmd_trigger(struct dpu *dpu);
void dpu_dsi_te_irq_enable(struct dpu *dpu, bool enable);
void dpu_dsi_frame_irq_enable(struct dpu *dpu, bool enable);
u32 dpu_dsi_irq_status(struct dpu *dpu);
bool dpu_dsi_te_rdy(u32 status);
bool dpu_dsi_frame_done(u32 status);

void dpu_ovl_config(void __iomem *ovl, unsigned int width,
		    unsigned int height);
void dpu_ovl_enable_shadow(void __iomem *ovl);
void dpu_ovl_disable_layers(void __iomem *ovl);
void dpu_ovl_scanout(struct dpu *dpu, const struct dpu_scanout *scanout,
		     unsigned int pipe);
void dpu_ovl_irq_enable(void __iomem *ovl, bool enable);
void dpu_ovl_irq_enable_start(void __iomem *ovl, bool enable);
bool dpu_ovl_frame_start_pending(void __iomem *ovl);
u32 dpu_ovl_irq_status(void __iomem *ovl);
bool dpu_ovl_frame_done(u32 status);
bool dpu_ovl_frame_start(u32 status);

#endif /* __MEDIATEK_DPU_H__ */
