/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _QCOM_USB4_DP_H
#define _QCOM_USB4_DP_H

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct device;
struct drm_dp_aux;

/* Surface 8 opt-in experiment; not a general upstream provider ABI.
 * Callbacks may sleep. They must not re-enter the MSM AUX wrapper.
 * The caller retains aux, ops and data until detach has returned.
 * Exported calls acquire the display device lock; callers must not hold it.
 */
struct msm_dp_usb4_ops {
	int (*configure_link)(void *data, unsigned int rate, unsigned int lanes);
	int (*train_link)(void *data, unsigned int rate, unsigned int lanes);
	/* Prepare the sink and both tunnel adapters for FEC before training.
	 * Must write DPCD FEC_READY and complete any required SET_FEC_READY
	 * acknowledgment. Return an error if this is unsupported or uncertain.
	 * Runs with the MSM AUX mutex held; must not re-enter its wrapper.
	 */
	int (*set_fec_ready)(void *data, bool ready);
	void (*unconfigure_link)(void *data);
};

#if IS_ENABLED(CONFIG_DRM_MSM_DP_USB4)
int msm_dp_usb4_attach(struct device *dev, struct drm_dp_aux *aux,
		      const struct msm_dp_usb4_ops *ops, void *data);
void msm_dp_usb4_detach(struct device *dev);
int msm_dp_usb4_hpd(struct device *dev, bool connected, bool irq);
/* Returns -EBUSY on disconnect while DRM still owns an active/prepared link. */
int msm_dp_usb4_hpd_sync(struct device *dev, bool connected, bool irq);
int msm_dp_usb4_route(struct device *dev, unsigned int resource);
/* Paired system-sleep calls; restore after the provider has returned. */
int msm_dp_usb4_sleep_prepare(struct device *dev);
int msm_dp_usb4_sleep_complete(struct device *dev);
#else
static inline int msm_dp_usb4_attach(struct device *dev, struct drm_dp_aux *aux,
		const struct msm_dp_usb4_ops *ops, void *data) { return -ENODEV; }
static inline void msm_dp_usb4_detach(struct device *dev) { }
static inline int msm_dp_usb4_hpd(struct device *dev, bool connected, bool irq)
{ return -ENODEV; }
static inline int msm_dp_usb4_hpd_sync(struct device *dev, bool connected, bool irq)
{ return -ENODEV; }
static inline int msm_dp_usb4_route(struct device *dev, unsigned int resource)
{ return -ENODEV; }
static inline int msm_dp_usb4_sleep_prepare(struct device *dev)
{ return -ENODEV; }
static inline int msm_dp_usb4_sleep_complete(struct device *dev)
{ return -ENODEV; }
#endif
#endif
