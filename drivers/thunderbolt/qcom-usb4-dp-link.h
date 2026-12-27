/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_USB4_DP_LINK_H
#define QCOM_USB4_DP_LINK_H

#include <linux/io.h>
#include <linux/types.h>

struct drm_dp_aux;
typedef int (*qcom_usb4_dp_control_fn)(void *ctx, const u8 tx[4], u8 rx[4]);
typedef int (*qcom_usb4_dp_dpsw_fn)(void *ctx, u32 command);

int qcom_usb4_dp_negotiate_caps(void __iomem *router, struct drm_dp_aux *aux,
			      qcom_usb4_dp_control_fn control, void *ctx);
int qcom_usb4_dp_configure_link(void __iomem *router,
			       qcom_usb4_dp_dpsw_fn dpsw, void *ctx,
			       unsigned int rate_khz, unsigned int lanes);
int qcom_usb4_dp_train_link(void __iomem *router,
			    qcom_usb4_dp_control_fn control, void *ctx,
			    unsigned int rate_khz, unsigned int lanes);
#endif
