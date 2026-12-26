/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_USB4_DP_H
#define QCOM_USB4_DP_H

#include <linux/types.h>

struct device;
struct qcom_usb4_dp;
struct platform_driver;
extern struct platform_driver qcom_usb4_dp_driver;
void qcom_usb4_dp_set_connected(struct qcom_usb4_dp *dp, bool connected);
void qcom_usb4_dp_stop(struct qcom_usb4_dp *dp);
void qcom_usb4_dp_restart(struct qcom_usb4_dp *dp);

struct qcom_usb4_dp *qcom_usb4_dp_create(struct device *dev, void __iomem *router,
					 unsigned int port);
int qcom_usb4_dp_enable(struct qcom_usb4_dp *dp);
int qcom_usb4_dp_disable(struct qcom_usb4_dp *dp, bool force);
bool qcom_usb4_dp_active(struct qcom_usb4_dp *dp);
int qcom_usb4_dp_sleep_prepare(struct qcom_usb4_dp *dp);
int qcom_usb4_dp_sleep_complete(struct qcom_usb4_dp *dp, bool connected);
int qcom_usb4_dp_resume_discover(struct qcom_usb4_dp *dp);

#endif
