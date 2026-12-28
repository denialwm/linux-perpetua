/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6897 Video Co-Processor (VCP) driver interface.
 */

#ifndef __LINUX_SOC_MEDIATEK_MTK_VCP_H
#define __LINUX_SOC_MEDIATEK_MTK_VCP_H

#include <linux/device.h>
#include <linux/types.h>

struct mtk_vcp;

/* Reserved shared-memory IDs matching the MT6897 VCP firmware table */
enum mtk_vcp_mem_id {
	MTK_VCP_MEM_VDEC = 0,
	MTK_VCP_MEM_VENC = 1,
	MTK_VCP_MEM_LOGGER = 2,
	MTK_VCP_MEM_VDEC_PROP = 3,
	MTK_VCP_MEM_VENC_PROP = 4,
	MTK_VCP_MEM_VDEC_LOG = 5,
	MTK_VCP_MEM_VENC_LOG = 6,
	MTK_VCP_MEM_GCE = 7,
	MTK_VCP_MEM_MMDVFS = 8,
	MTK_VCP_MEM_MMQOS = 9,
	MTK_VCP_MEM_MAX,
};

/* Pack a 36-bit IOVA into the 32-bit VCP firmware format (bits [35:32] in [3:0]). */
static inline u32 mtk_vcp_pack_iova(dma_addr_t iova)
{
	return (u32)((iova & 0xffffffffU) | ((iova >> 32) & 0xfU));
}

typedef void (*mtk_vcp_ipi_cb_t)(void *priv, const void *data, size_t len);
typedef void (*mtk_vcp_wdt_cb_t)(void *priv);

struct mtk_vcp *mtk_vcp_get_by_phandle(struct device *dev, const char *prop);
void mtk_vcp_put_handle(struct mtk_vcp *vcp);

int mtk_vcp_power_get(struct mtk_vcp *vcp);
void mtk_vcp_power_put(struct mtk_vcp *vcp);
bool mtk_vcp_is_ready(struct mtk_vcp *vcp);
unsigned int mtk_vcp_get_generation(struct mtk_vcp *vcp);

struct device *mtk_vcp_get_dma_dev(struct mtk_vcp *vcp);
void *mtk_vcp_get_mem_virt(struct mtk_vcp *vcp, enum mtk_vcp_mem_id id);
dma_addr_t mtk_vcp_get_mem_iova(struct mtk_vcp *vcp, enum mtk_vcp_mem_id id);
size_t mtk_vcp_get_mem_size(struct mtk_vcp *vcp, enum mtk_vcp_mem_id id);

int mtk_vcp_register_vdec_rx(struct mtk_vcp *vcp, mtk_vcp_ipi_cb_t cb, void *priv);
void mtk_vcp_unregister_vdec_rx(struct mtk_vcp *vcp);
int mtk_vcp_register_wdt_cb(struct mtk_vcp *vcp, mtk_vcp_wdt_cb_t cb, void *priv);
void mtk_vcp_unregister_wdt_cb(struct mtk_vcp *vcp);
int mtk_vcp_send_vdec_ipi(struct mtk_vcp *vcp, const void *data, size_t len,
			  unsigned int timeout_ms);

#endif /* __LINUX_SOC_MEDIATEK_MTK_VCP_H */
