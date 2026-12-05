// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6877 (MD6297) DPMAIF IP Data Plane + CCMNI netdevs
 *
 * Implements the SoC DPMAIF DMA engine (DL PIT/BAT/FRG rings and UL DRB rings)
 * and exposes 8 raw-IP cellular network interfaces (ccmni0..ccmni7).
 */

#include <linux/bitfield.h>
#include <linux/dma-mapping.h>
#include <linux/if_arp.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ip.h>
#include <linux/ipv6.h>
#include <linux/mfd/syscon.h>
#include <linux/netdevice.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "mtk_ccci.h"

/* Ring sizing (powers of two; sized cleanly for 4G/5G without excessive RAM) */
#define DPMAIF_CCMNI_NUM		8
#define DPMAIF_TXQ_NUM			4

#define DPMAIF_DL_BAT_CNT		2048
#define DPMAIF_DL_FRG_CNT		2048
#define DPMAIF_DL_PIT_CNT		4096
#define DPMAIF_UL_DRB_CNT		1024

#define DPMAIF_DL_BAT_BUF_SZ		(128 * 13)	/* 1664 bytes */
#define DPMAIF_DL_FRG_BUF_SZ		(128 * 15)	/* 1920 bytes */
#define DPMAIF_DL_BAT_REMAIN_MIN	64
#define DPMAIF_DL_MTU_SZ		(3 * 1024 + 8)	/* 3080 bytes */
#define DPMAIF_DL_CHK_BAT_NUM		62
#define DPMAIF_DL_CHK_FRG_NUM		62
#define DPMAIF_DL_CHK_PIT_NUM		(DPMAIF_DL_CHK_BAT_NUM * 2)
#define DPMAIF_DL_CHK_RB_PIT_NUM	64
#define DPMAIF_DL_DUMMY_PIT_AIDX	512
#define DPMAIF_DL_DUMMY_PIT_MAX		0x3fffff

#define DPMAIF_UL_DRB_WORDS		2		/* 8 bytes = 2 words */

/* infracfg_ao / infracfg_ao_mem registers */
#define INFRA_RST0_REG_AO		0x0140
#define INFRA_RST1_REG_AO		0x0144
#define DPMAIF_AO_RST_MASK		BIT(6)
#define INFRA_RST0_REG_PD		0x0150
#define INFRA_RST1_REG_PD		0x0154
#define DPMAIF_PD_RST_MASK		BIT(2)
#define INFRA_DPMAIF_CTRL_REG		0x0c00
#define DPMAIF_IP_BUSY_MASK		(0x3 << 12)
#define INFRA_PROT_DPMAIF_BIT		BIT(10)

/* DPMAIF AO base (0x10014000): AO_UL (+0x000), AO_DL (+0x400), AO_MD (+0x800) */
#define AO_UL_CH_STA(q)			(0x000 + 4 * (q))
#define AO_UL_CHNL_ARB0			0x01c
#define AO_UL_CHNL_CON0(q)		(0x020 + 0x10 * (q))
#define AO_UL_CHNL_CON1(q)		(0x024 + 0x10 * (q))
#define AO_UL_AP_L2TIMR0		0x080
#define AO_UL_AP_L2TIMCR0		0x084
#define AO_UL_AP_L2TIMSR0		0x088
#define AO_UL_AP_L1TIMR0		0x08c
#define AO_UL_APDL_L2TIMR0		0x090
#define AO_UL_APDL_L2TIMCR0		0x094
#define AO_UL_APDL_L2TIMSR0		0x098
#define AO_UL_IP_BUSY_MASK		0x09c

#define AO_DL_OFF			0x400
#define AO_DL_PKTINFO_CON0		(AO_DL_OFF + 0x000)
#define AO_DL_PKTINFO_CON1		(AO_DL_OFF + 0x004)
#define AO_DL_PKTINFO_CON2		(AO_DL_OFF + 0x008)
#define AO_DL_RDY_CHK_THRES		(AO_DL_OFF + 0x00c)
#define AO_DL_BAT_STA0			(AO_DL_OFF + 0x010)
#define AO_DL_BAT_STA1			(AO_DL_OFF + 0x014)
#define AO_DL_BAT_STA2			(AO_DL_OFF + 0x018)
#define AO_DL_PIT_STA0			(AO_DL_OFF + 0x020)
#define AO_DL_PIT_STA1			(AO_DL_OFF + 0x024)
#define AO_DL_PIT_STA2			(AO_DL_OFF + 0x028)
#define AO_DL_PIT_STA3			(AO_DL_OFF + 0x02c)
#define AO_DL_RDY_CHK_FRG_THRES		(AO_DL_OFF + 0x030)
#define AO_DL_FRGBAT_STA2		(AO_DL_OFF + 0x048)

#define AO_MD_OFF			0x800
#define AO_MD_MISC_CFG1			(AO_MD_OFF + 0x004)
#define AO_MD_REMAP_DOMAIN		(AO_MD_OFF + 0x020)
#define AO_MD_REMAP_CACHE		(AO_MD_OFF + 0x024)
#define AO_MD_REMAP_BANK0_MAPA		(AO_MD_OFF + 0x030)
#define AO_MD_REMAP_BANK1_MAPA		(AO_MD_OFF + 0x040)

/* DPMAIF PD base (0x1022d000): UL(+0x000) DL(+0x100) RDMA(+0x200) WDMA(+0x300) MISC(+0x400) */
#define PD_UL_DBG_STA2			0x088
#define PD_UL_RESERVE_RW		0x0a8
#define PD_UL_RESERVE_AO_RW		0x0ac
#define PD_UL_ADD_DESC_CH(q)		(0x0b0 + 4 * (q))

#define PD_DL_OFF			0x100
#define PD_DL_BAT_INIT			(PD_DL_OFF + 0x000)
#define PD_DL_BAT_ADD			(PD_DL_OFF + 0x004)
#define PD_DL_BAT_INIT_CON0		(PD_DL_OFF + 0x008)
#define PD_DL_BAT_INIT_CON1		(PD_DL_OFF + 0x00c)
#define PD_DL_PIT_INIT			(PD_DL_OFF + 0x020)
#define PD_DL_PIT_ADD			(PD_DL_OFF + 0x024)
#define PD_DL_PIT_INIT_CON0		(PD_DL_OFF + 0x028)
#define PD_DL_PIT_INIT_CON1		(PD_DL_OFF + 0x02c)
#define PD_DL_PIT_INIT_CON2		(PD_DL_OFF + 0x030)
#define PD_DL_PIT_INIT_CON3		(PD_DL_OFF + 0x034)
#define PD_DL_RESERVE_RW		(PD_DL_OFF + 0x0a8)
#define PD_DL_DBG_STA1			(PD_DL_OFF + 0x0b4)
#define PD_DL_DBG_STA7			(PD_DL_OFF + 0x0cc)
#define PD_DL_DMA_WRT_STA		(PD_DL_OFF + 0x258)

#define PD_WDMA_OFF			0x300
#define PD_WDMA_WR_CMD_CON0		(PD_WDMA_OFF + 0x000)
#define PD_WDMA_WR_CHNL_CMD_CON3	(PD_WDMA_OFF + 0x014)

#define PD_MISC_OFF			0x400
#define PD_MISC_AP_UL_L2TISAR0		(PD_MISC_OFF + 0x000)
#define PD_MISC_AP_DL_L2TISAR0		(PD_MISC_OFF + 0x050)
#define PD_MISC_AP_IP_BUSY		(PD_MISC_OFF + 0x060)
#define PD_MISC_CG_EN			(PD_MISC_OFF + 0x068)

/* DPMAIF PD MD MISC base (0x1022c000) */
#define PD_MD_MISC_MD_L1TIMSR0		0x01c
#define PD_MD_DL_RB_PIT_INIT		0x100

/* Bit masks */
#define DPMAIF_UL_ADD_UPDATE		BIT(31)
#define DPMAIF_UL_ADD_NOT_READY		BIT(31)
#define DPMAIF_UL_ALL_QUE_ARB_EN	(0xf << 8)
#define DPMAIF_UL_IDLE_STS_MSK		0x3f
#define DPMAIF_UL_IDLE_STS_SHIFT	26
#define DPMAIF_UL_IDLE_STS		0x01

#define DPMAIF_DL_ADD_UPDATE		BIT(31)
#define DPMAIF_DL_ADD_NOT_READY		BIT(31)
#define DPMAIF_DL_BAT_FRG_ADD		BIT(16)
#define DPMAIF_DL_BAT_INIT_ALLSET	BIT(0)
#define DPMAIF_DL_BAT_FRG_INIT		BIT(16)
#define DPMAIF_DL_BAT_INIT_EN		BIT(31)
#define DPMAIF_DL_PIT_INIT_ALLSET	BIT(0)
#define DPMAIF_DL_PIT_INIT_EN		BIT(31)
#define DPMAIF_BAT_EN_MSK		BIT(16)
#define DPMAIF_PIT_EN_MSK		BIT(0)
#define DPMAIF_DL_IDLE_STS		BIT(25)
#define DPMAIF_DL_FIFO_IDLE_STS		(BIT(0) | BIT(16))
#define DPMAIF_MD_DUMMYPIT_EN		BIT(31)

#define DPMAIF_UL_INT_QDONE_MSK		(0x1f << 0)
#define DPMAIF_UL_INT_MD_NOTRDY_MSK	(0x1f << 10)
#define DPMAIF_UL_INT_PWR_NOTRDY_MSK	(0x1f << 15)
#define DPMAIF_UL_INT_ERR_MSK		(0x1f << 20)
#define DPMAIF_AP_UL_L2INTR_EN_MSK \
	(DPMAIF_UL_INT_QDONE_MSK | DPMAIF_UL_INT_MD_NOTRDY_MSK | \
	 DPMAIF_UL_INT_PWR_NOTRDY_MSK | DPMAIF_UL_INT_ERR_MSK)

#define DPMAIF_DL_INT_QDONE_MSK		BIT(0)
#define DPMAIF_DL_INT_SKB_LEN_ERR	BIT(1)
#define DPMAIF_DL_INT_MTU_ERR		BIT(6)
#define DPMAIF_AP_DL_L2INTR_EN_MSK \
	(DPMAIF_DL_INT_QDONE_MSK | DPMAIF_DL_INT_SKB_LEN_ERR | \
	 DPMAIF_DL_INT_MTU_ERR)

/* Hardware descriptors (little-endian) */
struct dpmaif_bat_desc {
	__le32 addr_lo;
	__le32 addr_hi;
};

struct dpmaif_pit_desc {
	__le32 w0;
	__le32 w1;
	__le32 w2;
	__le32 w3;
};

struct dpmaif_drb_desc {
	__le32 w0;
	__le32 w1;
};

/* PIT w0 common / PD fields */
#define PIT_W0_PKT_TYPE			BIT(0)
#define PIT_W0_C_BIT			BIT(1)
#define PIT_W0_BUF_TYPE			BIT(2)
#define PIT_W0_BUF_ID			GENMASK(15, 3)
#define PIT_W0_DATA_LEN			GENMASK(31, 16)

/* PIT w0 MSG fields */
#define PIT_MSG_CHECKSUM		GENMASK(3, 2)
#define PIT_MSG_CH_ID			GENMASK(23, 16)
#define PIT_MSG_DP			BIT(31)

/* PIT w3 fields */
#define PIT_W3_IG			BIT(16)
#define PIT_W3_RELOAD_EN		BIT(23)	/* reserved2 bit 6 (17+6=23) */

/* DRB fields */
#define DRB_W0_DTYP			GENMASK(1, 0)
#define DRB_W0_C_BIT			BIT(2)
#define DRB_PD_ADDR_EXT			GENMASK(15, 8)
#define DRB_W0_LEN			GENMASK(31, 16)
#define DRB_MSG_CH_ID			GENMASK(23, 16)

struct dpmaif_bat_skb_ent {
	struct sk_buff *skb;
	dma_addr_t dma_addr;
	unsigned int dma_len;
};

struct dpmaif_bat_frg_ent {
	struct page *page;
	unsigned long offset;
	dma_addr_t dma_addr;
	unsigned int dma_len;
};

struct dpmaif_drb_skb_ent {
	struct sk_buff *skb;
	dma_addr_t dma_addr;
	unsigned int dma_len;
	bool is_msg;
	bool is_last;
};

struct dpmaif_txq {
	struct mtk_ccci_dpmaif *dp;
	u8 idx;
	bool started;
	spinlock_t lock;

	struct dpmaif_drb_desc *drb_base;
	dma_addr_t drb_dma;
	struct dpmaif_drb_skb_ent *skb_ents;
	u16 size;
	u16 wr_idx;
	u16 rel_rd_idx;
	struct work_struct reclaim_work;
};

struct mtk_ccci_dpmaif {
	struct mtk_ccci *md;
	struct device *dev;

	void __iomem *ao_base;
	void __iomem *pd_base;
	void __iomem *md_misc_base;
	void __iomem *sram_base;
	struct regmap *infracfg_mem;
	int irq;

	bool irq_enabled;
	bool started;

	/* DL RX state */
	struct dpmaif_pit_desc *pit_base;
	dma_addr_t pit_dma;
	u16 pit_size;
	u16 pit_rd_idx;
	u16 pit_wr_idx;
	unsigned long pit_dummy_cnt;
	unsigned long pit_dummy_idx;
	bool pit_reload_en;

	struct dpmaif_bat_desc *bat_base;
	dma_addr_t bat_dma;
	struct dpmaif_bat_skb_ent *bat_ents;
	u8 *bat_used;
	u16 bat_size;
	u16 bat_wr_idx;
	u16 bat_rel_rd_idx;

	struct dpmaif_bat_desc *frg_base;
	dma_addr_t frg_dma;
	struct dpmaif_bat_frg_ent *frg_ents;
	u8 *frg_used;
	u16 frg_size;
	u16 frg_wr_idx;
	u16 frg_rel_rd_idx;

	/* Current RX packet assembly */
	u8 cur_ch_id;
	u8 cur_csum;
	bool cur_dp;
	int cur_skb_idx;

	/* NAPI */
	struct net_device *napi_dev;
	struct napi_struct napi;

	/* UL TX queues */
	struct dpmaif_txq txq[DPMAIF_TXQ_NUM];

	/* CCMNI netdevs */
	struct net_device *netdevs[DPMAIF_CCMNI_NUM];
};

struct mtk_ccmni_priv {
	struct mtk_ccci_dpmaif *dp;
	u8 id;
};

static inline u16 ring_next(u16 size, u16 idx, u16 step)
{
	idx += step;
	if (idx >= size)
		idx -= size;
	return idx;
}

static inline u16 ring_writeable(u16 size, u16 rd, u16 wr)
{
	if (wr >= rd)
		return size - wr + rd - 1;
	return rd - wr - 1;
}

static inline u16 ring_readable(u16 size, u16 rd, u16 wr)
{
	if (wr >= rd)
		return wr - rd;
	return size - rd + wr;
}

static inline u32 dp_ao_read(struct mtk_ccci_dpmaif *dp, u32 off)
{
	return readl(dp->ao_base + off);
}

static inline void dp_ao_write(struct mtk_ccci_dpmaif *dp, u32 off, u32 val)
{
	writel(val, dp->ao_base + off);
}

static inline u32 dp_pd_read(struct mtk_ccci_dpmaif *dp, u32 off)
{
	return readl(dp->pd_base + off);
}

static inline void dp_pd_write(struct mtk_ccci_dpmaif *dp, u32 off, u32 val)
{
	writel(val, dp->pd_base + off);
}

static int dpmaif_poll_ready(void __iomem *reg, u32 mask)
{
	u32 val;

	return readl_poll_timeout_atomic(reg, val, (val & mask) == 0, 1, 20000);
}

/* ---------- Hardware helpers ---------- */

static void dpmaif_set_dl_intr_mask_ao(struct mtk_ccci_dpmaif *dp, u32 mask)
{
	u32 val = dp_ao_read(dp, AO_DL_RDY_CHK_THRES);

	val = (val & ~0x7fU) | (mask & 0x7fU);
	dp_ao_write(dp, AO_DL_RDY_CHK_THRES, val);
}

static void dpmaif_mask_dl_irq(struct mtk_ccci_dpmaif *dp)
{
	u32 val;

	dp_ao_write(dp, AO_UL_APDL_L2TIMSR0, DPMAIF_DL_INT_QDONE_MSK);
	val = dp_ao_read(dp, AO_DL_RDY_CHK_THRES) | DPMAIF_DL_INT_QDONE_MSK;
	dpmaif_set_dl_intr_mask_ao(dp, val);
}

static void dpmaif_unmask_dl_irq(struct mtk_ccci_dpmaif *dp)
{
	u32 val;

	dp_ao_write(dp, AO_UL_APDL_L2TIMCR0, DPMAIF_DL_INT_QDONE_MSK);
	val = dp_ao_read(dp, AO_DL_RDY_CHK_THRES) & ~DPMAIF_DL_INT_QDONE_MSK;
	dpmaif_set_dl_intr_mask_ao(dp, val);
}

static int dpmaif_dl_bat_init_done(struct mtk_ccci_dpmaif *dp, bool frg,
				   bool all_set)
{
	u32 cmd = DPMAIF_DL_BAT_INIT_EN;
	int ret;

	if (frg)
		cmd |= DPMAIF_DL_BAT_FRG_INIT;
	if (all_set)
		cmd |= DPMAIF_DL_BAT_INIT_ALLSET;

	ret = dpmaif_poll_ready(dp->pd_base + PD_DL_BAT_INIT,
				DPMAIF_DL_BAT_INIT_EN);
	if (ret)
		return ret;
	dp_pd_write(dp, PD_DL_BAT_INIT, cmd);
	return dpmaif_poll_ready(dp->pd_base + PD_DL_BAT_INIT,
				 DPMAIF_DL_BAT_INIT_EN);
}

static int dpmaif_dl_pit_init_done(struct mtk_ccci_dpmaif *dp, u32 extra_bits)
{
	u32 cmd = DPMAIF_DL_PIT_INIT_EN | extra_bits;
	int ret;

	ret = dpmaif_poll_ready(dp->pd_base + PD_DL_PIT_INIT,
				DPMAIF_DL_PIT_INIT_EN);
	if (ret)
		return ret;
	dp_pd_write(dp, PD_DL_PIT_INIT, cmd);
	return dpmaif_poll_ready(dp->pd_base + PD_DL_PIT_INIT,
				 DPMAIF_DL_PIT_INIT_EN);
}

static int dpmaif_dl_add_bat_cnt(struct mtk_ccci_dpmaif *dp, u16 cnt, bool frg)
{
	u32 cmd = (cnt & 0xffff) | DPMAIF_DL_ADD_UPDATE;
	int ret;

	if (!cnt)
		return 0;
	if (frg)
		cmd |= DPMAIF_DL_BAT_FRG_ADD;

	ret = dpmaif_poll_ready(dp->pd_base + PD_DL_BAT_ADD,
				DPMAIF_DL_ADD_NOT_READY);
	if (ret)
		return ret;
	dp_pd_write(dp, PD_DL_BAT_ADD, cmd);
	return 0;
}

static int dpmaif_dl_add_pit_cnt(struct mtk_ccci_dpmaif *dp, u16 cnt)
{
	u32 cmd = (cnt & 0xffff) | DPMAIF_DL_ADD_UPDATE;
	int ret;

	if (!cnt)
		return 0;

	ret = dpmaif_poll_ready(dp->pd_base + PD_DL_PIT_ADD,
				DPMAIF_DL_ADD_NOT_READY);
	if (ret)
		return ret;
	dp_pd_write(dp, PD_DL_PIT_ADD, cmd);
	return dpmaif_poll_ready(dp->pd_base + PD_DL_PIT_ADD,
				 DPMAIF_DL_ADD_NOT_READY);
}

static int dpmaif_dl_set_idle(struct mtk_ccci_dpmaif *dp, bool idle)
{
	u32 val;
	int ret;

	if (!idle) {
		val = dp_pd_read(dp, PD_DL_PIT_INIT_CON3) | DPMAIF_PIT_EN_MSK;
		dp_pd_write(dp, PD_DL_PIT_INIT_CON3, val);
		return dpmaif_dl_pit_init_done(dp, 0);
	}

	val = dp_pd_read(dp, PD_DL_PIT_INIT_CON3) & ~DPMAIF_PIT_EN_MSK;
	dp_pd_write(dp, PD_DL_PIT_INIT_CON3, val);
	ret = dpmaif_dl_pit_init_done(dp, 0);
	if (ret)
		return ret;

	ret = readl_poll_timeout_atomic(dp->pd_base + PD_DL_DBG_STA1, val,
					(val & DPMAIF_DL_IDLE_STS), 1, 20000);
	if (ret)
		return ret;

	ret = readl_poll_timeout_atomic(dp->ao_base + AO_DL_PIT_STA3, val,
					(val & BIT(0)) == 0, 1, 20000);
	if (ret)
		return ret;

	ret = readl_poll_timeout_atomic(dp->pd_base + PD_DL_DBG_STA7, val,
					(((val >> 20) & 0x3f) == ((val >> 5) & 0x3f)) &&
					((val & DPMAIF_DL_FIFO_IDLE_STS) == DPMAIF_DL_FIFO_IDLE_STS),
					1, 20000);
	if (ret)
		return ret;

	return readl_poll_timeout_atomic(dp->pd_base + PD_DL_DMA_WRT_STA, val,
					 (val & BIT(0)), 1, 20000);
}

static int dpmaif_dl_add_apit_num(struct mtk_ccci_dpmaif *dp, u16 cnt)
{
	u32 ridx, widx, aidx, size, chk_num, new_aidx;
	unsigned long md_cnt;
	int ret;

	writel(0, dp->md_misc_base + PD_MD_DL_RB_PIT_INIT);

	ret = dpmaif_dl_set_idle(dp, true);
	if (ret)
		goto out_re_en;

	ridx = (dp_ao_read(dp, AO_DL_PIT_STA2) >> 16) & 0xffff;
	widx = dp_ao_read(dp, AO_DL_PIT_STA2) & 0xffff;
	aidx = (dp_ao_read(dp, AO_DL_PIT_STA3) >> 16) & 0xffff;
	size = dp_ao_read(dp, AO_DL_PIT_STA1) & 0xffff;

	chk_num = (ridx <= aidx) ? (size - aidx + ridx) : (ridx - aidx);
	if (cnt + DPMAIF_DL_CHK_PIT_NUM < chk_num) {
		new_aidx = aidx + cnt;
		if (new_aidx >= size)
			new_aidx -= size;

		dp_pd_write(dp, PD_DL_PIT_INIT_CON0, dp_ao_read(dp, AO_DL_PIT_STA0));
		dp_pd_write(dp, PD_DL_PIT_INIT_CON1, dp_ao_read(dp, AO_DL_PIT_STA1));
		dp_pd_write(dp, PD_DL_PIT_INIT_CON2, dp_ao_read(dp, AO_DL_PIT_STA2));
		dp_pd_write(dp, PD_DL_PIT_INIT_CON3,
			    ((new_aidx & 0xffff) << 16) | DPMAIF_PIT_EN_MSK);

		ret = dpmaif_dl_pit_init_done(dp, DPMAIF_DL_PIT_INIT_ALLSET |
						  ((widx & 0xffff) << 4));
		if (ret)
			goto out_re_en;

		md_cnt = dp_pd_read(dp, PD_UL_RESERVE_RW) & ~DPMAIF_MD_DUMMYPIT_EN;
		md_cnt += cnt;
		if (md_cnt >= DPMAIF_DL_DUMMY_PIT_MAX)
			md_cnt -= DPMAIF_DL_DUMMY_PIT_MAX;
		dp_pd_write(dp, PD_UL_RESERVE_RW, md_cnt | DPMAIF_MD_DUMMYPIT_EN);
		dp_pd_write(dp, PD_UL_RESERVE_AO_RW, 0xff);
		writel(BIT(0), dp->md_misc_base + PD_MD_MISC_MD_L1TIMSR0);
		ret = cnt;
	} else {
		dpmaif_dl_set_idle(dp, false);
		ret = 0;
	}

out_re_en:
	writel(BIT(7), dp->md_misc_base + PD_MD_DL_RB_PIT_INIT);
	return ret;
}

static int dpmaif_ul_add_wcnt(struct mtk_ccci_dpmaif *dp, u8 qno, u16 words)
{
	u32 cmd = (words & 0xffff) | DPMAIF_UL_ADD_UPDATE;
	int ret;

	ret = dpmaif_poll_ready(dp->pd_base + PD_UL_ADD_DESC_CH(qno),
				DPMAIF_UL_ADD_NOT_READY);
	if (ret)
		return ret;
	dp_pd_write(dp, PD_UL_ADD_DESC_CH(qno), cmd);
	return dpmaif_poll_ready(dp->pd_base + PD_UL_ADD_DESC_CH(qno),
				 DPMAIF_UL_ADD_NOT_READY);
}

static void dpmaif_md_bus_remap(struct mtk_ccci_dpmaif *dp)
{
	u32 tmp = (u32)dp->md->bank0_ap_phy;
	u32 val;
	int i;

	/* MD domain=1, bank0=6, bank1=7 */
	dp_ao_write(dp, AO_MD_REMAP_DOMAIN, (1 << 0) | (1 << 8));
	dp_ao_write(dp, AO_MD_REMAP_CACHE, (6 << 0) | (7 << 8));

	/* 8 map registers covering Bank0 MAPA..D and Bank1 MAPA..D (32MB each) */
	for (i = 0; i < 4; i++) {
		val = ((tmp >> 24) & 0xff) |
		      (((tmp + 0x2000000) >> 8) & 0xff0000) |
		      BIT(16) | BIT(0);
		dp_ao_write(dp, AO_MD_REMAP_BANK0_MAPA + i * 4, val);
		tmp += 0x4000000;
	}
	for (i = 0; i < 4; i++) {
		val = ((tmp >> 24) & 0xff) |
		      (((tmp + 0x2000000) >> 8) & 0xff0000) |
		      BIT(16) | BIT(0);
		dp_ao_write(dp, AO_MD_REMAP_BANK1_MAPA + i * 4, val);
		tmp += 0x4000000;
	}

	val = dp_ao_read(dp, AO_MD_MISC_CFG1) | BIT(0);
	dp_ao_write(dp, AO_MD_MISC_CFG1, val);
}

static int dpmaif_hw_common_and_intr_init(struct mtk_ccci_dpmaif *dp)
{
	u32 val;
	int ret;

	/* Disable HW clock gating */
	dp_pd_write(dp, PD_MISC_CG_EN, 0x7f);

	/* WDMA outstanding and interval settings */
	val = dp_pd_read(dp, PD_WDMA_WR_CHNL_CMD_CON3);
	val = (val & ~(0xfU << 28)) | (0xeU << 28);
	dp_pd_write(dp, PD_WDMA_WR_CHNL_CMD_CON3, val);

	val = dp_pd_read(dp, PD_WDMA_WR_CMD_CON0) & 0xffff0000U;
	dp_pd_write(dp, PD_WDMA_WR_CMD_CON0, val);

	dpmaif_md_bus_remap(dp);

	dp_ao_write(dp, AO_UL_AP_L1TIMR0, BIT(9) | BIT(10) | BIT(15) | BIT(16));
	dp_pd_write(dp, PD_DL_RESERVE_RW, 0xff);

	/* UL L2 interrupts */
	dp_pd_write(dp, PD_MISC_AP_UL_L2TISAR0, 0xffffffffU);
	dp_ao_write(dp, AO_UL_AP_L2TIMCR0, DPMAIF_AP_UL_L2INTR_EN_MSK);
	dp_ao_write(dp, AO_UL_AP_L2TIMSR0, ~DPMAIF_AP_UL_L2INTR_EN_MSK);
	ret = readl_poll_timeout_atomic(dp->ao_base + AO_UL_AP_L2TIMR0, val,
					(val & DPMAIF_AP_UL_L2INTR_EN_MSK) !=
					DPMAIF_AP_UL_L2INTR_EN_MSK, 1, 20000);
	if (ret)
		return ret;

	/* DL L2 interrupts */
	dp_pd_write(dp, PD_MISC_AP_DL_L2TISAR0, 0xffffffffU);
	dp_ao_write(dp, AO_UL_APDL_L2TIMCR0, (u32)DPMAIF_AP_DL_L2INTR_EN_MSK);
	dp_ao_write(dp, AO_UL_APDL_L2TIMSR0, ~(u32)DPMAIF_AP_DL_L2INTR_EN_MSK);
	dpmaif_set_dl_intr_mask_ao(dp, ~(u32)DPMAIF_AP_DL_L2INTR_EN_MSK);
	ret = readl_poll_timeout_atomic(dp->ao_base + AO_UL_APDL_L2TIMR0, val,
					(val & DPMAIF_AP_DL_L2INTR_EN_MSK) !=
					DPMAIF_AP_DL_L2INTR_EN_MSK, 1, 20000);
	if (ret)
		return ret;

	/* Clear and unmask IP busy */
	dp_pd_write(dp, PD_MISC_AP_IP_BUSY, 0xffffffffU);
	dp_ao_write(dp, AO_UL_IP_BUSY_MASK, 0);
	return 0;
}

/* ---------- DL RX buffer allocation & NAPI poll ---------- */

static int dpmaif_alloc_bat_skbs(struct mtk_ccci_dpmaif *dp, u16 count, gfp_t gfp)
{
	u16 idx = dp->bat_wr_idx;
	u16 done = 0;

	while (done < count) {
		struct sk_buff *skb;
		dma_addr_t dma;
		unsigned int len;

		skb = __netdev_alloc_skb(NULL, DPMAIF_DL_BAT_BUF_SZ, gfp);
		if (!skb)
			break;
		len = skb_end_offset(skb);
		dma = dma_map_single(dp->dev, skb->data, len, DMA_FROM_DEVICE);
		if (dma_mapping_error(dp->dev, dma)) {
			dev_kfree_skb_any(skb);
			break;
		}

		dp->bat_base[idx].addr_lo = cpu_to_le32(lower_32_bits(dma));
		dp->bat_base[idx].addr_hi = cpu_to_le32(upper_32_bits(dma) & 0xff);
		dp->bat_ents[idx].skb = skb;
		dp->bat_ents[idx].dma_addr = dma;
		dp->bat_ents[idx].dma_len = len;
		dp->bat_used[idx] = 1;

		idx = ring_next(dp->bat_size, idx, 1);
		done++;
	}

	dma_wmb();
	dp->bat_wr_idx = idx;
	return done;
}

static int dpmaif_alloc_frg_pages(struct mtk_ccci_dpmaif *dp, u16 count, gfp_t gfp)
{
	u16 idx = dp->frg_wr_idx;
	u16 done = 0;
	unsigned int sz = L1_CACHE_ALIGN(DPMAIF_DL_FRG_BUF_SZ);

	while (done < count) {
		void *data;
		struct page *page;
		unsigned long off;
		dma_addr_t dma;

		data = napi_alloc_frag(sz);
		if (!data)
			break;
		page = virt_to_head_page(data);
		off = data - page_address(page);
		dma = dma_map_page(dp->dev, page, off, DPMAIF_DL_FRG_BUF_SZ,
				   DMA_FROM_DEVICE);
		if (dma_mapping_error(dp->dev, dma)) {
			put_page(page);
			break;
		}

		dp->frg_base[idx].addr_lo = cpu_to_le32(lower_32_bits(dma));
		dp->frg_base[idx].addr_hi = cpu_to_le32(upper_32_bits(dma) & 0xff);
		dp->frg_ents[idx].page = page;
		dp->frg_ents[idx].offset = off;
		dp->frg_ents[idx].dma_addr = dma;
		dp->frg_ents[idx].dma_len = DPMAIF_DL_FRG_BUF_SZ;
		dp->frg_used[idx] = 1;

		idx = ring_next(dp->frg_size, idx, 1);
		done++;
	}

	dma_wmb();
	dp->frg_wr_idx = idx;
	return done;
}

static u16 dpmaif_refill_bat(struct mtk_ccci_dpmaif *dp)
{
	u16 cur = dp->bat_rel_rd_idx;
	u16 cnt = 0;
	u16 added;

	while (cnt < dp->bat_size && dp->bat_used[cur] == 0) {
		cnt++;
		cur = ring_next(dp->bat_size, cur, 1);
	}
	if (!cnt)
		return 0;

	added = dpmaif_alloc_bat_skbs(dp, cnt, GFP_ATOMIC);
	dp->bat_rel_rd_idx = ring_next(dp->bat_size, dp->bat_rel_rd_idx, added);
	return added;
}

static u16 dpmaif_refill_frg(struct mtk_ccci_dpmaif *dp)
{
	u16 cur = dp->frg_rel_rd_idx;
	u16 cnt = 0;
	u16 added;

	while (cnt < dp->frg_size && dp->frg_used[cur] == 0) {
		cnt++;
		cur = ring_next(dp->frg_size, cur, 1);
	}
	if (!cnt)
		return 0;

	added = dpmaif_alloc_frg_pages(dp, cnt, GFP_ATOMIC);
	dp->frg_rel_rd_idx = ring_next(dp->frg_size, dp->frg_rel_rd_idx, added);
	return added;
}

static void dpmaif_deliver_skb(struct mtk_ccci_dpmaif *dp, int skb_idx)
{
	struct dpmaif_bat_skb_ent *ent = &dp->bat_ents[skb_idx];
	struct sk_buff *skb = ent->skb;
	struct net_device *ndev;

	ent->skb = NULL;
	dp->bat_used[skb_idx] = 0;

	if (!skb)
		return;

	if (dp->cur_dp || dp->cur_ch_id >= DPMAIF_CCMNI_NUM) {
		dev_kfree_skb_any(skb);
		return;
	}

	ndev = dp->netdevs[dp->cur_ch_id];
	if (!ndev || !(ndev->flags & IFF_UP)) {
		dev_kfree_skb_any(skb);
		return;
	}

	if (skb->len < 1) {
		dev_kfree_skb_any(skb);
		return;
	}

	switch (skb->data[0] & 0xf0) {
	case 0x40:
		skb->protocol = htons(ETH_P_IP);
		break;
	case 0x60:
		skb->protocol = htons(ETH_P_IPV6);
		break;
	default:
		ndev->stats.rx_dropped++;
		dev_kfree_skb_any(skb);
		return;
	}

	skb->dev = ndev;
	skb_reset_mac_header(skb);
	skb_reset_network_header(skb);
	skb->ip_summed = (dp->cur_csum == 0) ? CHECKSUM_UNNECESSARY : CHECKSUM_NONE;

	ndev->stats.rx_packets++;
	ndev->stats.rx_bytes += skb->len;
	napi_gro_receive(&dp->napi, skb);
}

static int mtk_ccci_dpmaif_napi_poll(struct napi_struct *napi, int budget)
{
	struct mtk_ccci_dpmaif *dp = container_of(napi, struct mtk_ccci_dpmaif, napi);
	u16 widx, avail;
	u16 pit_cnt = 0, bat_cnt = 0, frg_cnt = 0;
	int work_done = 0;

	if (!dp->started) {
		napi_complete(napi);
		return 0;
	}

	widx = dp_ao_read(dp, AO_DL_PIT_STA2) & 0xffff;
	dp->pit_wr_idx = widx;
	avail = ring_readable(dp->pit_size, dp->pit_rd_idx, widx);

	dma_rmb();

	while (avail > 0 && work_done < budget) {
		struct dpmaif_pit_desc *pit = &dp->pit_base[dp->pit_rd_idx];
		u32 w0 = le32_to_cpu(pit->w0);
		u32 w3 = le32_to_cpu(pit->w3);

		if (w3 & PIT_W3_IG) {
			dp->pit_reload_en = !!(w3 & PIT_W3_RELOAD_EN);
			dp->pit_dummy_cnt++;
		} else if (w0 & PIT_W0_PKT_TYPE) {
			/* MSG PIT */
			dp->cur_ch_id = FIELD_GET(PIT_MSG_CH_ID, w0);
			dp->cur_csum = FIELD_GET(PIT_MSG_CHECKSUM, w0);
			dp->cur_dp = !!(w0 & PIT_MSG_DP);
			dp->cur_skb_idx = -1;
		} else {
			/* Payload PD PIT */
			u16 bid = FIELD_GET(PIT_W0_BUF_ID, w0);
			u16 dlen = FIELD_GET(PIT_W0_DATA_LEN, w0);

			if (!(w0 & PIT_W0_BUF_TYPE)) {
				struct dpmaif_bat_skb_ent *ent;

				if (bid < dp->bat_size && dp->bat_ents[bid].skb) {
					ent = &dp->bat_ents[bid];
					dma_unmap_single(dp->dev, ent->dma_addr,
							 ent->dma_len, DMA_FROM_DEVICE);
					dp->cur_skb_idx = bid;
					if (dlen <= skb_tailroom(ent->skb)) {
						skb_put(ent->skb, dlen);
					} else {
						dev_kfree_skb_any(ent->skb);
						ent->skb = NULL;
						dp->bat_used[bid] = 0;
						dp->cur_skb_idx = -1;
					}
				}
			} else if (dp->cur_skb_idx >= 0 && bid < dp->frg_size &&
				   dp->frg_ents[bid].page) {
				struct dpmaif_bat_frg_ent *fent = &dp->frg_ents[bid];
				struct sk_buff *base = dp->bat_ents[dp->cur_skb_idx].skb;

				dma_unmap_page(dp->dev, fent->dma_addr,
					       fent->dma_len, DMA_FROM_DEVICE);
				if (base && skb_shinfo(base)->nr_frags < MAX_SKB_FRAGS) {
					skb_add_rx_frag(base,
							skb_shinfo(base)->nr_frags,
							fent->page, fent->offset,
							dlen, fent->dma_len);
				} else {
					put_page(fent->page);
				}
				fent->page = NULL;
				dp->frg_used[bid] = 0;
				frg_cnt += dpmaif_refill_frg(dp);
			}

			if (!(w0 & PIT_W0_C_BIT) && dp->cur_skb_idx >= 0) {
				dpmaif_deliver_skb(dp, dp->cur_skb_idx);
				dp->cur_skb_idx = -1;
				bat_cnt += dpmaif_refill_bat(dp);
				work_done++;
			}
		}

		dp->pit_rd_idx = ring_next(dp->pit_size, dp->pit_rd_idx, 1);
		pit_cnt++;
		avail--;
	}

	if (frg_cnt)
		dpmaif_dl_add_bat_cnt(dp, frg_cnt, true);
	if (bat_cnt)
		dpmaif_dl_add_bat_cnt(dp, bat_cnt, false);
	if (pit_cnt)
		dpmaif_dl_add_pit_cnt(dp, pit_cnt);

	if (dp->pit_reload_en && dp->pit_dummy_cnt) {
		int added = dpmaif_dl_add_apit_num(dp, dp->pit_dummy_cnt);

		if (added > 0) {
			dp->pit_dummy_idx += dp->pit_dummy_cnt;
			if (dp->pit_dummy_idx >= DPMAIF_DL_DUMMY_PIT_MAX)
				dp->pit_dummy_idx -= DPMAIF_DL_DUMMY_PIT_MAX;
			dp->pit_dummy_cnt = 0;
			dp->pit_reload_en = false;
		}
	}

	if (work_done < budget) {
		/* Re-check if more PIT entries arrived before re-enabling IRQ */
		widx = dp_ao_read(dp, AO_DL_PIT_STA2) & 0xffff;
		if (widx != dp->pit_rd_idx)
			return budget;
		if (napi_complete_done(napi, work_done))
			dpmaif_unmask_dl_irq(dp);
	}

	return work_done;
}

/* ---------- UL TX reclaim & send ---------- */

static void dpmaif_tx_reclaim_locked(struct dpmaif_txq *txq)
{
	u16 hw_rd_words = (dp_ao_read(txq->dp, AO_UL_CH_STA(txq->idx)) >> 16) & 0xffff;
	u16 hw_rd = hw_rd_words / DPMAIF_UL_DRB_WORDS;

	if (hw_rd >= txq->size)
		return;

	while (txq->rel_rd_idx != hw_rd) {
		struct dpmaif_drb_skb_ent *ent = &txq->skb_ents[txq->rel_rd_idx];

		if (!ent->is_msg && ent->dma_len) {
			dma_unmap_single(txq->dp->dev, ent->dma_addr,
					 ent->dma_len, DMA_TO_DEVICE);
			ent->dma_len = 0;
		}
		if (ent->is_last && ent->skb) {
			dev_consume_skb_any(ent->skb);
			ent->skb = NULL;
		}
		ent->is_msg = false;
		ent->is_last = false;
		txq->rel_rd_idx = ring_next(txq->size, txq->rel_rd_idx, 1);
	}
}

static void dpmaif_tx_reclaim_work(struct work_struct *work)
{
	struct dpmaif_txq *txq = container_of(work, struct dpmaif_txq, reclaim_work);
	unsigned long flags;

	spin_lock_irqsave(&txq->lock, flags);
	if (txq->started)
		dpmaif_tx_reclaim_locked(txq);
	spin_unlock_irqrestore(&txq->lock, flags);
}

static netdev_tx_t mtk_ccmni_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct mtk_ccmni_priv *priv = netdev_priv(ndev);
	struct mtk_ccci_dpmaif *dp = priv->dp;
	struct dpmaif_txq *txq = &dp->txq[0];
	unsigned long flags;
	u16 need, avail, idx;
	dma_addr_t dma;
	u32 len;

	if (!dp->started || !txq->started || skb->len < 1) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	if (skb_linearize(skb)) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	len = skb->len;
	need = 2; /* 1 MSG DRB + 1 PD DRB */

	spin_lock_irqsave(&txq->lock, flags);
	avail = ring_writeable(txq->size, txq->rel_rd_idx, txq->wr_idx);
	if (avail < need) {
		dpmaif_tx_reclaim_locked(txq);
		avail = ring_writeable(txq->size, txq->rel_rd_idx, txq->wr_idx);
		if (avail < need) {
			spin_unlock_irqrestore(&txq->lock, flags);
			ndev->stats.tx_dropped++;
			dev_kfree_skb_any(skb);
			return NETDEV_TX_OK;
		}
	}

	dma = dma_map_single(dp->dev, skb->data, len, DMA_TO_DEVICE);
	if (dma_mapping_error(dp->dev, dma)) {
		spin_unlock_irqrestore(&txq->lock, flags);
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	/* 1. MSG DRB */
	idx = txq->wr_idx;
	txq->drb_base[idx].w0 = cpu_to_le32(FIELD_PREP(DRB_W0_DTYP, 1) |
					    DRB_W0_C_BIT |
					    FIELD_PREP(DRB_W0_LEN, len));
	txq->drb_base[idx].w1 = cpu_to_le32(FIELD_PREP(DRB_MSG_CH_ID, priv->id));
	txq->skb_ents[idx].skb = skb;
	txq->skb_ents[idx].dma_addr = 0;
	txq->skb_ents[idx].dma_len = 0;
	txq->skb_ents[idx].is_msg = true;
	txq->skb_ents[idx].is_last = false;

	/* 2. PD DRB */
	idx = ring_next(txq->size, idx, 1);
	txq->drb_base[idx].w0 = cpu_to_le32(FIELD_PREP(DRB_W0_DTYP, 0) |
					    FIELD_PREP(DRB_PD_ADDR_EXT, upper_32_bits(dma) & 0xff) |
					    FIELD_PREP(DRB_W0_LEN, len));
	txq->drb_base[idx].w1 = cpu_to_le32(lower_32_bits(dma));
	txq->skb_ents[idx].skb = skb;
	txq->skb_ents[idx].dma_addr = dma;
	txq->skb_ents[idx].dma_len = len;
	txq->skb_ents[idx].is_msg = false;
	txq->skb_ents[idx].is_last = true;

	txq->wr_idx = ring_next(txq->size, idx, 1);
	dma_wmb();

	if (dpmaif_ul_add_wcnt(dp, txq->idx, need * DPMAIF_UL_DRB_WORDS)) {
		dev_warn_ratelimited(dp->dev, "DPMAIF UL doorbell timeout\n");
		ndev->stats.tx_errors++;
	} else {
		ndev->stats.tx_packets++;
		ndev->stats.tx_bytes += len;
	}

	spin_unlock_irqrestore(&txq->lock, flags);
	return NETDEV_TX_OK;
}

static int mtk_ccmni_open(struct net_device *ndev)
{
	netif_start_queue(ndev);
	return 0;
}

static int mtk_ccmni_stop(struct net_device *ndev)
{
	netif_stop_queue(ndev);
	return 0;
}

static const struct net_device_ops mtk_ccmni_netdev_ops = {
	.ndo_open	= mtk_ccmni_open,
	.ndo_stop	= mtk_ccmni_stop,
	.ndo_start_xmit	= mtk_ccmni_xmit,
};

static void mtk_ccmni_setup(struct net_device *ndev)
{
	ndev->netdev_ops = &mtk_ccmni_netdev_ops;
	ndev->type = ARPHRD_NONE;
	ndev->flags = IFF_POINTOPOINT | IFF_NOARP;
	ndev->mtu = 1500;
	ndev->min_mtu = 68;
	ndev->max_mtu = 3000;
	ndev->tx_queue_len = 1000;
	ndev->hard_header_len = 0;
	ndev->addr_len = 0;
}

/* ---------- Interrupt handler ---------- */

static irqreturn_t mtk_ccci_dpmaif_isr(int irq, void *data)
{
	struct mtk_ccci_dpmaif *dp = data;
	u32 dl_sta, dl_msk, ul_sta, ul_msk, busy;
	int i;

	dl_sta = dp_pd_read(dp, PD_MISC_AP_DL_L2TISAR0);
	dl_msk = dp_ao_read(dp, AO_UL_APDL_L2TIMR0);
	ul_sta = dp_pd_read(dp, PD_MISC_AP_UL_L2TISAR0);
	ul_msk = dp_ao_read(dp, AO_UL_AP_L2TIMR0);

	busy = dp_pd_read(dp, PD_MISC_AP_IP_BUSY);
	if (busy)
		dp_pd_write(dp, PD_MISC_AP_IP_BUSY, busy);

	if (ul_sta) {
		ul_sta &= ~ul_msk;
		dp_pd_write(dp, PD_MISC_AP_UL_L2TISAR0, ul_sta);
		if (ul_sta & DPMAIF_UL_INT_QDONE_MSK) {
			for (i = 0; i < DPMAIF_TXQ_NUM; i++) {
				if (ul_sta & BIT(i))
					queue_work(dp->md->wq,
						   &dp->txq[i].reclaim_work);
			}
		}
	}

	if (dl_sta) {
		dl_sta &= ~dl_msk;
		dp_pd_write(dp, PD_MISC_AP_DL_L2TISAR0, dl_sta);
		if (dl_sta & DPMAIF_DL_INT_QDONE_MSK) {
			dpmaif_mask_dl_irq(dp);
			napi_schedule(&dp->napi);
		}
	}

	return IRQ_HANDLED;
}

/* ---------- Lifecycle: init / start / stop / fini ---------- */

static void dpmaif_free_rx_buffers(struct mtk_ccci_dpmaif *dp)
{
	int i;

	for (i = 0; i < dp->bat_size; i++) {
		if (dp->bat_ents[i].skb) {
			dma_unmap_single(dp->dev, dp->bat_ents[i].dma_addr,
					 dp->bat_ents[i].dma_len, DMA_FROM_DEVICE);
			dev_kfree_skb_any(dp->bat_ents[i].skb);
			dp->bat_ents[i].skb = NULL;
		}
		dp->bat_used[i] = 0;
	}
	for (i = 0; i < dp->frg_size; i++) {
		if (dp->frg_ents[i].page) {
			dma_unmap_page(dp->dev, dp->frg_ents[i].dma_addr,
				       dp->frg_ents[i].dma_len, DMA_FROM_DEVICE);
			put_page(dp->frg_ents[i].page);
			dp->frg_ents[i].page = NULL;
		}
		dp->frg_used[i] = 0;
	}
}

static void dpmaif_free_tx_buffers(struct mtk_ccci_dpmaif *dp)
{
	int q, i;

	for (q = 0; q < DPMAIF_TXQ_NUM; q++) {
		struct dpmaif_txq *txq = &dp->txq[q];
		unsigned long flags;

		spin_lock_irqsave(&txq->lock, flags);
		txq->started = false;
		for (i = 0; i < txq->size; i++) {
			struct dpmaif_drb_skb_ent *ent = &txq->skb_ents[i];

			if (!ent->is_msg && ent->dma_len) {
				dma_unmap_single(dp->dev, ent->dma_addr,
						 ent->dma_len, DMA_TO_DEVICE);
				ent->dma_len = 0;
			}
			if (ent->is_last && ent->skb) {
				dev_kfree_skb_any(ent->skb);
				ent->skb = NULL;
			}
			ent->is_msg = false;
			ent->is_last = false;
		}
		txq->wr_idx = 0;
		txq->rel_rd_idx = 0;
		spin_unlock_irqrestore(&txq->lock, flags);
		cancel_work_sync(&txq->reclaim_work);
	}
}

static void dpmaif_hw_reset(struct mtk_ccci_dpmaif *dp)
{
	if (dp->infracfg_mem)
		regmap_update_bits(dp->infracfg_mem, 0, INFRA_PROT_DPMAIF_BIT, 0);

	/* Pulse AO then PD reset in infracfg_ao */
	regmap_write(dp->md->infracfg_ao, INFRA_RST0_REG_AO, DPMAIF_AO_RST_MASK);
	udelay(10);
	regmap_write(dp->md->infracfg_ao, INFRA_RST1_REG_AO, DPMAIF_AO_RST_MASK);

	regmap_write(dp->md->infracfg_ao, INFRA_RST0_REG_PD, DPMAIF_PD_RST_MASK);
	udelay(10);
	regmap_write(dp->md->infracfg_ao, INFRA_RST1_REG_PD, DPMAIF_PD_RST_MASK);
}

int mtk_ccci_dpmaif_start(struct mtk_ccci *md)
{
	struct mtk_ccci_dpmaif *dp = md->dpmaif;
	u32 val;
	int i, ret, added;

	if (!dp || dp->started)
		return 0;

	/* Configure MD->AP wakeup mask in infracfg_ao */
	regmap_update_bits(md->infracfg_ao, INFRA_DPMAIF_CTRL_REG,
			   DPMAIF_IP_BUSY_MASK, BIT(12));

	/* Release DPMAIF bus protect in infracfg_ao_mem */
	if (dp->infracfg_mem)
		regmap_update_bits(dp->infracfg_mem, 0,
				   INFRA_PROT_DPMAIF_BIT, INFRA_PROT_DPMAIF_BIT);

	ret = dpmaif_hw_common_and_intr_init(dp);
	if (ret) {
		dev_err(dp->dev, "DPMAIF common/intr HW init failed: %d\n", ret);
		return ret;
	}

	/* Reset SW indices */
	dp->pit_rd_idx = 0;
	dp->pit_wr_idx = 0;
	dp->pit_dummy_cnt = 0;
	dp->pit_dummy_idx = DPMAIF_DL_DUMMY_PIT_AIDX;
	dp->pit_reload_en = false;
	dp->bat_wr_idx = 0;
	dp->bat_rel_rd_idx = 0;
	dp->frg_wr_idx = 0;
	dp->frg_rel_rd_idx = 0;
	dp->cur_skb_idx = -1;

	memset(dp->pit_base, 0, dp->pit_size * sizeof(*dp->pit_base));
	memset(dp->bat_base, 0, dp->bat_size * sizeof(*dp->bat_base));
	memset(dp->frg_base, 0, dp->frg_size * sizeof(*dp->frg_base));

	/* DL common settings */
	val = dp_ao_read(dp, AO_DL_PKTINFO_CON0);
	val = (val & ~0xffff0000U) | (1U << 16);		/* bid_maxcnt = 1 */
	val = (val & ~0x0000ff00U) | ((DPMAIF_DL_BAT_REMAIN_MIN / 16) << 8);
	val = (val & ~0x000000ffU) | (DPMAIF_DL_CHK_RB_PIT_NUM & 0xff);
	dp_ao_write(dp, AO_DL_PKTINFO_CON0, val);

	dp_ao_write(dp, AO_DL_PKTINFO_CON1, DPMAIF_DL_MTU_SZ);

	val = dp_ao_read(dp, AO_DL_PKTINFO_CON2);
	val = (val & ~0xff000000U) | (DPMAIF_DL_CHK_PIT_NUM << 24);
	val = (val & ~0x0001ff00U) | ((DPMAIF_DL_BAT_BUF_SZ / 128) << 8);
	val &= ~0x000000ffU;					/* rsv_len = 0 */
	dp_ao_write(dp, AO_DL_PKTINFO_CON2, val);

	val = dp_ao_read(dp, AO_DL_RDY_CHK_THRES);
	val = (val & ~(0x3U << 22)) | BIT(23);			/* align 64B */
	val = (val & ~(0x3fU << 16)) | (DPMAIF_DL_CHK_BAT_NUM << 16);
	val |= BIT(13);						/* PIT burst en */
	val |= BIT(31);						/* HW checksum en */
	dp_ao_write(dp, AO_DL_RDY_CHK_THRES, val);

	/* Dummy PIT AP index + notify MD */
	val = dp_pd_read(dp, PD_DL_PIT_INIT_CON3);
	val = (val & ~0xffff0000U) | (DPMAIF_DL_DUMMY_PIT_AIDX << 16) | DPMAIF_PIT_EN_MSK;
	dp_pd_write(dp, PD_DL_PIT_INIT_CON3, val);
	dp_pd_write(dp, PD_UL_RESERVE_RW, DPMAIF_DL_DUMMY_PIT_AIDX | DPMAIF_MD_DUMMYPIT_EN);

	/* PIT base & size */
	dp_pd_write(dp, PD_DL_PIT_INIT_CON0, lower_32_bits(dp->pit_dma));
	val = ((upper_32_bits(dp->pit_dma) & 0xff) << 24) | (dp->pit_size & 0xffff);
	dp_pd_write(dp, PD_DL_PIT_INIT_CON1, val);

	/* Normal BAT base & size (disable BAT until SKBs populated), enable BAT cache */
	dp_pd_write(dp, PD_DL_BAT_INIT_CON0, lower_32_bits(dp->bat_dma));
	val = ((upper_32_bits(dp->bat_dma) & 0xff) << 24) |
	      BIT(22) | /* BAT cache en */
	      (dp->bat_size & 0xffff);
	dp_pd_write(dp, PD_DL_BAT_INIT_CON1, val);

	ret = dpmaif_dl_bat_init_done(dp, false, true);
	if (ret) {
		dev_err(dp->dev, "DPMAIF BAT init timeout\n");
		return ret;
	}
	ret = dpmaif_dl_pit_init_done(dp, DPMAIF_DL_PIT_INIT_ALLSET);
	if (ret) {
		dev_err(dp->dev, "DPMAIF PIT init timeout\n");
		return ret;
	}

	/* Fragment BAT config */
	val = dp_ao_read(dp, AO_DL_RDY_CHK_FRG_THRES);
	val |= BIT(28);						/* FRG feature en */
	val = (val & ~(0xffU << 8)) | ((DPMAIF_DL_FRG_BUF_SZ / 128) << 8);
	val = (val & ~0xffU) | (DPMAIF_DL_CHK_FRG_NUM & 0xff);
	dp_ao_write(dp, AO_DL_RDY_CHK_FRG_THRES, val);

	dp_pd_write(dp, PD_DL_BAT_INIT_CON0, lower_32_bits(dp->frg_dma));
	val = ((upper_32_bits(dp->frg_dma) & 0xff) << 24) |
	      BIT(22) | (dp->frg_size & 0xffff);
	dp_pd_write(dp, PD_DL_BAT_INIT_CON1, val);
	ret = dpmaif_dl_bat_init_done(dp, true, true);
	if (ret) {
		dev_err(dp->dev, "DPMAIF FRG BAT init timeout\n");
		return ret;
	}

	/* Populate initial RX BAT & FRG buffers */
	added = dpmaif_alloc_bat_skbs(dp, dp->bat_size - 1, GFP_KERNEL);
	if (added <= 0) {
		dev_err(dp->dev, "DPMAIF initial BAT SKB alloc failed\n");
		return -ENOMEM;
	}
	ret = dpmaif_dl_add_bat_cnt(dp, added, false);
	if (ret)
		goto err_free_rx;

	added = dpmaif_alloc_frg_pages(dp, dp->frg_size - 1, GFP_KERNEL);
	if (added <= 0) {
		dev_err(dp->dev, "DPMAIF initial FRG alloc failed\n");
		ret = -ENOMEM;
		goto err_free_rx;
	}
	ret = dpmaif_dl_add_bat_cnt(dp, added, true);
	if (ret)
		goto err_free_rx;

	/* Enable FRG BAT then normal BAT */
	val = dp_pd_read(dp, PD_DL_BAT_INIT_CON1) | DPMAIF_BAT_EN_MSK;
	dp_pd_write(dp, PD_DL_BAT_INIT_CON1, val);
	ret = dpmaif_dl_bat_init_done(dp, true, false);
	if (ret)
		goto err_free_rx;

	val = dp_pd_read(dp, PD_DL_BAT_INIT_CON1) | DPMAIF_BAT_EN_MSK;
	dp_pd_write(dp, PD_DL_BAT_INIT_CON1, val);
	ret = dpmaif_dl_bat_init_done(dp, false, false);
	if (ret)
		goto err_free_rx;

	/* UL TX queues init */
	for (i = 0; i < DPMAIF_TXQ_NUM; i++) {
		struct dpmaif_txq *txq = &dp->txq[i];

		txq->wr_idx = 0;
		txq->rel_rd_idx = 0;
		memset(txq->drb_base, 0, txq->size * sizeof(*txq->drb_base));

		dp_ao_write(dp, AO_UL_CHNL_CON0(i), lower_32_bits(txq->drb_dma));
		val = ((upper_32_bits(txq->drb_dma) & 0xff) << 24) |
		      ((txq->size * DPMAIF_UL_DRB_WORDS) & 0xffff);
		dp_ao_write(dp, AO_UL_CHNL_CON1(i), val);

		val = dp_ao_read(dp, AO_UL_CHNL_ARB0);
		val |= BIT(i) | BIT(i + 8);
		dp_ao_write(dp, AO_UL_CHNL_ARB0, val);
		txq->started = true;
	}

	dp->started = true;
	napi_enable(&dp->napi);
	if (!dp->irq_enabled) {
		enable_irq(dp->irq);
		dp->irq_enabled = true;
	}

	for (i = 0; i < DPMAIF_CCMNI_NUM; i++) {
		if (dp->netdevs[i])
			netif_carrier_on(dp->netdevs[i]);
	}

	dev_info(dp->dev, "DPMAIF started (PIT=%u BAT=%u FRG=%u DRB=%u, %u ccmni netdevs)\n",
		 dp->pit_size, dp->bat_size, dp->frg_size, DPMAIF_UL_DRB_CNT,
		 DPMAIF_CCMNI_NUM);
	return 0;

err_free_rx:
	dpmaif_free_rx_buffers(dp);
	return ret;
}

void mtk_ccci_dpmaif_stop(struct mtk_ccci *md)
{
	struct mtk_ccci_dpmaif *dp = md->dpmaif;
	u32 val;
	int i;

	if (!dp || !dp->started)
		return;

	dp->started = false;

	for (i = 0; i < DPMAIF_CCMNI_NUM; i++) {
		if (dp->netdevs[i])
			netif_carrier_off(dp->netdevs[i]);
	}

	if (dp->irq_enabled) {
		disable_irq(dp->irq);
		dp->irq_enabled = false;
	}
	napi_disable(&dp->napi);

	/* Stop UL arbiter */
	val = dp_ao_read(dp, AO_UL_CHNL_ARB0) & ~DPMAIF_UL_ALL_QUE_ARB_EN;
	dp_ao_write(dp, AO_UL_CHNL_ARB0, val);
	readl_poll_timeout_atomic(dp->pd_base + PD_UL_DBG_STA2, val,
				  ((val >> DPMAIF_UL_IDLE_STS_SHIFT) &
				   DPMAIF_UL_IDLE_STS_MSK) == DPMAIF_UL_IDLE_STS,
				  10, 10000);

	/* Stop DL BAT/FRG/PIT */
	val = dp_pd_read(dp, PD_DL_BAT_INIT_CON1) & ~DPMAIF_BAT_EN_MSK;
	dp_pd_write(dp, PD_DL_BAT_INIT_CON1, val);
	dpmaif_dl_bat_init_done(dp, false, false);
	dpmaif_dl_bat_init_done(dp, true, false);
	readl_poll_timeout_atomic(dp->pd_base + PD_DL_DBG_STA1, val,
				  (val & DPMAIF_DL_IDLE_STS), 10, 10000);

	dpmaif_free_tx_buffers(dp);
	dpmaif_free_rx_buffers(dp);
	dpmaif_hw_reset(dp);
	dev_info(dp->dev, "DPMAIF stopped\n");
}

int mtk_ccci_dpmaif_init(struct mtk_ccci *md)
{
	struct platform_device *pdev = to_platform_device(md->dev);
	struct mtk_ccci_dpmaif *dp;
	struct resource *res;
	int i, ret;

	/* Optional until DT provides DPMAIF resources */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dpmaif_ao");
	if (!res) {
		dev_info(md->dev, "DPMAIF DT resources absent, data plane disabled\n");
		return 0;
	}

	dp = devm_kzalloc(md->dev, sizeof(*dp), GFP_KERNEL);
	if (!dp)
		return -ENOMEM;

	dp->md = md;
	dp->dev = md->dev;

	dp->ao_base = devm_ioremap_resource(md->dev, res);
	if (IS_ERR(dp->ao_base))
		return PTR_ERR(dp->ao_base);

	dp->pd_base = devm_platform_ioremap_resource_byname(pdev, "dpmaif_pd");
	if (IS_ERR(dp->pd_base))
		return PTR_ERR(dp->pd_base);

	dp->md_misc_base = devm_platform_ioremap_resource_byname(pdev, "dpmaif_md_misc");
	if (IS_ERR(dp->md_misc_base))
		return PTR_ERR(dp->md_misc_base);

	dp->sram_base = devm_platform_ioremap_resource_byname(pdev, "dpmaif_sram");
	if (IS_ERR(dp->sram_base))
		return PTR_ERR(dp->sram_base);

	dp->infracfg_mem = syscon_regmap_lookup_by_phandle(md->dev->of_node,
							   "mediatek,infracfg-mem");
	if (IS_ERR(dp->infracfg_mem)) {
		dev_warn(md->dev, "no mediatek,infracfg-mem syscon (%ld)\n",
			 PTR_ERR(dp->infracfg_mem));
		dp->infracfg_mem = NULL;
	}

	dp->irq = platform_get_irq_byname(pdev, "dpmaif");
	if (dp->irq < 0)
		return dp->irq;

	/* Allocate DL descriptor rings */
	dp->pit_size = DPMAIF_DL_PIT_CNT;
	dp->bat_size = DPMAIF_DL_BAT_CNT;
	dp->frg_size = DPMAIF_DL_FRG_CNT;

	dp->pit_base = dmam_alloc_coherent(md->dev,
					   dp->pit_size * sizeof(*dp->pit_base),
					   &dp->pit_dma, GFP_KERNEL);
	dp->bat_base = dmam_alloc_coherent(md->dev,
					   dp->bat_size * sizeof(*dp->bat_base),
					   &dp->bat_dma, GFP_KERNEL);
	dp->frg_base = dmam_alloc_coherent(md->dev,
					   dp->frg_size * sizeof(*dp->frg_base),
					   &dp->frg_dma, GFP_KERNEL);
	dp->bat_ents = devm_kcalloc(md->dev, dp->bat_size, sizeof(*dp->bat_ents), GFP_KERNEL);
	dp->bat_used = devm_kcalloc(md->dev, dp->bat_size, sizeof(*dp->bat_used), GFP_KERNEL);
	dp->frg_ents = devm_kcalloc(md->dev, dp->frg_size, sizeof(*dp->frg_ents), GFP_KERNEL);
	dp->frg_used = devm_kcalloc(md->dev, dp->frg_size, sizeof(*dp->frg_used), GFP_KERNEL);
	if (!dp->pit_base || !dp->bat_base || !dp->frg_base ||
	    !dp->bat_ents || !dp->bat_used || !dp->frg_ents || !dp->frg_used)
		return -ENOMEM;

	/* Allocate UL TX queues */
	for (i = 0; i < DPMAIF_TXQ_NUM; i++) {
		struct dpmaif_txq *txq = &dp->txq[i];

		txq->dp = dp;
		txq->idx = i;
		txq->size = DPMAIF_UL_DRB_CNT;
		spin_lock_init(&txq->lock);
		INIT_WORK(&txq->reclaim_work, dpmaif_tx_reclaim_work);

		txq->drb_base = dmam_alloc_coherent(md->dev,
						    txq->size * sizeof(*txq->drb_base),
						    &txq->drb_dma, GFP_KERNEL);
		txq->skb_ents = devm_kcalloc(md->dev, txq->size,
					     sizeof(*txq->skb_ents), GFP_KERNEL);
		if (!txq->drb_base || !txq->skb_ents)
			return -ENOMEM;
	}

	/* NAPI on shared dummy netdev */
	dp->napi_dev = alloc_netdev_dummy(0);
	if (!dp->napi_dev)
		return -ENOMEM;
	netif_napi_add_weight(dp->napi_dev, &dp->napi, mtk_ccci_dpmaif_napi_poll, 64);

	/* Register IRQ disabled until dpmaif_start */
	irq_set_status_flags(dp->irq, IRQ_NOAUTOEN);
	ret = devm_request_irq(md->dev, dp->irq, mtk_ccci_dpmaif_isr,
			       IRQF_TRIGGER_NONE, "mtk-ccci-dpmaif", dp);
	if (ret) {
		dev_err(md->dev, "failed to request DPMAIF IRQ %d: %d\n", dp->irq, ret);
		goto err_napi;
	}

	/* Register ccmni0..ccmni7 */
	for (i = 0; i < DPMAIF_CCMNI_NUM; i++) {
		struct net_device *ndev;
		struct mtk_ccmni_priv *priv;
		char name[IFNAMSIZ];

		snprintf(name, sizeof(name), "ccmni%d", i);
		ndev = alloc_netdev(sizeof(*priv), name, NET_NAME_ENUM, mtk_ccmni_setup);
		if (!ndev) {
			ret = -ENOMEM;
			goto err_netdevs;
		}
		SET_NETDEV_DEV(ndev, md->dev);
		priv = netdev_priv(ndev);
		priv->dp = dp;
		priv->id = i;
		netif_carrier_off(ndev);

		ret = register_netdev(ndev);
		if (ret) {
			free_netdev(ndev);
			goto err_netdevs;
		}
		dp->netdevs[i] = ndev;
	}

	md->dpmaif = dp;
	return 0;

err_netdevs:
	while (--i >= 0) {
		if (dp->netdevs[i]) {
			unregister_netdev(dp->netdevs[i]);
			free_netdev(dp->netdevs[i]);
			dp->netdevs[i] = NULL;
		}
	}
err_napi:
	netif_napi_del(&dp->napi);
	free_netdev(dp->napi_dev);
	return ret;
}

void mtk_ccci_dpmaif_fini(struct mtk_ccci *md)
{
	struct mtk_ccci_dpmaif *dp = md->dpmaif;
	int i;

	if (!dp)
		return;

	mtk_ccci_dpmaif_stop(md);

	for (i = 0; i < DPMAIF_CCMNI_NUM; i++) {
		if (dp->netdevs[i]) {
			unregister_netdev(dp->netdevs[i]);
			free_netdev(dp->netdevs[i]);
			dp->netdevs[i] = NULL;
		}
	}

	netif_napi_del(&dp->napi);
	free_netdev(dp->napi_dev);
	md->dpmaif = NULL;
}
