// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek connectivity subsystem (consys) SoC Bluetooth driver
 *
 * Drives the integrated BGFSYS Bluetooth core on MediaTek SoCs such as
 * MT6877 (soc5_0) behind mtk-consys, loading MCU and Bluetooth firmware
 * into shared consys EMI memory and exchanging HCI H:4 frames over BTIF.
 */

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/kfifo.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk-consys.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/usb.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>
#include <net/bluetooth/hci_h4.h>

#include "btmtk.h"

/* Conninfra register offsets from 0x18000000 */
#define CONN_RGU_BGF_ON_TOP_PWR_CTL		0x00020
#define CONN_RGU_BGF_PWR_KEY			GENMASK(31, 16)
#define CONN_RGU_BGF_PWR_KEY_VAL		0x4254
#define CONN_RGU_BGF_PWR_ON			BIT(7)
#define CONN_RGU_BGF_CPU_SW_RST			0x00124
#define CONN_RGU_BGF_CPU_SW_RST_B		BIT(0)
#define CONN_RGU_BGF_ON_TOP_PWR_ACK		0x00414
#define CONN_RGU_BGF_ON_PWR_ACK_MASK		GENMASK(25, 24)
#define CONN_RGU_BGF_OFF_TOP_PWR_ACK		0x00424
#define CONN_RGU_BGF_OFF_PWR_ACK_B		BIT(24)
#define CONN_RGU_BGF_OFF_PWR_ACK_S		BIT(0)

#define CONN_CFG_VERSION			0x01000
#define CONN_CFG_VERSION_MT6877			0x02060002
#define CONN_CFG_BT_PWRCTLCR0			0x01208
#define CONN_CFG_BT_FUNC_EN			BIT(0)
#define CONN_CFG_EMI_CTL_BT			0x01418
#define CONN_CFG_EMI_CTL_BT_EMI_REQ		BIT(0)
#define CONN_CFG_EMI_CTL_BT_SRCCLKENA		BIT(1)
#define CONN_CFG_EMI_CTL_BT_AP_BUS_REQ		BIT(2)
#define CONN_CFG_EMI_CTL_BT_APSRC_REQ		BIT(3)
#define CONN_CFG_EMI_CTL_BT_INFRA_REQ		BIT(5)

#define CONN_CFG_CONN2BT_SLP_CTL		0x01550
#define CONN_CFG_CONN2BT_SLP_STA		0x01554
#define CONN_CFG_BT2CONN_SLP_CTL		0x01560
#define CONN_CFG_BT2CONN_SLP_STA		0x01564
#define CONN_GALS_SLP_TX_EN			BIT(0)
#define CONN_GALS_SLP_RX_EN			BIT(4)
#define CONN_GALS_SLP_RX_ACK			BIT(22)
#define CONN_GALS_SLP_TX_ACK			BIT(23)

#define CONN_WT_SLP_TOP_CK_2			0x05128
#define CONN_WT_SLP_TOP_CK_EN			BIT(0)
#define CONN_WT_SLP_TOP_CK_BUSY			BIT(1)

#define CONN_BGF_SW_IRQ_STATUS			0x3f010
#define CONN_BGF_SW_IRQ_RESET			0x3f014
#define CONN_BGF_SW_IRQ_FW_LOG			BIT(0)
#define CONN_BGF_SW_IRQ_SUBSYS_RST		BIT(1)
#define CONN_BGF_SW_IRQ_WHOLE_RST		BIT(2)

#define CONN_SYSRAM_BASE			0x50000
#define CONN_SYSRAM_CAL_SIZE			0x01000
#define CONN_CAL_READY_PATTERN			0x5ad02ea5

#define CONN_HOST_BGF_LPCTL			0x60030
#define CONN_HOST_BGF_SET_FW_OWN		BIT(0)
#define CONN_HOST_BGF_CLR_FW_OWN		BIT(1)
#define CONN_HOST_BGF_OWNER_SYNC		BIT(2)
#define CONN_HOST_BGF_IRQ_STAT			0x60034
#define CONN_HOST_BGF_IRQ_FW_OWN_CLR		BIT(0)
#define CONN_HOST_BGF_IRQ_STAT2			0x6003c
#define CONN_HOST_BGF_IRQ_FW_OWN_SET		BIT(0)
#define CONN_HOST_WAKEUP_BT			0x601a8
#define CONN_HOST_WAKEUP_BT_EN			BIT(0)
#define CONN_HOST_BGF_MCU_PC			0x6022c
#define CONN_HOST_BGF_MAILBOX_DBG		0x60268

#define CONN_SEMA_BGF_REL_START			0x71200
#define CONN_SEMA_BGF_REL_END			0x71260

/* BGFSYS register offsets from 0x18800000 */
#define BGF_MCCR				0x00100
#define BGF_MCCR_AHB_AUTO_DIS			BIT(31)
#define BGF_MCCR_SET				0x00104
#define BGF_MCCR_AHB_STOP			BIT(2)
#define BGF_MCU_CFG_SW_DBG_CTL			0x0016c
#define BGF_MCU_ROM_IDLE			0x1d1e
#define BGF_IP_VERSION				0x12010
#define BGF_IP_VERSION_MT6877			0x02040200

/* BTIF register offsets from 0x1100c000 */
#define BTIF_RBR				0x00
#define BTIF_THR				0x00
#define BTIF_IER				0x04
#define BTIF_IER_RXFEN				BIT(0)
#define BTIF_IER_TXEEN				BIT(1)
#define BTIF_IIR				0x08
#define BTIF_IIR_NINT				BIT(0)
#define BTIF_IIR_TX_EMPTY			BIT(1)
#define BTIF_FIFOCTRL				0x08
#define BTIF_FIFOCTRL_CLR_RX			BIT(1)
#define BTIF_FIFOCTRL_CLR_TX			BIT(2)
#define BTIF_FAKELCR				0x0c
#define BTIF_LSR				0x14
#define BTIF_LSR_DR				BIT(0)
#define BTIF_LSR_THRE				BIT(5)
#define BTIF_LSR_TEMT				BIT(6)
#define BTIF_SLEEP_EN				0x48
#define BTIF_DMA_EN				0x4c
#define BTIF_DMA_EN_AUTORST			BIT(2)
#define BTIF_TRI_LVL				0x60
#define BTIF_TRI_LVL_TX(x)			((x) & 0xf)
#define BTIF_TRI_LVL_RX(x)			(((x) & 0x7) << 4)
#define BTIF_HANDSHAKE				0x6c
#define BTIF_HANDSHAKE_EN			BIT(0)

#define BTIF_TX_FIFO_SIZE			16
#define BTIF_TX_FIFO_THRE			8
#define BTIF_RX_FIFO_THRE			1

#define BTMTKSOC_TX_FIFO_SIZE			4096
#define BTMTKSOC_RX_FIFO_SIZE			16384
#define BTMTKSOC_IDLE_SLEEP_MS			500

/* WMT over HCI definitions for Connac 2.0 BGFSYS */
#define BTMTKSOC_WMT_OPCODE_FUNC_CTRL		0x06
#define BTMTKSOC_WMT_OPCODE_RF_CAL		0x14
#define BTMTKSOC_WMT_RF_CAL_BACKUP		0x03

struct btmtksoc_emi_hdr {
	u8 date_time[16];
	u8 plat[4];
	__be16 hw_ver;
	__be16 sw_ver;
	u8 emi_addr[4];
	__le32 subsys_id;
	u8 reserved[14];
	__le16 crc;
} __packed;

struct btmtksoc_wmt_rf_cal_evt {
	u8 status;
	u8 subop;
	__le32 start_addr;
	__le16 data_len;
	__le32 ready_addr;
} __packed;

enum {
	BTMTKSOC_TX_WAIT_VND_EVT,
};

struct btmtksoc {
	struct device *dev;
	struct hci_dev *hdev;
	struct mtk_consys *consys;

	void __iomem *conn_base;
	void __iomem *bgf_base;
	void __iomem *btif_base;
	struct clk *btif_clk;

	int btif_irq;
	int wakeup_irq;
	int sw_irq;

	const char *mcu_fw;
	const char *bt_fw;

	struct workqueue_struct *wq;
	struct work_struct tx_work;
	struct delayed_work sleep_work;

	struct sk_buff_head txq;
	struct sk_buff *rx_skb;
	struct sk_buff *evt_skb;
	u8 h4_alignment;
	u8 h4_padding;

	DECLARE_KFIFO(tx_fifo, u8, BTMTKSOC_TX_FIFO_SIZE);
	DECLARE_KFIFO(rx_fifo, u8, BTMTKSOC_RX_FIFO_SIZE);
	spinlock_t btif_lock;
	wait_queue_head_t tx_waitq;
	bool tx_irq_en;
	unsigned long rx_overrun;

	unsigned long flags;
	unsigned long last_rx_jiffies;
	atomic_t wakeup_irq_en;
	bool running;
	bool drv_own;
	bool allow_sleep;

	/* Cached RF calibration data restored across BT off/on cycles */
	u8 *cal_data;
	u32 cal_start_addr;
	u32 cal_ready_addr;
	u16 cal_len;
};

static inline u32 conn_rr(struct btmtksoc *bdev, u32 offs)
{
	return readl(bdev->conn_base + offs);
}

static inline void conn_wr(struct btmtksoc *bdev, u32 offs, u32 val)
{
	writel(val, bdev->conn_base + offs);
}

static inline void conn_rmw(struct btmtksoc *bdev, u32 offs, u32 mask, u32 val)
{
	u32 v = readl(bdev->conn_base + offs);

	v = (v & ~mask) | (val & mask);
	writel(v, bdev->conn_base + offs);
}

static inline void conn_set(struct btmtksoc *bdev, u32 offs, u32 bits)
{
	conn_rmw(bdev, offs, bits, bits);
}

static inline void conn_clr(struct btmtksoc *bdev, u32 offs, u32 bits)
{
	conn_rmw(bdev, offs, bits, 0);
}

static inline void btif_rmw(struct btmtksoc *bdev, u32 offs, u32 mask, u32 val)
{
	u32 v = readl(bdev->btif_base + offs);

	v = (v & ~mask) | (val & mask);
	writel(v, bdev->btif_base + offs);
}

static void btmtksoc_enable_wakeup_irq(struct btmtksoc *bdev)
{
	if (atomic_cmpxchg(&bdev->wakeup_irq_en, 0, 1) == 0)
		enable_irq(bdev->wakeup_irq);
}

static void btmtksoc_disable_wakeup_irq_nosync(struct btmtksoc *bdev)
{
	if (atomic_cmpxchg(&bdev->wakeup_irq_en, 1, 0) == 1)
		disable_irq_nosync(bdev->wakeup_irq);
}

static void btmtksoc_disable_wakeup_irq(struct btmtksoc *bdev)
{
	if (atomic_cmpxchg(&bdev->wakeup_irq_en, 1, 0) == 1)
		disable_irq(bdev->wakeup_irq);
}

static int btmtksoc_wake_conninfra(struct btmtksoc *bdev)
{
	u32 val;
	int ret;

	conn_set(bdev, CONN_HOST_WAKEUP_BT, CONN_HOST_WAKEUP_BT_EN);
	udelay(200);

	ret = readl_poll_timeout(bdev->conn_base + CONN_CFG_VERSION, val,
				 val == CONN_CFG_VERSION_MT6877, 1000, 15000);
	if (ret) {
		dev_err(bdev->dev, "conninfra version mismatch: %#010x\n", val);
		conn_clr(bdev, CONN_HOST_WAKEUP_BT, CONN_HOST_WAKEUP_BT_EN);
		return ret;
	}

	return 0;
}

static void btmtksoc_release_conninfra(struct btmtksoc *bdev)
{
	conn_clr(bdev, CONN_HOST_WAKEUP_BT, CONN_HOST_WAKEUP_BT_EN);
}

static int btmtksoc_load_emi_fw(struct btmtksoc *bdev, const char *name)
{
	const struct btmtksoc_emi_hdr *hdr;
	const struct firmware *fw;
	u32 emi_offs;
	size_t body_len;
	int ret;

	ret = request_firmware(&fw, name, bdev->dev);
	if (ret) {
		dev_err(bdev->dev, "Failed to request firmware %s: %d\n",
			name, ret);
		return ret;
	}

	if (fw->size <= sizeof(*hdr)) {
		dev_err(bdev->dev, "Invalid firmware %s (%zu bytes)\n",
			name, fw->size);
		ret = -EINVAL;
		goto out;
	}

	hdr = (const struct btmtksoc_emi_hdr *)fw->data;
	/*
	 * Firmware EMI entry addresses use 0xF0XXYYZZ where bytes [2:1] give
	 * the 256-byte aligned offset inside the consys EMI region.
	 */
	emi_offs = ((u32)hdr->emi_addr[2] << 16) | ((u32)hdr->emi_addr[1] << 8);
	body_len = fw->size - sizeof(*hdr);

	dev_info(bdev->dev, "Loading %s (%.14s, hw=%#04x sw=%#04x) -> EMI %#x (%zu bytes)\n",
		 name, hdr->date_time, be16_to_cpu(hdr->hw_ver),
		 be16_to_cpu(hdr->sw_ver), emi_offs, body_len);

	ret = mtk_consys_emi_write(bdev->consys, emi_offs,
				   fw->data + sizeof(*hdr), body_len);
	if (ret)
		dev_err(bdev->dev, "EMI write failed for %s: %d\n", name, ret);

out:
	release_firmware(fw);
	return ret;
}

static int btmtksoc_bgfsys_power_on(struct btmtksoc *bdev)
{
	u32 val;
	int ret;

	ret = btmtksoc_wake_conninfra(bdev);
	if (ret)
		return ret;

	/* Hold BGFSYS N10 MCU in reset while powering up */
	conn_clr(bdev, CONN_RGU_BGF_CPU_SW_RST, CONN_RGU_BGF_CPU_SW_RST_B);

	/* Power on BGFSYS ON domain */
	conn_rmw(bdev, CONN_RGU_BGF_ON_TOP_PWR_CTL,
		 CONN_RGU_BGF_PWR_KEY | CONN_RGU_BGF_PWR_ON,
		 FIELD_PREP(CONN_RGU_BGF_PWR_KEY, CONN_RGU_BGF_PWR_KEY_VAL) |
		 CONN_RGU_BGF_PWR_ON);

	ret = readl_poll_timeout(bdev->conn_base + CONN_RGU_BGF_ON_TOP_PWR_ACK,
				 val,
				 (val & CONN_RGU_BGF_ON_PWR_ACK_MASK) ==
				 CONN_RGU_BGF_ON_PWR_ACK_MASK,
				 500, 50000);
	if (ret) {
		dev_err(bdev->dev, "BGFSYS ON power ack timeout: %#010x\n", val);
		goto err_release;
	}

	/* Enable BT function power control */
	conn_set(bdev, CONN_CFG_BT_PWRCTLCR0, CONN_CFG_BT_FUNC_EN);

	ret = readl_poll_timeout(bdev->conn_base + CONN_RGU_BGF_OFF_TOP_PWR_ACK,
				 val,
				 (val & (CONN_RGU_BGF_OFF_PWR_ACK_B |
					 CONN_RGU_BGF_OFF_PWR_ACK_S)) ==
				 (CONN_RGU_BGF_OFF_PWR_ACK_B |
				  CONN_RGU_BGF_OFF_PWR_ACK_S),
				 500, 50000);
	if (ret) {
		dev_err(bdev->dev, "BGFSYS OFF power ack timeout: %#010x\n",
			val);
		goto err_release;
	}

	/* Release conn2bt and bt2conn GALS sleep protection */
	conn_clr(bdev, CONN_CFG_CONN2BT_SLP_CTL, CONN_GALS_SLP_RX_EN);
	ret = readl_poll_timeout(bdev->conn_base + CONN_CFG_CONN2BT_SLP_STA,
				 val, !(val & CONN_GALS_SLP_RX_ACK),
				 500, 50000);
	if (ret) {
		dev_err(bdev->dev, "conn2bt RX sleep prot release timeout\n");
		goto err_release;
	}

	conn_clr(bdev, CONN_CFG_CONN2BT_SLP_CTL, CONN_GALS_SLP_TX_EN);
	ret = readl_poll_timeout(bdev->conn_base + CONN_CFG_CONN2BT_SLP_STA,
				 val, !(val & CONN_GALS_SLP_TX_ACK),
				 500, 50000);
	if (ret) {
		dev_err(bdev->dev, "conn2bt TX sleep prot release timeout\n");
		goto err_release;
	}

	conn_clr(bdev, CONN_CFG_BT2CONN_SLP_CTL, CONN_GALS_SLP_RX_EN);
	ret = readl_poll_timeout(bdev->conn_base + CONN_CFG_BT2CONN_SLP_STA,
				 val, !(val & CONN_GALS_SLP_RX_ACK),
				 500, 50000);
	if (ret) {
		dev_err(bdev->dev, "bt2conn RX sleep prot release timeout\n");
		goto err_release;
	}

	conn_clr(bdev, CONN_CFG_BT2CONN_SLP_CTL, CONN_GALS_SLP_TX_EN);
	ret = readl_poll_timeout(bdev->conn_base + CONN_CFG_BT2CONN_SLP_STA,
				 val, !(val & CONN_GALS_SLP_TX_ACK),
				 500, 50000);
	if (ret) {
		dev_err(bdev->dev, "bt2conn TX sleep prot release timeout\n");
		goto err_release;
	}

	usleep_range(400, 440);

	val = readl(bdev->bgf_base + BGF_IP_VERSION);
	if (val != BGF_IP_VERSION_MT6877) {
		dev_err(bdev->dev, "Unexpected BGFSYS IP version: %#010x\n",
			val);
		ret = -ENODEV;
		goto err_release;
	}

	/* Configure AHB bus control before releasing MCU */
	val = readl(bdev->bgf_base + BGF_MCCR);
	writel(val & ~BGF_MCCR_AHB_AUTO_DIS, bdev->bgf_base + BGF_MCCR);
	writel(BGF_MCCR_AHB_STOP, bdev->bgf_base + BGF_MCCR_SET);

	/* Clear pending FW-own interrupt status bits */
	conn_wr(bdev, CONN_HOST_BGF_IRQ_STAT, CONN_HOST_BGF_IRQ_FW_OWN_CLR);
	conn_wr(bdev, CONN_HOST_BGF_IRQ_STAT2, CONN_HOST_BGF_IRQ_FW_OWN_SET);

	/* Release BGFSYS N10 MCU from reset and wait for ROM idle */
	conn_set(bdev, CONN_RGU_BGF_CPU_SW_RST, CONN_RGU_BGF_CPU_SW_RST_B);

	ret = readl_poll_timeout(bdev->bgf_base + BGF_MCU_CFG_SW_DBG_CTL,
				 val, val == BGF_MCU_ROM_IDLE, 5000, 500000);
	if (ret) {
		dev_err(bdev->dev,
			"BGFSYS ROM did not idle: dbg=%#010x pc=%#010x mb=%#010x\n",
			val, conn_rr(bdev, CONN_HOST_BGF_MCU_PC),
			conn_rr(bdev, CONN_HOST_BGF_MAILBOX_DBG));
		goto err_release;
	}

	/* Clear any stale software interrupt flags */
	conn_set(bdev, CONN_BGF_SW_IRQ_RESET,
		 CONN_BGF_SW_IRQ_FW_LOG | CONN_BGF_SW_IRQ_SUBSYS_RST);

err_release:
	btmtksoc_release_conninfra(bdev);
	return ret;
}

static void btmtksoc_bgfsys_power_off(struct btmtksoc *bdev)
{
	u32 val, offs;
	int ret;

	if (btmtksoc_wake_conninfra(bdev))
		return;

	/* Assert bt2conn and conn2bt GALS sleep protection */
	conn_set(bdev, CONN_CFG_BT2CONN_SLP_CTL, CONN_GALS_SLP_TX_EN);
	readl_poll_timeout(bdev->conn_base + CONN_CFG_BT2CONN_SLP_STA,
			   val, val & CONN_GALS_SLP_TX_ACK, 500, 50000);

	conn_set(bdev, CONN_CFG_BT2CONN_SLP_CTL, CONN_GALS_SLP_RX_EN);
	readl_poll_timeout(bdev->conn_base + CONN_CFG_BT2CONN_SLP_STA,
			   val, val & CONN_GALS_SLP_RX_ACK, 500, 50000);

	conn_set(bdev, CONN_CFG_CONN2BT_SLP_CTL, CONN_GALS_SLP_TX_EN);
	readl_poll_timeout(bdev->conn_base + CONN_CFG_CONN2BT_SLP_STA,
			   val, val & CONN_GALS_SLP_TX_ACK, 500, 50000);

	conn_set(bdev, CONN_CFG_CONN2BT_SLP_CTL, CONN_GALS_SLP_RX_EN);
	readl_poll_timeout(bdev->conn_base + CONN_CFG_CONN2BT_SLP_STA,
			   val, val & CONN_GALS_SLP_RX_ACK, 500, 50000);

	conn_clr(bdev, CONN_CFG_BT_PWRCTLCR0, CONN_CFG_BT_FUNC_EN);

	conn_rmw(bdev, CONN_RGU_BGF_ON_TOP_PWR_CTL,
		 CONN_RGU_BGF_PWR_KEY | CONN_RGU_BGF_PWR_ON,
		 FIELD_PREP(CONN_RGU_BGF_PWR_KEY, CONN_RGU_BGF_PWR_KEY_VAL));

	conn_clr(bdev, CONN_RGU_BGF_CPU_SW_RST, CONN_RGU_BGF_CPU_SW_RST_B);

	usleep_range(1000, 1100);
	val = conn_rr(bdev, CONN_BGF_SW_IRQ_STATUS);
	if (val)
		conn_set(bdev, CONN_BGF_SW_IRQ_RESET, val);

	/* Disable A-die top_ck_en_2 */
	conn_clr(bdev, CONN_WT_SLP_TOP_CK_2, CONN_WT_SLP_TOP_CK_EN);
	ret = readl_poll_timeout(bdev->conn_base + CONN_WT_SLP_TOP_CK_2,
				 val, !(val & CONN_WT_SLP_TOP_CK_BUSY),
				 500, 50000);
	if (ret)
		dev_warn(bdev->dev, "A-die BT top clock stays busy\n");

	/* Release BGFSYS hardware semaphores */
	for (offs = CONN_SEMA_BGF_REL_START;
	     offs <= CONN_SEMA_BGF_REL_END;
	     offs += 4)
		conn_wr(bdev, offs, BIT(0));

	/* Clear any lingering BT EMI/infra clock requests */
	conn_set(bdev, CONN_CFG_EMI_CTL_BT, CONN_CFG_EMI_CTL_BT_EMI_REQ);
	conn_clr(bdev, CONN_CFG_EMI_CTL_BT, CONN_CFG_EMI_CTL_BT_EMI_REQ);

	conn_set(bdev, CONN_CFG_EMI_CTL_BT, CONN_CFG_EMI_CTL_BT_SRCCLKENA);
	conn_clr(bdev, CONN_CFG_EMI_CTL_BT,
		 CONN_CFG_EMI_CTL_BT_SRCCLKENA |
		 CONN_CFG_EMI_CTL_BT_AP_BUS_REQ |
		 CONN_CFG_EMI_CTL_BT_APSRC_REQ);

	conn_set(bdev, CONN_CFG_EMI_CTL_BT, CONN_CFG_EMI_CTL_BT_INFRA_REQ);
	conn_clr(bdev, CONN_CFG_EMI_CTL_BT, CONN_CFG_EMI_CTL_BT_INFRA_REQ);

	udelay(50);
	btmtksoc_release_conninfra(bdev);
}

static int btmtksoc_drv_own(struct btmtksoc *bdev)
{
	int retry;

	for (retry = 0; retry < 2000; retry++) {
		if ((retry & 0xf) == 0)
			conn_wr(bdev, CONN_HOST_BGF_LPCTL,
				CONN_HOST_BGF_CLR_FW_OWN);

		if (!(conn_rr(bdev, CONN_HOST_BGF_LPCTL) &
		      CONN_HOST_BGF_OWNER_SYNC)) {
			conn_wr(bdev, CONN_HOST_BGF_IRQ_STAT,
				CONN_HOST_BGF_IRQ_FW_OWN_CLR);
			return 0;
		}

		usleep_range(500, 550);
	}

	dev_err(bdev->dev, "DRV_OWN timeout: lpctl=%#010x pc=%#010x\n",
		conn_rr(bdev, CONN_HOST_BGF_LPCTL),
		conn_rr(bdev, CONN_HOST_BGF_MCU_PC));
	return -ETIMEDOUT;
}

static int btmtksoc_fw_own(struct btmtksoc *bdev)
{
	int retry;

	for (retry = 0; retry < 2000; retry++) {
		if ((retry & 0xf) == 0)
			conn_wr(bdev, CONN_HOST_BGF_LPCTL,
				CONN_HOST_BGF_SET_FW_OWN);

		if (conn_rr(bdev, CONN_HOST_BGF_IRQ_STAT2) &
		    CONN_HOST_BGF_IRQ_FW_OWN_SET) {
			conn_wr(bdev, CONN_HOST_BGF_IRQ_STAT2,
				CONN_HOST_BGF_IRQ_FW_OWN_SET);
			return 0;
		}

		usleep_range(500, 550);
	}

	dev_err(bdev->dev, "FW_OWN timeout: lpctl=%#010x stat2=%#010x pc=%#010x\n",
		conn_rr(bdev, CONN_HOST_BGF_LPCTL),
		conn_rr(bdev, CONN_HOST_BGF_IRQ_STAT2),
		conn_rr(bdev, CONN_HOST_BGF_MCU_PC));
	return -ETIMEDOUT;
}

static void btmtksoc_btif_hw_init(struct btmtksoc *bdev)
{
	writel(0, bdev->btif_base + BTIF_IER);
	writel(0, bdev->btif_base + BTIF_FAKELCR);
	writel(BTIF_HANDSHAKE_EN, bdev->btif_base + BTIF_HANDSHAKE);
	writel(0, bdev->btif_base + BTIF_SLEEP_EN);

	/* Clear RX and TX FIFOs */
	writel(BTIF_FIFOCTRL_CLR_RX | BTIF_FIFOCTRL_CLR_TX,
	       bdev->btif_base + BTIF_FIFOCTRL);
	writel(0, bdev->btif_base + BTIF_FIFOCTRL);

	writel(BTIF_TRI_LVL_TX(BTIF_TX_FIFO_THRE) |
	       BTIF_TRI_LVL_RX(BTIF_RX_FIFO_THRE),
	       bdev->btif_base + BTIF_TRI_LVL);

	/* PIO mode with RX timeout auto-reset */
	writel(BTIF_DMA_EN_AUTORST, bdev->btif_base + BTIF_DMA_EN);

	/* Enable RX interrupt; TX interrupt is enabled on demand */
	writel(BTIF_IER_RXFEN, bdev->btif_base + BTIF_IER);
}

static bool btmtksoc_btif_is_idle(struct btmtksoc *bdev)
{
	unsigned long flags;
	bool idle;
	u32 lsr;

	spin_lock_irqsave(&bdev->btif_lock, flags);
	lsr = readl(bdev->btif_base + BTIF_LSR);
	idle = kfifo_is_empty(&bdev->tx_fifo) &&
	       kfifo_is_empty(&bdev->rx_fifo) &&
	       !bdev->tx_irq_en &&
	       (lsr & BTIF_LSR_TEMT) &&
	       !(lsr & BTIF_LSR_DR);
	spin_unlock_irqrestore(&bdev->btif_lock, flags);

	return idle;
}

static int btmtksoc_btif_write(struct btmtksoc *bdev, const u8 *buf, size_t len)
{
	size_t sent = 0;

	while (sent < len) {
		unsigned long flags;
		unsigned int n;

		if (!READ_ONCE(bdev->running))
			return -ESHUTDOWN;

		spin_lock_irqsave(&bdev->btif_lock, flags);
		n = kfifo_in(&bdev->tx_fifo, buf + sent, len - sent);
		if (n > 0 && !bdev->tx_irq_en) {
			bdev->tx_irq_en = true;
			btif_rmw(bdev, BTIF_IER, BTIF_IER_TXEEN,
				 BTIF_IER_TXEEN);
		}
		spin_unlock_irqrestore(&bdev->btif_lock, flags);

		if (n > 0) {
			sent += n;
			continue;
		}

		if (!wait_event_timeout(bdev->tx_waitq,
					kfifo_avail(&bdev->tx_fifo) > 0 ||
					!READ_ONCE(bdev->running),
					msecs_to_jiffies(1000)))
			return -ETIMEDOUT;
	}

	return 0;
}

static int btmtksoc_recv_event(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct btmtksoc *bdev = hci_get_drvdata(hdev);
	struct hci_event_hdr *hdr = (void *)skb->data;

	if (skb->len >= sizeof(*hdr) && hdr->evt == HCI_EV_WMT &&
	    test_bit(BTMTKSOC_TX_WAIT_VND_EVT, &bdev->flags)) {
		bdev->evt_skb = skb_clone(skb, GFP_KERNEL);
		if (!bdev->evt_skb) {
			kfree_skb(skb);
			return -ENOMEM;
		}

		hci_recv_frame(hdev, skb);

		if (test_and_clear_bit(BTMTKSOC_TX_WAIT_VND_EVT,
				       &bdev->flags)) {
			smp_mb__after_atomic();
			wake_up_bit(&bdev->flags, BTMTKSOC_TX_WAIT_VND_EVT);
		}

		return 0;
	}

	return hci_recv_frame(hdev, skb);
}

static const struct h4_recv_pkt btmtksoc_recv_pkts[] = {
	{ H4_RECV_ACL,   .recv = hci_recv_frame },
	{ H4_RECV_SCO,   .recv = hci_recv_frame },
	{ H4_RECV_EVENT, .recv = btmtksoc_recv_event },
	{ H4_RECV_ISO,   .recv = hci_recv_frame },
};

static irqreturn_t btmtksoc_btif_irq(int irq, void *data)
{
	struct btmtksoc *bdev = data;
	bool rx_got = false, tx_wake = false;
	unsigned long flags;
	u32 iir;

	spin_lock_irqsave(&bdev->btif_lock, flags);

	iir = readl(bdev->btif_base + BTIF_IIR);

	while (readl(bdev->btif_base + BTIF_LSR) & BTIF_LSR_DR) {
		u8 byte = readb(bdev->btif_base + BTIF_RBR);

		if (!kfifo_put(&bdev->rx_fifo, byte))
			bdev->rx_overrun++;
		rx_got = true;
	}

	if (bdev->tx_irq_en) {
		u32 lsr = readl(bdev->btif_base + BTIF_LSR);
		unsigned int space = 0;

		if (lsr & BTIF_LSR_TEMT)
			space = BTIF_TX_FIFO_SIZE;
		else if (lsr & BTIF_LSR_THRE)
			space = BTIF_TX_FIFO_SIZE - BTIF_TX_FIFO_THRE;

		while (space--) {
			u8 byte;

			if (!kfifo_get(&bdev->tx_fifo, &byte))
				break;
			writeb(byte, bdev->btif_base + BTIF_THR);
			tx_wake = true;
		}

		if (kfifo_is_empty(&bdev->tx_fifo)) {
			bdev->tx_irq_en = false;
			btif_rmw(bdev, BTIF_IER, BTIF_IER_TXEEN, 0);
			tx_wake = true;
		}
	}

	spin_unlock_irqrestore(&bdev->btif_lock, flags);

	if (tx_wake)
		wake_up(&bdev->tx_waitq);

	if (rx_got)
		return IRQ_WAKE_THREAD;

	return (!(iir & BTIF_IIR_NINT) || tx_wake) ? IRQ_HANDLED : IRQ_NONE;
}

static irqreturn_t btmtksoc_btif_irq_thread(int irq, void *data)
{
	struct btmtksoc *bdev = data;
	struct hci_dev *hdev = bdev->hdev;
	u8 buf[256];

	while (READ_ONCE(bdev->running)) {
		unsigned long flags;
		unsigned int n;

		spin_lock_irqsave(&bdev->btif_lock, flags);
		n = kfifo_out(&bdev->rx_fifo, buf, sizeof(buf));
		spin_unlock_irqrestore(&bdev->btif_lock, flags);

		if (!n)
			break;

		bdev->last_rx_jiffies = jiffies;
		hdev->stat.byte_rx += n;

		bdev->rx_skb = h4_recv_skb(hdev, &bdev->h4_alignment,
					   &bdev->h4_padding, bdev->rx_skb,
					   buf, n, btmtksoc_recv_pkts,
					   ARRAY_SIZE(btmtksoc_recv_pkts));
		if (IS_ERR(bdev->rx_skb)) {
			bt_dev_err(hdev, "H:4 frame reassembly failed (%ld)",
				   PTR_ERR(bdev->rx_skb));
			bdev->rx_skb = NULL;
		}
	}

	return IRQ_HANDLED;
}

static irqreturn_t btmtksoc_wakeup_irq(int irq, void *data)
{
	struct btmtksoc *bdev = data;

	btmtksoc_disable_wakeup_irq_nosync(bdev);
	if (READ_ONCE(bdev->running))
		queue_work(bdev->wq, &bdev->tx_work);

	return IRQ_HANDLED;
}

static irqreturn_t btmtksoc_sw_irq_thread(int irq, void *data)
{
	struct btmtksoc *bdev = data;
	u32 status;

	if (!READ_ONCE(bdev->running))
		return IRQ_HANDLED;

	if (btmtksoc_wake_conninfra(bdev))
		return IRQ_HANDLED;

	status = conn_rr(bdev, CONN_BGF_SW_IRQ_STATUS);
	if (status)
		conn_set(bdev, CONN_BGF_SW_IRQ_RESET, status);

	btmtksoc_release_conninfra(bdev);

	if (status & (CONN_BGF_SW_IRQ_SUBSYS_RST | CONN_BGF_SW_IRQ_WHOLE_RST))
		bt_dev_err(bdev->hdev, "BGFSYS firmware reset IRQ: %#010x",
			   status);

	return IRQ_HANDLED;
}

static void btmtksoc_tx_work(struct work_struct *work)
{
	struct btmtksoc *bdev = container_of(work, struct btmtksoc, tx_work);
	struct hci_dev *hdev = bdev->hdev;
	struct sk_buff *skb;
	int ret;

	if (!READ_ONCE(bdev->running))
		return;

	cancel_delayed_work(&bdev->sleep_work);

	if (!bdev->drv_own) {
		btmtksoc_disable_wakeup_irq_nosync(bdev);
		ret = btmtksoc_drv_own(bdev);
		if (ret) {
			btmtksoc_enable_wakeup_irq(bdev);
			return;
		}
		bdev->drv_own = true;
	}

	while ((skb = skb_dequeue(&bdev->txq)) != NULL) {
		u8 pkt_type = hci_skb_pkt_type(skb);

		ret = btmtksoc_btif_write(bdev, skb->data, skb->len);
		if (ret) {
			bt_dev_err(hdev, "BTIF write failed (%d)", ret);
			hdev->stat.err_tx++;
			kfree_skb(skb);
			break;
		}

		hdev->stat.byte_tx += skb->len;
		switch (pkt_type) {
		case HCI_COMMAND_PKT:
			hdev->stat.cmd_tx++;
			break;
		case HCI_ACLDATA_PKT:
		case HCI_ISODATA_PKT:
			hdev->stat.acl_tx++;
			break;
		case HCI_SCODATA_PKT:
			hdev->stat.sco_tx++;
			break;
		}

		kfree_skb(skb);
	}

	if (READ_ONCE(bdev->allow_sleep) && READ_ONCE(bdev->running))
		mod_delayed_work(bdev->wq, &bdev->sleep_work,
				 msecs_to_jiffies(BTMTKSOC_IDLE_SLEEP_MS));
}

static void btmtksoc_sleep_work(struct work_struct *work)
{
	struct btmtksoc *bdev = container_of(work, struct btmtksoc,
					     sleep_work.work);
	int i;

	if (!READ_ONCE(bdev->running) || !READ_ONCE(bdev->allow_sleep) ||
	    !bdev->drv_own)
		return;

	if (!skb_queue_empty(&bdev->txq) ||
	    time_before(jiffies,
			bdev->last_rx_jiffies +
			msecs_to_jiffies(BTMTKSOC_IDLE_SLEEP_MS / 2))) {
		mod_delayed_work(bdev->wq, &bdev->sleep_work,
				 msecs_to_jiffies(BTMTKSOC_IDLE_SLEEP_MS));
		return;
	}

	for (i = 0; i < 5; i++) {
		if (btmtksoc_btif_is_idle(bdev))
			break;
		usleep_range(1000, 1100);
	}

	if (!btmtksoc_btif_is_idle(bdev) || !skb_queue_empty(&bdev->txq)) {
		mod_delayed_work(bdev->wq, &bdev->sleep_work,
				 msecs_to_jiffies(BTMTKSOC_IDLE_SLEEP_MS));
		return;
	}

	if (btmtksoc_fw_own(bdev))
		return;

	bdev->drv_own = false;
	btmtksoc_enable_wakeup_irq(bdev);
}

static int btmtksoc_wmt_cmd_sync(struct hci_dev *hdev, u8 op,
				 const void *payload, u16 payload_len,
				 void *evt_buf, size_t *evt_len)
{
	struct btmtksoc *bdev = hci_get_drvdata(hdev);
	u8 *cmd;
	size_t cmd_len = 4 + payload_len;
	struct hci_event_hdr *hhdr;
	u8 wmt_dir, wmt_op;
	u16 wmt_dlen;
	int err;

	if (cmd_len > 255)
		return -EINVAL;

	cmd = kzalloc(cmd_len, GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;

	cmd[0] = 0x01; /* host to chip */
	cmd[1] = op;
	put_unaligned_le16(payload_len, &cmd[2]);
	if (payload_len)
		memcpy(&cmd[4], payload, payload_len);

	set_bit(BTMTKSOC_TX_WAIT_VND_EVT, &bdev->flags);

	err = __hci_cmd_send(hdev, 0xfc6f, cmd_len, cmd);
	if (err < 0) {
		clear_bit(BTMTKSOC_TX_WAIT_VND_EVT, &bdev->flags);
		goto out_free_cmd;
	}

	err = wait_on_bit_timeout(&bdev->flags, BTMTKSOC_TX_WAIT_VND_EVT,
				  TASK_INTERRUPTIBLE, HCI_INIT_TIMEOUT);
	if (err) {
		clear_bit(BTMTKSOC_TX_WAIT_VND_EVT, &bdev->flags);
		bt_dev_err(hdev, "WMT cmd %#02x timed out (%d)", op, err);
		if (err > 0)
			err = -ETIMEDOUT;
		goto out_free_skb;
	}

	if (!bdev->evt_skb || bdev->evt_skb->len < sizeof(*hhdr) + 4) {
		bt_dev_err(hdev, "WMT event too short");
		err = -EIO;
		goto out_free_skb;
	}

	skb_pull(bdev->evt_skb, sizeof(*hhdr));
	wmt_dir = bdev->evt_skb->data[0];
	wmt_op = bdev->evt_skb->data[1];
	wmt_dlen = get_unaligned_le16(&bdev->evt_skb->data[2]);
	skb_pull(bdev->evt_skb, 4);

	if (wmt_dir != 0x02 || wmt_op != op || bdev->evt_skb->len < wmt_dlen) {
		bt_dev_err(hdev, "Unexpected WMT evt: dir=%#x op=%#x len=%u/%u",
			   wmt_dir, wmt_op, bdev->evt_skb->len, wmt_dlen);
		err = -EIO;
		goto out_free_skb;
	}

	if (evt_buf && evt_len) {
		size_t copy_len = min_t(size_t, *evt_len, wmt_dlen);

		memcpy(evt_buf, bdev->evt_skb->data, copy_len);
		*evt_len = copy_len;
	}

	err = 0;

out_free_skb:
	kfree_skb(bdev->evt_skb);
	bdev->evt_skb = NULL;
out_free_cmd:
	kfree(cmd);
	return err;
}

static int btmtksoc_wmt_func_ctrl(struct hci_dev *hdev, bool enable)
{
	u8 payload[2] = { 0x00, enable ? 0x01 : 0x00 };
	u8 status = 0xff;
	size_t evt_len = sizeof(status);
	int ret;

	ret = btmtksoc_wmt_cmd_sync(hdev, BTMTKSOC_WMT_OPCODE_FUNC_CTRL,
				    payload, sizeof(payload),
				    &status, &evt_len);
	if (ret)
		return ret;

	if (evt_len < 1 || status != 0) {
		bt_dev_err(hdev, "WMT func %s failed: status=%#x",
			   enable ? "on" : "off", status);
		return -EIO;
	}

	return 0;
}

static void btmtksoc_cal_restore(struct btmtksoc *bdev)
{
	u32 start_offs, ready_offs;

	if (!bdev->cal_data || !bdev->cal_len)
		return;

	start_offs = bdev->cal_start_addr & 0xfff;
	ready_offs = bdev->cal_ready_addr & 0xfff;
	if (start_offs + bdev->cal_len > CONN_SYSRAM_CAL_SIZE ||
	    ready_offs + 4 > CONN_SYSRAM_CAL_SIZE)
		return;

	if (btmtksoc_wake_conninfra(bdev))
		return;

	memcpy_toio(bdev->conn_base + CONN_SYSRAM_BASE + start_offs,
		    bdev->cal_data, bdev->cal_len);
	conn_wr(bdev, CONN_SYSRAM_BASE + ready_offs, CONN_CAL_READY_PATTERN);

	btmtksoc_release_conninfra(bdev);
}

static void btmtksoc_cal_backup(struct hci_dev *hdev)
{
	struct btmtksoc *bdev = hci_get_drvdata(hdev);
	struct btmtksoc_wmt_rf_cal_evt evt;
	u8 subop = BTMTKSOC_WMT_RF_CAL_BACKUP;
	size_t evt_len = sizeof(evt);
	u32 start_offs;
	u16 data_len;
	u8 *buf;

	if (bdev->cal_data)
		return;

	if (btmtksoc_wmt_cmd_sync(hdev, BTMTKSOC_WMT_OPCODE_RF_CAL,
				  &subop, sizeof(subop), &evt, &evt_len))
		return;

	if (evt_len < sizeof(evt) || evt.status ||
	    evt.subop != BTMTKSOC_WMT_RF_CAL_BACKUP)
		return;

	data_len = le16_to_cpu(evt.data_len);
	start_offs = le32_to_cpu(evt.start_addr) & 0xfff;
	if (!data_len || start_offs + data_len > CONN_SYSRAM_CAL_SIZE)
		return;

	buf = kmalloc(data_len, GFP_KERNEL);
	if (!buf)
		return;

	if (btmtksoc_wake_conninfra(bdev)) {
		kfree(buf);
		return;
	}

	memcpy_fromio(buf, bdev->conn_base + CONN_SYSRAM_BASE + start_offs,
		      data_len);
	btmtksoc_release_conninfra(bdev);

	bdev->cal_data = buf;
	bdev->cal_start_addr = le32_to_cpu(evt.start_addr);
	bdev->cal_ready_addr = le32_to_cpu(evt.ready_addr);
	bdev->cal_len = data_len;

	bt_dev_dbg(hdev, "Cached %u bytes of BT RF calibration data", data_len);
}

static int btmtksoc_open(struct hci_dev *hdev)
{
	struct btmtksoc *bdev = hci_get_drvdata(hdev);
	int ret;

	ret = mtk_consys_power_on(bdev->consys, MTK_CONSYS_BT);
	if (ret) {
		bt_dev_err(hdev, "consys power on failed (%d)", ret);
		return ret;
	}

	ret = btmtksoc_load_emi_fw(bdev, bdev->mcu_fw);
	if (ret)
		goto err_consys;

	ret = btmtksoc_load_emi_fw(bdev, bdev->bt_fw);
	if (ret)
		goto err_consys;

	ret = btmtksoc_bgfsys_power_on(bdev);
	if (ret)
		goto err_bgfsys;

	ret = clk_prepare_enable(bdev->btif_clk);
	if (ret)
		goto err_bgfsys;

	kfifo_reset(&bdev->tx_fifo);
	kfifo_reset(&bdev->rx_fifo);
	bdev->tx_irq_en = false;
	bdev->rx_overrun = 0;
	bdev->h4_alignment = 1;
	bdev->h4_padding = 0;
	bdev->last_rx_jiffies = jiffies;
	WRITE_ONCE(bdev->allow_sleep, false);
	WRITE_ONCE(bdev->running, true);

	btmtksoc_btif_hw_init(bdev);
	enable_irq(bdev->btif_irq);
	enable_irq(bdev->sw_irq);

	ret = btmtksoc_drv_own(bdev);
	if (ret)
		goto err_btif;

	bdev->drv_own = true;
	return 0;

err_btif:
	WRITE_ONCE(bdev->running, false);
	disable_irq(bdev->sw_irq);
	disable_irq(bdev->btif_irq);
	writel(0, bdev->btif_base + BTIF_IER);
	clk_disable_unprepare(bdev->btif_clk);
err_bgfsys:
	btmtksoc_bgfsys_power_off(bdev);
err_consys:
	mtk_consys_power_off(bdev->consys, MTK_CONSYS_BT);
	return ret;
}

static int btmtksoc_setup(struct hci_dev *hdev)
{
	struct btmtksoc *bdev = hci_get_drvdata(hdev);
	int ret;

	btmtksoc_cal_restore(bdev);

	ret = btmtksoc_wmt_func_ctrl(hdev, true);
	if (ret)
		return ret;

	btmtksoc_cal_backup(hdev);

	WRITE_ONCE(bdev->allow_sleep, true);
	mod_delayed_work(bdev->wq, &bdev->sleep_work,
			 msecs_to_jiffies(BTMTKSOC_IDLE_SLEEP_MS));

	return 0;
}

static int btmtksoc_shutdown(struct hci_dev *hdev)
{
	struct btmtksoc *bdev = hci_get_drvdata(hdev);

	WRITE_ONCE(bdev->allow_sleep, false);
	cancel_delayed_work_sync(&bdev->sleep_work);

	return btmtksoc_wmt_func_ctrl(hdev, false);
}

static int btmtksoc_close(struct hci_dev *hdev)
{
	struct btmtksoc *bdev = hci_get_drvdata(hdev);

	WRITE_ONCE(bdev->allow_sleep, false);
	WRITE_ONCE(bdev->running, false);
	wake_up_all(&bdev->tx_waitq);

	btmtksoc_disable_wakeup_irq(bdev);
	cancel_delayed_work_sync(&bdev->sleep_work);
	cancel_work_sync(&bdev->tx_work);

	disable_irq(bdev->sw_irq);
	disable_irq(bdev->btif_irq);
	writel(0, bdev->btif_base + BTIF_IER);
	clk_disable_unprepare(bdev->btif_clk);

	skb_queue_purge(&bdev->txq);
	kfree_skb(bdev->rx_skb);
	bdev->rx_skb = NULL;
	kfree_skb(bdev->evt_skb);
	bdev->evt_skb = NULL;

	bdev->drv_own = false;

	btmtksoc_bgfsys_power_off(bdev);
	mtk_consys_power_off(bdev->consys, MTK_CONSYS_BT);

	return 0;
}

static int btmtksoc_flush(struct hci_dev *hdev)
{
	struct btmtksoc *bdev = hci_get_drvdata(hdev);

	skb_queue_purge(&bdev->txq);
	return 0;
}

static int btmtksoc_send_frame(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct btmtksoc *bdev = hci_get_drvdata(hdev);
	u8 pkt_type = hci_skb_pkt_type(skb);

	if (!READ_ONCE(bdev->running))
		return -ESHUTDOWN;

	memcpy(skb_push(skb, 1), &pkt_type, 1);
	skb_queue_tail(&bdev->txq, skb);
	queue_work(bdev->wq, &bdev->tx_work);

	return 0;
}

static void btmtksoc_clk_put(void *data)
{
	clk_put(data);
}

static int btmtksoc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *btif_np;
	struct resource *res, btif_res;
	struct btmtksoc *bdev;
	struct hci_dev *hdev;
	int ret;

	bdev = devm_kzalloc(dev, sizeof(*bdev), GFP_KERNEL);
	if (!bdev)
		return -ENOMEM;

	bdev->dev = dev;
	spin_lock_init(&bdev->btif_lock);
	init_waitqueue_head(&bdev->tx_waitq);
	skb_queue_head_init(&bdev->txq);
	INIT_KFIFO(bdev->tx_fifo);
	INIT_KFIFO(bdev->rx_fifo);
	INIT_WORK(&bdev->tx_work, btmtksoc_tx_work);
	INIT_DELAYED_WORK(&bdev->sleep_work, btmtksoc_sleep_work);

	bdev->consys = mtk_consys_get(dev);
	if (IS_ERR(bdev->consys))
		return dev_err_probe(dev, PTR_ERR(bdev->consys),
				     "Cannot get parent mtk-consys\n");

	ret = of_property_read_string(dev->of_node,
				      "mediatek,mcu-firmware-name",
				      &bdev->mcu_fw);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Missing mediatek,mcu-firmware-name\n");

	ret = of_property_read_string(dev->of_node,
				      "mediatek,bt-firmware-name",
				      &bdev->bt_fw);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Missing mediatek,bt-firmware-name\n");

	bdev->bgf_base = devm_platform_ioremap_resource_byname(pdev, "bgfsys");
	if (IS_ERR(bdev->bgf_base))
		return PTR_ERR(bdev->bgf_base);

	/*
	 * Map conninfra non-exclusively because mtk-consys and the Wi-Fi
	 * child device share the same 0x18000000..0x1807ffff window.
	 */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "conninfra");
	if (!res)
		return -EINVAL;

	bdev->conn_base = devm_ioremap(dev, res->start, resource_size(res));
	if (!bdev->conn_base)
		return -ENOMEM;

	bdev->wakeup_irq = platform_get_irq_byname(pdev, "wakeup");
	if (bdev->wakeup_irq < 0)
		return bdev->wakeup_irq;

	bdev->sw_irq = platform_get_irq_byname(pdev, "sw");
	if (bdev->sw_irq < 0)
		return bdev->sw_irq;

	btif_np = of_parse_phandle(dev->of_node, "mediatek,btif", 0);
	if (!btif_np)
		return dev_err_probe(dev, -ENODEV, "Missing mediatek,btif\n");

	ret = of_address_to_resource(btif_np, 0, &btif_res);
	if (ret) {
		of_node_put(btif_np);
		return ret;
	}

	bdev->btif_base = devm_ioremap_resource(dev, &btif_res);
	if (IS_ERR(bdev->btif_base)) {
		of_node_put(btif_np);
		return PTR_ERR(bdev->btif_base);
	}

	bdev->btif_irq = of_irq_get(btif_np, 0);
	if (bdev->btif_irq <= 0) {
		of_node_put(btif_np);
		return bdev->btif_irq ?: -ENODEV;
	}

	bdev->btif_clk = of_clk_get_by_name(btif_np, "btif");
	of_node_put(btif_np);
	if (IS_ERR(bdev->btif_clk))
		return dev_err_probe(dev, PTR_ERR(bdev->btif_clk),
				     "Cannot get BTIF clock\n");

	ret = devm_add_action_or_reset(dev, btmtksoc_clk_put, bdev->btif_clk);
	if (ret)
		return ret;

	bdev->wq = alloc_ordered_workqueue("btmtksoc", 0);
	if (!bdev->wq)
		return -ENOMEM;

	ret = devm_request_threaded_irq(dev, bdev->btif_irq,
					btmtksoc_btif_irq,
					btmtksoc_btif_irq_thread,
					IRQF_NO_AUTOEN, "btmtksoc-btif", bdev);
	if (ret)
		goto err_wq;

	ret = devm_request_irq(dev, bdev->wakeup_irq, btmtksoc_wakeup_irq,
			       IRQF_NO_AUTOEN, "btmtksoc-wakeup", bdev);
	if (ret)
		goto err_wq;

	ret = devm_request_threaded_irq(dev, bdev->sw_irq, NULL,
					btmtksoc_sw_irq_thread,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"btmtksoc-sw", bdev);
	if (ret)
		goto err_wq;

	hdev = hci_alloc_dev();
	if (!hdev) {
		ret = -ENOMEM;
		goto err_wq;
	}

	bdev->hdev = hdev;
	hci_set_drvdata(hdev, bdev);
	SET_HCIDEV_DEV(hdev, dev);

	hdev->bus = HCI_UART;
	hdev->manufacturer = 70;
	hdev->open = btmtksoc_open;
	hdev->close = btmtksoc_close;
	hdev->flush = btmtksoc_flush;
	hdev->setup = btmtksoc_setup;
	hdev->shutdown = btmtksoc_shutdown;
	hdev->send = btmtksoc_send_frame;
	hdev->set_bdaddr = btmtk_set_bdaddr;
	hci_set_quirk(hdev, HCI_QUIRK_NON_PERSISTENT_SETUP);
	hci_set_quirk(hdev, HCI_QUIRK_INVALID_BDADDR);

	ret = hci_register_dev(hdev);
	if (ret < 0) {
		bt_dev_err(hdev, "Failed to register HCI device (%d)", ret);
		goto err_hdev;
	}

	platform_set_drvdata(pdev, bdev);
	return 0;

err_hdev:
	hci_free_dev(hdev);
err_wq:
	destroy_workqueue(bdev->wq);
	return ret;
}

static void btmtksoc_remove(struct platform_device *pdev)
{
	struct btmtksoc *bdev = platform_get_drvdata(pdev);

	hci_unregister_dev(bdev->hdev);
	hci_free_dev(bdev->hdev);
	destroy_workqueue(bdev->wq);
	kfree(bdev->cal_data);
}

static const struct of_device_id btmtksoc_of_match[] = {
	{ .compatible = "mediatek,mt6877-bt" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, btmtksoc_of_match);

static struct platform_driver btmtksoc_driver = {
	.probe = btmtksoc_probe,
	.remove = btmtksoc_remove,
	.driver = {
		.name = "btmtksoc",
		.of_match_table = btmtksoc_of_match,
	},
};
module_platform_driver(btmtksoc_driver);

MODULE_DESCRIPTION("MediaTek SoC Bluetooth HCI driver");
MODULE_LICENSE("GPL");
