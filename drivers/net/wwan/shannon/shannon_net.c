// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Shannon modem (s5123): the packet processors that carry IP data.
 *
 * Data does not go through the SIT rings: each direction has a packet
 * processor in its own reserved region of host memory, which the CP reaches
 * at a fixed address of its own (the AP never tells it where they are).
 * Each region starts with an info block, then a table of descriptors, then
 * the packet buffers.
 *
 * Downlink (CP to AP): one queue of 16-byte descriptors, descriptor i always
 * pointing at buffer i. The CP fills descriptors and moves rear_ptr; the AP
 * reads them from where it stopped, then gives the slots back by moving
 * fore_ptr. The AP lays the queue out on every INIT_START, before
 * PIF_INIT_DONE.
 *
 * Uplink (AP to CP): two queues (high priority, normal) of 32-byte
 * descriptors. The AP advertises the uplink processor in its capabilities
 * at INIT_START; the CP then writes its quota and whether it or the AP marks
 * the end of a batch, and at PHONE_START the AP lays the queues out.
 *
 * With the channel-extension capability, the data channel of PDP context n
 * is 180 + n.
 *
 * The layout and the meaning of the words are facts of the CP's IPC, from
 * the Pixel 6 stock device tree and Samsung's cpif driver (GPL-2.0), read
 * for them; no code is taken from it.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/io.h>
#include <linux/of_reserved_mem.h>
#include <linux/sizes.h>

#include "shannon_pci.h"

/* The CP's address of the downlink region; the uplink region follows it. */
#define PP_CP_BASE		0x20000000
#define PP_UL_CP_OFFSET		0x06000000

#define PP_PKT			2048

/* downlink region */
#define PP_DL_DESC_OFF		0x1000
#define PP_DL_DESC_SIZE		0xff000
#define PP_DL_BUFF_OFF		0x100000
#define PP_DL_BUFF_SIZE		0x1b00000
#define PP_DL_DESC_LEN		16
#define PP_DL_NUM_DESC		(PP_DL_BUFF_SIZE / PP_PKT)

/* info v2: the first word, then one queue's 5 words */
#define PP_DL_NUM_QUEUES	GENMASK(3, 0)
#define PP_DL_DESC_MODE		GENMASK(5, 4)
#define PP_DL_MODE_SKTBUF	1
#define PP_DL_MAX_PKT		GENMASK(23, 8)
#define PP_Q_DESC		0x0	/* in each queue's info: CP address of the descriptors */
#define PP_Q_NUM		0x4	/* the number of descriptors */
#define PP_Q_BUFF		0x8	/* CP address of the buffers */
#define PP_Q_FORE		0xc
#define PP_Q_REAR		0x10
#define PP_Q_INFO_LEN		0x14
#define PP_DL_Q0		0x4

/* a downlink descriptor's first 8 bytes: the buffer, and control bits */
#define PP_DL_ADDR		GENMASK_ULL(35, 0)
#define PP_DL_CTRL		GENMASK_ULL(47, 40)
#define PP_DL_CTRL_HEAD		BIT(7)
#define PP_DL_CTRL_RINGEND	BIT(3)

/* uplink region */
#define PP_UL_DESC_OFF		0x1000
#define PP_UL_DESC_SIZE		0x20000
#define PP_UL_BUFF_OFF		0x21000
#define PP_UL_BUFF_SIZE		0x3df000
#define PP_UL_NUM_QUEUES	2
#define PP_UL_DESC_LEN		32
#define PP_UL_Q_BUFF_SIZE	(PP_UL_BUFF_SIZE / PP_UL_NUM_QUEUES)
#define PP_UL_NUM_DESC		(PP_UL_Q_BUFF_SIZE / PP_PKT)

/* the uplink info's first two words: the AP's, then the CP's */
#define PP_UL_INFO_NUM_QUEUES	GENMASK(3, 0)
#define PP_UL_INFO_END_BY_CP	BIT(24)
#define PP_UL_INFO_QUOTA	GENMASK(15, 0)	/* second word */
#define PP_UL_Q0		0x8

/* capabilities, part 0 */
#define CAP_PKTPROC_UL		BIT_U32(0)
#define CAP_CH_EXTENSION	BIT_U32(1)
#define SHANNON_AP_CAPS		(CAP_PKTPROC_UL | CAP_CH_EXTENSION)

static_assert(PP_DL_NUM_DESC * PP_DL_DESC_LEN <= PP_DL_DESC_SIZE);
static_assert(PP_DL_DESC_OFF + PP_DL_DESC_SIZE == PP_DL_BUFF_OFF);
static_assert(PP_UL_NUM_QUEUES * PP_UL_NUM_DESC * PP_UL_DESC_LEN <= PP_UL_DESC_SIZE);
static_assert(PP_UL_DESC_OFF + PP_UL_DESC_SIZE == PP_UL_BUFF_OFF);

int shannon_net_map(struct shannon_pci *sp)
{
	struct device *dev = &sp->pdev->dev;
	struct resource res;
	int ret;

	ret = of_reserved_mem_region_to_resource_byname(dev->of_node, "pktproc-dl", &res);
	if (ret)
		return dev_err_probe(dev, ret, "no pktproc-dl memory region\n");
	if (resource_size(&res) < PP_DL_BUFF_OFF + PP_DL_BUFF_SIZE)
		return dev_err_probe(dev, -EINVAL, "pktproc-dl %pR is too small\n", &res);
	sp->pp_dl = devm_ioremap_wc(dev, res.start, PP_DL_BUFF_OFF + PP_DL_BUFF_SIZE);
	if (!sp->pp_dl)
		return -ENOMEM;

	ret = of_reserved_mem_region_to_resource_byname(dev->of_node, "pktproc-ul", &res);
	if (ret)
		return dev_err_probe(dev, ret, "no pktproc-ul memory region\n");
	if (resource_size(&res) < PP_UL_BUFF_OFF + PP_UL_BUFF_SIZE)
		return dev_err_probe(dev, -EINVAL, "pktproc-ul %pR is too small\n", &res);
	sp->pp_ul = devm_ioremap_wc(dev, res.start, PP_UL_BUFF_OFF + PP_UL_BUFF_SIZE);
	if (!sp->pp_ul)
		return -ENOMEM;
	return 0;
}

/* At INIT_START: the downlink queue, then the AP's capabilities. */
void shannon_net_init_start(struct shannon_pci *sp)
{
	void __iomem *dl = sp->pp_dl;
	void __iomem *q = dl + PP_DL_Q0;
	u32 i;

	sp->pp_ul_active = false;

	memset_io(dl, 0, PP_DL_DESC_OFF);
	for (i = 0; i < PP_DL_NUM_DESC; i++) {
		u64 ctrl = 0;

		if (i == 0)
			ctrl |= PP_DL_CTRL_HEAD;
		if (i == PP_DL_NUM_DESC - 1)
			ctrl |= PP_DL_CTRL_RINGEND;
		writeq(FIELD_PREP(PP_DL_ADDR, PP_CP_BASE + PP_DL_BUFF_OFF + (u64)i * PP_PKT) |
		       FIELD_PREP(PP_DL_CTRL, ctrl),
		       dl + PP_DL_DESC_OFF + i * PP_DL_DESC_LEN);
		writeq(0, dl + PP_DL_DESC_OFF + i * PP_DL_DESC_LEN + 8);
	}
	writel(PP_CP_BASE + PP_DL_DESC_OFF, q + PP_Q_DESC);
	writel(PP_DL_NUM_DESC, q + PP_Q_NUM);
	writel(PP_CP_BASE + PP_DL_BUFF_OFF, q + PP_Q_BUFF);
	/* every slot is the CP's to fill */
	writel(PP_DL_NUM_DESC - 1, q + PP_Q_FORE);
	writel(0, q + PP_Q_REAR);
	sp->pp_dl_done = 0;
	/* the first word last: it makes the queue valid */
	wmb();
	writel(FIELD_PREP(PP_DL_NUM_QUEUES, 1) |
	       FIELD_PREP(PP_DL_DESC_MODE, PP_DL_MODE_SKTBUF) |
	       FIELD_PREP(PP_DL_MAX_PKT, PP_PKT), dl);

	/* the uplink info: the AP's word; the CP writes the rest */
	memset_io(sp->pp_ul, 0, PP_UL_DESC_OFF);
	writel(FIELD_PREP(PP_UL_INFO_NUM_QUEUES, PP_UL_NUM_QUEUES), sp->pp_ul);

	writel(SHANNON_AP_CAPS, sp->shm + SHM_CAP);
	writel(0, sp->shm + SHM_CAP + 8);
}

/*
 * At PHONE_START: check the CP took the capabilities, then lay out the
 * uplink queues for it.
 */
void shannon_net_phone_start(struct shannon_pci *sp)
{
	void __iomem *ul = sp->pp_ul;
	u32 cp_caps = readl(sp->shm + SHM_CAP + 4);
	u32 word0, quota, i;

	if ((SHANNON_AP_CAPS & cp_caps) != SHANNON_AP_CAPS) {
		pci_err(sp->pdev, "CP capabilities %#x lack the AP's %#x: no data\n",
			cp_caps, SHANNON_AP_CAPS);
		return;
	}

	word0 = readl(ul);
	quota = FIELD_GET(PP_UL_INFO_QUOTA, readl(ul + 4));
	sp->pp_ul_end_by_cp = word0 & PP_UL_INFO_END_BY_CP;
	if (!sp->pp_ul_end_by_cp && !quota) {
		pci_err(sp->pdev, "uplink: the AP marks batch ends, but the CP gave no quota\n");
		return;
	}
	sp->pp_ul_quota = quota;

	memset_io(ul + PP_UL_DESC_OFF, 0, PP_UL_DESC_SIZE);
	for (i = 0; i < PP_UL_NUM_QUEUES; i++) {
		void __iomem *q = ul + PP_UL_Q0 + i * PP_Q_INFO_LEN;

		writel(PP_CP_BASE + PP_UL_CP_OFFSET + PP_UL_DESC_OFF +
		       i * PP_UL_NUM_DESC * PP_UL_DESC_LEN, q + PP_Q_DESC);
		writel(PP_UL_NUM_DESC, q + PP_Q_NUM);
		writel(PP_CP_BASE + PP_UL_CP_OFFSET + PP_UL_BUFF_OFF + i * PP_UL_Q_BUFF_SIZE,
		       q + PP_Q_BUFF);
		writel(0, q + PP_Q_FORE);
		writel(0, q + PP_Q_REAR);
		sp->pp_ul_done[i] = 0;
	}
	/* the queues are in place before anything is sent on them */
	wmb();
	sp->pp_ul_active = true;
	pci_info(sp->pdev, "data: caps AP %#x CP %#x, downlink %u, uplink %u x %u, %s ends batches, quota %u\n",
		 SHANNON_AP_CAPS, cp_caps, PP_DL_NUM_DESC, PP_UL_NUM_QUEUES, PP_UL_NUM_DESC,
		 sp->pp_ul_end_by_cp ? "CP" : "AP", quota);
}

/* The CP crashed or stopped: nothing may go to the uplink until it restarts. */
void shannon_net_stop(struct shannon_pci *sp)
{
	sp->pp_ul_active = false;
}
