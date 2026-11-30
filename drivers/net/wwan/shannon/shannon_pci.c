// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Shannon modem (s5123): the PCIe endpoint.
 *
 * The modem reaches a fixed region of host memory (the "ipc" region) over
 * PCIe. Its start holds the ring pointers and the control words, then come
 * the FMT and RAW rings. While the CP boot loader runs, the boot protocol
 * goes over the RAW rings: requests as plain words into the TX ring (the boot
 * loader polls it), answers as framed messages in the RX ring, announced by
 * an MSI. The host rings the modem through a doorbell register in BAR 0.
 *
 * The layout below is from the Pixel 6 stock device tree; Samsung's cpif
 * driver (GPL-2.0) was read for its meaning. No code is taken from it.
 *
 * The control driver (shannon_ctrl.c) powers the modem and brings it onto
 * the link; it then has this side run the second boot stage
 * (shannon_pci_boot()), and the modem comes online.
 */

#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/pci.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "shannon.h"

#define SHANNON_DB_OFFSET	0x60000
/* the doorbell value: the interrupt number, with bit 16 set */
#define SHANNON_DB_VALID	BIT(16)

/* the ipc region */
#define SHM_MAGIC		0x000
#define SHM_ACCESS		0x004
#define SHM_FMT_PTR		0x008	/* TX head, TX tail, RX head, RX tail */
#define SHM_RAW_PTR		0x018
#define SHM_SRINFO_OFF		0x064
#define SHM_CAP_OFF		0x070
#define SHM_AP2CP_MSG		0x800
#define SHM_CP2AP_MSG		0x804
#define SHM_AP2CP_STATUS	0x808
#define SHM_CP2AP_STATUS	0x80c
#define SHM_FMT_BUF		0x1000
#define SHM_FMT_TXQ		0x1000
#define SHM_FMT_RXQ		0x1000
#define SHM_RAW_BUF		0x3000
#define SHM_RAW_TXQ		0x1fd000
#define SHM_RAW_RXQ		0x200000
#define SHM_HANDOVER		0x82c
#define SHM_SRINFO		0x300
#define SHM_CAP			0x0a0
#define SHM_CAP_LEN		0x10	/* two parts, AP and CP word each */

#define SHM_BOOT_MAGIC		0xbdbd
#define SHM_IPC_MAGIC		0xaa

/* ap2cp_msg / cp2ap_msg: a valid word, either ring bits or a command */
#define MSG_VALID		BIT(7)
#define MSG_CMD			BIT(6)
#define MSG_CMD_FIELD		GENMASK(5, 0)
#define CMD_INIT_START		0x01
#define CMD_INIT_END		0x02
#define CMD_CRASH_RESET		0x07
#define CMD_PHONE_START		0x08
#define CMD_CRASH_EXIT		0x09
#define CMD_PIF_INIT_DONE	0x0d
#define cmd2msg(c)		(MSG_VALID | MSG_CMD | (c))

/* ap2cp_status: dual SIM detect */
#define SHM_STATUS_DS_DET	GENMASK(15, 14)

/* SIT frame header */
#define SIT_SYNC		0xabcd
#define SIT_HDR_LEN		12
#define SIT_CFG_SINGLE		0xc000
#define SIT_CH_BOOT		0xf1

#define SHANNON_NUM_MSI		4

struct shannon_ring {
	void __iomem *ptr;	/* head, tail */
	void __iomem *buf;
	u32 size;
};

struct shannon_pci {
	struct pci_dev *pdev;
	void __iomem *bar0;
	void __iomem *shm;
	resource_size_t shm_size;
	struct shannon_ring raw_tx, raw_rx;
	struct work_struct cmd_work;
	u32 last_msg;
	bool online;
	struct completion online_done;
	u16 tx_seq;
	u8 tx_ch_seq[256];
	atomic_t msi_count[SHANNON_NUM_MSI];
	wait_queue_head_t rx_wait;
};

static u32 ring_head(struct shannon_ring *r)
{
	return readl(r->ptr);
}

static u32 ring_tail(struct shannon_ring *r)
{
	return readl(r->ptr + 4);
}

/* Copy into a ring at pos, wrapping; returns the position after it */
static u32 ring_put(struct shannon_ring *r, u32 pos, const void *data, u32 len)
{
	u32 first = min(len, r->size - pos);

	if (data) {
		memcpy_toio(r->buf + pos, data, first);
		memcpy_toio(r->buf, data + first, len - first);
	} else {
		memset_io(r->buf + pos, 0, first);
		memset_io(r->buf, 0, len - first);
	}
	return (pos + len) % r->size;
}

/*
 * Put one SIT frame on a TX ring: the header, then two pieces of data
 * (either may be empty), then padding to 8 bytes.
 */
static int ring_write_frame(struct shannon_pci *sp, struct shannon_ring *r, u8 ch,
			    const void *d1, u32 len1, const void *d2, u32 len2)
{
	u32 len = SIT_HDR_LEN + len1 + len2, total = ALIGN(len, 8);
	u32 in = ring_head(r), out = ring_tail(r), space;
	u8 hdr[SIT_HDR_LEN];

	if (len > U16_MAX)
		return -EMSGSIZE;
	if (in >= r->size || out >= r->size)
		return -EIO;
	space = in < out ? out - in - 1 : r->size + out - in - 1;
	if (space < total)
		return -ENOSPC;

	put_unaligned_le16(SIT_SYNC, hdr);
	put_unaligned_le16(++sp->tx_seq, hdr + 2);
	put_unaligned_le16(SIT_CFG_SINGLE, hdr + 4);
	put_unaligned_le16(len, hdr + 6);
	hdr[8] = ch;
	hdr[9] = ++sp->tx_ch_seq[ch];
	hdr[10] = 0;
	hdr[11] = 0;

	in = ring_put(r, in, hdr, SIT_HDR_LEN);
	in = ring_put(r, in, d1, len1);
	in = ring_put(r, in, d2, len2);
	in = ring_put(r, in, NULL, total - len);
	/* the frame before the head that publishes it */
	wmb();
	writel(in, r->ptr);
	return 0;
}

static void ring_read(struct shannon_ring *r, u32 pos, void *data, u32 len)
{
	u32 first = min(len, r->size - pos);

	memcpy_fromio(data, r->buf + pos, first);
	memcpy_fromio(data + first, r->buf, len - first);
}

/* Take one SIT frame off a RX ring; returns its payload length */
static int ring_read_frame(struct shannon_pci *sp, struct shannon_ring *r,
			   u8 *ch, void *data, u32 max)
{
	struct device *dev = &sp->pdev->dev;
	u32 in = ring_head(r), out = ring_tail(r), used, len, total;
	u8 hdr[SIT_HDR_LEN];

	if (in >= r->size || out >= r->size)
		return -EIO;
	used = in >= out ? in - out : r->size - out + in;
	if (!used)
		return 0;
	if (used < SIT_HDR_LEN)
		return -EIO;

	/* the head before the data it publishes */
	rmb();
	ring_read(r, out, hdr, SIT_HDR_LEN);
	if (get_unaligned_le16(hdr) != SIT_SYNC) {
		dev_err(dev, "RX frame at %u: %*ph\n", out, SIT_HDR_LEN, hdr);
		return -EIO;
	}
	len = get_unaligned_le16(hdr + 6);
	total = ALIGN(len, 8);
	if (len < SIT_HDR_LEN || total > used) {
		dev_err(dev, "RX frame at %u: len %u, %u in the ring\n", out, len, used);
		return -EIO;
	}
	*ch = hdr[8];
	len -= SIT_HDR_LEN;
	if (len > max)
		return -EMSGSIZE;
	ring_read(r, (out + SIT_HDR_LEN) % r->size, data, len);
	writel((out + total) % r->size, r->ptr + 4);
	return len;
}

static void shannon_ring_init(struct shannon_ring *r, void __iomem *shm,
			      u32 ptr, u32 buf, u32 size)
{
	r->ptr = shm + ptr;
	r->buf = shm + buf;
	r->size = size;
}

/*
 * Lay the shared memory out for the boot loader. This happens before the
 * link comes up: the boot loader looks at it as soon as it is on the link.
 */
void shannon_shm_boot_init(void __iomem *shm, const struct shannon_handover *hb)
{
	int i;

	writel(0, shm + SHM_MAGIC);
	writel(0, shm + SHM_ACCESS);
	for (i = 0; i < 4; i++) {
		writel(0, shm + SHM_FMT_PTR + 4 * i);
		writel(0, shm + SHM_RAW_PTR + 4 * i);
	}

	writel(SHM_SRINFO, shm + SHM_SRINFO_OFF);
	writel(SHM_CAP, shm + SHM_CAP_OFF);
	for (i = 0; i < SHM_CAP_LEN; i += 4)
		writel(0, shm + SHM_CAP + i);
	writel(FIELD_PREP(SHM_STATUS_DS_DET, 1), shm + SHM_AP2CP_STATUS);
	writel(0, shm + SHM_CP2AP_STATUS);
	writel(0, shm + SHM_AP2CP_MSG);
	writel(0, shm + SHM_CP2AP_MSG);
	/* no stale data where the boot loader starts reading (test) */
	memset_io(shm + SHM_RAW_BUF, 0, SZ_4K);
	memset_io(shm + SHM_RAW_BUF + SHM_RAW_TXQ, 0, SZ_4K);

	/* without it the CP stops soon after it has started */
	memcpy_toio(shm + SHM_HANDOVER, hb, sizeof(*hb));

	writel(1, shm + SHM_ACCESS);
	writel(SHM_BOOT_MAGIC, shm + SHM_MAGIC);
}

/* Send a command to the CP: the word in ap2cp_msg, then the doorbell */
static void shannon_send_cmd(struct shannon_pci *sp, u32 cmd)
{
	writel(cmd2msg(cmd), sp->shm + SHM_AP2CP_MSG);
	/* the command in memory before the doorbell that announces it */
	wmb();
	writel(SHANNON_DB_VALID, sp->bar0 + SHANNON_DB_OFFSET);
	readl(sp->bar0 + SHANNON_DB_OFFSET);
}

/* The rings for IPC, once the CP has started */
static void shannon_shm_ipc_init(struct shannon_pci *sp)
{
	void __iomem *shm = sp->shm;
	int i;

	writel(0, shm + SHM_MAGIC);
	writel(0, shm + SHM_ACCESS);
	for (i = 0; i < 4; i++) {
		writel(0, shm + SHM_FMT_PTR + 4 * i);
		writel(0, shm + SHM_RAW_PTR + 4 * i);
	}
	writel(SHM_IPC_MAGIC, shm + SHM_MAGIC);
	writel(1, shm + SHM_ACCESS);
}

static void shannon_cmd_work(struct work_struct *work)
{
	struct shannon_pci *sp = container_of(work, struct shannon_pci, cmd_work);
	u32 msg = readl(sp->shm + SHM_CP2AP_MSG);
	u32 cmd = FIELD_GET(MSG_CMD_FIELD, msg);

	if (!(msg & MSG_VALID) || !(msg & MSG_CMD))
		return;

	switch (cmd) {
	case CMD_INIT_START:
		if (sp->last_msg == msg)
			return;
		/* no AP capabilities yet: no packet processor, no channel extension */
		writel(0, sp->shm + SHM_CAP);
		writel(0, sp->shm + SHM_CAP + 8);
		shannon_send_cmd(sp, CMD_PIF_INIT_DONE);
		pci_info(sp->pdev, "INIT_START <- CP, PIF_INIT_DONE -> CP\n");
		break;
	case CMD_PHONE_START:
		if (!sp->online) {
			pci_info(sp->pdev, "PHONE_START <- CP, capabilities AP %#x %#x CP %#x %#x\n",
				 readl(sp->shm + SHM_CAP), readl(sp->shm + SHM_CAP + 8),
				 readl(sp->shm + SHM_CAP + 4), readl(sp->shm + SHM_CAP + 12));
			shannon_shm_ipc_init(sp);
		}
		shannon_send_cmd(sp, CMD_INIT_END);
		if (!sp->online)
			pci_info(sp->pdev, "online\n");
		sp->online = true;
		complete_all(&sp->online_done);
		break;
	case CMD_CRASH_RESET:
	case CMD_CRASH_EXIT:
		if (sp->last_msg != msg)
			pci_err(sp->pdev, "CP crash (cmd %#x)\n", cmd);
		sp->online = false;
		break;
	default:
		if (sp->last_msg != msg)
			pci_info(sp->pdev, "command %#x <- CP\n", cmd);
		break;
	}
	sp->last_msg = msg;
}

static irqreturn_t shannon_msi(int irq, void *data)
{
	struct shannon_pci *sp = data;
	int vec = irq - pci_irq_vector(sp->pdev, 0);

	if (vec >= 0 && vec < SHANNON_NUM_MSI)
		atomic_inc(&sp->msi_count[vec]);
	wake_up(&sp->rx_wait);
	schedule_work(&sp->cmd_work);
	return IRQ_HANDLED;
}

static void shannon_dump_state(struct shannon_pci *sp, const char *where)
{
	pci_dbg(sp->pdev,
		"%s: magic %#x FMT TX %u/%u RX %u/%u RAW TX %u/%u RX %u/%u cp2ap_msg %#x cp2ap_status %#x msi %d %d %d %d\n",
		where, readl(sp->shm + SHM_MAGIC),
		readl(sp->shm + SHM_FMT_PTR), readl(sp->shm + SHM_FMT_PTR + 4),
		readl(sp->shm + SHM_FMT_PTR + 8), readl(sp->shm + SHM_FMT_PTR + 12),
		ring_head(&sp->raw_tx), ring_tail(&sp->raw_tx),
		ring_head(&sp->raw_rx), ring_tail(&sp->raw_rx),
		readl(sp->shm + SHM_CP2AP_MSG), readl(sp->shm + SHM_CP2AP_STATUS),
		atomic_read(&sp->msi_count[0]), atomic_read(&sp->msi_count[1]),
		atomic_read(&sp->msi_count[2]), atomic_read(&sp->msi_count[3]));
}

/*
 * The second boot stage: the boot loader takes the rest of the image over
 * the boot channel, section by section ("std_udl"). Each request is a frame
 * of its own and the boot loader answers each one with a 32-bit code. With
 * s = the section's index in the table of contents << 4:
 *
 *   start   0xa100 | s                         -> 0xc100 | s
 *   data    0xa10b | s, len + 8, total, offset -> 0xc10b | s
 *   crc     0xa301 | s, crc                    -> 0xc300 | s
 *   done    0xa00b / 0xa10d | s (see below)    -> 0xc00b / 0xc10d | s
 *   finish  0xa400                             -> 0xc400
 *
 * The table of contents goes first, as stage 1; the boot loader keeps it
 * and takes each later section's load address and size from it. Then come
 * the sections up to index 7 (the boot loader takes no later stage). NV_NORM,
 * NV_PROT and REPLAY carry no data in the image: theirs come from files of
 * the device's own.
 *
 * These are facts of the protocol, as stock cbd speaks it; no code is taken.
 */
#define UDL_CHUNK		0xc000
#define UDL_TIMEOUT_MS		3000
#define UDL_MAX_STAGE		7
#define SHANNON_TOC_ENTRIES	64

struct shannon_toc_entry {
	char name[12];
	__le32 offset;
	__le32 load_addr;
	__le32 size;
	__le32 crc;
	__le32 id;
} __packed;

static const struct {
	const char *section;
	const char *file;
} shannon_nv_files[] = {
	{ "NV_NORM", "nv_normal.bin" },
	{ "NV_PROT", "nv_protected.bin" },
	{ "REPLAY", "replay_region.bin" },
};

/* Send one request on the boot channel and check the answer */
static int shannon_udl_xfer(struct shannon_pci *sp, const void *req, u32 len,
			    const void *data, u32 data_len, u32 exp)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(UDL_TIMEOUT_MS);
	u32 resp;
	u8 ch;
	int ret;

	while ((ret = ring_write_frame(sp, &sp->raw_tx, SIT_CH_BOOT, req, len,
				       data, data_len)) == -ENOSPC) {
		if (time_after(jiffies, timeout))
			return -ETIMEDOUT;
		usleep_range(100, 200);
	}
	if (ret)
		return ret;

	if (!wait_event_timeout(sp->rx_wait,
				ring_head(&sp->raw_rx) != ring_tail(&sp->raw_rx),
				msecs_to_jiffies(UDL_TIMEOUT_MS)))
		return -ETIMEDOUT;
	ret = ring_read_frame(sp, &sp->raw_rx, &ch, &resp, sizeof(resp));
	if (ret != sizeof(resp))
		return ret < 0 ? ret : -EPROTO;
	if (ch != SIT_CH_BOOT || resp != exp) {
		pci_err(sp->pdev, "boot: answer %#x on channel %#x to %#x, expected %#x\n",
			resp, ch, get_unaligned_le32(req), exp);
		return -EPROTO;
	}
	return 0;
}

static int shannon_udl_cmd(struct shannon_pci *sp, u32 req, u32 exp)
{
	return shannon_udl_xfer(sp, &req, sizeof(req), NULL, 0, exp);
}

static int shannon_udl_section(struct shannon_pci *sp, const char *name,
			       const u8 *data, u32 size, u32 crc,
			       unsigned int stage, bool first)
{
	u32 s = (stage << 4) & 0xfff0, sent;
	struct {
		__le16 cmd;
		__le16 len;
		__le32 total;
		__le32 offset;
	} __packed frm;
	__le32 crcreq[2];
	int ret, try;

	/* the boot loader may need a few seconds before its first answer */
	for (try = 0; try < (first ? 15 : 1); try++) {
		ret = shannon_udl_cmd(sp, 0xa100 | s, 0xc100 | s);
		if (ret != -ETIMEDOUT)
			break;
	}
	if (ret) {
		pci_err(sp->pdev, "boot: %s stage %u start: %d\n", name, stage, ret);
		return ret;
	}

	for (sent = 0; sent < size; sent += UDL_CHUNK) {
		u32 chunk = min(size - sent, UDL_CHUNK);

		frm.cmd = cpu_to_le16(0xa10b | s);
		frm.len = cpu_to_le16(chunk + 8);
		frm.total = cpu_to_le32(size);
		frm.offset = cpu_to_le32(sent);
		ret = shannon_udl_xfer(sp, &frm, sizeof(frm), data + sent, chunk,
				       0xc10b | s);
		if (ret) {
			pci_err(sp->pdev, "boot: %s at %u of %u: %d\n", name, sent, size, ret);
			return ret;
		}
	}

	if (crc) {
		crcreq[0] = cpu_to_le32(0xa301 | s);
		crcreq[1] = cpu_to_le32(crc);
		ret = shannon_udl_xfer(sp, crcreq, sizeof(crcreq), NULL, 0, 0xc300 | s);
		if (ret) {
			pci_err(sp->pdev, "boot: %s crc: %d\n", name, ret);
			return ret;
		}
	}

	/* the first stage ends in a code of its own */
	if (first)
		ret = shannon_udl_cmd(sp, 0xa00b | (s & 0x5ff0), 0xc00b | (s & 0x3ff0));
	else
		ret = shannon_udl_cmd(sp, 0xa10d | (s & 0x5ef0), 0xc10d | (s & 0x3ef0));
	if (ret)
		pci_err(sp->pdev, "boot: %s stage %u done: %d\n", name, stage, ret);
	return ret;
}

static int shannon_boot_stage2(struct shannon_pci *sp, const char *fw_name)
{
	struct device *dev = &sp->pdev->dev;
	const struct shannon_toc_entry *toc;
	const struct firmware *fw;
	unsigned int i, j, n;
	ktime_t t0 = ktime_get();
	int ret;

	ret = request_firmware(&fw, fw_name, dev);
	if (ret)
		return ret;

	toc = (const void *)fw->data;
	if (fw->size < sizeof(*toc) * SHANNON_TOC_ENTRIES ||
	    strncmp(toc[0].name, "TOC", sizeof(toc[0].name))) {
		dev_err(dev, "boot: no table of contents in %s\n", fw_name);
		ret = -EINVAL;
		goto out;
	}
	for (n = 0; n < SHANNON_TOC_ENTRIES && toc[n].name[0]; n++) {
		u32 off = le32_to_cpu(toc[n].offset), size = le32_to_cpu(toc[n].size);

		if (off > fw->size || size > fw->size - off) {
			dev_err(dev, "boot: %.12s outside %s\n", toc[n].name, fw_name);
			ret = -EINVAL;
			goto out;
		}
	}

	ret = shannon_udl_section(sp, "TOC", fw->data, le32_to_cpu(toc[0].size),
				  le32_to_cpu(toc[0].crc), 1, true);
	if (ret)
		goto out;

	for (i = 1; i < n; i++) {
		const struct shannon_toc_entry *e = &toc[i];
		u32 size = le32_to_cpu(e->size);
		const struct firmware *nv = NULL;
		const u8 *data = fw->data + le32_to_cpu(e->offset);
		char name[sizeof(e->name) + 1];

		strscpy(name, e->name, sizeof(name));
		if (!strcmp(name, "BOOT") || !size)
			continue;
		if (i > UDL_MAX_STAGE) {
			dev_dbg(dev, "boot: %s, stage %u, not taken\n", name, i);
			continue;
		}

		for (j = 0; j < ARRAY_SIZE(shannon_nv_files); j++)
			if (!strcmp(name, shannon_nv_files[j].section))
				break;
		if (j < ARRAY_SIZE(shannon_nv_files)) {
			char *path = shannon_fw_path(fw_name, shannon_nv_files[j].file);

			if (!path) {
				ret = -ENOMEM;
				goto out;
			}
			ret = request_firmware(&nv, path, dev);
			kfree(path);
			if (ret)
				goto out;
			if (nv->size != size) {
				dev_err(dev, "boot: %s is %zu bytes, %s takes %u\n",
					shannon_nv_files[j].file, nv->size, name, size);
				release_firmware(nv);
				ret = -EINVAL;
				goto out;
			}
			data = nv->data;
		} else if (!le32_to_cpu(e->offset)) {
			dev_err(dev, "boot: %s has no data\n", name);
			ret = -EINVAL;
			goto out;
		}

		ret = shannon_udl_section(sp, name, data, size, le32_to_cpu(e->crc), i, false);
		release_firmware(nv);
		if (ret)
			goto out;
		dev_info(dev, "boot: %s, %u bytes\n", name, size);
	}

	ret = shannon_udl_cmd(sp, 0xa400, 0xc400);
	if (ret)
		dev_err(dev, "boot: finish: %d\n", ret);
	else
		dev_info(dev, "boot: image loaded in %lld ms\n",
			 ktime_ms_delta(ktime_get(), t0));
out:
	release_firmware(fw);
	return ret;
}

#define SHANNON_ONLINE_TIMEOUT_MS	10000

/*
 * The second boot stage, then the wait for the CP to come online. Called by
 * the control driver once the modem is on the link, with FW_NAME the image.
 */
int shannon_pci_boot(struct pci_dev *pdev, const char *fw_name)
{
	struct shannon_pci *sp;
	int ret;

	if (pdev->driver != &shannon_pci_driver)
		return -ENODEV;
	sp = pci_get_drvdata(pdev);

	reinit_completion(&sp->online_done);
	sp->online = false;
	sp->last_msg = 0;
	ret = shannon_boot_stage2(sp, fw_name);
	shannon_dump_state(sp, "after stage 2");
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&sp->online_done,
					 msecs_to_jiffies(SHANNON_ONLINE_TIMEOUT_MS))) {
		pci_err(pdev, "the CP did not come online\n");
		return -ETIMEDOUT;
	}
	return 0;
}

static int shannon_pci_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct device *dev = &pdev->dev;
	struct shannon_pci *sp;
	struct resource res;
	int i, ret, nvec;

	/* 144d:a5a5 is also the ID of Samsung's own root ports */
	if (!of_device_is_compatible(dev->of_node, "pci144d,a5a5"))
		return -ENODEV;

	sp = devm_kzalloc(dev, sizeof(*sp), GFP_KERNEL);
	if (!sp)
		return -ENOMEM;
	sp->pdev = pdev;
	init_waitqueue_head(&sp->rx_wait);
	init_completion(&sp->online_done);

	ret = of_reserved_mem_region_to_resource_byname(dev->of_node, "ipc", &res);
	if (ret)
		return dev_err_probe(dev, ret, "no ipc memory region\n");
	sp->shm_size = resource_size(&res);
	sp->shm = devm_ioremap_wc(dev, res.start, sp->shm_size);
	if (!sp->shm)
		return -ENOMEM;
	shannon_ring_init(&sp->raw_tx, sp->shm, SHM_RAW_PTR, SHM_RAW_BUF, SHM_RAW_TXQ);
	shannon_ring_init(&sp->raw_rx, sp->shm, SHM_RAW_PTR + 8,
			  SHM_RAW_BUF + SHM_RAW_TXQ, SHM_RAW_RXQ);

	ret = pcim_enable_device(pdev);
	if (ret)
		return dev_err_probe(dev, ret, "enable\n");
	pci_set_master(pdev);

	sp->bar0 = pcim_iomap_region(pdev, 0, "shannon");
	if (IS_ERR(sp->bar0))
		return dev_err_probe(dev, PTR_ERR(sp->bar0), "BAR 0\n");

	/* before the interrupts that queue it, so it is cancelled after them */
	ret = devm_work_autocancel(dev, &sp->cmd_work, shannon_cmd_work);
	if (ret)
		return ret;

	nvec = pci_alloc_irq_vectors(pdev, SHANNON_NUM_MSI, SHANNON_NUM_MSI, PCI_IRQ_MSI);
	if (nvec < 0)
		return dev_err_probe(dev, nvec, "%d MSI vectors\n", SHANNON_NUM_MSI);
	for (i = 0; i < nvec; i++) {
		ret = devm_request_irq(dev, pci_irq_vector(pdev, i), shannon_msi, 0,
				       "shannon", sp);
		if (ret)
			return dev_err_probe(dev, ret, "MSI %d\n", i);
	}

	pci_set_drvdata(pdev, sp);
	pci_info(pdev, "BAR 0 %pR, ipc %pR, %d MSI\n", &pdev->resource[0], &res, nvec);
	return 0;
}

static const struct pci_device_id shannon_pci_ids[] = {
	/* the class comes from a PCI quirk: the modem reports none */
	{ PCI_DEVICE(PCI_VENDOR_ID_SAMSUNG, 0xa5a5),
	  .class = PCI_CLASS_COMMUNICATION_OTHER << 8, .class_mask = 0xffff00 },
	{ }
};
MODULE_DEVICE_TABLE(pci, shannon_pci_ids);

/*
 * The control driver holds the modem's pci_dev and calls into this side
 * while the modem is on: only it takes the modem off the bus, so this
 * driver is not unbound from sysfs.
 */
struct pci_driver shannon_pci_driver = {
	.name = "shannon",
	.id_table = shannon_pci_ids,
	.probe = shannon_pci_probe,
	.driver.suppress_bind_attrs = true,
};
