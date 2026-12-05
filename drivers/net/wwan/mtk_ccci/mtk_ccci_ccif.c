// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6877 (MD6297) CCIF0 transport and shared-memory ringbuffers
 */

#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/slab.h>

#include "mtk_ccci.h"

/* MD6297 normal & exception ringbuffer sizes (in bytes) */
static const u32 rx_queue_sizes[CCIF_QUEUE_NUM] = {
	80 * 1024, 80 * 1024, 40 * 1024, 80 * 1024,
	20 * 1024, 20 * 1024, 64 * 1024, 0,
	8 * 1024,  0,         0,         0,
	0,         0,         0,         0,
};

static const u32 tx_queue_sizes[CCIF_QUEUE_NUM] = {
	128 * 1024, 40 * 1024, 8 * 1024,  40 * 1024,
	20 * 1024,  20 * 1024, 64 * 1024, 0,
	8 * 1024,   0,         0,         0,
	0,          0,         0,         0,
};

static const u32 rx_exp_sizes[CCIF_QUEUE_NUM] = {
	12 * 1024, 32 * 1024, 8 * 1024, 0,
	0,         0,         8 * 1024, 0,
	0,         0,         0,        0,
	0,         0,         0,        0,
};

static const u32 tx_exp_sizes[CCIF_QUEUE_NUM] = {
	12 * 1024, 32 * 1024, 8 * 1024, 0,
	0,         0,         8 * 1024, 0,
	0,         0,         0,        0,
	0,         0,         0,        0,
};

static void rbf_copy_from_ring(const u8 *ring, u32 ring_len, u32 pos,
			       void *dst, u32 len)
{
	if (pos + len <= ring_len) {
		memcpy(dst, ring + pos, len);
	} else {
		u32 first = ring_len - pos;

		memcpy(dst, ring + pos, first);
		memcpy((u8 *)dst + first, ring, len - first);
	}
}

static void rbf_copy_to_ring(u8 *ring, u32 ring_len, u32 pos,
			     const void *src, u32 len)
{
	if (pos + len <= ring_len) {
		memcpy(ring + pos, src, len);
	} else {
		u32 first = ring_len - pos;

		memcpy(ring + pos, src, first);
		memcpy(ring, (const u8 *)src + first, len - first);
	}
}

static struct ccci_ringbuf *rbf_create(u8 *buf, u32 buf_size,
				       u32 rx_size, u32 tx_size)
{
	u32 buflen = CCCI_RINGBUF_CTL_LEN + rx_size + tx_size;
	struct ccci_ringbuf *rb;
	u32 *hdr, *ftr;

	if (buf_size < buflen)
		return NULL;

	memset(buf, 0, buflen);

	hdr = (u32 *)buf;
	hdr[0] = CCCI_RBF_HEADER;
	hdr[1] = CCCI_RBF_HEADER;

	ftr = (u32 *)(buf + buflen - 2 * sizeof(u32));
	ftr[0] = CCCI_RBF_FOOTER;
	ftr[1] = CCCI_RBF_FOOTER;

	rb = (struct ccci_ringbuf *)(buf + 2 * sizeof(u32));
	rb->rx_control.length = rx_size;
	rb->rx_control.read = 0;
	rb->rx_control.write = 0;
	rb->tx_control.length = tx_size;
	rb->tx_control.read = 0;
	rb->tx_control.write = 0;

	return rb;
}

static int rbf_readable(struct mtk_ccci *md, u8 qno, struct ccci_ringbuf *rb)
{
	u32 r, w, length, pkg_len, total_len, footer_pos;
	u32 header[2], footer[2];
	int avail;

	if (!rb || !rb->rx_control.length)
		return -ENODATA;

	r = READ_ONCE(rb->rx_control.read);
	w = READ_ONCE(rb->rx_control.write);
	length = rb->rx_control.length;
	rmb();

	avail = (int)w - (int)r;
	if (avail < 0)
		avail += length;

	if (avail < (int)(CCIF_HEADER_LEN + CCIF_FOOTER_LEN + sizeof(struct ccci_header)))
		return -ENODATA;

	rbf_copy_from_ring(rb->buffer, length, r, header, sizeof(header));
	if (header[0] != CCIF_PKG_HEADER) {
		dev_err_ratelimited(md->dev,
				    "Q%u bad rbf pkg header 0x%08x (r=%u w=%u len=%u)\n",
				    qno, header[0], r, w, length);
		return -EPROTO;
	}

	pkg_len = header[1];
	total_len = ALIGN(CCIF_HEADER_LEN + pkg_len + CCIF_FOOTER_LEN, 8);
	if (total_len > (u32)avail)
		return -EAGAIN;

	footer_pos = r + total_len - CCIF_FOOTER_LEN;
	if (footer_pos >= length)
		footer_pos -= length;

	rbf_copy_from_ring(rb->buffer, length, footer_pos, footer, sizeof(footer));
	if (footer[0] != CCIF_PKG_FOOTER || footer[1] != CCIF_PKG_FOOTER) {
		dev_err_ratelimited(md->dev,
				    "Q%u bad rbf pkg footer 0x%08x 0x%08x (pkg=%u)\n",
				    qno, footer[0], footer[1], pkg_len);
		return -EPROTO;
	}

	return pkg_len;
}

static void rbf_read_and_advance(struct ccci_ringbuf *rb, void *dst, u32 pkg_len)
{
	u32 r = READ_ONCE(rb->rx_control.read);
	u32 length = rb->rx_control.length;
	u32 data_pos, next_r;

	data_pos = r + CCIF_HEADER_LEN;
	if (data_pos >= length)
		data_pos -= length;

	rbf_copy_from_ring(rb->buffer, length, data_pos, dst, pkg_len);

	next_r = r + ALIGN(CCIF_HEADER_LEN + pkg_len + CCIF_FOOTER_LEN, 8);
	if (next_r >= length)
		next_r -= length;

	mb();
	WRITE_ONCE(rb->rx_control.read, next_r);
}

static int rbf_write(struct ccci_ringbuf *rb, const struct ccci_header *hdr,
		     const void *payload, size_t payload_len)
{
	u32 data_len = sizeof(*hdr) + payload_len;
	u32 aligned_data = ALIGN(data_len, 8);
	u32 total_len = CCIF_HEADER_LEN + aligned_data + CCIF_FOOTER_LEN;
	u32 header[2] = { CCIF_PKG_HEADER, data_len };
	u32 footer[2] = { CCIF_PKG_FOOTER, CCIF_PKG_FOOTER };
	u32 r, w, length, free_space;
	u8 *tx_buf;

	if (!rb || !rb->tx_control.length)
		return -EINVAL;

	r = READ_ONCE(rb->tx_control.read);
	w = READ_ONCE(rb->tx_control.write);
	length = rb->tx_control.length;
	rmb();

	if (r == w)
		free_space = length - 1;
	else if (r < w)
		free_space = length - w - 1 + r;
	else
		free_space = r - w - 1;

	if (total_len >= free_space)
		return -ENOSPC;

	tx_buf = rb->buffer + rb->rx_control.length;

	rbf_copy_to_ring(tx_buf, length, w, header, CCIF_HEADER_LEN);
	w += CCIF_HEADER_LEN;
	if (w >= length)
		w -= length;

	rbf_copy_to_ring(tx_buf, length, w, hdr, sizeof(*hdr));
	if (payload_len) {
		u32 ppos = w + sizeof(*hdr);

		if (ppos >= length)
			ppos -= length;
		rbf_copy_to_ring(tx_buf, length, ppos, payload, payload_len);
	}

	w += aligned_data;
	if (w >= length)
		w -= length;

	rbf_copy_to_ring(tx_buf, length, w, footer, CCIF_FOOTER_LEN);
	w += CCIF_FOOTER_LEN;
	if (w >= length)
		w -= length;

	mb();
	WRITE_ONCE(rb->tx_control.write, w);
	return 0;
}

int mtk_ccci_ccif_send_ch(struct mtk_ccci *md, u32 ch_id)
{
	u32 busy = readl(md->ap_ccif_base + APCCIF_BUSY);

	if (busy & BIT(ch_id))
		return -EBUSY;

	writel(BIT(ch_id), md->ap_ccif_base + APCCIF_BUSY);
	writel(ch_id, md->ap_ccif_base + APCCIF_TCHNUM);
	return 0;
}

int mtk_ccci_ccif_send_pkt(struct mtk_ccci *md, u8 qno,
			   struct ccci_header *hdr, const void *payload,
			   size_t payload_len)
{
	struct mtk_ccci_queue *q;
	unsigned long flags;
	int ret;

	if (qno >= CCIF_QUEUE_NUM)
		return -EINVAL;

	q = &md->queues[qno];

	spin_lock_irqsave(&q->tx_lock, flags);
	if (hdr->channel < CCCI_MAX_CH_NUM) {
		unsigned long sflags;

		spin_lock_irqsave(&md->seq_lock, sflags);
		hdr->seq_num = md->tx_seq[hdr->channel]++ & 0x7FFF;
		hdr->assert_bit = 1;
		if ((hdr->channel == CCCI_RPC_TX || hdr->channel == CCCI_FS_TX) &&
		    md->state != MD_STATE_BOOT_WAIT_HS2)
			hdr->assert_bit = 0;
		spin_unlock_irqrestore(&md->seq_lock, sflags);
	}

	ret = rbf_write(q->rb, hdr, payload, payload_len);
	if (!ret)
		mtk_ccci_ccif_send_ch(md, CCIF_RINGQ_BASE + qno);
	spin_unlock_irqrestore(&q->tx_lock, flags);

	return ret;
}

static void mtk_ccci_sram_rx_work(struct work_struct *work)
{
	struct mtk_ccci *md = container_of(work, struct mtk_ccci, sram_rx_work);
	struct ccci_header hdr;
	struct md_query_ap_feature md_feat;
	u32 *dst;
	size_t i;

	dst = (u32 *)&hdr;
	for (i = 0; i < sizeof(hdr) / 4; i++)
		dst[i] = readl(md->ap_ccif_base + APCCIF_CHDATA + i * 4);

	dst = (u32 *)&md_feat;
	for (i = 0; i < sizeof(md_feat) / 4; i++)
		dst[i] = readl(md->ap_ccif_base + APCCIF_CHDATA +
			       sizeof(hdr) + i * 4);

	dev_info(md->dev,
		 "CCIF SRAM RX: ch=%u data[0]=0x%08x data[1]=0x%08x resv=0x%08x pat=0x%08x/0x%08x\n",
		 hdr.channel, hdr.data[0], hdr.data[1], hdr.reserved,
		 md_feat.head_pattern, md_feat.tail_pattern);

	if (hdr.channel == CCCI_CONTROL_RX &&
	    hdr.data[1] == MD_INIT_START_BOOT &&
	    hdr.reserved == MD_INIT_CHK_ID) {
		mtk_ccci_handle_hs1(md, &hdr, &md_feat);
	}
}

static void mtk_ccci_queue_rx_work(struct work_struct *work)
{
	struct mtk_ccci_queue *q = container_of(work, struct mtk_ccci_queue, rx_work);
	struct mtk_ccci *md = q->md;
	unsigned long flags;
	int pkg_len, budget = 64;

	while (budget-- > 0) {
		struct sk_buff *skb;

		spin_lock_irqsave(&q->rx_lock, flags);
		pkg_len = rbf_readable(md, q->index, q->rb);
		if (pkg_len <= 0) {
			spin_unlock_irqrestore(&q->rx_lock, flags);
			break;
		}

		skb = alloc_skb(pkg_len, GFP_ATOMIC);
		if (!skb) {
			spin_unlock_irqrestore(&q->rx_lock, flags);
			dev_err_ratelimited(md->dev, "Q%u alloc_skb(%d) failed\n",
					    q->index, pkg_len);
			break;
		}

		rbf_read_and_advance(q->rb, skb_put(skb, pkg_len), pkg_len);
		spin_unlock_irqrestore(&q->rx_lock, flags);

		mtk_ccci_handle_rx_packet(md, q->index, skb);
	}

	if (budget <= 0)
		queue_work(md->wq, &q->rx_work);
}

static irqreturn_t mtk_ccci_ccif_irq0(int irq, void *data)
{
	struct mtk_ccci *md = data;
	u32 ch_id = readl(md->ap_ccif_base + APCCIF_RCHNUM);
	u32 low = ch_id & 0xFFFF;
	int i;

	if (!low)
		return IRQ_NONE;

	writel(low, md->ap_ccif_base + APCCIF_ACK);

	if (low & BIT(D2H_SRAM))
		queue_work(md->wq, &md->sram_rx_work);

	for (i = 0; i < CCIF_QUEUE_NUM; i++) {
		if (i == D2H_SRAM || i == CCIF_CCB_WAKEUP_CH)
			continue;
		if (low & BIT(CCIF_RINGQ_BASE + i))
			queue_work(md->wq, &md->queues[i].rx_work);
	}

	return IRQ_HANDLED;
}

static void mtk_ccci_exc_work(struct work_struct *work)
{
	struct mtk_ccci *md = container_of(work, struct mtk_ccci, exc_work);

	mtk_ccci_ccif_send_ch(md, H2D_EXCEPTION_ACK);
	msleep(250);
	mtk_ccci_dump_status(md, "ccif_exception");
}

static irqreturn_t mtk_ccci_ccif_irq1(int irq, void *data)
{
	struct mtk_ccci *md = data;
	u32 ch_id = readl(md->ap_ccif_base + APCCIF_RCHNUM);
	u32 high = ch_id & 0xFFFF0000;

	if (!high)
		return IRQ_NONE;

	writel(high, md->ap_ccif_base + APCCIF_ACK);

	if (high & BIT(AP_MD_SEQ_ERROR))
		dev_err(md->dev, "CCIF1: MD sequence error reported (ch=0x%08x)\n", ch_id);

	if (high & BIT(D2H_EXCEPTION_INIT)) {
		dev_err(md->dev, "CCIF1: MD exception init (ch=0x%08x)\n", ch_id);
		md->state = MD_STATE_EXCEPTION;
		queue_work(md->wq, &md->exc_work);
	}

	if (high & BIT(D2H_EXCEPTION_INIT_DONE))
		dev_err(md->dev, "CCIF1: MD exception init done (ch=0x%08x)\n", ch_id);

	return IRQ_HANDLED;
}

int mtk_ccci_ccif_ringbuf_init(struct mtk_ccci *md)
{
	struct ccci_smem_region *mcu = mtk_ccci_get_smem(md, SMEM_USER_CCISM_MCU);
	struct ccci_smem_region *exp = mtk_ccci_get_smem(md, SMEM_USER_CCISM_MCU_EXP);
	u8 *buf, *ebuf;
	u32 total = 0, etotal = 0;
	int i;

	if (!mcu || !mcu->ap_vir || !exp || !exp->ap_vir)
		return -EINVAL;

	buf = mcu->ap_vir;
	ebuf = exp->ap_vir;

	for (i = 0; i < CCIF_QUEUE_NUM; i++) {
		u32 sz = CCCI_RINGBUF_CTL_LEN + rx_queue_sizes[i] + tx_queue_sizes[i];
		u32 esz = CCCI_RINGBUF_CTL_LEN + rx_exp_sizes[i] + tx_exp_sizes[i];

		if (total + sz > mcu->size || etotal + esz > exp->size) {
			dev_err(md->dev, "CCISM smem too small at Q%d\n", i);
			return -ENOSPC;
		}

		md->queues[i].rb_normal = rbf_create(buf, sz, rx_queue_sizes[i], tx_queue_sizes[i]);
		md->queues[i].rb_exp = rbf_create(ebuf, esz, rx_exp_sizes[i], tx_exp_sizes[i]);
		md->queues[i].rb = md->queues[i].rb_normal;

		buf += sz;
		ebuf += esz;
		total += sz;
		etotal += esz;
	}

	mcu->size = total;
	dev_info(md->dev, "CCIF0 ringbuffers initialized (normal=%uB exp=%uB)\n",
		 total, etotal);
	return 0;
}

void mtk_ccci_ccif_reset_queues(struct mtk_ccci *md)
{
	unsigned long flags;
	int i;

	for (i = 0; i < CCIF_QUEUE_NUM; i++) {
		struct mtk_ccci_queue *q = &md->queues[i];

		flush_work(&q->rx_work);
		spin_lock_irqsave(&q->rx_lock, flags);
		if (q->rb_normal) {
			q->rb_normal->rx_control.read = 0;
			q->rb_normal->rx_control.write = 0;
		}
		if (q->rb_exp) {
			q->rb_exp->rx_control.read = 0;
			q->rb_exp->rx_control.write = 0;
		}
		q->rb = q->rb_normal;
		spin_unlock_irqrestore(&q->rx_lock, flags);

		spin_lock_irqsave(&q->tx_lock, flags);
		if (q->rb_normal) {
			q->rb_normal->tx_control.read = 0;
			q->rb_normal->tx_control.write = 0;
		}
		if (q->rb_exp) {
			q->rb_exp->tx_control.read = 0;
			q->rb_exp->tx_control.write = 0;
		}
		spin_unlock_irqrestore(&q->tx_lock, flags);
	}

	spin_lock_irqsave(&md->seq_lock, flags);
	memset(md->tx_seq, 0, sizeof(md->tx_seq));
	spin_unlock_irqrestore(&md->seq_lock, flags);
}

void mtk_ccci_ccif_reset_hw(struct mtk_ccci *md)
{
	struct ccci_smem_region *mdss_dbg;
	u32 i;

	/* Pulse CCIF0 + CCIF1 reset in INFRACFG_AO */
	regmap_write(md->infracfg_ao, INFRA_CCIF_RST_SET,
		     INFRA_CCIF0_RST_BIT | INFRA_CCIF1_RST_BIT);
	udelay(10);
	regmap_write(md->infracfg_ao, INFRA_CCIF_RST_CLR,
		     INFRA_CCIF0_RST_BIT | INFRA_CCIF1_RST_BIT);

	/* Clear both AP and MD CCIF0 SRAM */
	for (i = 0; i < APCCIF_SRAM_SIZE / 4; i++) {
		writel(0, md->ap_ccif_base + APCCIF_CHDATA + i * 4);
		writel(0, md->md_ccif_base + APCCIF_CHDATA + i * 4);
	}

	/* Write bootup trace magic + MDSS_DBG region at end of AP CCIF SRAM */
	mdss_dbg = mtk_ccci_get_smem(md, SMEM_USER_RAW_MDSS_DBG);
	if (mdss_dbg) {
		writel(0x7274626E, md->ap_ccif_base + APCCIF_CHDATA + APCCIF_SRAM_SIZE - 12);
		writel(mdss_dbg->md_phy, md->ap_ccif_base + APCCIF_CHDATA + APCCIF_SRAM_SIZE - 8);
		writel(mdss_dbg->size, md->ap_ccif_base + APCCIF_CHDATA + APCCIF_SRAM_SIZE - 4);
	}
}

void mtk_ccci_ccif_dump_regs(struct mtk_ccci *md)
{
	int i;

	dev_info(md->dev,
		 "AP_CCIF: CON=%08x BUSY=%08x START=%08x TCH=%08x RCH=%08x ACK=%08x\n",
		 readl(md->ap_ccif_base + APCCIF_CON),
		 readl(md->ap_ccif_base + APCCIF_BUSY),
		 readl(md->ap_ccif_base + APCCIF_START),
		 readl(md->ap_ccif_base + APCCIF_TCHNUM),
		 readl(md->ap_ccif_base + APCCIF_RCHNUM),
		 readl(md->ap_ccif_base + APCCIF_ACK));
	dev_info(md->dev,
		 "MD_CCIF: CON=%08x BUSY=%08x START=%08x TCH=%08x RCH=%08x ACK=%08x\n",
		 readl(md->md_ccif_base + APCCIF_CON),
		 readl(md->md_ccif_base + APCCIF_BUSY),
		 readl(md->md_ccif_base + APCCIF_START),
		 readl(md->md_ccif_base + APCCIF_TCHNUM),
		 readl(md->md_ccif_base + APCCIF_RCHNUM),
		 readl(md->md_ccif_base + APCCIF_ACK));

	for (i = 0; i < CCIF_QUEUE_NUM; i++) {
		struct ccci_ringbuf *rb = md->queues[i].rb;

		if (!rb || (!rb->rx_control.length && !rb->tx_control.length))
			continue;
		if (!rb->rx_control.write && !rb->tx_control.write &&
		    !rb->rx_control.read && !rb->tx_control.read)
			continue;
		dev_info(md->dev, "Q%d: RX(r=%u w=%u len=%u) TX(r=%u w=%u len=%u)\n",
			 i, rb->rx_control.read, rb->rx_control.write, rb->rx_control.length,
			 rb->tx_control.read, rb->tx_control.write, rb->tx_control.length);
	}
}

void mtk_ccci_ccif_enable_irqs(struct mtk_ccci *md)
{
	enable_irq(md->ccif_irq0);
	enable_irq(md->ccif_irq1);
}

void mtk_ccci_ccif_disable_irqs(struct mtk_ccci *md)
{
	disable_irq(md->ccif_irq0);
	disable_irq(md->ccif_irq1);
}

int mtk_ccci_ccif_init(struct mtk_ccci *md)
{
	int i, ret;

	spin_lock_init(&md->seq_lock);
	INIT_WORK(&md->sram_rx_work, mtk_ccci_sram_rx_work);
	INIT_WORK(&md->exc_work, mtk_ccci_exc_work);

	md->wq = alloc_workqueue("mtk_ccci", WQ_UNBOUND | WQ_MEM_RECLAIM | WQ_HIGHPRI, 0);
	if (!md->wq)
		return -ENOMEM;

	for (i = 0; i < CCIF_QUEUE_NUM; i++) {
		md->queues[i].md = md;
		md->queues[i].index = i;
		spin_lock_init(&md->queues[i].rx_lock);
		spin_lock_init(&md->queues[i].tx_lock);
		INIT_WORK(&md->queues[i].rx_work, mtk_ccci_queue_rx_work);
	}

	irq_set_status_flags(md->ccif_irq0, IRQ_NOAUTOEN);
	ret = devm_request_irq(md->dev, md->ccif_irq0, mtk_ccci_ccif_irq0,
			       0, "ccif0-data", md);
	if (ret) {
		destroy_workqueue(md->wq);
		return ret;
	}

	irq_set_status_flags(md->ccif_irq1, IRQ_NOAUTOEN);
	ret = devm_request_irq(md->dev, md->ccif_irq1, mtk_ccci_ccif_irq1,
			       0, "ccif0-exc", md);
	if (ret) {
		destroy_workqueue(md->wq);
		return ret;
	}

	return 0;
}

void mtk_ccci_ccif_fini(struct mtk_ccci *md)
{
	if (md->wq) {
		flush_workqueue(md->wq);
		destroy_workqueue(md->wq);
	}
}
