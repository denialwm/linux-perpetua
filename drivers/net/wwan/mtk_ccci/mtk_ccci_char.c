// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6877 CCCI character device ports (/dev/ccci_fs, /dev/ttyC0, ...)
 */

#include <linux/fs.h>
#include <linux/poll.h>
#include <linux/uaccess.h>

#include "mtk_ccci.h"

struct mtk_ccci_port_cfg {
	const char *name;
	u16 tx_ch;
	u16 rx_ch;
	u8 qno;
	bool user_header;
	bool drop_if_closed;
	unsigned int max_rx_qlen;
};

static const struct mtk_ccci_port_cfg port_cfgs[MTK_CCCI_NUM_PORTS] = {
	{
		.name = "ccci_fs",
		.tx_ch = CCCI_FS_TX,
		.rx_ch = CCCI_FS_RX,
		.qno = 4,
		.user_header = true,
		.drop_if_closed = false,
		.max_rx_qlen = 64,
	},
	{
		.name = "ttyC0",
		.tx_ch = CCCI_UART2_TX,
		.rx_ch = CCCI_UART2_RX,
		.qno = 5,
		.user_header = false,
		.drop_if_closed = false,
		.max_rx_qlen = 64,
	},
	{
		.name = "ttyC1",
		.tx_ch = CCCI_MD_LOG_TX,
		.rx_ch = CCCI_MD_LOG_RX,
		.qno = 2,
		.user_header = false,
		.drop_if_closed = true,
		.max_rx_qlen = 32,
	},
	{
		.name = "ccci_rpc",
		.tx_ch = CCCI_RPC_TX,
		.rx_ch = CCCI_RPC_RX,
		.qno = 1,
		.user_header = true,
		.drop_if_closed = false,
		.max_rx_qlen = 32,
	},
};

static int mtk_ccci_port_open(struct inode *inode, struct file *filp)
{
	struct miscdevice *misc = filp->private_data;
	struct mtk_ccci_port *port = container_of(misc, struct mtk_ccci_port, misc);

	filp->private_data = port;
	atomic_inc(&port->open_cnt);
	return 0;
}

static int mtk_ccci_port_release(struct inode *inode, struct file *filp)
{
	struct mtk_ccci_port *port = filp->private_data;

	atomic_dec(&port->open_cnt);
	return 0;
}

static ssize_t mtk_ccci_port_read(struct file *filp, char __user *buf,
				  size_t count, loff_t *ppos)
{
	struct mtk_ccci_port *port = filp->private_data;
	struct sk_buff *skb;
	size_t hdr_skip, avail, to_copy;
	int ret;

	while (skb_queue_empty(&port->rx_list)) {
		if (filp->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(port->rx_wq,
					       !skb_queue_empty(&port->rx_list));
		if (ret)
			return ret;
	}

	skb = skb_dequeue(&port->rx_list);
	if (!skb)
		return -EAGAIN;

	hdr_skip = port->user_header ? 0 : sizeof(struct ccci_header);
	if (skb->len <= hdr_skip) {
		kfree_skb(skb);
		return 0;
	}

	avail = skb->len - hdr_skip;
	to_copy = min(count, avail);
	if (copy_to_user(buf, skb->data + hdr_skip, to_copy)) {
		skb_queue_head(&port->rx_list, skb);
		return -EFAULT;
	}

	if (to_copy < avail && !port->user_header) {
		skb_pull(skb, hdr_skip + to_copy);
		/* Prepend dummy header space so next read skips cleanly */
		skb_push(skb, hdr_skip);
		skb_queue_head(&port->rx_list, skb);
	} else {
		kfree_skb(skb);
	}

	return to_copy;
}

static ssize_t mtk_ccci_port_write(struct file *filp, const char __user *buf,
				   size_t count, loff_t *ppos)
{
	struct mtk_ccci_port *port = filp->private_data;
	struct mtk_ccci *md = port->md;
	struct ccci_header hdr;
	size_t max_payload = CCCI_MTU + 128;
	u8 *kbuf;
	int ret;

	if (!count)
		return 0;
	if (count > max_payload)
		count = max_payload;

	kbuf = kmalloc(count, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	if (copy_from_user(kbuf, buf, count)) {
		kfree(kbuf);
		return -EFAULT;
	}

	if (port->user_header) {
		if (count < sizeof(hdr)) {
			kfree(kbuf);
			return -EINVAL;
		}
		memcpy(&hdr, kbuf, sizeof(hdr));
		hdr.channel = port->tx_ch;
		hdr.data[1] = count;
		ret = mtk_ccci_ccif_send_pkt(md, port->qno, &hdr,
					     kbuf + sizeof(hdr),
					     count - sizeof(hdr));
	} else {
		hdr.data[0] = 0;
		hdr.data[1] = sizeof(hdr) + count;
		hdr.channel = port->tx_ch;
		hdr.seq_num = 0;
		hdr.assert_bit = 0;
		hdr.reserved = 0;
		ret = mtk_ccci_ccif_send_pkt(md, port->qno, &hdr, kbuf, count);
	}

	kfree(kbuf);
	if (ret)
		return ret;
	return count;
}

static __poll_t mtk_ccci_port_poll(struct file *filp, poll_table *wait)
{
	struct mtk_ccci_port *port = filp->private_data;
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;

	poll_wait(filp, &port->rx_wq, wait);
	if (!skb_queue_empty(&port->rx_list))
		mask |= EPOLLIN | EPOLLRDNORM;
	return mask;
}

static long mtk_ccci_port_ioctl(struct file *filp, unsigned int cmd,
				unsigned long arg)
{
	struct mtk_ccci_port *port = filp->private_data;
	struct mtk_ccci *md = port->md;
	unsigned int state;

	switch (cmd) {
	case CCCI_IOC_GET_MD_STATE:
		switch (md->state) {
		case MD_STATE_BOOT_WAIT_HS1:
		case MD_STATE_BOOT_WAIT_HS2:
			state = 1; /* MD_STATE_BOOTING */
			break;
		case MD_STATE_READY:
			state = 2; /* MD_STATE_READY */
			break;
		case MD_STATE_EXCEPTION:
			state = 3; /* MD_STATE_EXCEPTION */
			break;
		default:
			state = 0; /* MD_STATE_INVALID */
			break;
		}
		if (put_user(state, (unsigned int __user *)arg))
			return -EFAULT;
		return 0;
	default:
		return -ENOTTY;
	}
}

static const struct file_operations mtk_ccci_port_fops = {
	.owner = THIS_MODULE,
	.open = mtk_ccci_port_open,
	.release = mtk_ccci_port_release,
	.read = mtk_ccci_port_read,
	.write = mtk_ccci_port_write,
	.poll = mtk_ccci_port_poll,
	.unlocked_ioctl = mtk_ccci_port_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

bool mtk_ccci_char_deliver(struct mtk_ccci *md, u16 rx_ch, struct sk_buff *skb)
{
	int i;

	for (i = 0; i < MTK_CCCI_NUM_PORTS; i++) {
		struct mtk_ccci_port *port = &md->ports[i];

		if (port->rx_ch != rx_ch)
			continue;

		if (port->drop_if_closed && !atomic_read(&port->open_cnt)) {
			kfree_skb(skb);
			return true;
		}

		if (skb_queue_len(&port->rx_list) >= port->max_rx_qlen) {
			dev_warn_ratelimited(md->dev,
					     "port %s RX queue full (%u), dropping\n",
					     port->name, port->max_rx_qlen);
			kfree_skb(skb);
			return true;
		}

		skb_queue_tail(&port->rx_list, skb);
		wake_up_interruptible(&port->rx_wq);
		return true;
	}

	return false;
}

void mtk_ccci_char_flush_fs(struct mtk_ccci *md)
{
	skb_queue_purge(&md->ports[0].rx_list);
}

int mtk_ccci_char_init(struct mtk_ccci *md)
{
	int i, ret;

	for (i = 0; i < MTK_CCCI_NUM_PORTS; i++) {
		struct mtk_ccci_port *port = &md->ports[i];

		port->md = md;
		port->name = port_cfgs[i].name;
		port->tx_ch = port_cfgs[i].tx_ch;
		port->rx_ch = port_cfgs[i].rx_ch;
		port->qno = port_cfgs[i].qno;
		port->user_header = port_cfgs[i].user_header;
		port->drop_if_closed = port_cfgs[i].drop_if_closed;
		port->max_rx_qlen = port_cfgs[i].max_rx_qlen;

		skb_queue_head_init(&port->rx_list);
		init_waitqueue_head(&port->rx_wq);
		atomic_set(&port->open_cnt, 0);

		port->misc.minor = MISC_DYNAMIC_MINOR;
		port->misc.name = port->name;
		port->misc.fops = &mtk_ccci_port_fops;
		port->misc.parent = md->dev;

		ret = misc_register(&port->misc);
		if (ret) {
			dev_err(md->dev, "failed to register /dev/%s: %d\n",
				port->name, ret);
			mtk_ccci_char_fini(md);
			return ret;
		}
		port->registered = true;
	}

	return 0;
}

void mtk_ccci_char_fini(struct mtk_ccci *md)
{
	int i;

	for (i = 0; i < MTK_CCCI_NUM_PORTS; i++) {
		struct mtk_ccci_port *port = &md->ports[i];

		if (port->registered) {
			misc_deregister(&port->misc);
			port->registered = false;
		}
		skb_queue_purge(&port->rx_list);
	}
}
