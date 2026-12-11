// SPDX-License-Identifier: GPL-2.0-only
/*
 * qsee-rpmb - serve the QSEE RPMB listener (0x2000) for the keymaster64
 * trusted application's secure storage on barbet.
 *
 * TrustZone hands framed RPMB requests over in a shared buffer; a userspace
 * proxy routes the frames to the UFS RPMB well-known LUN
 * (/dev/bsg/0:0:0:49476) through SG_IO and writes the answer back into the
 * same buffer.
 *
 *   /dev/qsee_rpmb   read(): the pending request buffer; write(): the
 *                    answered buffer (the proxy edits it in place).
 *
 * Request shape (from the captured traffic): a 24-byte header
 *   {u32 cmd, u32 blocks, u32 frame_bytes, u32 frame_offset, u32 flags,
 *    u32 blocks2}
 * followed at +frame_offset by the RPMB frames. cmd 0x102 = read,
 * 0x103 = write; the header arrives alone first (a "prepare" round) and
 * again with the frames. The proxy's answer is header-shaped too: result at
 * +4, transferred byte count at +8, response frame offset (20) at +0xc, and
 * the response frames at +0x14 - written exactly once.
 */
#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define RPMB_LISTENER_ID	0x2000
#define RPMB_BUF_SIZE		0xa000
#define RPMB_TIMEOUT_MS		10000

static struct {
	struct qcom_tzmem_pool *pool;
	void *buf;		/* TZ-reachable: the request and the answer */
	struct mutex lock;
	bool pending, taken, open, removing;
	int status;
	wait_queue_head_t wq, ans_wq;
	struct completion done;
	atomic_t open_count;
} rpmb;

static int rpmb_lst_handler(u32 id, void *priv)
{
	unsigned long left;

	if (rpmb.removing || !READ_ONCE(rpmb.open))
		return -EIO;

	mutex_lock(&rpmb.lock);
	reinit_completion(&rpmb.done);
	rpmb.status = -1;
	rpmb.pending = true;
	rpmb.taken = false;
	mutex_unlock(&rpmb.lock);
	wake_up(&rpmb.wq);

	left = wait_for_completion_timeout(&rpmb.done,
			msecs_to_jiffies(RPMB_TIMEOUT_MS));
	mutex_lock(&rpmb.lock);
	rpmb.pending = false;
	mutex_unlock(&rpmb.lock);
	if (!left) {
		pr_warn("qsee-rpmb: no proxy answer in %d ms\n", RPMB_TIMEOUT_MS);
		return -ETIMEDOUT;
	}
	return rpmb.status;
}

static int rpmb_open(struct inode *inode, struct file *file)
{
	mutex_lock(&rpmb.lock);
	if (rpmb.open) {
		mutex_unlock(&rpmb.lock);
		return -EBUSY;
	}
	rpmb.open = true;
	mutex_unlock(&rpmb.lock);
	file->private_data = &rpmb;
	atomic_inc(&rpmb.open_count);
	return 0;
}

static int rpmb_release(struct inode *inode, struct file *file)
{
	WRITE_ONCE(rpmb.open, false);
	complete_all(&rpmb.done);
	if (atomic_dec_and_test(&rpmb.open_count))
		wake_up_all(&rpmb.ans_wq);
	return 0;
}

static ssize_t rpmb_read(struct file *file, char __user *ubuf, size_t n,
			 loff_t *pos)
{
	if (wait_event_interruptible(rpmb.wq,
				     (rpmb.pending && !rpmb.taken) ||
				     rpmb.removing))
		return -ERESTARTSYS;
	if (rpmb.removing)
		return -ENODEV;
	if (n < RPMB_BUF_SIZE)
		return -EINVAL;

	mutex_lock(&rpmb.lock);
	if (!rpmb.pending || rpmb.taken ||
	    copy_to_user(ubuf, rpmb.buf, RPMB_BUF_SIZE)) {
		mutex_unlock(&rpmb.lock);
		return -EFAULT;
	}
	rpmb.taken = true;
	mutex_unlock(&rpmb.lock);
	return RPMB_BUF_SIZE;
}

static ssize_t rpmb_write(struct file *file, const char __user *ubuf, size_t n,
			  loff_t *pos)
{
	if (n < RPMB_BUF_SIZE)
		return -EINVAL;

	mutex_lock(&rpmb.lock);
	if (!rpmb.pending || !rpmb.taken ||
	    copy_from_user(rpmb.buf, ubuf, RPMB_BUF_SIZE)) {
		mutex_unlock(&rpmb.lock);
		return -EINVAL;
	}
	rpmb.pending = false;
	rpmb.status = 0;	/* the in-band result carries the outcome */
	mutex_unlock(&rpmb.lock);
	complete(&rpmb.done);
	return n;
}

static __poll_t rpmb_poll(struct file *file, poll_table *wait)
{
	poll_wait(file, &rpmb.wq, wait);
	if (rpmb.pending && !rpmb.taken)
		return EPOLLIN | EPOLLRDNORM;
	return 0;
}

static const struct file_operations rpmb_fops = {
	.owner = THIS_MODULE,
	.open = rpmb_open,
	.release = rpmb_release,
	.read = rpmb_read,
	.write = rpmb_write,
	.poll = rpmb_poll,
	.llseek = noop_llseek,
};

static struct miscdevice rpmb_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "qsee_rpmb",
	.fops = &rpmb_fops,
	.mode = 0600,
};

static int __init qsee_rpmb_init(void)
{
	struct qcom_tzmem_pool_config cfg = {
		.policy = QCOM_TZMEM_POLICY_STATIC,
		.initial_size = 256 * 1024,
		.max_size = 256 * 1024,
	};
	int ret;

	init_waitqueue_head(&rpmb.wq);
	init_waitqueue_head(&rpmb.ans_wq);
	init_completion(&rpmb.done);
	mutex_init(&rpmb.lock);
	atomic_set(&rpmb.open_count, 0);

	rpmb.pool = qcom_tzmem_pool_new(&cfg);
	if (IS_ERR(rpmb.pool))
		return PTR_ERR(rpmb.pool);
	rpmb.buf = qcom_tzmem_alloc(rpmb.pool, RPMB_BUF_SIZE, GFP_KERNEL);
	if (!rpmb.buf) {
		qcom_tzmem_pool_free(rpmb.pool);
		return -ENOMEM;
	}
	pr_info("qsee-rpmb: buffer at %pap\n", &(phys_addr_t){qcom_tzmem_to_phys(rpmb.buf)});

	ret = misc_register(&rpmb_misc);
	if (ret)
		goto err_buf;

	/* Clear an entry a previous load may have left in TZ: its unregister
	 * is refused while the TA is still running, and a stale id makes the
	 * registration below fail with -EINVAL. */
	qcom_scm_qseecom_listener_unregister(RPMB_LISTENER_ID);

	ret = qcom_scm_qseecom_listener_register(RPMB_LISTENER_ID,
			qcom_tzmem_to_phys(rpmb.buf), RPMB_BUF_SIZE,
			rpmb_lst_handler, &rpmb);
	if (ret) {
		pr_err("qsee-rpmb: listener register: %d\n", ret);
		goto err_misc;
	}

	pr_info("qsee-rpmb: listener %#x ready, buffer %d bytes\n",
		RPMB_LISTENER_ID, RPMB_BUF_SIZE);
	return 0;

err_misc:
	misc_deregister(&rpmb_misc);
err_buf:
	qcom_tzmem_free(rpmb.buf);
	qcom_tzmem_pool_free(rpmb.pool);
	return ret;
}

static void __exit qsee_rpmb_exit(void)
{
	mutex_lock(&rpmb.lock);
	rpmb.removing = true;
	mutex_unlock(&rpmb.lock);
	wake_up(&rpmb.wq);
	wait_event(rpmb.ans_wq, !atomic_read(&rpmb.open_count));
	qcom_scm_qseecom_listener_unregister(RPMB_LISTENER_ID);
	misc_deregister(&rpmb_misc);
	qcom_tzmem_free(rpmb.buf);
	qcom_tzmem_pool_free(rpmb.pool);
	pr_info("qsee-rpmb: unloaded\n");
}

module_init(qsee_rpmb_init);
module_exit(qsee_rpmb_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("QSEE RPMB listener proxy (0x2000) to /dev/qsee_rpmb");
MODULE_AUTHOR("Bronson Mathews");
