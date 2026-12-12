// SPDX-License-Identifier: GPL-2.0-only
/*
 * qsee-app - a root-only command channel to a running TrustedZone
 * application, for the keymaster64 Gatekeeper work on barbet.
 *
 * Userspace picks the application by name and carries one command at a
 * time: write {u32 app id + request bytes}, read the reply. The application
 * id comes from QSEECOM's name lookup.
 *
 *   /dev/qsee_app   write(): u32 app id + request bytes -> QSEECOM
 *                   app_send into the reply buffer; read(): the reply.
 *   ioctl QSEE_APP_GET_ID: resolves a name to its app id.
 *
 * The reply buffer is zeroed before each send; the application writes only
 * what it answers, and the caller knows its own command's reply shape.
 * Nothing here starts, stops or unloads an application: the bootloader
 * loads keymaster64, and the channel only talks to it.
 */
#include <linux/fs.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <uapi/linux/qsee_app.h>

static struct {
	struct qcom_tzmem_pool *pool;
	void *req, *rsp;
	struct mutex lock;
} qsee_app;

static int qsee_app_get_id(struct qsee_app_id __user *arg)
{
	struct qsee_app_id id;
	u32 resolved = 0;
	int ret;

	if (copy_from_user(&id, arg, sizeof(id)))
		return -EFAULT;
	id.name[QSEE_APP_NAME_MAX - 1] = '\0';

	mutex_lock(&qsee_app.lock);
	ret = qcom_scm_qseecom_app_get_id(id.name, &resolved);
	mutex_unlock(&qsee_app.lock);
	if (ret)
		return ret;

	id.id = resolved;
	if (copy_to_user(arg, &id, sizeof(id)))
		return -EFAULT;
	return 0;
}

static ssize_t qsee_app_write(struct file *file, const char __user *ubuf,
			      size_t n, loff_t *pos)
{
	u32 app_id;
	int ret;

	if (n < 4 || n > 4 + QSEE_APP_BUF_SIZE)
		return -EINVAL;
	if (copy_from_user(&app_id, ubuf, 4) ||
	    copy_from_user(qsee_app.req, ubuf + 4, n - 4))
		return -EFAULT;

	mutex_lock(&qsee_app.lock);
	memset(qsee_app.rsp, 0, QSEE_APP_BUF_SIZE);
	ret = qcom_scm_qseecom_app_send(app_id, qsee_app.req, n - 4,
					qsee_app.rsp, QSEE_APP_BUF_SIZE);
	mutex_unlock(&qsee_app.lock);
	return ret ? ret : n;
}

static ssize_t qsee_app_read(struct file *file, char __user *ubuf, size_t n,
			     loff_t *pos)
{
	/*
	 * The channel carries one command at a time: every read returns the
	 * whole reply from its start, whatever the file position is, so a
	 * client simply writes and reads.
	 */
	if (n < QSEE_APP_BUF_SIZE)
		return -EINVAL;
	if (copy_to_user(ubuf, qsee_app.rsp, QSEE_APP_BUF_SIZE))
		return -EFAULT;
	return QSEE_APP_BUF_SIZE;
}

static long qsee_app_ioctl(struct file *file, unsigned int cmd,
			   unsigned long arg)
{
	switch (cmd) {
	case QSEE_APP_GET_ID:
		return qsee_app_get_id((struct qsee_app_id __user *)arg);
	default:
		return -ENOTTY;
	}
}

static const struct file_operations qsee_app_fops = {
	.owner = THIS_MODULE,
	.write = qsee_app_write,
	.read = qsee_app_read,
	.unlocked_ioctl = qsee_app_ioctl,
	.llseek = noop_llseek,
};

static struct miscdevice qsee_app_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "qsee_app",
	.fops = &qsee_app_fops,
	.mode = 0600,
};

static int __init qsee_app_init(void)
{
	struct qcom_tzmem_pool_config cfg = {
		.policy = QCOM_TZMEM_POLICY_STATIC,
		.initial_size = SZ_128K,
	};
	int ret;

	mutex_init(&qsee_app.lock);
	qsee_app.pool = qcom_tzmem_pool_new(&cfg);
	if (IS_ERR(qsee_app.pool))
		return PTR_ERR(qsee_app.pool);
	qsee_app.req = qcom_tzmem_alloc(qsee_app.pool, QSEE_APP_BUF_SIZE,
					GFP_KERNEL);
	qsee_app.rsp = qcom_tzmem_alloc(qsee_app.pool, QSEE_APP_BUF_SIZE,
					GFP_KERNEL);
	if (!qsee_app.req || !qsee_app.rsp) {
		ret = -ENOMEM;
		goto err;
	}

	ret = misc_register(&qsee_app_misc);
	if (ret)
		goto err;

	pr_info("qsee-app: /dev/qsee_app ready\n");
	return 0;
err:
	qcom_tzmem_free(qsee_app.req);
	qcom_tzmem_free(qsee_app.rsp);
	qcom_tzmem_pool_free(qsee_app.pool);
	return ret;
}

static void __exit qsee_app_exit(void)
{
	misc_deregister(&qsee_app_misc);
	qcom_tzmem_free(qsee_app.req);
	qcom_tzmem_free(qsee_app.rsp);
	qcom_tzmem_pool_free(qsee_app.pool);
}

module_init(qsee_app_init);
module_exit(qsee_app_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Raw command channel to a named QSEECOM trusted application");
MODULE_AUTHOR("Bronson Mathews");
