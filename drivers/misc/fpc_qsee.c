// SPDX-License-Identifier: GPL-2.0-only
/*
 * fpc_qsee - load and talk to the FPC fingerprint trusted application.
 *
 * The sensor is driven entirely by the signed TEE app
 * (fpctzappfingerprint on this phone): TrustZone owns its SPI bus, and
 * Linux only toggles the reset line and watches the IRQ. This driver
 * loads the app's images from the phone's own firmware directory, starts
 * it, and exposes one command at a time through debugfs, so the frame
 * capture, enrollment and matching protocol can be driven from
 * userspace.
 *
 * The image layout, the 64-byte transfer request (shared_size,
 * shared_phys) and the shared-buffer command format follow the
 * Surface Duo mainline work (brysonwf/linuxduobench), the same FPC TEE
 * architecture on a mainline kernel.
 */
#include <linux/debugfs.h>
#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>

#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>

static char *app = "fpctzappfingerprint";
module_param(app, charp, 0444);
MODULE_PARM_DESC(app, "trusted application to load and start");

static char *fwdir = "qcom/sm7250/google/barbet";
module_param(fwdir, charp, 0444);
MODULE_PARM_DESC(fwdir, "firmware directory of the phone's own QSEE images");

static bool fpc_info;
module_param(fpc_info, bool, 0444);
MODULE_PARM_DESC(fpc_info, "after starting the app, ask it for its build info");

static struct platform_device *pdev;
static u32 started_app;
static bool started_by_us;

/* <name>.mdt + .b00..bNN -> one buffer; returns its size, *mdt_len the .mdt part */
static ssize_t read_image(const char *name, void **out, size_t *mdt_len)
{
	const struct firmware *mdt, *seg;
	char path[128];
	unsigned int i, phnum;
	size_t total;
	u8 *buf;
	int ret;

	snprintf(path, sizeof(path), "%s/%s.mdt", fwdir, name);
	ret = request_firmware(&mdt, path, &pdev->dev);
	if (ret) {
		pr_err("fpc_qsee: no %s (%d)\n", path, ret);
		return ret;
	}
	if (mdt->size < EI_NIDENT || memcmp(mdt->data, ELFMAG, SELFMAG)) {
		pr_err("fpc_qsee: %s is not an ELF\n", path);
		release_firmware(mdt);
		return -EINVAL;
	}
	phnum = mdt->data[EI_CLASS] == ELFCLASS64 ?
		((const struct elf64_hdr *)mdt->data)->e_phnum :
		((const struct elf32_hdr *)mdt->data)->e_phnum;
	total = mdt->size;
	for (i = 0; i < phnum; i++) {
		snprintf(path, sizeof(path), "%s/%s.b%02u", fwdir, name, i);
		if (!request_firmware(&seg, path, &pdev->dev)) {
			total += seg->size;
			release_firmware(seg);
		}
	}
	buf = vmalloc(total);
	if (!buf) {
		release_firmware(mdt);
		return -ENOMEM;
	}
	memcpy(buf, mdt->data, mdt->size);
	*mdt_len = mdt->size;
	total = mdt->size;
	release_firmware(mdt);
	for (i = 0; i < phnum; i++) {
		snprintf(path, sizeof(path), "%s/%s.b%02u", fwdir, name, i);
		if (request_firmware(&seg, path, &pdev->dev))
			continue;	/* a segment without file data has no .bNN */
		memcpy(buf + total, seg->data, seg->size);
		total += seg->size;
		release_firmware(seg);
	}
	pr_info("fpc_qsee: %s: %u segments, mdt %zu + image %zu bytes\n",
		name, phnum, *mdt_len, total);
	*out = buf;
	return total;
}

/* A whole image (.mbn) is passed as is, with an .mdt length of zero. */
static ssize_t read_whole(const char *name, void **out)
{
	const struct firmware *fw;
	char path[128];
	void *buf;
	int ret;

	snprintf(path, sizeof(path), "%s/%s.mbn", fwdir, name);
	ret = request_firmware(&fw, path, &pdev->dev);
	if (ret) {
		pr_debug("fpc_qsee: no %s (%d)\n", path, ret);
		return ret;
	}
	buf = vmalloc(fw->size);
	if (!buf) {
		release_firmware(fw);
		return -ENOMEM;
	}
	memcpy(buf, fw->data, fw->size);
	pr_info("fpc_qsee: %s: whole image %zu bytes\n", path, fw->size);
	ret = fw->size;
	release_firmware(fw);
	*out = buf;
	return ret;
}

/*
 * The simplest command the FPC HAL sends (fpc_tee_get_build_info): the
 * shared buffer holds u32 group 0x0c, u32 cmd 0x01, i32 status (out),
 * u32 0, u32 size 1024, char info[1024] (out); the 64-byte request
 * carries u32 shared_size (page-rounded) and u32 shared_phys, patched in
 * by the QSEECOM client.
 */
static void fpc_build_info(u32 app_id)
{
	struct qcom_tzmem_pool_config cfg = {
		.policy = QCOM_TZMEM_POLICY_STATIC,
		.initial_size = 4 * PAGE_SIZE,
	};
	struct qcom_tzmem_pool *pool;
	u32 *req, *rsp, *sh;
	phys_addr_t sp;
	int ret;

	pool = devm_qcom_tzmem_pool_new(&pdev->dev, &cfg);
	if (IS_ERR(pool)) {
		pr_err("fpc_qsee: tzmem pool: %ld\n", PTR_ERR(pool));
		return;
	}
	req = qcom_tzmem_alloc(pool, 64, GFP_KERNEL);
	rsp = qcom_tzmem_alloc(pool, 64, GFP_KERNEL);
	sh = qcom_tzmem_alloc(pool, PAGE_SIZE, GFP_KERNEL);
	if (!req || !rsp || !sh)
		goto out;
	memset(req, 0, 64);
	memset(rsp, 0, 64);
	memset(sh, 0, PAGE_SIZE);
	sh[0] = 0x0c;
	sh[1] = 0x01;
	sh[4] = 1024;
	sp = qcom_tzmem_to_phys(sh);
	if (sp > U32_MAX) {
		pr_err("fpc_qsee: shared buffer above 4 GiB, not sending\n");
		goto out;
	}
	req[0] = PAGE_SIZE;
	req[1] = (u32)sp;
	ret = qcom_scm_qseecom_app_send(app_id, req, 64, rsp, 64);
	pr_info("fpc_qsee: build info: send %d, transfer status %d, TA status %d\n",
		ret, (s32)rsp[0], (s32)sh[2]);
	if (!ret && !rsp[0] && !sh[2])
		pr_info("fpc_qsee: build info: \"%.*s\"\n", 200, (char *)&sh[5]);
out:
	qcom_tzmem_free(sh);
	qcom_tzmem_free(rsp);
	qcom_tzmem_free(req);
}

/*
 * debugfs, root only: /sys/kernel/debug/fpc_qsee/cmd
 *   write: the shared-buffer command (<= one page; the rest zeroed), sent
 *          with the 64-byte transfer request
 *   read:  the 64-byte transfer response followed by the whole page
 * /sys/kernel/debug/fpc_qsee/raw: u32 app_id + request, for any loaded app.
 */
static struct qcom_tzmem_pool *dbg_pool;
static u32 *dbg_req, *dbg_rsp, *dbg_sh;
static int dbg_ret;
static DEFINE_MUTEX(dbg_lock);
static struct dentry *dbg_dir;
static u32 *raw_req, *raw_rsp;

static ssize_t cmd_write(struct file *f, const char __user *ubuf, size_t n, loff_t *pos)
{
	phys_addr_t sp;

	if (!started_app || n > PAGE_SIZE)
		return -EINVAL;
	mutex_lock(&dbg_lock);
	memset(dbg_req, 0, 64);
	memset(dbg_rsp, 0, 64);
	memset(dbg_sh, 0, PAGE_SIZE);
	if (copy_from_user(dbg_sh, ubuf, n)) {
		mutex_unlock(&dbg_lock);
		return -EFAULT;
	}
	sp = qcom_tzmem_to_phys(dbg_sh);
	dbg_req[0] = PAGE_SIZE;
	dbg_req[1] = (u32)sp;
	dbg_ret = qcom_scm_qseecom_app_send(started_app, dbg_req, 64, dbg_rsp, 64);
	pr_info("fpc_qsee: cmd %08x/%08x (%zu bytes): send %d, transfer status %d\n",
		dbg_sh[0], dbg_sh[1], n, dbg_ret, (s32)dbg_rsp[0]);
	mutex_unlock(&dbg_lock);
	return dbg_ret ? dbg_ret : n;
}

static ssize_t cmd_read(struct file *f, char __user *ubuf, size_t n, loff_t *pos)
{
	ssize_t r;

	mutex_lock(&dbg_lock);
	if (*pos < 64) {
		r = simple_read_from_buffer(ubuf, n, pos, dbg_rsp, 64);
	} else {
		loff_t p = *pos - 64;

		r = simple_read_from_buffer(ubuf, n, &p, dbg_sh, PAGE_SIZE);
		if (r > 0)
			*pos += r;
	}
	mutex_unlock(&dbg_lock);
	return r;
}

static const struct file_operations cmd_fops = {
	.owner = THIS_MODULE, .write = cmd_write, .read = cmd_read, .llseek = default_llseek,
};

static ssize_t raw_write(struct file *f, const char __user *ubuf, size_t n, loff_t *pos)
{
	u32 app_id;
	int ret;

	if (n < 8 || n > 4 + 1024)
		return -EINVAL;
	if (copy_from_user(&app_id, ubuf, 4))
		return -EFAULT;
	mutex_lock(&dbg_lock);
	memset(raw_req, 0, 1024);
	memset(raw_rsp, 0, 1024);
	if (copy_from_user(raw_req, ubuf + 4, n - 4)) {
		mutex_unlock(&dbg_lock);
		return -EFAULT;
	}
	ret = qcom_scm_qseecom_app_send(app_id, raw_req, n - 4, raw_rsp, 960);
	pr_info("fpc_qsee: raw app %u cmd %08x: send %d, rsp %08x\n",
		app_id, raw_req[0], ret, raw_rsp[0]);
	mutex_unlock(&dbg_lock);
	return ret ? ret : n;
}

static ssize_t raw_read(struct file *f, char __user *ubuf, size_t n, loff_t *pos)
{
	ssize_t r;

	mutex_lock(&dbg_lock);
	r = simple_read_from_buffer(ubuf, n, pos, raw_rsp, 1024);
	mutex_unlock(&dbg_lock);
	return r;
}

static const struct file_operations raw_fops = {
	.owner = THIS_MODULE, .write = raw_write, .read = raw_read, .llseek = default_llseek,
};

static void debugfs_setup(void)
{
	struct qcom_tzmem_pool_config cfg = {
		.policy = QCOM_TZMEM_POLICY_STATIC,
		.initial_size = 8 * PAGE_SIZE,
	};
	phys_addr_t sp;

	dbg_pool = devm_qcom_tzmem_pool_new(&pdev->dev, &cfg);
	if (IS_ERR(dbg_pool))
		return;
	dbg_req = qcom_tzmem_alloc(dbg_pool, 64, GFP_KERNEL);
	dbg_rsp = qcom_tzmem_alloc(dbg_pool, 64, GFP_KERNEL);
	dbg_sh = qcom_tzmem_alloc(dbg_pool, PAGE_SIZE, GFP_KERNEL);
	if (!dbg_req || !dbg_rsp || !dbg_sh)
		return;
	sp = qcom_tzmem_to_phys(dbg_sh);
	if (sp > U32_MAX)
		return;
	dbg_dir = debugfs_create_dir("fpc_qsee", NULL);
	debugfs_create_file("cmd", 0600, dbg_dir, NULL, &cmd_fops);
	raw_req = qcom_tzmem_alloc(dbg_pool, 1024, GFP_KERNEL);
	raw_rsp = qcom_tzmem_alloc(dbg_pool, 1024, GFP_KERNEL);
	if (raw_req && raw_rsp)
		debugfs_create_file("raw", 0600, dbg_dir, NULL, &raw_fops);
	pr_info("fpc_qsee: /sys/kernel/debug/fpc_qsee/cmd talks to app id %u\n",
		started_app);
}

static int __init fpc_qsee_init(void)
{
	void *image = NULL;
	size_t mdt_len = 0;
	ssize_t size;
	u32 id;
	int ret;

	pdev = platform_device_register_simple("fpc_qsee", -1, NULL, 0);
	if (IS_ERR(pdev))
		return PTR_ERR(pdev);

	/* The app may already be up (the boot chain starts some TAs) */
	ret = qcom_scm_qseecom_app_get_id(app, &id);
	if (!ret) {
		pr_info("fpc_qsee: %s already loaded, app id %u\n", app, id);
		started_app = id;
		goto started;
	}

	/*
	 * Prefer the whole image: the split .mdt files on this phone carry
	 * the ELF header and hash segments as well, and QSEE rejected the
	 * assembled split form while accepting the .mbn as is.
	 */
	size = read_whole(app, &image);
	if (size == -ENOENT) {
		size = read_image(app, &image, &mdt_len);
	} else {
		mdt_len = 0;
	}
	if (size < 0) {
		ret = size;
		goto err;
	}
	ret = qcom_scm_qseecom_app_start(image, mdt_len, size - mdt_len, &id);
	if (ret) {
		pr_err("fpc_qsee: starting %s failed: %d\n", app, ret);
		goto err;
	}
	started_app = id;
	started_by_us = true;
	pr_info("fpc_qsee: %s started, app id %u\n", app, id);

started:
	vfree(image);
	debugfs_setup();
	if (fpc_info)
		fpc_build_info(started_app);
	return 0;

err:
	vfree(image);
	platform_device_unregister(pdev);
	return ret;
}

static void __exit fpc_qsee_exit(void)
{
	if (started_by_us && started_app)
		qcom_scm_qseecom_app_shutdown(started_app);
	debugfs_remove_recursive(dbg_dir);
	/* The devres pool must be empty before the device is unregistered. */
	if (dbg_sh)
		qcom_tzmem_free(dbg_sh);
	if (dbg_rsp)
		qcom_tzmem_free(dbg_rsp);
	if (dbg_req)
		qcom_tzmem_free(dbg_req);
	if (raw_rsp)
		qcom_tzmem_free(raw_rsp);
	if (raw_req)
		qcom_tzmem_free(raw_req);
	platform_device_unregister(pdev);
}

module_init(fpc_qsee_init);
module_exit(fpc_qsee_exit);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("FPC fingerprint TEE application loader and client");
MODULE_AUTHOR("Bronson");
