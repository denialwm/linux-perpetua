/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * /dev/fp_illumination for the Nothing Phone (1)'s RM692E5. Like the stock
 * display driver, it raises the whole panel to the factory fingerprint level
 * (qcom,mdss-dsi-bl-hbm-level = 0xffe) while the compositor presents the
 * optical sensor's spot and dims the rest. The requested backlight level comes
 * back on disable, close, blank, or timeout.
 */

#define VISIONOX_RM692E5_FP_TIMEOUT_MS	3000
#define VISIONOX_RM692E5_FP_BRIGHTNESS	0x0ffe

struct visionox_rm692e5_fp {
	struct kref refs;
	/* Serialises illumination state and brightness DSI transfers. */
	struct mutex lock;
	struct miscdevice misc;
	struct delayed_work timeout;
	struct visionox_rm692e5 *ctx;
	bool opened;
	bool panel_on;
	bool active;
	bool registered;
};

static int visionox_rm692e5_fp_off_locked(struct visionox_rm692e5_fp *fp)
{
	struct visionox_rm692e5 *ctx = fp->ctx;
	int ret;

	cancel_delayed_work(&fp->timeout);
	if (!ctx || !fp->panel_on) {
		fp->active = false;
		return 0;
	}
	if (!fp->active)
		return 0;

	ret = visionox_rm692e5_set_brightness(ctx->dsi,
					      backlight_get_brightness(ctx->panel.backlight));
	if (ret < 0) {
		/* Retain active state and retry if restoration is unconfirmed. */
		mod_delayed_work(system_dfl_wq, &fp->timeout,
				 msecs_to_jiffies(1000));
		return ret;
	}
	fp->active = false;

	return 0;
}

static int visionox_rm692e5_fp_on_locked(struct visionox_rm692e5_fp *fp)
{
	struct visionox_rm692e5 *ctx = fp->ctx;
	int ret;

	if (!fp->panel_on || !backlight_get_brightness(ctx->panel.backlight))
		return -EHOSTDOWN;
	if (fp->active)
		return 0; /* Repeated enable cannot extend the deadline. */

	fp->active = true;
	ret = visionox_rm692e5_set_brightness(ctx->dsi,
					      VISIONOX_RM692E5_FP_BRIGHTNESS);
	if (ret < 0) {
		visionox_rm692e5_fp_off_locked(fp);
		return ret;
	}

	mod_delayed_work(system_dfl_wq, &fp->timeout,
			 msecs_to_jiffies(VISIONOX_RM692E5_FP_TIMEOUT_MS));
	return 0;
}

static void visionox_rm692e5_fp_timeout(struct work_struct *work)
{
	struct visionox_rm692e5_fp *fp = container_of(to_delayed_work(work),
						      struct visionox_rm692e5_fp, timeout);

	mutex_lock(&fp->lock);
	if (visionox_rm692e5_fp_off_locked(fp) && fp->ctx)
		dev_err(&fp->ctx->dsi->dev,
			"failed to restore fingerprint illumination\n");
	mutex_unlock(&fp->lock);
}

/* Panel: on once enabled, off before the panel blanks. */
static void visionox_rm692e5_fp_panel(struct visionox_rm692e5_fp *fp, bool on)
{
	mutex_lock(&fp->lock);
	if (!on) {
		visionox_rm692e5_fp_off_locked(fp);
		cancel_delayed_work(&fp->timeout);
		fp->active = false;
	}
	fp->panel_on = on;
	mutex_unlock(&fp->lock);
}

static void visionox_rm692e5_fp_free(struct kref *refs)
{
	struct visionox_rm692e5_fp *fp = container_of(refs, struct visionox_rm692e5_fp,
						      refs);

	mutex_destroy(&fp->lock);
	kfree(fp);
}

static int visionox_rm692e5_fp_open(struct inode *inode, struct file *file)
{
	struct visionox_rm692e5_fp *fp = container_of(file->private_data,
						      struct visionox_rm692e5_fp, misc);
	int ret = 0;

	mutex_lock(&fp->lock);
	if (!fp->ctx) {
		ret = -ENODEV;
	} else if (fp->opened || fp->active) {
		ret = -EBUSY;
	} else {
		fp->opened = true;
		kref_get(&fp->refs);
		file->private_data = fp;
	}
	mutex_unlock(&fp->lock);

	return ret ?: nonseekable_open(inode, file);
}

static int visionox_rm692e5_fp_release(struct inode *inode, struct file *file)
{
	struct visionox_rm692e5_fp *fp = file->private_data;

	mutex_lock(&fp->lock);
	visionox_rm692e5_fp_off_locked(fp);
	fp->opened = false;
	mutex_unlock(&fp->lock);
	kref_put(&fp->refs, visionox_rm692e5_fp_free);

	return 0;
}

static long visionox_rm692e5_fp_ioctl(struct file *file, unsigned int cmd,
				      unsigned long arg)
{
	struct visionox_rm692e5_fp *fp = file->private_data;
	struct fp_illumination_info info = {
		.version = 1,
		.panel_width = 1080,
		.panel_height = 2400,
		.max_duration_ms = VISIONOX_RM692E5_FP_TIMEOUT_MS,
		.compatible = "nothing,rm692e5-spacewar",
	};
	u32 on;
	int ret = 0;

	mutex_lock(&fp->lock);
	if (!fp->ctx) {
		ret = -ENODEV;
		goto out;
	}

	switch (cmd) {
	case FP_ILLUMINATION_GET_INFO:
		info.enabled = fp->active;
		info.panel_on = fp->panel_on;
		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			ret = -EFAULT;
		break;
	case FP_ILLUMINATION_SET:
		if (copy_from_user(&on, (void __user *)arg, sizeof(on)))
			ret = -EFAULT;
		else if (on > 1)
			ret = -EINVAL;
		else
			ret = on ? visionox_rm692e5_fp_on_locked(fp) :
				   visionox_rm692e5_fp_off_locked(fp);
		break;
	default:
		ret = -ENOTTY;
	}
out:
	mutex_unlock(&fp->lock);

	return ret;
}

static const struct file_operations visionox_rm692e5_fp_fops = {
	.owner = THIS_MODULE,
	.open = visionox_rm692e5_fp_open,
	.release = visionox_rm692e5_fp_release,
	.unlocked_ioctl = visionox_rm692e5_fp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void visionox_rm692e5_fp_destroy(void *data)
{
	struct visionox_rm692e5_fp *fp = data;

	mutex_lock(&fp->lock);
	visionox_rm692e5_fp_off_locked(fp);
	fp->ctx = NULL;
	mutex_unlock(&fp->lock);
	if (fp->registered)
		misc_deregister(&fp->misc);
	cancel_delayed_work_sync(&fp->timeout);
	kref_put(&fp->refs, visionox_rm692e5_fp_free);
}

static int visionox_rm692e5_fp_init(struct visionox_rm692e5 *ctx)
{
	struct visionox_rm692e5_fp *fp;
	int ret;

	fp = kzalloc_obj(*fp);
	if (!fp)
		return -ENOMEM;

	kref_init(&fp->refs);
	mutex_init(&fp->lock);
	INIT_DELAYED_WORK(&fp->timeout, visionox_rm692e5_fp_timeout);
	fp->ctx = ctx;
	fp->misc = (struct miscdevice) {
		.minor = MISC_DYNAMIC_MINOR,
		.name = "fp_illumination",
		.fops = &visionox_rm692e5_fp_fops,
		.parent = &ctx->dsi->dev,
		.mode = 0600,
	};

	ret = misc_register(&fp->misc);
	if (ret) {
		kref_put(&fp->refs, visionox_rm692e5_fp_free);
		return ret;
	}
	fp->registered = true;
	ctx->fp = fp;

	return devm_add_action_or_reset(&ctx->dsi->dev, visionox_rm692e5_fp_destroy,
					fp);
}
