/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * /dev/fp_illumination for the Samsung S6E3FC2X01 (AMS641RW, OnePlus 6T):
 * raises the panel to its highest normal level (DBV 0x3ff) while the
 * compositor presents the optical sensor illumination spot, and restores the
 * requested backlight level on disable, close, blank or timeout.
 *
 * The stock fingerprint HBM sequence is not used: a small spot on a dark
 * screen in HBM makes the sensor's application report a finger that is not
 * live. The highest normal level gave 10 matches of 10 touches.
 */

/* A rejected finger is tried for up to 5.6 s; the compositor turns the light off sooner. */
#define S6E3FC2X01_FP_TIMEOUT_MS	10000
#define S6E3FC2X01_MAX_BRIGHTNESS	1023

struct s6e3fc2x01_fp {
	struct kref refs;
	/* Serialises illumination state and backlight DSI writes. */
	struct mutex lock;
	struct miscdevice misc;
	struct delayed_work timeout;
	struct samsung_s6e3fc2x01 *ctx;
	bool opened;
	bool panel_on;
	bool active;
	bool registered;
};

static int s6e3fc2x01_fp_off_locked(struct s6e3fc2x01_fp *fp)
{
	struct samsung_s6e3fc2x01 *ctx = fp->ctx;
	struct mipi_dsi_multi_context dsi_ctx;
	u16 brightness;
	u8 bl_cmd[3];

	cancel_delayed_work(&fp->timeout);
	if (!ctx || !fp->panel_on) {
		fp->active = false;
		return 0;
	}
	if (!fp->active)
		return 0;

	brightness = min_t(u32, backlight_get_brightness(ctx->panel.backlight),
			   S6E3FC2X01_MAX_BRIGHTNESS);
	bl_cmd[0] = MIPI_DCS_SET_DISPLAY_BRIGHTNESS;
	bl_cmd[1] = brightness >> 8;
	bl_cmd[2] = brightness & 0xff;

	dsi_ctx = (struct mipi_dsi_multi_context) { .dsi = ctx->dsi };
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, bl_cmd, sizeof(bl_cmd));
	if (dsi_ctx.accum_err) {
		/* Retain active state and retry if restoration is unconfirmed. */
		mod_delayed_work(system_dfl_wq, &fp->timeout,
				 msecs_to_jiffies(1000));
		return dsi_ctx.accum_err;
	}
	fp->active = false;

	return 0;
}

static int s6e3fc2x01_fp_on_locked(struct s6e3fc2x01_fp *fp)
{
	struct samsung_s6e3fc2x01 *ctx = fp->ctx;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (!fp->panel_on || !backlight_get_brightness(ctx->panel.backlight))
		return -EHOSTDOWN;
	if (fp->active)
		return 0; /* Repeated enable cannot extend the deadline. */

	fp->active = true;
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				     S6E3FC2X01_MAX_BRIGHTNESS >> 8,
				     S6E3FC2X01_MAX_BRIGHTNESS & 0xff);
	mipi_dsi_msleep(&dsi_ctx, 14);
	if (dsi_ctx.accum_err) {
		s6e3fc2x01_fp_off_locked(fp);
		return dsi_ctx.accum_err;
	}

	mod_delayed_work(system_dfl_wq, &fp->timeout,
			 msecs_to_jiffies(S6E3FC2X01_FP_TIMEOUT_MS));
	return 0;
}

static void s6e3fc2x01_fp_timeout(struct work_struct *work)
{
	struct s6e3fc2x01_fp *fp = container_of(to_delayed_work(work),
						struct s6e3fc2x01_fp, timeout);

	mutex_lock(&fp->lock);
	if (s6e3fc2x01_fp_off_locked(fp) && fp->ctx)
		dev_err(&fp->ctx->dsi->dev,
			"failed to restore fingerprint illumination\n");
	mutex_unlock(&fp->lock);
}

/* Panel: on once enabled, off before it is disabled. */
static void s6e3fc2x01_fp_panel(struct s6e3fc2x01_fp *fp, bool on)
{
	if (!fp)
		return;
	mutex_lock(&fp->lock);
	if (!on) {
		s6e3fc2x01_fp_off_locked(fp);
		cancel_delayed_work(&fp->timeout);
		fp->active = false;
	}
	fp->panel_on = on;
	mutex_unlock(&fp->lock);
}

static void s6e3fc2x01_fp_free(struct kref *refs)
{
	struct s6e3fc2x01_fp *fp = container_of(refs, struct s6e3fc2x01_fp,
						refs);

	mutex_destroy(&fp->lock);
	kfree(fp);
}

static int s6e3fc2x01_fp_open(struct inode *inode, struct file *file)
{
	struct s6e3fc2x01_fp *fp = container_of(file->private_data,
						struct s6e3fc2x01_fp, misc);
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

static int s6e3fc2x01_fp_release(struct inode *inode, struct file *file)
{
	struct s6e3fc2x01_fp *fp = file->private_data;

	mutex_lock(&fp->lock);
	s6e3fc2x01_fp_off_locked(fp);
	fp->opened = false;
	mutex_unlock(&fp->lock);
	kref_put(&fp->refs, s6e3fc2x01_fp_free);

	return 0;
}

static long s6e3fc2x01_fp_ioctl(struct file *file, unsigned int cmd,
				unsigned long arg)
{
	struct s6e3fc2x01_fp *fp = file->private_data;
	struct fp_illumination_info info = {
		.version = 1,
		.panel_width = 1080,
		.panel_height = 2340,
		.max_duration_ms = S6E3FC2X01_FP_TIMEOUT_MS,
		.compatible = "samsung,s6e3fc2x01-ams641rw",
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
			ret = on ? s6e3fc2x01_fp_on_locked(fp) :
				   s6e3fc2x01_fp_off_locked(fp);
		break;
	default:
		ret = -ENOTTY;
	}
out:
	mutex_unlock(&fp->lock);

	return ret;
}

static const struct file_operations s6e3fc2x01_fp_fops = {
	.owner = THIS_MODULE,
	.open = s6e3fc2x01_fp_open,
	.release = s6e3fc2x01_fp_release,
	.unlocked_ioctl = s6e3fc2x01_fp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void s6e3fc2x01_fp_destroy(void *data)
{
	struct s6e3fc2x01_fp *fp = data;

	mutex_lock(&fp->lock);
	s6e3fc2x01_fp_off_locked(fp);
	fp->ctx = NULL;
	mutex_unlock(&fp->lock);
	if (fp->registered)
		misc_deregister(&fp->misc);
	cancel_delayed_work_sync(&fp->timeout);
	kref_put(&fp->refs, s6e3fc2x01_fp_free);
}

static int s6e3fc2x01_fp_init(struct samsung_s6e3fc2x01 *ctx)
{
	struct s6e3fc2x01_fp *fp;
	int ret;

	fp = kzalloc_obj(*fp);
	if (!fp)
		return -ENOMEM;

	kref_init(&fp->refs);
	mutex_init(&fp->lock);
	INIT_DELAYED_WORK(&fp->timeout, s6e3fc2x01_fp_timeout);
	fp->ctx = ctx;
	fp->misc = (struct miscdevice) {
		.minor = MISC_DYNAMIC_MINOR,
		.name = "fp_illumination",
		.fops = &s6e3fc2x01_fp_fops,
		.parent = &ctx->dsi->dev,
		.mode = 0600,
	};

	ret = misc_register(&fp->misc);
	if (ret) {
		kref_put(&fp->refs, s6e3fc2x01_fp_free);
		return ret;
	}
	fp->registered = true;
	ctx->fp = fp;

	return devm_add_action_or_reset(&ctx->dsi->dev, s6e3fc2x01_fp_destroy,
					fp);
}
