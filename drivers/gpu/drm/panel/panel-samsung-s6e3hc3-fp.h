/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * /dev/fp_illumination for the Samsung S6E3HC3: drives the panel's factory
 * global HBM sequence (WRCTRLD 0xe0, DBV 0x0eff, emission duty 0x65=0x00ac
 * and 0xf7 0x0f latch) while the compositor presents the optical sensor
 * illumination spot, and restores normal mode (WRCTRLD 0x28), the requested
 * backlight level and normal emission duty (0x65=0x015e) on disable, close,
 * blank, or timeout.
 *
 * Lock ordering: fp->lock is always outer to ctx->lock.
 */

#define S6E3HC3_FP_TIMEOUT_MS	30000
#define S6E3HC3_FP_RETRY_MS	1000

struct s6e3hc3_fp {
	struct kref refs;
	/* Serialises open, release, ioctl and remove; ordered outside ctx->lock. */
	struct mutex lock;
	struct miscdevice misc;
	struct s6e3hc3 *ctx;
	bool opened;
	bool registered;
};

static bool s6e3hc3_is_lit(const struct s6e3hc3 *ctx)
{
	return ctx->panel_on && ctx->panel.backlight &&
	       !backlight_is_blank(ctx->panel.backlight) &&
	       backlight_get_brightness(ctx->panel.backlight);
}

static int s6e3hc3_fp_off_locked(struct s6e3hc3 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx;
	unsigned long mode_flags;
	unsigned int frame_ms = ctx->rate_hz == 90 ? 11 :
				ctx->rate_hz == 60 ? 10 : 8;
	u16 brightness;
	u8 bl_cmd[3];

	lockdep_assert_held(&ctx->lock);

	cancel_delayed_work(&ctx->fp_timeout);
	if (!ctx->panel_on) {
		ctx->fp_active = false;
		return 0;
	}
	if (!ctx->fp_active)
		return 0;

	brightness = ctx->panel.backlight ?
		     min_t(u32, backlight_get_brightness(ctx->panel.backlight),
			   S6E3HC3_BRIGHTNESS_MAX) : 0;
	bl_cmd[0] = MIPI_DCS_SET_DISPLAY_BRIGHTNESS;
	bl_cmd[1] = brightness >> 8;
	bl_cmd[2] = brightness & 0xff;

	mode_flags = ctx->dsi->mode_flags;
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	/*
	 * Stock timing@wqhd_sdc_{60,90,120} qcom,mdss-dsi-hbm-off-command:
	 * restore WRCTRLD (0xe0 if sunlight HBM brightness > 2047, else 0x28)
	 * and requested backlight, restore normal emission duty via 0xbd/0x65
	 * (0x015e), and latch.
	 */
	dsi_ctx = (struct mipi_dsi_multi_context) { .dsi = ctx->dsi };
	if (brightness > S6E3HC3_BRIGHTNESS_NORMAL_MAX)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx,
					     MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     0xe0);
	else
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx,
					     MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     0x28);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, bl_cmd, sizeof(bl_cmd));
	mipi_dsi_msleep(&dsi_ctx, frame_ms);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x01, 0xbd);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbd, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x02, 0xb9, 0x65);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x01, 0x5e, 0x01, 0x5e,
				     0x01, 0x5e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	ctx->dsi->mode_flags = mode_flags;

	if (dsi_ctx.accum_err) {
		/* Retain active state and retry if restoration is unconfirmed. */
		mod_delayed_work(system_dfl_wq, &ctx->fp_timeout,
				 msecs_to_jiffies(S6E3HC3_FP_RETRY_MS));
		return dsi_ctx.accum_err;
	}

	ctx->fp_active = false;
	ctx->hbm_active = brightness > S6E3HC3_BRIGHTNESS_NORMAL_MAX;
	s6e3hc3_follow_rate_locked(ctx);
	s6e3hc3_apply_adfr_locked(ctx);
	return 0;
}

static int s6e3hc3_fp_on_locked(struct s6e3hc3 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	unsigned long mode_flags;
	unsigned int frame_ms;
	int ret;

	lockdep_assert_held(&ctx->lock);

	if (!s6e3hc3_is_lit(ctx))
		return -EHOSTDOWN;
	if (ctx->fp_active)
		return 0; /* Repeated enable cannot extend the deadline. */

	/* Leave LTPO AOD before driving HBM so 0x53/0x60/0x65 stay coherent. */
	if (ctx->in_aod) {
		ret = s6e3hc3_aod_exit_locked(ctx);
		if (ret)
			return ret;
	}

	frame_ms = ctx->rate_hz == 90 ? 11 : ctx->rate_hz == 60 ? 10 : 8;
	ctx->fp_active = true;
	/* Lock LTPO floor to 120 Hz during optical fingerprint illumination. */
	s6e3hc3_apply_adfr_locked(ctx);

	mode_flags = ctx->dsi->mode_flags;
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	/*
	 * Stock timing@wqhd_sdc_{60,90,120} qcom,mdss-dsi-hbm-on-command:
	 * sync frame, enable HBM (WRCTRLD 0xe0) at peak DBV 0x0eff (3839),
	 * switch emission duty via 0xbd/0x65 (0x00ac), and latch with 0xf7 0x0f.
	 */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_msleep(&dsi_ctx, frame_ms);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     0xe0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				     0x0e, 0xff);
	mipi_dsi_msleep(&dsi_ctx, frame_ms);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x01, 0xbd);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbd, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x02, 0xb9, 0x65);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x00, 0xac, 0x00, 0xac,
				     0x00, 0xac);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	ctx->dsi->mode_flags = mode_flags;

	if (dsi_ctx.accum_err) {
		s6e3hc3_fp_off_locked(ctx);
		return dsi_ctx.accum_err;
	}

	mod_delayed_work(system_dfl_wq, &ctx->fp_timeout,
			 msecs_to_jiffies(S6E3HC3_FP_TIMEOUT_MS));
	return 0;
}

static void s6e3hc3_fp_timeout(struct work_struct *work)
{
	struct s6e3hc3 *ctx = container_of(to_delayed_work(work),
					   struct s6e3hc3, fp_timeout);

	mutex_lock(&ctx->lock);
	if (s6e3hc3_fp_off_locked(ctx))
		dev_err(&ctx->dsi->dev,
			"failed to restore fingerprint illumination\n");
	mutex_unlock(&ctx->lock);
}

static void s6e3hc3_fp_free(struct kref *refs)
{
	struct s6e3hc3_fp *fp = container_of(refs, struct s6e3hc3_fp, refs);

	mutex_destroy(&fp->lock);
	kfree(fp);
}

static int s6e3hc3_fp_open(struct inode *inode, struct file *file)
{
	struct s6e3hc3_fp *fp = container_of(file->private_data,
					     struct s6e3hc3_fp, misc);
	int ret = 0;

	guard(mutex)(&fp->lock);
	if (!fp->ctx)
		return -ENODEV;

	guard(mutex)(&fp->ctx->lock);
	if (fp->opened || fp->ctx->fp_active) {
		ret = -EBUSY;
	} else {
		fp->opened = true;
		kref_get(&fp->refs);
		file->private_data = fp;
	}

	return ret ?: nonseekable_open(inode, file);
}

static int s6e3hc3_fp_release(struct inode *inode, struct file *file)
{
	struct s6e3hc3_fp *fp = file->private_data;

	mutex_lock(&fp->lock);
	if (fp->ctx) {
		guard(mutex)(&fp->ctx->lock);
		s6e3hc3_fp_off_locked(fp->ctx);
	}
	fp->opened = false;
	mutex_unlock(&fp->lock);
	kref_put(&fp->refs, s6e3hc3_fp_free);

	return 0;
}

static long s6e3hc3_fp_ioctl(struct file *file, unsigned int cmd,
			     unsigned long arg)
{
	struct s6e3hc3_fp *fp = file->private_data;
	struct fp_illumination_info info = {
		.version = 1,
		.panel_width = 1440,
		.panel_height = 3216,
		.max_duration_ms = S6E3HC3_FP_TIMEOUT_MS,
		.compatible = "samsung,s6e3hc3",
	};
	struct s6e3hc3 *ctx;
	u32 on;
	int ret = 0;

	guard(mutex)(&fp->lock);
	ctx = fp->ctx;
	if (!ctx)
		return -ENODEV;

	guard(mutex)(&ctx->lock);
	switch (cmd) {
	case FP_ILLUMINATION_GET_INFO:
		info.enabled = ctx->fp_active;
		info.panel_on = s6e3hc3_is_lit(ctx);
		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			ret = -EFAULT;
		break;
	case FP_ILLUMINATION_SET:
		if (copy_from_user(&on, (void __user *)arg, sizeof(on)))
			ret = -EFAULT;
		else if (on > 1)
			ret = -EINVAL;
		else
			ret = on ? s6e3hc3_fp_on_locked(ctx) :
				   s6e3hc3_fp_off_locked(ctx);
		break;
	default:
		ret = -ENOTTY;
	}

	return ret;
}

static const struct file_operations s6e3hc3_fp_fops = {
	.owner = THIS_MODULE,
	.open = s6e3hc3_fp_open,
	.release = s6e3hc3_fp_release,
	.unlocked_ioctl = s6e3hc3_fp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void s6e3hc3_fp_destroy(void *data)
{
	struct s6e3hc3_fp *fp = data;
	struct s6e3hc3 *ctx;

	mutex_lock(&fp->lock);
	ctx = fp->ctx;
	if (ctx) {
		guard(mutex)(&ctx->lock);
		s6e3hc3_fp_off_locked(ctx);
		ctx->fp = NULL;
		fp->ctx = NULL;
	}
	mutex_unlock(&fp->lock);
	if (fp->registered)
		misc_deregister(&fp->misc);
	if (ctx)
		cancel_delayed_work_sync(&ctx->fp_timeout);
	kref_put(&fp->refs, s6e3hc3_fp_free);
}

static int s6e3hc3_fp_init(struct s6e3hc3 *ctx)
{
	struct s6e3hc3_fp *fp;
	int ret;

	fp = kzalloc_obj(*fp);
	if (!fp)
		return -ENOMEM;

	kref_init(&fp->refs);
	mutex_init(&fp->lock);
	fp->ctx = ctx;
	fp->misc = (struct miscdevice) {
		.minor = MISC_DYNAMIC_MINOR,
		.name = "fp_illumination",
		.fops = &s6e3hc3_fp_fops,
		.parent = &ctx->dsi->dev,
		.mode = 0600,
	};

	ret = misc_register(&fp->misc);
	if (ret) {
		kref_put(&fp->refs, s6e3hc3_fp_free);
		return ret;
	}
	fp->registered = true;
	ctx->fp = fp;

	return devm_add_action_or_reset(&ctx->dsi->dev, s6e3hc3_fp_destroy, fp);
}
