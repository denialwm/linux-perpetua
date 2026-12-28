/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * /dev/fp_illumination for the CSOT NT37705 v1: lights the optical
 * fingerprint sensor's circle, 540,2142 on the panel, with the vendor's
 * local-HBM commands. On is qcom,mdss-dsi-hbm-fod-on-command, with the alpha
 * for the current brightness in register 87 as the vendor's
 * dsi_panel_set_local_hbm_param() puts it there; off is
 * qcom,mdss-dsi-hbm-off-command. Both go out in low-power mode, the vendor's
 * default for a batch that names no state. As there, brightness writes wait
 * while the circle is lit, and off is followed by the latest one. fp->lock
 * also serialises backlight writes, so none lands between a 6F offset and its
 * register.
 */

#include "panel-novatek-nt37705-alpha.h"

#define NT37705_FP_TIMEOUT_MS	30000

struct nt37705_fp {
	struct kref refs;
	struct mutex lock;	/* The circle's state and the panel's level */
	struct miscdevice misc;
	struct delayed_work timeout;
	struct nt37705_panel *ctx;
	bool opened;
	bool panel_on;
	bool active;
	bool registered;
};

static u16 nt37705_fp_level(struct nt37705_fp *fp)
{
	struct backlight_device *bl = fp->ctx->panel.backlight;

	/* Registered after /dev/fp_illumination. */
	return bl ? backlight_get_brightness(bl) : 0;
}

static int nt37705_fp_off_locked(struct nt37705_fp *fp)
{
	struct nt37705_panel *ctx = fp->ctx;
	struct mipi_dsi_multi_context dc;

	cancel_delayed_work(&fp->timeout);
	if (!ctx || !fp->panel_on) {
		fp->active = false;
		return 0;
	}
	if (!fp->active)
		return 0;
	dc = (struct mipi_dsi_multi_context) { .dsi = ctx->dsi };
	mipi_dsi_dcs_write_seq_multi(&dc, 0x87, 0x00);
	if (dc.accum_err) {
		/* Retain ownership and retry if hardware state is unconfirmed. */
		mod_delayed_work(system_wq, &fp->timeout, msecs_to_jiffies(1000));
		return dc.accum_err;
	}
	fp->active = false;
	return ctx->desc->set_brightness(ctx->dsi, nt37705_fp_level(fp));
}

static int nt37705_fp_on_locked(struct nt37705_fp *fp)
{
	struct mipi_dsi_multi_context dc = { .dsi = fp->ctx->dsi };
	u16 level = nt37705_fp_level(fp);
	u16 alpha = nt37705_fp_alpha[min_t(u16, level / 4, ARRAY_SIZE(nt37705_fp_alpha) - 1)];

	if (!fp->panel_on || !level)
		return -EHOSTDOWN;
	if (fp->active)
		return 0; /* Repeated enable cannot extend the independent deadline. */
	fp->active = true;
	mipi_dsi_dcs_write_seq_multi(&dc, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dc, 0x88, 0x01, 0x02, 0x1c, 0x08, 0x5e,
				     0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dc, 0x6f, 0x4c);
	mipi_dsi_dcs_write_seq_multi(&dc, 0xdf, 0x3f, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dc, 0x6f, 0x01);
	mipi_dsi_dcs_write_var_seq_multi(&dc, 0x87, alpha >> 8, alpha & 0xff);
	mipi_dsi_dcs_write_seq_multi(&dc, 0x87, 0x25);
	if (dc.accum_err) {
		nt37705_fp_off_locked(fp);
		return dc.accum_err;
	}
	mod_delayed_work(system_wq, &fp->timeout, msecs_to_jiffies(NT37705_FP_TIMEOUT_MS));
	return 0;
}

static void nt37705_fp_timeout(struct work_struct *work)
{
	struct nt37705_fp *fp = container_of(to_delayed_work(work), struct nt37705_fp, timeout);

	mutex_lock(&fp->lock);
	if (nt37705_fp_off_locked(fp) && fp->ctx)
		dev_err(&fp->ctx->dsi->dev, "Failed to restore fingerprint illumination\n");
	mutex_unlock(&fp->lock);
}

/* Panel power: on after the init sequence, off before the panel is shut. */
static void nt37705_fp_panel(struct nt37705_fp *fp, bool on)
{
	if (!fp)
		return;

	mutex_lock(&fp->lock);
	if (!on) {
		nt37705_fp_off_locked(fp);
		/* The power cycle clears what a failed off left lit. */
		cancel_delayed_work(&fp->timeout);
		fp->active = false;
	}
	fp->panel_on = on;
	mutex_unlock(&fp->lock);
}

static void nt37705_fp_free(struct kref *refs)
{
	struct nt37705_fp *fp = container_of(refs, struct nt37705_fp, refs);

	mutex_destroy(&fp->lock);
	kfree(fp);
}

static int nt37705_fp_open(struct inode *inode, struct file *file)
{
	struct nt37705_fp *fp = container_of(file->private_data, struct nt37705_fp, misc);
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

static int nt37705_fp_release(struct inode *inode, struct file *file)
{
	struct nt37705_fp *fp = file->private_data;

	mutex_lock(&fp->lock);
	nt37705_fp_off_locked(fp);
	fp->opened = false;
	mutex_unlock(&fp->lock);
	kref_put(&fp->refs, nt37705_fp_free);
	return 0;
}

static long nt37705_fp_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct nt37705_fp *fp = file->private_data;
	struct fp_illumination_info info = {
		.version = 1,
		.max_duration_ms = NT37705_FP_TIMEOUT_MS,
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
		info.panel_width = fp->ctx->desc->modes[0].mode.hdisplay;
		info.panel_height = fp->ctx->desc->modes[0].mode.vdisplay;
		info.enabled = fp->active;
		info.panel_on = fp->panel_on;
		strscpy(info.compatible, fp->ctx->desc->fp_compatible, sizeof(info.compatible));
		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			ret = -EFAULT;
		break;
	case FP_ILLUMINATION_SET:
		if (copy_from_user(&on, (void __user *)arg, sizeof(on)))
			ret = -EFAULT;
		else if (on > 1)
			ret = -EINVAL;
		else
			ret = on ? nt37705_fp_on_locked(fp) : nt37705_fp_off_locked(fp);
		break;
	default:
		ret = -ENOTTY;
	}
out:
	mutex_unlock(&fp->lock);
	return ret;
}

static const struct file_operations nt37705_fp_fops = {
	.owner = THIS_MODULE,
	.open = nt37705_fp_open,
	.release = nt37705_fp_release,
	.unlocked_ioctl = nt37705_fp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void nt37705_fp_destroy(void *data)
{
	struct nt37705_fp *fp = data;

	mutex_lock(&fp->lock);
	nt37705_fp_off_locked(fp);
	fp->ctx = NULL;
	mutex_unlock(&fp->lock);
	if (fp->registered)
		misc_deregister(&fp->misc);
	cancel_delayed_work_sync(&fp->timeout);
	kref_put(&fp->refs, nt37705_fp_free);
}

static int nt37705_fp_init(struct nt37705_panel *ctx)
{
	struct nt37705_fp *fp;
	int ret;

	fp = kzalloc_obj(*fp);
	if (!fp)
		return -ENOMEM;
	kref_init(&fp->refs);
	mutex_init(&fp->lock);
	INIT_DELAYED_WORK(&fp->timeout, nt37705_fp_timeout);
	fp->ctx = ctx;
	fp->misc = (struct miscdevice) {
		.minor = MISC_DYNAMIC_MINOR,
		.name = "fp_illumination",
		.fops = &nt37705_fp_fops,
		.parent = &ctx->dsi->dev,
		.mode = 0600,
	};
	ret = misc_register(&fp->misc);
	if (ret) {
		kref_put(&fp->refs, nt37705_fp_free);
		return ret;
	}
	fp->registered = true;
	ctx->fp = fp;
	return devm_add_action_or_reset(&ctx->dsi->dev, nt37705_fp_destroy, fp);
}
