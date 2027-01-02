// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi's K6 38 0e 0b AMOLED DSI panel in the Redmi Note 12 Pro 4G
 * (sweet_k6a): 1080x2400, video mode, DSC at 8 bits per component.
 *
 * The tables are the vendor's qcom,mdss-dsi-on-one-command and
 * qcom,mdss-dsi-on-three-command for its only timing, command for command;
 * each entry is the payload length followed by the DCS payload. Between
 * them the vendor kernel (dsi_panel_db_ic_enable(), which it runs for this
 * panel only) reads two values of register 0xe0, raises each by 0x11 up
 * to 0x1f and writes them back; sweet_k6a_k6_trim() does the same. The
 * tables and the trim come from the stock dtbo (idx 10) and the
 * sweet_k6a-r-oss kernel sources.
 */

#include <linux/backlight.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#include <video/mipi_display.h>

/* qcom,mdss-dsi-bl-max-level and qcom,mdss-dsi-bl-default-level */
#define SWEET_K6A_K6_BRIGHTNESS_MAX	0x7ff
#define SWEET_K6A_K6_BRIGHTNESS_DEFAULT	0x218

struct sweet_k6a_k6 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct gpio_desc *reset_gpio;
	struct regulator *vddio;
	struct regulator *vdd3p3;
	/* The DCS read the debugfs "dcs" file makes. */
	u8 dcs_reg;
	u8 dcs_count;
};

static inline struct sweet_k6a_k6 *to_sweet_k6a_k6(struct drm_panel *panel)
{
	return container_of(panel, struct sweet_k6a_k6, panel);
}

/* qcom,mdss-dsi-on-one-command, up to the trim. */
static const u8 sweet_k6a_k6_on_one[] = {
	5, 0xf1, 0x5a, 0x5a, 0x5a, 0x5a,
	2, 0x60, 0x21,
	2, 0xf7, 0x07,
	5, 0xf1, 0xa5, 0xa5, 0xa5, 0xa5,
	2, 0x9d, 0x01,
	/* The panel's own copy of the DSC parameters. */
	90, 0x9e, 0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x09, 0x60, 0x04, 0x38,
		0x00, 0x28, 0x02, 0x1c, 0x02, 0x1c, 0x02, 0x00, 0x02, 0x0e, 0x00,
		0x20, 0x03, 0xdd, 0x00, 0x07, 0x00, 0x0c, 0x02, 0x77, 0x02, 0x8b,
		0x18, 0x00, 0x10, 0xf0, 0x03, 0x0c, 0x20, 0x00, 0x06, 0x0b, 0x0b,
		0x33, 0x0e, 0x1c, 0x2a, 0x38, 0x46, 0x54, 0x62, 0x69, 0x70, 0x77,
		0x79, 0x7b, 0x7d, 0x7e, 0x01, 0x02, 0x01, 0x00, 0x09, 0x40, 0x09,
		0xbe, 0x19, 0xfc, 0x19, 0xfa, 0x19, 0xf8, 0x1a, 0x38, 0x1a, 0x78,
		0x1a, 0xb6, 0x2a, 0xf6, 0x2b, 0x34, 0x2b, 0x74, 0x3b, 0x74, 0x6b,
		0xf4, 0x00,
};

/* The rest of qcom,mdss-dsi-on-one-command, after its 11 ms wait. */
static const u8 sweet_k6a_k6_on_one_unlocked[] = {
	/* Five 0x5a bytes, as the vendor sends them. */
	6, 0xf1, 0x5a, 0x5a, 0x5a, 0x5a, 0x5a,
	3, 0xd8, 0x01, 0x01,
	5, 0xb0, 0x00, 0x46, 0x00, 0x00,
	2, 0xe1, 0x01,
	3, 0x9f, 0x5a, 0x5a,
};

/* qcom,mdss-dsi-on-one-command after exit-sleep and its 21 ms wait. */
static const u8 sweet_k6a_k6_on_one_awake[] = {
	5, 0xb0, 0x00, 0x09, 0x00, 0x00,
	2, 0xe1, 0x22,
	5, 0xb0, 0x00, 0x9c, 0x00, 0x00,
	2, 0xe0, 0xd4,
	5, 0xb0, 0x00, 0x04, 0x00, 0x00,
	2, 0xe0, 0x00,
	5, 0xb0, 0x00, 0x9a, 0x00, 0x00,
	2, 0xe0, 0x00,
	5, 0xb0, 0x00, 0x03, 0x00, 0x00,
	6, 0xe1, 0xff, 0xff, 0xff, 0x7a, 0xaa,
};

/* qcom,mdss-dsi-on-three-command, up to its 101 ms wait and display-on. */
static const u8 sweet_k6a_k6_on_three[] = {
	5, 0xf1, 0x5a, 0x5a, 0x5a, 0x5a,
	5, 0xb0, 0x00, 0x2c, 0x00, 0x00,
	17, 0xe0, 0x00, 0x03, 0xc2, 0x07, 0x85, 0x03, 0x39, 0x05, 0x6d, 0x05,
		0x51, 0x06, 0xc3, 0x12, 0x9e, 0x44,
	5, 0xb0, 0x00, 0x38, 0x00, 0x00,
	2, 0xe0, 0xf3,
	5, 0xb0, 0x00, 0x41, 0x00, 0x00,
	2, 0xe0, 0x13,
	5, 0xf1, 0xa5, 0xa5, 0xa5, 0xa5,
	5, 0xf1, 0x5a, 0x5a, 0x5a, 0x5a,
	3, 0xb2, 0x01, 0x30,
	5, 0xf1, 0xa5, 0xa5, 0xa5, 0xa5,
	5, 0xf1, 0x5a, 0x5a, 0x5a, 0x5a,
	5, 0xb0, 0x00, 0x0d, 0xb2, 0x01,
	2, 0xb2, 0x20,
	5, 0xb0, 0x00, 0x0c, 0xb2, 0x01,
	2, 0xb2, 0x30,
	5, 0xf1, 0xa5, 0xa5, 0xa5, 0xa5,
	5, 0xf1, 0x5a, 0x5a, 0x5a, 0x5a,
	5, 0xb0, 0x00, 0x0b, 0xce, 0x01,
	2, 0xce, 0x11,
	5, 0xb0, 0x00, 0x08, 0xea, 0x01,
	3, 0xea, 0xf6, 0x89,
	5, 0xb0, 0x00, 0x0a, 0xea, 0x01,
	4, 0xea, 0x55, 0x01, 0x04,
	5, 0xb0, 0x00, 0x0d, 0xea, 0x01,
	3, 0xea, 0xff, 0xff,
	5, 0xb0, 0x00, 0x74, 0xe1, 0x01,
	2, 0xe1, 0x3f,
	5, 0xb0, 0x00, 0x10, 0xea, 0x01,
	2, 0xea, 0x01,
	5, 0xf1, 0xa5, 0xa5, 0xa5, 0xa5,
	5, 0xf1, 0x5a, 0x5a, 0x5a, 0x5a,
	5, 0xb0, 0x00, 0x9d, 0xe0, 0x01,
	2, 0xe0, 0x00,
	5, 0xb0, 0x00, 0x04, 0xe0, 0x01,
	2, 0xe0, 0x00,
	5, 0xb0, 0x00, 0x22, 0xf6, 0x01,
	7, 0xf6, 0x20, 0x50, 0x2c, 0x33, 0x7a, 0x7e,
	5, 0xb0, 0x00, 0x03, 0xcc, 0x01,
	2, 0xcc, 0x30,
	5, 0xf1, 0xa5, 0xa5, 0xa5, 0xa5,
	2, MIPI_DCS_SET_TEAR_ON, 0x00,
	2, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20,
	3, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0x00, 0x00,
	2, 0xf7, 0x07,
};

/*
 * qcom,mdss-dsi-dispparam-bc-120hz-command, which the vendor sends after
 * the power-on sequence when its timing runs at 120 Hz, as here.
 */
static const u8 sweet_k6a_k6_bc_120hz[] = {
	5, 0xf1, 0x5a, 0x5a, 0x5a, 0x5a,
	2, 0x60, 0x01,
	2, 0xf7, 0x07,
};

static void sweet_k6a_k6_send(struct mipi_dsi_multi_context *dsi_ctx,
			      const u8 *table, size_t size)
{
	size_t i;

	for (i = 0; i < size; i += 1 + table[i])
		mipi_dsi_dcs_write_buffer_multi(dsi_ctx, &table[i + 1], table[i]);
}

/*
 * The vendor's register 0xe0 trim. A value that cannot be read is left
 * alone; the vendor would write a malformed command then, which fails.
 */
static void sweet_k6a_k6_trim(struct sweet_k6a_k6 *ctx,
			      struct mipi_dsi_multi_context *dsi_ctx, u8 offset)
{
	struct device *dev = &ctx->dsi->dev;
	const u8 select[] = { 0xb0, 0x00, offset, 0xe0, 0x01 };
	u8 write[2] = { 0xe0 };
	u8 value;
	ssize_t ret;

	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, select, sizeof(select));
	if (dsi_ctx->accum_err)
		return;

	ret = mipi_dsi_dcs_read(ctx->dsi, 0xe0, &value, 1);
	if (ret != 1) {
		dev_warn(dev, "failed to read 0xe0 at 0x%02x: %zd\n", offset, ret);
		return;
	}

	dev_dbg(dev, "0xe0 at 0x%02x: 0x%02x\n", offset, value);
	write[1] = min(value + 0x11, 0x1f);
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, select, sizeof(select));
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, write, sizeof(write));
}

/*
 * qcom,mdss-dsc-slice-per-pkt: 2 as the vendor sends it; 1 sends each DSC
 * slice in its own packet (what mainline sweet's panel uses).
 */
static int dsc_slice_per_pkt = 2;
module_param(dsc_slice_per_pkt, int, 0444);
MODULE_PARM_DESC(dsc_slice_per_pkt, "DSC slices per packet, 1 or 2 (default 2, as the vendor)");

static int sweet_k6a_k6_power_on(struct sweet_k6a_k6 *ctx)
{
	int ret;

	/* dsi_panel_pwr_supply_labibb_amoled: vddio 1.9 V (the LDO's 8 mV step: 1.904 V). */
	ret = regulator_set_voltage(ctx->vddio, 1900000, 1904000);
	if (ret)
		dev_warn(&ctx->dsi->dev, "vddio 1.9 V: %d\n", ret);

	/* The vendor's supply order, then 12 ms before the reset. */
	ret = regulator_enable(ctx->vddio);
	if (ret)
		return ret;

	ret = regulator_enable(ctx->vdd3p3);
	if (ret) {
		regulator_disable(ctx->vddio);
		return ret;
	}
	usleep_range(12000, 13000);

	/* qcom,mdss-dsi-reset-sequence: low 1 ms, then high 10 ms. */
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 10100);

	return 0;
}

static void sweet_k6a_k6_power_off(struct sweet_k6a_k6 *ctx)
{
	/* Reset first, then the vendor's pre-off waits in reverse order. */
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(10000, 11000);
	regulator_disable(ctx->vdd3p3);
	usleep_range(20000, 21000);
	regulator_disable(ctx->vddio);
}

static int sweet_k6a_k6_on(struct sweet_k6a_k6 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	sweet_k6a_k6_send(&dsi_ctx, sweet_k6a_k6_on_one,
			  sizeof(sweet_k6a_k6_on_one));
	mipi_dsi_msleep(&dsi_ctx, 11);
	sweet_k6a_k6_send(&dsi_ctx, sweet_k6a_k6_on_one_unlocked,
			  sizeof(sweet_k6a_k6_on_one_unlocked));
	mipi_dsi_msleep(&dsi_ctx, 11);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 21);
	sweet_k6a_k6_send(&dsi_ctx, sweet_k6a_k6_on_one_awake,
			  sizeof(sweet_k6a_k6_on_one_awake));

	sweet_k6a_k6_trim(ctx, &dsi_ctx, 0x0f);
	sweet_k6a_k6_trim(ctx, &dsi_ctx, 0x1e);

	sweet_k6a_k6_send(&dsi_ctx, sweet_k6a_k6_on_three,
			  sizeof(sweet_k6a_k6_on_three));
	mipi_dsi_msleep(&dsi_ctx, 101);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	sweet_k6a_k6_send(&dsi_ctx, sweet_k6a_k6_bc_120hz,
			  sizeof(sweet_k6a_k6_bc_120hz));

	return dsi_ctx.accum_err;
}

static int sweet_k6a_k6_off(struct sweet_k6a_k6 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	/* qcom,mdss-dsi-off-command */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9f, 0x5a, 0x5a);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 11);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 151);

	return dsi_ctx.accum_err;
}

static int sweet_k6a_k6_prepare(struct drm_panel *panel)
{
	struct sweet_k6a_k6 *ctx = to_sweet_k6a_k6(panel);
	struct device *dev = &ctx->dsi->dev;
	struct drm_dsc_picture_parameter_set pps;
	u8 mode;
	int ret;

	ret = sweet_k6a_k6_power_on(ctx);
	if (ret)
		return ret;

	/* The vendor sends the power-on sequence in low-power mode. */
	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	ret = sweet_k6a_k6_on(ctx);
	if (ret < 0) {
		dev_err(dev, "failed to initialise panel: %d\n", ret);
		goto err;
	}

	/* As downstream does, the PPS follows the power-on sequence. */
	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	ret = mipi_dsi_picture_parameter_set(ctx->dsi, &pps);
	if (ret < 0) {
		dev_err(dev, "failed to send PPS: %d\n", ret);
		goto err;
	}

	ret = mipi_dsi_dcs_get_power_mode(ctx->dsi, &mode);
	if (ret < 0)
		dev_warn(dev, "failed to read power mode: %d\n", ret);
	else
		dev_dbg(dev, "power mode 0x%02x\n", mode);

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	return 0;

err:
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	sweet_k6a_k6_power_off(ctx);
	return ret;
}

static int sweet_k6a_k6_unprepare(struct drm_panel *panel)
{
	struct sweet_k6a_k6 *ctx = to_sweet_k6a_k6(panel);
	int ret;

	/* The vendor sends the power-off sequence in high-speed mode. */
	ret = sweet_k6a_k6_off(ctx);
	if (ret < 0)
		dev_err(&ctx->dsi->dev, "failed to power down panel: %d\n", ret);

	sweet_k6a_k6_power_off(ctx);
	return 0;
}

/* The vendor's timing@0: 120 Hz. */
static const struct drm_display_mode sweet_k6a_k6_mode = {
	.clock = (1080 + 120 + 28 + 120) * (2400 + 20 + 2 + 10) * 120 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 120,
	.hsync_end = 1080 + 120 + 28,
	.htotal = 1080 + 120 + 28 + 120,
	.vdisplay = 2400,
	.vsync_start = 2400 + 20,
	.vsync_end = 2400 + 20 + 2,
	.vtotal = 2400 + 20 + 2 + 10,
	.width_mm = 69,
	.height_mm = 154,
	.type = DRM_MODE_TYPE_DRIVER,
};

static int sweet_k6a_k6_get_modes(struct drm_panel *panel,
				  struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector,
						    &sweet_k6a_k6_mode);
}

/*
 * Writing "<register> <count>", the register in hex, picks a DCS read of up
 * to 16 bytes; reading the file makes it and prints the bytes in hex.
 * Writing "w" and up to 16 hex bytes sends them as a DCS write.
 */
static ssize_t sweet_k6a_k6_dcs_write(struct file *file,
				      const char __user *ubuf, size_t len,
				      loff_t *ppos)
{
	struct sweet_k6a_k6 *ctx = file->private_data;
	unsigned int reg, count;
	char buf[64], *p, *tok;
	u8 data[16];
	ssize_t ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	if (buf[0] == 'w') {
		count = 0;
		p = buf + 1;
		while ((tok = strsep(&p, " \n")) != NULL) {
			if (!*tok)
				continue;
			if (count == ARRAY_SIZE(data) ||
			    kstrtou8(tok, 16, &data[count]))
				return -EINVAL;
			count++;
		}
		if (!count)
			return -EINVAL;

		ret = mipi_dsi_dcs_write_buffer(ctx->dsi, data, count);
		return ret < 0 ? ret : len;
	}

	if (sscanf(buf, "%x %u", &reg, &count) != 2 || reg > 0xff ||
	    !count || count > 16)
		return -EINVAL;

	ctx->dcs_reg = reg;
	ctx->dcs_count = count;
	return len;
}

static ssize_t sweet_k6a_k6_dcs_read(struct file *file, char __user *ubuf,
				     size_t len, loff_t *ppos)
{
	struct sweet_k6a_k6 *ctx = file->private_data;
	char out[16 * 3 + 1];
	u8 data[16];
	ssize_t ret;
	int i, n = 0;

	if (*ppos)
		return 0;

	ret = mipi_dsi_dcs_read(ctx->dsi, ctx->dcs_reg, data, ctx->dcs_count);
	if (ret < 0)
		return ret;

	for (i = 0; i < ret; i++)
		n += scnprintf(out + n, sizeof(out) - n, "%02x%c", data[i],
			       i + 1 < ret ? ' ' : '\n');

	return simple_read_from_buffer(ubuf, len, ppos, out, n);
}

static const struct file_operations sweet_k6a_k6_dcs_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = sweet_k6a_k6_dcs_read,
	.write = sweet_k6a_k6_dcs_write,
};

static void sweet_k6a_k6_debugfs_init(struct drm_panel *panel,
				      struct dentry *root)
{
	struct sweet_k6a_k6 *ctx = to_sweet_k6a_k6(panel);

	ctx->dcs_reg = MIPI_DCS_GET_POWER_MODE;
	ctx->dcs_count = 1;
	debugfs_create_file("dcs", 0600, root, ctx, &sweet_k6a_k6_dcs_fops);
}

static const struct drm_panel_funcs sweet_k6a_k6_panel_funcs = {
	.prepare = sweet_k6a_k6_prepare,
	.unprepare = sweet_k6a_k6_unprepare,
	.get_modes = sweet_k6a_k6_get_modes,
	.debugfs_init = sweet_k6a_k6_debugfs_init,
};

static int sweet_k6a_k6_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	u16 brightness = backlight_get_brightness(bl);

	/* qcom,mdss-dsi-bl-dcs-type-ss-ea: big-endian, high-speed mode. */
	return mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
}

static const struct backlight_ops sweet_k6a_k6_bl_ops = {
	.update_status = sweet_k6a_k6_bl_update_status,
};

static struct backlight_device *
sweet_k6a_k6_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = SWEET_K6A_K6_BRIGHTNESS_DEFAULT,
		.max_brightness = SWEET_K6A_K6_BRIGHTNESS_MAX,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, dsi,
					      &sweet_k6a_k6_bl_ops, &props);
}

static int sweet_k6a_k6_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct sweet_k6a_k6 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct sweet_k6a_k6, panel,
				   &sweet_k6a_k6_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(ctx->vddio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddio),
				     "failed to get vddio\n");
	ctx->vdd3p3 = devm_regulator_get(dev, "vdd3p3");
	if (IS_ERR(ctx->vdd3p3))
		return dev_err_probe(dev, PTR_ERR(ctx->vdd3p3),
				     "failed to get vdd3p3\n");

	/*
	 * Not asserted: the bootloader's picture stays on the running panel
	 * until the first prepare, which resets it as the vendor does.
	 */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/*
	 * Burst with EoT packets (qcom,mdss-dsi-tx-eot-append), and both DSC
	 * slices of a line in one packet (qcom,mdss-dsc-slice-per-pkt = 2).
	 */
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS;
	if (dsc_slice_per_pkt != 1)
		dsi->mode_flags |= MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT;
	dev_dbg(dev, "DSC slices per packet: %d\n", dsc_slice_per_pkt == 1 ? 1 : 2);

	/* qcom,mdss-dsi-lp11-init */
	ctx->panel.prepare_prev_first = true;
	ctx->panel.backlight = sweet_k6a_k6_create_backlight(dsi);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "failed to create backlight\n");

	drm_panel_add(&ctx->panel);

	/* qcom,mdss-dsc-* of the vendor's timing, and the 0x9e copy. */
	dsi->dsc = &ctx->dsc;
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	ctx->dsc.slice_height = 40;
	ctx->dsc.slice_width = 540;
	ctx->dsc.slice_count = 1080 / ctx->dsc.slice_width;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4; /* 4 fractional bits */
	ctx->dsc.block_pred_enable = true;

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	return 0;
}

static void sweet_k6a_k6_remove(struct mipi_dsi_device *dsi)
{
	struct sweet_k6a_k6 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id sweet_k6a_k6_of_match[] = {
	{ .compatible = "xiaomi,sweet-k6a-k6-38-0e-0b" },
	{}
};
MODULE_DEVICE_TABLE(of, sweet_k6a_k6_of_match);

static struct mipi_dsi_driver sweet_k6a_k6_driver = {
	.probe = sweet_k6a_k6_probe,
	.remove = sweet_k6a_k6_remove,
	.driver = {
		.name = "panel-xiaomi-sweet-k6a-k6",
		.of_match_table = sweet_k6a_k6_of_match,
	},
};
module_mipi_dsi_driver(sweet_k6a_k6_driver);

MODULE_DESCRIPTION("Panel driver for the Redmi Note 12 Pro 4G's K6 38 0e 0b AMOLED panel");
MODULE_LICENSE("GPL");
