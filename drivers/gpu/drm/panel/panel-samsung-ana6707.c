// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2023 Marijn Suijten <marijn.suijten@somainline.org>
 *
 * Based on the following Sony downstream DTS command sequences:
 * - Xperia 1 III (sagami pdx215): https://github.com/sonyxperiadev/kernel-copyleft-dts/blob/61.2.A.0.xxx/somc/dsi-panel-ana6707_amb650yl01-uhd-pvt.dtsi
 * - Xperia 1 IV (nagara pdx223): https://github.com/sonyxperiadev/kernel-copyleft-dts/blob/64.1.A.0.xxx/display-devicetree/display/dsi-panel-ana6707_amb650yl01-uhd-pdx223.dtsi
 * - Xperia 1 V (yodo pdx234): https://github.com/sonyxperiadev/kernel-copyleft-dts/blob/67.0.A.1.xxx/display-devicetree/display/dsi-panel-ana6707_amb650yl01-uhd.dtsi
 */

#include <linux/backlight.h>
#include <linux/notifier.h>
#include <linux/pm_qos.h>

#include <linux/workqueue.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <soc/qcom/cmd-db.h>
#include <linux/platform_device.h>
#include <soc/qcom/pdx234-sample.h>
#include <linux/of_device.h>
#include <linux/of_graph.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/msm_frame_done.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>
#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>

/*
 * Sony XQ-DQ72 somc,brightness-max-level. Keep DBV below 0x800.
 * No high-brightness mode, extra writes to 0x53 or power rail changes.
 */
#define ANA_NORMAL_MAX 2047
#define ANA_BOOT_LEVEL 768

#define WRITE_CONTROL_DISPLAY_BACKLIGHT BIT(5)

static const struct regulator_bulk_data samsung_ana6707_supplies[] = {
	{ .supply = "vddio", /* 1.8 V */ },
	{ .supply = "vddr" },
	{ .supply = "vci", /* 3.0 V */ },
	{ .supply = "ts-vddh" },
	{ .supply = "ts-io" },
};

struct samsung_ana6707 {
	struct drm_panel panel;
	struct drm_connector *connector;
	struct mipi_dsi_device *dsi[2];
	struct drm_dsc_config dsc;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *reset_gpio, *touch_reset;
	unsigned long powered;
	bool ready, active, clean_sleep, verified_on, waking, listening;
	struct notifier_block frame_nb;
	struct delayed_work unblank;
	atomic_t waiting;
	ktime_t enabled_at, asleep_at, start_at;
};

static inline struct samsung_ana6707 *
to_samsung_ana6707(struct drm_panel *panel)
{
	return container_of(panel, struct samsung_ana6707, panel);
}

/* XQ-DQ72 67.2.A.3.178. No direct PMIC access. */
static const int ana_uv[] = { 1800000, 1600000, 3000000, 3304000, 1800000 };


static int ana_check_rails(struct samsung_ana6707 *ctx)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(ana_uv); i++)
		if (regulator_get_voltage(ctx->supplies[i].consumer) != ana_uv[i])
			return -ERANGE;
	return 0;
}

/*
 * Boot-held resources. Do not issue a voltage, mode or enable request
 * to any panel supply, even if the cached regulator_summary view looks valid.
 * The RPMh vote is not a physical voltage measurement.
 */
static int read_rail(const char *path, const char *resource, u32 expected, u32 mv)
{
	struct device_node *np;
	struct platform_device *pdev;
	const u32 want[] = { mv, 1, 7 };
	u32 value[ARRAY_SIZE(want)];
	u32 addr = cmd_db_read_addr(resource);
	unsigned int i;
	int err = -ENODEV;

	if (cmd_db_read_slave_id(resource) != CMD_DB_HW_VRM || addr != expected)
		return -EINVAL;
	np = of_find_node_by_path(path);
	if (!np)
		return -ENODEV;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -ENODEV;
	if (!device_is_bound(&pdev->dev) || !pdev->dev.parent ||
	    !of_device_is_compatible(pdev->dev.parent->of_node, "qcom,rpmh-rsc") ||
	    !dev_get_drvdata(pdev->dev.parent))
		goto done;
	for (i = 0; i < ARRAY_SIZE(want); i++) {
		struct pdx234_sample s;

		err = pdx234_sample_vrm(&pdev->dev, addr + 4 * i, &s);
		if (err)
			goto done;
		value[i] = s.first & ~BIT(31);
		if (s.first != (BIT(31) | want[i])) {
			pr_notice("pdx234-panel: inconsistent %s field %u response %#x\n",
				  resource, i, s.first);
			err = (!s.first && !i && addr == 0x40900) ? -ENODATA : -EHOSTDOWN;
			goto done;
		}
	}
	pr_notice("pdx234-panel: VRM %s vote-mV=%u enable=%u mode=%u\n",
		  resource, value[0], value[1], value[2]);
	if (value[0] != mv || value[1] != 1 || value[2] != 7)
		err = -EHOSTDOWN;
done:
	put_device(&pdev->dev);
	return err;
}

static int ana_sample_rails(void)
{
	int ret;

	ret = read_rail("/soc@0/rsc@17a00000/regulators-0", "ldob12", 0x40a00, 1800);
	if (ret)
		return ret;
	ret = read_rail("/soc@0/rsc@17a00000/regulators-0", "ldob13", 0x41600, 3000);
	if (ret)
		return ret;
	/*
	 * The stock request is 3300 mV. PMIC5 PLDO maps that to the
	 * next 8 mV step (3304 mV) in ana_check_rails(), not in VRM.
	 */
	ret = read_rail("/soc@0/rsc@17a00000/regulators-0", "ldob14", 0x41700, 3300);
	if (ret)
		return ret;
	ret = read_rail("/soc@0/rsc@17a00000/regulators-2", "ldod3", 0x40c00, 1600);
	if (ret)
		return ret;
	return read_rail("/soc@0/rsc@17a00000/regulators-0", "ldob4", 0x40900, 1800);
}

/*
 * A zero word without the VRM response bit was observed at LDOB4.
 * Never accept it. Require two complete fresh reads of all five rails.
 * A valid response with any wrong value still fails immediately.
 */
static int ana_boot_rails(void)
{
	int ret = ana_sample_rails();

	if (ret != -ENODATA)
		return ret;
	usleep_range(10000, 11000);
	ret = ana_sample_rails();
	if (ret)
		return ret;
	usleep_range(10000, 11000);
	return ana_sample_rails();
}

/* Require three independent observations before the first modeset. */
static int ana_verify_boot(struct samsung_ana6707 *ctx)
{
	int ret, i;

	ret = ana_check_rails(ctx);
	if (ret)
		return ret;
	for (i = 0; i < 3; i++) {
		ret = ana_boot_rails();
		if (ret)
			return ret;
		msleep(100);
	}
	ctx->ready = true;
	return 0;
}

/* No ownership of boot votes. Track only the DSI session. */
static void ana_power_down(struct samsung_ana6707 *ctx)
{
	ctx->powered = 0;
	dev_dbg(&ctx->dsi[0]->dev, "pdx234-panel: ANA6707 boot votes untouched, session closed\n");
}

static int ana_power_up(struct samsung_ana6707 *ctx)
{
	struct device *dev = &ctx->dsi[0]->dev;
	u8 mode = 0;
	int ret;

	if (!ctx->ready || ctx->powered)
		return -EPERM;
	ret = ana_check_rails(ctx);
	if (ret)
		return ret;
	ret = ana_boot_rails();
	if (ret)
		return ret;
	/*
	 * The inherited 0x9c check applies only to the boot state.
	 * A cleanly sleeping panel is held in reset by this driver.
	 */
	ctx->waking = ctx->clean_sleep;
	if (ctx->clean_sleep) {
		s64 off_ms = ktime_ms_delta(ktime_get_boottime(), ctx->asleep_at);

		ctx->clean_sleep = false;
		/*
		 * Keep the 100 ms minimum down period even on a fast double press.
		 * The five supply votes have stayed enabled throughout.
		 */
		if (off_ms < 100)
			msleep(100 - off_ms);
		usleep_range(10000, 10400);
		ret = ana_boot_rails();
		if (ret)
			return ret;
		ctx->powered = 1;
		dev_dbg(dev, "pdx234-panel: ANA6707 resuming after clean sleep\n");
		return 0;
	}
	dev_dbg(dev, "pdx234-panel: ANA6707 five boot votes confirmed, querying DCS 0A\n");
	msleep(180);
	ctx->dsi[0]->mode_flags |= MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_get_power_mode(ctx->dsi[0], &mode);
	dev_dbg(dev, "pdx234-panel: ANA6707 inherited read=%d mode=%#x\n", ret, mode);
	if (ret || mode != 0x9c)
		return ret ? ret : -EIO;
	msleep(150);
	ret = ana_boot_rails();
	if (ret)
		return ret;
	ctx->powered = 1;
	return 0;
}

static int samsung_ana6707_reset(struct samsung_ana6707 *ctx)
{
	int ret;

	ret = gpiod_direction_output(ctx->touch_reset, 0);
	if (ret)
		return ret;
	usleep_range(1000, 1100);
	ret = gpiod_direction_output(ctx->reset_gpio, 0);
	if (!ret)
		usleep_range(10000, 10400);
	return ret;
}

/*
 * Command-mode transfer overhead from the ANA6707 dual-link modes.
 * Use the full panel width. The MSM host splits and compresses each half.
 */
static const struct drm_display_mode samsung_ana6707_mode_4k = {
	.clock = (1644 + 120) * 3840 * 60 / 1000,
	.hdisplay = 1644,
	.hsync_start = 1644,
	.hsync_end = 1644,
	.htotal = 1644 + 120,
	.vdisplay = 3840,
	.vsync_start = 3840,
	.vsync_end = 3840,
	.vtotal = 3840,
	.width_mm = 65,
	.height_mm = 152,
	.type = DRM_MODE_TYPE_DRIVER,
};

static const struct drm_display_mode samsung_ana6707_mode_4k_120 = {
	.clock = (1644 + 216) * 3840 * 120 / 1000,
	.hdisplay = 1644,
	.hsync_start = 1644,
	.hsync_end = 1644,
	.htotal = 1644 + 216,
	.vdisplay = 3840,
	.vsync_start = 3840,
	.vsync_end = 3840,
	.vtotal = 3840,
	.width_mm = 65,
	.height_mm = 152,
	.type = DRM_MODE_TYPE_DRIVER,
};

/*
 * Full modesets only. Like nt37705, use the committed mode at prepare.
 * The panel and both DSI hosts must move together, including after blank.
 */
static int ana_refresh(struct samsung_ana6707 *ctx)
{
	struct drm_connector *conn = READ_ONCE(ctx->connector);
	const struct drm_display_mode *mode;
	unsigned int match = DRM_MODE_MATCH_TIMINGS | DRM_MODE_MATCH_CLOCK;

	if (!conn || !conn->state || !conn->state->crtc || !conn->state->crtc->state)
		return -ENODEV;
	mode = &conn->state->crtc->state->mode;
	if (drm_mode_match(mode, &samsung_ana6707_mode_4k_120, match))
		return 120;
	if (drm_mode_match(mode, &samsung_ana6707_mode_4k, match))
		return 60;
	return -EINVAL;
}

static int samsung_ana6707_program(struct samsung_ana6707 *ctx, int hz)
{
	const u16 hdisplay = 1644;
	const u16 vdisplay = 3840;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi[0] };

	ctx->dsi[0]->mode_flags |= MIPI_DSI_MODE_LPM;
	ctx->dsi[1]->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	if (ctx->waking)
		mipi_dsi_usleep_range(&dsi_ctx, 15000, 15500);
	else
		mipi_dsi_msleep(&dsi_ctx, 15);
	mipi_dsi_compression_mode_multi(&dsi_ctx, true);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe6, 0x44);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbd, 0x00, 0xa0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xed, 0x46, 0xff, 0x0e, 0x90);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf8, 0xa4);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	if (hz == 120)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x00, 0x00);
	else
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x00, 0xc0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	mipi_dsi_dcs_set_column_address_multi(&dsi_ctx, 0, hdisplay - 1);
	mipi_dsi_dcs_set_page_address_multi(&dsi_ctx, 0, vdisplay - 1);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x09);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb9, 0x09, 0x78);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_set_tear_scanline_multi(&dsi_ctx, 0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     WRITE_CONTROL_DISPLAY_BACKLIGHT | BIT(3));

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x0b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x92, 0x27, 0x25);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd7, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	if (ctx->waking)
		mipi_dsi_usleep_range(&dsi_ctx, 110000, 110500);
	else
		mipi_dsi_msleep(&dsi_ctx, 110);

	return dsi_ctx.accum_err;
}

static int ana_prepare_inner(struct drm_panel *panel)
{
	struct samsung_ana6707 *ctx = to_samsung_ana6707(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi[0] };
	struct mipi_dsi_device *dsi = ctx->dsi[0];
	struct device *dev = &dsi->dev;
	struct drm_dsc_picture_parameter_set pps;
	int hz = ana_refresh(ctx);
	int ret;

	if (hz < 0)
		return dev_err_probe(dev, hz, "ANA6707 no matching mode\n");
	dev_dbg(dev, "pdx234-panel: ANA6707 preparing 1644x3840 %d Hz\n", hz);
	ctx->start_at = ktime_get();
	ret = ana_power_up(ctx);
	if (ret < 0) {
		dev_err(dev, "Panel handoff failed: %d\n", ret);
		return ret;
	}

	ret = samsung_ana6707_reset(ctx);
	if (ret)
		goto fail;
	/*
	 * On resume the stock reset delay is already in samsung_ana6707_reset().
	 * The 4K program itself includes 15 + 110 ms after sleep-out.
	 * Preserve the upstream margins on initial handoff.
	 */
	dev_dbg(dev, "pdx234-panel: ANA6707 reset released\n");

	if (!ctx->waking)
		msleep(120);

	ret = samsung_ana6707_program(ctx, hz);
	if (ret < 0) {
		dev_err(dev, "pdx234-panel: ANA6707 initialization failed %d\n", ret);
		goto fail;
	}

	if (!ctx->waking)
		msleep(120);

	if (ctx->dsc.pic_width != 1644 || ctx->dsc.pic_height != 3840 ||
	    ctx->dsc.slice_width != 822 || ctx->dsc.slice_chunk_size != 822) {
		ret = -EINVAL;
		goto fail;
	}
	dev_dbg(dev, "pdx234-panel: ANA6707 commands complete, sending PPS\n");
	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);

	mipi_dsi_picture_parameter_set_multi(&dsi_ctx, &pps);
	/*
	 * Sony's 4K mode uses the default zero PPS post-wait. Keep
	 * the original delay on initial handoff and after a fault.
	 */
	if (!ctx->waking)
		mipi_dsi_msleep(&dsi_ctx, 28);

	ret = dsi_ctx.accum_err;

	if (ret < 0)
		goto fail;

	return 0;

fail:
	gpiod_direction_output(ctx->reset_gpio, 1);
	gpiod_direction_output(ctx->touch_reset, 1);
	ana_power_down(ctx);
	return ret;
}

/*
 * Keep the latency request local to the synchronous preparation.
 * Never hold it across a failure, a DPU callback or a subsequent idle.
 */
static int samsung_ana6707_prepare(struct drm_panel *panel)
{
	struct samsung_ana6707 *ctx = to_samsung_ana6707(panel);
	struct pm_qos_request qos = {};
	bool waking = ctx->clean_sleep;
	int ret;

	if (waking)
		cpu_latency_qos_add_request(&qos, 50);
	ret = ana_prepare_inner(panel);
	if (waking)
		cpu_latency_qos_remove_request(&qos);
	return ret;
}

/* Only while the backlight is gated. GPIO remains owned by MDP. */
static unsigned int ana_first_te(struct samsung_ana6707 *ctx, unsigned int ms)
{
	struct device_node *np = ctx->dsi[0]->dev.of_node;
	struct of_phandle_args te;
	struct gpio_device *gd;
	struct gpio_desc *pin;
	unsigned int n = 0, samples = 0;
	int val, prev = -1;
	ktime_t end;

	if (of_parse_phandle_with_args(np, "te-gpios", "#gpio-cells", 0, &te))
		return 0;
	gd = gpio_device_find_by_fwnode(of_fwnode_handle(te.np));
	of_node_put(te.np);
	if (!gd)
		return 0;
	pin = gpio_device_get_desc(gd, te.args[0]);
	if (!IS_ERR(pin) && !gpiod_cansleep(pin)) {
		end = ktime_add_ms(ktime_get(), ms);
		do {
			val = gpiod_get_raw_value(pin);
			if (val < 0)
				break;
			if (!prev && val)
				n++;
			prev = val;
			if (!(++samples % 128))
				cond_resched();
		} while (n < 3 && ktime_before(ktime_get(), end));
	}
	gpio_device_put(gd);
	return n;
}

/* Never sleep or send DSI commands in the DPU event worker. */
static int ana_frame_done(struct notifier_block *nb, unsigned long crtc, void *data)
{
	struct samsung_ana6707 *ctx = container_of(nb, struct samsung_ana6707, frame_nb);

	if (ktime_after(*(ktime_t *)data, ctx->enabled_at) &&
	    atomic_cmpxchg(&ctx->waiting, 1, 2) == 1)
		mod_delayed_work(system_percpu_wq, &ctx->unblank, msecs_to_jiffies(18));
	return NOTIFY_OK;
}

static void ana_unblank(struct work_struct *work)
{
	struct samsung_ana6707 *ctx = container_of(to_delayed_work(work),
						    struct samsung_ana6707, unblank);
	int state, ret;

	/* Recheck TE after the first DPU completion, before unblank. */
	if (!ctx->waking && ana_first_te(ctx, 150) < 3)
		return;
	state = atomic_xchg(&ctx->waiting, 0);

	if (!state)
		return;
	ret = backlight_update_status(ctx->panel.backlight);
	dev_dbg(&ctx->dsi[0]->dev, "pdx234-panel: ANA6707 wake brightness %s ret=%d elapsed=%lld ms prepare_to_light=%lld ms\n",
		   state == 2 ? "frame" : "timeout", ret,
		   ktime_ms_delta(ktime_get(), ctx->enabled_at),
		   ktime_ms_delta(ktime_get(), ctx->start_at));
}

static void ana_cancel_unblank(void *arg)
{
	struct samsung_ana6707 *ctx = arg;

	if (ctx->listening) {
		blocking_notifier_chain_unregister(&pdx234_frame_done, &ctx->frame_nb);
		ctx->listening = false;
	}
	cancel_delayed_work_sync(&ctx->unblank);
	atomic_set(&ctx->waiting, 0);
}

static int samsung_ana6707_enable(struct drm_panel *panel)
{
	struct samsung_ana6707 *ctx = to_samsung_ana6707(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi[0] };

	u8 mode = 0;
	int ret;

	if (!ctx->powered)
		return -EIO;
	ret = mipi_dsi_dcs_set_display_brightness_large(ctx->dsi[0], 0);
	if (ret < 0)
		return ret;
	dev_dbg(&ctx->dsi[0]->dev, "pdx234-panel: ANA6707 sending display on\n");
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	if (ctx->waking)
		mipi_dsi_usleep_range(&dsi_ctx, 10000, 10500);
	else
		mipi_dsi_msleep(&dsi_ctx, 35);
	if (dsi_ctx.accum_err)
		return dsi_ctx.accum_err;
	ret = mipi_dsi_dcs_get_power_mode(ctx->dsi[0], &mode);
	dev_dbg(&ctx->dsi[0]->dev, "pdx234-panel: ANA6707 status read=%d mode=%#x\n",
		   ret, mode);
	if (ret || mode != 0x9c) {
		mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
		return ret ? ret : -EIO;
	}
	/*
	 * Even the first modeset needs a completed frame. No timer
	 * fallback to a potentially incomplete image on timeout.
	 */
	ctx->enabled_at = ktime_get();
	ret = blocking_notifier_chain_register(&pdx234_frame_done, &ctx->frame_nb);
	if (ret) {
		mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
		return ret;
	}
	ctx->listening = true;
	atomic_set(&ctx->waiting, 1);
	ctx->verified_on = true;
	ctx->active = true;
	return 0;
}

static int samsung_ana6707_disable(struct drm_panel *panel)
{
	struct samsung_ana6707 *ctx = to_samsung_ana6707(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi[0] };

	if (!ctx->active)
		return 0;
	ana_cancel_unblank(ctx);
	ctx->active = false;
	ctx->dsi[0]->mode_flags &= ~MIPI_DSI_MODE_LPM;
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	if (dsi_ctx.accum_err)
		ctx->verified_on = false;

	return dsi_ctx.accum_err;
}

static int samsung_ana6707_unprepare(struct drm_panel *panel)
{
	struct samsung_ana6707 *ctx = to_samsung_ana6707(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi[0] };

	if (!ctx->powered)
		return 0;
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	ctx->dsi[0]->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ctx->dsi[1]->mode_flags &= ~MIPI_DSI_MODE_LPM;

	ctx->clean_sleep = ctx->verified_on && !dsi_ctx.accum_err;
	ctx->verified_on = false;
	if (gpiod_direction_output(ctx->reset_gpio, 1))
		ctx->clean_sleep = false;
	if (gpiod_direction_output(ctx->touch_reset, 1))
		ctx->clean_sleep = false;
	ctx->asleep_at = ktime_get_boottime();
	ana_power_down(ctx);

	return dsi_ctx.accum_err;
}

static int samsung_ana6707_get_modes(struct drm_panel *panel,
				     struct drm_connector *connector)
{
	struct samsung_ana6707 *ctx = to_samsung_ana6707(panel);
	const struct drm_display_mode *modes[] = {
		&samsung_ana6707_mode_4k_120, &samsung_ana6707_mode_4k,
	};
	struct drm_display_mode *mode;
	int i;

	WRITE_ONCE(ctx->connector, connector);
	connector->display_info.width_mm = 65;
	connector->display_info.height_mm = 152;
	for (i = 0; i < ARRAY_SIZE(modes); i++) {
		mode = drm_mode_duplicate(connector->dev, modes[i]);
		if (!mode)
			return i ? i : -ENOMEM;
		drm_mode_set_name(mode);
		if (!i)
			mode->type |= DRM_MODE_TYPE_PREFERRED;
		drm_mode_probed_add(connector, mode);
	}
	return i;
}

static const struct drm_panel_funcs samsung_ana6707_panel_funcs = {
	.prepare = samsung_ana6707_prepare,
	.enable = samsung_ana6707_enable,
	.disable = samsung_ana6707_disable,
	.unprepare = samsung_ana6707_unprepare,
	.get_modes = samsung_ana6707_get_modes,
};

static int samsung_ana6707_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	u16 brightness = backlight_get_brightness(bl);

	struct samsung_ana6707 *ctx = mipi_dsi_get_drvdata(dsi);

	if (!ctx->active || (brightness && atomic_read(&ctx->waiting)))
		return 0;
	return mipi_dsi_dcs_set_display_brightness_large(dsi, min_t(u16, brightness, ANA_NORMAL_MAX));
}

static const struct backlight_ops samsung_ana6707_bl_ops = {
	.update_status = samsung_ana6707_bl_update_status,
};

static int samsung_ana6707_probe(struct mipi_dsi_device *dsi)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = ANA_BOOT_LEVEL,
		.max_brightness = ANA_NORMAL_MAX,
	};
	const u16 hdisplay = 1644;
	struct mipi_dsi_host *dsi_sec_host;
	struct samsung_ana6707 *ctx;
	struct device *dev = &dsi->dev;
	struct device_node *dsi_sec;
	int ret, i;

	if (!of_device_is_compatible(dev->of_node, "sony,pdx234-ana6707"))
		return -ENODEV;
	ctx = devm_drm_panel_alloc(dev, struct samsung_ana6707, panel,
				   &samsung_ana6707_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(
		dev,
		ARRAY_SIZE(samsung_ana6707_supplies),
		samsung_ana6707_supplies,
		&ctx->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to get regulators\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->touch_reset = devm_gpiod_get(dev, "touch-reset", GPIOD_ASIS);
	if (IS_ERR(ctx->touch_reset))
		return dev_err_probe(dev, PTR_ERR(ctx->touch_reset), "touch-reset unavailable\n");

	dsi_sec = of_graph_get_remote_node(dsi->dev.of_node, 1, -1);
	if (!dsi_sec)
		return dev_err_probe(dev, -ENODEV,
				     "Cannot find secondary DSI OF node\n");

	dev_info(dev, "Using Dual-DSI with OF node `%s`\n", dsi_sec->name);
	const struct mipi_dsi_device_info info = { .type = "ANA6707", .channel = 0 };

	dsi_sec_host = of_find_mipi_dsi_host_by_node(dsi_sec);
	of_node_put(dsi_sec);
	if (!dsi_sec_host)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "Cannot get secondary DSI host\n");

	ctx->dsi[1] = devm_mipi_dsi_device_register_full(dev, dsi_sec_host, &info);
	if (IS_ERR(ctx->dsi[1]))
		return dev_err_probe(dev, PTR_ERR(ctx->dsi[1]),
				     "Cannot register secondary DSI device\n");

	mipi_dsi_set_drvdata(ctx->dsi[1], ctx);

	ctx->dsi[0] = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = devm_backlight_device_register(
		dev, dev_name(dev), dev, dsi,
		&samsung_ana6707_bl_ops,
		&props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	ret = ana_verify_boot(ctx);
	if (ret)
		return dev_err_probe(dev, ret, "Boot supply validation failed\n");
	ctx->frame_nb.notifier_call = ana_frame_done;
	INIT_DELAYED_WORK(&ctx->unblank, ana_unblank);
	ret = devm_add_action_or_reset(dev, ana_cancel_unblank, ctx);
	if (ret)
		return ret;
	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret)
		return ret;

	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;

	ctx->dsc.slice_height = 32;
	/* One slice per encoder */
	ctx->dsc.slice_count = 1;
	ctx->dsc.slice_width = hdisplay / 2; /* 2 encoders */
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4; /* 4 fractional bits */
	ctx->dsc.block_pred_enable = true;

	for (i = ARRAY_SIZE(ctx->dsi) - 1; i >= 0; i--) {
		/* This panel only supports DSC; unconditionally enable it */
		ctx->dsi[i]->dsc = &ctx->dsc;

		ctx->dsi[i]->lanes = 4;
		ctx->dsi[i]->format = MIPI_DSI_FMT_RGB888;
		ctx->dsi[i]->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

		ret = devm_mipi_dsi_attach(dev, ctx->dsi[i]);
		if (ret < 0) {
			return dev_err_probe(dev, ret,
					     "Failed to attach to DSI%d\n", i);
		}
	}

	dev_dbg(dev, "pdx234-panel: ANA6707 dual DSI attached, 1644x3840 120/60 Hz\n");
	return 0;
}

static const struct of_device_id samsung_ana6707_of_match[] = {
	{ .compatible = "sony,pdx234-ana6707" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, samsung_ana6707_of_match);

static struct mipi_dsi_driver samsung_ana6707_driver = {
	.probe = samsung_ana6707_probe,
	.driver = {
		.name = "panel-samsung-ana6707",
		.of_match_table = samsung_ana6707_of_match,
	},
};
module_mipi_dsi_driver(samsung_ana6707_driver);

MODULE_AUTHOR("Marijn Suijten <marijn.suijten@somainline.org>");
MODULE_DESCRIPTION("DRM panel driver for Samsung ANA6707 Display-Driver-IC panels");
MODULE_LICENSE("GPL");
