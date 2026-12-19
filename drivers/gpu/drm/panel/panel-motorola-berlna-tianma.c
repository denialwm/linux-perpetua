// SPDX-License-Identifier: GPL-2.0-only
/*
 * Tianma NT36672E DSC video panel of the Motorola Edge (2021), berlna.
 *
 * Its command tables (panel-motorola-berlna-tianma-cmds.h) are the stock
 * panel's ON and OFF sequences, as the phone's bootloader and Android send
 * them.
 *
 * Ownership policy:
 *  - ABL leaves the panel running. If the DSI host kept ABL's video stream
 *    (mipi_dsi_host.boot_stream), the first prepare touches nothing.
 *  - If the stream was stopped, the panel restarts on the stock reset pulse,
 *    ON table and PPS, with its bias still as ABL left it.
 *  - A lit panel's rails are counted at probe, as already on: every later
 *    disable matches an enable of ours.
 *  - Without avdd/avee supplies the driver never owns bias: it holds VDDI on
 *    for its whole life, never drops it and refuses a cold start.
 *  - Rails still held when the driver lets go of the device (a failed probe,
 *    including -EPROBE_DEFER, or remove) are parked: they stay enabled with
 *    their handles, and the next probe of the same device adopts them. A
 *    probe failure never drops VDDI under live bias, and repeated probes hold
 *    one enable, never one more per attempt.
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#include "panel-motorola-berlna-tianma.h"
#include "panel-motorola-berlna-tianma-cmds.h"

static_assert(ARRAY_SIZE(on_table) == TM_ON_COUNT);
static_assert(ARRAY_SIZE(off_table) == TM_OFF_COUNT);

struct tianma {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct regulator *vddi, *avdd, *avee;	/* avdd/avee NULL: inherited */
	struct gpio_desc *reset;
	bool lit;	/* running as ABL left it, until the first prepare */
	bool powered;	/* our enables of vddi (and avdd/avee if owned) held */
};

/*
 * Rails parked by an earlier binding of @dev, still enabled when @powered.
 * berlna has one panel; a different device never adopts them.
 */
static DEFINE_MUTEX(tianma_park_lock);
static struct {
	struct device *dev;
	struct regulator *vddi, *avdd, *avee;
	bool powered;
} tianma_parked;

/* Adopt what an earlier binding of @dev left: returns true if it did. */
static bool tianma_adopt(struct tianma *t, struct device *dev)
{
	bool found;

	mutex_lock(&tianma_park_lock);
	found = tianma_parked.dev == dev;
	if (found) {
		t->vddi = tianma_parked.vddi;
		t->avdd = tianma_parked.avdd;
		t->avee = tianma_parked.avee;
		t->powered = tianma_parked.powered;
		tianma_parked.dev = NULL;
	}
	mutex_unlock(&tianma_park_lock);
	return found;
}

/*
 * Let go of the rails. Enabled ones are parked untouched for the next probe;
 * handles without an enable of ours are simply put.
 */
static void tianma_release(struct tianma *t, struct device *dev)
{
	if (t->powered) {
		mutex_lock(&tianma_park_lock);
		WARN_ON(tianma_parked.dev);
		tianma_parked.dev = dev;
		tianma_parked.vddi = t->vddi;
		tianma_parked.avdd = t->avdd;
		tianma_parked.avee = t->avee;
		tianma_parked.powered = true;
		mutex_unlock(&tianma_park_lock);
		dev_warn(dev, "rails stay enabled and parked for the next probe\n");
	} else {
		regulator_put(t->avee);
		regulator_put(t->avdd);
		regulator_put(t->vddi);
	}
	t->vddi = t->avdd = t->avee = NULL;
	t->powered = false;
}

/* Fresh handles; on error nothing is held. avdd/avee NULL: inherited bias. */
static int tianma_get_rails(struct tianma *t, struct device *dev)
{
	int ret;

	t->vddi = regulator_get(dev, "vddi");
	if (IS_ERR(t->vddi)) {
		ret = PTR_ERR(t->vddi);
		t->vddi = NULL;
		return dev_err_probe(dev, ret, "no vddi supply\n");
	}
	t->avdd = regulator_get_optional(dev, "avdd");
	t->avee = regulator_get_optional(dev, "avee");
	if (PTR_ERR(t->avdd) == -ENODEV && PTR_ERR(t->avee) == -ENODEV) {
		t->avdd = t->avee = NULL;
		return 0;
	}
	if (!IS_ERR(t->avdd) && !IS_ERR(t->avee))
		return 0;
	ret = IS_ERR(t->avdd) ? PTR_ERR(t->avdd) : PTR_ERR(t->avee);
	if (!IS_ERR(t->avdd))
		regulator_put(t->avdd);
	if (!IS_ERR(t->avee))
		regulator_put(t->avee);
	regulator_put(t->vddi);
	t->vddi = t->avdd = t->avee = NULL;
	/* One of a pair is never driven alone. */
	return dev_err_probe(dev, ret == -ENODEV ? -EINVAL : ret,
			     "avdd and avee must come together\n");
}

static struct tianma *to_tianma(struct drm_panel *panel)
{
	return container_of(panel, struct tianma, panel);
}

/*
 * As mipi_dsi_device_transfer(), but with the stock data type: the stock
 * tables send generic long writes (0x29) even for two-byte payloads, which
 * mipi_dsi_generic_write() would turn into short 0x23 packets.
 */
static void tianma_send(struct mipi_dsi_multi_context *ctx,
			const struct packet *table, unsigned int count)
{
	const struct mipi_dsi_host_ops *ops = ctx->dsi->host->ops;
	unsigned int i;
	ssize_t ret;

	for (i = 0; i < count && !ctx->accum_err; i++) {
		const struct packet *p = &table[i];
		struct mipi_dsi_msg msg = {
			.channel = ctx->dsi->channel,
			.type = p->type,
			.tx_len = p->length,
			.tx_buf = p->payload,
			.flags = MIPI_DSI_MSG_USE_LPM,
		};

		ret = ops && ops->transfer ? ops->transfer(ctx->dsi->host, &msg) : -EOPNOTSUPP;
		if (ret < 0) {
			ctx->accum_err = ret;
			dev_err(&ctx->dsi->dev, "packet %u (type %#x) failed: %zd\n",
				i, p->type, ret);
			return;
		}
		if (p->wait_ms)	/* msleep(0) would still sleep a jiffy */
			mipi_dsi_msleep(ctx, p->wait_ms);
	}
}

/* Count the rails on. Stock cold order: VDDI, 20 ms, LDO, NCP, 20 ms. */
static int tianma_power_on(struct tianma *t, bool cold)
{
	int ret;

	ret = regulator_enable(t->vddi);
	if (ret)
		return ret;
	if (!t->avdd)
		goto done;
	if (cold)
		msleep(20);
	ret = regulator_enable(t->avdd);
	if (ret)
		goto err_vddi;
	ret = regulator_enable(t->avee);
	if (ret)
		goto err_avdd;
	if (cold)
		msleep(20);
done:
	t->powered = true;
	return 0;

err_avdd:
	regulator_disable(t->avdd);
err_vddi:
	regulator_disable(t->vddi);
	return ret;
}

/* Only for owned bias: drop NCP, LDO, then VDDI. */
static void tianma_power_off(struct tianma *t)
{
	regulator_disable(t->avee);
	regulator_disable(t->avdd);
	regulator_disable(t->vddi);
	t->powered = false;
}

static int tianma_prepare(struct drm_panel *panel)
{
	struct tianma *t = to_tianma(panel);
	struct mipi_dsi_multi_context ctx = { .dsi = t->dsi };
	struct drm_dsc_picture_parameter_set pps;
	bool owned = false;

	if (t->lit) {
		t->lit = false;
		/* The host kept ABL's stream: the panel shows it as it is. */
		if (t->dsi->host->boot_stream)
			return 0;
	} else if (!t->powered) {
		/* Only reachable with owned bias: probe refuses otherwise. */
		int ret = tianma_power_on(t, true);

		if (ret)
			return ret;
		owned = true;
	}

	/* Stock raw levels: high 10 ms, low 2 ms, high 10 ms. */
	gpiod_set_value_cansleep(t->reset, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(t->reset, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(t->reset, 0);
	usleep_range(10000, 11000);

	tianma_send(&ctx, on_table, ARRAY_SIZE(on_table));
	/* Stock sends PPS after the ON table, before video. No 0x07 command. */
	drm_dsc_pps_payload_pack(&pps, &t->dsc);
	mipi_dsi_picture_parameter_set_multi(&ctx, &pps);
	if (ctx.accum_err) {
		/*
		 * No retry and no inferred recovery. Owned bias goes down in
		 * stock order; inherited bias and VDDI stay as they are.
		 */
		if (owned) {
			gpiod_set_value_cansleep(t->reset, 1);
			tianma_power_off(t);
		}
		return ctx.accum_err;
	}
	return 0;
}

static int tianma_unprepare(struct drm_panel *panel)
{
	struct tianma *t = to_tianma(panel);
	struct mipi_dsi_multi_context ctx = { .dsi = t->dsi };

	/* Display off, 16 ms, sleep in, 70 ms. */
	tianma_send(&ctx, off_table, ARRAY_SIZE(off_table));
	if (!t->avdd)
		/* Asleep, out of reset, bias and VDDI held as ABL left them. */
		return ctx.accum_err;
	if (ctx.accum_err)
		/* Not known to be asleep: keep it powered rather than guess. */
		return ctx.accum_err;
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(t->reset, 1);
	tianma_power_off(t);
	return 0;
}

static const struct drm_display_mode tianma_mode = {
	.clock = TM_CLOCK_KHZ,
	.hdisplay = TM_W,
	.hsync_start = TM_W + TM_HFP,
	.hsync_end = TM_W + TM_HFP + TM_HSW,
	.htotal = TM_HTOTAL,
	.vdisplay = TM_H,
	.vsync_start = TM_H + TM_VFP,
	.vsync_end = TM_H + TM_VFP + TM_VSW,
	.vtotal = TM_VTOTAL,
	.width_mm = TM_WIDTH_MM,
	.height_mm = TM_HEIGHT_MM,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int tianma_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &tianma_mode);
}

static const struct drm_panel_funcs tianma_funcs = {
	.prepare = tianma_prepare,
	.unprepare = tianma_unprepare,
	.get_modes = tianma_get_modes,
};

static int tianma_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct tianma *t;
	int ret;

	t = devm_drm_panel_alloc(dev, struct tianma, panel, &tianma_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(t))
		return PTR_ERR(t);
	t->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, t);

	if (!tianma_adopt(t, dev)) {
		ret = tianma_get_rails(t, dev);
		if (ret)
			return ret;
	}

	/* Leave the line as ABL left it until we know the panel's state. */
	t->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(t->reset)) {
		ret = dev_err_probe(dev, PTR_ERR(t->reset), "no reset gpio\n");
		goto err_release;
	}
	t->lit = gpiod_get_direction(t->reset) == GPIO_LINE_DIRECTION_OUT &&
		 !gpiod_get_value_cansleep(t->reset);

	if (!t->avdd && !t->lit && !t->powered) {
		ret = dev_err_probe(dev, -ENODEV, "cold start needs the bias supplies\n");
		goto err_release;
	}
	if (t->lit && !t->powered) {
		/*
		 * Already on: count them without delays. Without bias supplies
		 * this VDDI enable is never dropped.
		 */
		ret = tianma_power_on(t, false);
		if (ret) {
			dev_err_probe(dev, ret, "cannot hold the lit panel's rails\n");
			goto err_release;
		}
	}
	ret = gpiod_direction_output(t->reset, !t->lit);
	if (ret)
		goto err_release;

	dsi->lanes = TM_LANES;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_MODE_LPM | MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT;

	/* DSC 1.1, 8 bpc, 8 bpp, two 540x20 slices; the host fills the RC set. */
	t->dsc.dsc_version_major = 1;
	t->dsc.dsc_version_minor = 1;
	t->dsc.pic_width = TM_W;
	t->dsc.pic_height = TM_H;
	t->dsc.slice_width = TM_SLICE_W;
	t->dsc.slice_height = TM_SLICE_H;
	t->dsc.slice_count = TM_W / TM_SLICE_W;
	t->dsc.bits_per_component = TM_BPC;
	t->dsc.bits_per_pixel = TM_BPP_X16;
	t->dsc.block_pred_enable = true;
	dsi->dsc = &t->dsc;

	/* The host must be in LP-11 before the ON table goes out. */
	t->panel.prepare_prev_first = true;

	/* The WLED backlight goes dark whenever the panel is disabled. */
	ret = drm_panel_of_backlight(&t->panel);
	if (ret) {
		dev_err_probe(dev, ret, "cannot get the backlight\n");
		goto err_release;
	}

	drm_panel_add(&t->panel);
	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&t->panel);
		dev_err_probe(dev, ret, "cannot attach to DSI host\n");
		goto err_release;
	}
	return 0;

err_release:
	/*
	 * Nothing is dropped here: a lit panel's rails (VDDI, and bias if
	 * owned) stay enabled, parked for the next probe. Dropping VDDI could
	 * leave a biased panel without I/O supply.
	 */
	tianma_release(t, dev);
	return ret;
}

static void tianma_remove(struct mipi_dsi_device *dsi)
{
	struct tianma *t = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&t->panel);
	/*
	 * Rails still enabled (always VDDI with inherited bias; owned ones if
	 * never unprepared) are parked, not dropped and not put while enabled.
	 */
	tianma_release(t, &dsi->dev);
}

static const struct of_device_id tianma_of_match[] = {
	{ .compatible = "motorola,berlna-tianma-nt36672e" },
	{ }
};
MODULE_DEVICE_TABLE(of, tianma_of_match);

static struct mipi_dsi_driver tianma_driver = {
	.probe = tianma_probe,
	.remove = tianma_remove,
	.driver = {
		.name = "panel-motorola-berlna-tianma",
		.of_match_table = tianma_of_match,
	},
};
module_mipi_dsi_driver(tianma_driver);

MODULE_DESCRIPTION("Motorola edge 2021 (berlna) Tianma NT36672E DSC panel");
MODULE_LICENSE("GPL");
