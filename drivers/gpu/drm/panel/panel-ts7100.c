// SPDX-License-Identifier: GPL-2.0-only
/*
 * embeddedTS TS-7100 FPGA-controlled Tianma TM028HBHG55-00 display
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/media-bus-format.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_connector.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct ts7100_panel {
	struct drm_panel panel;
	struct regulator *power;
	struct gpio_desc *rgb_select;
	bool rgb_selected;
};

static inline struct ts7100_panel *to_ts7100_panel(struct drm_panel *panel)
{
	return container_of(panel, struct ts7100_panel, panel);
}

static int ts7100_prepare(struct drm_panel *panel)
{
	return regulator_enable(to_ts7100_panel(panel)->power);
}

static int ts7100_unprepare(struct drm_panel *panel)
{
	return regulator_disable(to_ts7100_panel(panel)->power);
}

static int ts7100_enable(struct drm_panel *panel)
{
	struct ts7100_panel *ctx = to_ts7100_panel(panel);

	if (ctx->rgb_selected)
		return 0;

	/*
	 * The FPGA displays a splash from panel memory until asked to
	 * switch the ST7789VI to parallel RGB. Allow two frame periods
	 * at 70 Hz for LCDIF to settle. The FPGA latches this until reset.
	 */
	msleep(30);
	gpiod_set_value_cansleep(ctx->rgb_select, 1);
	ctx->rgb_selected = true;

	return 0;
}

static const struct drm_display_mode ts7100_mode = {
	.clock = 7000,
	.hdisplay = 240,
	.hsync_start = 240 + 38,
	.hsync_end = 240 + 38 + 10,
	.htotal = 240 + 38 + 10 + 10,
	.vdisplay = 320,
	.vsync_start = 320 + 8,
	.vsync_end = 320 + 8 + 4,
	.vtotal = 320 + 8 + 4 + 4,
	.flags = DRM_MODE_FLAG_NHSYNC | DRM_MODE_FLAG_NVSYNC,
	.type = DRM_MODE_TYPE_DRIVER,
	.width_mm = 43,
	.height_mm = 58,
};

static int ts7100_get_modes(struct drm_panel *panel,
			    struct drm_connector *connector)
{
	struct drm_display_info *info = &connector->display_info;
	/* Only the six most significant bits of each LCDIF byte are wired. */
	static const u32 bus_format = MEDIA_BUS_FMT_RGB888_1X24;
	int ret;

	ret = drm_display_info_set_bus_formats(info, &bus_format, 1);
	if (ret)
		return ret;

	info->bpc = 6;
	info->bus_flags = DRM_BUS_FLAG_DE_HIGH;

	return drm_connector_helper_get_modes_fixed(connector, &ts7100_mode);
}

static const struct drm_panel_funcs ts7100_funcs = {
	.prepare = ts7100_prepare,
	.enable = ts7100_enable,
	.unprepare = ts7100_unprepare,
	.get_modes = ts7100_get_modes,
};

static int ts7100_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ts7100_panel *ctx;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->power = devm_regulator_get(dev, "power");
	if (IS_ERR(ctx->power))
		return dev_err_probe(dev, PTR_ERR(ctx->power),
				     "failed to get panel supply\n");

	ctx->rgb_select = devm_gpiod_get(dev, "rgb-select", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->rgb_select))
		return dev_err_probe(dev, PTR_ERR(ctx->rgb_select),
				     "failed to get RGB select GPIO\n");

	platform_set_drvdata(pdev, ctx);
	drm_panel_init(&ctx->panel, dev, &ts7100_funcs, DRM_MODE_CONNECTOR_DPI);
	drm_panel_add(&ctx->panel);

	return 0;
}

static void ts7100_remove(struct platform_device *pdev)
{
	struct ts7100_panel *ctx = platform_get_drvdata(pdev);

	drm_panel_remove(&ctx->panel);
	if (ctx->panel.enabled)
		drm_panel_disable(&ctx->panel);
	if (ctx->panel.prepared)
		drm_panel_unprepare(&ctx->panel);
}

static const struct of_device_id ts7100_of_match[] = {
	{ .compatible = "technologic,ts7100-panel" },
	{ }
};
MODULE_DEVICE_TABLE(of, ts7100_of_match);

static struct platform_driver ts7100_driver = {
	.probe = ts7100_probe,
	.remove_new = ts7100_remove,
	.driver = {
		.name = "panel-ts7100",
		.of_match_table = ts7100_of_match,
	},
};
module_platform_driver(ts7100_driver);

MODULE_DESCRIPTION("embeddedTS TS-7100 LCD panel");
MODULE_LICENSE("GPL");
