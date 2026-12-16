// SPDX-License-Identifier: GPL-2.0-only
/* embeddedTS supervisory microcontroller */
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/property.h>
#include <linux/regmap.h>

static const struct regmap_config ts_supervisor_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = 0xffff,
};

static int ts_supervisor_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	const struct regmap_config *config = device_get_match_data(dev);
	struct regmap *regmap;

	if (config) {
		regmap = devm_regmap_init_i2c(client, config);
		if (IS_ERR(regmap))
			return dev_err_probe(dev, PTR_ERR(regmap),
					     "failed to initialize regmap\n");
	}

	return devm_of_platform_populate(dev);
}

static const struct of_device_id ts_supervisor_of_match[] = {
	{ .compatible = "technologic,ts-supervisor-gen0" },
	{
		.compatible = "technologic,ts-supervisor-gen1",
		.data = &ts_supervisor_regmap_config,
	},
	{ }
};
MODULE_DEVICE_TABLE(of, ts_supervisor_of_match);

static struct i2c_driver ts_supervisor_driver = {
	.driver = {
		.name = "ts-supervisor",
		.of_match_table = ts_supervisor_of_match,
	},
	.probe = ts_supervisor_probe,
};
module_i2c_driver(ts_supervisor_driver);

MODULE_DESCRIPTION("embeddedTS supervisory microcontroller core");
MODULE_LICENSE("GPL");
