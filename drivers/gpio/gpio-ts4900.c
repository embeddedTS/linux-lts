// SPDX-License-Identifier: GPL-2.0
/*
 * Digital I/O driver for Technologic Systems I2C FPGA Core
 *
 * Copyright (C) 2015, 2018 Technologic Systems
 * Copyright (C) 2016 Savoir-Faire Linux
 */

#include <linux/gpio/driver.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define DEFAULT_PIN_NUMBER	32
/*
 * Register bits used by the GPIO device
 * Some boards, such as TS-7970 do not have a separate input bit
 */
#define TS4900_GPIO_OE		0x01
#define TS4900_GPIO_OUT		0x02
#define TS4900_GPIO_IN		0x04

struct ts4900_input_exception {
	u16 offset;
	u16 reg;
	u8 mask;
};

struct ts4900_gpio_data {
	unsigned int input_bit;
	const struct ts4900_input_exception *exceptions;
	unsigned int num_exceptions;
};

static const struct ts4900_gpio_data ts4900_data = {
	.input_bit = TS4900_GPIO_IN,
};

static const struct ts4900_input_exception ts7970_input_exceptions[] = {
	{ .offset = 15, .reg = 15, .mask = BIT(2) }, /* BT_RTS */
	{ .offset = 31, .reg = 31, .mask = BIT(2) }, /* Push switch */
};

static const struct ts4900_gpio_data ts7970_data = {
	.input_bit = TS4900_GPIO_OUT,
	.exceptions = ts7970_input_exceptions,
	.num_exceptions = ARRAY_SIZE(ts7970_input_exceptions),
};

static const struct ts4900_input_exception ts7990_input_exceptions[] = {
	{ .offset = 15, .reg = 15, .mask = BIT(2) }, /* BT_RTS */
};

static const struct ts4900_gpio_data ts7990_data = {
	.input_bit = TS4900_GPIO_OUT,
	.exceptions = ts7990_input_exceptions,
	.num_exceptions = ARRAY_SIZE(ts7990_input_exceptions),
};

static const struct ts4900_input_exception ts7680_input_exceptions[] = {
	{ .offset = 15, .reg = 14, .mask = BIT(0) }, /* DIO_0 */
	{ .offset = 16, .reg = 14, .mask = BIT(1) }, /* DIO_1 */
	{ .offset = 17, .reg = 14, .mask = BIT(2) }, /* DIO_2 */
};

static const struct ts4900_gpio_data ts7680_data = {
	.input_bit = TS4900_GPIO_OUT,
	.exceptions = ts7680_input_exceptions,
	.num_exceptions = ARRAY_SIZE(ts7680_input_exceptions),
};

struct ts4900_gpio_priv {
	struct regmap *regmap;
	struct gpio_chip gpio_chip;
	const struct ts4900_gpio_data *data;
};

static int ts4900_gpio_get_direction(struct gpio_chip *chip,
				     unsigned int offset)
{
	struct ts4900_gpio_priv *priv = gpiochip_get_data(chip);
	unsigned int reg;
	int ret;

	ret = regmap_read(priv->regmap, offset, &reg);
	if (ret)
		return ret;

	if (reg & TS4900_GPIO_OE)
		return GPIO_LINE_DIRECTION_OUT;

	return GPIO_LINE_DIRECTION_IN;
}

static int ts4900_gpio_direction_input(struct gpio_chip *chip,
				       unsigned int offset)
{
	struct ts4900_gpio_priv *priv = gpiochip_get_data(chip);

	/*
	 * Only clear the OE bit here, requires a RMW. Prevents a potential issue
	 * with OE and DAT getting to the physical pin at different times.
	 */
	return regmap_update_bits(priv->regmap, offset, TS4900_GPIO_OE, 0);
}

static int ts4900_gpio_direction_output(struct gpio_chip *chip,
					unsigned int offset, int value)
{
	struct ts4900_gpio_priv *priv = gpiochip_get_data(chip);
	unsigned int reg;
	int ret;

	/*
	 * If changing from an input to an output, we need to first set the
	 * GPIO's DAT bit to what is requested and then set the OE bit. This
	 * prevents a glitch that can occur on the IO line.
	 */
	ret = regmap_read(priv->regmap, offset, &reg);
	if (ret)
		return ret;

	if (!(reg & TS4900_GPIO_OE)) {
		if (value)
			reg = TS4900_GPIO_OUT;
		else
			reg &= ~TS4900_GPIO_OUT;

		ret = regmap_write(priv->regmap, offset, reg);
		if (ret)
			return ret;
	}

	if (value)
		ret = regmap_write(priv->regmap, offset, TS4900_GPIO_OE |
							 TS4900_GPIO_OUT);
	else
		ret = regmap_write(priv->regmap, offset, TS4900_GPIO_OE);

	return ret;
}

static int ts4900_gpio_get(struct gpio_chip *chip, unsigned int offset)
{
	struct ts4900_gpio_priv *priv = gpiochip_get_data(chip);
	const struct ts4900_gpio_data *data = priv->data;
	unsigned int mask = data->input_bit;
	unsigned int reg, i;
	int ret;

	for (i = 0; i < data->num_exceptions; i++) {
		const struct ts4900_input_exception *entry = &data->exceptions[i];

		if (entry->offset == offset) {
			offset = entry->reg;
			mask = entry->mask;
			break;
		}
	}

	ret = regmap_read(priv->regmap, offset, &reg);
	if (ret)
		return ret;

	return !!(reg & mask);
}

static int ts4900_gpio_set(struct gpio_chip *chip, unsigned int offset,
			   int value)
{
	struct ts4900_gpio_priv *priv = gpiochip_get_data(chip);
	unsigned int val = value ? TS4900_GPIO_OUT : 0;

	if (priv->data->input_bit == TS4900_GPIO_OUT)
		return regmap_write_bits(priv->regmap, offset, TS4900_GPIO_OUT, val);

	return regmap_update_bits(priv->regmap, offset, TS4900_GPIO_OUT, val);
}

static const struct regmap_config ts4900_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
};

static const struct gpio_chip template_chip = {
	.label			= "ts4900-gpio",
	.owner			= THIS_MODULE,
	.get_direction		= ts4900_gpio_get_direction,
	.direction_input	= ts4900_gpio_direction_input,
	.direction_output	= ts4900_gpio_direction_output,
	.get			= ts4900_gpio_get,
	.set			= ts4900_gpio_set,
	.base			= -1,
	.can_sleep		= true,
};

static const struct of_device_id ts4900_gpio_of_match_table[] = {
	{
		.compatible = "technologic,ts4900-gpio",
		.data = &ts4900_data,
	}, {
		.compatible = "technologic,ts7970-gpio",
		.data = &ts7970_data,
	}, {
		.compatible = "technologic,ts7990-gpio",
		.data = &ts7990_data,
	}, {
		.compatible = "technologic,ts7680-gpio",
		.data = &ts7680_data,
	},
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, ts4900_gpio_of_match_table);

static int ts4900_gpio_probe(struct i2c_client *client)
{
	struct ts4900_gpio_priv *priv;
	u32 ngpio;
	u32 base;
	int ret;

	if (device_property_read_u32(&client->dev, "ngpios", &ngpio))
		ngpio = DEFAULT_PIN_NUMBER;

	if (of_property_read_u32(client->dev.of_node, "base", &base))
		base = -1;

	priv = devm_kzalloc(&client->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->gpio_chip = template_chip;
	priv->gpio_chip.label = dev_name(&client->dev);
	priv->gpio_chip.ngpio = ngpio;
	priv->gpio_chip.base = base;
	priv->gpio_chip.parent = &client->dev;
	priv->data = i2c_get_match_data(client);
	if (!priv->data)
		return -ENODEV;

	priv->regmap = devm_regmap_init_i2c(client, &ts4900_regmap_config);
	if (IS_ERR(priv->regmap)) {
		ret = PTR_ERR(priv->regmap);
		dev_err(&client->dev, "Failed to allocate register map: %d\n",
			ret);
		return ret;
	}

	ret = devm_gpiochip_add_data(&client->dev, &priv->gpio_chip, priv);
	if (ret < 0) {
		dev_err(&client->dev, "Unable to register gpiochip\n");
		return ret;
	}

	i2c_set_clientdata(client, priv);

	return 0;
}

static const struct i2c_device_id ts4900_gpio_id_table[] = {
	{ "ts4900-gpio", (kernel_ulong_t)&ts4900_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(i2c, ts4900_gpio_id_table);

static struct i2c_driver ts4900_gpio_driver = {
	.driver = {
		.name = "ts4900-gpio",
		.of_match_table = ts4900_gpio_of_match_table,
	},
	.probe = ts4900_gpio_probe,
	.id_table = ts4900_gpio_id_table,
};
module_i2c_driver(ts4900_gpio_driver);

MODULE_AUTHOR("Technologic Systems");
MODULE_DESCRIPTION("GPIO interface for Technologic Systems I2C-FPGA core");
MODULE_LICENSE("GPL");
