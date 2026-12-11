// SPDX-License-Identifier: GPL-2.0-only
/*
 * Supercaps driver for embeddedTS legacy supervisors.
 * Copyright (C) 2024-2025 Technologic Systems, Inc. dba embeddedTS
 */

#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/kernel.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

/* Gen 1 TS-7100/TS-7180 supervisor registers and status bits. */
#define GEN1_SILO_STATUS		22
#define GEN1_SILO_FLAGS			23
#define GEN1_SILO_DEFAULT_DISABLED	BIT(0)
#define GEN1_SILO_DEFAULT_CURRENT	24
#define GEN1_SILO_CURRENT		26
#define GEN1_SILO_ENABLED		BIT(1)
#define GEN1_SILO_MET_MIN		BIT(2)
#define GEN1_SILO_CHARGING		BIT(3)
#define GEN1_SILO_MIN_CHARGE_CURRENT_UA	50000
#define GEN1_SILO_MAX_CHARGE_CURRENT_UA	900000

/* Gen 0 command values. */
#define GEN0_SILO_ENABLE_COMMAND		1
#define GEN0_SILO_DISABLE_COMMAND		0

struct ts_supervisor_silo_info {
	const struct power_supply_desc *desc;
	int min_charge_mv;
	int max_charge_mv;
};

struct supervisor_silo {
	struct mutex settings_lock;
	int last_behaviour;
	struct regmap *map;
	struct i2c_client *client;
	struct gpio_desc *power_fail;
	int last_capacity;
	int last_status;
	struct iio_channel *voltage;
	struct power_supply *psy;
	struct delayed_work work;
	int min_charge_mv;
	int max_charge_mv;
};

static int silo_capacity(int mv, int min_mv, int max_mv)
{
	if (mv <= min_mv)
		return 0;
	if (mv >= max_mv)
		return 100;
	return (mv - min_mv) * 100 / (max_mv - min_mv);
}

static int gen1_read_word(struct supervisor_silo *s, unsigned int reg,
			  unsigned int *value)
{
	u8 bytes[2];
	int ret;

	ret = regmap_bulk_read(s->map, reg, bytes, sizeof(bytes));
	if (!ret)
		*value = (bytes[0] << 8) | bytes[1];
	return ret;
}

static int silo_charge_behaviour(struct supervisor_silo *s)
{
	unsigned int status;
	int ret;

	if (!s->map)
		return READ_ONCE(s->last_behaviour);

	ret = regmap_read(s->map, GEN1_SILO_STATUS, &status);
	if (ret)
		return ret;
	if (status & GEN1_SILO_ENABLED)
		return POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
	return POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
}

static int silo_voltage_mv(struct supervisor_silo *s, int *mv)
{
	int behaviour;

	guard(mutex)(&s->settings_lock);
	behaviour = silo_charge_behaviour(s);
	if (behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE)
		return -ENODATA;
	if (behaviour < 0 && behaviour != -ENODATA)
		return behaviour;
	return iio_read_channel_processed(s->voltage, mv);
}

static int silo_get(struct power_supply *psy, enum power_supply_property prop,
		    union power_supply_propval *val)
{
	struct supervisor_silo *s = power_supply_get_drvdata(psy);
	unsigned int value;
	int voltage_mv;
	int ret;

	switch (prop) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = gpiod_get_value_cansleep(s->power_fail);
		if (ret < 0)
			return ret;
		val->intval = !ret;
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		ret = gpiod_get_value_cansleep(s->power_fail);
		if (ret < 0)
			return ret;
		if (ret) {
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		} else if (!s->map) {
			val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
		} else {
			ret = regmap_read(s->map, GEN1_SILO_STATUS, &value);
			if (ret)
				return ret;
			if ((value & GEN1_SILO_ENABLED) && (value & GEN1_SILO_CHARGING))
				val->intval = POWER_SUPPLY_STATUS_CHARGING;
			else
				val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		}
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = silo_voltage_mv(s, &voltage_mv);
		if (ret)
			return ret;
		val->intval = voltage_mv * 1000;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = silo_voltage_mv(s, &voltage_mv);
		if (ret)
			return ret;
		val->intval = silo_capacity(voltage_mv, s->min_charge_mv, s->max_charge_mv);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = gen1_read_word(s, GEN1_SILO_CURRENT, &value);
		if (!ret)
			val->intval = value * 1000;
		return ret;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = GEN1_SILO_MAX_CHARGE_CURRENT_UA;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		ret = silo_charge_behaviour(s);
		if (ret < 0)
			return ret;
		val->intval = ret;
		return 0;
	default:
		return -EINVAL;
	}
}

static int gen1_set(struct power_supply *psy, enum power_supply_property prop,
		    const union power_supply_propval *val)
{
	struct supervisor_silo *s = power_supply_get_drvdata(psy);
	unsigned int value, saved;
	u8 bytes[2];
	int ret;

	guard(mutex)(&s->settings_lock);

	switch (prop) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		if (val->intval < GEN1_SILO_MIN_CHARGE_CURRENT_UA ||
		    val->intval > GEN1_SILO_MAX_CHARGE_CURRENT_UA || val->intval % 1000)
			return -EINVAL;
		value = val->intval / 1000;
		bytes[0] = value >> 8;
		bytes[1] = value;
		ret = gen1_read_word(s, GEN1_SILO_DEFAULT_CURRENT, &saved);
		if (ret)
			return ret;
		if (saved != value) {
			ret = regmap_bulk_write(s->map, GEN1_SILO_DEFAULT_CURRENT,
						bytes, sizeof(bytes));
			if (ret)
				return ret;
		}
		ret = regmap_bulk_write(s->map, GEN1_SILO_CURRENT, bytes, sizeof(bytes));
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		if (val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO &&
		    val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE)
			return -EINVAL;
		value = val->intval == POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO ? GEN1_SILO_ENABLED : 0;
		ret = regmap_update_bits(s->map, GEN1_SILO_FLAGS, GEN1_SILO_DEFAULT_DISABLED,
					 value ? 0 : GEN1_SILO_DEFAULT_DISABLED);
		if (ret)
			return ret;
		ret = regmap_update_bits(s->map, GEN1_SILO_STATUS,
					 GEN1_SILO_ENABLED | GEN1_SILO_MET_MIN, value);
		break;
	default:
		return -EINVAL;
	}
	if (!ret) {
		power_supply_changed(psy);
		mod_delayed_work(system_wq, &s->work, 0);
	}
	return ret;
}

static int gen1_writable(struct power_supply *psy, enum power_supply_property prop)
{
	return prop == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR ||
		prop == POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT;
}

static enum power_supply_property gen1_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
};

static const struct power_supply_desc gen1_desc = {
	.name = "silo",
	.type = POWER_SUPPLY_TYPE_UPS,
	.properties = gen1_props,
	.num_properties = ARRAY_SIZE(gen1_props),
	.get_property = silo_get,
	.set_property = gen1_set,
	.property_is_writeable = gen1_writable,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
		BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
};

static int gen0_set(struct power_supply *psy, enum power_supply_property prop,
		     const union power_supply_propval *val)
{
	struct supervisor_silo *s = power_supply_get_drvdata(psy);
	u8 command;
	int ret;

	if (prop != POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR)
		return -EINVAL;
	if (val->intval == POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO)
		command = GEN0_SILO_ENABLE_COMMAND;
	else if (val->intval == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE)
		command = GEN0_SILO_DISABLE_COMMAND;
	else
		return -EINVAL;
	/* On TS-4100, either command also clears push-switch reset enable. */
	guard(mutex)(&s->settings_lock);
	ret = i2c_master_send(s->client, &command, 1);
	if (ret < 0)
		return ret;
	if (ret != 1)
		return -EIO;
	WRITE_ONCE(s->last_behaviour, val->intval);
	power_supply_changed(psy);
	mod_delayed_work(system_wq, &s->work, 0);
	return 0;
}

static int gen0_writable(struct power_supply *psy, enum power_supply_property prop)
{
	return prop == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR;
}

static enum power_supply_property gen0_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
};

static const struct power_supply_desc gen0_desc = {
	.name = "silo",
	.type = POWER_SUPPLY_TYPE_UPS,
	.properties = gen0_props,
	.num_properties = ARRAY_SIZE(gen0_props),
	.get_property = silo_get,
	.set_property = gen0_set,
	.property_is_writeable = gen0_writable,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
		BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
	.no_thermal = true,
};

static void silo_monitor(struct work_struct *work)
{
	struct supervisor_silo *s = container_of(to_delayed_work(work),
						 struct supervisor_silo, work);
	union power_supply_propval capacity, status;
	int ret;

	ret = silo_get(s->psy, POWER_SUPPLY_PROP_CAPACITY, &capacity);
	if (ret == -ENODATA)
		return;
	if (ret ||
	    silo_get(s->psy, POWER_SUPPLY_PROP_STATUS, &status))
		goto retry;

	if (s->last_capacity != capacity.intval || s->last_status != status.intval) {
		s->last_capacity = capacity.intval;
		s->last_status = status.intval;
		power_supply_changed(s->psy);
	}
	if (status.intval != POWER_SUPPLY_STATUS_DISCHARGING &&
	    status.intval != POWER_SUPPLY_STATUS_CHARGING && capacity.intval == 100)
		return;
retry:
	schedule_delayed_work(&s->work, HZ);
}

static void silo_cancel(void *arg)
{
	struct supervisor_silo *s = arg;

	disable_delayed_work_sync(&s->work);
}

static irqreturn_t silo_power_edge(int irq, void *arg)
{
	struct supervisor_silo *s = arg;

	power_supply_changed(s->psy);
	mod_delayed_work(system_wq, &s->work, 0);
	return IRQ_HANDLED;
}

static const struct ts_supervisor_silo_info gen0_silo_info = {
	.desc = &gen0_desc,
	.min_charge_mv = 3600,
	.max_charge_mv = 4800,
};

static const struct ts_supervisor_silo_info gen1_silo_info = {
	.desc = &gen1_desc,
	.min_charge_mv = 3680,
	.max_charge_mv = 4800,
};

static enum power_supply_property ts7680_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
};

static const struct power_supply_desc ts7680_desc = {
	.name = "silo",
	.type = POWER_SUPPLY_TYPE_UPS,
	.properties = ts7680_props,
	.num_properties = ARRAY_SIZE(ts7680_props),
	.get_property = silo_get,
	.no_thermal = true,
};

static const struct ts_supervisor_silo_info ts7680_silo_info = {
	.desc = &ts7680_desc,
	.min_charge_mv = 2500,
	.max_charge_mv = 4800,
};

static const struct ts_supervisor_silo_info ts7990_silo_info = {
	.desc = &gen0_desc,
	.max_charge_mv = 12000,
};

static int ts_supervisor_silo_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct ts_supervisor_silo_info *info = device_get_match_data(dev);
	struct power_supply_config cfg = {};
	struct supervisor_silo *s;
	int irq, ret;

	if (!info)
		return -ENODEV;
	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	if (info->desc == &gen1_desc) {
		s->map = dev_get_regmap(dev->parent, NULL);
		if (!s->map)
			return -ENODEV;
	} else {
		s->client = to_i2c_client(dev->parent);
	}
	s->min_charge_mv = info->min_charge_mv;
	s->max_charge_mv = info->max_charge_mv;
	mutex_init(&s->settings_lock);
	s->last_behaviour = -ENODATA;
	s->last_capacity = -1;
	s->voltage = devm_iio_channel_get(dev, "supercap");
	if (IS_ERR(s->voltage))
		return dev_err_probe(dev, PTR_ERR(s->voltage), "supercap IIO channel\n");
	s->power_fail = devm_gpiod_get(dev, "power-fail", GPIOD_IN);
	if (IS_ERR(s->power_fail))
		return dev_err_probe(dev, PTR_ERR(s->power_fail), "power-fail GPIO\n");
	irq = gpiod_to_irq(s->power_fail);
	if (irq < 0)
		return dev_err_probe(dev, irq, "power-fail IRQ\n");

	INIT_DELAYED_WORK(&s->work, silo_monitor);
	cfg.drv_data = s;
	s->psy = devm_power_supply_register(dev, info->desc, &cfg);
	if (IS_ERR(s->psy))
		return PTR_ERR(s->psy);
	ret = devm_add_action_or_reset(dev, silo_cancel, s);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(dev, irq, NULL, silo_power_edge,
					IRQF_ONESHOT | IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
					dev_name(dev), s);
	if (ret)
		return dev_err_probe(dev, ret, "power-fail IRQ\n");
	schedule_delayed_work(&s->work, 0);
	return 0;
}

static const struct of_device_id ts_supervisor_silo_of_match[] = {
	{
		.compatible = "technologic,ts7100-silo",
		.data = &gen1_silo_info,
	},
	{
		.compatible = "technologic,ts-supervisor-gen0-silo",
		.data = &gen0_silo_info,
	},
	{
		.compatible = "technologic,ts7680-silo",
		.data = &ts7680_silo_info,
	},
	{
		.compatible = "technologic,ts7990-silo",
		.data = &ts7990_silo_info,
	},
	{}
};
MODULE_DEVICE_TABLE(of, ts_supervisor_silo_of_match);

static struct platform_driver ts_supervisor_silo_driver = {
	.driver = {
		.name = "ts-supervisor-silo",
		.of_match_table = ts_supervisor_silo_of_match,
	},
	.probe = ts_supervisor_silo_probe,
};
module_platform_driver(ts_supervisor_silo_driver);

MODULE_DESCRIPTION("embeddedTS legacy supervisor SILO driver");
MODULE_AUTHOR("Lionel D. Hummel <lionel@embeddedTS.com>");
MODULE_LICENSE("GPL");
