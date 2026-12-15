// SPDX-License-Identifier: GPL-2.0+
/*
 * embeddedTS supervisory microcontroller watchdog driver
 *
 * Copyright (C) 2017, 2023 Technologic Systems, Inc. dba embeddedTS
 *
 * Originally written for kernel 4.1, this has been updated with more
 * modern paradigms and does not behave quite the same as the original.
 */

#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/watchdog.h>

#define TS_DEFAULT_TIMEOUT 30

static bool nowayout = WATCHDOG_NOWAYOUT;
module_param(nowayout, bool, 0);
MODULE_PARM_DESC(nowayout, "Watchdog cannot be stopped once started default="
		__MODULE_STRING(WATCHDOG_NOWAYOUT) ")");

struct ts_wdt {
	struct i2c_client *client;
	struct watchdog_device wdd;
	bool gen1;
};

/*
 * Gen1: send the register address 0x0400 MSB first.
 * 0x0400-0x0403: little-endian timeout in 10 ms ticks (0 disables).
 * 0x0404: write bit 0 to load the timeout.
 */
static int ts_wdt_gen1_write(struct ts_wdt *ts_wdt, u32 ticks)
{
	u8 out[7] = {
		0x04, 0x00,
		ticks, ticks >> 8, ticks >> 16, ticks >> 24,
		BIT(0),
	};
	int ret;

	ret = i2c_master_send(ts_wdt->client, out, sizeof(out));
	if (ret < 0)
		return ret;
	if (ret != sizeof(out))
		return -EIO;
	return 0;
}

static int ts_wdt_write(struct ts_wdt *ts_wdt, unsigned int seconds)
{
	struct i2c_client *client = ts_wdt->client;
	u16 deciseconds;
	u8 out[3];
	int ret;

	if (ts_wdt->gen1)
		return ts_wdt_gen1_write(ts_wdt, seconds * 100);

	/*
	 * Gen0: command 0x00 followed by a big-endian 16-bit timeout
	 * in deciseconds. Values 0, 1 and 2 select 400 ms, 2.7 s and
	 * 10.8 s respectively. Value 3 disables the watchdog.
	 */
	deciseconds = seconds * 10;
	if (!seconds)
		deciseconds = 3;

	out[0] = 0;
	out[1] = deciseconds >> 8;
	out[2] = deciseconds;

	ret = i2c_master_send(client, out, sizeof(out));
	if (ret != sizeof(out)) {
		dev_err(&client->dev, "%s: write error, ret=%d\n",
			__func__, ret);
		if (ret < 0)
			return ret;
		return -EIO;
	}
	return 0;
}

static int ts_wdt_start(struct watchdog_device *wdd)
{
	struct ts_wdt *ts_wdt = watchdog_get_drvdata(wdd);

	return ts_wdt_write(ts_wdt, wdd->timeout);
}

static int ts_wdt_stop(struct watchdog_device *wdd)
{
	struct ts_wdt *ts_wdt = watchdog_get_drvdata(wdd);

	return ts_wdt_write(ts_wdt, 0);
}

static const struct watchdog_info ts_wdt_info = {
	.options	= WDIOF_SETTIMEOUT | WDIOF_KEEPALIVEPING |
				WDIOF_MAGICCLOSE,
	.identity	= "embeddedTS Micro Watchdog",
};

static const struct watchdog_ops ts_wdt_ops = {
	.owner		= THIS_MODULE,
	.start		= ts_wdt_start,
	.stop		= ts_wdt_stop,
};

static int ts_wdt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct i2c_client *client = to_i2c_client(dev->parent);
	struct ts_wdt *ts_wdt;
	struct watchdog_device *wdd;

	ts_wdt = devm_kzalloc(dev, sizeof(*ts_wdt), GFP_KERNEL);
	if (!ts_wdt)
		return -ENOMEM;
	ts_wdt->client = client;
	ts_wdt->gen1 = of_device_is_compatible(dev->parent->of_node,
						       "technologic,ts-supervisor-gen1");
	wdd = &ts_wdt->wdd;

	wdd->info = &ts_wdt_info;
	wdd->ops = &ts_wdt_ops;
	wdd->min_timeout = 1;
	wdd->max_timeout = 6553;
	wdd->timeout = TS_DEFAULT_TIMEOUT;
	wdd->parent = dev;
	watchdog_init_timeout(wdd, 0, dev);

	watchdog_set_nowayout(wdd, nowayout);
	watchdog_set_drvdata(wdd, ts_wdt);

	/*
	 * Some bootloaders arm the watchdog. On other boards we want
	 * Linux to start it as early as possible. There is no common
	 * way to query its state, so assume it is running in both cases.
	 *
	 * CONFIG_WATCHDOG_HANDLE_BOOT_ENABLED sets the default for
	 * handle_boot_enabled. When enabled, the core schedules an
	 * immediate ping at registration. Our start operation both arms
	 * and feeds the watchdog. The core keeps feeding it until userspace
	 * takes over or the open timeout expires. With boot handling
	 * disabled, registration sends no ping.
	 */
	if (of_property_read_bool(dev->of_node, "enable-early"))
		set_bit(WDOG_HW_RUNNING, &wdd->status);

	return devm_watchdog_register_device(dev, wdd);
}

static const struct of_device_id ts_wdt_of_match[] = {
	{ .compatible = "technologic,ts-wdt", },
	{ },
};
MODULE_DEVICE_TABLE(of, ts_wdt_of_match);

static struct platform_driver ts_wdt_driver = {
	.driver = {
		.name	= "ts-wdt",
		.of_match_table = ts_wdt_of_match,
	},
	.probe		= ts_wdt_probe,
};
module_platform_driver(ts_wdt_driver);

MODULE_AUTHOR("Mark Featherston <mark@embeddedTS.com>");
MODULE_AUTHOR("Kris Bahnsen <kris@embeddedTS.com>");
MODULE_DESCRIPTION("embeddedTS watchdog driver");
MODULE_LICENSE("GPL");
