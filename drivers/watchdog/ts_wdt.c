// SPDX-License-Identifier: GPL-2.0+
/*
 * embeddedTS supervisory microcontroller watchdog driver
 *
 * Copyright (C) 2017, 2023 Technologic Systems, Inc. dba embeddedTS
 *
 * Originally written for kernel 4.1, this has been updated with more
 * modern paradigms and does not behave quite the same as the original.
 */

#include <linux/delay.h>
#include <linux/reboot.h>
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

/* The WDT expects 3 values:
 * 0 (command to feed)
 * and two bytes for the feed length in deciseconds
 * <MSB>
 * <LSB>
 * there are also 4 special values if they are specified
 * in the LSB with a 0 MSB:
 * 0 - 400 ms
 * 1 - 2.7 s
 * 2 - 10 s
 * 3 - disable watchdog
 *
 * Additionally, some platforms support a special poweroff/halt command
 * 0x40 (command to poweroff)
 * 0xAA
 * 0xAA
 */

static int ts_wdt_gen1_write(struct ts_wdt *ts_wdt, u32 ticks, u8 flags)
{
	u8 out[7] = {
		0x04, 0x00,
		ticks, ticks >> 8, ticks >> 16, ticks >> 24,
		flags,
	};
	int ret;

	ret = i2c_master_send(ts_wdt->client, out, sizeof(out));
	if (ret < 0)
		return ret;
	if (ret != sizeof(out))
		return -EIO;
	return 0;
}

static int ts_wdt_write(struct ts_wdt *ts_wdt, u16 deciseconds)
{
	struct i2c_client *client = ts_wdt->client;
	u8 out[3];
	int ret;

	if (ts_wdt->gen1)
		return ts_wdt_gen1_write(ts_wdt, deciseconds * 10, BIT(0));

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

	return ts_wdt_write(ts_wdt, wdd->timeout * 10);
}

static int ts_wdt_stop(struct watchdog_device *wdd)
{
	struct ts_wdt *ts_wdt = watchdog_get_drvdata(wdd);

	return ts_wdt_write(ts_wdt, ts_wdt->gen1 ? 0 : 3);
}

static int ts_wdt_poweroff(struct sys_off_data *data)
{
	struct ts_wdt *wdt = data->cb_data;
	const u8 command[] = { 0x40, 0xaa, 0xaa };
	int ret;

	if (wdt->gen1) {
		ret = ts_wdt_gen1_write(wdt, 0, BIT(1));
	} else {
		ts_wdt_write(wdt, 3);
		ret = i2c_master_send(wdt->client, command, sizeof(command));
		if (ret == sizeof(command))
			ret = 0;
		else if (ret >= 0)
			ret = -EIO;
	}
	if (ret)
		dev_err(data->dev, "power-off request failed: %d\n", ret);
	else
		mdelay(2000);

	return NOTIFY_DONE;
}

static int ts_set_timeout(struct watchdog_device *wdd,
				   unsigned int timeout)
{
	wdd->timeout = timeout;
	return 0;
}

static struct watchdog_info ts_wdt_info = {
	.options	= WDIOF_SETTIMEOUT | WDIOF_KEEPALIVEPING |
				WDIOF_MAGICCLOSE,
	.identity	= "embeddedTS Micro Watchdog",
};

static struct watchdog_ops ts_wdt_ops = {
	.owner		= THIS_MODULE,
	.start		= ts_wdt_start,
	.stop		= ts_wdt_stop,
	.set_timeout	= ts_set_timeout,
};

static int ts_wdt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct i2c_client *client = to_i2c_client(dev->parent);
	struct ts_wdt *ts_wdt;
	bool enable_early = false;
	struct watchdog_device *wdd;
	int err;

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

	if (of_property_read_bool(dev->of_node, "enable-early"))
		enable_early = true;
	watchdog_set_nowayout(wdd, nowayout);
	watchdog_set_drvdata(wdd, ts_wdt);

	/*
	 * On supported platforms either:
	 * The bootloader has already armed the WDT.
	 * -or-
	 * This platform's bootloader doesn't support starting the WDT and we
	 * want it started as quickly as possible at boot.
	 *
	 * In either case, there is no mechanism to query the WDT running status
	 * in hardware so we want to ensure the WDT is started and let the WDT
	 * core know that it is. If CONFIG_WATCHDOG_HANDLE_BOOT_ENABLED is set,
	 * then the WDT core will know to automatically feed this until
	 * userspace can take over. If not set, a single feed takes place at
	 * this point in time.
	 */
	if (enable_early)
		set_bit(WDOG_HW_RUNNING, &wdd->status);

	err = devm_watchdog_register_device(dev, wdd);
	if (err)
		return err;

	/* TS-7553-V2 firmware implements timed sleep only. */
	if (of_machine_is_compatible("technologic,ts7553v2"))
		return 0;

	return devm_register_sys_off_handler(dev, SYS_OFF_MODE_POWER_OFF,
					     SYS_OFF_PRIO_HIGH, ts_wdt_poweroff,
					     ts_wdt);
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
