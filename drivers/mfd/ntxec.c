// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * The Netronix embedded controller is a microcontroller found in some
 * e-book readers designed by the original design manufacturer Netronix, Inc.
 * It contains RTC, battery monitoring, system power management, and PWM
 * functionality.
 *
 * This driver implements register access, version detection, and system
 * power-off/reset.
 *
 * Copyright 2020 Jonathan Neuschäfer <j.neuschaefer@gmx.net>
 */

#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/errno.h>
#include <linux/i2c.h>
#include <linux/mfd/core.h>
#include <linux/mfd/ntxec.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/types.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define NTXEC_REG_VERSION	0x00
#define NTXEC_REG_POWEROFF	0x50
#define NTXEC_REG_POWERKEEP	0x70
#define NTXEC_REG_RESET		0x90
#define NTXEC_REG_HOMEPAD_SENS	0xac
#define NTXEC_REG_HOMEPAD	0xc0

#define NTXEC_POWEROFF_VALUE	0x0100
#define NTXEC_POWERKEEP_VALUE	0x0800
#define NTXEC_RESET_VALUE	0xff00
#define NTXEC_HOMEPAD_SENS_VALUE	0x0500
#define NTXEC_HOMEPAD_OFF	0x0000
#define NTXEC_HOMEPAD_CALIBRATE	0x0300	/* on, with a new calibration */

static struct i2c_client *poweroff_restart_client;

static void ntxec_poweroff(void)
{
	int res;
	u8 buf[3] = { NTXEC_REG_POWEROFF };
	struct i2c_msg msgs[] = {
		{
			.addr = poweroff_restart_client->addr,
			.flags = 0,
			.len = sizeof(buf),
			.buf = buf,
		},
	};

	put_unaligned_be16(NTXEC_POWEROFF_VALUE, buf + 1);

	res = i2c_transfer(poweroff_restart_client->adapter, msgs, ARRAY_SIZE(msgs));
	if (res < 0)
		dev_warn(&poweroff_restart_client->dev,
			 "Failed to power off (err = %d)\n", res);

	/*
	 * The time from the register write until the host CPU is powered off
	 * has been observed to be about 2.5 to 3 seconds. Sleep long enough to
	 * safely avoid returning from the poweroff handler.
	 */
	msleep(5000);
}

static int ntxec_restart(struct notifier_block *nb,
			 unsigned long action, void *data)
{
	int res;
	u8 buf[3] = { NTXEC_REG_RESET };
	/*
	 * NOTE: The lower half of the reset value is not sent, because sending
	 * it causes an I2C error. (The reset handler in the downstream driver
	 * does send the full two-byte value, but doesn't check the result).
	 */
	struct i2c_msg msgs[] = {
		{
			.addr = poweroff_restart_client->addr,
			.flags = 0,
			.len = sizeof(buf) - 1,
			.buf = buf,
		},
	};

	put_unaligned_be16(NTXEC_RESET_VALUE, buf + 1);

	res = i2c_transfer(poweroff_restart_client->adapter, msgs, ARRAY_SIZE(msgs));
	if (res < 0)
		dev_warn(&poweroff_restart_client->dev,
			 "Failed to restart (err = %d)\n", res);

	return NOTIFY_DONE;
}

static struct notifier_block ntxec_restart_handler = {
	.notifier_call = ntxec_restart,
	.priority = 128,
};

static int regmap_ignore_write(void *context,
			       unsigned int reg, unsigned int val)

{
	struct regmap *regmap = context;

	regmap_write(regmap, reg, val);

	return 0;
}

static int regmap_wrap_read(void *context, unsigned int reg,
			    unsigned int *val)
{
	struct regmap *regmap = context;

	return regmap_read(regmap, reg, val);
}

/*
 * Some firmware versions do not ack written data, add a wrapper. It
 * is used to stack another regmap on top.
 */
static const struct regmap_config regmap_config_noack = {
	.name = "ntxec_noack",
	.reg_bits = 8,
	.val_bits = 16,
	.cache_type = REGCACHE_NONE,
	.reg_write = regmap_ignore_write,
	.reg_read = regmap_wrap_read
};

static const struct regmap_config regmap_config = {
	.name = "ntxec",
	.reg_bits = 8,
	.val_bits = 16,
	.cache_type = REGCACHE_NONE,
	.val_format_endian = REGMAP_ENDIAN_BIG,
};

static const struct mfd_cell ntxec_subdev[] = {
	{ .name = "ntxec-rtc" },
	{ .name = "ntxec-pwm" },
};

static const struct mfd_cell ntxec_subdev_pwm[] = {
	{ .name = "ntxec-pwm" },
};

#define NTXEC_HOMEPAD_DELAY	HZ
#define NTXEC_BUSY_POLL_MS	500
#define NTXEC_BUSY_TRIES	60

struct ntxec_homepad {
	struct delayed_work work;
	struct ntxec *ec;
};

/*
 * After the power button was held until the power went, the controller stops
 * in the first write to it, whenever that comes, and holds the clock line of
 * the bus for about ten seconds. Nothing can free a clock line, and the PMIC
 * is on the same bus. Keep the bus locked until the controller lets go, so
 * that the others' transfers wait instead of failing.
 */
static int ntxec_write_wait(struct ntxec *ec, u8 reg, u16 value)
{
	struct i2c_client *client = to_i2c_client(ec->dev);
	u8 buf[3] = { reg };
	struct i2c_msg msg = {
		.addr = client->addr,
		.len = sizeof(buf),
		.buf = buf,
	};
	int tries = 0;
	int res;

	put_unaligned_be16(value, buf + 1);

	i2c_lock_bus(client->adapter, I2C_LOCK_SEGMENT);
	while ((res = __i2c_transfer(client->adapter, &msg, 1)) < 0 &&
	       ++tries < NTXEC_BUSY_TRIES)
		msleep(NTXEC_BUSY_POLL_MS);
	i2c_unlock_bus(client->adapter, I2C_LOCK_SEGMENT);

	if (tries)
		dev_info(ec->dev, "Register 0x%02x: %d failed writes, then %d\n",
			 reg, tries, res);

	return res < 0 ? res : 0;
}

/*
 * The home pad reports a touch on a GPIO of the SoC. It can come out of the
 * bootloader reporting one all the time; switching it off first and then on
 * with a calibration brings it back.
 */
static int ntxec_homepad_setup(struct ntxec *ec)
{
	int res;

	res = ntxec_write_wait(ec, NTXEC_REG_HOMEPAD, NTXEC_HOMEPAD_OFF);
	if (res)
		return res;
	msleep(200);
	res = ntxec_write_wait(ec, NTXEC_REG_HOMEPAD_SENS,
			       NTXEC_HOMEPAD_SENS_VALUE);
	if (res)
		return res;
	msleep(50);
	return ntxec_write_wait(ec, NTXEC_REG_HOMEPAD,
				NTXEC_HOMEPAD_CALIBRATE);
}

static void ntxec_homepad_work(struct work_struct *work)
{
	struct ntxec_homepad *pad = container_of(to_delayed_work(work),
						 struct ntxec_homepad, work);
	int res = ntxec_homepad_setup(pad->ec);

	if (res)
		dev_warn(pad->ec->dev, "Failed to set up the home pad: %d\n",
			 res);
	else
		dev_info(pad->ec->dev, "Home pad set up\n");
}

/* a second after the probe: the PMIC, next on the bus, is through by then */
static void ntxec_homepad_start(struct ntxec_homepad *pad)
{
	mod_delayed_work(system_freezable_wq, &pad->work, NTXEC_HOMEPAD_DELAY);
}

static int ntxec_homepad_init(struct ntxec *ec)
{
	struct ntxec_homepad *pad;
	int res;

	pad = devm_kzalloc(ec->dev, sizeof(*pad), GFP_KERNEL);
	if (!pad)
		return -ENOMEM;

	pad->ec = ec;
	res = devm_delayed_work_autocancel(ec->dev, &pad->work,
					   ntxec_homepad_work);
	if (res)
		return res;

	ec->homepad = pad;
	ntxec_homepad_start(pad);
	return 0;
}

static int ntxec_probe(struct i2c_client *client)
{
	struct ntxec *ec;
	unsigned int version;
	int res;
	const struct mfd_cell *subdevs;
	size_t n_subdevs;

	ec = devm_kzalloc(&client->dev, sizeof(*ec), GFP_KERNEL);
	if (!ec)
		return -ENOMEM;

	ec->dev = &client->dev;

	ec->regmap = devm_regmap_init_i2c(client, &regmap_config);
	if (IS_ERR(ec->regmap)) {
		dev_err(ec->dev, "Failed to set up regmap for device\n");
		return PTR_ERR(ec->regmap);
	}

	/* Determine the firmware version */
	res = regmap_read(ec->regmap, NTXEC_REG_VERSION, &version);
	if (res < 0) {
		dev_err(ec->dev, "Failed to read firmware version number\n");
		return res;
	}

	/* Bail out if we encounter an unknown firmware version */
	switch (version) {
	case NTXEC_VERSION_KOBO_AURA:
	case NTXEC_VERSION_TOLINO_VISION:
		subdevs = ntxec_subdev;
		n_subdevs = ARRAY_SIZE(ntxec_subdev);
		break;
	case NTXEC_VERSION_TOLINO_VISION3HD:
		/* the board's clock is the PMIC's */
		subdevs = ntxec_subdev_pwm;
		n_subdevs = ARRAY_SIZE(ntxec_subdev_pwm);
		res = ntxec_homepad_init(ec);
		if (res)
			return res;
		break;
	case NTXEC_VERSION_TOLINO_SHINE2:
		subdevs = ntxec_subdev_pwm;
		n_subdevs = ARRAY_SIZE(ntxec_subdev_pwm);
		/* Another regmap stacked on top of the other */
		ec->regmap = devm_regmap_init(ec->dev, NULL,
					      ec->regmap,
					      &regmap_config_noack);
		if (IS_ERR(ec->regmap))
			return PTR_ERR(ec->regmap);
		break;
	default:
		dev_err(ec->dev,
			"Netronix embedded controller version %04x is not supported.\n",
			version);
		return -ENODEV;
	}

	dev_info(ec->dev,
		 "Netronix embedded controller version %04x detected.\n", version);

	if (of_device_is_system_power_controller(ec->dev->of_node)) {
		/*
		 * Set the 'powerkeep' bit. This is necessary on some boards
		 * in order to keep the system running.
		 */
		res = regmap_write(ec->regmap, NTXEC_REG_POWERKEEP,
				   NTXEC_POWERKEEP_VALUE);
		if (res < 0)
			return res;

		if (poweroff_restart_client)
			/*
			 * Another instance of the driver already took
			 * poweroff/restart duties.
			 */
			dev_err(ec->dev, "poweroff_restart_client already assigned\n");
		else
			poweroff_restart_client = client;

		if (pm_power_off)
			/* Another driver already registered a poweroff handler. */
			dev_err(ec->dev, "pm_power_off already assigned\n");
		else
			pm_power_off = ntxec_poweroff;

		res = register_restart_handler(&ntxec_restart_handler);
		if (res)
			dev_err(ec->dev,
				"Failed to register restart handler: %d\n", res);
	}

	i2c_set_clientdata(client, ec);

	res = devm_mfd_add_devices(ec->dev, PLATFORM_DEVID_NONE,
				   subdevs, n_subdevs, NULL, 0, NULL);
	if (res)
		dev_err(ec->dev, "Failed to add subdevices: %d\n", res);

	return res;
}

static void ntxec_remove(struct i2c_client *client)
{
	if (client == poweroff_restart_client) {
		poweroff_restart_client = NULL;
		pm_power_off = NULL;
		unregister_restart_handler(&ntxec_restart_handler);
	}
}

/* hibernation ends with a start through the bootloader, like a probe */
static int ntxec_restore(struct device *dev)
{
	struct ntxec *ec = dev_get_drvdata(dev);

	if (ec->homepad)
		ntxec_homepad_start(ec->homepad);

	return 0;
}

static const struct dev_pm_ops ntxec_pm_ops = {
	.restore = pm_sleep_ptr(ntxec_restore),
};

static const struct of_device_id of_ntxec_match_table[] = {
	{ .compatible = "netronix,ntxec", },
	{}
};
MODULE_DEVICE_TABLE(of, of_ntxec_match_table);

static struct i2c_driver ntxec_driver = {
	.driver = {
		.name = "ntxec",
		.of_match_table = of_ntxec_match_table,
		.pm = pm_sleep_ptr(&ntxec_pm_ops),
	},
	.probe = ntxec_probe,
	.remove = ntxec_remove,
};
module_i2c_driver(ntxec_driver);

MODULE_AUTHOR("Jonathan Neuschäfer <j.neuschaefer@gmx.net>");
MODULE_DESCRIPTION("Core driver for Netronix EC");
MODULE_LICENSE("GPL");
