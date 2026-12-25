// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 woshigenm <woshigenm@gmail.com>
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/rt4539-backlight.h>

#define RT4539_REG_BL_MSB	0x04
#define RT4539_REG_BL_LSB	0x05
#define RT4539_MAX_BRIGHTNESS	4095

struct rt4539_backlight {
	struct i2c_client *client;
	struct gpio_desc *enable_gpio;
	struct backlight_device *bd;
	struct led_classdev led;
	struct list_head node;
	bool owns_panel_bd;
};

static DEFINE_MUTEX(rt4539_shared_lock);
static LIST_HEAD(rt4539_chips);
static struct backlight_device *rt4539_panel_bd;

static int rt4539_write(struct i2c_client *client, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_msg msg = {
		.addr = client->addr,
		.len = sizeof(buf),
		.buf = buf,
	};
	int ret;

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret < 0)
		return ret;
	return ret == 1 ? 0 : -EIO;
}

static int rt4539_read(struct i2c_client *client, u8 reg, u8 *val)
{
	struct i2c_msg msgs[2] = {
		{
			.addr = client->addr,
			.len = 1,
			.buf = &reg,
		},
		{
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = 1,
			.buf = val,
		},
	};
	int ret;

	ret = i2c_transfer(client->adapter, msgs, 2);
	if (ret < 0)
		return ret;
	return ret == 2 ? 0 : -EIO;
}

static int rt4539_init(struct rt4539_backlight *bl)
{
	static const struct {
		u8 reg;
		u8 val;
	} init_seq[] = {
		{ 0x0b, 0x7e },
		{ 0x00, 0x24 },
		{ 0x01, 0x17 },
		{ 0x02, 0xff },
		{ 0x03, 0x44 },
		{ 0x06, 0xd7 },
		{ 0x07, 0x01 },
		{ 0x08, 0x01 },
		{ 0x09, 0x78 },
		{ 0x0a, 0x14 },
		{ 0x0b, 0xfe },
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(init_seq); i++) {
		ret = rt4539_write(bl->client, init_seq[i].reg,
				   init_seq[i].val);
		if (ret < 0)
			return ret;
	}

	return 0;
}

static int rt4539_chip_set_brightness(struct rt4539_backlight *bl,
				      unsigned int brightness)
{
	u8 msb = (brightness >> 8) & 0x0f;
	u8 lsb = brightness & 0xff;
	int ret;

	if (!brightness) {
		rt4539_write(bl->client, RT4539_REG_BL_MSB, 0);
		rt4539_write(bl->client, RT4539_REG_BL_LSB, 0);
		return 0;
	}

	/*
	 * The shared enable line is raised once at probe and kept high while
	 * the panel is powered (brightness 0 only clears the current DAC
	 * registers).  Do not re-assert it and sleep here: this runs on every
	 * brightness update for both chips, and the added delay stalled
	 * Android's brightness slider updates.
	 */

	ret = rt4539_write(bl->client, RT4539_REG_BL_MSB, msb);
	if (ret < 0)
		return ret;

	return rt4539_write(bl->client, RT4539_REG_BL_LSB, lsb);
}

static int rt4539_update_status(struct backlight_device *bd)
{
	struct rt4539_backlight *bl = bl_get_data(bd);
	int ret;

	mutex_lock(&rt4539_shared_lock);
	ret = rt4539_chip_set_brightness(bl, backlight_get_brightness(bd));
	mutex_unlock(&rt4539_shared_lock);

	return ret;
}

static const struct backlight_ops rt4539_backlight_ops = {
	.update_status = rt4539_update_status,
};

static int rt4539_set_all_brightness(unsigned int brightness)
{
	struct rt4539_backlight *bl;
	int ret = 0;

	mutex_lock(&rt4539_shared_lock);
	list_for_each_entry(bl, &rt4539_chips, node) {
		int err = rt4539_chip_set_brightness(bl, brightness);

		if (err < 0) {
			if (!ret)
				ret = err;
		} else if (bl->bd) {
			bl->bd->props.brightness = brightness;
		}
	}
	mutex_unlock(&rt4539_shared_lock);

	return ret;
}

static int rt4539_panel_update_status(struct backlight_device *bd)
{
	return rt4539_set_all_brightness(backlight_get_brightness(bd));
}

static int rt4539_led_set_brightness(struct led_classdev *led_cdev,
				     enum led_brightness brightness)
{
	return rt4539_set_all_brightness(brightness);
}

static const struct backlight_ops rt4539_panel_backlight_ops = {
	.update_status = rt4539_panel_update_status,
};

/*
 * The panel supplies are powered down while the panel is unprepared, which
 * resets the RT4539 registers. Restore the init sequence and current
 * brightness when the panel is prepared again.
 */
void rt4539_reinit(void)
{
	struct rt4539_backlight *bl;
	bool enabled = false;

	mutex_lock(&rt4539_shared_lock);

	list_for_each_entry(bl, &rt4539_chips, node) {
		if (bl->enable_gpio) {
			gpiod_set_value_cansleep(bl->enable_gpio, 1);
			enabled = true;
			break;
		}
	}
	if (enabled)
		msleep(15);

	list_for_each_entry(bl, &rt4539_chips, node) {
		unsigned int brightness;
		int ret;

		ret = rt4539_init(bl);
		if (ret < 0) {
			dev_warn(&bl->client->dev, "reinit failed: %d\n", ret);
			continue;
		}

		brightness = bl->bd ? bl->bd->props.brightness : 0;
		ret = rt4539_chip_set_brightness(bl, brightness);
		if (ret < 0) {
			dev_warn(&bl->client->dev,
				 "restore brightness %u failed: %d\n",
				 brightness, ret);
		} else {
			dev_info(&bl->client->dev,
				 "reinit brightness %u ok\n", brightness);
		}
	}

	mutex_unlock(&rt4539_shared_lock);
}
EXPORT_SYMBOL_GPL(rt4539_reinit);

static int rt4539_probe(struct i2c_client *client)
{
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = RT4539_MAX_BRIGHTNESS,
		.brightness = 2048,
	};
	struct device *dev = &client->dev;
	struct rt4539_backlight *bl;
	struct backlight_device *bd;
	struct backlight_device *panel_bd;
	const char *name;
	u8 id;
	int ret;

	bl = devm_kzalloc(dev, sizeof(*bl), GFP_KERNEL);
	if (!bl)
		return -ENOMEM;

	i2c_set_clientdata(client, bl);
	bl->client = client;
	INIT_LIST_HEAD(&bl->node);

	bl->enable_gpio = devm_gpiod_get_optional(dev, "enable",
						  GPIOD_OUT_HIGH);
	if (IS_ERR(bl->enable_gpio)) {
		/* Both backlight ICs may share the same enable line. */
		if (PTR_ERR(bl->enable_gpio) == -EBUSY)
			bl->enable_gpio = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(bl->enable_gpio),
					     "failed to get enable GPIO\n");
	}
	msleep(15);

	ret = rt4539_read(client, 0x0a, &id);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to read device id\n");
	/* Bootloader may have already programmed 0x0a to the backlight level. */
	if (id != 0x1a && id != 0x14) {
		msleep(5);
		ret = rt4539_read(client, 0x0a, &id);
		if (ret < 0)
			return dev_err_probe(dev, ret,
					     "failed to re-read device id\n");
	}
	if (id != 0x1a && id != 0x14)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected device id 0x%02x\n", id);

	ret = rt4539_init(bl);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to initialize\n");

	name = of_device_is_compatible(dev->of_node, "honor,hw_rt4539_2") ?
	       "rt4539-backlight-1" : "rt4539-backlight";

	bd = devm_backlight_device_register(dev, name, dev, bl,
					    &rt4539_backlight_ops, &props);
	if (IS_ERR(bd))
		return dev_err_probe(dev, PTR_ERR(bd),
				     "failed to register backlight\n");

	bl->bd = bd;
	ret = backlight_update_status(bd);
	if (ret < 0)
		return ret;

	mutex_lock(&rt4539_shared_lock);
	list_add_tail(&bl->node, &rt4539_chips);
	if (!rt4539_panel_bd) {
		struct backlight_properties panel_props = props;

		panel_bd = devm_backlight_device_register(dev, "panel0-backlight",
							  dev, NULL,
							  &rt4539_panel_backlight_ops,
							  &panel_props);
		if (IS_ERR(panel_bd)) {
			list_del(&bl->node);
			mutex_unlock(&rt4539_shared_lock);
			return dev_err_probe(dev, PTR_ERR(panel_bd),
					     "failed to register panel0-backlight\n");
		}
		rt4539_panel_bd = panel_bd;
		bl->owns_panel_bd = true;
	}
	mutex_unlock(&rt4539_shared_lock);

	if (bl->owns_panel_bd) {
		/*
		 * Honor's HwLightsService reads this legacy LED class node to
		 * detect a 12-bit backlight; without it, it falls back to 8-bit
		 * range and reports a clamped auto-brightness float to SystemUI.
		 */
		bl->led.name = "lcd_backlight0";
		bl->led.max_brightness = RT4539_MAX_BRIGHTNESS;
		bl->led.brightness = bd->props.brightness;
		bl->led.brightness_set_blocking = rt4539_led_set_brightness;
		ret = devm_led_classdev_register(dev, &bl->led);
		if (ret) {
			mutex_lock(&rt4539_shared_lock);
			list_del(&bl->node);
			rt4539_panel_bd = NULL;
			bl->owns_panel_bd = false;
			mutex_unlock(&rt4539_shared_lock);
			return dev_err_probe(dev, ret,
					     "failed to register lcd_backlight0 LED\n");
		}
	}

	return 0;
}

static void rt4539_remove(struct i2c_client *client)
{
	struct rt4539_backlight *bl = i2c_get_clientdata(client);

	mutex_lock(&rt4539_shared_lock);
	list_del(&bl->node);
	if (bl->owns_panel_bd) {
		rt4539_panel_bd = NULL;
		bl->owns_panel_bd = false;
	}
	mutex_unlock(&rt4539_shared_lock);
}

static const struct of_device_id rt4539_of_match[] = {
	{ .compatible = "honor,hw_rt4539" },
	{ .compatible = "honor,hw_rt4539_2" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, rt4539_of_match);

static const struct i2c_device_id rt4539_id[] = {
	{ "rt4539" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(i2c, rt4539_id);

static struct i2c_driver rt4539_driver = {
	.driver = {
		.name = "rt4539-backlight",
		.of_match_table = rt4539_of_match,
	},
	.probe = rt4539_probe,
	.remove = rt4539_remove,
	.id_table = rt4539_id,
};
module_i2c_driver(rt4539_driver);

MODULE_DESCRIPTION("RT4539 LCD backlight driver");
MODULE_LICENSE("GPL");
