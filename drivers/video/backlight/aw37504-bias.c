// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 woshigenm <woshigenm@gmail.com>
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>

struct aw37504_bias {
	struct i2c_client *client;
};

static int aw37504_write(struct i2c_client *client, u8 reg, u8 val)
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

static int aw37504_read(struct i2c_client *client, u8 reg, u8 *val)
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

static int aw37504_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	u8 val;
	int ret;

	ret = aw37504_read(client, 0x04, &val);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to read bias id\n");
	if (val != 0x09)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected bias id 0x%02x\n", val);

	/* Match the stock ABL/panel init sequence exactly. */
	ret = aw37504_write(client, 0x03, 0x43);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to write reg 3\n");

	ret = aw37504_write(client, 0x04, 0x09);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to write reg 4\n");

	ret = aw37504_write(client, 0x00, 0x14);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to write reg 0\n");

	ret = aw37504_write(client, 0x01, 0x14);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to write reg 1\n");

	msleep(20);
	ret = aw37504_read(client, 0x03, &val);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to read reg 3\n");
	dev_info(dev, "display bias enabled: reg03=0x%02x\n", val);

	return 0;
}

static const struct of_device_id aw37504_of_match[] = {
	{ .compatible = "honor,hw_aw37504" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, aw37504_of_match);

static const struct i2c_device_id aw37504_id[] = {
	{ "aw37504-bias" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(i2c, aw37504_id);

static struct i2c_driver aw37504_driver = {
	.driver = {
		.name = "aw37504-bias",
		.of_match_table = aw37504_of_match,
	},
	.probe = aw37504_probe,
	.id_table = aw37504_id,
};
module_i2c_driver(aw37504_driver);

MODULE_DESCRIPTION("AW37504 display bias initializer");
MODULE_LICENSE("GPL");
