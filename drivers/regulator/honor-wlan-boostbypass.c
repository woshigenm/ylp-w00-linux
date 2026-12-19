// SPDX-License-Identifier: GPL-2.0-only
/*
 * Honor WLAN/BT PA boost bypass regulator driver.
 *
 * Supports the I2C boost bypass controller used on Honor YLP-W00.  The
 * hardware exposes a single shared output controlled by register 0x01
 * (enable/FPWM) and register 0x02 (voltage selector).  The DT describes
 * two logical child regulators (WiFi and BT); the active voltage is the
 * maximum selector requested by either child.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>
#include <linux/slab.h>

#define HONOR_BOOST_REG_CHIP_ID		0x00
#define HONOR_BOOST_REG_CTRL		0x01
#define HONOR_BOOST_REG_VOLT		0x02
#define HONOR_BOOST_MAX_REG		0x06

#define HONOR_BOOST_MIN_UV		2850000
#define HONOR_BOOST_STEP_UV		50000
#define HONOR_BOOST_MAX_CHILDREN	4

struct honor_boost_chip {
	const char *name;
	u8 id;
	int min_uv;
	int max_uv;
	u8 enable_val;
	u8 disable_val;
};

static const struct honor_boost_chip honor_boost_chips[] = {
	{ "JW5525",   0x51, 2850000, 5000000, 0x68, 0x28 },
	{ "TLV61290", 0x70, 2850000, 4850000, 0x38, 0x78 },
	{ "SD360TR",  0x32, 2850000, 5000000, 0x68, 0x28 },
};

struct honor_boost_reg {
	struct honor_boost_drv *parent;
	struct regulator_desc desc;
	struct regulator_dev *rdev;
	int selector;
	bool needs_update;
};

struct honor_boost_drv {
	struct device *dev;
	struct regmap *regmap;
	const struct honor_boost_chip *chip;
	struct honor_boost_reg regs[HONOR_BOOST_MAX_CHILDREN];
	int num_regs;
	bool idle_close;
};

static int honor_boost_write_voltage(struct honor_boost_drv *drv)
{
	int max_sel = 0;
	int i;

	for (i = 0; i < drv->num_regs; i++) {
		if (drv->regs[i].selector > max_sel)
			max_sel = drv->regs[i].selector;
	}

	dev_dbg(drv->dev, "writing shared voltage selector %d\n", max_sel);
	return regmap_write(drv->regmap, HONOR_BOOST_REG_VOLT, max_sel);
}

static int honor_boost_set_voltage_sel(struct regulator_dev *rdev,
				       unsigned int selector)
{
	struct honor_boost_reg *reg = rdev_get_drvdata(rdev);
	struct honor_boost_drv *drv = reg->parent;
	int ret;

	if (selector >= rdev->desc->n_voltages)
		return -EINVAL;

	reg->selector = selector;
	reg->needs_update = false;
	ret = honor_boost_write_voltage(drv);
	if (ret)
		dev_err(drv->dev, "failed to set shared voltage selector %u: %d\n",
			selector, ret);
	return ret;
}

static int honor_boost_get_voltage_sel(struct regulator_dev *rdev)
{
	struct honor_boost_reg *reg = rdev_get_drvdata(rdev);

	return reg->selector;
}

static int honor_boost_enable(struct regulator_dev *rdev)
{
	struct honor_boost_reg *reg = rdev_get_drvdata(rdev);
	struct honor_boost_drv *drv = reg->parent;

	if (!drv->idle_close)
		return 0;

	return regmap_write(drv->regmap, HONOR_BOOST_REG_CTRL,
			    drv->chip->enable_val);
}

static int honor_boost_disable(struct regulator_dev *rdev)
{
	struct honor_boost_reg *reg = rdev_get_drvdata(rdev);
	struct honor_boost_drv *drv = reg->parent;

	if (!drv->idle_close)
		return 0;

	return regmap_write(drv->regmap, HONOR_BOOST_REG_CTRL,
			    drv->chip->disable_val);
}

static int honor_boost_is_enabled(struct regulator_dev *rdev)
{
	struct honor_boost_reg *reg = rdev_get_drvdata(rdev);
	struct honor_boost_drv *drv = reg->parent;
	unsigned int val;
	int ret;

	if (!drv->idle_close)
		return 1;

	ret = regmap_read(drv->regmap, HONOR_BOOST_REG_CTRL, &val);
	if (ret)
		return ret;

	return val == drv->chip->enable_val;
}

static const struct regulator_ops honor_boost_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.set_voltage_sel = honor_boost_set_voltage_sel,
	.get_voltage_sel = honor_boost_get_voltage_sel,
	.enable = honor_boost_enable,
	.disable = honor_boost_disable,
	.is_enabled = honor_boost_is_enabled,
};

static const struct regmap_config honor_boost_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = HONOR_BOOST_MAX_REG,
};

static const struct honor_boost_chip *honor_boost_find_chip(u8 id)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(honor_boost_chips); i++) {
		if (honor_boost_chips[i].id == id)
			return &honor_boost_chips[i];
	}

	return NULL;
}

static int honor_boost_parse_child(struct honor_boost_drv *drv,
				   struct device_node *child,
				   struct honor_boost_reg *reg)
{
	const char *name;
	u32 init_uv;
	int ret, selector;
	unsigned int max_sel;

	ret = of_property_read_string(child, "regulator-name", &name);
	if (ret) {
		dev_err(drv->dev, "child %pOF missing regulator-name\n", child);
		return ret;
	}

	init_uv = HONOR_BOOST_MIN_UV;
	ret = of_property_read_u32(child, "init-voltage", &init_uv);
	if (ret && ret != -EINVAL) {
		dev_err(drv->dev, "child %pOF invalid init-voltage\n", child);
		return ret;
	}
	if (init_uv < drv->chip->min_uv || init_uv > drv->chip->max_uv) {
		dev_err(drv->dev, "child %pOF init-voltage %u out of range\n",
			child, init_uv);
		return -EINVAL;
	}

	selector = DIV_ROUND_UP(init_uv - drv->chip->min_uv,
				HONOR_BOOST_STEP_UV);
	max_sel = (drv->chip->max_uv - drv->chip->min_uv) /
		  HONOR_BOOST_STEP_UV;
	if (selector > max_sel)
		return -EINVAL;

	reg->parent = drv;
	reg->selector = selector;
	reg->needs_update = true;
	reg->desc.name = name;
	reg->desc.type = REGULATOR_VOLTAGE;
	reg->desc.owner = THIS_MODULE;
	reg->desc.min_uV = drv->chip->min_uv;
	reg->desc.uV_step = HONOR_BOOST_STEP_UV;
	reg->desc.n_voltages = max_sel + 1;
	reg->desc.ops = &honor_boost_ops;

	return 0;
}

static int honor_boost_probe(struct i2c_client *client)
{
	struct honor_boost_drv *drv;
	struct device *dev = &client->dev;
	struct device_node *child;
	unsigned int chip_id;
	const struct honor_boost_chip *chip;
	int ret, nchildren, i;

	nchildren = of_get_child_count(dev->of_node);
	if (!nchildren) {
		dev_err(dev, "no regulator child nodes found\n");
		return -EINVAL;
	}
	if (nchildren > HONOR_BOOST_MAX_CHILDREN) {
		dev_err(dev, "too many regulator child nodes: %d\n", nchildren);
		return -EINVAL;
	}

	drv = devm_kzalloc(dev, sizeof(*drv), GFP_KERNEL);
	if (!drv)
		return -ENOMEM;

	drv->dev = dev;
	drv->regmap = devm_regmap_init_i2c(client, &honor_boost_regmap_config);
	if (IS_ERR(drv->regmap))
		return dev_err_probe(dev, PTR_ERR(drv->regmap),
				     "failed to initialize regmap\n");

	ret = regmap_read(drv->regmap, HONOR_BOOST_REG_CHIP_ID, &chip_id);
	if (ret) {
		dev_err(dev, "failed to read chip ID: %d\n", ret);
		return ret;
	}

	chip = honor_boost_find_chip(chip_id);
	if (!chip) {
		dev_warn(dev, "unknown chip ID 0x%02x, using TLV61290 defaults\n",
			 chip_id);
		chip = &honor_boost_chips[1];
	}
	drv->chip = chip;
	drv->idle_close = of_property_read_bool(dev->of_node,
					      "honor,regulator-idle-close");
	i2c_set_clientdata(client, drv);

	dev_info(dev, "detected %s (ID 0x%02x), idle-close=%d\n",
		 chip->name, chip_id, drv->idle_close);

	i = 0;
	for_each_available_child_of_node(dev->of_node, child) {
		struct regulator_config cfg = {};
		struct regulator_init_data *init_data;

		if (of_find_property(child, "compatible", NULL))
			continue;
		if (i >= ARRAY_SIZE(drv->regs)) {
			of_node_put(child);
			return -EINVAL;
		}

		ret = honor_boost_parse_child(drv, child, &drv->regs[i]);
		if (ret) {
			of_node_put(child);
			return ret;
		}

		init_data = of_get_regulator_init_data(dev, child,
						       &drv->regs[i].desc);
		if (!init_data) {
			dev_err(dev, "failed to parse regulator data for %pOF\n",
				child);
			of_node_put(child);
			return -EINVAL;
		}
		init_data->constraints.min_uV = chip->min_uv;
		init_data->constraints.max_uV = chip->max_uv;
		cfg.init_data = init_data;
		cfg.dev = dev;
		cfg.of_node = child;
		cfg.driver_data = &drv->regs[i];

		drv->regs[i].rdev = devm_regulator_register(dev,
							     &drv->regs[i].desc,
							     &cfg);
		if (IS_ERR(drv->regs[i].rdev)) {
			ret = PTR_ERR(drv->regs[i].rdev);
			dev_err_probe(dev, ret, "failed to register %s\n",
				      drv->regs[i].desc.name);
			of_node_put(child);
			return ret;
		}
		i++;
	}
	drv->num_regs = i;
	if (!drv->num_regs) {
		dev_err(dev, "no usable regulator child nodes\n");
		return -EINVAL;
	}

	/* Apply initial voltage before enabling the shared output. */
	ret = honor_boost_write_voltage(drv);
	if (ret) {
		dev_err(dev, "failed to apply initial voltage: %d\n", ret);
		return ret;
	}
	if (!drv->idle_close) {
		ret = regmap_write(drv->regmap, HONOR_BOOST_REG_CTRL,
				   chip->enable_val);
		if (ret) {
			dev_err(dev, "failed to enable output: %d\n", ret);
			return ret;
		}
	}
	usleep_range(1000, 2000);

	dev_info(dev, "registered %d regulators\n", drv->num_regs);
	return 0;
}

static const struct of_device_id honor_boost_of_match[] = {
	{ .compatible = "honor,wlan_boostbypass" },
	{ }
};
MODULE_DEVICE_TABLE(of, honor_boost_of_match);

static struct i2c_driver honor_boost_driver = {
	.driver = {
		.name = "honor-wlan-boostbypass",
		.of_match_table = honor_boost_of_match,
	},
	.probe = honor_boost_probe,
};
module_i2c_driver(honor_boost_driver);

MODULE_DESCRIPTION("Honor WLAN/BT PA boost bypass regulator driver");
MODULE_LICENSE("GPL");
