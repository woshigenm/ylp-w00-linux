// SPDX-License-Identifier: GPL-2.0-only
/* Honor YLP-W00 VB, WCN7861 common supplies and independent BT and WLAN votes. */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pwrseq/provider.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include "ylp-wcn7861-sequence.h"

#define YLP_DIG		3
#define YLP_DIG_WLAN_MAX	1000000

#define SD360TR_ID		0x00
#define SD360TR_CTRL		0x01
#define SD360TR_VSEL		0x02
#define SD360TR_CHIP		0x32
#define SD360TR_ON		0x68
#define SD360TR_OFF		0x28
#define SD360TR_IDLE		0
#define SD360TR_BOOT		11 /* YLP-W00 VB DEV19 handoff */
#define SD360TR_RADIO		27 /* (4200000 - 2850000) / 50000 */

static const struct {
	const char *name;
	int min_uv;
	int max_uv;
	int load_ua;
} ylp_rails[] = {
	/* Shared RPMh resources. S2J supplies AON, DIG and RFA0p75. */
	{ "vdd18-aon", 1800000, 1800000, 30000 },
	{ "vdd12-io", 1200000, 1200000, 30000 },
	{ "vdd-cx", 892000, 1000000 },
	{ "vdd-dig", 892000, 1036000 },
	{ "vdd-rfa1p25", 1328000, 1430000 },
	{ "vdd-rfa1p8", 1876000, 2000000 },
};

struct ylp_radio {
	struct device *dev;
	struct regmap *map;
	unsigned int pa_floor;
	bool pa_attempted;
	struct gpio_desc *bt_en;
	struct pinctrl *pins;
	struct pinctrl_state *wlan_on, *wlan_off;
	struct regulator *rails[ARRAY_SIZE(ylp_rails)];
	struct ylp_power power;
};

static int ylp_set(struct ylp_radio *radio, unsigned int reg, unsigned int val)
{
	unsigned int check;
	int ret;

	ret = regmap_write(radio->map, reg, val);
	if (ret)
		return ret;
	ret = regmap_read(radio->map, reg, &check);
	if (ret)
		return ret;

	return check == val ? 0 : -EIO;
}

/* Never lower an existing PA request, change unrelated control bits or
 * substitute a different converter. Stock keeps the idle output enabled.
 */
static int ylp_pa_prepare(struct ylp_radio *radio)
{
	unsigned int id, ctrl, sel;
	int ret;

	ret = regmap_read(radio->map, SD360TR_ID, &id);
	if (ret)
		return ret;
	if (id != SD360TR_CHIP)
		return -ENODEV;
	ret = regmap_read(radio->map, SD360TR_CTRL, &ctrl);
	if (ret)
		return ret;
	ret = regmap_read(radio->map, SD360TR_VSEL, &sel);
	if (ret)
		return ret;

	dev_info(radio->dev, "SD360TR control=%#x initial selector=%u\n", ctrl, sel);
	if (ctrl == SD360TR_OFF) {
		ret = ylp_set(radio, SD360TR_VSEL, SD360TR_IDLE);
		if (ret)
			return ret;
		ret = ylp_set(radio, SD360TR_CTRL, SD360TR_ON);
		if (ret)
			return ret;
		sel = SD360TR_IDLE;
	} else if (ctrl != SD360TR_ON ||
		   (sel != SD360TR_IDLE && sel != SD360TR_BOOT &&
		    sel != SD360TR_RADIO)) {
		return -EBUSY;
	}
	radio->pa_floor = sel;
	radio->pa_attempted = false;
	radio->power.inherited_pa = sel == SD360TR_RADIO;
	return 0;
}

/* Keep the inherited selector until the first vote, then restore it only
 * after the last release or a failed start. Never overwrite a changed vote.
 */
static int ylp_pa_vote(struct ylp_radio *radio, bool enable)
{
	unsigned int ctrl, sel, floor = radio->pa_floor;
	int ret;

	ret = regmap_read(radio->map, SD360TR_CTRL, &ctrl);
	if (ret)
		return ret;
	ret = regmap_read(radio->map, SD360TR_VSEL, &sel);
	if (ret)
		return ret;
	if (ctrl != SD360TR_ON)
		return -EBUSY;
	if (!enable && sel == floor)
		return 0;
	/* The state machine also rolls back when our pre-write check failed. */
	if (!enable && !radio->pa_attempted)
		return -EBUSY;
	if (sel != (enable ? floor : SD360TR_RADIO))
		return -EBUSY;

	if (enable)
		radio->pa_attempted = true;
	return ylp_set(radio, SD360TR_VSEL, enable ? SD360TR_RADIO : floor);
}

static int ylp_release_vote(struct ylp_radio *radio, int i)
{
	struct regulator *rail = radio->rails[i];
	int ret;

	if (ylp_rails[i].load_ua) {
		ret = regulator_set_load(rail, 0);
		if (ret)
			return ret;
	}

	return regulator_set_voltage(rail, 0, INT_MAX);
}

static int ylp_vote(struct ylp_radio *radio, int i)
{
	struct regulator *rail = radio->rails[i];
	int max_uv = ylp_rails[i].max_uv;
	int ret;

	/* CNSS DIG has a narrower range than Bluetooth on S2J. */
	if (radio->power.wlan_vote && i == YLP_DIG)
		max_uv = YLP_DIG_WLAN_MAX;
	ret = regulator_set_voltage(rail, ylp_rails[i].min_uv, max_uv);
	if (ret)
		return ret;
	if (ylp_rails[i].load_ua) {
		ret = regulator_set_load(rail, ylp_rails[i].load_ua);
		if (ret)
			goto undo;
	}
	ret = regulator_enable(rail);
	if (!ret)
		return 0;
undo:
	if (ylp_release_vote(radio, i)) {
		radio->power.unsafe = true;
		dev_err(radio->dev, "failed to release %s constraints\n", ylp_rails[i].name);
	}
	return ret;
}

static int ylp_step_hw(struct ylp_power *power, enum ylp_step op, unsigned int arg)
{
	static const char * const operation[] = {
		[YLP_PREPARE] = "prepare", [YLP_VOTE] = "rail-on",
		[YLP_DROP] = "rail-off", [YLP_CLAMP] = "DIG-WLAN",
		[YLP_RELAX] = "DIG-BT", [YLP_PA_HIGH] = "PA-radio",
		[YLP_PA_RESTORE] = "PA-floor", [YLP_BT_LOW] = "BT-low",
		[YLP_BT_HIGH] = "BT-high", [YLP_WLAN_LOW] = "WLAN-low",
		[YLP_WLAN_HIGH] = "WLAN-high", [YLP_WAIT] = "wait",
	};
	struct ylp_radio *radio = container_of(power, struct ylp_radio, power);
	int ret = 0;

	switch (op) {
	case YLP_PREPARE:
		ret = ylp_pa_prepare(radio);
		break;
	case YLP_VOTE:
		ret = ylp_vote(radio, arg);
		break;
	case YLP_DROP:
		ret = regulator_disable(radio->rails[arg]);
		if (!ret)
			ret = ylp_release_vote(radio, arg);
		break;
	case YLP_CLAMP:
	case YLP_RELAX:
		ret = regulator_set_voltage(radio->rails[YLP_DIG], ylp_rails[YLP_DIG].min_uv,
					    op == YLP_CLAMP ? YLP_DIG_WLAN_MAX :
					    ylp_rails[YLP_DIG].max_uv);
		break;
	case YLP_PA_HIGH:
	case YLP_PA_RESTORE:
		ret = ylp_pa_vote(radio, op == YLP_PA_HIGH);
		break;
	case YLP_BT_LOW:
		ret = gpiod_direction_output(radio->bt_en, 0);
		break;
	case YLP_BT_HIGH:
		ret = gpiod_set_value_cansleep(radio->bt_en, 1);
		break;
	case YLP_WLAN_LOW:
	case YLP_WLAN_HIGH:
		ret = pinctrl_select_state(radio->pins, op == YLP_WLAN_HIGH ?
					   radio->wlan_on : radio->wlan_off);
		break;
	case YLP_WAIT:
		msleep(arg);
		return 0;
	}
	if (ret)
		dev_err(radio->dev, "radio step %s/%u failed %d active=%x votes=%u\n",
			operation[op], arg, ret, power->active, power->enabled);
	else if (op != YLP_VOTE && op != YLP_DROP)
		dev_info(radio->dev, "radio step %s active-before=%x votes=%u\n",
			 operation[op], power->active, power->enabled);
	return ret;
}

static const struct pwrseq_target_data *bt_targets[] = { &bt_target, NULL };
static const struct pwrseq_target_data *wlan_targets[] = { &wlan_target, NULL };

static int ylp_match(struct pwrseq_device *seq, struct device *dev)
{
	struct ylp_power *power = pwrseq_device_get_drvdata(seq);
	struct ylp_radio *radio = container_of(power, struct ylp_radio, power);
	struct device_node *node __free(device_node) =
		of_parse_phandle(dev->of_node, "honor,radio-sequencer", 0);

	return node == radio->dev->of_node ? PWRSEQ_MATCH_OK : PWRSEQ_NO_MATCH;
}

static const struct regmap_config ylp_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = SD360TR_VSEL,
};

static int ylp_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct pwrseq_config cfg = {
		.parent = dev,
		.owner = THIS_MODULE,
		.match = ylp_match,
		.targets = bt_targets,
	};
	struct ylp_radio *radio;
	struct pwrseq_device *seq;
	bool dual = device_property_present(dev, "honor,dual-radio");
	int i;

	BUILD_BUG_ON(ARRAY_SIZE(ylp_rails) != YLP_RAILS);

	radio = devm_kzalloc(dev, sizeof(*radio), GFP_KERNEL);
	if (!radio)
		return -ENOMEM;

	radio->dev = dev;
	radio->map = devm_regmap_init_i2c(client, &ylp_regmap);
	if (IS_ERR(radio->map))
		return PTR_ERR(radio->map);
	for (i = 0; i < ARRAY_SIZE(ylp_rails); i++) {
		radio->rails[i] = devm_regulator_get_optional(dev, ylp_rails[i].name);
		if (IS_ERR(radio->rails[i]))
			return dev_err_probe(dev, PTR_ERR(radio->rails[i]),
					     "missing %s\n", ylp_rails[i].name);
	}
	if (device_property_present(dev, "pinctrl-1")) {
		radio->pins = devm_pinctrl_get(dev);
		if (IS_ERR(radio->pins))
			return PTR_ERR(radio->pins);
		radio->wlan_on = pinctrl_lookup_state(radio->pins, "wlan-on");
		if (IS_ERR(radio->wlan_on))
			return PTR_ERR(radio->wlan_on);
		radio->wlan_off = pinctrl_lookup_state(radio->pins, "wlan-off");
		if (IS_ERR(radio->wlan_off))
			return PTR_ERR(radio->wlan_off);
		cfg.targets = dual ? dual_targets : wlan_targets;
	} else if (dual) {
		return -EINVAL;
	}
	if (!radio->pins || dual) {
		radio->bt_en = devm_gpiod_get(dev, "bt-enable", GPIOD_ASIS);
		if (IS_ERR(radio->bt_en))
			return dev_err_probe(dev, PTR_ERR(radio->bt_en), "missing BT_EN\n");
	}

	radio->power.step = ylp_step_hw;
	cfg.drvdata = &radio->power;
	seq = devm_pwrseq_device_register(dev, &cfg);
	if (IS_ERR(seq))
		return PTR_ERR(seq);
	dev_info(dev, "WCN7861 %s sequencer ready\n",
		 dual ? "WLAN+BT" : cfg.targets[0]->name);
	return 0;
}

static const struct of_device_id ylp_of_match[] = {
	{ .compatible = "honor,ylp-w00-sd360tr" },
	{ }
};
MODULE_DEVICE_TABLE(of, ylp_of_match);

static struct i2c_driver ylp_driver = {
	.probe = ylp_probe,
	.driver = {
		.name = "ylp-wcn7861",
		.of_match_table = ylp_of_match,
	},
};
module_i2c_driver(ylp_driver);

MODULE_DESCRIPTION("Honor YLP-W00 WCN7861 and SD360TR sequencer");
MODULE_LICENSE("GPL");
