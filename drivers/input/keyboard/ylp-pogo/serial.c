// SPDX-License-Identifier: GPL-2.0-only
/* Explicit opt-in. Active mode owns only the YLP-W00 pogo link. */
#include <linux/delay.h>
#include <linux/pinctrl/consumer.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include "rx.h"

static bool active;
module_param(active, bool, 0400);
MODULE_PARM_DESC(active, "Enable YLP pogo power and stock UART negotiation");

static bool listen;
module_param(listen, bool, 0400);
MODULE_PARM_DESC(listen, "Use an externally prepared YLP pogo RX path");

struct pogo_board {
	struct pogo_port port;
	struct gpio_desc *detect;
	struct gpio_desc *enable;
	struct regulator *data;
	int irq;
	struct pinctrl *pins;
	struct pinctrl_state *rx, *tx, *idle;
	bool voted, stopped;
};

static struct pogo_board *board(struct serdev_device *s)
{
	struct pogo_port *port = serdev_device_get_drvdata(s);

	return container_of(port, struct pogo_board, port);
}

static int level(struct pogo_port *p)
{
	struct pogo_board *b = container_of(p, struct pogo_board, port);

	return gpiod_get_raw_value_cansleep(b->detect);
}

static bool power_good(struct pogo_port *p)
{
	struct pogo_board *b = container_of(p, struct pogo_board, port);

	/*
	 * Active mode requires the data supply in prepare(); listen mode relies on
	 * an externally prepared link and may omit it entirely.
	 */
	if (!b->data)
		return true;
	return gpiod_get_raw_value_cansleep(b->enable) == 1 &&
		regulator_is_enabled(b->data) > 0 &&
		regulator_get_voltage(b->data) == 1800000;
}

static int switch_bus(struct pogo_port *p, bool tx)
{
	struct pogo_board *b = container_of(p, struct pogo_board, port);

	return pinctrl_select_state(b->pins, tx ? b->tx : b->rx);
}

static int switch_power(struct pogo_port *p, bool on)
{
	struct pogo_board *b = container_of(p, struct pogo_board, port);
	int ret;

	ret = gpiod_direction_output_raw(b->enable, on);
	if (!ret)
		usleep_range(10000, 10500);
	return ret;
}

static void unprepare(struct pogo_board *b)
{
	int ret;

	if (!b->voted)
		return;
	ret = pinctrl_select_state(b->pins, b->idle);
	if (ret)
		dev_warn(&b->port.uart->dev, "idle state: %d\n", ret);
	if (b->data) {
		ret = regulator_disable(b->data);
		if (ret)
			dev_warn(&b->port.uart->dev, "data supply release: %d\n", ret);
	}
	b->voted = false;
}

static int prepare(struct pogo_board *b)
{
	struct device *dev = &b->port.uart->dev;
	int ret;

	b->pins = devm_pinctrl_get(dev);
	if (IS_ERR(b->pins))
		return PTR_ERR(b->pins);
	b->rx = pinctrl_lookup_state(b->pins, "rx");
	if (IS_ERR(b->rx))
		return PTR_ERR(b->rx);
	b->tx = pinctrl_lookup_state(b->pins, "tx");
	if (IS_ERR(b->tx))
		return PTR_ERR(b->tx);
	b->idle = pinctrl_lookup_state(b->pins, "idle");
	if (IS_ERR(b->idle))
		return PTR_ERR(b->idle);

	if (!b->data)
		return -ENODEV;
	ret = gpiod_direction_output_raw(b->enable, 0);
	if (ret)
		return ret;
	ret = regulator_set_voltage(b->data, 1800000, 1800000);
	if (ret)
		return ret;
	ret = regulator_enable(b->data);
	if (ret)
		return ret;
	b->voted = true;
	ret = switch_bus(&b->port, false);
	if (ret)
		return ret;
	b->port.direction = switch_bus;
	b->port.power = switch_power;
	return 0;
}

static irqreturn_t changed(int irq, void *data)
{
	struct pogo_board *b = data;

	pogo_edge(&b->port);
	return IRQ_HANDLED;
}

static ssize_t counts_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct pogo_port *p = dev_get_drvdata(dev);

	return pogo_counts(p->rx, buf);
}
static DEVICE_ATTR_RO(counts);
static struct attribute *pogo_attrs[] = { &dev_attr_counts.attr, NULL };
ATTRIBUTE_GROUPS(pogo);

static int pogo_probe(struct serdev_device *s)
{
	struct device *dev = &s->dev;
	struct pogo_board *b;
	int ret;

	if (listen == active || !of_machine_is_compatible("honor,ylp-w00"))
		return -ENODEV;
	if (active && !of_device_is_compatible(dev->of_node, "honor,ylp-pogo"))
		return -ENODEV;
	b = devm_kzalloc(dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->detect = devm_gpiod_get(dev, "detect", GPIOD_ASIS);
	if (IS_ERR(b->detect))
		return PTR_ERR(b->detect);
	b->enable = devm_gpiod_get(dev, "power-sense", GPIOD_ASIS);
	if (IS_ERR(b->enable))
		return PTR_ERR(b->enable);
	b->data = devm_regulator_get_optional(dev, "keyboard-data");
	if (IS_ERR(b->data)) {
		if (PTR_ERR(b->data) == -ENODEV)
			b->data = NULL;
		else
			return PTR_ERR(b->data);
	}
	b->irq = gpiod_to_irq(b->detect);
	if (b->irq < 0)
		return b->irq;
	b->port.rx = pogo_create(dev);
	if (IS_ERR(b->port.rx))
		return PTR_ERR(b->port.rx);
	b->port.uart = s;
	b->port.level = level;
	b->port.power_good = power_good;
	pogo_port_init(&b->port);
	serdev_device_set_drvdata(s, &b->port);
	serdev_device_set_client_ops(s, &pogo_ops);
	if (active) {
		ret = prepare(b);
		if (ret)
			goto destroy;
	}
	ret = serdev_device_open(s);
	if (ret)
		goto destroy;
	if (serdev_device_set_baudrate(s, 460800) != 460800) {
		ret = -ERANGE;
		goto close;
	}
	serdev_device_set_flow_control(s, false);
	ret = serdev_device_set_parity(s, SERDEV_PARITY_NONE);
	if (ret)
		goto close;
	ret = request_threaded_irq(b->irq, NULL, changed,
				   IRQF_ONESHOT | IRQF_TRIGGER_RISING |
				   IRQF_TRIGGER_FALLING | IRQF_NO_AUTOEN,
				   "ylp-pogo-detect", b);
	if (ret)
		goto close;
	pogo_edge(&b->port);
	enable_irq(b->irq);
	return 0;

close:
	serdev_device_close(s);
destroy:
	unprepare(b);
	pogo_destroy(b->port.rx);
	return ret;
}

static void pogo_shutdown(struct serdev_device *s)
{
	struct pogo_board *b = board(s);

	if (!b->stopped) {
		free_irq(b->irq, b);
		pogo_port_stop(&b->port);
		serdev_device_close(s);
		unprepare(b);
		b->stopped = true;
	}
}

static void pogo_remove(struct serdev_device *s)
{
	pogo_shutdown(s);
	pogo_destroy(board(s)->port.rx);
}

static const struct of_device_id ylp_match[] = {
	{ .compatible = "honor,ylp-pogo-rx" },
	{ .compatible = "honor,ylp-pogo" },
	{}
};
MODULE_DEVICE_TABLE(of, ylp_match);

static struct serdev_device_driver pogo_driver = {
	.probe = pogo_probe,
	.remove = pogo_remove,
	.shutdown = pogo_shutdown,
	.driver = {
		.name = "ylp-pogo",
		.of_match_table = ylp_match,
		.dev_groups = pogo_groups,
		.suppress_bind_attrs = true,
	},
};
module_serdev_device_driver(pogo_driver);
MODULE_DESCRIPTION("Honor YLP-W00 pogo serial keyboard and touchpad");
MODULE_LICENSE("GPL");
