/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef YLP_POGO_RX_H
#define YLP_POGO_RX_H
#include <linux/serdev.h>
#include <linux/workqueue.h>

struct pogo_rx;
struct pogo_port {
	struct pogo_rx *rx;
	struct serdev_device *uart;
	int (*direction)(struct pogo_port *, bool tx);
	int (*power)(struct pogo_port *, bool enable);
	struct delayed_work settle;
	int (*level)(struct pogo_port *);
	bool (*power_good)(struct pogo_port *);
};
extern const struct serdev_device_ops pogo_ops;
struct pogo_rx *pogo_create(struct device *parent);
void pogo_port_init(struct pogo_port *port);
void pogo_edge(struct pogo_port *port);
void pogo_port_stop(struct pogo_port *port);
void pogo_destroy(struct pogo_rx *rx);
ssize_t pogo_counts(struct pogo_rx *rx, char *buf);
#endif
