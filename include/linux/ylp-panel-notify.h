/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_YLP_PANEL_NOTIFY_H
#define _LINUX_YLP_PANEL_NOTIFY_H

#include <linux/notifier.h>

#define YLP_PANEL_POWER_OFF	0
#define YLP_PANEL_POWER_ON	1

int ylp_panel_register_power_notifier(struct notifier_block *nb);
int ylp_panel_unregister_power_notifier(struct notifier_block *nb);

#endif /* _LINUX_YLP_PANEL_NOTIFY_H */
