/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Optional Windows "Wireless" RNDIS descriptor quirk for the RNDIS gadget
 * function (wceis configfs attribute), added for YLP-W00 host compatibility.
 * The common RNDIS function keeps its standard CDC ACM descriptors unless
 * userspace opts in through this attribute.
 */
#ifndef _F_RNDIS_QUIRK_H
#define _F_RNDIS_QUIRK_H

#include <linux/configfs.h>
#include <linux/kstrtox.h>
#include <linux/mutex.h>
#include <linux/sysfs.h>
#include <linux/usb/ch9.h>

#include "u_rndis.h"

static inline struct f_rndis_opts *
to_f_rndis_opts(struct config_item *item)
{
	return container_of(to_config_group(item), struct f_rndis_opts,
			    func_inst.group);
}

static inline void
f_rndis_quirk_set_class_descriptors(struct f_rndis_opts *opts,
				    struct usb_interface_descriptor *control_intf,
				    struct usb_interface_assoc_descriptor *iad)
{
	if (opts->wceis) {
		/* "Wireless" RNDIS; auto-detected by Windows */
		iad->bFunctionClass = USB_CLASS_WIRELESS_CONTROLLER;
		iad->bFunctionSubClass = 0x01;
		iad->bFunctionProtocol = 0x03;
		control_intf->bInterfaceClass = USB_CLASS_WIRELESS_CONTROLLER;
		control_intf->bInterfaceSubClass = 0x01;
		control_intf->bInterfaceProtocol = 0x03;
	} else {
		iad->bFunctionClass = opts->class;
		iad->bFunctionSubClass = opts->subclass;
		iad->bFunctionProtocol = opts->protocol;
		control_intf->bInterfaceClass = USB_CLASS_COMM;
		control_intf->bInterfaceSubClass = USB_CDC_SUBCLASS_ACM;
		control_intf->bInterfaceProtocol = USB_CDC_ACM_PROTO_VENDOR;
	}
}

/* f_rndis_opts_wceis */
static ssize_t rndis_opts_wceis_show(struct config_item *item, char *page)
{
	struct f_rndis_opts *opts = to_f_rndis_opts(item);
	int ret;

	mutex_lock(&opts->lock);
	ret = sysfs_emit(page, "%d\n", opts->wceis);
	mutex_unlock(&opts->lock);
	return ret;
}

static ssize_t rndis_opts_wceis_store(struct config_item *item,
				      const char *page, size_t len)
{
	struct f_rndis_opts *opts = to_f_rndis_opts(item);
	u8 val;
	int ret;

	mutex_lock(&opts->lock);
	if (opts->refcnt) {
		ret = -EBUSY;
		goto out;
	}
	ret = kstrtou8(page, 0, &val);
	if (ret)
		goto out;
	opts->wceis = !!val;
	ret = len;
out:
	mutex_unlock(&opts->lock);
	return ret;
}
CONFIGFS_ATTR(rndis_opts_, wceis);

#endif /* _F_RNDIS_QUIRK_H */
