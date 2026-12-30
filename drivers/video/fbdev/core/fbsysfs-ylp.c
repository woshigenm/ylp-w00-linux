// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Honor YLP-W00 display ABI sysfs attributes.
 */

#include <linux/device.h>
#include <linux/sysfs.h>

#include "fbsysfs-ylp.h"

static const char lcd_fps_scence_attr[] =
	"current_fps:120;default_fps:60;support_fps_list:60,90,120,144,165";
static const char lcd_display_type_attr[] = "panel_index:0";

static ssize_t lcd_fps_scence_show(struct device *device,
				   struct device_attribute *attr, char *buf)
{
	/*
	 * Honor's hwdisplay AIDL service reports panel refresh capabilities
	 * to AGPService as "current_fps:<n>;default_fps:<n>;support_fps_list:<list>".
	 * AGP refuses to parse dynamic_fps_config and rejects app frame rate
	 * requests above 60 Hz when this node is missing.
	 */
	return sysfs_emit(buf, lcd_fps_scence_attr);
}

static ssize_t lcd_fps_scence_store(struct device *device,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	/* Mode switching is driven through DRM/SurfaceFlinger; accept writes. */
	return count;
}

static DEVICE_ATTR_RW(lcd_fps_scence);

static ssize_t lcd_display_type_show(struct device *device,
				     struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, lcd_display_type_attr);
}

static DEVICE_ATTR_RO(lcd_display_type);

static struct attribute *fb_device_ylp_attrs[] = {
	&dev_attr_lcd_fps_scence.attr,
	&dev_attr_lcd_display_type.attr,
	NULL,
};

const struct attribute_group fb_device_ylp_group = {
	.attrs = fb_device_ylp_attrs,
};
