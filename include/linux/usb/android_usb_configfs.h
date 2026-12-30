/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Minimal Android USB configfs/uevent compatibility state for userspace
 * components (USBDeviceManager / MtpService) that expect the legacy
 * /sys/class/android_usb/android0 state interface.
 */
#ifndef _LINUX_USB_ANDROID_USB_CONFIGFS_H
#define _LINUX_USB_ANDROID_USB_CONFIGFS_H

#include <linux/string.h>
#include <linux/types.h>

enum android_usb_configfs_state {
	ANDROID_USB_STATE_DISCONNECTED = 0,
	ANDROID_USB_STATE_CONNECTED = 1,
	ANDROID_USB_STATE_CONFIGURED = 2,
};

#ifdef CONFIG_ANDROID_USB_CONFIGFS_UEVENT
void android_usb_configfs_set_state(enum android_usb_configfs_state state);
#else
static inline void
android_usb_configfs_set_state(enum android_usb_configfs_state state)
{
}
#endif

/* Android init.rc writes "none"; legacy users write an empty string. */
static inline bool android_usb_configfs_udc_is_unbind(const char *name)
{
	if (!name[0])
		return true;
#ifdef CONFIG_ANDROID_USB_CONFIGFS_UEVENT
	if (!strcmp(name, "none"))
		return true;
#endif
	return false;
}

#endif /* _LINUX_USB_ANDROID_USB_CONFIGFS_H */
