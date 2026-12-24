/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Minimal Android USB configfs/uevent compatibility state for userspace
 * components (USBDeviceManager / MtpService) that expect the legacy
 * /sys/class/android_usb/android0 state interface.
 */
#ifndef _LINUX_USB_ANDROID_USB_CONFIGFS_H
#define _LINUX_USB_ANDROID_USB_CONFIGFS_H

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

#endif /* _LINUX_USB_ANDROID_USB_CONFIGFS_H */
