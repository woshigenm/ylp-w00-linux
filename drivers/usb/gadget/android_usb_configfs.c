// SPDX-License-Identifier: GPL-2.0+
/*
 * Minimal Android USB configfs/uevent compatibility layer.
 *
 * Android userspace's UsbService creates UsbDeviceManager only when
 * /sys/class/android_usb exists, and observes USB_STATE uevents from
 * /devices/virtual/android_usb/android0.  Configfs gadget bind/configure/
 * disconnect transitions are exported through this class so the stock
 * UsbDeviceManager/MtpService path can run on mainline kernels.
 */
#include <linux/atomic.h>
#include <linux/device.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/workqueue.h>
#include <linux/sysfs.h>
#include <linux/usb/android_usb_configfs.h>

static struct class *android_usb_class;
static struct device *android_usb_dev;

static const char *const android_usb_state_names[] = {
	[ANDROID_USB_STATE_DISCONNECTED] = "DISCONNECTED",
	[ANDROID_USB_STATE_CONNECTED] = "CONNECTED",
	[ANDROID_USB_STATE_CONFIGURED] = "CONFIGURED",
};

static atomic_t android_usb_state =
	ATOMIC_INIT(ANDROID_USB_STATE_DISCONNECTED);
static atomic_t android_usb_notified_state = ATOMIC_INIT(-1);

static void android_usb_uevent_work_fn(struct work_struct *work);
static DECLARE_WORK(android_usb_uevent_work, android_usb_uevent_work_fn);

static void android_usb_uevent_work_fn(struct work_struct *work)
{
	int state = atomic_read(&android_usb_state);
	int previous;
	const char *name;
	char env_str[32];
	char *envp[2];

	if (!android_usb_dev)
		return;

	if (state < ANDROID_USB_STATE_DISCONNECTED ||
	    state > ANDROID_USB_STATE_CONFIGURED)
		return;

	previous = atomic_xchg(&android_usb_notified_state, state);
	if (previous == state)
		return;

	name = android_usb_state_names[state];
	snprintf(env_str, sizeof(env_str), "USB_STATE=%s", name);
	envp[0] = env_str;
	envp[1] = NULL;

	kobject_uevent_env(&android_usb_dev->kobj, KOBJ_CHANGE, envp);
	sysfs_notify(&android_usb_dev->kobj, NULL, "state");
	dev_info(android_usb_dev, "USB_STATE=%s\n", name);
}

void android_usb_configfs_set_state(enum android_usb_configfs_state state)
{
	if (state < ANDROID_USB_STATE_DISCONNECTED ||
	    state > ANDROID_USB_STATE_CONFIGURED)
		return;

	atomic_set(&android_usb_state, state);
	schedule_work(&android_usb_uevent_work);
}
EXPORT_SYMBOL_GPL(android_usb_configfs_set_state);

static ssize_t state_show(struct device *dev,
			  struct device_attribute *attr, char *buf)
{
	int state = atomic_read(&android_usb_state);

	if (state < ANDROID_USB_STATE_DISCONNECTED ||
	    state > ANDROID_USB_STATE_CONFIGURED)
		state = ANDROID_USB_STATE_DISCONNECTED;
	return sysfs_emit(buf, "%s\n", android_usb_state_names[state]);
}
static DEVICE_ATTR_RO(state);

static ssize_t functions_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "none\n");
}
static DEVICE_ATTR_RO(functions);

static ssize_t switch_index_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "0\n");
}
static DEVICE_ATTR_RO(switch_index);

static ssize_t switch_request_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "0\n");
}

static ssize_t switch_request_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	return count;
}
static DEVICE_ATTR_RW(switch_request);

static ssize_t release_wakelock_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	return count;
}
static DEVICE_ATTR_WO(release_wakelock);

static struct attribute *android_usb_attrs[] = {
	&dev_attr_state.attr,
	&dev_attr_functions.attr,
	&dev_attr_switch_index.attr,
	&dev_attr_switch_request.attr,
	&dev_attr_release_wakelock.attr,
	NULL,
};

static const struct attribute_group android_usb_attr_group = {
	.attrs = android_usb_attrs,
};

static const struct attribute_group *android_usb_groups[] = {
	&android_usb_attr_group,
	NULL,
};

static int __init android_usb_configfs_init(void)
{
	android_usb_class = class_create("android_usb");
	if (IS_ERR(android_usb_class))
		return PTR_ERR(android_usb_class);

	android_usb_dev = device_create_with_groups(android_usb_class, NULL, 0,
						    NULL, android_usb_groups,
						    "android0");
	if (IS_ERR(android_usb_dev)) {
		int ret = PTR_ERR(android_usb_dev);

		android_usb_dev = NULL;
		class_destroy(android_usb_class);
		android_usb_class = NULL;
		return ret;
	}

	return 0;
}
module_init(android_usb_configfs_init);

MODULE_DESCRIPTION("Android USB configfs uevent compatibility");
MODULE_LICENSE("GPL");
