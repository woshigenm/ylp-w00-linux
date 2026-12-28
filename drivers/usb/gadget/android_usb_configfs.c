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
#include <linux/spinlock.h>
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

#define ANDROID_USB_STATE_QUEUE_LEN	32

static atomic_t android_usb_state =
	ATOMIC_INIT(ANDROID_USB_STATE_DISCONNECTED);
static atomic_t android_usb_notified_state = ATOMIC_INIT(-1);

static DEFINE_SPINLOCK(android_usb_state_lock);
static u8 android_usb_state_queue[ANDROID_USB_STATE_QUEUE_LEN];
static unsigned int android_usb_queue_head;
static unsigned int android_usb_queue_tail;
static unsigned int android_usb_queue_count;

static void android_usb_uevent_work_fn(struct work_struct *work);
static DECLARE_WORK(android_usb_uevent_work, android_usb_uevent_work_fn);

static bool android_usb_emit_state(int state)
{
	int previous;
	const char *name;
	char env_str[32];
	char *envp[2];

	if (!android_usb_dev)
		return false;
	if (state < ANDROID_USB_STATE_DISCONNECTED ||
	    state > ANDROID_USB_STATE_CONFIGURED)
		return false;

	previous = atomic_xchg(&android_usb_notified_state, state);
	if (previous == state)
		return true;

	name = android_usb_state_names[state];
	snprintf(env_str, sizeof(env_str), "USB_STATE=%s", name);
	envp[0] = env_str;
	envp[1] = NULL;

	kobject_uevent_env(&android_usb_dev->kobj, KOBJ_CHANGE, envp);
	sysfs_notify(&android_usb_dev->kobj, NULL, "state");
	dev_info(android_usb_dev, "USB_STATE=%s\n", name);
	return true;
}

static void android_usb_uevent_work_fn(struct work_struct *work)
{
	while (true) {
		unsigned long flags;
		unsigned int state;

		spin_lock_irqsave(&android_usb_state_lock, flags);
		if (!android_usb_queue_count) {
			spin_unlock_irqrestore(&android_usb_state_lock, flags);
			break;
		}
		state = android_usb_state_queue[android_usb_queue_head];
		android_usb_queue_head =
			(android_usb_queue_head + 1) % ANDROID_USB_STATE_QUEUE_LEN;
		android_usb_queue_count--;
		spin_unlock_irqrestore(&android_usb_state_lock, flags);

		if (!android_usb_emit_state(state))
			break;
	}
}

void android_usb_configfs_set_state(enum android_usb_configfs_state state)
{
	unsigned long flags;
	unsigned int tail;

	if (state < ANDROID_USB_STATE_DISCONNECTED ||
	    state > ANDROID_USB_STATE_CONFIGURED)
		return;

	atomic_set(&android_usb_state, state);

	spin_lock_irqsave(&android_usb_state_lock, flags);
	if (android_usb_queue_count) {
		tail = (android_usb_queue_tail + ANDROID_USB_STATE_QUEUE_LEN - 1) %
		       ANDROID_USB_STATE_QUEUE_LEN;
		if (android_usb_state_queue[tail] == state) {
			spin_unlock_irqrestore(&android_usb_state_lock, flags);
			return;
		}
	}
	if (android_usb_queue_count == ANDROID_USB_STATE_QUEUE_LEN) {
		android_usb_queue_head =
			(android_usb_queue_head + 1) % ANDROID_USB_STATE_QUEUE_LEN;
		android_usb_queue_count--;
	}
	android_usb_state_queue[android_usb_queue_tail] = state;
	android_usb_queue_tail =
		(android_usb_queue_tail + 1) % ANDROID_USB_STATE_QUEUE_LEN;
	android_usb_queue_count++;
	spin_unlock_irqrestore(&android_usb_state_lock, flags);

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

static void __exit android_usb_configfs_exit(void)
{
	cancel_work_sync(&android_usb_uevent_work);
	if (android_usb_dev) {
		device_destroy(android_usb_class, android_usb_dev->devt);
		android_usb_dev = NULL;
	}
	if (android_usb_class) {
		class_destroy(android_usb_class);
		android_usb_class = NULL;
	}
}
module_exit(android_usb_configfs_exit);

MODULE_DESCRIPTION("Android USB configfs uevent compatibility");
MODULE_LICENSE("GPL");
