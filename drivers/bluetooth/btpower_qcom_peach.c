// SPDX-License-Identifier: GPL-2.0-only
/*
 * Honor YLP-W00 Qualcomm Peach BT power compatibility driver.
 *
 * This is a mainline replacement for the vendor private btpower.ko.  It
 * implements the /dev/btpower ioctl ABI used by the Android QTI/Honor
 * Bluetooth HAL, the BT power/reset/clock/regulator sequence, rfkill and
 * the minimal sysfs attributes expected by the vendor userspace while
 * keeping the mainline GENI UART exposed as /dev/ttyHS0.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/rfkill.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

/* Raw ioctl numbers used by the vendor btpower.ko ABI. */
#define BTPOWER_IOCTL_NOOP			0xbfac
#define BTPOWER_IOCTL_BT_PWR_CTRL		0xbfad
#define BTPOWER_IOCTL_UPDATE_SOC_VER		0xbfae
#define BTPOWER_IOCTL_GET_CHIPSET_ID		0xbfaf
#define BTPOWER_IOCTL_CHECK_SW_CTRL		0xbfb0
#define BTPOWER_IOCTL_GET_POWER_SRCS		0xbfb1
#define BTPOWER_IOCTL_FMD_OPERATION		0xbfb2
#define BTPOWER_IOCTL_SET_IPA_TCS_INFO		0xbfc0
#define BTPOWER_IOCTL_BT_KERNEL_PANIC		0xbfc1
#define BTPOWER_IOCTL_UWB_KERNEL_PANIC		0xbfc2
#define BTPOWER_IOCTL_UWB_PWR_CTRL		0xbfe1
#define BTPOWER_IOCTL_BT_REGISTER_CLIENT	0xbfe2
#define BTPOWER_IOCTL_UWB_REGISTER_CLIENT	0xbfe3
#define BTPOWER_IOCTL_BT_ACCESS_CTRL		0xbfe4
#define BTPOWER_IOCTL_UWB_ACCESS_CTRL		0xbfe5
#define BTPOWER_IOCTL_UWB_GET_SSR_STATE		0xbfe6

#define BTPOWER_POWER_OFF			0
#define BTPOWER_POWER_ON			1
#define BTPOWER_POWER_RETENTION			2

#define BTPOWER_CHIPSET_ID_LEN			32
#define BTPOWER_POWER_SRCS_LEN			0x1b0

struct btpower_state {
	struct device *dev;
	struct miscdevice misc;
	struct mutex lock;
	struct gpio_desc *bt_reset;
	struct gpio_desc *wl_reset;
	struct gpio_desc *sw_ctrl;
	struct gpio_desc *fmd_clk;
	struct clk *rf_clk;
	struct regulator_bulk_data vregs[6];
	struct regulator *boost;
	struct rfkill *rfkill;
	char chipset_id[BTPOWER_CHIPSET_ID_LEN];
	u32 soc_version;
	bool powered;
	bool boost_enabled;
	bool bt_client;
	bool uwb_client;
};

static const char * const btpower_vreg_names[] = {
	"bt-vdd-aon",
	"bt-vdd-wlan-aon",
	"bt-vdd18-aon",
	"bt-vdd12-io",
	"bt-vdd-rfa1p25",
	"bt-vdd-rfa1p8",
};

static int btpower_set_power(struct btpower_state *st, bool on)
{
	int ret;

	mutex_lock(&st->lock);
	if (st->powered == on) {
		mutex_unlock(&st->lock);
		return 0;
	}

	if (on) {
		ret = regulator_bulk_enable(ARRAY_SIZE(st->vregs), st->vregs);
		if (ret) {
			dev_err(st->dev, "failed to enable BT regulators: %d\n", ret);
			goto out_unlock;
		}

		if (!IS_ERR_OR_NULL(st->rf_clk)) {
			ret = clk_prepare_enable(st->rf_clk);
			if (ret) {
				dev_err(st->dev, "failed to enable BT RF clock: %d\n", ret);
				goto err_regs;
			}
		}

		if (!IS_ERR_OR_NULL(st->boost)) {
			ret = regulator_set_voltage(st->boost, 4200000, 4200000);
			if (ret) {
				dev_err(st->dev, "failed to set boostbypass 4.2V: %d\n", ret);
				goto err_clk;
			}
			ret = regulator_enable(st->boost);
			if (ret) {
				dev_err(st->dev, "failed to enable boostbypass: %d\n", ret);
				goto err_clk;
			}
			st->boost_enabled = true;
		}

		gpiod_set_value_cansleep(st->wl_reset, 1);
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(st->bt_reset, 0);
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(st->bt_reset, 1);
		msleep(5);
		gpiod_set_value_cansleep(st->sw_ctrl, 1);
		if (st->fmd_clk)
			gpiod_set_value_cansleep(st->fmd_clk, 0);

		st->powered = true;
		dev_info(st->dev, "BT power on\n");
	} else {
		gpiod_set_value_cansleep(st->sw_ctrl, 0);
		gpiod_set_value_cansleep(st->bt_reset, 0);
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(st->wl_reset, 0);
		if (st->boost_enabled && !IS_ERR_OR_NULL(st->boost)) {
			ret = regulator_disable(st->boost);
			if (ret)
				dev_warn(st->dev, "failed to disable boostbypass: %d\n", ret);
			st->boost_enabled = false;
		}
		if (!IS_ERR_OR_NULL(st->rf_clk))
			clk_disable_unprepare(st->rf_clk);
		regulator_bulk_disable(ARRAY_SIZE(st->vregs), st->vregs);
		st->powered = false;
		dev_info(st->dev, "BT power off\n");
	}

	mutex_unlock(&st->lock);
	return 0;

err_clk:
	if (!IS_ERR_OR_NULL(st->rf_clk))
		clk_disable_unprepare(st->rf_clk);
err_regs:
	regulator_bulk_disable(ARRAY_SIZE(st->vregs), st->vregs);
out_unlock:
	mutex_unlock(&st->lock);
	return ret;
}

static int btpower_rfkill_set_block(void *data, bool blocked)
{
	struct btpower_state *st = data;

	return btpower_set_power(st, !blocked);
}

static const struct rfkill_ops btpower_rfkill_ops = {
	.set_block = btpower_rfkill_set_block,
};

static long btpower_ioctl(struct file *file, unsigned int cmd,
			  unsigned long arg)
{
	struct btpower_state *st = file->private_data;
	void __user *uarg = (void __user *)arg;
	u32 val;
	int ret = 0;

	switch (cmd) {
	case BTPOWER_IOCTL_NOOP:
		return 0;
	case BTPOWER_IOCTL_BT_PWR_CTRL:
		if (arg > BTPOWER_POWER_RETENTION)
			return -EINVAL;
		if (arg == BTPOWER_POWER_RETENTION)
			return st->powered ? 0 : btpower_set_power(st, true);
		return btpower_set_power(st, arg == BTPOWER_POWER_ON);
	case BTPOWER_IOCTL_UPDATE_SOC_VER:
		val = (u32)arg;
		st->soc_version = val;
		dev_info(st->dev, "BT SoC version updated: 0x%x\n", val);
		return 0;
	case BTPOWER_IOCTL_GET_CHIPSET_ID:
		if (copy_to_user(uarg, st->chipset_id,
				 sizeof(st->chipset_id)))
			return -EFAULT;
		return 0;
	case BTPOWER_IOCTL_CHECK_SW_CTRL:
		return gpiod_get_value_cansleep(st->sw_ctrl);
	case BTPOWER_IOCTL_GET_POWER_SRCS: {
		u8 __user *buf = uarg;
		u8 *tmp = kzalloc(BTPOWER_POWER_SRCS_LEN, GFP_KERNEL);

		if (!tmp)
			return -ENOMEM;
		ret = copy_to_user(buf, tmp, BTPOWER_POWER_SRCS_LEN) ?
		      -EFAULT : 0;
		kfree(tmp);
		return ret;
	}
	case BTPOWER_IOCTL_FMD_OPERATION:
		return 0;
	case BTPOWER_IOCTL_SET_IPA_TCS_INFO:
		return 0;
	case BTPOWER_IOCTL_BT_KERNEL_PANIC:
	case BTPOWER_IOCTL_UWB_KERNEL_PANIC:
		dev_warn(st->dev, "ignoring vendor crash ioctl 0x%x\n", cmd);
		return 0;
	case BTPOWER_IOCTL_UWB_PWR_CTRL:
		return 0;
	case BTPOWER_IOCTL_BT_REGISTER_CLIENT:
		st->bt_client = true;
		return 0;
	case BTPOWER_IOCTL_UWB_REGISTER_CLIENT:
		st->uwb_client = true;
		return 0;
	case BTPOWER_IOCTL_BT_ACCESS_CTRL:
	case BTPOWER_IOCTL_UWB_ACCESS_CTRL:
		if (arg != 1 && arg != 2)
			return -EINVAL;
		return 0;
	case BTPOWER_IOCTL_UWB_GET_SSR_STATE:
		val = 0;
		return copy_to_user(uarg, &val, sizeof(val)) ?
		       -EFAULT : 0;
	default:
		dev_dbg(st->dev, "unknown ioctl 0x%x arg 0x%lx\n", cmd, arg);
		return -ENOTTY;
	}
}

static long btpower_compat_ioctl(struct file *file, unsigned int cmd,
				 unsigned long arg)
{
	return btpower_ioctl(file, cmd, arg);
}

static int btpower_open(struct inode *inode, struct file *file)
{
	file->private_data = container_of(file->private_data,
					  struct btpower_state, misc);
	return 0;
}

static const struct file_operations btpower_fops = {
	.owner = THIS_MODULE,
	.open = btpower_open,
	.unlocked_ioctl = btpower_ioctl,
	.compat_ioctl = btpower_compat_ioctl,
	.llseek = noop_llseek,
};

static ssize_t extldo_show(struct device *dev,
			   struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "false\n");
}
static DEVICE_ATTR_RO(extldo);

static int btpower_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct btpower_state *st;
	const char *chipset;
	int ret, i;

	st = devm_kzalloc(dev, sizeof(*st), GFP_KERNEL);
	if (!st)
		return -ENOMEM;
	st->dev = dev;
	mutex_init(&st->lock);

	if (!of_property_read_string(dev->of_node, "honor,bt-chipset", &chipset))
		strscpy(st->chipset_id, chipset, sizeof(st->chipset_id));
	else
		strscpy(st->chipset_id, "peach", sizeof(st->chipset_id));

	st->bt_reset = devm_gpiod_get(dev, "bt-reset", GPIOD_OUT_LOW);
	if (IS_ERR(st->bt_reset))
		return dev_err_probe(dev, PTR_ERR(st->bt_reset),
				     "failed to get bt-reset gpio\n");
	st->wl_reset = devm_gpiod_get(dev, "wl-reset", GPIOD_OUT_LOW);
	if (IS_ERR(st->wl_reset))
		return dev_err_probe(dev, PTR_ERR(st->wl_reset),
				     "failed to get wl-reset gpio\n");
	st->sw_ctrl = devm_gpiod_get(dev, "bt-sw-ctrl", GPIOD_OUT_LOW);
	if (IS_ERR(st->sw_ctrl))
		return dev_err_probe(dev, PTR_ERR(st->sw_ctrl),
				     "failed to get bt-sw-ctrl gpio\n");
	st->fmd_clk = devm_gpiod_get_optional(dev, "bt-fmd-clk", GPIOD_OUT_LOW);
	if (IS_ERR(st->fmd_clk))
		return dev_err_probe(dev, PTR_ERR(st->fmd_clk),
				     "failed to get bt-fmd-clk gpio\n");

	st->rf_clk = devm_clk_get_optional(dev, "rf_clk1");
	if (IS_ERR(st->rf_clk))
		return dev_err_probe(dev, PTR_ERR(st->rf_clk),
				     "failed to get RF clock\n");

	st->boost = devm_regulator_get_optional(dev, "bt-pa-boostbypass");
	if (IS_ERR(st->boost))
		return dev_err_probe(dev, PTR_ERR(st->boost),
				     "failed to get BT boostbypass supply\n");

	for (i = 0; i < ARRAY_SIZE(st->vregs); i++)
		st->vregs[i].supply = btpower_vreg_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(st->vregs), st->vregs);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get BT regulators\n");

	st->rfkill = rfkill_alloc("btpower", dev, RFKILL_TYPE_BLUETOOTH,
				  &btpower_rfkill_ops, st);
	if (!st->rfkill)
		return -ENOMEM;
	rfkill_init_sw_state(st->rfkill, false);
	ret = rfkill_register(st->rfkill);
	if (ret) {
		rfkill_destroy(st->rfkill);
		return dev_err_probe(dev, ret, "failed to register rfkill\n");
	}

	ret = device_create_file(dev, &dev_attr_extldo);
	if (ret) {
		rfkill_unregister(st->rfkill);
		rfkill_destroy(st->rfkill);
		return ret;
	}

	st->misc.minor = MISC_DYNAMIC_MINOR;
	st->misc.name = "btpower";
	st->misc.fops = &btpower_fops;
	st->misc.parent = dev;
	st->misc.mode = 0660;
	ret = misc_register(&st->misc);
	if (ret) {
		device_remove_file(dev, &dev_attr_extldo);
		rfkill_unregister(st->rfkill);
		rfkill_destroy(st->rfkill);
		return ret;
	}
	platform_set_drvdata(pdev, st);
	dev_info(dev, "registered btpower compat driver\n");
	return 0;
}

static void btpower_remove(struct platform_device *pdev)
{
	struct btpower_state *st = platform_get_drvdata(pdev);

	misc_deregister(&st->misc);
	device_remove_file(&pdev->dev, &dev_attr_extldo);
	rfkill_unregister(st->rfkill);
	rfkill_destroy(st->rfkill);
	btpower_set_power(st, false);
}

static const struct of_device_id btpower_of_match[] = {
	{ .compatible = "qcom,peach-bt" },
	{ }
};
MODULE_DEVICE_TABLE(of, btpower_of_match);

static struct platform_driver btpower_driver = {
	.probe = btpower_probe,
	.remove = btpower_remove,
	.driver = {
		.name = "btpower-qcom-peach",
		.of_match_table = btpower_of_match,
	},
};
module_platform_driver(btpower_driver);

MODULE_DESCRIPTION("Honor Qualcomm Peach BT power compatibility driver");
MODULE_LICENSE("GPL");
