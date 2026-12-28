// SPDX-License-Identifier: GPL-2.0-only
/*
 * Honor THP hostprocessing touchscreen compatibility driver for YLP-W00.
 *
 * The stock stack uses an ILITEK AFE in hostprocessing mode: the kernel
 * transports raw AFE frames over SPI, while the vendor TouchService and
 * libthp_v4 perform the baseline/tracking/coordinate algorithm and report
 * finished touch points through /dev/input_mt_wrapper.  This driver keeps
 * that vendor ABI (/dev/thp, /dev/input_mt_wrapper and /sys/touchscreen)
 * on mainline Linux and turns wrapper reports into standard Type-B MT
 * input events.
 */

#include <linux/completion.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/refcount.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/ylp-panel-notify.h>

#define THP_IO_TYPE				0xB8
#define THP_IOCTL_CMD_GET_FRAME			_IOWR(THP_IO_TYPE, 0x01, struct thp_ioctl_get_frame_data)
#define THP_IOCTL_CMD_RESET			_IOW(THP_IO_TYPE, 0x02, u32)
#define THP_IOCTL_CMD_SET_TIMEOUT		_IOW(THP_IO_TYPE, 0x03, u32)
#define THP_IOCTL_CMD_SPI_SYNC			_IOWR(THP_IO_TYPE, 0x04, struct thp_ioctl_spi_sync_data)
#define THP_IOCTL_CMD_FINISH_NOTIFY		_IO(THP_IO_TYPE, 0x05)
#define THP_IOCTL_CMD_SET_BLOCK			_IOW(THP_IO_TYPE, 0x06, u32)
#define THP_IOCTL_CMD_SET_IRQ			_IOW(THP_IO_TYPE, 0x07, u32)
#define THP_IOCTL_CMD_GET_FRAME_COUNT		_IOW(THP_IO_TYPE, 0x08, u32)
#define THP_IOCTL_CMD_CLEAR_FRAME_BUFFER	_IOW(THP_IO_TYPE, 0x09, u32)
#define THP_IOCTL_CMD_GET_IRQ_GPIO_VALUE	_IOW(THP_IO_TYPE, 0x0a, u32)
#define THP_IOCTL_CMD_SET_SPI_SPEED		_IOW(THP_IO_TYPE, 0x0b, u32)
#define THP_IOCTL_CMD_SPI_SYNC_SSL_BL		_IOWR(THP_IO_TYPE, 0x0c, struct thp_ioctl_spi_sync_data)
#define THP_IOCTL_CMD_SET_AFE_STATUS		_IOW(THP_IO_TYPE, 0x0d, struct thp_ioctl_set_afe_status)
#define THP_IOCTL_CMD_MULTI_SPI_XFER_SYNC	_IOWR(THP_IO_TYPE, 0x0e, struct thp_ioctl_spi_msg_package)
#define THP_IOCTL_CMD_HW_LOCK			_IOW(THP_IO_TYPE, 0x0f, u32)
#define THP_IOCTL_CMD_SPI_SYNC_NO_LOCK		_IOWR(THP_IO_TYPE, 0x10, struct thp_ioctl_spi_sync_data)
#define THP_IOCTL_CMD_MULTI_SPI_XFER_SYNC_NO_LOCK _IOWR(THP_IO_TYPE, 0x11, struct thp_ioctl_spi_msg_package)
#define THP_IOCTL_CMD_GET_WORK_STATUS		_IOWR(THP_IO_TYPE, 0x12, u32)
#define THP_IOCTL_CMD_SET_RESUME_STATUS		_IOW(THP_IO_TYPE, 0x13, u32)
#define THP_IOCTL_CMD_SPI_CMD_LOCK_PROC		_IOWR(THP_IO_TYPE, 0x14, u32)
#define THP_IOCTL_CMD_AFE_SET_INIT_CONFIG	_IOW(THP_IO_TYPE, 0x15, struct thp_afe_init_config)

#define THP_INPUT_MT_WRAPPER_IO_TYPE		0xB9
#define THP_INPUT_MT_GET_IO_TYPE		0xBA
#define THP_INPUT_MT_SET_IO_TYPE		0xBB

#define THP_MT_WRAPPER_MAX_FINGERS		10
#define THP_MT_WRAPPER_MAX_X			2136
#define THP_MT_WRAPPER_MAX_Y			3200
#define THP_MT_WRAPPER_MAX_Z			100

enum thp_mt_wrapper_state {
	THP_MT_WRAPPER_STATE_DEFAULT,
	THP_MT_WRAPPER_STATE_FIRST_TOUCH = 1,
	THP_MT_WRAPPER_STATE_LAST_TOUCH = 2,
	THP_MT_WRAPPER_STATE_SAME_REPORT,
	THP_MT_WRAPPER_STATE_SAME_ZERO_REPORT,
};

struct thp_input_touch_data {
	unsigned char down;
	unsigned char valid;
	int x;
	int y;
	int pressure;
	int tracking_id;
	int hand_side;
	int major;
	int minor;
	int orientation;
	u16 tool_type;
	u16 tool_value;
};

struct thp_mt_wrapper_ioctl_touch_data {
	struct thp_input_touch_data touch[THP_MT_WRAPPER_MAX_FINGERS];
	enum thp_mt_wrapper_state state;
	int t_num;
	int down_num;
};

/* Vendor final pen frame; layout matches stock thp.ko (44 bytes). */
struct thp_mt_wrapper_ioctl_pen_data {
	int pen_inrange_status;	/* +0  */
	int tip_status;		/* +4  */
	int x;			/* +8  */
	int y;			/* +12 */
	int pressure;		/* +16 */
	s8  tilt_x;		/* +20 */
	s8  tilt_y;		/* +21 */
	u16 aux;		/* +22 */
	int tool_type;		/* +24 */
	int btn0_status;	/* +28 */
	int btn0_key;		/* +32 */
	int btn1_status;	/* +36 */
	int btn1_key;		/* +40 */
};

struct thp_input_dev_config {
	int abs_max_x;
	int abs_max_y;
	int abs_max_z;
	int tracking_id_max;
	int major_max;
	int minor_max;
	int orientation_min;
	int orientation_max;
	int tool_type_max;
};

struct thp_scene_info {
	int type;
	int status;
	int parameter;
};

struct thp_window_info {
	int x0;
	int y0;
	int x1;
	int y1;
};

struct thp_key_info {
	u16 key;
	u8 action;
};

struct thp_app_info {
	unsigned int len;
	char __user *buf;
};

struct thp_callback_event {
	int event_class;
	int event_code;
	char extra_info[32];
};

#define THP_INPUT_MT_WRAPPER_IOCTL_CMD_SET_COORDINATES \
	_IOWR(THP_INPUT_MT_WRAPPER_IO_TYPE, 0x01, struct thp_mt_wrapper_ioctl_touch_data)
#define THP_INPUT_MT_WRAPPER_IOCTL_READ_STATUS \
	_IOR(THP_INPUT_MT_WRAPPER_IO_TYPE, 0x02, u32)
#define THP_INPUT_MT_WRAPPER_IOCTL_READ_INPUT_CONFIG \
	_IOR(THP_INPUT_MT_WRAPPER_IO_TYPE, 0x03, struct thp_input_dev_config)
#define THP_INPUT_MT_WRAPPER_IOCTL_READ_SCENE_INFO \
	_IOR(THP_INPUT_MT_WRAPPER_IO_TYPE, 0x04, struct thp_scene_info)
#define THP_INPUT_MT_WRAPPER_IOCTL_CMD_SET_EVENTS \
	_IOR(THP_INPUT_MT_WRAPPER_IO_TYPE, 0x05, u32)
#define THP_INPUT_MT_WRAPPER_IOCTL_CMD_GET_EVENTS \
	_IOR(THP_INPUT_MT_WRAPPER_IO_TYPE, 0x06, u32)
#define THP_INPUT_MT_WRAPPER_IOCTL_CMD_REPORT_KEYEVENT \
	_IOR(THP_INPUT_MT_WRAPPER_IO_TYPE, 0x07, u32)
#define THP_INPUT_MT_WRAPPER_IOCTL_GET_PROJECT_ID \
	_IOR(THP_INPUT_MT_WRAPPER_IO_TYPE, 0x08, u32)
#define THP_INPUT_MT_WRAPPER_IOCTL_SET_ROI_DATA \
	_IOW(THP_INPUT_MT_WRAPPER_IO_TYPE, 0x09, u32)
#define THP_INPUT_MT_WRAPPER_IOCTL_GET_WINDOW_INFO \
	_IOR(THP_INPUT_MT_WRAPPER_IO_TYPE, 0x0a, struct thp_window_info)
#define THP_INPUT_MT_WRAPPER_IOCTL_REPORT_SYSTEM_KEYEVENT \
	_IOR(THP_INPUT_MT_WRAPPER_IO_TYPE, 0x0b, struct thp_key_info)
#define THP_INPUT_MT_WRAPPER_IOCTL_CMD_REPORT_PEN	0xc02cb90c
#define THP_INPUT_MT_WRAPPER_IOCTL_CMD_SHB_EVENT	0xc010b90d
#define THP_INPUT_MT_WRAPPER_IOCTL_GET_PLATFORM_TYPE \
	_IOR(THP_INPUT_MT_WRAPPER_IO_TYPE, 0x0e, u32)
#define THP_INPUT_MT_WRAPPER_IOCTL_GET_VOLUME_SIDE \
	_IOWR(THP_INPUT_MT_WRAPPER_IO_TYPE, 0x0f, u32)
#define THP_INPUT_MT_WRAPPER_IOCTL_GET_POWER_SWITCH \
	_IOWR(THP_INPUT_MT_WRAPPER_IO_TYPE, 0x10, u32)
#define THP_INPUT_MT_WRAPPER_IOCTL_GET_APP_INFO \
	_IOWR(THP_INPUT_MT_WRAPPER_IO_TYPE, 0x11, struct thp_app_info)
#define THP_INPUT_MT_WRAPPER_IOCTL_READ_FINGER_RESOLUTION_MAGNIFICATION \
	_IOWR(THP_INPUT_MT_WRAPPER_IO_TYPE, 0x12, u32)
#define THP_INPUT_MT_WRAPPER_IOCTL_GET_RES_SCALE		0xc004b912
#define THP_INPUT_MT_WRAPPER_IOCTL_GET_RES_SCALE_PEN	0xc004b916
#define THP_INPUT_MT_WRAPPER_IOCTL_GET_SCREEN_STATUS	0xc004b917
#define THP_INPUT_MT_WRAPPER_IOCTL_ENABLE_PEN		0xc004b918
#define THP_INPUT_MT_WRAPPER_IOCTL_SET_LARGE_OBJECT_EVENT	0xc004b919
#define THP_INPUT_MT_WRAPPER_IOCTL_GET_TOUCHPAD_INFO	0x8014b91a
#define THP_INPUT_MT_WRAPPER_IOCTL_SET_TOUCHPAD_COORDINATE 0xc19cb91b
#define THP_INPUT_MT_WRAPPER_IOCTL_DISABLE_PEN		0xc004b91c
#define THP_INPUT_MT_WRAPPER_IOCTL_CHECK_RESULT_NOTIFY	0xc004b91d
#define THP_INPUT_MT_WRAPPER_IOCTL_SET_COORDINATE_V2	0xc010b91d
#define THP_INPUT_MT_WRAPPER_IOCTL_RECORD_CURRENT_ERR_DMD 0xc004b91e
#define THP_INPUT_MT_WRAPPER_IOCTL_GET_DMD		0xc01ab91f
#define THP_INPUT_MT_WRAPPER_IOCTL_GET_GRIP_DATA	0xc0d4ba14
#define THP_INPUT_MT_WRAPPER_IOCTL_GET_CURRENT_GRIP_DATA 0xc0d4ba15
#define THP_INPUT_MT_WRAPPER_IOCTL_SET_GRIP_DATA	0xc0d4bb13

#define THP_INPUT_MT_IOCTL_CMD_GET_STYLUS3_CONNECT_STATUS \
	_IOWR(THP_INPUT_MT_GET_IO_TYPE, 0x05, unsigned int)
#define THP_INPUT_MT_IOCTL_CMD_SET_STYLUS3_CONNECT_STATUS \
	_IOWR(THP_INPUT_MT_SET_IO_TYPE, 0x08, unsigned int)
#define THP_INPUT_MT_IOCTL_CMD_GET_CALLBACK_EVENTS \
	_IOWR(THP_INPUT_MT_GET_IO_TYPE, 0x07, struct thp_callback_event)
#define THP_INPUT_MT_IOCTL_CMD_SET_CALLBACK_EVENTS \
	_IOWR(THP_INPUT_MT_SET_IO_TYPE, 0x09, struct thp_callback_event)
#define THP_INPUT_MT_IOCTL_CMD_SET_DAEMON_INIT_PROTECT \
	_IOWR(THP_INPUT_MT_SET_IO_TYPE, 0x0a, u32)
#define THP_INPUT_MT_IOCTL_CMD_SET_DAEMON_POWER_RESET \
	_IOWR(THP_INPUT_MT_SET_IO_TYPE, 0x0b, u32)
#define THP_INPUT_MT_IOCTL_CMD_SET_STYLUS3_PLAM_SUPPRESSION_STATUS \
	_IOWR(THP_INPUT_MT_SET_IO_TYPE, 0x0c, unsigned int)

#define THP_MAX_FRAME_SIZE		(8 * 1024 + 16)
#define THP_QUEUE_BUF_LEN		0x1800
#define THP_AFE_FRAME_SIZE		0x13e8
#define THP_SYNC_DATA_MAX		(4096 * 32)
#define THP_WAIT_MAX_TIME		2000u
#define THP_DEFAULT_TIMEOUT_MS		200u
#define THP_LIST_MAX_FRAMES		20
#define THP_MAX_SPI_XFER_DATA_NUM	5
#define THP_MAX_FINGERS			10

#define THP_STATUS_POWER		0
#define THP_STATUS_TUI			1
#define THP_STATUS_CHARGER		2
#define THP_STATUS_HOLSTER		3
#define THP_STATUS_GLOVE		4
#define THP_STATUS_ROI			5
#define THP_STATUS_WINDOW_UPDATE	6
#define THP_STATUS_TOUCH_SCENE		7
#define THP_STATUS_STYLUS		12
#define THP_STATUS_STYLUS3		15

#define THP_ABS_PEN_AUX			0x1d
#define THP_KEY_STYLUS_WAKEUP		197
#define THP_KEY_STYLUS_POWERON		198

/* Values returned by the stock wrapper's GET_SCREEN_STATUS ioctl. */
#define THP_SCREEN_STATUS_ON		8
#define THP_SCREEN_STATUS_OFF		9

#define THP_AFE_STATUS_FW_UPDATE	1
#define THP_AFE_STATUS_SCREEN_ON		2
#define THP_NORMAL_WORK_MODE		2
#define THP_FW_UPDATE_MODE		1

#define THP_RESET_HIGH			1
#define THP_RESET_LOW			0

#define REGISTER_HEAD			0x25
#define SPI_WRITE			0x82
#define SPI_READ			0x83

struct thp_ioctl_get_frame_data {
	char __user *buf;
	char __user *tv;
	unsigned int size;
};

struct thp_ioctl_spi_sync_data {
	char __user *tx;
	char __user *rx;
	unsigned int size;
};

struct thp_ioctl_spi_xfer_data {
	char __user *tx;
	char __user *rx;
	unsigned int len;
	unsigned short delay_usecs;
	unsigned char cs_change;
	unsigned char reserved[3];
};

struct thp_ioctl_spi_msg_package {
	unsigned int speed_hz;
	unsigned int xfer_num;
	unsigned int reserved[2];
	struct thp_ioctl_spi_xfer_data __user *xfer_data;
};

struct thp_ioctl_set_afe_status {
	int type;
	int status;
	int parameter;
};

struct thp_afe_init_config {
	u8 flag;
	u8 pad[3];
	u32 value;
};

struct thp_coord_v2_header {
	u32 size;
	u32 reserved;
	u64 data_ptr;
};

struct thp_touchpad_info {
	int touchpad_enable;
	int x0;
	int y0;
	int x1;
	int y1;
};

struct thp_frame_node {
	struct list_head list;
	u8 data[THP_MAX_FRAME_SIZE];
	struct __kernel_old_timeval tv;
};

struct thp_state;

struct thp_file {
	struct thp_state *st;
};

struct thp_state {
	refcount_t refs;
	bool removed;
	struct device *dev;
	struct spi_device *spi;
	struct gpio_desc *rst_gpio;
	struct gpio_desc *irq_gpio;
	int irq;
	struct pinctrl *pins;
	struct pinctrl_state *pinctrl_default;
	struct pinctrl_state *pinctrl_idle;
	struct mutex spi_lock;
	struct mutex frame_lock;
	struct mutex event_lock;
	struct mutex cb_lock;
	struct mutex power_lock;
	spinlock_t status_lock;
	struct mutex hw_owner_lock;
	struct thp_file *hw_lock_owner;
	struct list_head frame_list;
	wait_queue_head_t frame_wq;
	unsigned int frame_count;
	unsigned int frame_size;
	unsigned int timeout_ms;
	bool block;
	bool irq_enabled;
	bool suspended;
	bool panel_on;
	bool reset_flag;
	unsigned long status;
	struct thp_scene_info scene_info;
	struct thp_window_info window;
	struct thp_input_dev_config input_cfg;
	unsigned int finger_magnification;
	char project_id[16];
	char chip_info[40];
	u32 event;
	bool event_flag;
	bool cb_pending;
	bool status_updated;
	wait_queue_head_t wrapper_wq;
	struct mutex grip_lock;
	struct completion grip_ready;
	u8 grip_data[0xd4];
	struct input_dev *input_dev;
	struct miscdevice thp_misc;
	struct miscdevice wrapper_misc;
	struct platform_device *tp_pdev;
	int ufp_enable;
	int gesture_enable;
	int glove_enable;
	int sensitivity;
	int stylus_wakeup;
	int noise;
	unsigned int platform_type;
	unsigned int res_scale;
	unsigned int res_scale_pen;
	bool pen_supported;
	bool pen_mt_enable_flag;
	bool support_pen_wakeup;
	bool support_dynamic_resolution;
	struct input_dev *pen_input;
	unsigned int pen_max_x;
	unsigned int pen_max_y;
	unsigned int pen_max_pressure;
	int pen_max_tilt_x;
	int pen_max_tilt_y;
	u32 stylus3_status;
	bool stylus3_valid;
	bool stylus_gesture_status;
	u32 stylus_wakeup_value;
	unsigned int screen_status;
	struct notifier_block panel_nb;
	unsigned int large_object_event;
	unsigned int volume_side;
	unsigned int power_switch;
	u8 roi_data[0x62];
	struct thp_callback_event cb_event;
	u8 daemon_protect;
	u32 generic_values[64];
};

static struct thp_state *g_thp;
static DEFINE_MUTEX(g_thp_lock);

static void thp_state_release(struct thp_state *st)
{
	if (refcount_dec_and_test(&st->refs))
		kfree(st);
}

static void thp_state_get(struct thp_state *st)
{
	refcount_inc(&st->refs);
}

static void thp_state_devm_action(void *data)
{
	thp_state_release(data);
}

static struct thp_state *thp_get_open_state(void)
{
	struct thp_state *st;

	mutex_lock(&g_thp_lock);
	st = g_thp;
	if (st && !READ_ONCE(st->removed))
		thp_state_get(st);
	else
		st = NULL;
	mutex_unlock(&g_thp_lock);
	return st;
}

static void thp_publish_state(struct thp_state *st)
{
	mutex_lock(&g_thp_lock);
	g_thp = st;
	mutex_unlock(&g_thp_lock);
}

static void thp_unpublish_state(struct thp_state *st)
{
	mutex_lock(&g_thp_lock);
	if (g_thp == st)
		g_thp = NULL;
	mutex_unlock(&g_thp_lock);
}

static bool thp_status_test(struct thp_state *st, int type)
{
	unsigned long flags;
	bool set;

	spin_lock_irqsave(&st->status_lock, flags);
	set = type >= 0 && type < BITS_PER_LONG && test_bit(type, &st->status);
	spin_unlock_irqrestore(&st->status_lock, flags);
	return set;
}

static void thp_set_status(struct thp_state *st, int type, int value)
{
	unsigned long flags;

	if (!st || type < 0 || type >= BITS_PER_LONG)
		return;
	spin_lock_irqsave(&st->status_lock, flags);
	if (value)
		__set_bit(type, &st->status);
	else
		__clear_bit(type, &st->status);
	st->status_updated = true;
	spin_unlock_irqrestore(&st->status_lock, flags);
	wake_up_interruptible(&st->wrapper_wq);
}

static int thp_spi_transfer(struct thp_state *st, const u8 *tx, u8 *rx,
			    unsigned int len)
{
	struct spi_transfer xfer = {
		.tx_buf = tx,
		.rx_buf = rx,
		.len = len,
	};
	struct spi_message msg;
	int ret;

	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);
	ret = spi_sync(st->spi, &msg);
	if (ret)
		dev_dbg(st->dev, "SPI transfer failed: %d\n", ret);
	return ret;
}

static int thp_spi_write(struct thp_state *st, const void *buf, unsigned int len)
{
	u8 *tx;
	int ret;

	if (!len || len > THP_MAX_FRAME_SIZE)
		return -EINVAL;
	tx = kzalloc(len + 1, GFP_KERNEL);
	if (!tx)
		return -ENOMEM;
	tx[0] = SPI_WRITE;
	memcpy(tx + 1, buf, len);
	ret = thp_spi_transfer(st, tx, NULL, len + 1);
	kfree(tx);
	return ret;
}

static int thp_spi_read(struct thp_state *st, u8 *buf, unsigned int len)
{
	u8 *tx;
	int ret;

	if (!buf || !len || len > THP_MAX_FRAME_SIZE)
		return -EINVAL;
	tx = kzalloc(len, GFP_KERNEL);
	if (!tx)
		return -ENOMEM;
	tx[0] = SPI_READ;
	ret = thp_spi_transfer(st, tx, buf, len);
	kfree(tx);
	return ret;
}

static int thp_ice_write(struct thp_state *st, u32 addr, u32 data, int len)
{
	u8 cmd[8];
	int i;

	if (len > 4)
		return -EINVAL;
	cmd[0] = REGISTER_HEAD;
	cmd[1] = addr & 0xff;
	cmd[2] = (addr >> 8) & 0xff;
	cmd[3] = (addr >> 16) & 0xff;
	for (i = 0; i < len; i++)
		cmd[4 + i] = (data >> (8 * i)) & 0xff;
	return thp_spi_write(st, cmd, 4 + len);
}

static int thp_ice_read(struct thp_state *st, u32 addr, u32 *data, int len)
{
	u8 cmd[4];
	u8 rx[5] = {};
	int ret;

	if (len > 4)
		return -EINVAL;
	cmd[0] = REGISTER_HEAD;
	cmd[1] = addr & 0xff;
	cmd[2] = (addr >> 8) & 0xff;
	cmd[3] = (addr >> 16) & 0xff;
	ret = thp_spi_write(st, cmd, 4);
	if (ret)
		return ret;
	ret = thp_spi_read(st, rx, len + 1);
	if (ret)
		return ret;
	if (len == 1)
		*data = rx[1];
	else
		*data = rx[1] | (rx[2] << 8) | (rx[3] << 16) | (rx[4] << 24);
	return 0;
}

static void thp_hw_reset(struct thp_state *st)
{
	gpiod_set_raw_value_cansleep(st->rst_gpio, THP_RESET_HIGH);
	msleep(10);
	gpiod_set_raw_value_cansleep(st->rst_gpio, THP_RESET_LOW);
	msleep(5);
	gpiod_set_raw_value_cansleep(st->rst_gpio, THP_RESET_HIGH);
	msleep(10);
}

static int thp_ilitek_detect(struct thp_state *st)
{
	int attempt;
	int ret;
	u32 chip_id, magic;

	for (attempt = 0; attempt < 3; attempt++) {
		u8 ice_cmd[4] = { REGISTER_HEAD, 0x62, 0x10, 0x18 };

		thp_hw_reset(st);
		ret = thp_spi_write(st, ice_cmd, sizeof(ice_cmd));
		if (ret)
			continue;

		ret = thp_ice_read(st, 0x4009c, &chip_id, 4);
		if (!ret) {
			if ((chip_id >> 16) == 0x9881 ||
			    (chip_id >> 16) == 0x9882 ||
			    (chip_id >> 16) == 0x7807) {
				thp_hw_reset(st);
				dev_info(st->dev, "detected ILITEK chip ID 0x%08x\n",
					 chip_id);
				return 0;
			}
		}

		ret = thp_ice_write(st, 0x51024, 0xa55a5aa5, 4);
		if (!ret) {
			ret = thp_ice_read(st, 0x51024, &magic, 4);
			if (!ret && (magic == 0xa55a5aa5 ||
				     magic == 0x5aa5a55b)) {
				thp_hw_reset(st);
				dev_info(st->dev, "detected ILITEK magic 0x%08x\n",
					 magic);
				return 0;
			}
		}
	}
	dev_err(st->dev, "ILITEK AFE detection failed\n");
	return -ENODEV;
}

static irqreturn_t thp_irq_thread_fn(int irq, void *data)
{
	struct thp_state *st = data;
	struct thp_frame_node *node;
	u8 *buf;
	unsigned int len;
	int ret;
	struct timespec64 ts;

	if (!READ_ONCE(st->irq_enabled) || READ_ONCE(st->suspended))
		return IRQ_HANDLED;

	len = READ_ONCE(st->frame_size);
	if (len > THP_MAX_FRAME_SIZE)
		len = THP_MAX_FRAME_SIZE;
	if (len < 2)
		len = THP_AFE_FRAME_SIZE;
	if (len > THP_MAX_FRAME_SIZE)
		len = THP_MAX_FRAME_SIZE;

	buf = kzalloc(len, GFP_KERNEL);
	if (!buf)
		return IRQ_HANDLED;

	mutex_lock(&st->spi_lock);
	ret = thp_spi_read(st, buf, len);
	mutex_unlock(&st->spi_lock);
	if (ret) {
		kfree(buf);
		return IRQ_HANDLED;
	}

	node = kzalloc(sizeof(*node), GFP_KERNEL);
	if (!node) {
		kfree(buf);
		return IRQ_HANDLED;
	}
	memcpy(node->data, buf, len);
	kfree(buf);
	ktime_get_real_ts64(&ts);
	node->tv.tv_sec = ts.tv_sec;
	node->tv.tv_usec = ts.tv_nsec / 1000;

	mutex_lock(&st->frame_lock);
	if (st->frame_count >= THP_LIST_MAX_FRAMES) {
		struct thp_frame_node *old = list_first_entry_or_null(
			&st->frame_list, struct thp_frame_node, list);
		if (old) {
			list_del_init(&old->list);
			kfree(old);
			st->frame_count--;
		}
	}
	list_add_tail(&node->list, &st->frame_list);
	st->frame_count++;
	mutex_unlock(&st->frame_lock);
	wake_up_interruptible(&st->frame_wq);
	return IRQ_HANDLED;
}

static irqreturn_t thp_irq_handler(int irq, void *data)
{
	struct thp_state *st = data;

	if (!READ_ONCE(st->irq_enabled) || READ_ONCE(st->suspended))
		return IRQ_NONE;
	return IRQ_WAKE_THREAD;
}

static int thp_set_irq(struct thp_state *st, bool enable)
{
	mutex_lock(&st->power_lock);
	if (enable != st->irq_enabled) {
		if (enable) {
			enable_irq(st->irq);
			st->irq_enabled = true;
		} else {
			disable_irq(st->irq);
			st->irq_enabled = false;
		}
	}
	mutex_unlock(&st->power_lock);
	return 0;
}

static void thp_clear_frames(struct thp_state *st)
{
	struct thp_frame_node *node, *tmp;

	mutex_lock(&st->frame_lock);
	list_for_each_entry_safe(node, tmp, &st->frame_list, list) {
		list_del_init(&node->list);
		kfree(node);
	}
	st->frame_count = 0;
	mutex_unlock(&st->frame_lock);
}

static int thp_select_pinctrl(struct thp_state *st, bool active)
{
	struct pinctrl_state *state;

	if (!st->pins)
		return 0;
	state = active ? st->pinctrl_default : st->pinctrl_idle;
	return state ? pinctrl_select_state(st->pins, state) : 0;
}

/* Idempotent power transition shared by system PM and panel notifications. */
static void __thp_set_power(struct thp_state *st, bool on)
{
	int ret;

	if (st->suspended == !on)
		return;

	if (on) {
		ret = thp_select_pinctrl(st, true);
		if (ret)
			dev_warn(st->dev, "failed to select active pinctrl: %d\n",
				 ret);
		st->suspended = false;
		st->screen_status = THP_SCREEN_STATUS_ON;
		thp_set_status(st, THP_STATUS_POWER, 1);
		if (st->irq_enabled)
			enable_irq(st->irq);
	} else {
		st->suspended = true;
		st->screen_status = THP_SCREEN_STATUS_OFF;
		if (st->irq_enabled)
			disable_irq(st->irq);
		thp_clear_frames(st);
		ret = thp_select_pinctrl(st, false);
		if (ret)
			dev_warn(st->dev, "failed to select idle pinctrl: %d\n",
				 ret);
		thp_set_status(st, THP_STATUS_POWER, 0);
	}
	wake_up_interruptible(&st->frame_wq);
}

static void thp_set_power(struct thp_state *st, bool on)
{
	if (!st)
		return;
	mutex_lock(&st->power_lock);
	__thp_set_power(st, on);
	mutex_unlock(&st->power_lock);
}

static void thp_set_panel_power(struct thp_state *st, bool on)
{
	mutex_lock(&st->power_lock);
	st->panel_on = on;
	__thp_set_power(st, on);
	mutex_unlock(&st->power_lock);
}

static int thp_panel_power_notify(struct notifier_block *nb,
				  unsigned long event, void *data)
{
	struct thp_state *st = g_thp;

	if (!st)
		return NOTIFY_DONE;
	if (event == YLP_PANEL_POWER_ON) {
		thp_set_panel_power(st, true);
	} else if (event == YLP_PANEL_POWER_OFF) {
		thp_set_panel_power(st, false);
	} else {
		return NOTIFY_DONE;
	}
	return NOTIFY_OK;
}

static long thp_ioctl_get_frame(struct thp_state *st,
				struct thp_ioctl_get_frame_data *data)
{
	struct thp_frame_node *node;
	unsigned int size;
	long ret = 0;

	if (!data->buf || !data->tv || !data->size ||
	    data->size > THP_MAX_FRAME_SIZE)
		return -EINVAL;
	if (READ_ONCE(st->removed))
		return -ENODEV;
	if (READ_ONCE(st->suspended))
		return -ESHUTDOWN;
	size = data->size;
	if (size > THP_QUEUE_BUF_LEN)
		size = THP_QUEUE_BUF_LEN;
	WRITE_ONCE(st->frame_size, size);
	thp_set_irq(st, true);

	if (READ_ONCE(st->block)) {
		long waited;

		if (READ_ONCE(st->timeout_ms))
			waited = wait_event_interruptible_timeout(st->frame_wq,
					!list_empty(&st->frame_list) ||
						READ_ONCE(st->suspended) ||
						READ_ONCE(st->removed),
					msecs_to_jiffies(READ_ONCE(st->timeout_ms)));
		else
			waited = wait_event_interruptible(st->frame_wq,
					!list_empty(&st->frame_list) ||
						READ_ONCE(st->suspended) ||
						READ_ONCE(st->removed));
		if (READ_ONCE(st->removed))
			return -ENODEV;
		if (READ_ONCE(st->suspended))
			return -ESHUTDOWN;
		if (waited == 0)
			return -ETIMEDOUT;
		if (waited < 0)
			return waited;
	}

	mutex_lock(&st->frame_lock);
	node = list_first_entry_or_null(&st->frame_list,
					struct thp_frame_node, list);
	if (!node) {
		mutex_unlock(&st->frame_lock);
		return -ENODATA;
	}
	list_del_init(&node->list);
	st->frame_count--;
	mutex_unlock(&st->frame_lock);

	if (copy_to_user(data->buf, node->data, size) ||
	    copy_to_user(data->tv, &node->tv, sizeof(node->tv)))
		ret = -EFAULT;
	kfree(node);
	return ret ? ret : (long)size;
}

static long thp_ioctl_spi_sync(struct thp_state *st,
			       struct thp_ioctl_spi_sync_data *sync,
			       bool need_lock)
{
	u8 *tx = NULL, *rx = NULL;
	long ret;

	if (!sync->size || sync->size > THP_SYNC_DATA_MAX)
		return -EINVAL;
	tx = kzalloc(sync->size, GFP_KERNEL);
	rx = kzalloc(sync->size, GFP_KERNEL);
	if (!tx || !rx) {
		ret = -ENOMEM;
		goto out;
	}
	if (sync->tx && copy_from_user(tx, sync->tx, sync->size)) {
		ret = -EFAULT;
		goto out;
	}
	if (need_lock)
		mutex_lock(&st->spi_lock);
	ret = thp_spi_transfer(st, tx, rx, sync->size);
	if (need_lock)
		mutex_unlock(&st->spi_lock);
	if (ret)
		goto out;
	if (sync->rx && copy_to_user(sync->rx, rx, sync->size))
		ret = -EFAULT;
out:
	kfree(tx);
	kfree(rx);
	return ret;
}

static long thp_ioctl_multi_spi(struct thp_state *st,
				struct thp_ioctl_spi_msg_package *pkg,
				bool need_lock)
{
	struct thp_ioctl_spi_xfer_data *xdata;
	struct spi_transfer *xfer = NULL;
	struct spi_message msg;
	u8 *tx = NULL, *rx = NULL;
	unsigned int total = 0, off, old_speed = 0;
	int i, ret = 0;

	if (!pkg->xfer_num || pkg->xfer_num > THP_MAX_SPI_XFER_DATA_NUM ||
	    !pkg->xfer_data)
		return -EINVAL;
	xdata = kcalloc(pkg->xfer_num, sizeof(*xdata), GFP_KERNEL);
	xfer = kcalloc(pkg->xfer_num, sizeof(*xfer), GFP_KERNEL);
	if (!xdata || !xfer) {
		ret = -ENOMEM;
		goto out;
	}
	if (copy_from_user(xdata, pkg->xfer_data,
			   sizeof(*xdata) * pkg->xfer_num)) {
		ret = -EFAULT;
		goto out;
	}
	for (i = 0; i < pkg->xfer_num; i++) {
		if (!xdata[i].len || xdata[i].len > THP_MAX_FRAME_SIZE) {
			ret = -EINVAL;
			goto out;
		}
		total += xdata[i].len;
	}
	if (total > THP_MAX_FRAME_SIZE || !total) {
		ret = -EINVAL;
		goto out;
	}
	tx = kzalloc(total, GFP_KERNEL);
	rx = kzalloc(total, GFP_KERNEL);
	if (!tx || !rx) {
		ret = -ENOMEM;
		goto out;
	}
	spi_message_init(&msg);
	off = 0;
	for (i = 0; i < pkg->xfer_num; i++) {
		if (xdata[i].tx &&
		    copy_from_user(tx + off, xdata[i].tx, xdata[i].len)) {
			ret = -EFAULT;
			goto out;
		}
		xfer[i].tx_buf = tx + off;
		xfer[i].rx_buf = rx + off;
		xfer[i].len = xdata[i].len;
		xfer[i].cs_change = !!xdata[i].cs_change;
		xfer[i].delay.value = xdata[i].delay_usecs;
		xfer[i].delay.unit = SPI_DELAY_UNIT_USECS;
		spi_message_add_tail(&xfer[i], &msg);
		off += xdata[i].len;
	}
	if (need_lock)
		mutex_lock(&st->spi_lock);
	if (pkg->speed_hz) {
		old_speed = st->spi->max_speed_hz;
		st->spi->max_speed_hz = pkg->speed_hz;
		spi_setup(st->spi);
	}
	ret = spi_sync(st->spi, &msg);
	if (pkg->speed_hz) {
		st->spi->max_speed_hz = old_speed;
		spi_setup(st->spi);
	}
	if (need_lock)
		mutex_unlock(&st->spi_lock);
	if (ret)
		goto out;
	off = 0;
	for (i = 0; i < pkg->xfer_num; i++) {
		if (xdata[i].rx &&
		    copy_to_user(xdata[i].rx, rx + off, xdata[i].len)) {
			ret = -EFAULT;
			goto out;
		}
		off += xdata[i].len;
	}
out:
	kfree(xdata);
	kfree(xfer);
	kfree(tx);
	kfree(rx);
	return ret;
}

static long thp_dev_ioctl(struct file *file, unsigned int cmd,
			  unsigned long arg)
{
	struct thp_file *tf = file->private_data;
	struct thp_state *st = tf && tf->st ? tf->st : g_thp;
	void __user *uarg = (void __user *)arg;
	long ret = 0;

	if (!st || READ_ONCE(st->removed))
		return -ENODEV;

	switch (cmd) {
	case THP_IOCTL_CMD_GET_FRAME: {
		struct thp_ioctl_get_frame_data data;

		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		return thp_ioctl_get_frame(st, &data);
	}
	case THP_IOCTL_CMD_RESET: {
		int level = !!arg;
		gpiod_set_raw_value_cansleep(st->rst_gpio,
					     level ? THP_RESET_HIGH : THP_RESET_LOW);
		st->reset_flag = !level;
		return 0;
	}
	case THP_IOCTL_CMD_SET_TIMEOUT:
		WRITE_ONCE(st->timeout_ms, min_t(unsigned int, arg, THP_WAIT_MAX_TIME));
		wake_up_interruptible(&st->frame_wq);
		return 0;
	case THP_IOCTL_CMD_SPI_SYNC:
	case THP_IOCTL_CMD_SPI_SYNC_NO_LOCK: {
		struct thp_ioctl_spi_sync_data sync;

		if (!uarg)
			return -EINVAL;
		if (copy_from_user(&sync, uarg, sizeof(sync)))
			return -EFAULT;
		return thp_ioctl_spi_sync(st, &sync,
					  cmd == THP_IOCTL_CMD_SPI_SYNC);
	}
	case THP_IOCTL_CMD_SPI_SYNC_SSL_BL: {
		struct thp_ioctl_spi_sync_data sync;

		if (copy_from_user(&sync, uarg, sizeof(sync)))
			return -EFAULT;
		return thp_ioctl_spi_sync(st, &sync, true);
	}
	case THP_IOCTL_CMD_FINISH_NOTIFY:
		return 0;
	case THP_IOCTL_CMD_SET_BLOCK:
		WRITE_ONCE(st->block, !!arg);
		wake_up_interruptible(&st->frame_wq);
		return 0;
	case THP_IOCTL_CMD_SET_IRQ:
		if (READ_ONCE(st->suspended))
			return -EINVAL;
		return thp_set_irq(st, !!arg);
	case THP_IOCTL_CMD_GET_FRAME_COUNT: {
		unsigned int count;

		if (!uarg)
			return -EINVAL;
		mutex_lock(&st->frame_lock);
		count = st->frame_count;
		mutex_unlock(&st->frame_lock);
		return copy_to_user(uarg, &count, sizeof(count)) ? -EFAULT : 0;
	}
	case THP_IOCTL_CMD_CLEAR_FRAME_BUFFER:
		thp_clear_frames(st);
		return 0;
	case THP_IOCTL_CMD_GET_IRQ_GPIO_VALUE: {
		u32 value = gpiod_get_raw_value_cansleep(st->irq_gpio) > 0;

		if (!uarg)
			return -EINVAL;
		return copy_to_user(uarg, &value, sizeof(value)) ?
		       -EFAULT : 0;
	}
	case THP_IOCTL_CMD_SET_SPI_SPEED: {
		unsigned long speed = arg;

		if (!speed || speed > 50000000)
			return -EINVAL;
		mutex_lock(&st->spi_lock);
		st->spi->max_speed_hz = speed;
		ret = spi_setup(st->spi);
		mutex_unlock(&st->spi_lock);
		return ret;
	}
	case THP_IOCTL_CMD_SET_AFE_STATUS: {
		struct thp_ioctl_set_afe_status afe;

		if (copy_from_user(&afe, uarg, sizeof(afe)))
			return -EFAULT;
		if (afe.type == THP_AFE_STATUS_SCREEN_ON)
			return 0;
		if (afe.type == THP_AFE_STATUS_FW_UPDATE)
			return 0;
		return -EINVAL;
	}
	case THP_IOCTL_CMD_MULTI_SPI_XFER_SYNC:
	case THP_IOCTL_CMD_MULTI_SPI_XFER_SYNC_NO_LOCK: {
		struct thp_ioctl_spi_msg_package pkg;

		if (copy_from_user(&pkg, uarg, sizeof(pkg)))
			return -EFAULT;
		return thp_ioctl_multi_spi(st, &pkg,
					   cmd == THP_IOCTL_CMD_MULTI_SPI_XFER_SYNC);
	}
	case THP_IOCTL_CMD_HW_LOCK:
		if (arg) {
			struct thp_file *owner;

			if (!tf)
				return -EINVAL;
			mutex_lock(&st->hw_owner_lock);
			if (st->hw_lock_owner == tf) {
				mutex_unlock(&st->hw_owner_lock);
				return 0;
			}
			mutex_unlock(&st->hw_owner_lock);

			ret = mutex_lock_interruptible(&st->spi_lock);
			if (ret)
				return ret;

			mutex_lock(&st->hw_owner_lock);
			owner = st->hw_lock_owner;
			if (!owner)
				st->hw_lock_owner = tf;
			mutex_unlock(&st->hw_owner_lock);
			if (owner) {
				mutex_unlock(&st->spi_lock);
				return -EBUSY;
			}
		} else {
			bool owned = false;

			mutex_lock(&st->hw_owner_lock);
			if (tf && st->hw_lock_owner == tf) {
				st->hw_lock_owner = NULL;
				owned = true;
			}
			mutex_unlock(&st->hw_owner_lock);
			if (!owned)
				return -EPERM;
			mutex_unlock(&st->spi_lock);
		}
		return 0;
	case THP_IOCTL_CMD_GET_WORK_STATUS: {
		u32 status = READ_ONCE(st->suspended) ? 1 : 2;

		if (!uarg)
			return -EINVAL;
		return copy_to_user(uarg, &status, sizeof(status)) ?
		       -EFAULT : 0;
	}
	case THP_IOCTL_CMD_SET_RESUME_STATUS:
		if (arg == 3) {
			thp_set_panel_power(st, true);
			wake_up_interruptible(&st->wrapper_wq);
		}
		return 0;
	case THP_IOCTL_CMD_SPI_CMD_LOCK_PROC:
		return 0;
	case THP_IOCTL_CMD_AFE_SET_INIT_CONFIG: {
		struct thp_afe_init_config cfg;

		if (copy_from_user(&cfg, uarg, sizeof(cfg)))
			return -EFAULT;
		return 0;
	}
	default:
		dev_dbg(st->dev, "unknown /dev/thp ioctl 0x%x\n", cmd);
		return -ENOTTY;
	}
}

static long thp_dev_compat_ioctl(struct file *file, unsigned int cmd,
				 unsigned long arg)
{
	/*
	 * These commands embed 64-bit user pointers whose layout differs in a
	 * 32-bit process; they need explicit compat translation.
	 */
	switch (cmd) {
	case THP_IOCTL_CMD_GET_FRAME:
	case THP_IOCTL_CMD_SPI_SYNC:
	case THP_IOCTL_CMD_SPI_SYNC_SSL_BL:
	case THP_IOCTL_CMD_SPI_SYNC_NO_LOCK:
	case THP_IOCTL_CMD_MULTI_SPI_XFER_SYNC:
	case THP_IOCTL_CMD_MULTI_SPI_XFER_SYNC_NO_LOCK:
		return -ENOTTY;
	default:
		return thp_dev_ioctl(file, cmd, arg);
	}
}

static int thp_dev_open(struct inode *inode, struct file *file)
{
	struct thp_state *st = thp_get_open_state();
	struct thp_file *tf;

	if (!st)
		return -ENODEV;
	tf = kzalloc_obj(*tf);
	if (!tf) {
		thp_state_release(st);
		return -ENOMEM;
	}
	tf->st = st;
	file->private_data = tf;
	return 0;
}

static int thp_dev_release(struct inode *inode, struct file *file)
{
	struct thp_file *tf = file->private_data;
	struct thp_state *st = tf ? tf->st : NULL;
	bool owned = false;

	if (st) {
		mutex_lock(&st->hw_owner_lock);
		if (st->hw_lock_owner == tf) {
			st->hw_lock_owner = NULL;
			owned = true;
		}
		mutex_unlock(&st->hw_owner_lock);
		if (owned)
			mutex_unlock(&st->spi_lock);
	}
	kfree(tf);
	file->private_data = NULL;
	if (st)
		thp_state_release(st);
	return 0;
}

static const struct file_operations thp_dev_fops = {
	.owner = THIS_MODULE,
	.open = thp_dev_open,
	.release = thp_dev_release,
	.unlocked_ioctl = thp_dev_ioctl,
	.compat_ioctl = thp_dev_compat_ioctl,
	.llseek = noop_llseek,
};

static void thp_report_touches(struct thp_state *st,
			       struct thp_mt_wrapper_ioctl_touch_data *data)
{
	struct input_dev *input = st->input_dev;
	unsigned int active = 0;
	unsigned int i;

	/*
	 * Stock thp.ko uses MT protocol A on YLP-W00 (DT
	 * support_b_protocol = <0>): no slots, each valid contact is
	 * delimited by SYN_MT_REPORT, then BTN_TOUCH and SYN_REPORT.
	 */
	for (i = 0; i < THP_MT_WRAPPER_MAX_FINGERS; i++) {
		struct thp_input_touch_data *t = &data->touch[i];

		if (!t->valid)
			continue;
		active++;
		input_report_abs(input, ABS_MT_POSITION_X, t->x);
		input_report_abs(input, ABS_MT_POSITION_Y, t->y);
		input_report_abs(input, ABS_MT_PRESSURE, t->pressure);
		input_report_abs(input, ABS_MT_TRACKING_ID, t->tracking_id);
		input_report_abs(input, ABS_MT_TOUCH_MAJOR, t->major);
		input_report_abs(input, ABS_MT_TOUCH_MINOR, t->minor);
		input_report_abs(input, ABS_MT_ORIENTATION, t->orientation);
		input_report_abs(input, ABS_MT_BLOB_ID, t->hand_side);
		input_event(input, EV_SYN, SYN_MT_REPORT, 0);
	}
	if (!active)
		input_event(input, EV_SYN, SYN_MT_REPORT, 0);
	input_report_key(input, BTN_TOUCH, active > 0);
	input_sync(input);
}

static void thp_report_pen(struct thp_state *st,
			   const struct thp_mt_wrapper_ioctl_pen_data *p)
{
	struct input_dev *input = st->pen_input;

	/* Stock emits optional pen buttons first, then axes/contact/tool. */
	if (p->btn0_status && p->btn0_key)
		input_event(input, EV_KEY, p->btn0_key, p->btn0_status == 0x40);
	if (p->btn1_status && p->btn1_key)
		input_event(input, EV_KEY, p->btn1_key, p->btn1_status == 0x40);

	input_event(input, EV_ABS, ABS_X, p->x);
	input_event(input, EV_ABS, ABS_Y, p->y);
	input_event(input, EV_ABS, ABS_PRESSURE, p->pressure);
	input_event(input, EV_ABS, ABS_TILT_X, (int)p->tilt_x);
	input_event(input, EV_ABS, ABS_TILT_Y, (int)p->tilt_y);
	if (p->aux & 0x8000)
		input_event(input, EV_ABS, THP_ABS_PEN_AUX, p->aux & 0x7fff);
	input_event(input, EV_KEY, BTN_TOUCH, p->tip_status != 0);
	input_event(input, EV_KEY, p->tool_type ? p->tool_type : BTN_TOOL_PEN,
		    p->pen_inrange_status != 0);
	input_event(input, EV_SYN, SYN_REPORT, 0);
}

static long thp_wrapper_ioctl(struct file *file, unsigned int cmd,
			      unsigned long arg)
{
	struct thp_file *tf = file->private_data;
	struct thp_state *st = tf && tf->st ? tf->st : g_thp;
	void __user *uarg = (void __user *)arg;
	long ret = 0;

	if (!st || READ_ONCE(st->removed))
		return -ENODEV;

	switch (cmd) {
	case THP_INPUT_MT_WRAPPER_IOCTL_CMD_SET_COORDINATES: {
		struct thp_mt_wrapper_ioctl_touch_data data;

		if (!uarg)
			return -EINVAL;
		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		thp_report_touches(st, &data);
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_READ_STATUS: {
		unsigned long flags;
		u32 status;

		if (!uarg)
			return -EINVAL;
		spin_lock_irqsave(&st->status_lock, flags);
		status = (u32)st->status;
		st->status_updated = false;
		spin_unlock_irqrestore(&st->status_lock, flags);
		if (copy_to_user(uarg, &status, sizeof(status)))
			return -EFAULT;
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_READ_INPUT_CONFIG:
		if (!uarg)
			return -EINVAL;
		return copy_to_user(uarg, &st->input_cfg,
				    sizeof(st->input_cfg)) ? -EFAULT : 0;
	case THP_INPUT_MT_WRAPPER_IOCTL_READ_SCENE_INFO:
		if (!uarg)
			return -EINVAL;
		return copy_to_user(uarg, &st->scene_info,
				    sizeof(st->scene_info)) ? -EFAULT : 0;
	case THP_INPUT_MT_WRAPPER_IOCTL_GET_WINDOW_INFO:
		if (!uarg)
			return -EINVAL;
		return copy_to_user(uarg, &st->window,
				    sizeof(st->window)) ? -EFAULT : 0;
	case THP_INPUT_MT_WRAPPER_IOCTL_GET_PROJECT_ID:
		if (!uarg)
			return -EINVAL;
		return copy_to_user(uarg, st->project_id, 11) ? -EFAULT : 0;
	case THP_INPUT_MT_WRAPPER_IOCTL_CMD_SET_EVENTS: {
		int val = 0;

		if (!uarg)
			return -EINVAL;
		if (copy_from_user(&val, uarg, sizeof(val)))
			return -EFAULT;
		mutex_lock(&st->event_lock);
		st->event = val;
		st->event_flag = true;
		mutex_unlock(&st->event_lock);
		wake_up_interruptible(&st->wrapper_wq);
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_CMD_GET_EVENTS: {
		u32 val;

		if (!uarg)
			return -EINVAL;
		/*
		 * Match stock thp.ko: GET_EVENTS is a blocking one-shot read.
		 * The vendor TP HAL polls it in a loop; returning the stale
		 * event immediately makes the HAL spin forever and flood
		 * system_server/HwSideTouchManager listeners with the same
		 * event, which in turn makes HnBluetoothPencilManager flood
		 * the BLE HOGP pen with GATT writes until the link times out.
		 */
		for (;;) {
			if (wait_event_interruptible(st->wrapper_wq,
						    READ_ONCE(st->event_flag) ||
						    READ_ONCE(st->removed)))
				return -ERESTARTSYS;
			if (READ_ONCE(st->removed))
				return -ENODEV;
			mutex_lock(&st->event_lock);
			if (st->event_flag) {
				val = st->event;
				st->event_flag = false;
				mutex_unlock(&st->event_lock);
				break;
			}
			mutex_unlock(&st->event_lock);
		}
		if (copy_to_user(uarg, &val, sizeof(val)))
			return -EFAULT;
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_SET_ROI_DATA:
		if (!uarg)
			return -EINVAL;
		if (copy_from_user(st->roi_data, uarg, sizeof(st->roi_data)))
			return -EFAULT;
		return 0;
	case THP_INPUT_MT_WRAPPER_IOCTL_CMD_REPORT_KEYEVENT:
	case THP_INPUT_MT_WRAPPER_IOCTL_REPORT_SYSTEM_KEYEVENT:
		return 0;
	case THP_INPUT_MT_WRAPPER_IOCTL_CMD_REPORT_PEN: {
		struct thp_mt_wrapper_ioctl_pen_data pen;

		if (!uarg)
			return -EINVAL;
		if (copy_from_user(&pen, uarg, sizeof(pen)))
			return -EFAULT;
		if (!st->pen_supported)
			return 0;
		if (!st->pen_input)
			return -EINVAL;
		thp_report_pen(st, &pen);
		return 0;
	}
	case THP_INPUT_MT_IOCTL_CMD_GET_STYLUS3_CONNECT_STATUS: {
		unsigned int v;

		if (!uarg)
			return -EINVAL;
		if (!st->pen_supported || !st->pen_mt_enable_flag)
			return 0;
		v = st->stylus3_status;
		if (copy_to_user(uarg, &v, sizeof(v)))
			return -EFAULT;
		return 0;
	}
	case THP_INPUT_MT_IOCTL_CMD_SET_STYLUS3_CONNECT_STATUS: {
		unsigned int v;

		if (!uarg)
			return -EINVAL;
		if (copy_from_user(&v, uarg, sizeof(v)))
			return -EFAULT;
		if (!st->pen_supported || !st->pen_mt_enable_flag)
			return 0;
		dev_info(st->dev, "stylus3_status = %u\n", v);
		thp_set_status(st, THP_STATUS_STYLUS3, v & 2);
		st->stylus3_status = v;
		st->stylus3_valid = true;
		return 0;
	}
	case THP_INPUT_MT_IOCTL_CMD_SET_DAEMON_INIT_PROTECT:
	case THP_INPUT_MT_IOCTL_CMD_SET_DAEMON_POWER_RESET:
	case THP_INPUT_MT_IOCTL_CMD_SET_STYLUS3_PLAM_SUPPRESSION_STATUS:
		return 0;
	case THP_INPUT_MT_WRAPPER_IOCTL_GET_PLATFORM_TYPE: {
		u32 v = 0;

		if (uarg && copy_to_user(uarg, &v, sizeof(v)))
			return -EFAULT;
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_GET_VOLUME_SIDE:
	case THP_INPUT_MT_WRAPPER_IOCTL_GET_POWER_SWITCH: {
		u32 v = 0;

		if (uarg && copy_to_user(uarg, &v, sizeof(v)))
			return -EFAULT;
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_GET_APP_INFO: {
		struct thp_app_info info;

		if (copy_from_user(&info, uarg, sizeof(info)))
			return -EFAULT;
		if (info.buf && info.len <= 300 &&
		    clear_user(info.buf, info.len))
			return -EFAULT;
		return 0;
	}
	case THP_INPUT_MT_IOCTL_CMD_GET_CALLBACK_EVENTS: {
		struct thp_callback_event ev;

		if (!uarg)
			return -EINVAL;
		if (!st->pen_supported || !st->pen_mt_enable_flag)
			return -EINVAL;
		/*
		 * Match stock thp.ko: the vendor TP HAL keeps dedicated
		 * threads blocked here until libthp publishes a new callback
		 * event with SET_CALLBACK_EVENTS.  Returning the cached event
		 * immediately makes those threads spam notifyTPEvents() and
		 * HwSideTouchManager listeners forever (BLE HOGP pen flood).
		 */
		for (;;) {
			if (wait_event_interruptible(st->wrapper_wq,
						     READ_ONCE(st->cb_pending) ||
						     READ_ONCE(st->removed)))
				return -ERESTARTSYS;
			if (READ_ONCE(st->removed))
				return -ENODEV;
			mutex_lock(&st->cb_lock);
			if (st->cb_pending) {
				ev = st->cb_event;
				st->cb_pending = false;
				mutex_unlock(&st->cb_lock);
				break;
			}
			mutex_unlock(&st->cb_lock);
		}
		if (copy_to_user(uarg, &ev, sizeof(ev)))
			return -EFAULT;
		return 0;
	}
	case THP_INPUT_MT_IOCTL_CMD_SET_CALLBACK_EVENTS: {
		struct thp_callback_event ev;

		if (!uarg)
			return -EINVAL;
		if (copy_from_user(&ev, uarg, sizeof(ev)))
			return -EFAULT;
		mutex_lock(&st->cb_lock);
		st->cb_event = ev;
		st->cb_pending = true;
		mutex_unlock(&st->cb_lock);
		wake_up_interruptible(&st->wrapper_wq);
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_GET_RES_SCALE: {
		u32 v = st->res_scale;

		if (uarg && copy_to_user(uarg, &v, sizeof(v)))
			return -EFAULT;
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_GET_RES_SCALE_PEN: {
		u32 v = st->res_scale_pen ? st->res_scale_pen : 10;

		if (uarg && copy_to_user(uarg, &v, sizeof(v)))
			return -EFAULT;
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_GET_SCREEN_STATUS: {
		u32 v = READ_ONCE(st->screen_status);

		if (uarg && copy_to_user(uarg, &v, sizeof(v)))
			return -EFAULT;
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_ENABLE_PEN:
	case THP_INPUT_MT_WRAPPER_IOCTL_DISABLE_PEN:
	case THP_INPUT_MT_WRAPPER_IOCTL_CHECK_RESULT_NOTIFY:
		return 0;
	case THP_INPUT_MT_WRAPPER_IOCTL_SET_LARGE_OBJECT_EVENT: {
		u32 v;

		if (!uarg)
			return -EINVAL;
		if (copy_from_user(&v, uarg, sizeof(v)))
			return -EFAULT;
		st->large_object_event = v;
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_GET_TOUCHPAD_INFO: {
		struct thp_touchpad_info info = {};

		if (!uarg)
			return -EINVAL;
		return copy_to_user(uarg, &info, sizeof(info)) ? -EFAULT : 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_SET_TOUCHPAD_COORDINATE: {
		struct thp_mt_wrapper_ioctl_touch_data data;

		if (!uarg)
			return -EINVAL;
		if (copy_from_user(&data, uarg, sizeof(data)))
			return -EFAULT;
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_SET_COORDINATE_V2: {
		struct thp_coord_v2_header hdr;
		struct thp_mt_wrapper_ioctl_touch_data data;
		unsigned int len;

		if (!uarg)
			return -EINVAL;
		if (copy_from_user(&hdr, uarg, sizeof(hdr)))
			return -EFAULT;
		if (!hdr.data_ptr || !hdr.size)
			return -EINVAL;
		len = min_t(unsigned int, hdr.size, 0x1c0);
		if (len < sizeof(data))
			return -EINVAL;
		if (copy_from_user(&data, (void __user *)(uintptr_t)hdr.data_ptr,
				   sizeof(data)))
			return -EFAULT;
		thp_report_touches(st, &data);
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_RECORD_CURRENT_ERR_DMD: {
		u32 v;

		if (!uarg)
			return -EINVAL;
		if (copy_from_user(&v, uarg, sizeof(v)))
			return -EFAULT;
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_GET_DMD: {
		u8 dmd[0x1a] = {};

		if (!uarg)
			return -EINVAL;
		return copy_to_user(uarg, dmd, sizeof(dmd)) ? -EFAULT : 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_CMD_SHB_EVENT: {
		u8 shb[0x10] = {};

		if (!uarg)
			return -EINVAL;
		if (copy_from_user(shb, uarg, sizeof(shb)))
			return -EFAULT;
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_GET_GRIP_DATA: {
		u8 grip[0xd4];
		long err;

		if (!uarg)
			return -EINVAL;
		/*
		 * Match the stock ABI: block until the TSA/aptouch side
		 * publishes a new report with SET_GRIP_DATA.  Returning
		 * immediately with zeroed data makes vendor TpGripDataWork
		 * spin and flood systemserver with grip callbacks.
		 */
		err = wait_for_completion_interruptible(&st->grip_ready);
		if (err)
			return err;
		if (READ_ONCE(st->removed))
			return -ENODEV;
		mutex_lock(&st->grip_lock);
		memcpy(grip, st->grip_data, sizeof(grip));
		mutex_unlock(&st->grip_lock);
		if (copy_to_user(uarg, grip, sizeof(grip)))
			return -EFAULT;
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_GET_CURRENT_GRIP_DATA: {
		u8 grip[0xd4];

		if (!uarg)
			return -EINVAL;
		mutex_lock(&st->grip_lock);
		memcpy(grip, st->grip_data, sizeof(grip));
		mutex_unlock(&st->grip_lock);
		if (copy_to_user(uarg, grip, sizeof(grip)))
			return -EFAULT;
		return 0;
	}
	case THP_INPUT_MT_WRAPPER_IOCTL_SET_GRIP_DATA: {
		u8 grip[0xd4];

		if (!uarg)
			return -EINVAL;
		if (copy_from_user(grip, uarg, sizeof(grip)))
			return -EFAULT;
		mutex_lock(&st->grip_lock);
		memcpy(st->grip_data, grip, sizeof(grip));
		if (!completion_done(&st->grip_ready))
			complete(&st->grip_ready);
		mutex_unlock(&st->grip_lock);
		return 0;
	}
	default:
		dev_dbg(st->dev, "unknown wrapper ioctl 0x%x\n", cmd);
		return -ENOTTY;
	}
	return ret;
}

static long thp_wrapper_compat_ioctl(struct file *file, unsigned int cmd,
				     unsigned long arg)
{
	/* Structures with embedded user pointers need compat translation. */
	switch (cmd) {
	case THP_INPUT_MT_WRAPPER_IOCTL_SET_COORDINATE_V2:
	case THP_INPUT_MT_WRAPPER_IOCTL_GET_APP_INFO:
		return -ENOTTY;
	default:
		return thp_wrapper_ioctl(file, cmd, arg);
	}
}

static int thp_wrapper_open(struct inode *inode, struct file *file)
{
	struct thp_state *st = thp_get_open_state();
	struct thp_file *tf;

	if (!st)
		return -ENODEV;
	tf = kzalloc_obj(*tf);
	if (!tf) {
		thp_state_release(st);
		return -ENOMEM;
	}
	tf->st = st;
	file->private_data = tf;
	return 0;
}

static int thp_wrapper_release(struct inode *inode, struct file *file)
{
	struct thp_file *tf = file->private_data;

	if (tf) {
		thp_state_release(tf->st);
		kfree(tf);
	}
	file->private_data = NULL;
	return 0;
}

static unsigned int thp_wrapper_poll(struct file *file, poll_table *wait)
{
	struct thp_file *tf = file->private_data;
	struct thp_state *st = tf ? tf->st : NULL;
	unsigned int mask = 0;

	if (!st || READ_ONCE(st->removed))
		return POLLERR | POLLHUP;
	poll_wait(file, &st->wrapper_wq, wait);
	if (READ_ONCE(st->status_updated))
		mask |= POLLIN | POLLRDNORM;
	return mask;
}

static const struct file_operations thp_wrapper_fops = {
	.owner = THIS_MODULE,
	.open = thp_wrapper_open,
	.release = thp_wrapper_release,
	.unlocked_ioctl = thp_wrapper_ioctl,
	.compat_ioctl = thp_wrapper_compat_ioctl,
	.poll = thp_wrapper_poll,
	.llseek = noop_llseek,
};

static ssize_t thp_status_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct thp_state *st = g_thp;

	if (!st)
		return -ENODEV;
	return sysfs_emit(buf, "status=0x%lx\n", READ_ONCE(st->status));
}
static DEVICE_ATTR(thp_status, 0444, thp_status_show, NULL);

static ssize_t thp_chip_info_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct thp_state *st = g_thp;

	if (!st)
		return -ENODEV;
	return sysfs_emit(buf, "%s\n", st->chip_info);
}
static DEVICE_ATTR(touch_chip_info, 0640, thp_chip_info_show, NULL);

static ssize_t thp_hostprocessing_show(struct device *dev,
				       struct device_attribute *attr,
				       char *buf)
{
	return sysfs_emit(buf, "hostprocessing\n");
}
static DEVICE_ATTR(hostprocessing, 0444, thp_hostprocessing_show, NULL);

static ssize_t thp_touch_switch_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "0\n");
}

static ssize_t thp_touch_switch_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct thp_state *st = g_thp;
	int type = 0, status = 0, parameter = 0;

	if (!st)
		return -ENODEV;
	if (sscanf(buf, "%d%*[, ]%d%*[, ]%d", &type, &status, &parameter) <= 0)
		return -EINVAL;
	st->scene_info.type = type;
	st->scene_info.status = status;
	st->scene_info.parameter = parameter;
	thp_set_status(st, THP_STATUS_TOUCH_SCENE,
		       !thp_status_test(st, THP_STATUS_TOUCH_SCENE));
	return count;
}
static DEVICE_ATTR(touch_switch, 0660, thp_touch_switch_show,
		   thp_touch_switch_store);

static ssize_t thp_generic_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count);

static ssize_t thp_coordinate_protocol_show(struct device *dev,
					    struct device_attribute *attr,
					    char *buf)
{
	return sysfs_emit(buf, "v2\n");
}
static DEVICE_ATTR(coordinate_protocol, 0444, thp_coordinate_protocol_show, NULL);

static ssize_t thp_touch_window_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct thp_state *st = g_thp;

	if (!st)
		return -ENODEV;
	return sysfs_emit(buf, "%d %d %d %d %d\n",
			  thp_status_test(st, THP_STATUS_HOLSTER),
			  st->window.x0, st->window.y0,
			  st->window.x1, st->window.y1);
}

static ssize_t thp_touch_window_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct thp_state *st = g_thp;
	int enable = 0, x0 = 0, y0 = 0, x1 = 0, y1 = 0;

	if (!st)
		return -ENODEV;
	if (sscanf(buf, "%d %d %d %d %d", &enable, &x0, &y0, &x1, &y1) < 1)
		return -EINVAL;
	thp_set_status(st, THP_STATUS_HOLSTER, enable);
	st->window.x0 = x0;
	st->window.y0 = y0;
	st->window.x1 = x1;
	st->window.y1 = y1;
	thp_set_status(st, THP_STATUS_WINDOW_UPDATE,
		       !thp_status_test(st, THP_STATUS_WINDOW_UPDATE));
	return count;
}
static DEVICE_ATTR(touch_window, 0660, thp_touch_window_show,
		   thp_touch_window_store);

static ssize_t thp_touch_resume_info_show(struct device *dev,
					  struct device_attribute *attr,
					  char *buf)
{
	struct thp_state *st = g_thp;

	if (!st)
		return -ENODEV;
	return sysfs_emit(buf, "%u\n",
			  thp_status_test(st, THP_STATUS_POWER));
}
static DEVICE_ATTR(touch_resume_info, 0660, thp_touch_resume_info_show,
		   thp_generic_store);

static ssize_t thp_charger_state_show(struct device *dev,
				      struct device_attribute *attr,
				      char *buf)
{
	struct thp_state *st = g_thp;

	if (!st)
		return -ENODEV;
	return sysfs_emit(buf, "%u\n",
			  thp_status_test(st, THP_STATUS_CHARGER));
}

static ssize_t thp_charger_state_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct thp_state *st = g_thp;
	int val;

	if (!st)
		return -ENODEV;
	if (kstrtoint(buf, 0, &val))
		return -EINVAL;
	thp_set_status(st, THP_STATUS_CHARGER, !!val);
	return count;
}
static DEVICE_ATTR(charger_state, 0660, thp_charger_state_show,
		   thp_charger_state_store);

static ssize_t thp_notify_antitouch_store(struct device *dev,
					  struct device_attribute *attr,
					  const char *buf, size_t count)
{
	struct thp_state *st = g_thp;
	unsigned int val;

	if (!st)
		return -ENODEV;
	if (kstrtouint(buf, 0, &val))
		return -EINVAL;
	thp_set_status(st, 25, !!val);
	return count;
}
static DEVICE_ATTR(notify_tp_antitouch_status, 0220, NULL,
		   thp_notify_antitouch_store);

static ssize_t thp_wakeup_gesture_show(struct device *dev,
				       struct device_attribute *attr,
				       char *buf)
{
	struct thp_state *st = g_thp;

	if (!st)
		return -ENODEV;
	return sysfs_emit(buf, "%d\n", st->gesture_enable);
}
static ssize_t thp_wakeup_gesture_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct thp_state *st = g_thp;
	int val;

	if (!st)
		return -ENODEV;
	if (kstrtoint(buf, 0, &val) || val < 0)
		return -EINVAL;
	st->gesture_enable = !!val;
	return count;
}
static DEVICE_ATTR(wakeup_gesture_enable, 0600, thp_wakeup_gesture_show,
		   thp_wakeup_gesture_store);

static ssize_t thp_touch_glove_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct thp_state *st = g_thp;

	if (!st)
		return -ENODEV;
	return sysfs_emit(buf, "%d\n", st->glove_enable);
}

static ssize_t thp_touch_glove_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct thp_state *st = g_thp;
	int val;

	if (!st)
		return -ENODEV;
	if (kstrtoint(buf, 0, &val) || val < 0)
		return -EINVAL;
	st->glove_enable = !!val;
	thp_set_status(st, THP_STATUS_GLOVE, !!val);
	return count;
}
static DEVICE_ATTR(touch_glove, 0644, thp_touch_glove_show,
		   thp_touch_glove_store);

static const char * const thp_generic_names[] = {
	"touch_oem_info",
	"supported_func_indicater",
	"touch_sensitivity",
	"easy_wakeup_gesture",
	"easy_wakeup_control",
	"easy_wakeup_position",
	"stylus_wakeup_ctrl",
	"fingerprint_switch_ctrl",
	"fingerprint_int_ctrl",
	"ring_switch_ctrl",
	"ring_setting_config_ctrl",
	"power_switch_ctrl",
	"aod_touch_switch_ctrl",
	"aod_event_report_ctrl",
	"aod_notify_tp_power_ctrl",
	"aod_notify_tp_talk_mode",
	"aod_notify_tp_fullaod_doze_status",
	"aod_notify_double_thp_power_ctrl",
	"fullaod_support_gesture_status",
	"notify_tp_follow_aod_power",
	"support_pocket_antitouch",
	"pocket_antitouch_mode",
	"set_standby_enable",
	"tp_ud_lowpower_ctrl",
	"tp_dfx_info",
	"at_tp_status",
	"trusted_touch_enable",
	"trusted_touch_type",
	"tui_wake_up_enable",
	"calibration_info",
	"calibrate",
	"calibrate_wakeup_gesture",
	"roi_enable",
	"roi_data",
	"roi_data_debug",
	"roi_data_internal",
	"set_phone_call_aft_event",
	"factory_extra_cmd",
	"loglevel",
	"touch_tui_enable",
	"touch_dsm_debug",
	"touch_rawdata_debug",
	"tp_capacitance_test_type",
	"tp_capacitance_test_config",
	"touch_register_operation",
	"touch_wideth",
	"hand_detect",
	"tp_touchpad_window_enable",
};

static int thp_generic_index(const char *name)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(thp_generic_names); i++)
		if (!strcmp(thp_generic_names[i], name))
			return i;
	return -1;
}

static ssize_t thp_generic_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct thp_state *st = g_thp;
	int idx;

	if (!st)
		return -ENODEV;
	idx = thp_generic_index(attr->attr.name);
	if (idx < 0 || idx >= ARRAY_SIZE(st->generic_values))
		return sysfs_emit(buf, "0\n");
	return sysfs_emit(buf, "%u\n", st->generic_values[idx]);
}

static ssize_t thp_generic_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct thp_state *st = g_thp;
	unsigned int val;
	int idx;

	if (!st)
		return -ENODEV;
	idx = thp_generic_index(attr->attr.name);
	if (idx >= 0 && idx < ARRAY_SIZE(st->generic_values) &&
	    !kstrtouint(buf, 0, &val))
		st->generic_values[idx] = val;
	return count;
}

static ssize_t thp_stylus_wakeup_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct thp_state *st = g_thp;

	if (!st)
		return -ENODEV;
	return sysfs_emit(buf, "%u\n", st->stylus_wakeup_value);
}

static ssize_t thp_stylus_wakeup_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct thp_state *st = g_thp;
	unsigned int val;

	if (!st)
		return -ENODEV;
	if (kstrtouint(buf, 0, &val))
		return -EINVAL;
	if (!st->pen_supported) {
		dev_warn(st->dev, "stylus_wakeup_ctrl ignored: pen unsupported\n");
		return -EINVAL;
	}
	switch (val) {
	case 0:
		thp_set_status(st, THP_STATUS_STYLUS, 0);
		st->stylus_wakeup_value = 0;
		break;
	case 1:
	case 2:
		thp_set_status(st, THP_STATUS_STYLUS, 1);
		st->stylus_wakeup_value = val;
		break;
	case 3:
	case 4:
		dev_info(st->dev,
			 "stylus_wakeup_ctrl param %u (status save/restore not implemented)\n",
			 val);
		st->stylus_wakeup_value = val;
		break;
	case 5:
		if (st->support_pen_wakeup) {
			st->stylus_gesture_status = true;
			dev_info(st->dev, "stylus gesture setting enable\n");
		}
		st->stylus_wakeup_value = val;
		break;
	case 6:
		if (st->support_pen_wakeup) {
			st->stylus_gesture_status = false;
			dev_info(st->dev, "stylus gesture setting disable\n");
		}
		st->stylus_wakeup_value = val;
		break;
	default:
		dev_info(st->dev, "stylus_wakeup_ctrl unknown param %u\n", val);
		break;
	}
	return count;
}

static DEVICE_ATTR(stylus_wakeup_ctrl, 0644, thp_stylus_wakeup_show,
		   thp_stylus_wakeup_store);

#define THP_GENERIC_ATTR(name) \
	static DEVICE_ATTR(name, 0644, thp_generic_show, thp_generic_store)

THP_GENERIC_ATTR(touch_oem_info);
THP_GENERIC_ATTR(supported_func_indicater);
THP_GENERIC_ATTR(touch_sensitivity);
THP_GENERIC_ATTR(easy_wakeup_gesture);
THP_GENERIC_ATTR(easy_wakeup_control);
THP_GENERIC_ATTR(easy_wakeup_position);
THP_GENERIC_ATTR(fingerprint_switch_ctrl);
THP_GENERIC_ATTR(fingerprint_int_ctrl);
THP_GENERIC_ATTR(ring_switch_ctrl);
THP_GENERIC_ATTR(ring_setting_config_ctrl);
THP_GENERIC_ATTR(power_switch_ctrl);
THP_GENERIC_ATTR(aod_touch_switch_ctrl);
THP_GENERIC_ATTR(aod_event_report_ctrl);
THP_GENERIC_ATTR(aod_notify_tp_power_ctrl);
THP_GENERIC_ATTR(aod_notify_tp_talk_mode);
THP_GENERIC_ATTR(aod_notify_tp_fullaod_doze_status);
THP_GENERIC_ATTR(aod_notify_double_thp_power_ctrl);
THP_GENERIC_ATTR(fullaod_support_gesture_status);
THP_GENERIC_ATTR(notify_tp_follow_aod_power);
THP_GENERIC_ATTR(support_pocket_antitouch);
THP_GENERIC_ATTR(pocket_antitouch_mode);
THP_GENERIC_ATTR(set_standby_enable);
THP_GENERIC_ATTR(tp_ud_lowpower_ctrl);
THP_GENERIC_ATTR(tp_dfx_info);
THP_GENERIC_ATTR(at_tp_status);
THP_GENERIC_ATTR(trusted_touch_enable);
THP_GENERIC_ATTR(trusted_touch_type);
THP_GENERIC_ATTR(tui_wake_up_enable);
THP_GENERIC_ATTR(calibration_info);
THP_GENERIC_ATTR(calibrate);
THP_GENERIC_ATTR(calibrate_wakeup_gesture);
THP_GENERIC_ATTR(roi_enable);
THP_GENERIC_ATTR(roi_data);
THP_GENERIC_ATTR(roi_data_debug);
THP_GENERIC_ATTR(roi_data_internal);
THP_GENERIC_ATTR(set_phone_call_aft_event);
THP_GENERIC_ATTR(factory_extra_cmd);
THP_GENERIC_ATTR(loglevel);
THP_GENERIC_ATTR(touch_tui_enable);
THP_GENERIC_ATTR(touch_dsm_debug);
THP_GENERIC_ATTR(touch_rawdata_debug);
THP_GENERIC_ATTR(tp_capacitance_test_type);
THP_GENERIC_ATTR(tp_capacitance_test_config);
THP_GENERIC_ATTR(touch_register_operation);
THP_GENERIC_ATTR(touch_wideth);
THP_GENERIC_ATTR(hand_detect);
THP_GENERIC_ATTR(tp_touchpad_window_enable);

static ssize_t thp_screen_status_switch_show(struct device *dev,
					     struct device_attribute *attr,
					     char *buf)
{
	struct thp_state *st = g_thp;

	if (!st)
		return -ENODEV;
	return sysfs_emit(buf, "%u\n", READ_ONCE(st->screen_status));
}

static ssize_t thp_screen_status_switch_store(struct device *dev,
					      struct device_attribute *attr,
					      const char *buf, size_t count)
{
	struct thp_state *st = g_thp;
	int val;

	if (!st)
		return -ENODEV;
	if (kstrtoint(buf, 0, &val) || (val != 0 && val != 1))
		return -EINVAL;
	thp_set_panel_power(st, val != 0);
	return count;
}
static DEVICE_ATTR(screen_status_switch, 0644,
		   thp_screen_status_switch_show,
		   thp_screen_status_switch_store);

static struct attribute *thp_attrs[] = {
	&dev_attr_thp_status.attr,
	&dev_attr_touch_chip_info.attr,
	&dev_attr_hostprocessing.attr,
	&dev_attr_coordinate_protocol.attr,
	&dev_attr_touch_switch.attr,
	&dev_attr_touch_oem_info.attr,
	&dev_attr_supported_func_indicater.attr,
	&dev_attr_touch_glove.attr,
	&dev_attr_touch_sensitivity.attr,
	&dev_attr_touch_window.attr,
	&dev_attr_wakeup_gesture_enable.attr,
	&dev_attr_easy_wakeup_gesture.attr,
	&dev_attr_easy_wakeup_control.attr,
	&dev_attr_easy_wakeup_position.attr,
	&dev_attr_stylus_wakeup_ctrl.attr,
	&dev_attr_fingerprint_switch_ctrl.attr,
	&dev_attr_fingerprint_int_ctrl.attr,
	&dev_attr_ring_switch_ctrl.attr,
	&dev_attr_ring_setting_config_ctrl.attr,
	&dev_attr_power_switch_ctrl.attr,
	&dev_attr_aod_touch_switch_ctrl.attr,
	&dev_attr_aod_event_report_ctrl.attr,
	&dev_attr_aod_notify_tp_power_ctrl.attr,
	&dev_attr_aod_notify_tp_talk_mode.attr,
	&dev_attr_aod_notify_tp_fullaod_doze_status.attr,
	&dev_attr_aod_notify_double_thp_power_ctrl.attr,
	&dev_attr_fullaod_support_gesture_status.attr,
	&dev_attr_notify_tp_follow_aod_power.attr,
	&dev_attr_notify_tp_antitouch_status.attr,
	&dev_attr_support_pocket_antitouch.attr,
	&dev_attr_pocket_antitouch_mode.attr,
	&dev_attr_set_standby_enable.attr,
	&dev_attr_tp_ud_lowpower_ctrl.attr,
	&dev_attr_touch_resume_info.attr,
	&dev_attr_tp_dfx_info.attr,
	&dev_attr_at_tp_status.attr,
	&dev_attr_trusted_touch_enable.attr,
	&dev_attr_trusted_touch_type.attr,
	&dev_attr_tui_wake_up_enable.attr,
	&dev_attr_calibration_info.attr,
	&dev_attr_calibrate.attr,
	&dev_attr_calibrate_wakeup_gesture.attr,
	&dev_attr_roi_enable.attr,
	&dev_attr_roi_data.attr,
	&dev_attr_roi_data_debug.attr,
	&dev_attr_roi_data_internal.attr,
	&dev_attr_charger_state.attr,
	&dev_attr_set_phone_call_aft_event.attr,
	&dev_attr_factory_extra_cmd.attr,
	&dev_attr_loglevel.attr,
	&dev_attr_touch_tui_enable.attr,
	&dev_attr_touch_dsm_debug.attr,
	&dev_attr_touch_rawdata_debug.attr,
	&dev_attr_tp_capacitance_test_type.attr,
	&dev_attr_tp_capacitance_test_config.attr,
	&dev_attr_touch_register_operation.attr,
	&dev_attr_touch_wideth.attr,
	&dev_attr_hand_detect.attr,
	&dev_attr_tp_touchpad_window_enable.attr,
	&dev_attr_screen_status_switch.attr,
	NULL,
};
static const struct attribute_group thp_attr_group = {
	.attrs = thp_attrs,
};

static int thp_init_sysfs(struct thp_state *st)
{
	int ret;
	struct platform_device *pdev;

	pdev = platform_device_alloc("honor_thp", -1);
	if (!pdev)
		return -ENOMEM;
	ret = platform_device_add(pdev);
	if (ret) {
		platform_device_put(pdev);
		return ret;
	}
	ret = sysfs_create_group(&pdev->dev.kobj, &thp_attr_group);
	if (ret) {
		platform_device_unregister(pdev);
		return ret;
	}
	ret = sysfs_create_link(NULL, &pdev->dev.kobj, "touchscreen");
	if (ret) {
		sysfs_remove_group(&pdev->dev.kobj, &thp_attr_group);
		platform_device_unregister(pdev);
		return ret;
	}
	st->tp_pdev = pdev;
	return 0;
}

static void thp_exit_sysfs(struct thp_state *st)
{
	if (!st->tp_pdev)
		return;
	sysfs_remove_link(NULL, "touchscreen");
	sysfs_remove_group(&st->tp_pdev->dev.kobj, &thp_attr_group);
	platform_device_unregister(st->tp_pdev);
	st->tp_pdev = NULL;
}

static int thp_pen_input_register(struct thp_state *st)
{
	struct input_dev *input;
	unsigned int scale;

	input = devm_input_allocate_device(st->dev);
	if (!input)
		return -ENOMEM;
	input->name = "honor,ts_pen";
	input->id.vendor = 0x2888;
	input->id.product = 0x3001;
	input->id.version = 0x0001;

	__set_bit(EV_SYN, input->evbit);
	__set_bit(EV_KEY, input->evbit);
	__set_bit(EV_ABS, input->evbit);
	__set_bit(BTN_TOOL_PEN, input->keybit);
	__set_bit(BTN_TOUCH, input->keybit);
	__set_bit(BTN_STYLUS, input->keybit);
	__set_bit(THP_KEY_STYLUS_WAKEUP, input->keybit);
	__set_bit(THP_KEY_STYLUS_POWERON, input->keybit);
	__set_bit(INPUT_PROP_DIRECT, input->propbit);

	scale = st->support_dynamic_resolution && st->res_scale_pen ?
		st->res_scale_pen : 1;
	input_set_abs_params(input, ABS_X, 0, st->pen_max_x * scale, 0, 0);
	input_set_abs_params(input, ABS_Y, 0, st->pen_max_y * scale, 0, 0);
	input_set_abs_params(input, ABS_PRESSURE, 0, st->pen_max_pressure, 0, 0);
	input_set_abs_params(input, ABS_TILT_X, -st->pen_max_tilt_x,
			     st->pen_max_tilt_x, 0, 0);
	input_set_abs_params(input, ABS_TILT_Y, -st->pen_max_tilt_y,
			     st->pen_max_tilt_y, 0, 0);
	input_set_abs_params(input, THP_ABS_PEN_AUX, 0, 0x7fff, 0, 0);

	if (input_register_device(input))
		return -ENODEV;
	st->pen_input = input;
	return 0;
}

static int thp_input_register(struct thp_state *st)
{
	struct input_dev *input;
	unsigned int scale;
	int ret;

	input = devm_input_allocate_device(st->dev);
	if (!input)
		return -ENOMEM;
	input->name = "input_mt_wrapper";
	input->id.bustype = BUS_SPI;
	input->dev.parent = st->dev;

	__set_bit(EV_SYN, input->evbit);
	__set_bit(EV_KEY, input->evbit);
	__set_bit(EV_ABS, input->evbit);
	__set_bit(BTN_TOUCH, input->keybit);
	__set_bit(BTN_TOOL_FINGER, input->keybit);
	__set_bit(INPUT_PROP_DIRECT, input->propbit);
	/*
	 * Match stock thp.ko dynamic-resolution behaviour: the TSA reports
	 * coordinates multiplied by res_scale (10), so scale the MT axes
	 * accordingly while ABS_X/ABS_Y keep the native panel range.
	 */
	scale = st->res_scale ? st->res_scale : 1;
	input_set_abs_params(input, ABS_X, 0, THP_MT_WRAPPER_MAX_X - 1, 0, 0);
	input_set_abs_params(input, ABS_Y, 0, THP_MT_WRAPPER_MAX_Y - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_X, 0,
			     THP_MT_WRAPPER_MAX_X * scale - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0,
			     THP_MT_WRAPPER_MAX_Y * scale - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE, 0,
			     THP_MT_WRAPPER_MAX_Z, 0, 0);
	input_set_abs_params(input, ABS_MT_TRACKING_ID, 0,
			     THP_MT_WRAPPER_MAX_FINGERS - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 1, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, 1, 0, 0);
	input_set_abs_params(input, ABS_MT_ORIENTATION, -90, 90, 0, 0);
	input_set_abs_params(input, ABS_MT_BLOB_ID, 0,
			     THP_MT_WRAPPER_MAX_FINGERS, 0, 0);
	ret = input_register_device(input);
	if (ret)
		return ret;
	st->input_dev = input;
	return 0;
}

static int thp_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct thp_state *st;
	const char *str;
	struct device_node *child, *pen_np = NULL;
	bool pen_node_found = false;
	u32 v;
	int ret;

	mutex_lock(&g_thp_lock);
	if (g_thp) {
		mutex_unlock(&g_thp_lock);
		return -EBUSY;
	}
	mutex_unlock(&g_thp_lock);

	st = kzalloc_obj(*st);
	if (!st)
		return -ENOMEM;
	refcount_set(&st->refs, 1);
	ret = devm_add_action_or_reset(dev, thp_state_devm_action, st);
	if (ret)
		return ret;
	st->dev = dev;
	st->spi = spi;
	mutex_init(&st->spi_lock);
	mutex_init(&st->power_lock);
	spin_lock_init(&st->status_lock);
	mutex_init(&st->hw_owner_lock);
	mutex_init(&st->frame_lock);
	mutex_init(&st->event_lock);
	mutex_init(&st->cb_lock);
	INIT_LIST_HEAD(&st->frame_list);
	init_waitqueue_head(&st->frame_wq);
	init_waitqueue_head(&st->wrapper_wq);
	mutex_init(&st->grip_lock);
	init_completion(&st->grip_ready);
	st->frame_size = THP_AFE_FRAME_SIZE;
	st->timeout_ms = THP_DEFAULT_TIMEOUT_MS;
	st->block = true;
	st->finger_magnification = 1;
	st->res_scale = 10;
	st->res_scale_pen = 10;
	st->pen_supported = !of_property_read_u32(dev->of_node,
						  "pen_supported", &v) && v;
	st->pen_mt_enable_flag = !of_property_read_u32(dev->of_node,
						       "pen_mt_enable_flag", &v) && v;
	st->support_pen_wakeup = !of_property_read_u32(dev->of_node,
						       "support_pen_wakeup_gesture",
						       &v) && v;
	if (of_property_read_u32(dev->of_node, "support_dynamic_resolution", &v))
		st->support_dynamic_resolution = true;
	else
		st->support_dynamic_resolution = !!v;
	if (st->support_dynamic_resolution) {
		if (!of_property_read_u32(dev->of_node, "res_scale", &v))
			st->res_scale = v;
		if (!of_property_read_u32(dev->of_node, "res_scale_pen", &v))
			st->res_scale_pen = v;
	}
	st->pen_max_x = THP_MT_WRAPPER_MAX_X;
	st->pen_max_y = THP_MT_WRAPPER_MAX_Y;
	st->pen_max_pressure = 4096;
	st->pen_max_tilt_x = 90;
	st->pen_max_tilt_y = 90;
	for_each_child_of_node(dev->of_node, child) {
		if (of_device_is_compatible(child, "honor,thp_pen_input")) {
			pen_np = child;
			break;
		}
	}
	if (pen_np) {
		of_property_read_u32(pen_np, "max_x", &st->pen_max_x);
		of_property_read_u32(pen_np, "max_y", &st->pen_max_y);
		of_property_read_u32(pen_np, "max_pressure",
				     &st->pen_max_pressure);
		of_property_read_u32(pen_np, "max_tilt_x",
				     &st->pen_max_tilt_x);
		of_property_read_u32(pen_np, "max_tilt_y",
				     &st->pen_max_tilt_y);
		pen_node_found = true;
		of_node_put(pen_np);
	}
	st->platform_type = 0;
	st->status = BIT(THP_STATUS_POWER) | BIT(THP_STATUS_CHARGER) |
		     BIT(THP_STATUS_WINDOW_UPDATE) |
		     BIT(THP_STATUS_TOUCH_SCENE);
	st->screen_status = THP_SCREEN_STATUS_ON;
	st->panel_on = true;
	st->input_cfg.abs_max_x = THP_MT_WRAPPER_MAX_X;
	st->input_cfg.abs_max_y = THP_MT_WRAPPER_MAX_Y;
	st->input_cfg.abs_max_z = THP_MT_WRAPPER_MAX_Z;
	st->input_cfg.tracking_id_max = THP_MT_WRAPPER_MAX_FINGERS;
	st->input_cfg.major_max = 1;
	st->input_cfg.minor_max = 1;
	st->input_cfg.orientation_min = -90;
	st->input_cfg.orientation_max = 90;
	st->input_cfg.tool_type_max = 1;
	strscpy(st->project_id, "T174BJ320", sizeof(st->project_id));
	if (!of_property_read_string(dev->of_node, "project-id", &str))
		strscpy(st->project_id, str, sizeof(st->project_id));
	snprintf(st->chip_info, sizeof(st->chip_info), "ilitek-%s-dpt",
		 st->project_id);

	st->pins = devm_pinctrl_get(dev);
	if (IS_ERR(st->pins)) {
		ret = PTR_ERR(st->pins);
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret, "failed to get pinctrl\n");
		st->pins = NULL;
	}
	if (st->pins) {
		st->pinctrl_default = pinctrl_lookup_state(st->pins, "default");
		if (IS_ERR(st->pinctrl_default))
			return dev_err_probe(dev, PTR_ERR(st->pinctrl_default),
					     "failed to get default pinctrl state\n");
		st->pinctrl_idle = pinctrl_lookup_state(st->pins, "idle");
		if (IS_ERR(st->pinctrl_idle))
			return dev_err_probe(dev, PTR_ERR(st->pinctrl_idle),
					     "failed to get idle pinctrl state\n");
		ret = thp_select_pinctrl(st, true);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to select default pinctrl state\n");
	}

	st->rst_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(st->rst_gpio))
		return dev_err_probe(dev, PTR_ERR(st->rst_gpio),
				     "failed to get reset gpio\n");
	st->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(st->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(st->irq_gpio),
				     "failed to get irq gpio\n");
	st->irq = gpiod_to_irq(st->irq_gpio);
	if (st->irq < 0)
		return dev_err_probe(dev, st->irq, "failed to map irq gpio\n");

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "spi_setup failed\n");

	ret = devm_request_threaded_irq(dev, st->irq, thp_irq_handler,
					thp_irq_thread_fn,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"thp", st);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");
	disable_irq(st->irq);
	st->irq_enabled = false;

	ret = thp_ilitek_detect(st);
	if (ret)
		return ret;

	thp_publish_state(st);
	spi_set_drvdata(spi, st);

	ret = thp_input_register(st);
	if (ret) {
		thp_unpublish_state(st);
		return ret;
	}
	if (st->pen_supported && pen_node_found) {
		ret = thp_pen_input_register(st);
		if (ret)
			dev_warn(dev, "pen input register failed: %d\n", ret);
	} else if (st->pen_supported) {
		dev_warn(dev, "honor,thp_pen_input node missing; pen input disabled\n");
	}

	ret = thp_init_sysfs(st);
	if (ret) {
		thp_unpublish_state(st);
		return ret;
	}

	st->thp_misc.minor = MISC_DYNAMIC_MINOR;
	st->thp_misc.name = "thp";
	st->thp_misc.fops = &thp_dev_fops;
	st->thp_misc.parent = dev;
	st->thp_misc.mode = 0666;
	ret = misc_register(&st->thp_misc);
	if (ret)
		goto err_sysfs;

	st->wrapper_misc.minor = MISC_DYNAMIC_MINOR;
	st->wrapper_misc.name = "input_mt_wrapper";
	st->wrapper_misc.fops = &thp_wrapper_fops;
	st->wrapper_misc.parent = dev;
	st->wrapper_misc.mode = 0660;
	ret = misc_register(&st->wrapper_misc);
	if (ret)
		goto err_thp_misc;

	st->panel_nb.notifier_call = thp_panel_power_notify;
	ret = ylp_panel_register_power_notifier(&st->panel_nb);
	if (ret) {
		misc_deregister(&st->wrapper_misc);
		goto err_thp_misc;
	}

	dev_info(dev, "THP hostprocessing driver ready: %s\n", st->chip_info);
	return 0;

err_thp_misc:
	misc_deregister(&st->thp_misc);
err_sysfs:
	thp_exit_sysfs(st);
	thp_unpublish_state(st);
	return ret;
}

static void thp_remove(struct spi_device *spi)
{
	struct thp_state *st = spi_get_drvdata(spi);

	if (!st)
		return;
	WRITE_ONCE(st->removed, true);
	thp_unpublish_state(st);
	wake_up_interruptible_all(&st->frame_wq);
	wake_up_interruptible_all(&st->wrapper_wq);
	complete_all(&st->grip_ready);
	ylp_panel_unregister_power_notifier(&st->panel_nb);
	misc_deregister(&st->wrapper_misc);
	misc_deregister(&st->thp_misc);
	thp_exit_sysfs(st);
	thp_set_power(st, false);
	mutex_lock(&st->power_lock);
	st->irq_enabled = false;
	mutex_unlock(&st->power_lock);
	thp_clear_frames(st);
}

static int thp_suspend(struct device *dev)
{
	struct thp_state *st = dev_get_drvdata(dev);

	thp_set_power(st, false);
	return 0;
}

static int thp_resume(struct device *dev)
{
	struct thp_state *st = dev_get_drvdata(dev);

	thp_set_power(st, READ_ONCE(st->panel_on));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(thp_pm_ops, thp_suspend, thp_resume);

static const struct spi_device_id thp_id[] = {
	{ "thp", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, thp_id);

static const struct of_device_id thp_of_match[] = {
	{ .compatible = "honor,thp" },
	{ }
};
MODULE_DEVICE_TABLE(of, thp_of_match);

static struct spi_driver thp_driver = {
	.id_table = thp_id,
	.driver = {
		.name = "honor-thp",
		.of_match_table = thp_of_match,
		.pm = pm_sleep_ptr(&thp_pm_ops),
	},
	.probe = thp_probe,
	.remove = thp_remove,
};
module_spi_driver(thp_driver);

MODULE_DESCRIPTION("Honor THP hostprocessing touchscreen compatibility driver");
MODULE_LICENSE("GPL");
