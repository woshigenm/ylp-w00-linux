/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Internal state and helpers shared by the qcom_battmgr composite driver.
 */
#ifndef _QCOM_BATTMGR_CORE_H
#define _QCOM_BATTMGR_CORE_H

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/mutex.h>
#include <linux/power_supply.h>
#include <linux/spinlock.h>
#include <linux/thermal.h>
#include <linux/types.h>
#include <linux/workqueue.h>
#include <linux/soc/qcom/pmic_glink.h>

#include "qcom_battmgr_oem.h"

#define BATTMGR_STRING_LEN	128

#define BATTMGR_BAT_PROPERTY_GET	0x30
#define BATTMGR_USB_PROPERTY_GET	0x32
#define BATT_CAPACITY			4
#define BATT_VOLT_NOW			7
#define BATT_CURR_NOW			9
#define BATT_TEMP			12
#define BATT_CHG_COUNTER		14
#define USB_ONLINE			0
#define USB_ADAP_TYPE			7

enum qcom_battmgr_variant {
	QCOM_BATTMGR_SC8280XP,
	QCOM_BATTMGR_SM8350,
	QCOM_BATTMGR_SM8550,
	QCOM_BATTMGR_X1E80100,
};

enum qcom_battmgr_unit {
	QCOM_BATTMGR_UNIT_mWh = 0,
	QCOM_BATTMGR_UNIT_mAh = 1
};

struct qcom_battmgr_info {
	bool valid;

	bool present;
	unsigned int charge_type;
	unsigned int design_capacity;
	unsigned int last_full_capacity;
	unsigned int voltage_max_design;
	unsigned int voltage_max;
	unsigned int capacity_low;
	unsigned int capacity_warning;
	unsigned int cycle_count;
	unsigned int charge_count;
	unsigned int charge_ctrl_start;
	unsigned int charge_ctrl_end;
	unsigned int charge_ctrl_limit;
	unsigned int charge_ctrl_limit_max;
	bool charge_ctrl_limit_max_valid;
	char model_number[BATTMGR_STRING_LEN];
	char serial_number[BATTMGR_STRING_LEN];
	char oem_info[BATTMGR_STRING_LEN];
	unsigned char technology;
	unsigned char day;
	unsigned char month;
	unsigned short year;
};

struct qcom_battmgr_status {
	unsigned int status;
	unsigned int health;
	unsigned int capacity;
	unsigned int percent;
	int current_now;
	int power_now;
	unsigned int voltage_now;
	unsigned int voltage_ocv;
	int temperature;
	unsigned int resistance;
	unsigned int soh_percent;

	unsigned int discharge_time;
	unsigned int charge_time;
};

struct qcom_battmgr_ac {
	bool online;
};

struct qcom_battmgr_usb {
	bool online;
	unsigned int voltage_now;
	unsigned int voltage_max;
	unsigned int current_now;
	unsigned int current_max;
	unsigned int current_limit;
	unsigned int usb_type;
};

struct qcom_battmgr_wireless {
	bool online;
	unsigned int voltage_now;
	unsigned int voltage_max;
	unsigned int current_now;
	unsigned int current_max;
};

struct qcom_battmgr {
	struct device *dev;
	struct pmic_glink_client *client;

	enum qcom_battmgr_variant variant;

	struct power_supply *ac_psy;
	struct power_supply *bat_psy;
	struct power_supply *usb_psy;
	struct power_supply *wls_psy;

	enum qcom_battmgr_unit unit;

	int error;
	struct completion ack;

	bool service_up;

	struct qcom_battmgr_info info;
	struct qcom_battmgr_status status;
	struct qcom_battmgr_ac ac;
	struct qcom_battmgr_usb usb;
	struct qcom_battmgr_wireless wireless;

	struct work_struct enable_work;
	struct delayed_work notify_retry_work;
	u32 notify_retry_count;
	u32 notify_retry_delay_ms;
	bool enable_work_inited;
	bool notify_retry_inited;

	struct thermal_cooling_device *cooling_dev;
	u32 *thermal_levels;
	int num_thermal_levels;
	u32 thermal_fcc_step;
	u32 thermal_fcc_ua;
	int curr_thermal_level;
	bool cooling_setup_done;
	/* Highest state requested by the thermal core; guards against override. */
	int thermal_core_level;
	struct mutex thermal_lock; /* protects thermal guard and FCC state */

	u32 restrict_fcc_ua;
	bool restrict_chg_en;
	u32 usb_icl_ua;
	bool usb_icl_set;
	u32 fcc_limit_ua;
	bool fcc_limit_set;
	bool charge_ctrl_en;
	bool charge_ctrl_en_valid;

	/* YLP-W00 software battery/board temperature guard state. */
	int thermal_guard_state;
	struct mutex cooling_setup_lock; /* serializes cooling device setup */

	/* Read-only battery request/notification diagnostics. */
	atomic64_t req_total;
	atomic64_t req_send_err;
	atomic64_t req_timeout;
	atomic64_t req_fw_err;
	atomic_t last_req_opcode;
	atomic_t last_req_err;
	atomic64_t bat_get_total;
	atomic64_t bat_get_fail;
	atomic64_t bat_get_timeout;
	atomic_t last_bat_prop;
	atomic_t last_bat_err;
	atomic64_t usb_get_total;
	atomic64_t usb_get_fail;
	atomic64_t usb_get_timeout;
	atomic_t last_usb_prop;
	atomic_t last_usb_err;
	atomic64_t wls_get_total;
	atomic64_t wls_get_fail;
	atomic64_t wls_get_timeout;
	atomic_t last_wls_prop;
	atomic_t last_wls_err;
	atomic64_t notify_total;
	atomic64_t notify_bat;
	atomic64_t notify_usb;
	atomic64_t notify_wls;
	atomic64_t notify_unknown;
	atomic_t last_notify_id;
	atomic64_t last_notify_ns;
	atomic64_t changed_bat;
	atomic64_t changed_usb;
	atomic64_t changed_wls;

	struct qcom_battmgr_oem oem;

	/*
	 * @lock is used to prevent concurrent power supply requests to the
	 * firmware, as it then stops responding.
	 */
	struct mutex lock;
};

int qcom_battmgr_request_property(struct qcom_battmgr *battmgr, int opcode,
				  int property, u32 value);
int qcom_battmgr_apply_thermal_level(struct qcom_battmgr *battmgr, int state);
int qcom_battmgr_setup_cooling(struct qcom_battmgr *battmgr);

#endif /* _QCOM_BATTMGR_CORE_H */
