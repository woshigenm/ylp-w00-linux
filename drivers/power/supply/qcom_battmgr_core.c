// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2019-2020, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022, Linaro Ltd
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */
#include <linux/atomic.h>
#include <linux/auxiliary_bus.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/device/class.h>
#include <linux/devm-helpers.h>
#include <linux/kobject.h>
#include <linux/sysfs.h>
#include <linux/uidgid.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/soc/qcom/pdr.h>
#include <linux/soc/qcom/pmic_glink.h>
#include <linux/jiffies.h>
#include <linux/kstrtox.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/thermal.h>
#include <linux/timekeeping.h>
#include <linux/workqueue.h>
#include <linux/math.h>
#include <linux/units.h>
#include <linux/unaligned.h>

#include "qcom_battmgr_core.h"

#define BATTMGR_CHEMISTRY_LEN	4

#define BATTMGR_NOTIFY_RETRY_MIN_MS	2000
#define BATTMGR_NOTIFY_RETRY_MAX_MS	30000

#define BATTMGR_BAT_STATUS		0x1

#define BATTMGR_REQUEST_NOTIFICATION	0x4

#define BATTMGR_NOTIFICATION		0x7
#define NOTIF_BAT_PROPERTY		0x30
#define NOTIF_USB_PROPERTY		0x32
#define NOTIF_WLS_PROPERTY		0x34
#define NOTIF_BAT_STATUS		0x80
#define NOTIF_BAT_INFO			0x81
#define NOTIF_BAT_CHARGING_STATE	0x83

#define BATTMGR_BAT_INFO		0x9

#define BATTMGR_BAT_DISCHARGE_TIME	0xc

#define BATTMGR_BAT_CHARGE_TIME		0xd

#define BATTMGR_BAT_PROPERTY_SET	0x31
#define BATT_STATUS			0
#define BATT_HEALTH			1
#define BATT_PRESENT			2
#define BATT_CHG_TYPE			3
#define BATT_SOH			5
#define BATT_VOLT_OCV			6
#define BATT_VOLT_MAX			8
#define BATT_CHG_CTRL_LIM		10
#define BATT_CHG_CTRL_LIM_MAX		11
#define BATT_TECHNOLOGY			13
#define BATT_CYCLE_COUNT		15
#define BATT_CHG_FULL_DESIGN		16
#define BATT_CHG_FULL			17
#define BATT_MODEL_NAME			18
#define BATT_TTF_AVG			19
#define BATT_TTE_AVG			20
#define BATT_RESISTANCE			21
#define BATT_POWER_NOW			22
#define BATT_POWER_AVG			23
#define BATT_CHG_CTRL_EN		24
#define BATT_CHG_CTRL_START_THR		25
#define BATT_CHG_CTRL_END_THR		26

#define BATTMGR_USB_PROPERTY_SET	0x33
#define USB_VOLT_NOW			1
#define USB_VOLT_MAX			2
#define USB_CURR_NOW			3
#define USB_CURR_MAX			4
#define USB_INPUT_CURR_LIMIT		5
#define USB_TYPE			6
#define USB_MOISTURE_DET_EN		8
#define USB_MOISTURE_DET_STS		9
#define USB_INPUT_CURR_LIMIT_MAX	5000000

#define BATTMGR_WLS_PROPERTY_GET	0x34
#define BATTMGR_WLS_PROPERTY_SET	0x35
#define WLS_ONLINE			0
#define WLS_VOLT_NOW			1
#define WLS_VOLT_MAX			2
#define WLS_CURR_NOW			3
#define WLS_CURR_MAX			4
#define WLS_TYPE			5
#define WLS_BOOST_EN			6

#define BATTMGR_CHG_CTRL_LIMIT_EN	0x48
#define CHARGE_CTRL_START_THR_MIN	50
#define CHARGE_CTRL_START_THR_MAX	95
#define CHARGE_CTRL_END_THR_MIN		55
#define CHARGE_CTRL_END_THR_MAX		100
#define CHARGE_CTRL_DELTA_SOC		5

struct qcom_battmgr_enable_request {
	struct pmic_glink_hdr hdr;
	__le32 battery_id;
	__le32 power_state;
	__le32 low_capacity;
	__le32 high_capacity;
};

struct qcom_battmgr_property_request {
	struct pmic_glink_hdr hdr;
	__le32 battery;
	__le32 property;
	__le32 value;
};

struct qcom_battmgr_update_request {
	struct pmic_glink_hdr hdr;
	__le32 battery_id;
};

struct qcom_battmgr_charge_time_request {
	struct pmic_glink_hdr hdr;
	__le32 battery_id;
	__le32 percent;
	__le32 reserved;
};

struct qcom_battmgr_discharge_time_request {
	struct pmic_glink_hdr hdr;
	__le32 battery_id;
	__le32 rate; /* 0 for current rate */
	__le32 reserved;
};

struct qcom_battmgr_charge_ctrl_request {
	struct pmic_glink_hdr hdr;
	__le32 enable;
	__le32 target_soc;
	__le32 delta_soc;
};

struct qcom_battmgr_message {
	struct pmic_glink_hdr hdr;
	union {
		struct {
			__le32 property;
			__le32 value;
			__le32 result;
		} intval;
		struct {
			__le32 property;
			char model[BATTMGR_STRING_LEN];
		} strval;
		struct {
			/*
			 * 0: mWh
			 * 1: mAh
			 */
			__le32 power_unit;
			__le32 design_capacity;
			__le32 last_full_capacity;
			/*
			 * 0 nonrechargable
			 * 1 rechargable
			 */
			__le32 battery_tech;
			__le32 design_voltage; /* mV */
			__le32 capacity_low;
			__le32 capacity_warning;
			__le32 cycle_count;
			/* thousandth of percent */
			__le32 accuracy;
			__le32 max_sample_time_ms;
			__le32 min_sample_time_ms;
			__le32 max_average_interval_ms;
			__le32 min_average_interval_ms;
			/* granularity between low and warning */
			__le32 capacity_granularity1;
			/* granularity between warning and full */
			__le32 capacity_granularity2;
			/*
			 * 0: no
			 * 1: cold
			 * 2: hot
			 */
			__le32 swappable;
			__le32 capabilities;
			char model_number[BATTMGR_STRING_LEN];
			char serial_number[BATTMGR_STRING_LEN];
			char battery_type[BATTMGR_STRING_LEN];
			char oem_info[BATTMGR_STRING_LEN];
			char battery_chemistry[BATTMGR_CHEMISTRY_LEN];
			char uid[BATTMGR_STRING_LEN];
			__le32 critical_bias;
			u8 day;
			u8 month;
			__le16 year;
			__le32 battery_id;
		} info;
		struct {
			/*
			 * BIT(0) discharging
			 * BIT(1) charging
			 * BIT(2) critical low
			 */
			__le32 battery_state;
			/* mWh or mAh, based on info->power_unit */
			__le32 capacity;
			__le32 rate;
			/* mv */
			__le32 battery_voltage;
			/*
			 * BIT(0) power online
			 * BIT(1) discharging
			 * BIT(2) charging
			 * BIT(3) battery critical
			 */
			__le32 power_state;
			/*
			 * 1: AC
			 * 2: USB
			 * 3: Wireless
			 */
			__le32 charging_source;
			__le32 temperature;
		} status;
		__le32 time;
		__le32 notification;
	};
};

#define BATTMGR_CHARGING_SOURCE_AC	1
#define BATTMGR_CHARGING_SOURCE_USB	2
#define BATTMGR_CHARGING_SOURCE_WIRELESS 3

static int qcom_battmgr_request(struct qcom_battmgr *battmgr, void *data, size_t len)
{
	const struct pmic_glink_hdr *hdr = data;
	unsigned long left;
	u32 opcode = 0;
	int ret;

	if (len >= sizeof(*hdr))
		opcode = le32_to_cpu(hdr->opcode);

	reinit_completion(&battmgr->ack);

	battmgr->error = 0;
	atomic64_inc(&battmgr->req_total);
	atomic_set(&battmgr->last_req_opcode, opcode);

	ret = pmic_glink_send(battmgr->client, data, len);
	if (ret < 0) {
		atomic64_inc(&battmgr->req_send_err);
		atomic_set(&battmgr->last_req_err, ret);
		return ret;
	}

	left = wait_for_completion_timeout(&battmgr->ack, HZ);
	if (!left) {
		atomic64_inc(&battmgr->req_timeout);
		atomic_set(&battmgr->last_req_err, -ETIMEDOUT);
		dev_warn_ratelimited(battmgr->dev,
				     "request opcode %#x timed out\n", opcode);
		return -ETIMEDOUT;
	}

	if (battmgr->error) {
		atomic64_inc(&battmgr->req_fw_err);
		atomic_set(&battmgr->last_req_err, battmgr->error);
	} else {
		atomic_set(&battmgr->last_req_err, 0);
	}

	return battmgr->error;
}

int qcom_battmgr_request_property(struct qcom_battmgr *battmgr, int opcode,
				  int property, u32 value)
{
	struct qcom_battmgr_property_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(opcode),
		.battery = cpu_to_le32(0),
		.property = cpu_to_le32(property),
		.value = cpu_to_le32(value),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_update_status(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_update_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_BAT_STATUS),
		.battery_id = cpu_to_le32(0),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_update_info(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_update_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_BAT_INFO),
		.battery_id = cpu_to_le32(0),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_update_charge_time(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_charge_time_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_BAT_CHARGE_TIME),
		.battery_id = cpu_to_le32(0),
		.percent = cpu_to_le32(100),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_update_discharge_time(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_discharge_time_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_BAT_DISCHARGE_TIME),
		.battery_id = cpu_to_le32(0),
		.rate = cpu_to_le32(0),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static const u8 sm8350_bat_prop_map[] = {
	[POWER_SUPPLY_PROP_STATUS] = BATT_STATUS,
	[POWER_SUPPLY_PROP_HEALTH] = BATT_HEALTH,
	[POWER_SUPPLY_PROP_PRESENT] = BATT_PRESENT,
	[POWER_SUPPLY_PROP_CHARGE_TYPE] = BATT_CHG_TYPE,
	[POWER_SUPPLY_PROP_CAPACITY] = BATT_CAPACITY,
	[POWER_SUPPLY_PROP_VOLTAGE_OCV] = BATT_VOLT_OCV,
	[POWER_SUPPLY_PROP_VOLTAGE_NOW] = BATT_VOLT_NOW,
	[POWER_SUPPLY_PROP_VOLTAGE_MAX] = BATT_VOLT_MAX,
	[POWER_SUPPLY_PROP_CURRENT_NOW] = BATT_CURR_NOW,
	[POWER_SUPPLY_PROP_TEMP] = BATT_TEMP,
	[POWER_SUPPLY_PROP_TECHNOLOGY] = BATT_TECHNOLOGY,
	[POWER_SUPPLY_PROP_CHARGE_COUNTER] =  BATT_CHG_COUNTER,
	[POWER_SUPPLY_PROP_CYCLE_COUNT] = BATT_CYCLE_COUNT,
	[POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN] =  BATT_CHG_FULL_DESIGN,
	[POWER_SUPPLY_PROP_CHARGE_FULL] = BATT_CHG_FULL,
	[POWER_SUPPLY_PROP_MODEL_NAME] = BATT_MODEL_NAME,
	[POWER_SUPPLY_PROP_TIME_TO_FULL_AVG] = BATT_TTF_AVG,
	[POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG] = BATT_TTE_AVG,
	[POWER_SUPPLY_PROP_INTERNAL_RESISTANCE] = BATT_RESISTANCE,
	[POWER_SUPPLY_PROP_STATE_OF_HEALTH] = BATT_SOH,
	[POWER_SUPPLY_PROP_POWER_NOW] = BATT_POWER_NOW,
	[POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT] = BATT_CHG_CTRL_LIM,
	[POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX] = BATT_CHG_CTRL_LIM_MAX,
	[POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD] = BATT_CHG_CTRL_START_THR,
	[POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD] = BATT_CHG_CTRL_END_THR,
};

static int qcom_battmgr_bat_sm8350_update(struct qcom_battmgr *battmgr,
					  enum power_supply_property psp)
{
	unsigned int prop;
	int ret;

	if (psp >= ARRAY_SIZE(sm8350_bat_prop_map))
		return -EINVAL;

	/*
	 * On YLP-W00 the SoCCP BATT_CAPACITY/BATT_CHG_COUNTER/BATT_CHG_FULL
	 * property GET responses can stay frozen while discharging until
	 * charger insertion.  The OEM prop7 poll work refreshes them from
	 * OEM glink
	 * property 7; keep those live cache values instead of overwriting them
	 * with the stale property values on every sysfs read.
	 */
	if (qcom_battmgr_oem_status_fresh(battmgr) &&
	    (psp == POWER_SUPPLY_PROP_CAPACITY ||
	     psp == POWER_SUPPLY_PROP_CHARGE_COUNTER ||
	     psp == POWER_SUPPLY_PROP_CHARGE_FULL))
		return 0;

	prop = sm8350_bat_prop_map[psp];

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET, prop, 0);
	mutex_unlock(&battmgr->lock);

	atomic64_inc(&battmgr->bat_get_total);
	if (ret) {
		atomic64_inc(&battmgr->bat_get_fail);
		if (ret == -ETIMEDOUT)
			atomic64_inc(&battmgr->bat_get_timeout);
		atomic_set(&battmgr->last_bat_prop, prop);
		atomic_set(&battmgr->last_bat_err, ret);
	} else {
		atomic_set(&battmgr->last_bat_err, 0);
	}

	return ret;
}

static int qcom_battmgr_bat_sc8280xp_update(struct qcom_battmgr *battmgr,
					    enum power_supply_property psp)
{
	int ret;

	mutex_lock(&battmgr->lock);

	if (!battmgr->info.valid) {
		ret = qcom_battmgr_update_info(battmgr);
		if (ret < 0)
			goto out_unlock;
		battmgr->info.valid = true;
	}

	ret = qcom_battmgr_update_status(battmgr);
	if (ret < 0)
		goto out_unlock;

	if (psp == POWER_SUPPLY_PROP_TIME_TO_FULL_AVG) {
		ret = qcom_battmgr_update_charge_time(battmgr);
		if (ret < 0) {
			ret = -ENODATA;
			goto out_unlock;
		}
	}

	if (psp == POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG) {
		ret = qcom_battmgr_update_discharge_time(battmgr);
		if (ret < 0) {
			ret = -ENODATA;
			goto out_unlock;
		}
	}

out_unlock:
	mutex_unlock(&battmgr->lock);
	return ret;
}

static int qcom_battmgr_bat_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	enum qcom_battmgr_unit unit = battmgr->unit;
	int ret;

	if (!battmgr->service_up)
		return -EAGAIN;

	if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
	    battmgr->variant == QCOM_BATTMGR_X1E80100)
		ret = qcom_battmgr_bat_sc8280xp_update(battmgr, psp);
	else
		ret = qcom_battmgr_bat_sm8350_update(battmgr, psp);
	if (ret < 0)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = battmgr->status.status;
		if (qcom_battmgr_oem_active_charging(battmgr))
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = battmgr->info.charge_type;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = battmgr->status.health;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = battmgr->info.present;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = battmgr->info.technology;
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		val->intval = battmgr->info.cycle_count;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = battmgr->info.voltage_max_design;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = battmgr->info.voltage_max;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = battmgr->status.voltage_now;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		val->intval = battmgr->status.voltage_ocv;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = battmgr->status.current_now;
		break;
	case POWER_SUPPLY_PROP_POWER_NOW:
		val->intval = battmgr->status.power_now;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		if (unit != QCOM_BATTMGR_UNIT_mAh)
			return -ENODATA;
		val->intval = battmgr->info.design_capacity;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		if (unit != QCOM_BATTMGR_UNIT_mAh)
			return -ENODATA;
		val->intval = battmgr->info.last_full_capacity;
		break;
	case POWER_SUPPLY_PROP_CHARGE_EMPTY:
		if (unit != QCOM_BATTMGR_UNIT_mAh)
			return -ENODATA;
		val->intval = battmgr->info.capacity_low;
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		if (unit != QCOM_BATTMGR_UNIT_mAh)
			return -ENODATA;
		val->intval = battmgr->status.capacity;
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		val->intval = battmgr->info.charge_count;
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
		if (unit != QCOM_BATTMGR_UNIT_mWh)
			return -ENODATA;
		val->intval = battmgr->info.design_capacity;
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL:
		if (unit != QCOM_BATTMGR_UNIT_mWh)
			return -ENODATA;
		val->intval = battmgr->info.last_full_capacity;
		break;
	case POWER_SUPPLY_PROP_ENERGY_EMPTY:
		if (unit != QCOM_BATTMGR_UNIT_mWh)
			return -ENODATA;
		val->intval = battmgr->info.capacity_low;
		break;
	case POWER_SUPPLY_PROP_ENERGY_NOW:
		if (unit != QCOM_BATTMGR_UNIT_mWh)
			return -ENODATA;
		val->intval = battmgr->status.capacity;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		if (battmgr->status.percent == (unsigned int)-1)
			return -ENODATA;
		val->intval = battmgr->status.percent;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = battmgr->status.temperature;
		break;
	case POWER_SUPPLY_PROP_INTERNAL_RESISTANCE:
		val->intval = battmgr->status.resistance;
		break;
	case POWER_SUPPLY_PROP_STATE_OF_HEALTH:
		val->intval = battmgr->status.soh_percent;
		break;
	case POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG:
		val->intval = battmgr->status.discharge_time;
		break;
	case POWER_SUPPLY_PROP_TIME_TO_FULL_AVG:
		val->intval = battmgr->status.charge_time;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
		val->intval = battmgr->info.charge_ctrl_limit;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX:
		val->intval = battmgr->info.charge_ctrl_limit_max;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		val->intval = battmgr->info.charge_ctrl_start;
		break;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		val->intval = battmgr->info.charge_ctrl_end;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_YEAR:
		val->intval = battmgr->info.year;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_MONTH:
		val->intval = battmgr->info.month;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURE_DAY:
		val->intval = battmgr->info.day;
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = battmgr->info.model_number;
		break;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = battmgr->info.oem_info;
		break;
	case POWER_SUPPLY_PROP_SERIAL_NUMBER:
		val->strval = battmgr->info.serial_number;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int qcom_battmgr_set_charge_control(struct qcom_battmgr *battmgr,
					   u32 target_soc, u32 delta_soc)
{
	struct qcom_battmgr_charge_ctrl_request request = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BATTMGR_CHG_CTRL_LIMIT_EN),
		.enable = cpu_to_le32(1),
		.target_soc = cpu_to_le32(target_soc),
		.delta_soc = cpu_to_le32(delta_soc),
	};

	return qcom_battmgr_request(battmgr, &request, sizeof(request));
}

static int qcom_battmgr_get_charge_ctrl_en(struct qcom_battmgr *battmgr)
{
	int ret;

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET,
					    BATT_CHG_CTRL_EN, 0);
	if (ret)
		return ret;

	if (!battmgr->charge_ctrl_en_valid)
		return -ENODATA;

	return 0;
}

static int qcom_battmgr_set_charge_ctrl_en(struct qcom_battmgr *battmgr, bool en)
{
	int ret;

	if (battmgr->variant != QCOM_BATTMGR_SM8550)
		return -EINVAL;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_SET,
					    BATT_CHG_CTRL_EN, en ? 1 : 0);
	if (!ret) {
		battmgr->charge_ctrl_en = en;
		battmgr->charge_ctrl_en_valid = true;
	}
	mutex_unlock(&battmgr->lock);

	return ret;
}

static int qcom_battmgr_get_charge_limit_max(struct qcom_battmgr *battmgr)
{
	int ret;

	if (battmgr->info.charge_ctrl_limit_max_valid)
		return 0;

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET,
					    BATT_CHG_CTRL_LIM_MAX, 0);
	if (ret)
		return ret;

	if (!battmgr->info.charge_ctrl_limit_max)
		return -ENODATA;

	return 0;
}

static int qcom_battmgr_set_charge_control_limit(struct qcom_battmgr *battmgr, int limit)
{
	int ret;

	/*
	 * Match the vendor charger interface: BATT_CHG_CTRL_LIM takes the FCC
	 * in uA and is bounded by the firmware-reported BATT_CHG_CTRL_LIM_MAX.
	 */
	if (battmgr->variant != QCOM_BATTMGR_SM8550 || limit < 0)
		return -EINVAL;

	mutex_lock(&battmgr->lock);

	ret = qcom_battmgr_get_charge_limit_max(battmgr);
	if (ret)
		goto out_unlock;

	if ((u32)limit > battmgr->info.charge_ctrl_limit_max) {
		ret = -EINVAL;
		goto out_unlock;
	}

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_SET,
					    BATT_CHG_CTRL_LIM, limit);
	if (!ret) {
		battmgr->info.charge_ctrl_limit = limit;
		battmgr->fcc_limit_ua = limit;
		battmgr->fcc_limit_set = true;
	}

out_unlock:
	mutex_unlock(&battmgr->lock);
	return ret;
}

static int qcom_battmgr_set_charge_start_threshold(struct qcom_battmgr *battmgr, int start_soc)
{
	u32 target_soc, delta_soc;
	int ret;

	start_soc = clamp(start_soc, CHARGE_CTRL_START_THR_MIN, CHARGE_CTRL_START_THR_MAX);

	/*
	 * If the new start threshold is larger than the old end threshold,
	 * move the end threshold one step (DELTA_SOC) after the new start
	 * threshold.
	 */
	if (start_soc > battmgr->info.charge_ctrl_end) {
		target_soc = start_soc + CHARGE_CTRL_DELTA_SOC;
		target_soc = min_t(u32, target_soc, CHARGE_CTRL_END_THR_MAX);
		delta_soc = target_soc - start_soc;
		delta_soc = min_t(u32, delta_soc, CHARGE_CTRL_DELTA_SOC);
	} else {
		target_soc =  battmgr->info.charge_ctrl_end;
		delta_soc = battmgr->info.charge_ctrl_end - start_soc;
	}

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_get_charge_ctrl_en(battmgr);
	if (ret)
		goto out_unlock;
	if (!battmgr->charge_ctrl_en) {
		ret = 0;
		goto out_unlock;
	}
	ret = qcom_battmgr_set_charge_control(battmgr, target_soc, delta_soc);
	if (!ret) {
		battmgr->info.charge_ctrl_start = start_soc;
		battmgr->info.charge_ctrl_end = target_soc;
	}
out_unlock:
	mutex_unlock(&battmgr->lock);

	return ret;
}

static int qcom_battmgr_set_charge_end_threshold(struct qcom_battmgr *battmgr, int end_soc)
{
	u32 delta_soc = CHARGE_CTRL_DELTA_SOC;
	int ret;

	end_soc = clamp(end_soc, CHARGE_CTRL_END_THR_MIN, CHARGE_CTRL_END_THR_MAX);

	if (battmgr->info.charge_ctrl_start && end_soc > battmgr->info.charge_ctrl_start)
		delta_soc = end_soc - battmgr->info.charge_ctrl_start;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_get_charge_ctrl_en(battmgr);
	if (ret)
		goto out_unlock;
	if (!battmgr->charge_ctrl_en) {
		ret = 0;
		goto out_unlock;
	}
	ret = qcom_battmgr_set_charge_control(battmgr, end_soc, delta_soc);
	if (!ret) {
		battmgr->info.charge_ctrl_start = end_soc - delta_soc;
		battmgr->info.charge_ctrl_end = end_soc;
	}
out_unlock:
	mutex_unlock(&battmgr->lock);

	return ret;
}

static int qcom_battmgr_charge_control_thresholds_init(struct qcom_battmgr *battmgr)
{
	int ret;
	u8 en, end_soc, start_soc, delta_soc;

	ret = nvmem_cell_read_u8(battmgr->dev->parent, "charge_limit_en", &en);
	if (!ret && en != 0) {
		ret = nvmem_cell_read_u8(battmgr->dev->parent, "charge_limit_end", &end_soc);
		if (ret < 0)
			return ret;

		ret = nvmem_cell_read_u8(battmgr->dev->parent, "charge_limit_delta", &delta_soc);
		if (ret < 0)
			return ret;

		if (delta_soc >= end_soc)
			return -EINVAL;

		start_soc = end_soc - delta_soc;
		end_soc = clamp(end_soc, CHARGE_CTRL_END_THR_MIN, CHARGE_CTRL_END_THR_MAX);
		start_soc = clamp(start_soc, CHARGE_CTRL_START_THR_MIN, CHARGE_CTRL_START_THR_MAX);

		battmgr->info.charge_ctrl_start = start_soc;
		battmgr->info.charge_ctrl_end = end_soc;
	}

	return 0;
}

static int qcom_battmgr_bat_is_writeable(struct power_supply *psy,
					 enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		return 1;
	default:
		return 0;
	}

	return 0;
}

static int qcom_battmgr_bat_set_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 const union power_supply_propval *pval)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);

	if (!battmgr->service_up)
		return -EAGAIN;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT:
		return qcom_battmgr_set_charge_control_limit(battmgr, pval->intval);
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		return qcom_battmgr_set_charge_start_threshold(battmgr, pval->intval);
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		return qcom_battmgr_set_charge_end_threshold(battmgr, pval->intval);
	default:
		return -EINVAL;
	}

	return 0;
}

static const enum power_supply_property sc8280xp_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_EMPTY,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
	POWER_SUPPLY_PROP_ENERGY_FULL,
	POWER_SUPPLY_PROP_ENERGY_EMPTY,
	POWER_SUPPLY_PROP_ENERGY_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_MANUFACTURE_YEAR,
	POWER_SUPPLY_PROP_MANUFACTURE_MONTH,
	POWER_SUPPLY_PROP_MANUFACTURE_DAY,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_SERIAL_NUMBER,
};

static const struct power_supply_desc sc8280xp_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sc8280xp_bat_props,
	.num_properties = ARRAY_SIZE(sc8280xp_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
};

static const enum power_supply_property x1e80100_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_EMPTY,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
	POWER_SUPPLY_PROP_ENERGY_FULL,
	POWER_SUPPLY_PROP_ENERGY_EMPTY,
	POWER_SUPPLY_PROP_ENERGY_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_MANUFACTURE_YEAR,
	POWER_SUPPLY_PROP_MANUFACTURE_MONTH,
	POWER_SUPPLY_PROP_MANUFACTURE_DAY,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_SERIAL_NUMBER,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc x1e80100_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = x1e80100_bat_props,
	.num_properties = ARRAY_SIZE(x1e80100_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
	.set_property = qcom_battmgr_bat_set_property,
	.property_is_writeable = qcom_battmgr_bat_is_writeable,
};

static const enum power_supply_property sm8350_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_POWER_NOW,
};

static const struct power_supply_desc sm8350_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sm8350_bat_props,
	.num_properties = ARRAY_SIZE(sm8350_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
};

static const enum power_supply_property sm8550_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_TIME_TO_FULL_AVG,
	POWER_SUPPLY_PROP_TIME_TO_EMPTY_AVG,
	POWER_SUPPLY_PROP_INTERNAL_RESISTANCE,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_POWER_NOW,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc sm8550_bat_psy_desc = {
	.name = "qcom-battmgr-bat",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sm8550_bat_props,
	.num_properties = ARRAY_SIZE(sm8550_bat_props),
	.get_property = qcom_battmgr_bat_get_property,
	.set_property = qcom_battmgr_bat_set_property,
	.property_is_writeable = qcom_battmgr_bat_is_writeable,
};

static int qcom_battmgr_ac_get_property(struct power_supply *psy,
					enum power_supply_property psp,
					union power_supply_propval *val)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	int ret;

	if (!battmgr->service_up)
		return -EAGAIN;

	ret = qcom_battmgr_bat_sc8280xp_update(battmgr, psp);
	if (ret)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = battmgr->ac.online;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const enum power_supply_property sc8280xp_ac_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc sc8280xp_ac_psy_desc = {
	.name = "qcom-battmgr-ac",
	.type = POWER_SUPPLY_TYPE_MAINS,
	.properties = sc8280xp_ac_props,
	.num_properties = ARRAY_SIZE(sc8280xp_ac_props),
	.get_property = qcom_battmgr_ac_get_property,
};

static const u8 sm8350_usb_prop_map[] = {
	[POWER_SUPPLY_PROP_ONLINE] = USB_ONLINE,
	[POWER_SUPPLY_PROP_VOLTAGE_NOW] = USB_VOLT_NOW,
	[POWER_SUPPLY_PROP_VOLTAGE_MAX] = USB_VOLT_MAX,
	[POWER_SUPPLY_PROP_CURRENT_NOW] = USB_CURR_NOW,
	[POWER_SUPPLY_PROP_CURRENT_MAX] = USB_CURR_MAX,
	[POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT] = USB_INPUT_CURR_LIMIT,
	[POWER_SUPPLY_PROP_USB_TYPE] = USB_ADAP_TYPE,
};

static int qcom_battmgr_usb_sm8350_update(struct qcom_battmgr *battmgr,
					  enum power_supply_property psp)
{
	unsigned int prop;
	int ret;

	if (psp >= ARRAY_SIZE(sm8350_usb_prop_map))
		return -EINVAL;

	prop = sm8350_usb_prop_map[psp];

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET, prop, 0);
	mutex_unlock(&battmgr->lock);

	atomic64_inc(&battmgr->usb_get_total);
	if (ret) {
		atomic64_inc(&battmgr->usb_get_fail);
		if (ret == -ETIMEDOUT)
			atomic64_inc(&battmgr->usb_get_timeout);
		atomic_set(&battmgr->last_usb_prop, prop);
		atomic_set(&battmgr->last_usb_err, ret);
	} else {
		atomic_set(&battmgr->last_usb_err, 0);
	}

	return ret;
}

static int qcom_battmgr_usb_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	int ret;

	if (!battmgr->service_up)
		return -EAGAIN;

	if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
	    battmgr->variant == QCOM_BATTMGR_X1E80100)
		ret = qcom_battmgr_bat_sc8280xp_update(battmgr, psp);
	else
		ret = qcom_battmgr_usb_sm8350_update(battmgr, psp);
	if (ret)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = battmgr->usb.online;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = battmgr->usb.voltage_now;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = battmgr->usb.voltage_max;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = battmgr->usb.current_now;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = battmgr->usb.current_max;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = battmgr->usb.current_limit;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = battmgr->usb.usb_type;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int qcom_battmgr_usb_set_input_current_limit(struct qcom_battmgr *battmgr,
						    int limit)
{
	unsigned int adapter_type;
	int ret;

	/*
	 * Match the shipped vendor charger module: ICL may only be adjusted
	 * for SDP and PD adapters; the firmware owns DCP/CDP/HVDCP negotiation.
	 * USB-C PD tops out at 5 A, so reject anything larger as a safety net.
	 */
	if (limit < 0 || limit > USB_INPUT_CURR_LIMIT_MAX)
		return -EINVAL;

	mutex_lock(&battmgr->lock);

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_GET,
					    USB_ADAP_TYPE, 0);
	if (ret)
		goto out_unlock;

	adapter_type = battmgr->usb.usb_type;
	if (adapter_type != POWER_SUPPLY_USB_TYPE_SDP &&
	    adapter_type != POWER_SUPPLY_USB_TYPE_PD) {
		ret = -EINVAL;
		goto out_unlock;
	}

	ret = qcom_battmgr_request_property(battmgr, BATTMGR_USB_PROPERTY_SET,
					    USB_INPUT_CURR_LIMIT, limit);
	if (!ret) {
		battmgr->usb.current_limit = limit;
		battmgr->usb_icl_ua = limit;
		battmgr->usb_icl_set = true;
	}

out_unlock:
	mutex_unlock(&battmgr->lock);
	return ret;
}

static int qcom_battmgr_usb_set_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 const union power_supply_propval *pval)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);

	if (!battmgr->service_up)
		return -EAGAIN;

	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return qcom_battmgr_usb_set_input_current_limit(battmgr,
								pval->intval);
	default:
		return -EINVAL;
	}
}

static int qcom_battmgr_usb_is_writeable(struct power_supply *psy,
					 enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT;
}

static const enum power_supply_property sc8280xp_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc sc8280xp_usb_psy_desc = {
	.name = "qcom-battmgr-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sc8280xp_usb_props,
	.num_properties = ARRAY_SIZE(sc8280xp_usb_props),
	.get_property = qcom_battmgr_usb_get_property,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_ACA)     |
		     BIT(POWER_SUPPLY_USB_TYPE_C)       |
		     BIT(POWER_SUPPLY_USB_TYPE_PD)      |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_DRP)  |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS)  |
		     BIT(POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID),
};

static const enum power_supply_property sm8350_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static const struct power_supply_desc sm8350_usb_psy_desc = {
	.name = "qcom-battmgr-usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sm8350_usb_props,
	.num_properties = ARRAY_SIZE(sm8350_usb_props),
	.get_property = qcom_battmgr_usb_get_property,
	.set_property = qcom_battmgr_usb_set_property,
	.property_is_writeable = qcom_battmgr_usb_is_writeable,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP)     |
		     BIT(POWER_SUPPLY_USB_TYPE_ACA)     |
		     BIT(POWER_SUPPLY_USB_TYPE_C)       |
		     BIT(POWER_SUPPLY_USB_TYPE_PD)      |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_DRP)  |
		     BIT(POWER_SUPPLY_USB_TYPE_PD_PPS)  |
		     BIT(POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID),
};

static const u8 sm8350_wls_prop_map[] = {
	[POWER_SUPPLY_PROP_ONLINE] = WLS_ONLINE,
	[POWER_SUPPLY_PROP_VOLTAGE_NOW] = WLS_VOLT_NOW,
	[POWER_SUPPLY_PROP_VOLTAGE_MAX] = WLS_VOLT_MAX,
	[POWER_SUPPLY_PROP_CURRENT_NOW] = WLS_CURR_NOW,
	[POWER_SUPPLY_PROP_CURRENT_MAX] = WLS_CURR_MAX,
};

static int qcom_battmgr_wls_sm8350_update(struct qcom_battmgr *battmgr,
					  enum power_supply_property psp)
{
	unsigned int prop;
	int ret;

	if (psp >= ARRAY_SIZE(sm8350_wls_prop_map))
		return -EINVAL;

	prop = sm8350_wls_prop_map[psp];

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_WLS_PROPERTY_GET, prop, 0);
	mutex_unlock(&battmgr->lock);

	atomic64_inc(&battmgr->wls_get_total);
	if (ret) {
		atomic64_inc(&battmgr->wls_get_fail);
		if (ret == -ETIMEDOUT)
			atomic64_inc(&battmgr->wls_get_timeout);
		atomic_set(&battmgr->last_wls_prop, prop);
		atomic_set(&battmgr->last_wls_err, ret);
	} else {
		atomic_set(&battmgr->last_wls_err, 0);
	}

	return ret;
}

static int qcom_battmgr_wls_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	int ret;

	if (!battmgr->service_up)
		return -EAGAIN;

	if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
	    battmgr->variant == QCOM_BATTMGR_X1E80100)
		ret = qcom_battmgr_bat_sc8280xp_update(battmgr, psp);
	else
		ret = qcom_battmgr_wls_sm8350_update(battmgr, psp);
	if (ret < 0)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = battmgr->wireless.online;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = battmgr->wireless.voltage_now;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = battmgr->wireless.voltage_max;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = battmgr->wireless.current_now;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = battmgr->wireless.current_max;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const enum power_supply_property sc8280xp_wls_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc sc8280xp_wls_psy_desc = {
	.name = "qcom-battmgr-wls",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = sc8280xp_wls_props,
	.num_properties = ARRAY_SIZE(sc8280xp_wls_props),
	.get_property = qcom_battmgr_wls_get_property,
};

static const enum power_supply_property sm8350_wls_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static const struct power_supply_desc sm8350_wls_psy_desc = {
	.name = "qcom-battmgr-wls",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = sm8350_wls_props,
	.num_properties = ARRAY_SIZE(sm8350_wls_props),
	.get_property = qcom_battmgr_wls_get_property,
};

static void qcom_battmgr_notification(struct qcom_battmgr *battmgr,
				      const struct qcom_battmgr_message *msg,
				      int len)
{
	size_t payload_len = len - sizeof(struct pmic_glink_hdr);
	unsigned int notification;

	if (payload_len != sizeof(msg->notification)) {
		dev_warn(battmgr->dev, "ignoring notification with invalid length\n");
		return;
	}

	notification = le32_to_cpu(msg->notification);
	notification &= 0xff;
	atomic64_inc(&battmgr->notify_total);
	atomic_set(&battmgr->last_notify_id, notification);
	atomic64_set(&battmgr->last_notify_ns, ktime_get_boottime_ns());
	switch (notification) {
	case NOTIF_BAT_INFO:
		battmgr->info.valid = false;
		fallthrough;
	case NOTIF_BAT_STATUS:
	case NOTIF_BAT_PROPERTY:
	case NOTIF_BAT_CHARGING_STATE:
		atomic64_inc(&battmgr->notify_bat);
		atomic64_inc(&battmgr->changed_bat);
		power_supply_changed(battmgr->bat_psy);
		break;
	case NOTIF_USB_PROPERTY:
		atomic64_inc(&battmgr->notify_usb);
		atomic64_inc(&battmgr->changed_usb);
		power_supply_changed(battmgr->usb_psy);
		break;
	case NOTIF_WLS_PROPERTY:
		atomic64_inc(&battmgr->notify_wls);
		atomic64_inc(&battmgr->changed_wls);
		power_supply_changed(battmgr->wls_psy);
		break;
	default:
		atomic64_inc(&battmgr->notify_unknown);
		dev_err(battmgr->dev, "unknown notification: %#x\n", notification);
		break;
	}
}

static void qcom_battmgr_sc8280xp_strcpy(char *dest, const char *src)
{
	size_t len = src[0];

	/* Some firmware versions return Pascal-style strings */
	if (len < BATTMGR_STRING_LEN && len == strnlen(src + 1, BATTMGR_STRING_LEN - 1)) {
		memcpy(dest, src + 1, len);
		dest[len] = '\0';
	} else {
		strscpy(dest, src, BATTMGR_STRING_LEN);
	}
}

static unsigned int qcom_battmgr_sc8280xp_parse_technology(const char *chemistry)
{
	if ((!strncmp(chemistry, "LIO", 3)) ||
	    (!strncmp(chemistry, "OOI", 3)))
		return POWER_SUPPLY_TECHNOLOGY_LION;
	if (!strncmp(chemistry, "LIP", 3) ||
	    !strncmp(chemistry, "LiP", 3))
		return POWER_SUPPLY_TECHNOLOGY_LIPO;

	pr_err("Unknown battery technology '%s'\n", chemistry);
	return POWER_SUPPLY_TECHNOLOGY_UNKNOWN;
}

static int qcom_battmgr_sc8280xp_convert_temp(unsigned int temperature)
{
	return DIV_ROUND_CLOSEST((s32)temperature, 10);
}

/*
 * The charger supplies' online state comes from the battery status response,
 * and the firmware sends no notification of its own when it changes, so
 * announce the change here. A supply that is not registered yet announces its
 * state when it is.
 */
static void qcom_battmgr_sc8280xp_set_online(struct power_supply *psy,
					     bool *online, bool value)
{
	if (*online == value)
		return;

	*online = value;
	if (psy)
		power_supply_changed(psy);
}

static void qcom_battmgr_sc8280xp_callback(struct qcom_battmgr *battmgr,
					   const struct qcom_battmgr_message *resp,
					   size_t len)
{
	unsigned int opcode = le32_to_cpu(resp->hdr.opcode);
	unsigned int power_state;
	unsigned int source;
	unsigned int state;
	size_t payload_len = len - sizeof(struct pmic_glink_hdr);

	if (payload_len < sizeof(__le32)) {
		dev_warn(battmgr->dev, "invalid payload length for %#x: %zd\n",
			 opcode, len);
		battmgr->error = -ENODATA;
		goto out_complete;
	}

	switch (opcode) {
	case BATTMGR_REQUEST_NOTIFICATION:
		battmgr->error = 0;
		break;
	case BATTMGR_BAT_INFO:
		/* some firmware versions report an extra __le32 at the end of the payload */
		if (payload_len != sizeof(resp->info) &&
		    payload_len != (sizeof(resp->info) + sizeof(__le32))) {
			dev_warn(battmgr->dev,
				 "invalid payload length for battery information request: %zd\n",
				 payload_len);
			battmgr->error = -ENODATA;
			goto out_complete;
		}

		battmgr->unit = le32_to_cpu(resp->info.power_unit);

		battmgr->info.present = true;
		battmgr->info.design_capacity = le32_to_cpu(resp->info.design_capacity) * 1000;
		battmgr->info.last_full_capacity = le32_to_cpu(resp->info.last_full_capacity) * 1000;
		battmgr->info.voltage_max_design = le32_to_cpu(resp->info.design_voltage) * 1000;
		battmgr->info.capacity_low = le32_to_cpu(resp->info.capacity_low) * 1000;
		battmgr->info.cycle_count = le32_to_cpu(resp->info.cycle_count);
		qcom_battmgr_sc8280xp_strcpy(battmgr->info.model_number, resp->info.model_number);
		qcom_battmgr_sc8280xp_strcpy(battmgr->info.serial_number, resp->info.serial_number);
		battmgr->info.technology = qcom_battmgr_sc8280xp_parse_technology(resp->info.battery_chemistry);
		qcom_battmgr_sc8280xp_strcpy(battmgr->info.oem_info, resp->info.oem_info);
		battmgr->info.day = resp->info.day;
		battmgr->info.month = resp->info.month;
		battmgr->info.year = le16_to_cpu(resp->info.year);
		break;
	case BATTMGR_BAT_STATUS:
		if (payload_len != sizeof(resp->status)) {
			dev_warn(battmgr->dev,
				 "invalid payload length for battery status request: %zd\n",
				 payload_len);
			battmgr->error = -ENODATA;
			goto out_complete;
		}

		battmgr->status.capacity = le32_to_cpu(resp->status.capacity) * 1000;
		battmgr->status.power_now = le32_to_cpu(resp->status.rate) * 1000;
		battmgr->status.voltage_now = le32_to_cpu(resp->status.battery_voltage) * 1000;
		battmgr->status.temperature = qcom_battmgr_sc8280xp_convert_temp(le32_to_cpu(resp->status.temperature));

		state = le32_to_cpu(resp->status.battery_state);
		power_state = le32_to_cpu(resp->status.power_state);
		if (state & BIT(0))
			battmgr->status.status = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (state & BIT(1))
			battmgr->status.status = POWER_SUPPLY_STATUS_CHARGING;
		else if ((power_state & BIT(0)) &&
			 battmgr->info.last_full_capacity &&
			 battmgr->status.capacity >= battmgr->info.last_full_capacity)
			battmgr->status.status = POWER_SUPPLY_STATUS_FULL;
		else
			battmgr->status.status = POWER_SUPPLY_STATUS_NOT_CHARGING;

		source = le32_to_cpu(resp->status.charging_source);
		qcom_battmgr_sc8280xp_set_online(battmgr->ac_psy, &battmgr->ac.online,
						 source == BATTMGR_CHARGING_SOURCE_AC);
		qcom_battmgr_sc8280xp_set_online(battmgr->usb_psy, &battmgr->usb.online,
						 source == BATTMGR_CHARGING_SOURCE_USB);
		qcom_battmgr_sc8280xp_set_online(battmgr->wls_psy, &battmgr->wireless.online,
						 source == BATTMGR_CHARGING_SOURCE_WIRELESS);
		if (battmgr->info.last_full_capacity != 0) {
			/*
			 * 100 * battmgr->status.capacity can overflow a 32bit
			 * unsigned integer. FW readings are in m{W/A}h, which
			 * are multiplied by 1000 converting them to u{W/A}h,
			 * the format the power_supply API expects.
			 * To avoid overflow use the original value for dividend
			 * and convert the divider back to m{W/A}h, which can be
			 * done without any loss of precision.
			 */
			battmgr->status.percent =
				(100 * le32_to_cpu(resp->status.capacity)) /
				(battmgr->info.last_full_capacity / 1000);
		} else {
			/*
			 * Let the sysfs handler know no data is available at
			 * this time.
			 */
			battmgr->status.percent = (unsigned int)-1;
		}
		break;
	case BATTMGR_BAT_DISCHARGE_TIME:
		battmgr->status.discharge_time = le32_to_cpu(resp->time);
		break;
	case BATTMGR_BAT_CHARGE_TIME:
		battmgr->status.charge_time = le32_to_cpu(resp->time);
		break;
	case BATTMGR_CHG_CTRL_LIMIT_EN:
		battmgr->error = 0;
		break;
	default:
		dev_warn(battmgr->dev, "unknown message %#x\n", opcode);
		break;
	}

out_complete:
	complete(&battmgr->ack);
}

static void qcom_battmgr_sm8350_callback(struct qcom_battmgr *battmgr,
					 const struct qcom_battmgr_message *resp,
					 size_t len)
{
	unsigned int property;
	unsigned int opcode = le32_to_cpu(resp->hdr.opcode);
	size_t payload_len = len - sizeof(struct pmic_glink_hdr);

	if (payload_len < sizeof(__le32)) {
		dev_warn(battmgr->dev, "invalid payload length for %#x: %zd\n",
			 opcode, len);
		battmgr->error = -ENODATA;
		goto out_complete;
	}

	switch (opcode) {
	case BATTMGR_BAT_PROPERTY_GET:
		property = le32_to_cpu(resp->intval.property);
		if (property == BATT_MODEL_NAME) {
			if (payload_len != sizeof(resp->strval)) {
				dev_warn(battmgr->dev,
					 "invalid payload length for BATT_MODEL_NAME request: %zd\n",
					 payload_len);
				battmgr->error = -ENODATA;
				goto out_complete;
			}
		} else {
			if (payload_len != sizeof(resp->intval)) {
				dev_warn(battmgr->dev,
					 "invalid payload length for %#x request: %zd\n",
					 property, payload_len);
				battmgr->error = -ENODATA;
				goto out_complete;
			}

			battmgr->error = le32_to_cpu(resp->intval.result);
			if (battmgr->error)
				goto out_complete;
		}

		switch (property) {
		case BATT_STATUS:
			battmgr->status.status = le32_to_cpu(resp->intval.value);
			break;
		case BATT_HEALTH:
			battmgr->status.health = le32_to_cpu(resp->intval.value);
			break;
		case BATT_PRESENT:
			battmgr->info.present = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_TYPE:
			battmgr->info.charge_type = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CAPACITY:
			battmgr->status.percent = le32_to_cpu(resp->intval.value) / 100;
			break;
		case BATT_SOH:
			battmgr->status.soh_percent = le32_to_cpu(resp->intval.value);
			break;
		case BATT_VOLT_OCV:
			battmgr->status.voltage_ocv = le32_to_cpu(resp->intval.value);
			break;
		case BATT_VOLT_NOW:
			battmgr->status.voltage_now = le32_to_cpu(resp->intval.value);
			break;
		case BATT_VOLT_MAX:
			battmgr->info.voltage_max = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CURR_NOW:
			battmgr->status.current_now = le32_to_cpu(resp->intval.value);
			break;
		case BATT_TEMP:
			battmgr->status.temperature =
				DIV_ROUND_CLOSEST((s32)le32_to_cpu(resp->intval.value),
						  10);
			break;
		case BATT_TECHNOLOGY:
			battmgr->info.technology = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_COUNTER:
			battmgr->info.charge_count = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CYCLE_COUNT:
			battmgr->info.cycle_count = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_FULL_DESIGN:
			battmgr->info.design_capacity = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_FULL:
			battmgr->info.last_full_capacity = le32_to_cpu(resp->intval.value);
			break;
		case BATT_MODEL_NAME:
			strscpy(battmgr->info.model_number, resp->strval.model, BATTMGR_STRING_LEN);
			break;
		case BATT_TTF_AVG:
			battmgr->status.charge_time = le32_to_cpu(resp->intval.value);
			break;
		case BATT_TTE_AVG:
			battmgr->status.discharge_time = le32_to_cpu(resp->intval.value);
			break;
		case BATT_RESISTANCE:
			battmgr->status.resistance = le32_to_cpu(resp->intval.value);
			break;
		case BATT_POWER_NOW:
			battmgr->status.power_now = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_CTRL_LIM:
			battmgr->info.charge_ctrl_limit = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_CTRL_LIM_MAX:
			battmgr->info.charge_ctrl_limit_max =
				le32_to_cpu(resp->intval.value);
			battmgr->info.charge_ctrl_limit_max_valid =
				battmgr->info.charge_ctrl_limit_max != 0;
			break;
		case BATT_CHG_CTRL_EN:
			battmgr->charge_ctrl_en = le32_to_cpu(resp->intval.value) != 0;
			battmgr->charge_ctrl_en_valid = true;
			break;
		case BATT_CHG_CTRL_START_THR:
			battmgr->info.charge_ctrl_start = le32_to_cpu(resp->intval.value);
			break;
		case BATT_CHG_CTRL_END_THR:
			battmgr->info.charge_ctrl_end = le32_to_cpu(resp->intval.value);
			break;
		default:
			dev_warn(battmgr->dev, "unknown property %#x\n", property);
			break;
		}
		break;
	case BATTMGR_USB_PROPERTY_GET:
		property = le32_to_cpu(resp->intval.property);
		if (payload_len != sizeof(resp->intval)) {
			dev_warn(battmgr->dev,
				 "invalid payload length for %#x request: %zd\n",
				 property, payload_len);
			battmgr->error = -ENODATA;
			goto out_complete;
		}

		battmgr->error = le32_to_cpu(resp->intval.result);
		if (battmgr->error)
			goto out_complete;

		switch (property) {
		case USB_ONLINE:
			battmgr->usb.online = le32_to_cpu(resp->intval.value);
			break;
		case USB_VOLT_NOW:
			battmgr->usb.voltage_now = le32_to_cpu(resp->intval.value);
			break;
		case USB_VOLT_MAX:
			battmgr->usb.voltage_max = le32_to_cpu(resp->intval.value);
			break;
		case USB_CURR_NOW:
			battmgr->usb.current_now = le32_to_cpu(resp->intval.value);
			break;
		case USB_CURR_MAX:
			battmgr->usb.current_max = le32_to_cpu(resp->intval.value);
			break;
		case USB_INPUT_CURR_LIMIT:
			battmgr->usb.current_limit = le32_to_cpu(resp->intval.value);
			break;
		case USB_ADAP_TYPE:
			battmgr->usb.usb_type = le32_to_cpu(resp->intval.value);
			break;
		default:
			dev_warn(battmgr->dev, "unknown property %#x\n", property);
			break;
		}
		break;
	case BATTMGR_WLS_PROPERTY_GET:
		property = le32_to_cpu(resp->intval.property);
		if (payload_len != sizeof(resp->intval)) {
			dev_warn(battmgr->dev,
				 "invalid payload length for %#x request: %zd\n",
				 property, payload_len);
			battmgr->error = -ENODATA;
			goto out_complete;
		}

		battmgr->error = le32_to_cpu(resp->intval.result);
		if (battmgr->error)
			goto out_complete;

		switch (property) {
		case WLS_ONLINE:
			battmgr->wireless.online = le32_to_cpu(resp->intval.value);
			break;
		case WLS_VOLT_NOW:
			battmgr->wireless.voltage_now = le32_to_cpu(resp->intval.value);
			break;
		case WLS_VOLT_MAX:
			battmgr->wireless.voltage_max = le32_to_cpu(resp->intval.value);
			break;
		case WLS_CURR_NOW:
			battmgr->wireless.current_now = le32_to_cpu(resp->intval.value);
			break;
		case WLS_CURR_MAX:
			battmgr->wireless.current_max = le32_to_cpu(resp->intval.value);
			break;
		default:
			dev_warn(battmgr->dev, "unknown property %#x\n", property);
			break;
		}
		break;
	case BATTMGR_BAT_PROPERTY_SET:
	case BATTMGR_USB_PROPERTY_SET:
	case BATTMGR_WLS_PROPERTY_SET:
		if (payload_len != sizeof(resp->intval)) {
			dev_warn(battmgr->dev,
				 "invalid payload length for %#x request: %zd\n",
				 opcode, payload_len);
			battmgr->error = -ENODATA;
			goto out_complete;
		}

		property = le32_to_cpu(resp->intval.property);
		battmgr->error = le32_to_cpu(resp->intval.result);
		if (battmgr->error)
			dev_warn(battmgr->dev,
				 "failed to set property %#x for opcode %#x: %d\n",
				 property, opcode, battmgr->error);
		break;
	case BATTMGR_REQUEST_NOTIFICATION:
	case BATTMGR_CHG_CTRL_LIMIT_EN:
		battmgr->error = 0;
		break;
	default:
		dev_warn(battmgr->dev, "unknown message %#x\n", opcode);
		break;
	}

out_complete:
	complete(&battmgr->ack);
}

static int qcom_battmgr_get_max_state(struct thermal_cooling_device *cdev,
				      unsigned long *state)
{
	struct qcom_battmgr *battmgr = cdev->devdata;

	*state = battmgr->num_thermal_levels;
	return 0;
}

static int qcom_battmgr_get_cur_state(struct thermal_cooling_device *cdev,
				      unsigned long *state)
{
	struct qcom_battmgr *battmgr = cdev->devdata;

	mutex_lock(&battmgr->thermal_lock);
	*state = battmgr->curr_thermal_level;
	mutex_unlock(&battmgr->thermal_lock);
	return 0;
}

static u32 qcom_battmgr_effective_fcc(struct qcom_battmgr *battmgr,
				      u32 thermal_fcc)
{
	if (battmgr->restrict_chg_en &&
	    battmgr->restrict_fcc_ua < thermal_fcc)
		return battmgr->restrict_fcc_ua;

	return thermal_fcc;
}

int qcom_battmgr_apply_thermal_level(struct qcom_battmgr *battmgr, int state)
{
	u32 thermal_fcc, fcc_ua;
	int ret;

	if (state < 0 || state > battmgr->num_thermal_levels)
		return -EINVAL;

	if (battmgr->thermal_fcc_step)
		thermal_fcc = battmgr->info.charge_ctrl_limit_max -
			      battmgr->thermal_fcc_step * state;
	else
		thermal_fcc = battmgr->thermal_levels[state];

	fcc_ua = qcom_battmgr_effective_fcc(battmgr, thermal_fcc);
	ret = qcom_battmgr_set_charge_control_limit(battmgr, fcc_ua);
	if (!ret) {
		battmgr->thermal_fcc_ua = thermal_fcc;
		battmgr->curr_thermal_level = state;
	} else {
		dev_warn(battmgr->dev, "failed to apply thermal FCC %u: %d\n",
			 fcc_ua, ret);
	}

	return ret;
}

static int qcom_battmgr_set_cur_state(struct thermal_cooling_device *cdev,
				      unsigned long state)
{
	struct qcom_battmgr *battmgr = cdev->devdata;
	int target, ret;

	if (state > battmgr->num_thermal_levels)
		return -EINVAL;

	mutex_lock(&battmgr->thermal_lock);
	battmgr->thermal_core_level = state;
	target = max_t(int, battmgr->thermal_core_level,
		       battmgr->thermal_guard_state);
	ret = qcom_battmgr_apply_thermal_level(battmgr, target);
	mutex_unlock(&battmgr->thermal_lock);

	return ret;
}

static const struct thermal_cooling_device_ops qcom_battmgr_battery_tcd_ops = {
	.get_max_state = qcom_battmgr_get_max_state,
	.get_cur_state = qcom_battmgr_get_cur_state,
	.set_cur_state = qcom_battmgr_set_cur_state,
};

static int qcom_battmgr_setup_cooling_locked(struct qcom_battmgr *battmgr)
{
	struct device_node *parent, *np;
	struct thermal_cooling_device *cdev;
	u32 max_fcc, step, prev, val;
	int count, len, i, ret;

	if (battmgr->cooling_setup_done)
		return 0;

	parent = battmgr->dev->parent->of_node;
	if (!parent) {
		battmgr->cooling_setup_done = true;
		return 0;
	}

	np = of_get_child_by_name(parent, "battery-charger");
	if (!np)
		np = of_node_get(parent);

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_get_charge_limit_max(battmgr);
	max_fcc = battmgr->info.charge_ctrl_limit_max;
	mutex_unlock(&battmgr->lock);
	if (ret)
		goto out;

	count = of_property_count_elems_of_size(np, "qcom,thermal-mitigation",
						sizeof(u32));
	if (count > 0) {
		prev = max_fcc;
		for (i = 0; i < count; i++) {
			ret = of_property_read_u32_index(np, "qcom,thermal-mitigation",
							 i, &val);
			if (ret)
				goto out;
			if (val > prev) {
				dev_err(battmgr->dev,
					"thermal mitigation table not descending\n");
				ret = -EINVAL;
				goto out;
			}
			prev = val;
		}
		battmgr->thermal_levels = devm_kcalloc(battmgr->dev, count + 1,
						       sizeof(*battmgr->thermal_levels),
						       GFP_KERNEL);
		if (!battmgr->thermal_levels) {
			ret = -ENOMEM;
			goto out;
		}
		battmgr->thermal_levels[0] = max_fcc;
		ret = of_property_read_u32_array(np, "qcom,thermal-mitigation",
						 &battmgr->thermal_levels[1], count);
		if (ret)
			goto out;
		battmgr->num_thermal_levels = count;
		battmgr->thermal_fcc_step = 0;
	} else {
		ret = of_property_read_u32(np, "qcom,thermal-mitigation-step", &step);
		if (ret == -EINVAL) {
			ret = 0;
			battmgr->cooling_setup_done = true;
			goto out;
		}
		if (ret)
			goto out;
		if (step < 500000 || step >= max_fcc) {
			dev_err(battmgr->dev, "invalid thermal mitigation step %u\n", step);
			ret = -EINVAL;
			goto out;
		}
		len = max_fcc / step;
		if (max_fcc - step * len < 500000)
			len--;
		if (len <= 0) {
			ret = -EINVAL;
			goto out;
		}
		battmgr->num_thermal_levels = len;
		battmgr->thermal_fcc_step = step;
	}

	battmgr->thermal_fcc_ua = max_fcc;
	battmgr->curr_thermal_level = 0;

	cdev = devm_thermal_of_child_cooling_device_register(battmgr->dev, np,
							     "qcom-battmgr-bat", battmgr,
							     &qcom_battmgr_battery_tcd_ops);
	if (IS_ERR(cdev)) {
		ret = PTR_ERR(cdev);
		dev_warn(battmgr->dev, "failed to register thermal cooling device: %d\n", ret);
		goto out;
	}
	battmgr->cooling_dev = cdev;
	battmgr->cooling_setup_done = true;

out:
	of_node_put(np);
	return ret;
}

int qcom_battmgr_setup_cooling(struct qcom_battmgr *battmgr)
{
	int ret;

	mutex_lock(&battmgr->cooling_setup_lock);
	ret = qcom_battmgr_setup_cooling_locked(battmgr);
	mutex_unlock(&battmgr->cooling_setup_lock);
	return ret;
}

static struct class *qcom_battery_class;
static struct qcom_battmgr *qcom_battery_battmgr;

static ssize_t restrict_cur_show(const struct class *class,
				 const struct class_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = qcom_battery_battmgr;

	return sysfs_emit(buf, "%u\n", battmgr ? battmgr->restrict_fcc_ua : 0);
}

static ssize_t restrict_cur_store(const struct class *class,
				  const struct class_attribute *attr,
				  const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = qcom_battery_battmgr;
	u32 fcc_ua, prev;
	int ret;

	if (!battmgr)
		return -ENODEV;
	if (kstrtou32(buf, 0, &fcc_ua))
		return -EINVAL;
	if (battmgr->thermal_fcc_ua && fcc_ua > battmgr->thermal_fcc_ua)
		return -EINVAL;

	mutex_lock(&battmgr->thermal_lock);
	prev = battmgr->restrict_fcc_ua;
	battmgr->restrict_fcc_ua = fcc_ua;
	if (battmgr->restrict_chg_en) {
		u32 thermal_fcc = battmgr->thermal_fcc_ua;

		if (thermal_fcc && thermal_fcc < fcc_ua)
			fcc_ua = thermal_fcc;
		ret = qcom_battmgr_set_charge_control_limit(battmgr, fcc_ua);
		if (ret) {
			battmgr->restrict_fcc_ua = prev;
			mutex_unlock(&battmgr->thermal_lock);
			return ret;
		}
	}
	mutex_unlock(&battmgr->thermal_lock);
	return count;
}
static CLASS_ATTR_RW(restrict_cur);

static ssize_t restrict_chg_show(const struct class *class,
				 const struct class_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = qcom_battery_battmgr;

	return sysfs_emit(buf, "%d\n", battmgr ? battmgr->restrict_chg_en : 0);
}

static ssize_t restrict_chg_store(const struct class *class,
				  const struct class_attribute *attr,
				  const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = qcom_battery_battmgr;
	u32 fcc_ua;
	bool val;
	int ret;

	if (!battmgr)
		return -ENODEV;
	if (kstrtobool(buf, &val))
		return -EINVAL;

	mutex_lock(&battmgr->thermal_lock);
	if (val) {
		fcc_ua = battmgr->restrict_fcc_ua;
		if (battmgr->thermal_fcc_ua &&
		    battmgr->thermal_fcc_ua < fcc_ua)
			fcc_ua = battmgr->thermal_fcc_ua;
	} else {
		fcc_ua = battmgr->thermal_fcc_ua;
		if (!fcc_ua) {
			mutex_lock(&battmgr->lock);
			ret = qcom_battmgr_get_charge_limit_max(battmgr);
			fcc_ua = battmgr->info.charge_ctrl_limit_max;
			mutex_unlock(&battmgr->lock);
			if (ret) {
				mutex_unlock(&battmgr->thermal_lock);
				return ret;
			}
		}
	}
	ret = qcom_battmgr_set_charge_control_limit(battmgr, fcc_ua);
	if (ret) {
		mutex_unlock(&battmgr->thermal_lock);
		return ret;
	}
	battmgr->restrict_chg_en = val;
	mutex_unlock(&battmgr->thermal_lock);
	return count;
}
static CLASS_ATTR_RW(restrict_chg);

static ssize_t charge_control_en_show(const struct class *class,
				      const struct class_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = qcom_battery_battmgr;
	int ret;

	if (!battmgr)
		return -ENODEV;
	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_get_charge_ctrl_en(battmgr);
	mutex_unlock(&battmgr->lock);
	if (ret)
		return ret;
	return sysfs_emit(buf, "%d\n", battmgr->charge_ctrl_en);
}

static ssize_t charge_control_en_store(const struct class *class,
				       const struct class_attribute *attr,
				       const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = qcom_battery_battmgr;
	bool val;
	int ret;

	if (!battmgr)
		return -ENODEV;
	if (kstrtobool(buf, &val))
		return -EINVAL;
	ret = qcom_battmgr_set_charge_ctrl_en(battmgr, val);
	if (ret)
		return ret;
	return count;
}
static CLASS_ATTR_RW(charge_control_en);

static ssize_t moisture_detection_status_show(const struct class *class,
					      const struct class_attribute *attr,
					      char *buf)
{
	return sysfs_emit(buf, "0\n");
}
static CLASS_ATTR_RO(moisture_detection_status);

static ssize_t moisture_detection_en_show(const struct class *class,
					  const struct class_attribute *attr,
					  char *buf)
{
	return sysfs_emit(buf, "0\n");
}

static ssize_t moisture_detection_en_store(const struct class *class,
					   const struct class_attribute *attr,
					   const char *buf, size_t count)
{
	bool val;

	if (kstrtobool(buf, &val))
		return -EINVAL;
	return count;
}
static CLASS_ATTR_RW(moisture_detection_en);

static void qcom_battmgr_compat_release(void *data)
{
	if (qcom_battery_class) {
		class_destroy(qcom_battery_class);
		qcom_battery_class = NULL;
	}
	qcom_battery_battmgr = NULL;
}

static int qcom_battmgr_register_compat(struct qcom_battmgr *battmgr)
{
	int ret;

	qcom_battery_battmgr = battmgr;
	qcom_battery_class = class_create("qcom-battery");
	if (IS_ERR(qcom_battery_class)) {
		ret = PTR_ERR(qcom_battery_class);
		qcom_battery_class = NULL;
		qcom_battery_battmgr = NULL;
		return ret;
	}

	ret = class_create_file(qcom_battery_class, &class_attr_restrict_cur);
	if (ret)
		goto err;
	ret = class_create_file(qcom_battery_class, &class_attr_restrict_chg);
	if (ret)
		goto err;
	ret = class_create_file(qcom_battery_class, &class_attr_charge_control_en);
	if (ret)
		goto err;
	ret = class_create_file(qcom_battery_class, &class_attr_moisture_detection_status);
	if (ret)
		goto err;
	ret = class_create_file(qcom_battery_class, &class_attr_moisture_detection_en);
	if (ret)
		goto err;

	ret = devm_add_action_or_reset(battmgr->dev, qcom_battmgr_compat_release, NULL);
	if (ret)
		goto err;

	return 0;

err:
	if (qcom_battery_class)
		class_destroy(qcom_battery_class);
	qcom_battery_class = NULL;
	qcom_battery_battmgr = NULL;
	return ret;
}

static ssize_t charge_done_status_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);

	if (!battmgr)
		return -ENODEV;
	return sysfs_emit(buf, "%d\n",
			  battmgr->status.status == POWER_SUPPLY_STATUS_FULL);
}
static DEVICE_ATTR_RO(charge_done_status);

static ssize_t capacity_level_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	unsigned int pct;

	if (!battmgr)
		return -ENODEV;
	pct = battmgr->status.percent;
	if (pct == (unsigned int)-1)
		return sysfs_emit(buf, "Unknown\n");
	if (battmgr->status.status == POWER_SUPPLY_STATUS_FULL || pct >= 100)
		return sysfs_emit(buf, "Full\n");
	if (pct >= 80)
		return sysfs_emit(buf, "High\n");
	if (pct >= 20)
		return sysfs_emit(buf, "Normal\n");
	if (pct >= 5)
		return sysfs_emit(buf, "Low\n");
	return sysfs_emit(buf, "Critical\n");
}
static DEVICE_ATTR_RO(capacity_level);

static struct attribute *qcom_battmgr_bat_extra_attrs[] = {
	&dev_attr_charge_done_status.attr,
	&dev_attr_capacity_level.attr,
	NULL,
};
static const struct attribute_group qcom_battmgr_bat_extra_group = {
	.attrs = qcom_battmgr_bat_extra_attrs,
};

static ssize_t moisture_detected_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "0\n");
}
static DEVICE_ATTR_RO(moisture_detected);

static struct attribute *qcom_battmgr_usb_extra_attrs[] = {
	&dev_attr_moisture_detected.attr,
	NULL,
};
static const struct attribute_group qcom_battmgr_usb_extra_group = {
	.attrs = qcom_battmgr_usb_extra_attrs,
};

static void qcom_battmgr_teardown(void *data)
{
	struct qcom_battmgr *battmgr = data;

	qcom_battmgr_oem_disable(battmgr);

	/*
	 * Stop callbacks first so no work can be requeued after cancellation.
	 * pmic_glink_client_unregister() serializes with the callback under
	 * client_lock, so the work cancellation below is final.
	 */
	if (battmgr->client)
		pmic_glink_client_unregister(battmgr->client);
	qcom_battmgr_oem_unregister_client(battmgr);

	if (battmgr->enable_work_inited)
		cancel_work_sync(&battmgr->enable_work);
	if (battmgr->notify_retry_inited)
		cancel_delayed_work_sync(&battmgr->notify_retry_work);
	qcom_battmgr_oem_cancel_work(battmgr);
}

static void qcom_battmgr_callback(const void *data, size_t len, void *priv)
{
	const struct pmic_glink_hdr *hdr = data;
	struct qcom_battmgr *battmgr = priv;
	unsigned int opcode = le32_to_cpu(hdr->opcode);

	if (opcode == BATTMGR_NOTIFICATION)
		qcom_battmgr_notification(battmgr, data, len);
	else if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
		 battmgr->variant == QCOM_BATTMGR_X1E80100)
		qcom_battmgr_sc8280xp_callback(battmgr, data, len);
	else
		qcom_battmgr_sm8350_callback(battmgr, data, len);
}

static void qcom_battmgr_notify_retry_work(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr,
						    notify_retry_work);

	if (!battmgr->service_up)
		return;
	schedule_work(&battmgr->enable_work);
}

static void qcom_battmgr_enable_worker(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(work, struct qcom_battmgr, enable_work);
	struct qcom_battmgr_enable_request req = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_NOTIFY),
		.hdr.opcode = cpu_to_le32(BATTMGR_REQUEST_NOTIFICATION),
	};
	u32 delay;
	int ret;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request(battmgr, &req, sizeof(req));
	mutex_unlock(&battmgr->lock);
	if (ret) {
		if (!qcom_battmgr_oem_notify_retry()) {
			dev_err(battmgr->dev, "failed to request power notifications\n");
			goto setup_guard;
		}
		delay = battmgr->notify_retry_delay_ms;
		if (!delay)
			delay = BATTMGR_NOTIFY_RETRY_MIN_MS;
		else if (delay < BATTMGR_NOTIFY_RETRY_MAX_MS)
			delay *= 2;
		if (delay > BATTMGR_NOTIFY_RETRY_MAX_MS)
			delay = BATTMGR_NOTIFY_RETRY_MAX_MS;
		battmgr->notify_retry_delay_ms = delay;
		battmgr->notify_retry_count++;
		dev_err(battmgr->dev,
			"failed to request power notifications: %d, retry %u in %u ms\n",
			ret, battmgr->notify_retry_count, delay);
		mod_delayed_work(system_wq, &battmgr->notify_retry_work,
				 msecs_to_jiffies(delay));
		return;
	}
	if (battmgr->notify_retry_count) {
		dev_info(battmgr->dev,
			 "power notifications subscribed after %u retries\n",
			 battmgr->notify_retry_count);
		battmgr->notify_retry_count = 0;
		battmgr->notify_retry_delay_ms = 0;
	}

setup_guard:
	ret = qcom_battmgr_setup_cooling(battmgr);
	if (ret)
		dev_warn(battmgr->dev, "thermal cooling setup failed: %d\n", ret);
	qcom_battmgr_oem_guard_kick(battmgr);

	if (battmgr->usb_icl_set) {
		ret = qcom_battmgr_usb_set_input_current_limit(battmgr,
							       battmgr->usb_icl_ua);
		if (ret)
			dev_warn(battmgr->dev, "failed to restore USB ICL %u: %d\n",
				 battmgr->usb_icl_ua, ret);
	}
	if (battmgr->fcc_limit_set) {
		ret = qcom_battmgr_set_charge_control_limit(battmgr,
							    battmgr->fcc_limit_ua);
		if (ret)
			dev_warn(battmgr->dev, "failed to restore FCC %u: %d\n",
				 battmgr->fcc_limit_ua, ret);
	}
}

static void qcom_battmgr_pdr_notify(void *priv, int state)
{
	struct qcom_battmgr *battmgr = priv;

	if (state == SERVREG_SERVICE_STATE_UP) {
		battmgr->service_up = true;
		schedule_work(&battmgr->enable_work);
	} else {
		battmgr->service_up = false;
	}
}

static const struct of_device_id qcom_battmgr_of_variants[] = {
	{ .compatible = "qcom,glymur-pmic-glink", .data = (void *)QCOM_BATTMGR_X1E80100 },
	{ .compatible = "qcom,kaanapali-pmic-glink", .data = (void *)QCOM_BATTMGR_SM8550 },
	{ .compatible = "qcom,sc8180x-pmic-glink", .data = (void *)QCOM_BATTMGR_SC8280XP },
	{ .compatible = "qcom,sc8280xp-pmic-glink", .data = (void *)QCOM_BATTMGR_SC8280XP },
	{ .compatible = "qcom,sm8550-pmic-glink", .data = (void *)QCOM_BATTMGR_SM8550 },
	{ .compatible = "qcom,x1e80100-pmic-glink", .data = (void *)QCOM_BATTMGR_X1E80100 },
	/* Unmatched devices falls back to QCOM_BATTMGR_SM8350 */
	{}
};

static char *qcom_battmgr_battery[] = { "battery" };

static int qcom_battmgr_probe(struct auxiliary_device *adev,
			      const struct auxiliary_device_id *id)
{
	const struct power_supply_desc *psy_desc;
	struct power_supply_config psy_cfg_supply = {};
	struct power_supply_config psy_cfg = {};
	const struct of_device_id *match;
	struct qcom_battmgr *battmgr;
	struct device *dev = &adev->dev;
	int ret;

	battmgr = devm_kzalloc_obj(dev, *battmgr);
	if (!battmgr)
		return -ENOMEM;

	battmgr->dev = dev;
	battmgr->restrict_fcc_ua = 1000000;

	psy_cfg.drv_data = battmgr;
	psy_cfg.fwnode = dev_fwnode(&adev->dev);

	psy_cfg_supply.drv_data = battmgr;
	psy_cfg_supply.fwnode = dev_fwnode(&adev->dev);
	psy_cfg_supply.supplied_to = qcom_battmgr_battery;
	psy_cfg_supply.num_supplicants = 1;

	mutex_init(&battmgr->thermal_lock);
	mutex_init(&battmgr->cooling_setup_lock);
	mutex_init(&battmgr->lock);
	init_completion(&battmgr->ack);
	qcom_battmgr_oem_init(battmgr);

	match = of_match_device(qcom_battmgr_of_variants, dev->parent);
	if (match)
		battmgr->variant = (unsigned long)match->data;
	else
		battmgr->variant = QCOM_BATTMGR_SM8350;

	ret = qcom_battmgr_charge_control_thresholds_init(battmgr);
	if (ret < 0)
		return dev_err_probe(dev, ret,
				     "failed to init battery charge control thresholds\n");

	if (battmgr->variant == QCOM_BATTMGR_SC8280XP ||
	    battmgr->variant == QCOM_BATTMGR_X1E80100) {
		if (battmgr->variant == QCOM_BATTMGR_X1E80100)
			psy_desc = &x1e80100_bat_psy_desc;
		else
			psy_desc = &sc8280xp_bat_psy_desc;

		psy_desc = qcom_battmgr_oem_prepare_psy_desc(dev, psy_desc, "battery");
		if (IS_ERR(psy_desc))
			return PTR_ERR(psy_desc);
		battmgr->bat_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg);
		if (IS_ERR(battmgr->bat_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->bat_psy),
					     "failed to register battery power supply\n");

		psy_desc = qcom_battmgr_oem_prepare_psy_desc(dev, &sc8280xp_ac_psy_desc, "ac");
		if (IS_ERR(psy_desc))
			return PTR_ERR(psy_desc);
		battmgr->ac_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->ac_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->ac_psy),
					     "failed to register AC power supply\n");

		psy_desc = qcom_battmgr_oem_prepare_psy_desc(dev, &sc8280xp_usb_psy_desc, "usb");
		if (IS_ERR(psy_desc))
			return PTR_ERR(psy_desc);
		battmgr->usb_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->usb_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->usb_psy),
					     "failed to register USB power supply\n");

		psy_desc = qcom_battmgr_oem_prepare_psy_desc(dev,
							      &sc8280xp_wls_psy_desc,
							      "wireless");
		if (IS_ERR(psy_desc))
			return PTR_ERR(psy_desc);
		battmgr->wls_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->wls_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->wls_psy),
					     "failed to register wireless charing power supply\n");
	} else {
		if (battmgr->variant == QCOM_BATTMGR_SM8550)
			psy_desc = &sm8550_bat_psy_desc;
		else
			psy_desc = &sm8350_bat_psy_desc;

		psy_desc = qcom_battmgr_oem_prepare_psy_desc(dev, psy_desc, "battery");
		if (IS_ERR(psy_desc))
			return PTR_ERR(psy_desc);
		battmgr->bat_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg);
		if (IS_ERR(battmgr->bat_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->bat_psy),
					     "failed to register battery power supply\n");

		psy_desc = qcom_battmgr_oem_prepare_psy_desc(dev, &sm8350_usb_psy_desc, "usb");
		if (IS_ERR(psy_desc))
			return PTR_ERR(psy_desc);
		battmgr->usb_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->usb_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->usb_psy),
					     "failed to register USB power supply\n");

		psy_desc = qcom_battmgr_oem_prepare_psy_desc(dev, &sm8350_wls_psy_desc, "wireless");
		if (IS_ERR(psy_desc))
			return PTR_ERR(psy_desc);
		battmgr->wls_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->wls_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->wls_psy),
					     "failed to register wireless charing power supply\n");
	}

	ret = devm_device_add_group(&battmgr->bat_psy->dev,
				    &qcom_battmgr_bat_extra_group);
	if (ret)
		dev_warn(dev, "failed to add battery compat attributes: %d\n", ret);
	qcom_battmgr_oem_register_bat_sysfs(battmgr);
	ret = devm_device_add_group(&battmgr->usb_psy->dev,
				    &qcom_battmgr_usb_extra_group);
	if (ret)
		dev_warn(dev, "failed to add USB compat attributes: %d\n", ret);
	ret = qcom_battmgr_register_compat(battmgr);
	if (ret)
		dev_warn(dev, "failed to register qcom-battery compat class: %d\n", ret);

	ret = devm_work_autocancel(dev, &battmgr->enable_work,
				   qcom_battmgr_enable_worker);
	if (ret)
		return ret;
	battmgr->enable_work_inited = true;

	if (qcom_battmgr_oem_notify_retry()) {
		ret = devm_delayed_work_autocancel(dev,
						   &battmgr->notify_retry_work,
						   qcom_battmgr_notify_retry_work);
		if (ret)
			return ret;
		battmgr->notify_retry_inited = true;
	}

	ret = qcom_battmgr_oem_setup_guard(battmgr);
	if (ret)
		return ret;

	battmgr->client = devm_pmic_glink_client_alloc(dev, PMIC_GLINK_OWNER_BATTMGR,
						       qcom_battmgr_callback,
						       qcom_battmgr_pdr_notify,
						       battmgr);
	if (IS_ERR(battmgr->client))
		return PTR_ERR(battmgr->client);

	dev_set_drvdata(dev, battmgr);

	ret = qcom_battmgr_oem_probe(battmgr);
	if (ret)
		return ret;

	/*
	 * Registered last so this action is released before any of the clients,
	 * work items, sysfs groups or power supplies above.
	 */
	ret = devm_add_action_or_reset(dev, qcom_battmgr_teardown, battmgr);
	if (ret)
		return ret;

	pmic_glink_client_register(battmgr->client);
	qcom_battmgr_oem_start(battmgr);

	return 0;
}

static const struct auxiliary_device_id qcom_battmgr_id_table[] = {
	{ .name = "pmic_glink.power-supply", },
	{},
};
MODULE_DEVICE_TABLE(auxiliary, qcom_battmgr_id_table);

static struct auxiliary_driver qcom_battmgr_driver = {
	.name = "pmic_glink_power_supply",
	.probe = qcom_battmgr_probe,
	.id_table = qcom_battmgr_id_table,
};

module_auxiliary_driver(qcom_battmgr_driver);

MODULE_DESCRIPTION("Qualcomm PMIC GLINK battery manager driver");
MODULE_LICENSE("GPL");
