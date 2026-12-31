/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * YLP-W00 OEM battery quirk layer.
 *
 * Board-specific SoCCP OEM GLINK protocol, stock charge/thermal/wireless
 * configuration sync, charge guards and OEM sysfs interfaces.  Generic
 * Qualcomm PMIC GLINK battery handling lives in qcom_battmgr_core.c.
 */
#ifndef _QCOM_BATTMGR_OEM_H
#define _QCOM_BATTMGR_OEM_H

#include <linux/completion.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include "qcom_battmgr_ylp.h"

struct class;
struct device;
struct pmic_glink_client;
struct power_supply_desc;
struct qcom_battmgr;
struct thermal_zone_device;

/* Honor YLP-W00 SoCCP OEM link and stock adsp_charge sync. */
#define YLP_OEM_OWNER		0x800e
#define YLP_OEM_GET		0x10000
#define YLP_OEM_SET		0x10001
#define YLP_OEM_NOTIFY		0x10002
#define YLP_OEM_UPDATE_CONFIG	0x10003
#define YLP_OEM_EVENT_AP_UP	0x4e
#define YLP_OEM_EVENT_MODULE_UP	0x4f
#define YLP_OEM_EVENT_HISTORY	32
#define YLP_OEM_PROP_CHG_TYPE	0x107
#define YLP_OEM_PROP_FCP_EN	0x11c
#define YLP_OEM_PROP_REAL_CHG_TYPE	0x112
#define YLP_OEM_CHG_TYPE_DCP	3
#define YLP_OEM_REAL_TYPE_DCP	3
#define YLP_OEM_REAL_TYPE_FCP	4
#define YLP_OEM_REAL_TYPE_PD	6
#define YLP_OEM_REAL_TYPE_OCP	7
#define YLP_OEM_PAYLOAD_SIZE	96
#define YLP_OEM_DC_DTS_SIZE	5676
#define YLP_OEM_MAX_CONFIG_SIZE	8000

struct qcom_battmgr_oem_event {
	u64 ns;
	u32 id;
	u32 size;
	u8 data[YLP_OEM_PAYLOAD_SIZE];
};

/* YLP-W00 SoCCP OEM state; inactive on other boards. */
struct qcom_battmgr_oem {
	struct pmic_glink_client *client;
	struct mutex policy_lock; /* serializes sync and DC guard writes */
	struct mutex transaction; /* serializes request/reply transactions */
	spinlock_t lock; /* protects event and reply handshake state */
	struct completion ack;
	struct delayed_work announce;
	bool announce_inited;
	bool dc_work_inited;
	bool batt_work_inited;
	bool enabled;
	bool up;
	bool faulted;
	bool retired;
	bool attempted;
	bool pending;
	bool ap_sent;
	bool dts_sent;
	bool thermal_sent;
	bool dc_force_sent;
	bool module_up_sent;
	bool sync_enabled;
	u32 attempts;
	u32 transitions;
	u32 opcode;
	u32 property;
	int error;
	int ap_rc;
	int sync_rc;
	int module_up_rc;
	u32 sync_done;
	u32 sync_failed_prop;
	u32 retry_count;
	u32 event_count;
	struct qcom_battmgr_oem_event events[YLP_OEM_EVENT_HISTORY];
	struct mutex config_lock; /* protects staged OEM config buffer */
	u8 config_data[YLP_OEM_MAX_CONFIG_SIZE];
	u32 config_id;
	u32 config_size;
	u32 config_offset;
	bool config_staged;
	bool dc_sync_enabled;
	bool dc_auto_enabled;
	bool dc_auto_sent;
	u32 dc_auto_real_type;
	u32 dc_auto_usb_type;
	u32 dc_auto_volt_max;
	u32 dc_auto_curr_max;
	bool dc_auto_pd_capable;
	u8 dc_prearm_state;
	u8 dc_prearm_attempts;
	int dc_prearm_rc;
	u32 dc_prearm_count;
	int dc_sync_rc;
	u32 dc_configs_sent;
	int dts_sync_rc;
	u32 dts_configs_sent;
	bool batt_sync_enabled;
	bool batt_sent;
	int batt_sync_rc;
	u32 batt_configs_sent;
	u32 batt_retries;
	struct delayed_work batt_work;
	struct delayed_work dc_work;
	int thermal_sync_rc;
	u32 thermal_configs_sent;
	bool dc_guard_enabled;
	bool dc_guard_off;
	int dc_guard_temp;
	u8 dc_prearm_failures;
	int dc_real_rc;
	u32 dc_real_fail;
	bool ylp_power_guard_off;
	int ylp_last_power_mw;
	int ylp_last_current_ma;
	unsigned int ylp_last_voltage_uv;
	u32 ylp_power_guard_trips;
	u32 ylp_power_guard_recovers;
	u8 ylp_power_fail_streak;
	u32 ylp_cap_events;
	u32 ylp_cap_last_percent;
	u32 ylp_cap_last_counter;
	bool ylp_cap_valid;
	bool ylp_status_fresh;
	u32 ylp_prop7_ok;
	u32 ylp_prop7_fail;
	u32 ylp_prop7_streak;
	u32 ylp_prop7_fallbacks;
	bool ylp_online_valid;
	int ylp_online_last;
	u32 last_16_size;
	u8 last_16[YLP_OEM_PAYLOAD_SIZE];
	u32 last_42_size;
	u8 last_42[YLP_OEM_PAYLOAD_SIZE];
	u32 notify_raw_count;
	u32 notify_last_type;
	u32 notify_last_len;
	u32 notify_bad_len;
	u32 reply_size;
	u8 reply[512];
	u32 get_last_property;
	u32 get_last_size;
	u8 get_last_data[512];
	u32 set_last_property;
	u32 set_last_value;
	int set_last_rc;
	u32 set_count;

	/* YLP-W00 wireless TX (Magic-Pencil 3 reverse wireless charging). */
	bool wls_probe_ok;
	struct class *wls_hw_power_class;
	struct device *wls_charger_dev;
	struct device *wls_wtx_dev;
	struct device *wls_waux_dev;
	struct class *wls_acc_class;
	struct device *wls_monitor_dev;
	struct work_struct wls_acc_work;
	struct delayed_work wls_config_work;
	bool wls_works_inited;
	bool wls_config_started;
	bool wls_cfg_acked[37];
	u32 wls_cfg_retry_count;
	u32 wls_tx_status;
	u32 wls_aux_tx_status;
	u32 wls_prx;
	u32 wls_rx_type;
	u32 wls_kp_power;
	u32 wls_kp_attach;
	u8 wls_acc_payload[512];

	/* YLP-W00 software battery/board temperature guard; inactive elsewhere. */
	bool ylp_guard_enabled;
	struct delayed_work thermal_work;
	struct delayed_work ylp_poll_work;
	struct thermal_zone_device *ylp_tz[YLP_TZ_COUNT];
	int ylp_tz_state[YLP_TZ_COUNT];
	int ylp_tz_temp[YLP_TZ_COUNT];
	int ylp_ext_guard_state;
	bool ylp_ext_dc_off;
	u8 ylp_temp_fail_streak;
	u32 ylp_guard_apply_fail;
	u32 ylp_guard_dc_fallback;
	unsigned long ylp_cooling_retry;
	bool ylp_poll_inited;
	bool thermal_work_inited;

	/* YLP-W00 guard diagnostic self-test overrides (auto-expire). */
	bool ylp_test_active;
	bool ylp_test_temp_valid;
	bool ylp_test_temp_invalid;
	s32 ylp_test_temp_dc;
	bool ylp_test_no_cooling;
	bool ylp_test_power_valid;
	u32 ylp_test_power_mw;
	s8 ylp_test_tz_idx;
	s32 ylp_test_tz_temp_mc;
	unsigned long ylp_test_expires;
};

const struct power_supply_desc *
qcom_battmgr_oem_prepare_psy_desc(struct device *dev,
				  const struct power_supply_desc *src,
				  const char *ylp_name);
void qcom_battmgr_oem_init(struct qcom_battmgr *battmgr);
void qcom_battmgr_oem_register_bat_sysfs(struct qcom_battmgr *battmgr);
int qcom_battmgr_oem_setup_guard(struct qcom_battmgr *battmgr);
int qcom_battmgr_oem_probe(struct qcom_battmgr *battmgr);
void qcom_battmgr_oem_start(struct qcom_battmgr *battmgr);
void qcom_battmgr_oem_disable(struct qcom_battmgr *battmgr);
void qcom_battmgr_oem_unregister_client(struct qcom_battmgr *battmgr);
void qcom_battmgr_oem_cancel_work(struct qcom_battmgr *battmgr);
void qcom_battmgr_oem_guard_kick(struct qcom_battmgr *battmgr);
bool qcom_battmgr_oem_status_fresh(struct qcom_battmgr *battmgr);
bool qcom_battmgr_oem_active_charging(struct qcom_battmgr *battmgr);
bool qcom_battmgr_oem_notify_retry(void);

#endif /* _QCOM_BATTMGR_OEM_H */
