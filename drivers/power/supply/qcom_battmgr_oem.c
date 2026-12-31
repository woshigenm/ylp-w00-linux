// SPDX-License-Identifier: GPL-2.0-only
/*
 * YLP-W00 OEM battery quirk layer.
 *
 * Board-specific SoCCP OEM GLINK protocol, stock charge/thermal/wireless
 * configuration sync, charge guards and OEM sysfs interfaces.  Generic
 * Qualcomm PMIC GLINK battery handling lives in qcom_battmgr_core.c.
 */
#include <linux/atomic.h>
#include <linux/build_bug.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/device/class.h>
#include <linux/devm-helpers.h>
#include <linux/err.h>
#include <linux/jiffies.h>
#include <linux/kobject.h>
#include <linux/kstrtox.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/thermal.h>
#include <linux/timekeeping.h>
#include <linux/uidgid.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <linux/soc/qcom/pdr.h>
#include <linux/soc/qcom/pmic_glink.h>
#include <linux/soc/qcom/ylp-w00-quirks.h>

#include "ylp-w00-thermal-config.h"
#include "qcom_battmgr_ylp.h"
#include "qcom_battmgr_core.h"

static bool ylp_soccp_observe = true;
module_param_named(soccp_observe, ylp_soccp_observe, bool, 0444);
MODULE_PARM_DESC(soccp_observe, "Enable YLP-W00 SoCCP OEM link observation and handshake");

static bool ylp_soccp_link_up = true;
module_param_named(soccp_link_up, ylp_soccp_link_up, bool, 0444);
MODULE_PARM_DESC(soccp_link_up, "Announce AP OEM GLINK availability on YLP-W00");

static bool ylp_soccp_charge_sync = true;
module_param_named(soccp_charge_sync, ylp_soccp_charge_sync, bool, 0444);
MODULE_PARM_DESC(soccp_charge_sync, "Run stock YLP-W00 OEM charger/DC sync and module-up handshake");

static bool ylp_soccp_dc_sync;
module_param_named(soccp_dc_sync, ylp_soccp_dc_sync, bool, 0444);
MODULE_PARM_DESC(soccp_dc_sync, "Force sending YLP-W00 DC sysfs state configs 12/13 at OEM link announce (diagnostic, default: off)");

static bool ylp_soccp_dc_auto = true;
module_param_named(soccp_dc_auto, ylp_soccp_dc_auto, bool, 0444);
MODULE_PARM_DESC(soccp_dc_auto, "Automatically send YLP-W00 DC sysfs state configs 12/13 after a DCP wall charger is detected (default: on)");

static bool ylp_soccp_dc_auto_pd = true;
module_param_named(soccp_dc_auto_pd, ylp_soccp_dc_auto_pd, bool, 0644);
MODULE_PARM_DESC(soccp_dc_auto_pd, "Automatically send YLP-W00 DC sysfs state configs 12/13 on high-power PD/PD_PPS wall chargers (default: on)");

static bool ylp_soccp_dc_prearm = true;
module_param_named(soccp_dc_prearm, ylp_soccp_dc_prearm, bool, 0644);
MODULE_PARM_DESC(soccp_dc_prearm, "Pre-arm OCP wall chargers with FCP enable (0x11c=1) then DCP type (0x107=3) before DC auto sync (default: on)");

static bool ylp_soccp_dc_guard = true;
module_param_named(soccp_dc_guard, ylp_soccp_dc_guard, bool, 0444);
MODULE_PARM_DESC(soccp_dc_guard, "Disable YLP-W00 SC/HSC direct charge on battery/board over-temperature or over-power");

static bool ylp_soccp_thermal_sync = true;
module_param_named(soccp_thermal_sync, ylp_soccp_thermal_sync, bool, 0444);
MODULE_PARM_DESC(soccp_thermal_sync, "Sync stock YLP-W00 SoCCP thermal configs 15/16/17 (default: on)");

static bool ylp_soccp_batt_sync = true;
module_param_named(soccp_batt_sync, ylp_soccp_batt_sync, bool, 0444);
MODULE_PARM_DESC(soccp_batt_sync, "Sync stock YLP-W00 SoCCP battery UI capacity config 9 (default: on)");

static bool ylp_thermal_guard = true;
module_param_named(ylp_thermal_guard, ylp_thermal_guard, bool, 0444);
MODULE_PARM_DESC(ylp_thermal_guard, "Limit YLP-W00 charging FCC when the battery or board thermistors run hot");

static bool ylp_status_quirk = true;
module_param_named(ylp_status_quirk, ylp_status_quirk, bool, 0444);
MODULE_PARM_DESC(ylp_status_quirk, "Correct YLP-W00 SoCCP DISCHARGING status while battery charging current is positive");

static bool ylp_capacity_poll = true;
module_param_named(ylp_capacity_poll, ylp_capacity_poll, bool, 0444);
MODULE_PARM_DESC(ylp_capacity_poll, "Notify battery capacity changes when YLP-W00 SoCCP stops battery change events");

static bool ylp_notify_retry;
module_param_named(ylp_notify_retry, ylp_notify_retry, bool, 0444);
MODULE_PARM_DESC(ylp_notify_retry, "Retry YLP-W00 power notification subscription with backoff (default: off)");

/*
 * YLP-W00 hardware/charger maximum is 66 W.  SoCCP reports BATT_VOLT_NOW in
 * uV and BATT_CURR_NOW in mA (confirmed in wall-charge samples: 3.9 V /
 * 3.5 A reported as 3900000 / 3500), so battery power in mW is
 * voltage_uv * current_ma / 1000000.  The guard disables the SC/HSC direct
 * charge path when measured battery power exceeds this ceiling.
 */
static unsigned int ylp_max_charge_power_mw = 66000;
module_param_named(ylp_max_charge_power_mw, ylp_max_charge_power_mw, uint, 0444);
MODULE_PARM_DESC(ylp_max_charge_power_mw, "YLP-W00 battery charge power ceiling in mW (default 66000 = 66 W; 0 disables)");

#define YLP_POWER_GUARD_HYST_MW	6000	/* 6 W recovery hysteresis */

/* Battery current is reported in mA; ignore transient near-zero readings. */
#define YLP_STATUS_MIN_CURRENT_MA	100

/* Battery TEMP is reported in tenths of a degree Celsius. */
#define YLP_GUARD_POLL_MS	5000
#define YLP_POLL_MS		5000
/* BATT_TEMP is in tenths of C; external thermal zones in millidegrees C. */
#define YLP_BATT_TEMP_VALID_MIN	-400
#define YLP_BATT_TEMP_VALID_MAX	1000
#define YLP_TZ_TEMP_VALID_MIN	-40000
#define YLP_TZ_TEMP_VALID_MAX	150000
/* Diagnostic guard self-test overrides expire to stay low-risk. */
#define YLP_SELFTEST_TIMEOUT_MS	120000
/* Keep the last good prop7 snapshot across short OEM link glitches. */
#define YLP_PROP7_MAX_MISS	6
#define YLP_POWER_FAIL_MAX_STREAK	2

/* Direct-charge guard thresholds, in tenths of a degree Celsius. */
/* Stock direct-charge taper starts at 45 C; disable at 46 C until <=45 C. */
#define YLP_DC_AUTO_POLL_MS		2000
#define YLP_DC_AUTO_SENT_POLL_MS	5000
#define YLP_DC_PREARM_MAX_ATTEMPTS	3
/* Pre-arm tracking states. */
#define YLP_DC_PREARM_IDLE		0
#define YLP_DC_PREARM_FCP_ENABLED	1
#define YLP_DC_PREARM_TYPE_SET		2
#define YLP_DC_PREARM_EXHAUSTED		3
#define YLP_DC_GUARD_SC_ENABLE		0x300
#define YLP_DC_GUARD_HSC_ENABLE		0x380

struct qcom_battmgr_oem_notify {
	struct pmic_glink_hdr hdr;
	__le32 event;
	__le32 data[128];
};

struct qcom_battmgr_oem_set_request {
	struct pmic_glink_hdr hdr;
	__le32 property;
	__le32 data[128];
	__le32 size;
};

struct qcom_battmgr_oem_set_reply {
	struct pmic_glink_hdr hdr;
	__le32 status;
};

struct qcom_battmgr_oem_get_request {
	struct pmic_glink_hdr hdr;
	__le32 property;
	__le32 size;
};

struct qcom_battmgr_oem_get_reply {
	struct pmic_glink_hdr hdr;
	__le32 property;
	u8 data[512];
	__le32 actual_size;
};

struct qcom_battmgr_oem_config_request {
	struct pmic_glink_hdr hdr;
	__le32 config_id;
	u8 data[YLP_OEM_MAX_CONFIG_SIZE];
	__le32 size;
};

static_assert(sizeof(struct qcom_battmgr_oem_notify) == 528);
static_assert(sizeof(struct qcom_battmgr_oem_set_request) == 532);
static_assert(sizeof(struct qcom_battmgr_oem_set_reply) == 16);
static_assert(sizeof(struct qcom_battmgr_oem_get_request) == 20);
static_assert(sizeof(struct qcom_battmgr_oem_get_reply) == 532);
static_assert(sizeof(struct qcom_battmgr_oem_config_request) == 8020);

bool qcom_battmgr_oem_active_charging(struct qcom_battmgr *battmgr)
{
	int ret;

	if (!ylp_status_quirk || !ylp_w00_machine())
		return false;

	if (battmgr->status.status != POWER_SUPPLY_STATUS_DISCHARGING)
		return false;

	/*
	 * On YLP-W00 the SoCCP firmware reports BATT_STATUS=DISCHARGING while
	 * charging on a high-voltage wall adapter (8 V PD PPS), even though
	 * the battery current is positive (1.4-2.9 A) and voltage/capacity
	 * are rising.  Re-read current and USB online status so a stale
	 * cached value cannot flip the reported status.
	 */
	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr, BATTMGR_BAT_PROPERTY_GET,
					    BATT_CURR_NOW, 0);
	if (!ret && battmgr->status.current_now > YLP_STATUS_MIN_CURRENT_MA)
		ret = qcom_battmgr_request_property(battmgr,
						    BATTMGR_USB_PROPERTY_GET,
						    USB_ONLINE, 0);
	else if (!ret)
		ret = -ENODATA;
	mutex_unlock(&battmgr->lock);

	return !ret && battmgr->usb.online;
}

/*
 * Conservative battery temperature guard used only on YLP-W00 in addition
 * to the standard thermal-core cooling requests.  The effective cooling
 * level is the maximum of this guard and the thermal core request, so a
 * cooling battery cannot undo a PMIC/charger thermal throttle.
 * States: 0 = full FCC, 1 = max FCC - one step, half = max/2, max = minimum.
 */
static int qcom_battmgr_ylp_read_tz(struct qcom_battmgr *battmgr, int idx,
				    int *temp)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	struct thermal_zone_device *tz = oem->ylp_tz[idx];
	int ret;

	if (!tz) {
		tz = thermal_zone_get_zone_by_name(ylp_tz_guards[idx].name);
		if (IS_ERR(tz)) {
			WRITE_ONCE(oem->ylp_tz_temp[idx], -1);
			return PTR_ERR(tz);
		}
		oem->ylp_tz[idx] = tz;
	}

	ret = thermal_zone_get_temp(tz, temp);
	if (ret) {
		WRITE_ONCE(oem->ylp_tz_temp[idx], -1);
		return ret;
	}
	if (*temp < YLP_TZ_TEMP_VALID_MIN || *temp > YLP_TZ_TEMP_VALID_MAX) {
		WRITE_ONCE(oem->ylp_tz_temp[idx], -1);
		return -ERANGE;
	}
	WRITE_ONCE(oem->ylp_tz_temp[idx], *temp);

	return 0;
}

static int qcom_battmgr_ylp_ext_guard_update(struct qcom_battmgr *battmgr,
					     int max, bool *dc_off,
					     int test_idx, int test_temp_mc)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	bool invalid = false;
	int target = 0;
	int i;

	for (i = 0; i < YLP_TZ_COUNT; i++) {
		const struct ylp_thermal_zone_guard *guard = &ylp_tz_guards[i];
		int state, temp, ret;

		if (i == test_idx && test_idx >= 0) {
			ret = 0;
			temp = test_temp_mc;
			WRITE_ONCE(oem->ylp_tz_temp[i], temp);
		} else {
			ret = qcom_battmgr_ylp_read_tz(battmgr, i, &temp);
		}
		if (ret) {
			/*
			 * Missing or unreadable thermistors must fail closed so
			 * direct charge cannot stay enabled without sensing.
			 */
			invalid = true;
			dev_warn_ratelimited(battmgr->dev,
					     "YLP %s thermal zone unavailable/failed: %d\n",
					     guard->name, ret);
			/* Do not clear an existing throttle on a read error. */
			target = max(target, oem->ylp_tz_state[i]);
			continue;
		}

		state = qcom_battmgr_ylp_guard_target_ranges(temp,
							     oem->ylp_tz_state[i],
							     max, guard->temp_step,
							     guard->temp_half,
							     guard->temp_max,
							     YLP_EXT_GUARD_HYST);
		oem->ylp_tz_state[i] = state;
		target = max(target, state);
	}

	WRITE_ONCE(oem->ylp_ext_guard_state, target);
	*dc_off = invalid || target > 0;
	WRITE_ONCE(oem->ylp_ext_dc_off, *dc_off);

	return target;
}

static int qcom_battmgr_ylp_read_batt_temp(struct qcom_battmgr *battmgr,
					   int *temp)
{
	int ret;

	mutex_lock(&battmgr->lock);
	ret = qcom_battmgr_request_property(battmgr,
					    BATTMGR_BAT_PROPERTY_GET,
					    BATT_TEMP, 0);
	if (!ret) {
		*temp = (int)battmgr->status.temperature;
		if (*temp < YLP_BATT_TEMP_VALID_MIN ||
		    *temp > YLP_BATT_TEMP_VALID_MAX)
			ret = -ERANGE;
	}
	mutex_unlock(&battmgr->lock);
	return ret;
}

static void qcom_battmgr_ylp_dc_guard_update(struct qcom_battmgr *battmgr,
					     int temp, bool valid, bool force_off);

static int qcom_battmgr_oem_get_prop(struct qcom_battmgr *battmgr, u32 session,
				     u32 property, u32 size, u8 *out,
				     u32 *out_size);

static void qcom_battmgr_ylp_poll_work(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr,
						    oem.ylp_poll_work);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned int online = 0, cap_percent = 0, cap_counter = 0;
	int ret_online, ret_cap = 0, ret_cnt = 0;
	bool usb_changed = false, cap_changed = false;

	if (!battmgr->service_up)
		goto reschedule;

	mutex_lock(&battmgr->lock);
	ret_online = qcom_battmgr_request_property(battmgr,
						   BATTMGR_USB_PROPERTY_GET,
						   USB_ONLINE, 0);
	if (!ret_online)
		online = battmgr->usb.online;
	mutex_unlock(&battmgr->lock);

	if (ylp_capacity_poll) {
		/*
		 * YLP-W00 SoCCP freezes the BATT_CAPACITY / BATT_CHG_COUNTER
		 * property-GET replies while discharging (old values persist
		 * until charger insertion), and rejects the standard BAT_STATUS
		 * opcode as "unknown message 0x1".  The stock adsp_battery
		 * driver instead polls OEM glink property 7 (48 bytes) every
		 * 1-2s for the live fuel-gauge snapshot.  Read it here too,
		 * outside battmgr->lock (oem_get_prop uses oem_transaction):
		 *   [4]  = raw SOCCP capacity (0.01% units, e.g. 8271 = 82%)
		 *   [32] = remaining capacity in mAh (raw)
		 *   [44] = full charge capacity in mAh
		 */
		u8 oem_buf[48];
		u32 oem_got = 0;
		int ret_oem = -ENODEV;

		if (oem->client)
			ret_oem = qcom_battmgr_oem_get_prop(battmgr,
					pmic_glink_session(oem->client),
					7, sizeof(oem_buf), oem_buf, &oem_got);
		if (!ret_oem && oem_got >= sizeof(oem_buf)) {
			u32 soc = get_unaligned_le32(oem_buf + 4);
			u32 rm = get_unaligned_le32(oem_buf + 32);
			u32 fcc = get_unaligned_le32(oem_buf + 44);

			if (soc > 0 && soc <= 10000 &&
			    rm > 0 && rm <= 1000000 &&
			    fcc > 0 && fcc <= 100000) {
				mutex_lock(&battmgr->lock);
				WRITE_ONCE(oem->ylp_status_fresh, true);
				cap_percent = soc / 100;
				cap_counter = rm * 1000U;
				battmgr->status.percent = cap_percent;
				battmgr->status.capacity = cap_counter;
				battmgr->info.charge_count = cap_counter;
				battmgr->info.last_full_capacity = fcc * 1000U;
				oem->ylp_prop7_ok++;
				oem->ylp_prop7_streak = 0;
				mutex_unlock(&battmgr->lock);
				ret_cap = 0;
				ret_cnt = 0;
			} else {
				ret_oem = -ERANGE;
			}
		} else if (!ret_oem) {
			ret_oem = -EMSGSIZE;
		}
		if (ret_oem) {
			oem->ylp_prop7_fail++;
			/*
			 * A transient OEM link/property failure must not make the
			 * battery report jump back to the frozen property-GET
			 * snapshot.  Keep the last live prop7 values for a bounded
			 * window, then fall back to the legacy property path.
			 */
			if (READ_ONCE(oem->ylp_status_fresh) &&
			    oem->ylp_prop7_streak < YLP_PROP7_MAX_MISS) {
				oem->ylp_prop7_streak++;
				mutex_lock(&battmgr->lock);
				cap_percent = battmgr->status.percent;
				cap_counter = battmgr->info.charge_count;
				mutex_unlock(&battmgr->lock);
				ret_cap = 0;
				ret_cnt = 0;
				dev_warn_ratelimited(battmgr->dev,
						     "YLP prop7 read failed (%d), keeping live capacity (miss %u/%u)\n",
						     ret_oem, oem->ylp_prop7_streak,
						     YLP_PROP7_MAX_MISS);
			} else {
				mutex_lock(&battmgr->lock);
				WRITE_ONCE(oem->ylp_status_fresh, false);
				oem->ylp_prop7_fallbacks++;
				ret_cap = qcom_battmgr_request_property(battmgr,
									BATTMGR_BAT_PROPERTY_GET,
									BATT_CAPACITY, 0);
				if (!ret_cap)
					cap_percent = battmgr->status.percent;
				ret_cnt = qcom_battmgr_request_property(battmgr,
									BATTMGR_BAT_PROPERTY_GET,
									BATT_CHG_COUNTER, 0);
				if (!ret_cnt)
					cap_counter = battmgr->info.charge_count;
				mutex_unlock(&battmgr->lock);
			}
		}
	}

	if (!ret_online) {
		if (!oem->ylp_online_valid) {
			oem->ylp_online_valid = true;
			oem->ylp_online_last = online;
		} else if (oem->ylp_online_last != (int)online) {
			oem->ylp_online_last = online;
			usb_changed = true;
		}
	}
	if (ylp_capacity_poll && !ret_cap && cap_percent <= 100) {
		u32 last_percent = READ_ONCE(oem->ylp_cap_last_percent);

		if (!oem->ylp_cap_valid) {
			oem->ylp_cap_valid = true;
			WRITE_ONCE(oem->ylp_cap_last_percent, cap_percent);
			WRITE_ONCE(oem->ylp_cap_last_counter,
				   ret_cnt ? 0 : cap_counter);
		} else if (last_percent != cap_percent) {
			WRITE_ONCE(oem->ylp_cap_last_percent, cap_percent);
			WRITE_ONCE(oem->ylp_cap_last_counter,
				   ret_cnt ? 0 : cap_counter);
			cap_changed = true;
		}
	}
	if (usb_changed) {
		atomic64_inc(&battmgr->changed_usb);
		dev_info(battmgr->dev,
			 "YLP online refreshed: online=%u, notify USB\n", online);
		power_supply_changed(battmgr->usb_psy);
	}
	if (cap_changed) {
		WRITE_ONCE(oem->ylp_cap_events,
			   READ_ONCE(oem->ylp_cap_events) + 1);
		atomic64_inc(&battmgr->changed_bat);
		dev_info(battmgr->dev,
			 "YLP capacity refreshed: %u%% counter=%u, notify battery\n",
			 READ_ONCE(oem->ylp_cap_last_percent),
			 READ_ONCE(oem->ylp_cap_last_counter));
		power_supply_changed(battmgr->bat_psy);
	}

reschedule:
	mod_delayed_work(system_unbound_wq, &oem->ylp_poll_work,
			 msecs_to_jiffies(YLP_POLL_MS));
}

static bool qcom_battmgr_ylp_test_active(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long expires;

	if (!READ_ONCE(oem->ylp_test_active))
		return false;
	expires = READ_ONCE(oem->ylp_test_expires);
	if (time_before(jiffies, expires))
		return true;

	WRITE_ONCE(oem->ylp_test_active, false);
	WRITE_ONCE(oem->ylp_test_temp_valid, false);
	WRITE_ONCE(oem->ylp_test_temp_invalid, false);
	WRITE_ONCE(oem->ylp_test_no_cooling, false);
	WRITE_ONCE(oem->ylp_test_power_valid, false);
	WRITE_ONCE(oem->ylp_test_tz_idx, -1);
	dev_warn(battmgr->dev, "YLP guard selftest overrides expired\n");
	return false;
}

static void qcom_battmgr_thermal_work(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr,
						    oem.thermal_work);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	int temp = 0, voltage_uv = 0;
	int ret, ret_t, ret_v, ret_c;
	int target = 0, max, guard_max, ext_target;
	int current_ma = 0;
	u32 power_mw = 0;
	bool ext_dc_off = false;
	bool temp_valid, power_valid = false;
	bool test_active, test_temp_valid = false, test_temp_invalid = false;
	bool test_no_cooling = false, test_power_valid = false;
	int test_tz_idx = -1, test_tz_temp_mc = 0;
	u32 test_power_mw = 0;
	bool cooling_ok, apply_failed = false;

	if (!battmgr->service_up || !oem->ylp_guard_enabled)
		goto reschedule;

	test_active = qcom_battmgr_ylp_test_active(battmgr);
	if (test_active) {
		test_temp_valid = READ_ONCE(oem->ylp_test_temp_valid);
		test_temp_invalid = READ_ONCE(oem->ylp_test_temp_invalid);
		test_no_cooling = READ_ONCE(oem->ylp_test_no_cooling);
		test_power_valid = READ_ONCE(oem->ylp_test_power_valid);
		test_power_mw = READ_ONCE(oem->ylp_test_power_mw);
		test_tz_idx = READ_ONCE(oem->ylp_test_tz_idx);
		test_tz_temp_mc = READ_ONCE(oem->ylp_test_tz_temp_mc);
	}

	/*
	 * If cooling registration failed earlier (e.g. a transient firmware
	 * property read error), retry with a bounded backoff so the software
	 * guard can start applying FCC steps instead of staying degraded.
	 */
	if (!battmgr->cooling_dev && !battmgr->cooling_setup_done &&
	    time_after_eq(jiffies, oem->ylp_cooling_retry)) {
		oem->ylp_cooling_retry = jiffies + msecs_to_jiffies(30000);
		ret = qcom_battmgr_setup_cooling(battmgr);
		if (ret)
			dev_warn_ratelimited(battmgr->dev,
					     "YLP cooling setup retry failed: %d\n",
					     ret);
	}

	mutex_lock(&battmgr->lock);
	if (test_temp_valid) {
		ret_t = 0;
		temp = (int)READ_ONCE(oem->ylp_test_temp_dc);
	} else if (test_temp_invalid) {
		ret_t = -EIO;
	} else {
		ret_t = qcom_battmgr_request_property(battmgr,
						      BATTMGR_BAT_PROPERTY_GET,
						      BATT_TEMP, 0);
		if (!ret_t) {
			temp = (int)battmgr->status.temperature;
			if (temp < YLP_BATT_TEMP_VALID_MIN ||
			    temp > YLP_BATT_TEMP_VALID_MAX)
				ret_t = -ERANGE;
		}
	}
	ret_v = qcom_battmgr_request_property(battmgr,
					      BATTMGR_BAT_PROPERTY_GET,
					      BATT_VOLT_NOW, 0);
	if (!ret_v)
		voltage_uv = battmgr->status.voltage_now;
	ret_c = qcom_battmgr_request_property(battmgr,
					      BATTMGR_BAT_PROPERTY_GET,
					      BATT_CURR_NOW, 0);
	if (!ret_c)
		current_ma = battmgr->status.current_now;
	mutex_unlock(&battmgr->lock);

	temp_valid = ret_t == 0;
	if (!temp_valid)
		temp = 0;
	if (ret_t) {
		if (oem->ylp_temp_fail_streak < 255)
			oem->ylp_temp_fail_streak++;
		dev_warn_ratelimited(battmgr->dev,
				     "YLP thermal guard temp read failed: %d (streak=%u)\n",
				     ret_t, oem->ylp_temp_fail_streak);
	} else {
		oem->ylp_temp_fail_streak = 0;
	}

	if (test_power_valid) {
		power_valid = true;
		power_mw = test_power_mw;
	} else if (!ret_v && !ret_c && voltage_uv > 0) {
		power_valid = true;
		power_mw = current_ma > 0 ?
			(u32)((u64)voltage_uv * current_ma / 1000000ULL) : 0;
	}
	if (power_valid) {
		oem->ylp_power_fail_streak = 0;
		if (!ret_v && !ret_c && voltage_uv > 0) {
			WRITE_ONCE(oem->ylp_last_voltage_uv, voltage_uv);
			WRITE_ONCE(oem->ylp_last_current_ma, current_ma);
		}
		WRITE_ONCE(oem->ylp_last_power_mw, (int)power_mw);
		if (ylp_max_charge_power_mw) {
			u32 recover_mw = ylp_max_charge_power_mw > YLP_POWER_GUARD_HYST_MW ?
					 ylp_max_charge_power_mw - YLP_POWER_GUARD_HYST_MW :
					 ylp_max_charge_power_mw / 2;
			if (!READ_ONCE(oem->ylp_power_guard_off) &&
			    power_mw > ylp_max_charge_power_mw) {
				WRITE_ONCE(oem->ylp_power_guard_off, true);
				oem->ylp_power_guard_trips++;
				dev_warn(battmgr->dev,
					 "YLP power guard %u mW > %u mW: disable SC/HSC\n",
					 power_mw, ylp_max_charge_power_mw);
			} else if (READ_ONCE(oem->ylp_power_guard_off) &&
				   power_mw <= recover_mw) {
				WRITE_ONCE(oem->ylp_power_guard_off, false);
				oem->ylp_power_guard_recovers++;
				dev_info(battmgr->dev,
					 "YLP power guard recovered: %u mW <= %u mW\n",
					 power_mw, recover_mw);
			}
		}
	} else {
		if (oem->ylp_power_fail_streak < 255)
			oem->ylp_power_fail_streak++;
		if (oem->ylp_power_fail_streak >= YLP_POWER_FAIL_MAX_STREAK &&
		    ylp_max_charge_power_mw &&
		    !READ_ONCE(oem->ylp_power_guard_off)) {
			WRITE_ONCE(oem->ylp_power_guard_off, true);
			oem->ylp_power_guard_trips++;
			dev_warn(battmgr->dev,
				 "YLP power guard read failed %u polls: disable SC/HSC\n",
				 oem->ylp_power_fail_streak);
		}
		dev_warn_ratelimited(battmgr->dev,
				     "YLP power guard read failed: v=%d c=%d streak=%u\n",
				     ret_v, ret_c, oem->ylp_power_fail_streak);
	}

	max = battmgr->num_thermal_levels;
	guard_max = max > 0 ? max : 1;
	ext_target = qcom_battmgr_ylp_ext_guard_update(battmgr, guard_max,
						      &ext_dc_off,
						      test_active ? test_tz_idx : -1,
						      test_tz_temp_mc);
	cooling_ok = battmgr->cooling_dev && max > 0 && !test_no_cooling;

	mutex_lock(&battmgr->thermal_lock);
	if (temp_valid) {
		target = qcom_battmgr_ylp_guard_target(temp,
						       battmgr->thermal_guard_state,
						       guard_max);
	} else if (oem->ylp_temp_fail_streak >= 2) {
		/* Sensor invalid for >=2 polls: fail safe to minimum FCC. */
		target = guard_max;
	} else {
		/* Do not clear an existing throttle on the first read error. */
		target = battmgr->thermal_guard_state;
	}
	target = max(target, ext_target);
	if (cooling_ok) {
		int actual = max_t(int, target, battmgr->thermal_core_level);

		if (actual == battmgr->curr_thermal_level)
			ret = 0;
		else
			ret = qcom_battmgr_apply_thermal_level(battmgr, actual);
		if (!ret) {
			if (target != battmgr->thermal_guard_state) {
				int t_abs = temp < 0 ? -temp : temp;

				dev_info(battmgr->dev,
					 "YLP battery guard temp=%s%d.%uC ext_state=%d guard_state=%d/%d state=%d/%d fcc=%u\n",
					 temp < 0 ? "-" : "", t_abs / 10,
					 t_abs % 10, ext_target, target, max,
					 actual, max,
					 READ_ONCE(battmgr->info.charge_ctrl_limit));
			}
			battmgr->thermal_guard_state = target;
		} else {
			oem->ylp_guard_apply_fail++;
			apply_failed = true;
			dev_warn_ratelimited(battmgr->dev,
					     "YLP guard apply state=%d failed: %d\n",
					     actual, ret);
		}
	} else {
		if (target > 0) {
			int t_abs = temp < 0 ? -temp : temp;

			dev_warn_ratelimited(battmgr->dev,
					     "YLP guard temp=%s%d.%uC temp_valid=%u ext_state=%d guard_state=%d/%d (cooling unavailable, dc_force_off=1)\n",
					     temp < 0 ? "-" : "", t_abs / 10,
					     t_abs % 10, temp_valid, ext_target,
					     target, guard_max);
		}
	}
	mutex_unlock(&battmgr->thermal_lock);

	/*
	 * If the FCC step could not be applied (no cooling device, thermal
	 * cooling levels unavailable, or a firmware set failure), disable the
	 * SC/HSC direct-charge path as the conservative fallback.
	 */
	if ((!cooling_ok || apply_failed) && target > 0) {
		if (!cooling_ok)
			oem->ylp_guard_dc_fallback++;
		qcom_battmgr_ylp_dc_guard_update(battmgr,
						 temp_valid ? temp : 0,
						 temp_valid, true);
	} else {
		qcom_battmgr_ylp_dc_guard_update(battmgr,
						 temp_valid ? temp : 0,
						 temp_valid,
						 READ_ONCE(oem->ylp_power_guard_off) ||
						 ext_dc_off);
	}

reschedule:
	/*
	 * Safety polling must keep running during s2idle charging instead of
	 * being frozen.  PMIC GLINK requests are bounded by their own timeouts
	 * and a failed temperature read disables direct charge conservatively.
	 */
	if (battmgr->service_up && oem->ylp_guard_enabled)
		mod_delayed_work(system_unbound_wq, &oem->thermal_work,
				 msecs_to_jiffies(YLP_GUARD_POLL_MS));
}

static ssize_t ylp_batt_diag_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	u64 last_ns, now_ns, age_ms = 0;
	unsigned long expires;
	bool selftest, cooling_ok;
	int guard_max;
	u32 remaining_ms = 0;

	if (!battmgr)
		return -ENODEV;

	expires = READ_ONCE(oem->ylp_test_expires);
	selftest = READ_ONCE(oem->ylp_test_active) &&
		   time_before(jiffies, expires);
	if (selftest)
		remaining_ms = jiffies_to_msecs(expires - jiffies);
	cooling_ok = battmgr->cooling_dev && battmgr->num_thermal_levels > 0;
	guard_max = battmgr->num_thermal_levels > 0 ?
		    battmgr->num_thermal_levels : 1;

	last_ns = atomic64_read(&battmgr->last_notify_ns);
	now_ns = ktime_get_boottime_ns();
	if (last_ns && now_ns > last_ns)
		age_ms = (now_ns - last_ns) / 1000000ULL;

	return sysfs_emit(buf,
		"req_total=%lld req_send_err=%lld req_timeout=%lld req_fw_err=%lld last_req_opcode=%u last_req_err=%d\n"
		"bat_get_total=%lld bat_get_fail=%lld bat_get_timeout=%lld last_bat_prop=%u last_bat_err=%d\n"
		"usb_get_total=%lld usb_get_fail=%lld usb_get_timeout=%lld last_usb_prop=%u last_usb_err=%d\n"
		"wls_get_total=%lld wls_get_fail=%lld wls_get_timeout=%lld last_wls_prop=%u last_wls_err=%d\n"
		"notify_total=%lld notify_bat=%lld notify_usb=%lld notify_wls=%lld notify_unknown=%lld last_notify_id=%u last_notify_age_ms=%llu\n"
		"ps_changed_bat=%lld ps_changed_usb=%lld ps_changed_wls=%lld\n"
		"power_mw=%d max_power_mw=%u power_guard_off=%u last_current_ma=%d last_voltage_uv=%u\n"
		"ext_state=%d ext_dc_off=%u charger_temp=%d usb_port_temp=%d hot_pock_temp=%d wireless_temp=%d\n"
		"ylp_cap_poll=%u cap_events=%u cap_percent=%u cap_charge_counter=%u oem_fresh=%u status_capacity=%u info_last_full=%u\n"
		"guard_state=%d guard_max=%d core_state=%d cooling_ok=%u cooling_levels=%d apply_fail=%u temp_fail_streak=%u power_trips=%u power_recovers=%u power_fail_streak=%u\n"
		"tz_state=%d,%d,%d,%d selftest=%u selftest_ms=%u\n"
		"prop7_ok=%u prop7_fail=%u prop7_streak=%u prop7_fallbacks=%u dc_fallback=%u\n",
		atomic64_read(&battmgr->req_total),
		atomic64_read(&battmgr->req_send_err),
		atomic64_read(&battmgr->req_timeout),
		atomic64_read(&battmgr->req_fw_err),
		(unsigned int)atomic_read(&battmgr->last_req_opcode),
		atomic_read(&battmgr->last_req_err),
		atomic64_read(&battmgr->bat_get_total),
		atomic64_read(&battmgr->bat_get_fail),
		atomic64_read(&battmgr->bat_get_timeout),
		(unsigned int)atomic_read(&battmgr->last_bat_prop),
		atomic_read(&battmgr->last_bat_err),
		atomic64_read(&battmgr->usb_get_total),
		atomic64_read(&battmgr->usb_get_fail),
		atomic64_read(&battmgr->usb_get_timeout),
		(unsigned int)atomic_read(&battmgr->last_usb_prop),
		atomic_read(&battmgr->last_usb_err),
		atomic64_read(&battmgr->wls_get_total),
		atomic64_read(&battmgr->wls_get_fail),
		atomic64_read(&battmgr->wls_get_timeout),
		(unsigned int)atomic_read(&battmgr->last_wls_prop),
		atomic_read(&battmgr->last_wls_err),
		atomic64_read(&battmgr->notify_total),
		atomic64_read(&battmgr->notify_bat),
		atomic64_read(&battmgr->notify_usb),
		atomic64_read(&battmgr->notify_wls),
		atomic64_read(&battmgr->notify_unknown),
		(unsigned int)atomic_read(&battmgr->last_notify_id),
		age_ms,
		atomic64_read(&battmgr->changed_bat),
		atomic64_read(&battmgr->changed_usb),
		atomic64_read(&battmgr->changed_wls),
		READ_ONCE(oem->ylp_last_power_mw),
		ylp_max_charge_power_mw,
		READ_ONCE(oem->ylp_power_guard_off),
		READ_ONCE(oem->ylp_last_current_ma),
		READ_ONCE(oem->ylp_last_voltage_uv),
		READ_ONCE(oem->ylp_ext_guard_state),
		READ_ONCE(oem->ylp_ext_dc_off),
		READ_ONCE(oem->ylp_tz_temp[YLP_TZ_CHARGER]),
		READ_ONCE(oem->ylp_tz_temp[YLP_TZ_USB_PORT]),
		READ_ONCE(oem->ylp_tz_temp[YLP_TZ_HOT_POCK]),
		READ_ONCE(oem->ylp_tz_temp[YLP_TZ_WIRELESS]),
		ylp_capacity_poll,
		READ_ONCE(oem->ylp_cap_events),
		READ_ONCE(oem->ylp_cap_last_percent),
		READ_ONCE(oem->ylp_cap_last_counter),
		READ_ONCE(oem->ylp_status_fresh),
		READ_ONCE(battmgr->status.capacity),
		READ_ONCE(battmgr->info.last_full_capacity),
		battmgr->thermal_guard_state,
		guard_max,
		battmgr->thermal_core_level,
		cooling_ok,
		battmgr->num_thermal_levels,
		oem->ylp_guard_apply_fail,
		oem->ylp_temp_fail_streak,
		oem->ylp_power_guard_trips,
		oem->ylp_power_guard_recovers,
		oem->ylp_power_fail_streak,
		oem->ylp_tz_state[YLP_TZ_CHARGER],
		oem->ylp_tz_state[YLP_TZ_USB_PORT],
		oem->ylp_tz_state[YLP_TZ_HOT_POCK],
		oem->ylp_tz_state[YLP_TZ_WIRELESS],
		selftest,
		remaining_ms,
		oem->ylp_prop7_ok,
		oem->ylp_prop7_fail,
		oem->ylp_prop7_streak,
		oem->ylp_prop7_fallbacks,
		oem->ylp_guard_dc_fallback);
}
static DEVICE_ATTR_RO(ylp_batt_diag);

static ssize_t ylp_guard_selftest_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long expires;
	u32 remaining_ms = 0;
	bool active;

	if (!battmgr || !oem->ylp_guard_enabled)
		return -ENODEV;
	expires = READ_ONCE(oem->ylp_test_expires);
	active = READ_ONCE(oem->ylp_test_active) &&
		 time_before(jiffies, expires);
	if (active)
		remaining_ms = jiffies_to_msecs(expires - jiffies);

	return sysfs_emit(buf,
			  "active=%u remaining_ms=%u temp_valid=%u temp_invalid=%u temp_dc=%d no_cooling=%u power_valid=%u power_mw=%u ext_idx=%d ext_temp_mc=%d\n",
			  active, remaining_ms,
			  READ_ONCE(oem->ylp_test_temp_valid),
			  READ_ONCE(oem->ylp_test_temp_invalid),
			  READ_ONCE(oem->ylp_test_temp_dc),
			  READ_ONCE(oem->ylp_test_no_cooling),
			  READ_ONCE(oem->ylp_test_power_valid),
			  READ_ONCE(oem->ylp_test_power_mw),
			  READ_ONCE(oem->ylp_test_tz_idx),
			  READ_ONCE(oem->ylp_test_tz_temp_mc));
}

static ssize_t ylp_guard_selftest_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	char line[64], *rest, *cmd, *tok;
	s32 sval;
	u32 uval;
	int idx;
	bool active;
	unsigned long expires;

	if (!battmgr || !oem->ylp_guard_enabled)
		return -ENODEV;
	/* Drop any expired overrides before applying a new command. */
	(void)qcom_battmgr_ylp_test_active(battmgr);
	if (!count || count >= sizeof(line))
		return -EINVAL;
	memcpy(line, buf, count);
	line[count] = '\0';
	rest = strim(line);
	cmd = strsep(&rest, " \t");
	if (!cmd || !*cmd)
		return -EINVAL;

	if (!strcmp(cmd, "clear")) {
		WRITE_ONCE(oem->ylp_test_active, false);
		WRITE_ONCE(oem->ylp_test_temp_valid, false);
		WRITE_ONCE(oem->ylp_test_temp_invalid, false);
		WRITE_ONCE(oem->ylp_test_no_cooling, false);
		WRITE_ONCE(oem->ylp_test_power_valid, false);
		WRITE_ONCE(oem->ylp_test_tz_idx, -1);
		dev_info(battmgr->dev, "YLP guard selftest cleared\n");
		goto kick;
	}
	if (!strcmp(cmd, "kick")) {
		/* No state change; just run the guard work immediately. */
	} else if (!strcmp(cmd, "temp")) {
		if (!rest)
			return -EINVAL;
		rest = strim(rest);
		if (!strcmp(rest, "off")) {
			WRITE_ONCE(oem->ylp_test_temp_valid, false);
			WRITE_ONCE(oem->ylp_test_temp_invalid, false);
		} else if (!strcmp(rest, "invalid")) {
			WRITE_ONCE(oem->ylp_test_temp_invalid, true);
			WRITE_ONCE(oem->ylp_test_temp_valid, false);
		} else {
			if (kstrtos32(rest, 10, &sval) ||
			    sval < YLP_BATT_TEMP_VALID_MIN ||
			    sval > YLP_BATT_TEMP_VALID_MAX)
				return -EINVAL;
			WRITE_ONCE(oem->ylp_test_temp_dc, sval);
			WRITE_ONCE(oem->ylp_test_temp_valid, true);
			WRITE_ONCE(oem->ylp_test_temp_invalid, false);
		}
	} else if (!strcmp(cmd, "no_cooling")) {
		bool en;

		if (!rest || kstrtobool(strim(rest), &en))
			return -EINVAL;
		WRITE_ONCE(oem->ylp_test_no_cooling, en);
	} else if (!strcmp(cmd, "power")) {
		if (!rest)
			return -EINVAL;
		rest = strim(rest);
		if (!strcmp(rest, "off")) {
			WRITE_ONCE(oem->ylp_test_power_valid, false);
		} else {
			if (kstrtou32(rest, 10, &uval) || uval > 200000)
				return -EINVAL;
			WRITE_ONCE(oem->ylp_test_power_mw, uval);
			WRITE_ONCE(oem->ylp_test_power_valid, true);
		}
	} else if (!strcmp(cmd, "ext")) {
		if (!rest)
			return -EINVAL;
		rest = strim(rest);
		if (!strcmp(rest, "off")) {
			WRITE_ONCE(oem->ylp_test_tz_idx, -1);
		} else {
			tok = strsep(&rest, " \t");
			if (!tok || kstrtoint(tok, 10, &idx) ||
			    idx < 0 || idx >= YLP_TZ_COUNT || !rest)
				return -EINVAL;
			rest = strim(rest);
			if (kstrtos32(rest, 10, &sval) ||
			    sval < YLP_TZ_TEMP_VALID_MIN ||
			    sval > YLP_TZ_TEMP_VALID_MAX)
				return -EINVAL;
			WRITE_ONCE(oem->ylp_test_tz_idx, (s8)idx);
			WRITE_ONCE(oem->ylp_test_tz_temp_mc, sval);
		}
	} else {
		return -EINVAL;
	}

	active = READ_ONCE(oem->ylp_test_temp_valid) ||
		 READ_ONCE(oem->ylp_test_temp_invalid) ||
		 READ_ONCE(oem->ylp_test_no_cooling) ||
		 READ_ONCE(oem->ylp_test_power_valid) ||
		 READ_ONCE(oem->ylp_test_tz_idx) >= 0;
	WRITE_ONCE(oem->ylp_test_active, active);
	if (active > 0) {
		expires = jiffies + msecs_to_jiffies(YLP_SELFTEST_TIMEOUT_MS);
		WRITE_ONCE(oem->ylp_test_expires, expires);
	}
	dev_info(battmgr->dev,
		 "YLP guard selftest command=%s active=%u temp_valid=%u temp_invalid=%u temp_dc=%d no_cooling=%u power_valid=%u power_mw=%u ext_idx=%d ext_temp_mc=%d\n",
		 cmd, active,
		 READ_ONCE(oem->ylp_test_temp_valid),
		 READ_ONCE(oem->ylp_test_temp_invalid),
		 READ_ONCE(oem->ylp_test_temp_dc),
		 READ_ONCE(oem->ylp_test_no_cooling),
		 READ_ONCE(oem->ylp_test_power_valid),
		 READ_ONCE(oem->ylp_test_power_mw),
		 READ_ONCE(oem->ylp_test_tz_idx),
		 READ_ONCE(oem->ylp_test_tz_temp_mc));
kick:
	if (oem->thermal_work_inited && battmgr->service_up)
		mod_delayed_work(system_unbound_wq, &oem->thermal_work,
				 msecs_to_jiffies(50));
	return count;
}
static DEVICE_ATTR_ADMIN_RW(ylp_guard_selftest);

static struct attribute *qcom_battmgr_ylp_bat_attrs[] = {
	&dev_attr_ylp_batt_diag.attr,
	&dev_attr_ylp_guard_selftest.attr,
	NULL,
};

static const struct attribute_group qcom_battmgr_ylp_bat_group = {
	.attrs = qcom_battmgr_ylp_bat_attrs,
};

static void qcom_battmgr_oem_receive(const void *data, size_t len, void *priv)
{
	struct qcom_battmgr *battmgr = priv;
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	const struct pmic_glink_hdr *hdr = data;
	const __le32 *event = (const __le32 *)(hdr + 1);
	const u8 *payload = (const u8 *)(event + 1);
	unsigned long flags;
	u32 id, slot, payload_len, copy_len;
	bool wls_acc_sched = false;
	int error = 0;

	if (len < sizeof(*hdr))
		return;

	if (le32_to_cpu(hdr->owner) == YLP_OEM_OWNER &&
	    le32_to_cpu(hdr->opcode) == YLP_OEM_NOTIFY) {
		spin_lock_irqsave(&oem->lock, flags);
		oem->notify_raw_count++;
		oem->notify_last_type = le32_to_cpu(hdr->type);
		oem->notify_last_len = len;
		if (len != sizeof(struct qcom_battmgr_oem_notify))
			oem->notify_bad_len++;
		spin_unlock_irqrestore(&oem->lock, flags);

		if (len != sizeof(struct qcom_battmgr_oem_notify))
			return;

		id = le32_to_cpu(*event);
		if (id >= 0x10d)
			return;

		payload_len = len - sizeof(*hdr) - sizeof(*event);
		copy_len = payload_len < YLP_OEM_PAYLOAD_SIZE ?
			payload_len : YLP_OEM_PAYLOAD_SIZE;

		spin_lock_irqsave(&oem->lock, flags);
		if (oem->up) {
			slot = oem->event_count % YLP_OEM_EVENT_HISTORY;
			oem->events[slot].ns = ktime_get_boottime_ns();
			oem->events[slot].id = id;
			oem->events[slot].size = copy_len;
			memcpy(oem->events[slot].data, payload, copy_len);
			oem->event_count++;
			if (id == 0x16) {
				oem->last_16_size = copy_len;
				memcpy(oem->last_16, payload, copy_len);
			}
			if (id == 0x42) {
				oem->last_42_size = copy_len;
				memcpy(oem->last_42, payload, copy_len);
			}
			switch (id) {
			case 0x10a: {
				u32 idx;

				if (copy_len < 4)
					break;
				idx = get_unaligned_le32(payload);
				if (idx < ARRAY_SIZE(oem->wls_cfg_acked))
					oem->wls_cfg_acked[idx] = true;
				break;
			}
			case 0x28:
				if (copy_len >= 4) {
					u32 st = get_unaligned_le32(payload);

					oem->wls_tx_status = st;
					oem->wls_aux_tx_status = st;
				}
				break;
			case 0x33:
				if (copy_len >= 4)
					oem->wls_prx = get_unaligned_le32(payload);
				break;
			case 0x34:
				if (copy_len >= 4)
					oem->wls_rx_type = get_unaligned_le32(payload);
				break;
			case 0x53: {
				size_t l = min_t(size_t, copy_len,
						 sizeof(oem->wls_acc_payload) - 1);

				memcpy(oem->wls_acc_payload, payload, l);
				oem->wls_acc_payload[l] = '\0';
				wls_acc_sched = true;
				break;
			}
			default:
				break;
			}
		}
		spin_unlock_irqrestore(&oem->lock, flags);
		if (wls_acc_sched)
			schedule_work(&oem->wls_acc_work);
		return;
	}

	spin_lock_irqsave(&oem->lock, flags);
	if (!oem->pending ||
	    le32_to_cpu(hdr->owner) != YLP_OEM_OWNER)
		goto out;

	if (le32_to_cpu(hdr->type) != PMIC_GLINK_REQ_RESP ||
	    le32_to_cpu(hdr->opcode) != oem->opcode) {
		error = -EPROTO;
	} else if (oem->opcode == YLP_OEM_SET ||
		   oem->opcode == YLP_OEM_UPDATE_CONFIG) {
		const struct qcom_battmgr_oem_set_reply *r = data;

		if (len != sizeof(*r))
			error = -EPROTO;
		else if (le32_to_cpu(r->status))
			error = -EREMOTEIO;
	} else if (oem->opcode == YLP_OEM_GET) {
		const struct qcom_battmgr_oem_get_reply *r = data;
		u32 reply_size;

		if (len != sizeof(*r) ||
		    le32_to_cpu(r->property) != oem->property) {
			error = -EPROTO;
		} else {
			reply_size = le32_to_cpu(r->actual_size);
			if (reply_size > sizeof(oem->reply)) {
				error = -EPROTO;
			} else {
				oem->reply_size = reply_size;
				memcpy(oem->reply, r->data, reply_size);
			}
		}
	} else {
		error = -EPROTO;
	}

	if (error == -EPROTO)
		oem->faulted = true;
	oem->error = error;
	oem->pending = false;
	complete(&oem->ack);
out:
	spin_unlock_irqrestore(&oem->lock, flags);
}

static bool qcom_battmgr_oem_retryable(int ret)
{
	return ret == -EBUSY || ret == -EAGAIN || ret == -ETIMEDOUT;
}

/*
 * One OEM request/reply transaction. The caller holds oem_transaction.
 * "submitted" only becomes true after pmic_glink_send_session() accepted
 * the frame, so a failed send can be retried without retiring the link.
 * A submitted request that times out retires the session until the
 * PMIC GLINK service transitions again, preventing a late reply from
 * completing the next request.
 */
static int qcom_battmgr_oem_exchange(struct qcom_battmgr *battmgr, u32 session,
				     const void *frame, size_t len,
				     u32 opcode, u32 property,
				     bool *submitted)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long flags;
	int ret, i;

	lockdep_assert_held(&oem->transaction);
	if (submitted)
		*submitted = false;

	spin_lock_irqsave(&oem->lock, flags);
	if (!oem->up || oem->faulted ||
	    oem->retired) {
		spin_unlock_irqrestore(&oem->lock, flags);
		return -ENOTCONN;
	}
	if (pmic_glink_session(oem->client) != session) {
		spin_unlock_irqrestore(&oem->lock, flags);
		return -ENODATA;
	}
	reinit_completion(&oem->ack);
	oem->opcode = opcode;
	oem->property = property;
	oem->reply_size = 0;
	oem->error = -EINPROGRESS;
	oem->pending = true;
	spin_unlock_irqrestore(&oem->lock, flags);

	ret = -EBUSY;
	for (i = 0; i < 3; i++) {
		ret = pmic_glink_send_session(oem->client, session,
					      frame, len);
		if (ret != -EBUSY && ret != -EAGAIN)
			break;
		msleep(20);
	}
	if (ret) {
		spin_lock_irqsave(&oem->lock, flags);
		oem->pending = false;
		spin_unlock_irqrestore(&oem->lock, flags);
		return ret;
	}
	if (submitted)
		*submitted = true;

	if (!wait_for_completion_timeout(&oem->ack, HZ))
		ret = -ETIMEDOUT;

	spin_lock_irqsave(&oem->lock, flags);
	if (!oem->up ||
	    pmic_glink_session(oem->client) != session) {
		oem->pending = false;
		ret = -ENOTCONN;
	} else if (ret) {
		oem->pending = false;
		oem->retired = true;
	} else {
		ret = oem->error;
	}
	spin_unlock_irqrestore(&oem->lock, flags);

	return ret;
}

static int qcom_battmgr_oem_send_notify(struct qcom_battmgr *battmgr, u32 session,
					u32 event)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	struct qcom_battmgr_oem_notify frame = {
		.hdr.owner = cpu_to_le32(YLP_OEM_OWNER),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(YLP_OEM_NOTIFY),
		.event = cpu_to_le32(event),
	};
	int ret, i;

	for (i = 0; i < 3; i++) {
		ret = pmic_glink_send_session(oem->client, session,
					      &frame, sizeof(frame));
		if (ret != -EBUSY && ret != -EAGAIN)
			break;
		msleep(20);
	}

	return ret;
}

static int qcom_battmgr_oem_set_u32(struct qcom_battmgr *battmgr, u32 session,
				    u32 property, u32 value, bool *submitted)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	struct qcom_battmgr_oem_set_request req = {
		.hdr.owner = cpu_to_le32(YLP_OEM_OWNER),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(YLP_OEM_SET),
		.property = cpu_to_le32(property),
		.data = { [0] = cpu_to_le32(value) },
		.size = cpu_to_le32(sizeof(__le32)),
	};

	guard(mutex)(&oem->transaction);
	return qcom_battmgr_oem_exchange(battmgr, session, &req, sizeof(req),
					 YLP_OEM_SET, property, submitted);
}

static int qcom_battmgr_oem_set_u64(struct qcom_battmgr *battmgr, u32 session,
				    u32 property, u64 value, bool *submitted)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	struct qcom_battmgr_oem_set_request req = {
		.hdr.owner = cpu_to_le32(YLP_OEM_OWNER),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(YLP_OEM_SET),
		.property = cpu_to_le32(property),
		.size = cpu_to_le32(sizeof(value)),
	};

	memcpy(req.data, &value, sizeof(value));
	guard(mutex)(&oem->transaction);
	return qcom_battmgr_oem_exchange(battmgr, session, &req, sizeof(req),
					 YLP_OEM_SET, property, submitted);
}

static void qcom_battmgr_ylp_dc_guard_update(struct qcom_battmgr *battmgr,
					     int temp, bool valid, bool force_off)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	static const u32 props[] = {
		YLP_DC_GUARD_SC_ENABLE,
		YLP_DC_GUARD_HSC_ENABLE,
	};
	unsigned long flags;
	bool disable, enable, off;
	u32 session;
	size_t i;
	int ret = 0;

	guard(mutex)(&oem->policy_lock);
	if (!oem->dc_guard_enabled || !oem->client ||
	    !oem->sync_enabled)
		return;

	disable = !valid || qcom_battmgr_ylp_dc_temp_disable(temp) || force_off;
	enable = valid && qcom_battmgr_ylp_dc_temp_allowed(temp) && !force_off;

	spin_lock_irqsave(&oem->lock, flags);
	oem->dc_guard_temp = valid ? temp : -1;
	if (!oem->up || oem->faulted || oem->retired) {
		spin_unlock_irqrestore(&oem->lock, flags);
		return;
	}
	off = oem->dc_guard_off;
	spin_unlock_irqrestore(&oem->lock, flags);

	if (disable) {
		if (off)
			return;
		off = true;
	} else if (enable) {
		if (!off)
			return;
		off = false;
	} else {
		return;
	}

	session = pmic_glink_session(oem->client);
	for (i = 0; i < ARRAY_SIZE(props); i++) {
		ret = qcom_battmgr_oem_set_u32(battmgr, session, props[i],
					       off ? 0 : 1, NULL);
		if (ret)
			break;
	}
	if (ret) {
		dev_warn_ratelimited(battmgr->dev,
				     "YLP DC guard failed to %s SC/HSC: %d\n",
				     off ? "disable" : "enable", ret);
		return;
	}

	spin_lock_irqsave(&oem->lock, flags);
	if (oem->up)
		oem->dc_guard_off = off;
	spin_unlock_irqrestore(&oem->lock, flags);
	dev_info(battmgr->dev,
		 "YLP DC guard temp=%d power_off=%u %s SC/HSC\n",
		 valid ? temp : -1, force_off, off ? "disabled" : "enabled");
}

static int qcom_battmgr_oem_update_config(struct qcom_battmgr *battmgr,
					 u32 session, u32 config_id,
					 const void *data, u32 size,
					 bool *submitted)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	struct qcom_battmgr_oem_config_request *req;
	int ret;

	if (!size || size > YLP_OEM_MAX_CONFIG_SIZE)
		return -EINVAL;

	req = kzalloc_obj(*req, GFP_KERNEL);
	if (!req)
		return -ENOMEM;

	req->hdr.owner = cpu_to_le32(YLP_OEM_OWNER);
	req->hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP);
	req->hdr.opcode = cpu_to_le32(YLP_OEM_UPDATE_CONFIG);
	req->config_id = cpu_to_le32(config_id);
	memcpy(req->data, data, size);
	req->size = cpu_to_le32(size);

	guard(mutex)(&oem->transaction);
	ret = qcom_battmgr_oem_exchange(battmgr, session, req, sizeof(*req),
					YLP_OEM_UPDATE_CONFIG, config_id,
					submitted);
	kfree(req);
	return ret;
}

static int qcom_battmgr_oem_sync_thermal(struct qcom_battmgr *battmgr,
					  u32 session)
{
	static const u8 thermal_basic[4] = { 0x00, 0x00, 0x01, 0x00 };
	u8 *chan, *buf;
	u32 sync_cnt = 1;
	size_t i;
	int ret;

	chan = kzalloc(13064, GFP_KERNEL);
	buf = kzalloc(7020, GFP_KERNEL);
	if (!chan || !buf) {
		ret = -ENOMEM;
		goto out_free;
	}

	for (i = 0; i < YLP_THERMAL_CONFIG_RECORDS; i++) {
		const u8 *rec = ylp_thermal_config_writes[i];
		s16 ch = (s16)get_unaligned_le16(rec);
		u16 state = get_unaligned_le16(rec + 2);
		u16 has_temp = get_unaligned_le16(rec + 0x14);
		u16 has_mpc = get_unaligned_le16(rec + 0x16);
		u32 ch32 = (u32)(s32)ch;

		if (ch || state > 10) {
			ret = -EINVAL;
			goto out_free;
		}
		/* MPC tables only have room for states 0..9 in the 13064 B block. */
		if (has_mpc && state > 9) {
			ret = -EINVAL;
			goto out_free;
		}
		memcpy(chan, &ch32, sizeof(ch32));
		{
			u16 ch16 = (u16)ch;

			memcpy(chan + 8, &ch16, sizeof(ch16));
		}
		memcpy(chan + 0x0a + state * 16, rec + 4, 16);
		chan[0xea + state] = (u8)has_temp;
		chan[0xf8 + state] = (u8)has_mpc;
		if (has_temp)
			memcpy(chan + 0x106 + state * 0x2c0, rec + 0x18,
			       0x2c0);
		if (has_mpc)
			memcpy(chan + 0x1c88 + state * 0x240, rec + 0x2d8,
			       0x240);
	}

	/* Stock adsp_dts sends config 17 from its default zeroed buffer. */
	ret = qcom_battmgr_oem_update_config(battmgr, session, 17, buf, 2892, NULL);
	if (ret)
		goto out_free;

	ret = qcom_battmgr_oem_update_config(battmgr, session, 15,
					      thermal_basic, sizeof(thermal_basic),
					      NULL);
	if (ret)
		goto out_free;

	memset(buf, 0, 7020);
	put_unaligned_le32(sync_cnt, buf + 0x00);
	put_unaligned_le32(0, buf + 0x04);
	put_unaligned_le32(2, buf + 0x08);
	put_unaligned_le32(13064, buf + 0x0c);
	put_unaligned_le32(7000, buf + 0x10);
	memcpy(buf + 0x14, chan, 7000);
	ret = qcom_battmgr_oem_update_config(battmgr, session, 16, buf, 7020, NULL);
	if (ret)
		goto out_free;

	msleep(600);

	memset(buf, 0, 7020);
	put_unaligned_le32(sync_cnt, buf + 0x00);
	put_unaligned_le32(1, buf + 0x04);
	put_unaligned_le32(2, buf + 0x08);
	put_unaligned_le32(13064, buf + 0x0c);
	put_unaligned_le32(6064, buf + 0x10);
	memcpy(buf + 0x14, chan + 7000, 6064);
	ret = qcom_battmgr_oem_update_config(battmgr, session, 16, buf, 7020, NULL);
	if (ret)
		goto out_free;

out_free:
	kfree(buf);
	kfree(chan);
	return ret;
}

static int qcom_battmgr_oem_get_prop(struct qcom_battmgr *battmgr, u32 session,
				     u32 property, u32 size, u8 *out,
				     u32 *out_size)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	struct qcom_battmgr_oem_get_request req = {
		.hdr.owner = cpu_to_le32(YLP_OEM_OWNER),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(YLP_OEM_GET),
		.property = cpu_to_le32(property),
		.size = cpu_to_le32(size),
	};
	unsigned long flags;
	u32 reply_size;
	int ret;

	if (size > sizeof(oem->reply))
		return -EINVAL;

	guard(mutex)(&oem->transaction);
	ret = qcom_battmgr_oem_exchange(battmgr, session, &req, sizeof(req),
					YLP_OEM_GET, property, NULL);
	if (ret)
		return ret;

	spin_lock_irqsave(&oem->lock, flags);
	reply_size = oem->reply_size;
	if (!oem->up || reply_size > size) {
		ret = oem->up ? -EPROTO : -ENOTCONN;
	} else {
		memcpy(out, oem->reply, reply_size);
		*out_size = reply_size;
	}
	spin_unlock_irqrestore(&oem->lock, flags);

	return ret;
}

/* YLP-W00 wireless TX (Magic-Pencil 3 reverse wireless charging). */
struct ylp_wls_config_desc {
	u32 id;
	u32 table_idx;
	bool need_ack;
	const u8 *data;
	u32 size;
};

static const struct ylp_wls_config_desc ylp_wls_configs[] = {
	{ 24, 11, true, ylp_wls_priority_config, sizeof(ylp_wls_priority_config) },
	{ 25, 12, true, ylp_wls_psy_config, sizeof(ylp_wls_psy_config) },
	{ 50, 17, true, ylp_wls_acc_tx_config, sizeof(ylp_wls_acc_tx_config) },
	{ 51, 29, true, ylp_wls_cps8601_tx_config, sizeof(ylp_wls_cps8601_tx_config) },
	{ 52, 30, true, ylp_wls_mt5806_tx_config, sizeof(ylp_wls_mt5806_tx_config) },
	{ 54, 36, false, ylp_wls_reverse_charge_config,
	  sizeof(ylp_wls_reverse_charge_config) },
};

static const char *qcom_battmgr_wls_acc_state(int state)
{
	switch (state) {
	case 0: return "DISCONNECTED";
	case 1: return "CONNECTED";
	case 2: return "PING_SUCC";
	case 3: return "PING_ERR";
	case 4: return "PING_TIMEOUT";
	default: return "UNKNOWN";
	}
}

static void qcom_battmgr_wls_acc_work(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(work, struct qcom_battmgr,
						    oem.wls_acc_work);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	char t0[24], t1[24], t2[40], t3[24], t4[16], t5[16], t6[16];
	char env0[64], env1[64], env2[96], env3[64], env4[64], env5[64], env6[64];
	char payload[512], *envp[8];
	unsigned long flags;
	int state, n, rc;

	if (!oem->wls_monitor_dev)
		return;
	spin_lock_irqsave(&oem->lock, flags);
	memcpy(payload, oem->wls_acc_payload, sizeof(payload));
	spin_unlock_irqrestore(&oem->lock, flags);
	payload[sizeof(payload) - 1] = '\0';

	n = sscanf(payload, "%23s %23s %39s %23s %15s %15s %15s",
		   t0, t1, t2, t3, t4, t5, t6);
	if (n < 7) {
		dev_warn(battmgr->dev, "YLP WLS acc payload parse failed n=%d raw=%s\n",
			 n, payload);
		return;
	}
	if (kstrtoint(t1, 10, &state))
		state = -1;
	snprintf(env0, sizeof(env0), "DEVICENO=%s", t0);
	snprintf(env1, sizeof(env1), "DEVICESTATE=%s", qcom_battmgr_wls_acc_state(state));
	snprintf(env2, sizeof(env2), "DEVICEMAC=%s", t2);
	snprintf(env3, sizeof(env3), "DEVICEMODELID=%s", t3);
	snprintf(env4, sizeof(env4), "DEVICESUBMODELID=%s", t4);
	snprintf(env5, sizeof(env5), "DEVICEVERSION=%s", t5);
	snprintf(env6, sizeof(env6), "DEVICEBUSINESS=%s", t6);
	envp[0] = env0;
	envp[1] = env1;
	envp[2] = env2;
	envp[3] = env3;
	envp[4] = env4;
	envp[5] = env5;
	envp[6] = env6;
	envp[7] = NULL;
	dev_info(battmgr->dev, "YLP WLS acc devno=%s state=%s mac=%s model=%s sub=%s ver=%s biz=%s\n",
		 t0, qcom_battmgr_wls_acc_state(state), t2, t3, t4, t5, t6);
	rc = kobject_uevent_env(&oem->wls_monitor_dev->kobj, KOBJ_CHANGE, envp);
	if (rc)
		dev_warn(battmgr->dev, "YLP WLS acc uevent failed: %d\n", rc);
}

static void qcom_battmgr_wls_config_work(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr,
						    oem.wls_config_work);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long flags;
	bool retry_only, up, all_acked = true;
	u32 session, tries;
	size_t i;
	int ret;

	spin_lock_irqsave(&oem->lock, flags);
	up = oem->enabled && oem->up &&
		!oem->faulted && !oem->retired &&
		oem->module_up_sent;
	retry_only = oem->wls_cfg_retry_count > 0;
	oem->wls_cfg_retry_count++;
	spin_unlock_irqrestore(&oem->lock, flags);
	if (!up)
		return;
	if (!retry_only)
		dev_info(battmgr->dev, "YLP WLS sending wireless configs\n");

	session = pmic_glink_session(oem->client);
	for (i = 0; i < ARRAY_SIZE(ylp_wls_configs); i++) {
		const struct ylp_wls_config_desc *cfg = &ylp_wls_configs[i];
		bool acked;

		if (retry_only && !cfg->need_ack)
			continue;
		spin_lock_irqsave(&oem->lock, flags);
		acked = cfg->table_idx < ARRAY_SIZE(oem->wls_cfg_acked) &&
			oem->wls_cfg_acked[cfg->table_idx];
		spin_unlock_irqrestore(&oem->lock, flags);
		if (retry_only && acked)
			continue;

		ret = qcom_battmgr_oem_update_config(battmgr, session, cfg->id,
						     cfg->data, cfg->size, NULL);
		if (ret) {
			dev_warn_ratelimited(battmgr->dev,
					     "YLP WLS config %u failed: %d\n",
					     cfg->id, ret);
		} else if (!retry_only || cfg->id == 51 || cfg->id == 52) {
			dev_info(battmgr->dev, "YLP WLS config %u sent\n", cfg->id);
		}
	}

	spin_lock_irqsave(&oem->lock, flags);
	for (i = 0; i < ARRAY_SIZE(ylp_wls_configs); i++) {
		const struct ylp_wls_config_desc *cfg = &ylp_wls_configs[i];

		if (!cfg->need_ack)
			continue;
		if (!oem->wls_cfg_acked[cfg->table_idx])
			all_acked = false;
	}
	tries = oem->wls_cfg_retry_count;
	spin_unlock_irqrestore(&oem->lock, flags);

	if (all_acked) {
		dev_info(battmgr->dev, "YLP WLS all wireless configs acked\n");
		return;
	}
	if (tries < 20) {
		mod_delayed_work(system_freezable_wq, &oem->wls_config_work,
				 msecs_to_jiffies(2500));
	} else {
		dev_warn(battmgr->dev, "YLP WLS wireless config retry limit reached\n");
	}
}

static int qcom_battmgr_wls_get_prop(struct qcom_battmgr *battmgr, u32 property,
				     void *out, u32 size)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	u32 reply_size = 0;

	if (!oem->client || !oem->wls_probe_ok)
		return -ENODEV;
	memset(out, 0, size);
	return qcom_battmgr_oem_get_prop(battmgr,
					 pmic_glink_session(oem->client),
					 property, size, out, &reply_size);
}

static int qcom_battmgr_wls_set_prop(struct qcom_battmgr *battmgr, u32 property,
				     u64 value)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;

	if (!oem->client || !oem->wls_probe_ok)
		return -ENODEV;
	return qcom_battmgr_oem_set_u64(battmgr,
					pmic_glink_session(oem->client),
					property, value, NULL);
}

#define YLP_WLS_ATTR_RO(_pfx, _name, _prop, _size)			\
static ssize_t _pfx##_##_name##_show(struct device *dev,		\
				     struct device_attribute *attr,	\
				     char *buf)				\
{									\
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);		\
	u8 raw[16];							\
	u32 val = 0;							\
	qcom_battmgr_wls_get_prop(battmgr, _prop, raw, _size);		\
	if ((_size) == 2)						\
		val = get_unaligned_le16(raw);				\
	else if ((_size) == 4)						\
		val = get_unaligned_le32(raw);				\
	return sysfs_emit(buf, "%u\n", val);				\
}									\
static struct device_attribute dev_attr_##_pfx##_##_name =		\
	__ATTR(_name, 0444, _pfx##_##_name##_show, NULL)

#define YLP_WLS_ATTR_RW_U64(_pfx, _name, _getprop, _getsize, _setprop, _base) \
static ssize_t _pfx##_##_name##_show(struct device *dev,		\
				     struct device_attribute *attr,	\
				     char *buf)				\
{									\
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);		\
	u8 raw[16];							\
	u32 val = 0;							\
	qcom_battmgr_wls_get_prop(battmgr, _getprop, raw, _getsize);	\
	if ((_getsize) == 2)						\
		val = get_unaligned_le16(raw);				\
	else if ((_getsize) == 4)					\
		val = get_unaligned_le32(raw);				\
	return sysfs_emit(buf, "%u\n", val);				\
}									\
static ssize_t _pfx##_##_name##_store(struct device *dev,		\
				      struct device_attribute *attr,	\
				      const char *buf, size_t count)	\
{									\
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);		\
	long long val;							\
	int ret;							\
	if (kstrtoll(buf, _base, &val))					\
		return -EINVAL;						\
	ret = qcom_battmgr_wls_set_prop(battmgr, _setprop, (u64)val);	\
	if (ret)							\
		dev_warn_ratelimited(battmgr->dev,			\
				     "YLP WLS set prop %#x failed: %d\n", \
				     _setprop, ret);			\
	return count;							\
}									\
static struct device_attribute dev_attr_##_pfx##_##_name =		\
	__ATTR(_name, 0644, _pfx##_##_name##_show, _pfx##_##_name##_store)

static ssize_t ylp_wtx_tx_open_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	u32 val = 0;

	qcom_battmgr_wls_get_prop(battmgr, 0x500, &val, sizeof(val));
	return sysfs_emit(buf, "%u\n", val);
}

static ssize_t ylp_wtx_tx_open_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	long long val;
	unsigned long flags;
	int ret;

	if (kstrtoll(buf, 10, &val))
		return -EINVAL;
	if (val) {
		spin_lock_irqsave(&oem->lock, flags);
		oem->wls_tx_status = 0;
		oem->wls_prx = 0;
		oem->wls_rx_type = 0;
		spin_unlock_irqrestore(&oem->lock, flags);
	}
	ret = qcom_battmgr_wls_set_prop(battmgr, 0x500, (u64)val);
	dev_info(battmgr->dev, "YLP WLS tx_open val=%lld rc=%d\n", val, ret);
	return count;
}

static struct device_attribute dev_attr_ylp_wtx_tx_open =
	__ATTR(tx_open, 0644, ylp_wtx_tx_open_show, ylp_wtx_tx_open_store);

static ssize_t ylp_wtx_tx_status_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;

	return sysfs_emit(buf, "%u\n", READ_ONCE(oem->wls_tx_status));
}

static struct device_attribute dev_attr_ylp_wtx_tx_status =
	__ATTR(tx_status, 0444, ylp_wtx_tx_status_show, NULL);

YLP_WLS_ATTR_RO(ylp_wtx, tx_iin_avg, 0x502, 4);
YLP_WLS_ATTR_RW_U64(ylp_wtx, dping_freq, 0x503, 2, 0x503, 10);
YLP_WLS_ATTR_RW_U64(ylp_wtx, dping_interval, 0x504, 2, 0x504, 10);
YLP_WLS_ATTR_RW_U64(ylp_wtx, max_fop, 0x505, 2, 0x505, 10);
YLP_WLS_ATTR_RW_U64(ylp_wtx, min_fop, 0x506, 2, 0x506, 10);
YLP_WLS_ATTR_RO(ylp_wtx, tx_fop, 0x507, 2);
YLP_WLS_ATTR_RO(ylp_wtx, tx_handshake, 0x508, 4);

static ssize_t ylp_wtx_stub_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "\n");
}

static ssize_t ylp_wtx_accept_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	return count;
}

static struct device_attribute dev_attr_ylp_wtx_log_interval =
	__ATTR(log_interval, 0644, ylp_wtx_stub_show, ylp_wtx_accept_store);
static struct device_attribute dev_attr_ylp_wtx_q_vals =
	__ATTR(q_vals, 0644, ylp_wtx_stub_show, NULL);

static ssize_t ylp_wtx_prx_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;

	return sysfs_emit(buf, "%u\n", READ_ONCE(oem->wls_prx));
}

static struct device_attribute dev_attr_ylp_wtx_prx =
	__ATTR(prx, 0444, ylp_wtx_prx_show, NULL);

static ssize_t ylp_wtx_rx_product_type_show(struct device *dev,
					    struct device_attribute *attr,
					    char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;

	return sysfs_emit(buf, "%u\n", READ_ONCE(oem->wls_rx_type));
}

static struct device_attribute dev_attr_ylp_wtx_rx_product_type =
	__ATTR(rx_product_type, 0444, ylp_wtx_rx_product_type_show, NULL);

static ssize_t ylp_wtx_kp_power_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;

	return sysfs_emit(buf, "%x\n", READ_ONCE(oem->wls_kp_power));
}

static ssize_t ylp_wtx_kp_power_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long long val;
	int ret;

	if (kstrtoull(buf, 16, &val))
		return -EINVAL;
	if (val > U32_MAX)
		return -EINVAL;
	WRITE_ONCE(oem->wls_kp_power, (u32)val);
	ret = qcom_battmgr_wls_set_prop(battmgr, 0x538, val);
	dev_info(battmgr->dev, "YLP WLS kp_power val=%#llx rc=%d\n", val, ret);
	return count;
}

static struct device_attribute dev_attr_ylp_wtx_kp_power =
	__ATTR(kp_power, 0644, ylp_wtx_kp_power_show, ylp_wtx_kp_power_store);

static ssize_t ylp_wtx_kp_attach_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;

	return sysfs_emit(buf, "%u\n", READ_ONCE(oem->wls_kp_attach));
}

static ssize_t ylp_wtx_kp_attach_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long long val;
	int ret;

	if (kstrtoull(buf, 10, &val) || val > U32_MAX)
		return -EINVAL;
	WRITE_ONCE(oem->wls_kp_attach, (u32)val);
	ret = qcom_battmgr_wls_set_prop(battmgr, 0x537, val);
	if (ret)
		dev_warn_ratelimited(battmgr->dev,
				     "YLP WLS kp_attach failed: %d\n", ret);
	return count;
}

static struct device_attribute dev_attr_ylp_wtx_kp_attach =
	__ATTR(kp_attach, 0644, ylp_wtx_kp_attach_show, ylp_wtx_kp_attach_store);

YLP_WLS_ATTR_RW_U64(ylp_wtx, q_cali, 0x541, 2, 0x541, 10);
YLP_WLS_ATTR_RO(ylp_wtx, q_cali_result, 0x542, 2);
YLP_WLS_ATTR_RW_U64(ylp_wtx, q_scan, 0x544, 2, 0x544, 10);
YLP_WLS_ATTR_RO(ylp_wtx, q_scan_support, 0x545, 2);

static ssize_t ylp_wtx_q_cali_value_show(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	u8 raw[16];

	qcom_battmgr_wls_get_prop(battmgr, 0x543, raw, sizeof(raw));
	return sysfs_emit(buf, "%u %u %u %u\n",
			  get_unaligned_le32(raw), get_unaligned_le32(raw + 4),
			  get_unaligned_le32(raw + 8), get_unaligned_le32(raw + 12));
}

static struct device_attribute dev_attr_ylp_wtx_q_cali_value =
	__ATTR(q_cali_value, 0444, ylp_wtx_q_cali_value_show, NULL);
static struct device_attribute dev_attr_ylp_wtx_pwr_info =
	__ATTR(pwr_info, 0444, ylp_wtx_stub_show, NULL);
static struct device_attribute dev_attr_ylp_wtx_off_chg_info =
	__ATTR(off_chg_info, 0444, ylp_wtx_stub_show, NULL);
static struct device_attribute dev_attr_ylp_wtx_qval =
	__ATTR(qval, 0444, ylp_wtx_stub_show, NULL);

static struct attribute *ylp_wtx_attrs[] = {
	&dev_attr_ylp_wtx_tx_open.attr,
	&dev_attr_ylp_wtx_tx_status.attr,
	&dev_attr_ylp_wtx_tx_iin_avg.attr,
	&dev_attr_ylp_wtx_dping_freq.attr,
	&dev_attr_ylp_wtx_dping_interval.attr,
	&dev_attr_ylp_wtx_max_fop.attr,
	&dev_attr_ylp_wtx_min_fop.attr,
	&dev_attr_ylp_wtx_tx_fop.attr,
	&dev_attr_ylp_wtx_tx_handshake.attr,
	&dev_attr_ylp_wtx_log_interval.attr,
	&dev_attr_ylp_wtx_q_vals.attr,
	&dev_attr_ylp_wtx_prx.attr,
	&dev_attr_ylp_wtx_rx_product_type.attr,
	&dev_attr_ylp_wtx_kp_power.attr,
	&dev_attr_ylp_wtx_kp_attach.attr,
	&dev_attr_ylp_wtx_q_cali.attr,
	&dev_attr_ylp_wtx_q_cali_result.attr,
	&dev_attr_ylp_wtx_q_cali_value.attr,
	&dev_attr_ylp_wtx_q_scan.attr,
	&dev_attr_ylp_wtx_q_scan_support.attr,
	&dev_attr_ylp_wtx_pwr_info.attr,
	&dev_attr_ylp_wtx_off_chg_info.attr,
	&dev_attr_ylp_wtx_qval.attr,
	NULL,
};

static const struct attribute_group ylp_wtx_group = { .attrs = ylp_wtx_attrs };

static ssize_t ylp_waux_tx_open_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	u32 val = 0;

	qcom_battmgr_wls_get_prop(battmgr, 0x539, &val, sizeof(val));
	return sysfs_emit(buf, "%u\n", val);
}

static ssize_t ylp_waux_tx_open_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	long long val;
	int ret;

	if (kstrtoll(buf, 10, &val))
		return -EINVAL;
	ret = qcom_battmgr_wls_set_prop(battmgr, 0x539, (u64)val);
	dev_info(battmgr->dev, "YLP WLS aux tx_open val=%lld rc=%d\n", val, ret);
	return count;
}

static struct device_attribute dev_attr_ylp_waux_tx_open =
	__ATTR(tx_open, 0644, ylp_waux_tx_open_show, ylp_waux_tx_open_store);

static ssize_t ylp_waux_tx_status_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;

	return sysfs_emit(buf, "%u\n", READ_ONCE(oem->wls_aux_tx_status));
}

static struct device_attribute dev_attr_ylp_waux_tx_status =
	__ATTR(tx_status, 0444, ylp_waux_tx_status_show, NULL);
YLP_WLS_ATTR_RO(ylp_waux, tx_iin_avg, 0x502, 4);

static struct attribute *ylp_waux_attrs[] = {
	&dev_attr_ylp_waux_tx_open.attr,
	&dev_attr_ylp_waux_tx_status.attr,
	&dev_attr_ylp_waux_tx_iin_avg.attr,
	NULL,
};

static const struct attribute_group ylp_waux_group = { .attrs = ylp_waux_attrs };

static void qcom_battmgr_wls_cleanup(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;

	if (oem->wls_monitor_dev) {
		device_destroy(oem->wls_acc_class, oem->wls_monitor_dev->devt);
		oem->wls_monitor_dev = NULL;
	}
	if (oem->wls_acc_class) {
		class_destroy(oem->wls_acc_class);
		oem->wls_acc_class = NULL;
	}
	if (oem->wls_wtx_dev) {
		sysfs_remove_group(&oem->wls_wtx_dev->kobj, &ylp_wtx_group);
		device_destroy(oem->wls_hw_power_class, oem->wls_wtx_dev->devt);
		oem->wls_wtx_dev = NULL;
	}
	if (oem->wls_waux_dev) {
		sysfs_remove_group(&oem->wls_waux_dev->kobj, &ylp_waux_group);
		device_destroy(oem->wls_hw_power_class, oem->wls_waux_dev->devt);
		oem->wls_waux_dev = NULL;
	}
	if (oem->wls_charger_dev) {
		device_destroy(oem->wls_hw_power_class, oem->wls_charger_dev->devt);
		oem->wls_charger_dev = NULL;
	}
	if (oem->wls_hw_power_class) {
		class_destroy(oem->wls_hw_power_class);
		oem->wls_hw_power_class = NULL;
	}
	oem->wls_probe_ok = false;
}

static void qcom_battmgr_wls_cleanup_action(void *data)
{
	qcom_battmgr_wls_cleanup(data);
}

static int qcom_battmgr_wls_probe(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	int ret;

	INIT_WORK(&oem->wls_acc_work, qcom_battmgr_wls_acc_work);
	INIT_DELAYED_WORK(&oem->wls_config_work,
			  qcom_battmgr_wls_config_work);
	oem->wls_works_inited = true;

	oem->wls_hw_power_class = class_create("hw_power");
	if (IS_ERR(oem->wls_hw_power_class)) {
		ret = PTR_ERR(oem->wls_hw_power_class);
		oem->wls_hw_power_class = NULL;
		dev_warn(battmgr->dev, "YLP WLS class hw_power failed: %d\n", ret);
		return ret;
	}
	oem->wls_charger_dev = device_create(oem->wls_hw_power_class,
						 NULL, 0, battmgr, "charger");
	if (IS_ERR(oem->wls_charger_dev)) {
		ret = PTR_ERR(oem->wls_charger_dev);
		oem->wls_charger_dev = NULL;
		goto err;
	}
	oem->wls_wtx_dev = device_create(oem->wls_hw_power_class,
					     oem->wls_charger_dev, 0,
					     battmgr, "wireless_tx");
	if (IS_ERR(oem->wls_wtx_dev)) {
		ret = PTR_ERR(oem->wls_wtx_dev);
		oem->wls_wtx_dev = NULL;
		goto err;
	}
	oem->wls_waux_dev = device_create(oem->wls_hw_power_class,
					      oem->wls_charger_dev, 0,
					      battmgr, "wireless_aux_tx");
	if (IS_ERR(oem->wls_waux_dev)) {
		ret = PTR_ERR(oem->wls_waux_dev);
		oem->wls_waux_dev = NULL;
		goto err;
	}
	ret = sysfs_create_group(&oem->wls_wtx_dev->kobj, &ylp_wtx_group);
	if (ret)
		goto err;
	sysfs_group_change_owner(&oem->wls_wtx_dev->kobj, &ylp_wtx_group,
				 KUIDT_INIT(1000), KGIDT_INIT(1000));
	ret = sysfs_create_group(&oem->wls_waux_dev->kobj, &ylp_waux_group);
	if (ret)
		goto err;
	sysfs_group_change_owner(&oem->wls_waux_dev->kobj, &ylp_waux_group,
				 KUIDT_INIT(1000), KGIDT_INIT(1000));

	oem->wls_acc_class = class_create("hw_accessory");
	if (IS_ERR(oem->wls_acc_class)) {
		ret = PTR_ERR(oem->wls_acc_class);
		oem->wls_acc_class = NULL;
		goto err;
	}
	oem->wls_monitor_dev = device_create(oem->wls_acc_class, NULL, 0,
						 battmgr, "monitor");
	if (IS_ERR(oem->wls_monitor_dev)) {
		ret = PTR_ERR(oem->wls_monitor_dev);
		oem->wls_monitor_dev = NULL;
		goto err;
	}
	ret = devm_add_action_or_reset(battmgr->dev,
				       qcom_battmgr_wls_cleanup_action, battmgr);
	if (ret) {
		dev_warn(battmgr->dev, "YLP WLS cleanup action failed: %d\n", ret);
		return ret;
	}
	oem->wls_probe_ok = true;
	return 0;

err:
	dev_warn(battmgr->dev, "YLP WLS sysfs setup failed: %d\n", ret);
	qcom_battmgr_wls_cleanup(battmgr);
	return ret;
}

static void qcom_battmgr_wls_start(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long flags;
	bool start = false;

	spin_lock_irqsave(&oem->lock, flags);
	if (oem->enabled && oem->up &&
	    !oem->faulted && !oem->retired &&
	    oem->module_up_sent && oem->wls_probe_ok &&
	    !oem->wls_config_started) {
		oem->wls_config_started = true;
		start = true;
	}
	spin_unlock_irqrestore(&oem->lock, flags);
	if (start)
		mod_delayed_work(system_freezable_wq, &oem->wls_config_work,
				 msecs_to_jiffies(100));
}

static void qcom_battmgr_oem_batt_work(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr,
						    oem.batt_work);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long flags;
	u32 session, retries;
	int ret;
	bool submitted = false;

	spin_lock_irqsave(&oem->lock, flags);
	if (!oem->batt_sync_enabled || oem->batt_sent ||
	    !oem->enabled || !oem->up ||
	    oem->faulted || oem->retired ||
	    !oem->ap_sent || !oem->module_up_sent) {
		spin_unlock_irqrestore(&oem->lock, flags);
		return;
	}
	retries = ++oem->batt_retries;
	spin_unlock_irqrestore(&oem->lock, flags);

	session = pmic_glink_session(oem->client);
	ret = qcom_battmgr_oem_update_config(battmgr, session, 9,
					     ylp_battery_ui_config,
					     sizeof(ylp_battery_ui_config),
					     &submitted);
	spin_lock_irqsave(&oem->lock, flags);
	if (oem->up) {
		oem->batt_sync_rc = ret;
		if (!ret) {
			oem->batt_sent = true;
			oem->batt_configs_sent++;
		}
	}
	spin_unlock_irqrestore(&oem->lock, flags);
	if (ret) {
		dev_warn_ratelimited(battmgr->dev,
				     "YLP SoCCP battery UI config 9 sync failed: %d (submitted=%u try=%u)\n",
				     ret, submitted, retries);
		if (retries < 60)
			mod_delayed_work(system_freezable_wq,
					 &oem->batt_work, HZ);
	} else {
		dev_info(battmgr->dev,
			 "YLP SoCCP battery UI config 9 sent (1256 bytes)\n");
	}
}

static void qcom_battmgr_oem_batt_start(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long flags;
	bool start = false;

	spin_lock_irqsave(&oem->lock, flags);
	if (oem->batt_sync_enabled && !oem->batt_sent &&
	    oem->enabled && oem->up &&
	    !oem->faulted && !oem->retired &&
	    oem->module_up_sent)
		start = true;
	spin_unlock_irqrestore(&oem->lock, flags);
	if (start)
		mod_delayed_work(system_freezable_wq, &oem->batt_work,
				 msecs_to_jiffies(100));
}

static void qcom_battmgr_oem_announce_failed(struct qcom_battmgr *battmgr,
					     int ret)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long flags;
	bool retry = false;
	u32 retries = 0;

	spin_lock_irqsave(&oem->lock, flags);
	if (oem->enabled && oem->up &&
	    !oem->faulted && !oem->retired &&
	    qcom_battmgr_oem_retryable(ret)) {
		oem->attempted = false;
		retries = ++oem->retry_count;
		retry = true;
	}
	spin_unlock_irqrestore(&oem->lock, flags);

	if (retry) {
		dev_warn_ratelimited(battmgr->dev,
				     "YLP SoCCP OEM sync transient error %d, retry %u\n",
				     ret, retries);
		mod_delayed_work(system_freezable_wq, &oem->announce,
				 msecs_to_jiffies(500));
	}
}

static void qcom_battmgr_oem_announce(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr,
						    oem.announce);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long flags;
	bool do_sync, dc_allowed = true, submitted;
	u32 session;
	int batt_temp = 0;
	size_t sync_start, i;
	int ret, rc12, rc13, dc_rc, temp_rc;

	/* Serialize charge-sync writes with the runtime DC guard. */
	guard(mutex)(&oem->policy_lock);

	spin_lock_irqsave(&oem->lock, flags);
	if (!oem->enabled || !oem->up ||
	    oem->attempted || oem->faulted ||
	    oem->retired) {
		spin_unlock_irqrestore(&oem->lock, flags);
		return;
	}
	session = pmic_glink_session(oem->client);
	do_sync = oem->sync_enabled;
	oem->attempted = true;
	oem->attempts++;
	if (!oem->ap_sent) {
		oem->ap_rc = -EINPROGRESS;
		oem->sync_rc = do_sync ? -EINPROGRESS : 0;
		oem->dts_sync_rc = do_sync ? -EINPROGRESS : 0;
		oem->module_up_rc = do_sync ? -EINPROGRESS : 0;
	}
	spin_unlock_irqrestore(&oem->lock, flags);

	if (!oem->ap_sent) {
		ret = qcom_battmgr_oem_send_notify(battmgr, session,
						   YLP_OEM_EVENT_AP_UP);
		spin_lock_irqsave(&oem->lock, flags);
		if (!oem->up) {
			spin_unlock_irqrestore(&oem->lock, flags);
			return;
		}
		oem->ap_rc = ret;
		if (ret) {
			if (do_sync) {
				oem->sync_rc = -ECANCELED;
				oem->dts_sync_rc = -ECANCELED;
				oem->module_up_rc = -ECANCELED;
			}
			spin_unlock_irqrestore(&oem->lock, flags);
			qcom_battmgr_oem_announce_failed(battmgr, ret);
			return;
		}
		oem->ap_sent = true;
		spin_unlock_irqrestore(&oem->lock, flags);
	}

	if (!do_sync)
		return;

	if (!oem->dts_sent) {
		ret = qcom_battmgr_oem_update_config(battmgr, session, 2,
						     ylp_charger_dts_config,
						     sizeof(ylp_charger_dts_config),
						     &submitted);
		spin_lock_irqsave(&oem->lock, flags);
		if (!oem->up) {
			spin_unlock_irqrestore(&oem->lock, flags);
			return;
		}
		oem->dts_sync_rc = ret;
		if (!ret) {
			oem->dts_sent = true;
			oem->dts_configs_sent++;
		}
		spin_unlock_irqrestore(&oem->lock, flags);
		if (ret) {
			dev_warn(battmgr->dev,
				 "YLP SoCCP charger DTS config 2 sync failed: %d (submitted=%u)\n",
				 ret, submitted);
			qcom_battmgr_oem_announce_failed(battmgr, ret);
			return;
		}
		dev_info(battmgr->dev,
			 "YLP SoCCP charger DTS config 2 sent (184 bytes)\n");
	}

	if (oem->ylp_guard_enabled && oem->dc_guard_enabled) {
		temp_rc = qcom_battmgr_ylp_read_batt_temp(battmgr, &batt_temp);
		dc_allowed = !temp_rc &&
			qcom_battmgr_ylp_dc_temp_allowed((int)batt_temp) &&
			!READ_ONCE(oem->ylp_power_guard_off) &&
			!READ_ONCE(oem->ylp_ext_dc_off);
		spin_lock_irqsave(&oem->lock, flags);
		oem->dc_guard_temp = temp_rc ? -1 : (int)batt_temp;
		oem->dc_guard_off = !dc_allowed;
		spin_unlock_irqrestore(&oem->lock, flags);
		if (!dc_allowed)
			dev_warn(battmgr->dev,
				 "YLP DC guard temp=%d rc=%d: SC/HSC disabled\n",
				 temp_rc ? -1 : (int)batt_temp, temp_rc);
	}

	spin_lock_irqsave(&oem->lock, flags);
	sync_start = oem->sync_done;
	spin_unlock_irqrestore(&oem->lock, flags);

	for (i = sync_start; i < ARRAY_SIZE(ylp_charge_sync_items); i++) {
		u32 value;

		spin_lock_irqsave(&oem->lock, flags);
		if (!oem->enabled || !oem->up ||
		    oem->faulted || oem->retired) {
			if (oem->up) {
				oem->sync_rc = -ECANCELED;
				oem->module_up_rc = -ECANCELED;
			}
			spin_unlock_irqrestore(&oem->lock, flags);
			return;
		}
		spin_unlock_irqrestore(&oem->lock, flags);

		value = ylp_charge_sync_items[i].value;
		if (!dc_allowed &&
		    (ylp_charge_sync_items[i].property == YLP_DC_GUARD_SC_ENABLE ||
		     ylp_charge_sync_items[i].property == YLP_DC_GUARD_HSC_ENABLE))
			value = 0;
		ret = qcom_battmgr_oem_set_u32(battmgr, session,
					       ylp_charge_sync_items[i].property,
					       value, &submitted);

		spin_lock_irqsave(&oem->lock, flags);
		if (!oem->up) {
			spin_unlock_irqrestore(&oem->lock, flags);
			return;
		}
		if (ret) {
			oem->sync_failed_prop =
				ylp_charge_sync_items[i].property;
			oem->sync_rc = ret;
			oem->module_up_rc = -ECANCELED;
			spin_unlock_irqrestore(&oem->lock, flags);
			dev_warn(battmgr->dev,
				 "YLP SoCCP OEM_SET prop=%#x failed: %d (submitted=%u)\n",
				 ylp_charge_sync_items[i].property, ret,
				 submitted);
			qcom_battmgr_oem_announce_failed(battmgr, ret);
			return;
		}
		oem->sync_done = i + 1;
		spin_unlock_irqrestore(&oem->lock, flags);
	}

	spin_lock_irqsave(&oem->lock, flags);
	if (!oem->enabled || !oem->up) {
		if (oem->up) {
			oem->sync_rc = 0;
			oem->module_up_rc = -ECANCELED;
		}
		spin_unlock_irqrestore(&oem->lock, flags);
		return;
	}
	oem->sync_rc = 0;
	spin_unlock_irqrestore(&oem->lock, flags);

	if (ylp_soccp_thermal_sync && !oem->thermal_sent) {
		spin_lock_irqsave(&oem->lock, flags);
		if (!oem->enabled || !oem->up ||
		    oem->faulted || oem->retired) {
			if (oem->up)
				oem->module_up_rc = -ECANCELED;
			spin_unlock_irqrestore(&oem->lock, flags);
			return;
		}
		oem->thermal_sync_rc = -EINPROGRESS;
		spin_unlock_irqrestore(&oem->lock, flags);

		ret = qcom_battmgr_oem_sync_thermal(battmgr, session);

		spin_lock_irqsave(&oem->lock, flags);
		if (oem->up) {
			oem->thermal_sync_rc = ret;
			if (!ret) {
				oem->thermal_sent = true;
				oem->thermal_configs_sent += 4;
			}
		}
		spin_unlock_irqrestore(&oem->lock, flags);
		if (ret) {
			dev_warn(battmgr->dev,
				 "YLP SoCCP thermal sync failed: %d\n", ret);
			qcom_battmgr_oem_announce_failed(battmgr, ret);
			return;
		}
		dev_info(battmgr->dev,
			 "YLP SoCCP thermal sync sent (config 15/16/17)\n");
	}

	if (oem->dc_sync_enabled && !oem->dc_force_sent) {
		rc12 = qcom_battmgr_oem_update_config(battmgr, session, 12,
						      ylp_dc_sc_sysfs_state,
						      sizeof(ylp_dc_sc_sysfs_state),
						      NULL);
		rc13 = qcom_battmgr_oem_update_config(battmgr, session, 13,
						      ylp_dc_hsc_sysfs_state,
						      sizeof(ylp_dc_hsc_sysfs_state),
						      NULL);
		dc_rc = rc12 ? rc12 : rc13;
		spin_lock_irqsave(&oem->lock, flags);
		if (oem->up) {
			oem->dc_sync_rc = dc_rc;
			if (!rc12)
				oem->dc_configs_sent++;
			if (!rc13)
				oem->dc_configs_sent++;
			if (!dc_rc)
				oem->dc_force_sent = true;
		}
		spin_unlock_irqrestore(&oem->lock, flags);
		if (dc_rc) {
			dev_warn(battmgr->dev,
				 "YLP SoCCP DC sysfs sync failed: %d (12=%d 13=%d)\n",
				 dc_rc, rc12, rc13);
			qcom_battmgr_oem_announce_failed(battmgr, dc_rc);
			return;
		}
		dev_info(battmgr->dev,
			 "YLP SoCCP DC sysfs sync sent (config 12/13)\n");
	}

	if (!oem->module_up_sent) {
		ret = qcom_battmgr_oem_send_notify(battmgr, session,
						   YLP_OEM_EVENT_MODULE_UP);
		spin_lock_irqsave(&oem->lock, flags);
		if (oem->up) {
			oem->module_up_rc = ret;
			if (!ret)
				oem->module_up_sent = true;
		}
		spin_unlock_irqrestore(&oem->lock, flags);
		if (ret)
			qcom_battmgr_oem_announce_failed(battmgr, ret);
	}
	qcom_battmgr_oem_batt_start(battmgr);
	qcom_battmgr_wls_start(battmgr);
}

static bool qcom_battmgr_ylp_dc_guard_blocked(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long flags;
	bool guarded;

	spin_lock_irqsave(&oem->lock, flags);
	guarded = oem->dc_guard_off;
	spin_unlock_irqrestore(&oem->lock, flags);

	return guarded || READ_ONCE(oem->ylp_power_guard_off) ||
	       READ_ONCE(oem->ylp_ext_dc_off);
}

/*
 * Some stock wall chargers are detected as OCP (0x112 = 7) at 5 V/1.5 A
 * until the AP reports FCP enable (0x11c = 1) and then DCP type (0x107 = 3).
 * The sequence was verified on YLP-W00: after the two OEM_SET requests SoCCP
 * re-reports the charger as real type 3 and the existing DC auto path can
 * send config 12/13.  Keep the state machine bounded and only run it while
 * all thermal/power guards allow direct charging.
 */
static void qcom_battmgr_oem_dc_prearm_step(struct qcom_battmgr *battmgr,
					    u32 session)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long flags;
	u8 old_state, old_attempts, old_failures, new_state, new_failures;
	u32 prop, value;
	bool fcp_step;
	int ret;

	spin_lock_irqsave(&oem->lock, flags);
	old_state = oem->dc_prearm_state;
	old_attempts = oem->dc_prearm_attempts;
	old_failures = oem->dc_prearm_failures;
	if (old_state >= YLP_DC_PREARM_EXHAUSTED ||
	    old_attempts >= YLP_DC_PREARM_MAX_ATTEMPTS ||
	    old_failures >= YLP_DC_PREARM_MAX_ATTEMPTS) {
		if (old_state != YLP_DC_PREARM_EXHAUSTED) {
			oem->dc_prearm_state = YLP_DC_PREARM_EXHAUSTED;
			spin_unlock_irqrestore(&oem->lock, flags);
			dev_info(battmgr->dev,
				 "YLP OCP pre-arm did not change real charger type, stopping retries\n");
			return;
		}
		spin_unlock_irqrestore(&oem->lock, flags);
		return;
	}
	spin_unlock_irqrestore(&oem->lock, flags);

	fcp_step = old_state == YLP_DC_PREARM_IDLE;
	prop = fcp_step ? YLP_OEM_PROP_FCP_EN : YLP_OEM_PROP_CHG_TYPE;
	value = fcp_step ? 1 : YLP_OEM_CHG_TYPE_DCP;
	ret = qcom_battmgr_oem_set_u32(battmgr, session, prop, value, NULL);

	new_state = old_state;
	new_failures = old_failures;
	spin_lock_irqsave(&oem->lock, flags);
	if (oem->up) {
		oem->dc_prearm_rc = ret;
		if (!ret) {
			/*
			 * Count only successful state-machine writes so a
			 * transient OEM_SET failure cannot exhaust the bounded
			 * pre-arm sequence before the actual type switch.
			 */
			oem->dc_prearm_attempts = old_attempts + 1;
			oem->dc_prearm_failures = 0;
			if (fcp_step) {
				new_state = YLP_DC_PREARM_FCP_ENABLED;
			} else {
				new_state = YLP_DC_PREARM_TYPE_SET;
				if (old_state != YLP_DC_PREARM_TYPE_SET)
					oem->dc_prearm_count++;
			}
		} else {
			new_failures = old_failures + 1;
			oem->dc_prearm_failures = new_failures;
			if (new_failures >= YLP_DC_PREARM_MAX_ATTEMPTS)
				new_state = YLP_DC_PREARM_EXHAUSTED;
		}
		oem->dc_prearm_state = new_state;
	}
	spin_unlock_irqrestore(&oem->lock, flags);

	if (ret) {
		dev_warn_ratelimited(battmgr->dev,
				     "YLP OCP pre-arm prop=%#x value=%u failed: %d (failures=%u)\n",
				     prop, value, ret, new_failures);
		if (new_state == YLP_DC_PREARM_EXHAUSTED)
			dev_info(battmgr->dev,
				 "YLP OCP pre-arm failed %u times, stopping retries\n",
				 new_failures);
		return;
	}
	if (fcp_step)
		dev_info(battmgr->dev,
			 "YLP OCP pre-arm: FCP enable sent (0x11c=1)\n");
	else
		dev_info(battmgr->dev,
			 "YLP OCP pre-arm: DCP charger type sent (0x107=3)\n");
}

static void qcom_battmgr_oem_dc_prearm_reset(struct qcom_battmgr *battmgr,
					     u32 session)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long flags;
	u8 old_state;
	int ret;

	spin_lock_irqsave(&oem->lock, flags);
	old_state = oem->dc_prearm_state;
	oem->dc_prearm_state = YLP_DC_PREARM_IDLE;
	oem->dc_prearm_attempts = 0;
	oem->dc_prearm_failures = 0;
	oem->dc_prearm_rc = 0;
	spin_unlock_irqrestore(&oem->lock, flags);

	if (old_state == YLP_DC_PREARM_IDLE)
		return;

	ret = qcom_battmgr_oem_set_u32(battmgr, session, YLP_OEM_PROP_FCP_EN,
				       0, NULL);
	if (!ret)
		ret = qcom_battmgr_oem_set_u32(battmgr, session,
					       YLP_OEM_PROP_CHG_TYPE, 0, NULL);
	if (ret)
		dev_warn_ratelimited(battmgr->dev,
				     "YLP OCP pre-arm cleanup failed: %d\n", ret);
	else
		dev_info(battmgr->dev,
			 "YLP OCP pre-arm overrides cleared\n");
}

static bool qcom_battmgr_oem_usb_type_is_pd(unsigned int usb_type)
{
	switch (usb_type) {
	case POWER_SUPPLY_USB_TYPE_PD:
	case POWER_SUPPLY_USB_TYPE_PD_DRP:
	case POWER_SUPPLY_USB_TYPE_PD_PPS:
	case POWER_SUPPLY_USB_TYPE_PD_SPR_AVS:
	case POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS:
		return true;
	default:
		return false;
	}
}

/*
 * Only enable SC/HSC on PD sources whose reported contract is in the
 * high-voltage/high-current class (20 V/3 A or above).  Ordinary 5 V/9 V
 * PD chargers stay on the firmware's default buck charging path.
 */
#define YLP_DC_PD_MIN_VOLT_MAX_UV	15000000
#define YLP_DC_PD_MIN_CURR_MAX_UA	2500000
#define YLP_USB_PROP_VOLT_MAX		2
#define YLP_USB_PROP_CURR_MAX		4

static void qcom_battmgr_oem_dc_work(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr,
						    oem.dc_work);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long flags;
	unsigned int online = 0, adap_type = 0, real_type = 0;
	unsigned int volt_max = 0, curr_max = 0;
	u8 reply[4];
	u32 reply_size = 0;
	bool ready, sent, dc_capable, prearm_enabled;
	bool pd_type, pd_capable = false;
	u32 session;
	int ret_online, ret_type, ret_real, ret_volt = 0, ret_curr = 0;
	int rc12, rc13, dc_rc;
	unsigned long delay = YLP_DC_AUTO_POLL_MS;

	if (!oem->enabled || !oem->dc_auto_enabled)
		return;

	guard(mutex)(&oem->policy_lock);
	if (!battmgr->service_up)
		goto reschedule;

	prearm_enabled = READ_ONCE(ylp_soccp_dc_prearm);
	spin_lock_irqsave(&oem->lock, flags);
	ready = oem->up && !oem->faulted &&
		!oem->retired && oem->attempted &&
		oem->sync_rc == 0 && oem->module_up_rc == 0;
	sent = oem->dc_auto_sent;
	delay = sent ? YLP_DC_AUTO_SENT_POLL_MS : YLP_DC_AUTO_POLL_MS;
	spin_unlock_irqrestore(&oem->lock, flags);
	if (!ready)
		goto reschedule;

	mutex_lock(&battmgr->lock);
	ret_online = qcom_battmgr_request_property(battmgr,
						   BATTMGR_USB_PROPERTY_GET,
						   USB_ONLINE, 0);
	if (!ret_online)
		online = battmgr->usb.online;
	ret_type = qcom_battmgr_request_property(battmgr,
						 BATTMGR_USB_PROPERTY_GET,
						 USB_ADAP_TYPE, 0);
	if (!ret_type)
		adap_type = battmgr->usb.usb_type;
	mutex_unlock(&battmgr->lock);

	if (ret_online || ret_type)
		goto reschedule;
	session = pmic_glink_session(oem->client);
	if (!online) {
		qcom_battmgr_oem_dc_prearm_reset(battmgr, session);
		if (sent) {
			spin_lock_irqsave(&oem->lock, flags);
			oem->dc_auto_sent = false;
			spin_unlock_irqrestore(&oem->lock, flags);
			dev_info(battmgr->dev,
				 "YLP SoCCP DC auto sync reset on USB detach\n");
		}
		goto reschedule;
	}
	if (sent)
		goto reschedule;
	if (!prearm_enabled)
		qcom_battmgr_oem_dc_prearm_reset(battmgr, session);

	ret_real = qcom_battmgr_oem_get_prop(battmgr, session,
					     YLP_OEM_PROP_REAL_CHG_TYPE,
					     sizeof(reply), reply, &reply_size);
	if (!ret_real && reply_size == sizeof(reply)) {
		real_type = get_unaligned_le32(reply);
	} else {
		if (!ret_real)
			ret_real = -EMSGSIZE;
		real_type = 0;
	}

	/*
	 * PD/PD_PPS wall chargers report real_type 6 and are not covered by
	 * the DCP/FCP check below.  Query the negotiated contract so only
	 * high-power PD sources (>= 15 V and >= 2.5 A capability) receive
	 * the SC/HSC state configs.
	 */
	pd_type = qcom_battmgr_oem_usb_type_is_pd(adap_type);
	if (READ_ONCE(ylp_soccp_dc_auto_pd) &&
	    (pd_type || real_type == YLP_OEM_REAL_TYPE_PD)) {
		mutex_lock(&battmgr->lock);
		ret_volt = qcom_battmgr_request_property(battmgr,
							 BATTMGR_USB_PROPERTY_GET,
							 YLP_USB_PROP_VOLT_MAX, 0);
		if (!ret_volt)
			volt_max = battmgr->usb.voltage_max;
		ret_curr = qcom_battmgr_request_property(battmgr,
							 BATTMGR_USB_PROPERTY_GET,
							 YLP_USB_PROP_CURR_MAX, 0);
		if (!ret_curr)
			curr_max = battmgr->usb.current_max;
		mutex_unlock(&battmgr->lock);
		if (!ret_volt && !ret_curr)
			pd_capable = volt_max >= YLP_DC_PD_MIN_VOLT_MAX_UV &&
				     curr_max >= YLP_DC_PD_MIN_CURR_MAX_UA;
	}

	spin_lock_irqsave(&oem->lock, flags);
	if (oem->up) {
		oem->dc_auto_real_type = real_type;
		oem->dc_real_rc = ret_real;
		oem->dc_auto_usb_type = adap_type;
		oem->dc_auto_volt_max = volt_max;
		oem->dc_auto_curr_max = curr_max;
		oem->dc_auto_pd_capable = pd_capable;
		if (ret_real)
			oem->dc_real_fail++;
	}
	spin_unlock_irqrestore(&oem->lock, flags);

	if ((pd_type || real_type == YLP_OEM_REAL_TYPE_PD) &&
	    (ret_volt || ret_curr))
		dev_warn_ratelimited(battmgr->dev,
				     "YLP PD capability query failed: volt=%d curr=%d\n",
				     ret_volt, ret_curr);

	dc_capable = adap_type == POWER_SUPPLY_USB_TYPE_DCP ||
		real_type == YLP_OEM_REAL_TYPE_DCP ||
		real_type == YLP_OEM_REAL_TYPE_FCP ||
		(READ_ONCE(ylp_soccp_dc_auto_pd) && pd_capable &&
		 (pd_type || real_type == YLP_OEM_REAL_TYPE_PD));
	if (!dc_capable) {
		if (prearm_enabled && real_type == YLP_OEM_REAL_TYPE_OCP &&
		    !qcom_battmgr_ylp_dc_guard_blocked(battmgr))
			qcom_battmgr_oem_dc_prearm_step(battmgr, session);
		goto reschedule;
	}

	if (qcom_battmgr_ylp_dc_guard_blocked(battmgr))
		goto reschedule;

	/*
	 * Confirm the battery temperature right before enabling SC/HSC so a
	 * charger attach cannot use a guard state that is up to one 5 s poll
	 * stale.
	 */
	if (oem->ylp_guard_enabled && oem->dc_guard_enabled) {
		int batt_temp = 0;
		int temp_rc = qcom_battmgr_ylp_read_batt_temp(battmgr, &batt_temp);

		if (temp_rc || !qcom_battmgr_ylp_dc_temp_allowed(batt_temp)) {
			dev_warn_ratelimited(battmgr->dev,
					     "YLP DC auto blocked by fresh battery temp=%d rc=%d\n",
					     temp_rc ? -1 : batt_temp, temp_rc);
			goto reschedule;
		}
	}

	rc12 = qcom_battmgr_oem_update_config(battmgr, session, 12,
					      ylp_dc_sc_sysfs_state,
					      sizeof(ylp_dc_sc_sysfs_state), NULL);
	rc13 = qcom_battmgr_oem_update_config(battmgr, session, 13,
					      ylp_dc_hsc_sysfs_state,
					      sizeof(ylp_dc_hsc_sysfs_state), NULL);
	dc_rc = rc12 ? rc12 : rc13;

	spin_lock_irqsave(&oem->lock, flags);
	if (oem->up) {
		oem->dc_sync_rc = dc_rc;
		if (!rc12)
			oem->dc_configs_sent++;
		if (!rc13)
			oem->dc_configs_sent++;
		if (!dc_rc && !oem->dc_guard_off)
			oem->dc_auto_sent = true;
	}
	spin_unlock_irqrestore(&oem->lock, flags);

	if (dc_rc) {
		dev_warn(battmgr->dev,
			 "YLP SoCCP DC auto sync failed: %d (12=%d 13=%d, usb_type=%u real_type=%u)\n",
			 dc_rc, rc12, rc13, adap_type, real_type);
	} else {
		delay = YLP_DC_AUTO_SENT_POLL_MS;
		dev_info(battmgr->dev,
			 "YLP SoCCP DC auto sync sent config 12/13 after charger detection (usb_type=%u real_type=%u volt_max=%u curr_max=%u)\n",
			 adap_type, real_type, volt_max, curr_max);
	}

reschedule:
	if (oem->enabled && oem->dc_auto_enabled)
		mod_delayed_work(system_unbound_wq, &oem->dc_work,
				 msecs_to_jiffies(delay));
}

static void qcom_battmgr_oem_pdr_notify(void *priv, int state)
{
	struct qcom_battmgr *battmgr = priv;
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long flags;
	bool up = state == SERVREG_SERVICE_STATE_UP;

	spin_lock_irqsave(&oem->lock, flags);
	if (oem->up != up) {
		oem->transitions++;
		oem->up = up;
		oem->attempted = false;
		oem->faulted = false;
		oem->retired = false;
		oem->ap_sent = false;
		oem->dts_sent = false;
		oem->thermal_sent = false;
		oem->dc_force_sent = false;
		oem->module_up_sent = false;
		oem->ap_rc = 0;
		oem->sync_done = 0;
		oem->sync_failed_prop = 0;
		oem->retry_count = 0;
		oem->sync_rc = 0;
		oem->module_up_rc = 0;
		oem->event_count = 0;
		oem->dc_sync_rc = 0;
		oem->dc_configs_sent = 0;
		oem->dc_auto_sent = false;
		oem->dc_auto_real_type = 0;
		oem->dc_auto_usb_type = 0;
		oem->dc_auto_volt_max = 0;
		oem->dc_auto_curr_max = 0;
		oem->dc_auto_pd_capable = false;
		oem->dc_prearm_state = YLP_DC_PREARM_IDLE;
		oem->dc_prearm_attempts = 0;
		oem->dc_prearm_failures = 0;
		oem->dc_prearm_rc = 0;
		oem->dc_prearm_count = 0;
		oem->dc_real_rc = 0;
		oem->dc_real_fail = 0;
		oem->dts_sync_rc = 0;
		oem->dts_configs_sent = 0;
		oem->batt_sent = false;
		oem->batt_sync_rc = 0;
		oem->batt_configs_sent = 0;
		oem->batt_retries = 0;
		oem->thermal_sync_rc = 0;
		oem->thermal_configs_sent = 0;
		oem->notify_raw_count = 0;
		oem->notify_last_type = 0;
		oem->notify_last_len = 0;
		oem->notify_bad_len = 0;
		oem->dc_guard_off = false;
		oem->dc_guard_temp = 0;
		memset(oem->wls_cfg_acked, 0, sizeof(oem->wls_cfg_acked));
		oem->wls_cfg_retry_count = 0;
		oem->wls_config_started = false;
		oem->wls_tx_status = 0;
		oem->wls_aux_tx_status = 0;
		oem->wls_prx = 0;
		oem->wls_rx_type = 0;
		/*
		 * Keep ylp_power_guard_off across a service transition until a
		 * fresh valid power sample recovers it; clearing it here could
		 * briefly re-enable direct charge while the pack is still hot or
		 * over-power.  The thermal work poll clears it on recovery.
		 */
		WRITE_ONCE(oem->ylp_last_power_mw, 0);
		WRITE_ONCE(oem->ylp_last_current_ma, 0);
		WRITE_ONCE(oem->ylp_last_voltage_uv, 0);
		WRITE_ONCE(oem->ylp_prop7_streak, 0);
		WRITE_ONCE(oem->ylp_power_fail_streak, 0);
		oem->pending = false;
	}
	if (up && oem->enabled && !oem->attempted)
		mod_delayed_work(system_freezable_wq, &oem->announce, HZ);
	if (up && oem->enabled && oem->dc_auto_enabled &&
	    oem->dc_work_inited)
		mod_delayed_work(system_unbound_wq, &oem->dc_work,
				 msecs_to_jiffies(YLP_DC_AUTO_POLL_MS));
	spin_unlock_irqrestore(&oem->lock, flags);
}

static ssize_t qcom_battmgr_oem_emit_hex(char *buf, ssize_t n,
					 const u8 *data, u32 size)
{
	u32 off = 0, chunk;

	/* %phN prints at most 64 bytes per conversion. */
	while (off < size) {
		chunk = size - off;
		if (chunk > 64)
			chunk = 64;
		n += sysfs_emit_at(buf, n, "%*phN", (int)chunk, data + off);
		off += chunk;
	}
	return n;
}

static ssize_t soccp_events_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	struct qcom_battmgr_oem_event entry;
	u8 last_16[YLP_OEM_PAYLOAD_SIZE], last_42[YLP_OEM_PAYLOAD_SIZE];
	unsigned long flags;
	u32 transitions, attempts, events_count, sync_done, failed_prop;
	u32 retry_count, real_type, dc_usb_type, dc_volt_max, dc_curr_max;
	u32 last_16_size, last_42_size, dump_len;
	u32 config_id, config_size, dc_sent;
	u32 prearm_count, prearm_attempts, prearm_state, prearm_failures;
	u32 real_fail;
	int prearm_rc, real_rc;
	u32 thermal_sent, notify_raw, notify_bad;
	u32 notify_last_type, notify_last_len;
	u32 batt_sent, batt_retries;
	int batt_sync_rc;
	bool up, attempted, faulted, retired, dc_enabled, config_staged;
	bool dc_guard_enabled, dc_guard_off, auto_enabled, auto_sent;
	bool dc_pd_capable;
	int ap_rc, sync_rc, module_up_rc, dc_sync_rc, dc_guard_temp;
	int thermal_sync_rc, dts_sync_rc;
	u32 dts_sent;
	ssize_t n;
	u64 i;
	u32 slot;

	if (!battmgr)
		return -ENODEV;

	mutex_lock(&oem->config_lock);
	config_id = oem->config_id;
	config_size = oem->config_size;
	config_staged = oem->config_staged;
	mutex_unlock(&oem->config_lock);

	spin_lock_irqsave(&oem->lock, flags);
	transitions = oem->transitions;
	attempts = oem->attempts;
	up = oem->up;
	attempted = oem->attempted;
	faulted = oem->faulted;
	retired = oem->retired;
	ap_rc = oem->ap_rc;
	retry_count = oem->retry_count;
	sync_done = oem->sync_done;
	failed_prop = oem->sync_failed_prop;
	sync_rc = oem->sync_rc;
	module_up_rc = oem->module_up_rc;
	dc_enabled = oem->dc_sync_enabled;
	auto_enabled = oem->dc_auto_enabled;
	auto_sent = oem->dc_auto_sent;
	real_type = oem->dc_auto_real_type;
	dc_usb_type = oem->dc_auto_usb_type;
	dc_volt_max = oem->dc_auto_volt_max;
	dc_curr_max = oem->dc_auto_curr_max;
	dc_pd_capable = oem->dc_auto_pd_capable;
	prearm_state = oem->dc_prearm_state;
	prearm_attempts = oem->dc_prearm_attempts;
	prearm_failures = oem->dc_prearm_failures;
	prearm_rc = oem->dc_prearm_rc;
	prearm_count = oem->dc_prearm_count;
	real_rc = oem->dc_real_rc;
	real_fail = oem->dc_real_fail;
	dc_sync_rc = oem->dc_sync_rc;
	dc_sent = oem->dc_configs_sent;
	dts_sync_rc = oem->dts_sync_rc;
	dts_sent = oem->dts_configs_sent;
	dc_guard_enabled = oem->dc_guard_enabled;
	dc_guard_off = oem->dc_guard_off;
	dc_guard_temp = oem->dc_guard_temp;
	thermal_sync_rc = oem->thermal_sync_rc;
	thermal_sent = oem->thermal_configs_sent;
	batt_sync_rc = oem->batt_sync_rc;
	batt_sent = oem->batt_configs_sent;
	batt_retries = oem->batt_retries;
	notify_raw = oem->notify_raw_count;
	notify_bad = oem->notify_bad_len;
	notify_last_type = oem->notify_last_type;
	notify_last_len = oem->notify_last_len;
	events_count = oem->event_count;
	last_16_size = oem->last_16_size;
	last_42_size = oem->last_42_size;
	memcpy(last_16, oem->last_16, sizeof(last_16));
	memcpy(last_42, oem->last_42, sizeof(last_42));
	spin_unlock_irqrestore(&oem->lock, flags);

	n = sysfs_emit(buf, "transitions=%u up=%u faulted=%u retired=%u retries=%u\n",
		       transitions, up, faulted, retired, retry_count);
	n += sysfs_emit_at(buf, n,
			   "ap_up_attempts=%u current=%u rc=%d\n",
			   attempts, attempted, ap_rc);
	n += sysfs_emit_at(buf, n,
			   "charge_sync_done=%u/%zu failed_prop=0x%x rc=%d module_up_rc=%d\n",
			   sync_done, ARRAY_SIZE(ylp_charge_sync_items),
			   failed_prop, sync_rc, module_up_rc);
	n += sysfs_emit_at(buf, n,
			   "dc_sync_enabled=%u dc_configs_sent=%u dc_sync_rc=%d dc_auto=%u dc_auto_sent=%u dc_real_type=%u\n",
			   dc_enabled, dc_sent, dc_sync_rc, auto_enabled,
			   auto_sent, real_type);
	n += sysfs_emit_at(buf, n,
			   "dc_auto_pd=%u dc_usb_type=%u dc_usb_volt_max=%u dc_usb_curr_max=%u dc_pd_capable=%u\n",
			   READ_ONCE(ylp_soccp_dc_auto_pd), dc_usb_type,
			   dc_volt_max, dc_curr_max, dc_pd_capable);
	n += sysfs_emit_at(buf, n,
			   "dc_prearm=%u dc_prearm_state=%u dc_prearm_attempts=%u dc_prearm_rc=%d dc_prearm_count=%u\n",
			   READ_ONCE(ylp_soccp_dc_prearm), prearm_state,
			   prearm_attempts, prearm_rc, prearm_count);
	n += sysfs_emit_at(buf, n,
			   "dc_real_rc=%d dc_real_fail=%u dc_prearm_failures=%u\n",
			   real_rc, real_fail, prearm_failures);
	n += sysfs_emit_at(buf, n,
			   "dts_sync_rc=%d dts_configs_sent=%u staged=%u id=%u size=%u\n",
			   dts_sync_rc, dts_sent, config_staged, config_id,
			   config_size);
	n += sysfs_emit_at(buf, n,
			   "dc_guard_enabled=%u dc_guard_off=%u dc_guard_temp=%d\n",
			   dc_guard_enabled, dc_guard_off, dc_guard_temp);
	n += sysfs_emit_at(buf, n,
			   "thermal_sync_rc=%d thermal_configs_sent=%u\n",
			   thermal_sync_rc, thermal_sent);
	n += sysfs_emit_at(buf, n,
			   "batt_sync_rc=%d batt_configs_sent=%u batt_retries=%u\n",
			   batt_sync_rc, batt_sent, batt_retries);
	n += sysfs_emit_at(buf, n,
			   "notify_raw=%u notify_bad_len=%u last_type=%u last_len=%u\n",
			   notify_raw, notify_bad, notify_last_type,
			   notify_last_len);
	n += sysfs_emit_at(buf, n, "last_0x16_size=%u data=", last_16_size);
	n = qcom_battmgr_oem_emit_hex(buf, n, last_16, last_16_size);
	n += sysfs_emit_at(buf, n, "\n");
	n += sysfs_emit_at(buf, n, "last_0x42_size=%u data=", last_42_size);
	n = qcom_battmgr_oem_emit_hex(buf, n, last_42, last_42_size);
	n += sysfs_emit_at(buf, n, "\n");
	i = events_count > YLP_OEM_EVENT_HISTORY ?
		events_count - YLP_OEM_EVENT_HISTORY : 0;
	for (; i < events_count; i++) {
		spin_lock_irqsave(&oem->lock, flags);
		slot = i % YLP_OEM_EVENT_HISTORY;
		entry = oem->events[slot];
		spin_unlock_irqrestore(&oem->lock, flags);
		dump_len = entry.size < 8 ? entry.size : 8;
		n += sysfs_emit_at(buf, n, "%llu %llu %#x %u %*phN\n",
				   i + 1, entry.ns, entry.id, entry.size,
				   (int)dump_len, entry.data);
	}
	return n;
}
static DEVICE_ATTR_ADMIN_RO(soccp_events);

static ssize_t soccp_get_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	u8 data[512];
	unsigned long flags;
	u32 property, size;

	if (!battmgr)
		return -ENODEV;

	spin_lock_irqsave(&oem->lock, flags);
	property = oem->get_last_property;
	size = oem->get_last_size;
	memcpy(data, oem->get_last_data, sizeof(data));
	spin_unlock_irqrestore(&oem->lock, flags);

	if (!property && !size)
		return sysfs_emit(buf, "no_query\n");

	return sysfs_emit(buf, "property=%#x size=%u data=%*phN\n",
			  property, size, (int)size, data);
}

static ssize_t soccp_get_store(struct device *dev,
			       struct device_attribute *attr, const char *buf,
			       size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	char line[64], *rest, *tok;
	u8 reply[512];
	unsigned long flags;
	u32 property, size = 4, got = 0;
	ssize_t ret;

	if (!battmgr || !oem->client)
		return -ENODEV;
	if (count >= sizeof(line))
		return -EINVAL;
	memcpy(line, buf, count);
	line[count] = '\0';

	rest = strim(line);
	tok = strsep(&rest, " \t");
	if (!tok || kstrtou32(tok, 0, &property))
		return -EINVAL;
	if (rest) {
		rest = strim(rest);
		if (*rest && kstrtou32(rest, 0, &size))
			return -EINVAL;
	}
	if (!size || size > sizeof(reply))
		return -EINVAL;

	ret = qcom_battmgr_oem_get_prop(battmgr, pmic_glink_session(oem->client),
					property, size, reply, &got);
	if (ret)
		return ret;

	spin_lock_irqsave(&oem->lock, flags);
	oem->get_last_property = property;
	oem->get_last_size = got;
	memcpy(oem->get_last_data, reply, got);
	spin_unlock_irqrestore(&oem->lock, flags);

	return count;
}
static DEVICE_ATTR_ADMIN_RW(soccp_get);

static ssize_t soccp_set_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long flags;
	u32 property, value, count;
	int rc;

	if (!battmgr)
		return -ENODEV;

	spin_lock_irqsave(&oem->lock, flags);
	property = oem->set_last_property;
	value = oem->set_last_value;
	rc = oem->set_last_rc;
	count = oem->set_count;
	spin_unlock_irqrestore(&oem->lock, flags);

	if (!count)
		return sysfs_emit(buf, "no_set\n");

	return sysfs_emit(buf, "count=%u property=%#x value=%u rc=%d\n",
			  count, property, value, rc);
}

static ssize_t soccp_set_store(struct device *dev,
			       struct device_attribute *attr, const char *buf,
			       size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	char line[64], *rest, *tok;
	unsigned long flags;
	u32 property, value;
	int ret;

	if (!battmgr || !oem->client)
		return -ENODEV;
	if (count >= sizeof(line))
		return -EINVAL;
	memcpy(line, buf, count);
	line[count] = '\0';

	rest = strim(line);
	tok = strsep(&rest, " \t");
	if (!tok || kstrtou32(tok, 0, &property))
		return -EINVAL;
	if (!rest)
		return -EINVAL;
	rest = strim(rest);
	if (!*rest || kstrtou32(rest, 0, &value))
		return -EINVAL;

	switch (property) {
	case YLP_OEM_PROP_CHG_TYPE:
		if (value > 5)
			return -EINVAL;
		break;
	case YLP_OEM_PROP_FCP_EN:
		if (value > 1)
			return -EINVAL;
		break;
	default:
		return -EOPNOTSUPP;
	}

	mutex_lock(&oem->policy_lock);
	ret = qcom_battmgr_oem_set_u32(battmgr,
				       pmic_glink_session(oem->client),
				       property, value, NULL);
	mutex_unlock(&oem->policy_lock);

	spin_lock_irqsave(&oem->lock, flags);
	oem->set_last_property = property;
	oem->set_last_value = value;
	oem->set_last_rc = ret;
	oem->set_count++;
	spin_unlock_irqrestore(&oem->lock, flags);

	if (ret) {
		dev_warn(battmgr->dev,
			 "YLP SoCCP OEM set prop=%#x value=%u failed: %d\n",
			 property, value, ret);
		return ret;
	}

	dev_info(battmgr->dev,
		 "YLP SoCCP OEM set prop=%#x value=%u sent\n",
		 property, value);
	return count;
}
static DEVICE_ATTR_ADMIN_RW(soccp_set);

static ssize_t soccp_config_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	u32 id, size, offset;
	bool staged;

	if (!battmgr)
		return -ENODEV;
	mutex_lock(&oem->config_lock);
	id = oem->config_id;
	size = oem->config_size;
	offset = oem->config_offset;
	staged = oem->config_staged;
	mutex_unlock(&oem->config_lock);
	return sysfs_emit(buf, "staged=%u id=%u size=%u offset=%u\n",
			  staged, id, size, offset);
}

static ssize_t soccp_config_store(struct device *dev,
				  struct device_attribute *attr, const char *buf,
				  size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	__le32 hdr[2];
	u32 id, size;
	bool staging;

	if (!battmgr)
		return -ENODEV;
	if (!count)
		return -EINVAL;

	/*
	 * Sysfs limits one write to PAGE_SIZE, so a larger config is staged
	 * as an 8-byte little-endian header { id, size } followed by one or
	 * more data chunks.  While a staging transfer is in progress an
	 * 8-byte write is consumed as data instead of being interpreted as a
	 * new header.
	 */
	mutex_lock(&oem->config_lock);
	staging = oem->config_size && !oem->config_staged;
	if (!staging && count == sizeof(hdr)) {
		memcpy(hdr, buf, sizeof(hdr));
		id = le32_to_cpu(hdr[0]);
		size = le32_to_cpu(hdr[1]);
		if ((id == 12 || id == 13) && size != YLP_OEM_DC_STATE_SIZE) {
			mutex_unlock(&oem->config_lock);
			return -EINVAL;
		}
		if ((id == 4 || id == 5) && size != YLP_OEM_DC_DTS_SIZE) {
			mutex_unlock(&oem->config_lock);
			return -EINVAL;
		}
		if (id == 9 && size != sizeof(ylp_battery_ui_config)) {
			mutex_unlock(&oem->config_lock);
			return -EINVAL;
		}
		if (id != 4 && id != 5 && id != 9 && id != 12 && id != 13) {
			mutex_unlock(&oem->config_lock);
			return -EINVAL;
		}
		oem->config_id = id;
		oem->config_size = size;
		oem->config_offset = 0;
		oem->config_staged = false;
		mutex_unlock(&oem->config_lock);
		dev_info(battmgr->dev,
			 "YLP staging SoCCP config id=%u size=%u\n", id, size);
		return count;
	}

	if (!staging ||
	    count > oem->config_size - oem->config_offset) {
		mutex_unlock(&oem->config_lock);
		return -EINVAL;
	}
	memcpy(oem->config_data + oem->config_offset, buf,
	       count);
	oem->config_offset += count;
	if (oem->config_offset == oem->config_size) {
		oem->config_staged = true;
		dev_info(battmgr->dev,
			 "YLP staged SoCCP config id=%u size=%u\n",
			 oem->config_id, oem->config_size);
	}
	mutex_unlock(&oem->config_lock);
	return count;
}
static DEVICE_ATTR_ADMIN_RW(soccp_config);

static ssize_t soccp_config_apply_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	const u8 *data;
	u32 id, size;
	bool gate_dc;
	int ret;

	if (!battmgr || !oem->client)
		return -ENODEV;
	if (kstrtou32(buf, 0, &id))
		return -EINVAL;
	gate_dc = id == 12 || id == 13;

	mutex_lock(&oem->config_lock);
	if (oem->config_staged && oem->config_id == id) {
		data = oem->config_data;
		size = oem->config_size;
	} else if (id == 12) {
		data = ylp_dc_sc_sysfs_state;
		size = sizeof(ylp_dc_sc_sysfs_state);
	} else if (id == 13) {
		data = ylp_dc_hsc_sysfs_state;
		size = sizeof(ylp_dc_hsc_sysfs_state);
	} else if (id == 9) {
		data = (const u8 *)ylp_battery_ui_config;
		size = sizeof(ylp_battery_ui_config);
	} else {
		mutex_unlock(&oem->config_lock);
		return -ENOENT;
	}

	mutex_lock(&oem->policy_lock);
	if (gate_dc && oem->ylp_guard_enabled &&
	    oem->dc_guard_enabled) {
		int batt_temp = 0;
		int temp_rc = qcom_battmgr_ylp_read_batt_temp(battmgr, &batt_temp);

		if (qcom_battmgr_ylp_dc_guard_blocked(battmgr) || temp_rc ||
		    !qcom_battmgr_ylp_dc_temp_allowed(batt_temp)) {
			mutex_unlock(&oem->policy_lock);
			mutex_unlock(&oem->config_lock);
			dev_warn_ratelimited(battmgr->dev,
					     "YLP manual DC config %u blocked by guard (temp=%d rc=%d)\n",
					     id, temp_rc ? -1 : batt_temp, temp_rc);
			return -EBUSY;
		}
	}
	ret = qcom_battmgr_oem_update_config(battmgr,
					     pmic_glink_session(oem->client),
					     id, data, size, NULL);
	mutex_unlock(&oem->policy_lock);
	mutex_unlock(&oem->config_lock);
	if (ret)
		return ret;
	dev_info(battmgr->dev, "YLP sent SoCCP config id=%u size=%u\n", id, size);
	return count;
}
static DEVICE_ATTR_WO(soccp_config_apply);

static struct attribute *qcom_battmgr_oem_attrs[] = {
	&dev_attr_soccp_events.attr,
	&dev_attr_soccp_get.attr,
	&dev_attr_soccp_set.attr,
	&dev_attr_soccp_config.attr,
	&dev_attr_soccp_config_apply.attr,
	NULL,
};

static const struct attribute_group qcom_battmgr_oem_group = {
	.attrs = qcom_battmgr_oem_attrs,
};

const struct power_supply_desc *
qcom_battmgr_oem_prepare_psy_desc(struct device *dev,
				  const struct power_supply_desc *src,
				  const char *ylp_name)
{
	struct power_supply_desc *desc;

	if (!ylp_w00_machine())
		return src;

	desc = devm_kzalloc(dev, sizeof(*desc), GFP_KERNEL);
	if (!desc)
		return ERR_PTR(-ENOMEM);

	*desc = *src;
	desc->name = ylp_name;
	return desc;
}

bool qcom_battmgr_oem_status_fresh(struct qcom_battmgr *battmgr)
{
	return READ_ONCE(battmgr->oem.ylp_status_fresh);
}

bool qcom_battmgr_oem_notify_retry(void)
{
	return ylp_notify_retry;
}

void qcom_battmgr_oem_guard_kick(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;

	if (oem->ylp_guard_enabled)
		mod_delayed_work(system_unbound_wq, &oem->thermal_work,
				 msecs_to_jiffies(YLP_GUARD_POLL_MS));
}

void qcom_battmgr_oem_init(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	int i;

	mutex_init(&oem->policy_lock);
	mutex_init(&oem->transaction);
	mutex_init(&oem->config_lock);
	spin_lock_init(&oem->lock);
	init_completion(&oem->ack);
	for (i = 0; i < YLP_TZ_COUNT; i++)
		oem->ylp_tz_temp[i] = -1;
	oem->ylp_test_tz_idx = -1;
}

void qcom_battmgr_oem_register_bat_sysfs(struct qcom_battmgr *battmgr)
{
	int ret;

	ret = devm_device_add_group(&battmgr->bat_psy->dev,
				    &qcom_battmgr_ylp_bat_group);
	if (ret)
		dev_warn(battmgr->dev,
			 "failed to add battery compat attributes: %d\n", ret);
}

int qcom_battmgr_oem_setup_guard(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	int ret;

	if (!ylp_w00_machine())
		return 0;

	ret = devm_delayed_work_autocancel(battmgr->dev, &oem->ylp_poll_work,
					   qcom_battmgr_ylp_poll_work);
	if (ret)
		return ret;
	oem->ylp_poll_inited = true;
	if (ylp_thermal_guard) {
		ret = devm_delayed_work_autocancel(battmgr->dev,
						   &oem->thermal_work,
						   qcom_battmgr_thermal_work);
		if (ret)
			return ret;
		oem->thermal_work_inited = true;
		oem->ylp_guard_enabled = true;
	}
	return 0;
}

int qcom_battmgr_oem_probe(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	struct device *dev = battmgr->dev;
	int ret;

	if (!ylp_w00_machine() || !ylp_soccp_observe)
		return 0;

	INIT_DELAYED_WORK(&oem->announce, qcom_battmgr_oem_announce);
	oem->announce_inited = true;
	oem->sync_enabled = ylp_soccp_charge_sync;
	oem->dc_sync_enabled = ylp_soccp_dc_sync;
	oem->dc_auto_enabled = ylp_soccp_dc_auto;
	oem->dc_guard_enabled = ylp_soccp_dc_guard;
	oem->batt_sync_enabled = ylp_soccp_batt_sync;
	oem->enabled = ylp_soccp_link_up;
	if (ylp_soccp_dc_auto) {
		ret = devm_delayed_work_autocancel(dev, &oem->dc_work,
						   qcom_battmgr_oem_dc_work);
		if (ret)
			return ret;
		oem->dc_work_inited = true;
	}
	oem->client = devm_pmic_glink_client_alloc(dev, YLP_OEM_OWNER,
						   qcom_battmgr_oem_receive,
						   qcom_battmgr_oem_pdr_notify,
						   battmgr);
	if (IS_ERR(oem->client)) {
		dev_warn(dev, "failed to allocate SoCCP OEM client: %ld\n",
			 PTR_ERR(oem->client));
		oem->client = NULL;
		oem->enabled = false;
	} else {
		qcom_battmgr_wls_probe(battmgr);
		if (oem->batt_sync_enabled) {
			ret = devm_delayed_work_autocancel(dev,
							   &oem->batt_work,
							   qcom_battmgr_oem_batt_work);
			if (ret)
				return ret;
			oem->batt_work_inited = true;
		}
		ret = devm_device_add_group(dev, &qcom_battmgr_oem_group);
		if (ret)
			dev_warn(dev, "failed to add SoCCP attributes: %d\n", ret);
	}
	return 0;
}

void qcom_battmgr_oem_start(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;

	if (oem->client)
		pmic_glink_client_register(oem->client);
	if (oem->ylp_poll_inited)
		mod_delayed_work(system_unbound_wq, &oem->ylp_poll_work,
				 msecs_to_jiffies(YLP_POLL_MS));
	if (oem->client && oem->dc_work_inited)
		mod_delayed_work(system_unbound_wq, &oem->dc_work,
				 msecs_to_jiffies(YLP_DC_AUTO_POLL_MS));
}

void qcom_battmgr_oem_disable(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;
	unsigned long flags;

	spin_lock_irqsave(&oem->lock, flags);
	oem->enabled = false;
	spin_unlock_irqrestore(&oem->lock, flags);
}

void qcom_battmgr_oem_unregister_client(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;

	if (oem->client)
		pmic_glink_client_unregister(oem->client);
}

void qcom_battmgr_oem_cancel_work(struct qcom_battmgr *battmgr)
{
	struct qcom_battmgr_oem *oem = &battmgr->oem;

	if (oem->ylp_poll_inited)
		cancel_delayed_work_sync(&oem->ylp_poll_work);
	if (oem->thermal_work_inited)
		cancel_delayed_work_sync(&oem->thermal_work);
	if (oem->announce_inited)
		cancel_delayed_work_sync(&oem->announce);
	if (oem->dc_work_inited)
		cancel_delayed_work_sync(&oem->dc_work);
	if (oem->batt_work_inited)
		cancel_delayed_work_sync(&oem->batt_work);
	if (oem->wls_works_inited) {
		cancel_delayed_work_sync(&oem->wls_config_work);
		cancel_work_sync(&oem->wls_acc_work);
	}
	qcom_battmgr_wls_cleanup(battmgr);
}
