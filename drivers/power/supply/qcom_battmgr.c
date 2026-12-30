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

#include "ylp-w00-thermal-config.h"

#define BATTMGR_CHEMISTRY_LEN	4
#define BATTMGR_STRING_LEN	128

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
#define YLP_OEM_REAL_TYPE_OCP	7
#define YLP_OEM_PAYLOAD_SIZE	96
#define YLP_OEM_DC_STATE_SIZE	80
#define YLP_OEM_DC_DTS_SIZE	5676
#define YLP_OEM_MAX_CONFIG_SIZE	8000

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

#define YLP_NOTIFY_RETRY_MIN_MS	2000
#define YLP_NOTIFY_RETRY_MAX_MS	30000

/* Battery current is reported in mA; ignore transient near-zero readings. */
#define YLP_STATUS_MIN_CURRENT_MA	100

/* Battery TEMP is reported in tenths of a degree Celsius. */
#define YLP_GUARD_TEMP_STEP	450	/* 45.0 C: first FCC step down */
#define YLP_GUARD_TEMP_HALF	500	/* 50.0 C: half FCC */
#define YLP_GUARD_TEMP_MAX	550	/* 55.0 C: minimum FCC */
#define YLP_GUARD_HYST		30	/* 3.0 C recovery hysteresis */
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
#define YLP_DC_GUARD_TEMP_MIN	150
#define YLP_DC_GUARD_TEMP_MAX	450
#define YLP_DC_GUARD_TEMP_DISABLE_LOW	50
/* Stock direct-charge taper starts at 45 C; disable at 46 C until <=45 C. */
#define YLP_DC_GUARD_TEMP_DISABLE_HIGH	460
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

/*
 * External charger/USB/hot-pocket/wireless thermistor guard.  Thermal zone
 * temperatures are in millidegrees Celsius; thresholds are conservative
 * and throttled before the 95 C PMIC passive trip.  The wireless coil
 * thermistor reads around 41 C while idle on YLP-W00, so its steps start
 * 5 C higher than the charger and USB port.
 */
enum ylp_thermal_zone_id {
	YLP_TZ_CHARGER,
	YLP_TZ_USB_PORT,
	YLP_TZ_HOT_POCK,
	YLP_TZ_WIRELESS,
	YLP_TZ_COUNT,
};

struct ylp_thermal_zone_guard {
	const char *name;
	int temp_step;
	int temp_half;
	int temp_max;
};

static const struct ylp_thermal_zone_guard ylp_tz_guards[YLP_TZ_COUNT] = {
	[YLP_TZ_CHARGER] = { "charger", 50000, 60000, 70000 },
	[YLP_TZ_USB_PORT] = { "usb_port", 50000, 60000, 70000 },
	[YLP_TZ_HOT_POCK] = { "hot_pock", 45000, 55000, 65000 },
	[YLP_TZ_WIRELESS] = { "wireless", 55000, 65000, 75000 },
};

#define YLP_EXT_GUARD_HYST	3000	/* 3.0 C recovery hysteresis */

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

struct qcom_battmgr_oem_sync_item {
	u32 property;
	u32 value;
};

struct qcom_battmgr_oem_event {
	u64 ns;
	u32 id;
	u32 size;
	u8 data[YLP_OEM_PAYLOAD_SIZE];
};

/*
 * Stock adsp_charge.ko sync sequence over OEM_SET (0x10001): Buck defaults
 * from charger_glink_sync_work (with stock DTS honor,otg-type=1), followed
 * by SC/HSC direct-charge sysfs defaults.  Sending the SC/HSC enable_charger
 * property (0x300 / 0x380) last in each group lets SoCCP's icm_core
 * re-evaluate direct charging with its sub-enables and ichg_ratio=100 set.
 */
static const struct qcom_battmgr_oem_sync_item ylp_charge_sync_items[] = {
	{ 0x200, 1 },
	{ 0x601, 0 },
	{ 0x100, 0 },
	{ 0x101, 1 },
	{ 0x103, 2300 },
	{ 0x009, 0 },
	{ 0x301, 1 },
	{ 0x302, 1 },
	{ 0x30c, 100 },
	{ 0x300, 1 },
	{ 0x381, 1 },
	{ 0x382, 1 },
	{ 0x385, 100 },
	{ 0x380, 1 },
};

/*
 * Stock DC sysfs-state configs 12 (SC) and 13 (HSC), reconstructed from
 * dc_sc_adsp_probe()/dc_hsc_adsp_probe() in stock adsp_charge.ko.  Stock
 * sends these even when dts_location == 1.  The 5676-byte DTS configs 4/5
 * are only sent by stock when dts_location != 1 and are staged separately
 * through the soccp_config sysfs node.
 */
static const u8 ylp_dc_sc_sysfs_state[YLP_OEM_DC_STATE_SIZE] = {
	[0x0c] = 1, [0x10] = 1, [0x14] = 1, [0x1c] = 100,
};

static const u8 ylp_dc_hsc_sysfs_state[YLP_OEM_DC_STATE_SIZE] = {
	[0x0c] = 1, [0x10] = 1, [0x14] = 1, [0x1c] = 100,
};

/*
 * Stock adsp_charge.ko charger_dts_glink_sync_work() sends config 2 (184 B)
 * built by charge_probe() from the honor,charger_adsp DT node.  Values below
 * match the shipped YLP-W00 overlay (fragment@147) plus the driver defaults
 * for properties absent from the overlay.
 */
static const u8 ylp_charger_dts_config[184] = {
	/* otg-type=1, otg-wls-type=0, is_usb_real_type=1, enable_shipmode=1 */
	0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
	/* retry_time_s=3, retry_cnt=15, ibat_th_min=1000 */
	0x03, 0x00, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00,
	0xe8, 0x03, 0x00, 0x00,
	/* q4_discharge_test_para (20 x s32) */
	0x01, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00,
	0xe8, 0x03, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00,
	0x0c, 0xfe, 0xff, 0xff, 0x14, 0x00, 0x00, 0x00,
	0xf4, 0x01, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x37, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00,
	0xe8, 0x03, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00,
	0x0c, 0xfe, 0xff, 0xff, 0x14, 0x00, 0x00, 0x00,
	0xf4, 0x01, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x32, 0x00, 0x00, 0x00,
	/* buck_mode_type defaults: 30, 500, 0, 500, 0, 500 */
	0x1e, 0x00, 0x00, 0x00, 0xf4, 0x01, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0xf4, 0x01, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0xf4, 0x01, 0x00, 0x00,
	/* term_exceed_eoc=350, term_exceed_time=1800,
	 * force_stop_charge_time=5400, soft_min_termination_current=-600,
	 * smart_recharge_support=1
	 */
	0x5e, 0x01, 0x00, 0x00, 0x08, 0x07, 0x00, 0x00,
	0x18, 0x15, 0x00, 0x00, 0xa8, 0xfd, 0xff, 0xff,
	0x01, 0x00, 0x00, 0x00,
	/* cv_status_time=10,50,100; dpdm_protect_gpio=0,0,0,0;
	 * use_single_for_done=1
	 */
	0x0a, 0x00, 0x00, 0x00, 0x32, 0x00, 0x00, 0x00,
	0x64, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
};

static_assert(sizeof(ylp_charger_dts_config) == 184);

/*
 * Stock adsp_battery.ko dts_glink_sync_work() sends OEM config 9 (1256 bytes)
 * built by adsp_battery_probe() from the shipped YLP-W00 overlay-2
 * battery_ui_capacity node (fragment@148) plus driver defaults.  SoCCP requires
 * the exact 0x4e8 layout; keep the offsets documented in u32 word units.
 */
#define YLP_BATT_UI_CFG_WORDS (1256 / 4)
static const u32 ylp_battery_ui_config[YLP_BATT_UI_CFG_WORDS] = {
	/* soc_at_term, soc_coefficient, soc_coefficient2, soc_raw_threshold */
	[0x000 / 4] = 100, [0x004 / 4] = 100, [0x008 / 4] = 100,
	[0x00c / 4] = 10000,
	/* vth_correct_en=0, super_power_saving_coefficient=0, super_volt_min=3450 */
	[0x018 / 4] = 3450,
	/* charging_interval_para: (0,5,1000ms),(5,10,2000ms),(10,100,5000ms) */
	[0x030 / 4] = 500, [0x034 / 4] = 1000,
	[0x038 / 4] = 500, [0x03c / 4] = 1000, [0x040 / 4] = 2000,
	[0x044 / 4] = 1000, [0x048 / 4] = 10000, [0x04c / 4] = 5000,
	/* discharging_interval_para: (0,10,3000ms),(10,95,6000ms),(95,100,15000ms) */
	[0x090 / 4] = 1000, [0x094 / 4] = 3000,
	[0x098 / 4] = 1000, [0x09c / 4] = 9500, [0x0a0 / 4] = 6000,
	[0x0a4 / 4] = 9500, [0x0a8 / 4] = 10000, [0x0ac / 4] = 15000,
	/* vbat_min_para[8], lt_en/lt params and low-temp cmdline fields stay 0 */
	[0x1d0 / 4] = 1, /* soc_cv_en */
	/* entry 0: dis_chg_ui_cfg (0,0),(9700,10000); chg_ui_cfg (0,0),(9600,10000),(9700,10000) */
	[0x1dc / 4] = 9700, [0x1e0 / 4] = 10000,
	[0x224 / 4] = 2,
	[0x230 / 4] = 9600, [0x234 / 4] = 10000,
	[0x238 / 4] = 9700, [0x23c / 4] = 10000,
	[0x278 / 4] = 3, [0x27c / 4] = 1,
	/* entry 1 (hota) absent in overlay: counts default 10, flag 0 */
	[0x2d0 / 4] = 10, [0x324 / 4] = 10,
	/* entry 2 custchg: dis/chg curve (500,0),(8500,8000),(9700,10000) */
	[0x32c / 4] = 500, [0x334 / 4] = 8500, [0x338 / 4] = 8000,
	[0x33c / 4] = 9700, [0x340 / 4] = 10000,
	[0x37c / 4] = 3,
	[0x380 / 4] = 500, [0x388 / 4] = 8500, [0x38c / 4] = 8000,
	[0x390 / 4] = 9700, [0x394 / 4] = 10000,
	[0x3d0 / 4] = 3, [0x3d4 / 4] = 1,
	/* soc_curve_smooth: "0","10000","1000","300" -> stored {0,10000,300,1000} */
	[0x3dc / 4] = 10000, [0x3e0 / 4] = 300, [0x3e4 / 4] = 1000,
	[0x478 / 4] = 1,
	/* custchg_soc_thd={7000,8000,9000}; custchg_soc_delta={1000,500,0} */
	[0x47c / 4] = 7000, [0x480 / 4] = 8000, [0x484 / 4] = 9000,
	[0x4a4 / 4] = 1000, [0x4a8 / 4] = 500,
	[0x4cc / 4] = 3,
	/* custchg_full_delta_thd=200, custchg_valid_delta_thd=1500 */
	[0x4d0 / 4] = 200, [0x4d4 / 4] = 1500,
};
static_assert(sizeof(ylp_battery_ui_config) == 1256);

/* YLP-W00 stock adsp_dts wireless/reverse-charge configs (Magic-Pencil TX). */

static const u8 ylp_wls_priority_config[16] = {
	0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x01, 0x00, 0x00, 0x00,
};

static const u8 ylp_wls_psy_config[80] = {
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x0a, 0x00, 0x00, 0x00, 0x15, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
	0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static const u8 ylp_wls_acc_tx_config[86] = {
	0x01, 0x05, 0x2c, 0x01, 0x68, 0x10, 0x9c, 0x18, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x01, 0x00, 0x0a, 0x00, 0x05, 0x00, 0xb4, 0x00, 0xb0, 0x04,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0x0a, 0x00,
	0x05, 0x00, 0xc0, 0x12, 0xb0, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x32, 0x00, 0x09, 0x00, 0x88, 0x13, 0xc8, 0x00, 0x00, 0x00, 0x0a, 0x00,
	0x28, 0x23, 0x78, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00,
};

static const u8 ylp_wls_cps8601_tx_config[156] = {
	0x54, 0x4f, 0x50, 0x5f, 0x51, 0x55, 0x50, 0x5f, 0x31, 0x5f, 0x53, 0x45,
	0x5f, 0x33, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x41, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x45, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x01, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x15, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
	0x06, 0x00, 0x00, 0x00, 0x15, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00,
	0x15, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x0a, 0x00, 0x00, 0x00, 0x12, 0x00, 0x00, 0x00, 0x08, 0x07, 0x00, 0x00,
	0x20, 0x08, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
};

static const u8 ylp_wls_mt5806_tx_config[156] = {
	0x54, 0x4f, 0x50, 0x5f, 0x51, 0x55, 0x50, 0x5f, 0x31, 0x5f, 0x53, 0x45,
	0x5f, 0x33, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x2b, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x45, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x01, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x15, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
	0x06, 0x00, 0x00, 0x00, 0x15, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00,
	0x15, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x05, 0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00, 0x08, 0x07, 0x00, 0x00,
	0x20, 0x08, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
};

static const u8 ylp_wls_reverse_charge_config[1264] = {
	0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0xdc, 0x05, 0x00, 0x00, 0x8c, 0x0a, 0x00, 0x00, 0xb8, 0x0b, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x2c, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00,
	0x0a, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x32, 0x00, 0x00, 0x00, 0x88, 0x13, 0x00, 0x00, 0xe8, 0x03, 0x00, 0x00,
	0x28, 0x23, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x98, 0x3a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x32, 0x00, 0x00, 0x00, 0x46, 0x00, 0x00, 0x00, 0x88, 0x13, 0x00, 0x00,
	0xd0, 0x07, 0x00, 0x00, 0x28, 0x23, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x98, 0x3a, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0xa0, 0x0f, 0x00, 0x00, 0x46, 0x00, 0x00, 0x00, 0x50, 0x00, 0x00, 0x00,
	0x88, 0x13, 0x00, 0x00, 0xd0, 0x07, 0x00, 0x00, 0x28, 0x23, 0x00, 0x00, 0xdc, 0x05, 0x00, 0x00,
	0x98, 0x3a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xa0, 0x0f, 0x00, 0x00, 0x50, 0x00, 0x00, 0x00,
	0x64, 0x00, 0x00, 0x00, 0x88, 0x13, 0x00, 0x00, 0xd0, 0x07, 0x00, 0x00, 0x28, 0x23, 0x00, 0x00,
	0x8c, 0x0a, 0x00, 0x00, 0x98, 0x3a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x70, 0x17, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x32, 0x00, 0x00, 0x00, 0x88, 0x13, 0x00, 0x00,
	0xe8, 0x03, 0x00, 0x00, 0x40, 0x1f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x98, 0x3a, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x32, 0x00, 0x00, 0x00, 0x46, 0x00, 0x00, 0x00,
	0x88, 0x13, 0x00, 0x00, 0xd0, 0x07, 0x00, 0x00, 0x40, 0x1f, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x98, 0x3a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xa0, 0x0f, 0x00, 0x00, 0x46, 0x00, 0x00, 0x00,
	0x50, 0x00, 0x00, 0x00, 0x88, 0x13, 0x00, 0x00, 0xd0, 0x07, 0x00, 0x00, 0x40, 0x1f, 0x00, 0x00,
	0xdc, 0x05, 0x00, 0x00, 0x98, 0x3a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xa0, 0x0f, 0x00, 0x00,
	0x50, 0x00, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0x88, 0x13, 0x00, 0x00, 0xd0, 0x07, 0x00, 0x00,
	0x40, 0x1f, 0x00, 0x00, 0x8c, 0x0a, 0x00, 0x00, 0x98, 0x3a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x64, 0x19, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00,
	0x88, 0x13, 0x00, 0x00, 0xe8, 0x03, 0x00, 0x00, 0x28, 0x23, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x98, 0x3a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x64, 0x00, 0x00, 0x00, 0x88, 0x13, 0x00, 0x00, 0xe8, 0x03, 0x00, 0x00, 0x40, 0x1f, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x98, 0x3a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
};

enum qcom_battmgr_variant {
	QCOM_BATTMGR_SC8280XP,
	QCOM_BATTMGR_SM8350,
	QCOM_BATTMGR_SM8550,
	QCOM_BATTMGR_X1E80100,
};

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

#define BATTMGR_BAT_PROPERTY_GET	0x30
#define BATTMGR_BAT_PROPERTY_SET	0x31
#define BATT_STATUS			0
#define BATT_HEALTH			1
#define BATT_PRESENT			2
#define BATT_CHG_TYPE			3
#define BATT_CAPACITY			4
#define BATT_SOH			5
#define BATT_VOLT_OCV			6
#define BATT_VOLT_NOW			7
#define BATT_VOLT_MAX			8
#define BATT_CURR_NOW			9
#define BATT_CHG_CTRL_LIM		10
#define BATT_CHG_CTRL_LIM_MAX		11
#define BATT_TEMP			12
#define BATT_TECHNOLOGY			13
#define BATT_CHG_COUNTER		14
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

#define BATTMGR_USB_PROPERTY_GET	0x32
#define BATTMGR_USB_PROPERTY_SET	0x33
#define USB_ONLINE			0
#define USB_VOLT_NOW			1
#define USB_VOLT_MAX			2
#define USB_CURR_NOW			3
#define USB_CURR_MAX			4
#define USB_INPUT_CURR_LIMIT		5
#define USB_TYPE			6
#define USB_ADAP_TYPE			7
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
	bool ylp_poll_inited;
	bool thermal_work_inited;

	struct thermal_cooling_device *cooling_dev;
	u32 *thermal_levels;
	int num_thermal_levels;
	u32 thermal_fcc_step;
	u32 thermal_fcc_ua;
	int curr_thermal_level;
	bool cooling_setup_done;
	/* Highest state requested by the thermal core; guards against override. */
	int thermal_core_level;
	struct mutex thermal_lock;

	u32 restrict_fcc_ua;
	bool restrict_chg_en;
	u32 usb_icl_ua;
	bool usb_icl_set;
	u32 fcc_limit_ua;
	bool fcc_limit_set;
	bool charge_ctrl_en;
	bool charge_ctrl_en_valid;

	/* YLP-W00 SoCCP OEM GLINK handshake; inactive on other boards. */
	struct pmic_glink_client *oem_client;
	struct mutex oem_policy_lock;
	struct mutex oem_transaction;
	spinlock_t oem_lock;
	struct completion oem_ack;
	struct delayed_work oem_announce;
	bool oem_announce_inited;
	bool oem_dc_work_inited;
	bool oem_batt_work_inited;
	bool oem_enabled;
	bool oem_up;
	bool oem_faulted;
	bool oem_retired;
	bool oem_attempted;
	bool oem_pending;
	bool oem_ap_sent;
	bool oem_dts_sent;
	bool oem_thermal_sent;
	bool oem_dc_force_sent;
	bool oem_module_up_sent;
	bool oem_sync_enabled;
	u32 oem_attempts;
	u32 oem_transitions;
	u32 oem_opcode;
	u32 oem_property;
	int oem_error;
	int oem_ap_rc;
	int oem_sync_rc;
	int oem_module_up_rc;
	u32 oem_sync_done;
	u32 oem_sync_failed_prop;
	u32 oem_retry_count;
	u32 oem_event_count;
	struct qcom_battmgr_oem_event oem_events[YLP_OEM_EVENT_HISTORY];
	struct mutex oem_config_lock;
	u8 oem_config_data[YLP_OEM_MAX_CONFIG_SIZE];
	u32 oem_config_id;
	u32 oem_config_size;
	u32 oem_config_offset;
	bool oem_config_staged;
	bool oem_dc_sync_enabled;
	bool oem_dc_auto_enabled;
	bool oem_dc_auto_sent;
	u32 oem_dc_auto_real_type;
	u8 oem_dc_prearm_state;
	u8 oem_dc_prearm_attempts;
	int oem_dc_prearm_rc;
	u32 oem_dc_prearm_count;
	int oem_dc_sync_rc;
	u32 oem_dc_configs_sent;
	int oem_dts_sync_rc;
	u32 oem_dts_configs_sent;
	bool oem_batt_sync_enabled;
	bool oem_batt_sent;
	int oem_batt_sync_rc;
	u32 oem_batt_configs_sent;
	u32 oem_batt_retries;
	struct delayed_work oem_batt_work;
	struct delayed_work oem_dc_work;
	int oem_thermal_sync_rc;
	u32 oem_thermal_configs_sent;
	bool oem_dc_guard_enabled;
	bool oem_dc_guard_off;
	int oem_dc_guard_temp;
	u8 oem_dc_prearm_failures;
	int oem_dc_real_rc;
	u32 oem_dc_real_fail;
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
	u32 oem_last_16_size;
	u8 oem_last_16[YLP_OEM_PAYLOAD_SIZE];
	u32 oem_last_42_size;
	u8 oem_last_42[YLP_OEM_PAYLOAD_SIZE];
	u32 oem_notify_raw_count;
	u32 oem_notify_last_type;
	u32 oem_notify_last_len;
	u32 oem_notify_bad_len;
	u32 oem_reply_size;
	u8 oem_reply[512];
	u32 oem_get_last_property;
	u32 oem_get_last_size;
	u8 oem_get_last_data[512];
	u32 oem_set_last_property;
	u32 oem_set_last_value;
	int oem_set_last_rc;
	u32 oem_set_count;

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
	int thermal_guard_state;
	struct thermal_zone_device *ylp_tz[YLP_TZ_COUNT];
	int ylp_tz_state[YLP_TZ_COUNT];
	int ylp_tz_temp[YLP_TZ_COUNT];
	int ylp_ext_guard_state;
	bool ylp_ext_dc_off;
	u8 ylp_temp_fail_streak;
	u32 ylp_guard_apply_fail;
	u32 ylp_guard_dc_fallback;
	unsigned long ylp_cooling_retry;
	struct mutex cooling_setup_lock;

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

	/* Read-only YLP-W00 battery request/notification diagnostics. */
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

	/*
	 * @lock is used to prevent concurrent power supply requests to the
	 * firmware, as it then stops responding.
	 */
	struct mutex lock;
};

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

static int qcom_battmgr_request_property(struct qcom_battmgr *battmgr, int opcode,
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
	 * charger insertion.  ylp_poll_work refreshes them from OEM glink
	 * property 7; keep those live cache values instead of overwriting them
	 * with the stale property values on every sysfs read.
	 */
	if (READ_ONCE(battmgr->ylp_status_fresh) &&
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

static bool qcom_battmgr_ylp_active_charging(struct qcom_battmgr *battmgr)
{
	int ret;

	if (!ylp_status_quirk || !of_machine_is_compatible("honor,ylp-w00"))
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
		if (qcom_battmgr_ylp_active_charging(battmgr))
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

static int qcom_battmgr_apply_thermal_level(struct qcom_battmgr *battmgr,
					    int state)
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

/*
 * Conservative battery temperature guard used only on YLP-W00 in addition
 * to the standard thermal-core cooling requests.  The effective cooling
 * level is the maximum of this guard and the thermal core request, so a
 * cooling battery cannot undo a PMIC/charger thermal throttle.
 * States: 0 = full FCC, 1 = max FCC - one step, half = max/2, max = minimum.
 */
static int qcom_battmgr_ylp_guard_target_ranges(int temp, int cur, int max,
						int temp_step, int temp_half,
						int temp_max, int hyst)
{
	int half;

	if (max <= 0)
		return 0;
	if (cur < 0 || cur > max)
		cur = 0;
	half = max / 2;
	if (half < 1)
		half = 1;
	if (half > max)
		half = max;

	if (temp >= temp_max)
		return max;
	if (temp >= temp_half) {
		if (cur == max && temp >= temp_max - hyst)
			return max;
		return half;
	}
	if (temp >= temp_step) {
		if (cur > 1 && temp >= temp_half - 2 * hyst)
			return cur;
		return 1;
	}
	if (temp <= temp_step - hyst)
		return 0;
	if (temp <= temp_half - hyst)
		return cur > 1 ? 1 : cur;
	return cur;
}

static int qcom_battmgr_ylp_guard_target(int temp, int cur, int max)
{
	return qcom_battmgr_ylp_guard_target_ranges(temp, cur, max,
						    YLP_GUARD_TEMP_STEP,
						    YLP_GUARD_TEMP_HALF,
						    YLP_GUARD_TEMP_MAX,
						    YLP_GUARD_HYST);
}

static int qcom_battmgr_ylp_read_tz(struct qcom_battmgr *battmgr, int idx,
				    int *temp)
{
	struct thermal_zone_device *tz = battmgr->ylp_tz[idx];
	int ret;

	if (!tz) {
		tz = thermal_zone_get_zone_by_name(ylp_tz_guards[idx].name);
		if (IS_ERR(tz)) {
			WRITE_ONCE(battmgr->ylp_tz_temp[idx], -1);
			return PTR_ERR(tz);
		}
		battmgr->ylp_tz[idx] = tz;
	}

	ret = thermal_zone_get_temp(tz, temp);
	if (ret) {
		WRITE_ONCE(battmgr->ylp_tz_temp[idx], -1);
		return ret;
	}
	if (*temp < YLP_TZ_TEMP_VALID_MIN || *temp > YLP_TZ_TEMP_VALID_MAX) {
		WRITE_ONCE(battmgr->ylp_tz_temp[idx], -1);
		return -ERANGE;
	}
	WRITE_ONCE(battmgr->ylp_tz_temp[idx], *temp);

	return 0;
}

static int qcom_battmgr_ylp_ext_guard_update(struct qcom_battmgr *battmgr,
					     int max, bool *dc_off,
					     int test_idx, int test_temp_mc)
{
	bool invalid = false;
	int target = 0;
	int i;

	for (i = 0; i < YLP_TZ_COUNT; i++) {
		const struct ylp_thermal_zone_guard *guard = &ylp_tz_guards[i];
		int state, temp, ret;

		if (i == test_idx && test_idx >= 0) {
			ret = 0;
			temp = test_temp_mc;
			WRITE_ONCE(battmgr->ylp_tz_temp[i], temp);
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
			target = max(target, battmgr->ylp_tz_state[i]);
			continue;
		}

		state = qcom_battmgr_ylp_guard_target_ranges(temp,
							     battmgr->ylp_tz_state[i],
							     max, guard->temp_step,
							     guard->temp_half,
							     guard->temp_max,
							     YLP_EXT_GUARD_HYST);
		battmgr->ylp_tz_state[i] = state;
		target = max(target, state);
	}

	WRITE_ONCE(battmgr->ylp_ext_guard_state, target);
	*dc_off = invalid || target > 0;
	WRITE_ONCE(battmgr->ylp_ext_dc_off, *dc_off);

	return target;
}

static bool qcom_battmgr_ylp_dc_temp_allowed(int temp)
{
	return temp >= YLP_DC_GUARD_TEMP_MIN && temp <= YLP_DC_GUARD_TEMP_MAX;
}

static bool qcom_battmgr_ylp_dc_temp_disable(int temp)
{
	return temp < YLP_DC_GUARD_TEMP_DISABLE_LOW ||
	       temp >= YLP_DC_GUARD_TEMP_DISABLE_HIGH;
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

static int qcom_battmgr_setup_cooling(struct qcom_battmgr *battmgr);

static void qcom_battmgr_ylp_poll_work(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr,
						    ylp_poll_work);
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

		if (battmgr->oem_client)
			ret_oem = qcom_battmgr_oem_get_prop(battmgr,
					pmic_glink_session(battmgr->oem_client),
					7, sizeof(oem_buf), oem_buf, &oem_got);
		if (!ret_oem && oem_got >= sizeof(oem_buf)) {
			u32 soc = get_unaligned_le32(oem_buf + 4);
			u32 rm = get_unaligned_le32(oem_buf + 32);
			u32 fcc = get_unaligned_le32(oem_buf + 44);

			if (soc > 0 && soc <= 10000 &&
			    rm > 0 && rm <= 1000000 &&
			    fcc > 0 && fcc <= 100000) {
				mutex_lock(&battmgr->lock);
				WRITE_ONCE(battmgr->ylp_status_fresh, true);
				cap_percent = soc / 100;
				cap_counter = rm * 1000U;
				battmgr->status.percent = cap_percent;
				battmgr->status.capacity = cap_counter;
				battmgr->info.charge_count = cap_counter;
				battmgr->info.last_full_capacity = fcc * 1000U;
				battmgr->ylp_prop7_ok++;
				battmgr->ylp_prop7_streak = 0;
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
			battmgr->ylp_prop7_fail++;
			/*
			 * A transient OEM link/property failure must not make the
			 * battery report jump back to the frozen property-GET
			 * snapshot.  Keep the last live prop7 values for a bounded
			 * window, then fall back to the legacy property path.
			 */
			if (READ_ONCE(battmgr->ylp_status_fresh) &&
			    battmgr->ylp_prop7_streak < YLP_PROP7_MAX_MISS) {
				battmgr->ylp_prop7_streak++;
				mutex_lock(&battmgr->lock);
				cap_percent = battmgr->status.percent;
				cap_counter = battmgr->info.charge_count;
				mutex_unlock(&battmgr->lock);
				ret_cap = 0;
				ret_cnt = 0;
				dev_warn_ratelimited(battmgr->dev,
						     "YLP prop7 read failed (%d), keeping live capacity (miss %u/%u)\n",
						     ret_oem, battmgr->ylp_prop7_streak,
						     YLP_PROP7_MAX_MISS);
			} else {
				mutex_lock(&battmgr->lock);
				WRITE_ONCE(battmgr->ylp_status_fresh, false);
				battmgr->ylp_prop7_fallbacks++;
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
		if (!battmgr->ylp_online_valid) {
			battmgr->ylp_online_valid = true;
			battmgr->ylp_online_last = online;
		} else if (battmgr->ylp_online_last != (int)online) {
			battmgr->ylp_online_last = online;
			usb_changed = true;
		}
	}
	if (ylp_capacity_poll && !ret_cap && cap_percent <= 100) {
		u32 last_percent = READ_ONCE(battmgr->ylp_cap_last_percent);

		if (!battmgr->ylp_cap_valid) {
			battmgr->ylp_cap_valid = true;
			WRITE_ONCE(battmgr->ylp_cap_last_percent, cap_percent);
			WRITE_ONCE(battmgr->ylp_cap_last_counter,
				   ret_cnt ? 0 : cap_counter);
		} else if (last_percent != cap_percent) {
			WRITE_ONCE(battmgr->ylp_cap_last_percent, cap_percent);
			WRITE_ONCE(battmgr->ylp_cap_last_counter,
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
		WRITE_ONCE(battmgr->ylp_cap_events,
			   READ_ONCE(battmgr->ylp_cap_events) + 1);
		atomic64_inc(&battmgr->changed_bat);
		dev_info(battmgr->dev,
			 "YLP capacity refreshed: %u%% counter=%u, notify battery\n",
			 READ_ONCE(battmgr->ylp_cap_last_percent),
			 READ_ONCE(battmgr->ylp_cap_last_counter));
		power_supply_changed(battmgr->bat_psy);
	}

reschedule:
	mod_delayed_work(system_unbound_wq, &battmgr->ylp_poll_work,
			 msecs_to_jiffies(YLP_POLL_MS));
}

static bool qcom_battmgr_ylp_test_active(struct qcom_battmgr *battmgr)
{
	unsigned long expires;

	if (!READ_ONCE(battmgr->ylp_test_active))
		return false;
	expires = READ_ONCE(battmgr->ylp_test_expires);
	if (time_before(jiffies, expires))
		return true;

	WRITE_ONCE(battmgr->ylp_test_active, false);
	WRITE_ONCE(battmgr->ylp_test_temp_valid, false);
	WRITE_ONCE(battmgr->ylp_test_temp_invalid, false);
	WRITE_ONCE(battmgr->ylp_test_no_cooling, false);
	WRITE_ONCE(battmgr->ylp_test_power_valid, false);
	WRITE_ONCE(battmgr->ylp_test_tz_idx, -1);
	dev_warn(battmgr->dev, "YLP guard selftest overrides expired\n");
	return false;
}

static void qcom_battmgr_thermal_work(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr,
						    thermal_work);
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

	if (!battmgr->service_up || !battmgr->ylp_guard_enabled)
		goto reschedule;

	test_active = qcom_battmgr_ylp_test_active(battmgr);
	if (test_active) {
		test_temp_valid = READ_ONCE(battmgr->ylp_test_temp_valid);
		test_temp_invalid = READ_ONCE(battmgr->ylp_test_temp_invalid);
		test_no_cooling = READ_ONCE(battmgr->ylp_test_no_cooling);
		test_power_valid = READ_ONCE(battmgr->ylp_test_power_valid);
		test_power_mw = READ_ONCE(battmgr->ylp_test_power_mw);
		test_tz_idx = READ_ONCE(battmgr->ylp_test_tz_idx);
		test_tz_temp_mc = READ_ONCE(battmgr->ylp_test_tz_temp_mc);
	}

	/*
	 * If cooling registration failed earlier (e.g. a transient firmware
	 * property read error), retry with a bounded backoff so the software
	 * guard can start applying FCC steps instead of staying degraded.
	 */
	if (!battmgr->cooling_dev && !battmgr->cooling_setup_done &&
	    time_after_eq(jiffies, battmgr->ylp_cooling_retry)) {
		battmgr->ylp_cooling_retry = jiffies + msecs_to_jiffies(30000);
		ret = qcom_battmgr_setup_cooling(battmgr);
		if (ret)
			dev_warn_ratelimited(battmgr->dev,
					     "YLP cooling setup retry failed: %d\n",
					     ret);
	}

	mutex_lock(&battmgr->lock);
	if (test_temp_valid) {
		ret_t = 0;
		temp = (int)READ_ONCE(battmgr->ylp_test_temp_dc);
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
		if (battmgr->ylp_temp_fail_streak < 255)
			battmgr->ylp_temp_fail_streak++;
		dev_warn_ratelimited(battmgr->dev,
				     "YLP thermal guard temp read failed: %d (streak=%u)\n",
				     ret_t, battmgr->ylp_temp_fail_streak);
	} else {
		battmgr->ylp_temp_fail_streak = 0;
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
		battmgr->ylp_power_fail_streak = 0;
		if (!ret_v && !ret_c && voltage_uv > 0) {
			WRITE_ONCE(battmgr->ylp_last_voltage_uv, voltage_uv);
			WRITE_ONCE(battmgr->ylp_last_current_ma, current_ma);
		}
		WRITE_ONCE(battmgr->ylp_last_power_mw, (int)power_mw);
		if (ylp_max_charge_power_mw) {
			u32 recover_mw = ylp_max_charge_power_mw > YLP_POWER_GUARD_HYST_MW ?
					 ylp_max_charge_power_mw - YLP_POWER_GUARD_HYST_MW :
					 ylp_max_charge_power_mw / 2;
			if (!READ_ONCE(battmgr->ylp_power_guard_off) &&
			    power_mw > ylp_max_charge_power_mw) {
				WRITE_ONCE(battmgr->ylp_power_guard_off, true);
				battmgr->ylp_power_guard_trips++;
				dev_warn(battmgr->dev,
					 "YLP power guard %u mW > %u mW: disable SC/HSC\n",
					 power_mw, ylp_max_charge_power_mw);
			} else if (READ_ONCE(battmgr->ylp_power_guard_off) &&
				   power_mw <= recover_mw) {
				WRITE_ONCE(battmgr->ylp_power_guard_off, false);
				battmgr->ylp_power_guard_recovers++;
				dev_info(battmgr->dev,
					 "YLP power guard recovered: %u mW <= %u mW\n",
					 power_mw, recover_mw);
			}
		}
	} else {
		if (battmgr->ylp_power_fail_streak < 255)
			battmgr->ylp_power_fail_streak++;
		if (battmgr->ylp_power_fail_streak >= YLP_POWER_FAIL_MAX_STREAK &&
		    ylp_max_charge_power_mw &&
		    !READ_ONCE(battmgr->ylp_power_guard_off)) {
			WRITE_ONCE(battmgr->ylp_power_guard_off, true);
			battmgr->ylp_power_guard_trips++;
			dev_warn(battmgr->dev,
				 "YLP power guard read failed %u polls: disable SC/HSC\n",
				 battmgr->ylp_power_fail_streak);
		}
		dev_warn_ratelimited(battmgr->dev,
				     "YLP power guard read failed: v=%d c=%d streak=%u\n",
				     ret_v, ret_c, battmgr->ylp_power_fail_streak);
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
	} else if (battmgr->ylp_temp_fail_streak >= 2) {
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
			battmgr->ylp_guard_apply_fail++;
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
			battmgr->ylp_guard_dc_fallback++;
		qcom_battmgr_ylp_dc_guard_update(battmgr,
						 temp_valid ? temp : 0,
						 temp_valid, true);
	} else {
		qcom_battmgr_ylp_dc_guard_update(battmgr,
						 temp_valid ? temp : 0,
						 temp_valid,
						 READ_ONCE(battmgr->ylp_power_guard_off) ||
						 ext_dc_off);
	}

reschedule:
	/*
	 * Safety polling must keep running during s2idle charging instead of
	 * being frozen.  PMIC GLINK requests are bounded by their own timeouts
	 * and a failed temperature read disables direct charge conservatively.
	 */
	if (battmgr->service_up && battmgr->ylp_guard_enabled)
		mod_delayed_work(system_unbound_wq, &battmgr->thermal_work,
				 msecs_to_jiffies(YLP_GUARD_POLL_MS));
}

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

static int qcom_battmgr_setup_cooling(struct qcom_battmgr *battmgr)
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

static ssize_t ylp_batt_diag_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	u64 last_ns, now_ns, age_ms = 0;
	unsigned long expires;
	bool selftest, cooling_ok;
	int guard_max;
	u32 remaining_ms = 0;

	if (!battmgr)
		return -ENODEV;

	expires = READ_ONCE(battmgr->ylp_test_expires);
	selftest = READ_ONCE(battmgr->ylp_test_active) &&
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
		READ_ONCE(battmgr->ylp_last_power_mw),
		ylp_max_charge_power_mw,
		READ_ONCE(battmgr->ylp_power_guard_off),
		READ_ONCE(battmgr->ylp_last_current_ma),
		READ_ONCE(battmgr->ylp_last_voltage_uv),
		READ_ONCE(battmgr->ylp_ext_guard_state),
		READ_ONCE(battmgr->ylp_ext_dc_off),
		READ_ONCE(battmgr->ylp_tz_temp[YLP_TZ_CHARGER]),
		READ_ONCE(battmgr->ylp_tz_temp[YLP_TZ_USB_PORT]),
		READ_ONCE(battmgr->ylp_tz_temp[YLP_TZ_HOT_POCK]),
		READ_ONCE(battmgr->ylp_tz_temp[YLP_TZ_WIRELESS]),
		ylp_capacity_poll,
		READ_ONCE(battmgr->ylp_cap_events),
		READ_ONCE(battmgr->ylp_cap_last_percent),
		READ_ONCE(battmgr->ylp_cap_last_counter),
		READ_ONCE(battmgr->ylp_status_fresh),
		READ_ONCE(battmgr->status.capacity),
		READ_ONCE(battmgr->info.last_full_capacity),
		battmgr->thermal_guard_state,
		guard_max,
		battmgr->thermal_core_level,
		cooling_ok,
		battmgr->num_thermal_levels,
		battmgr->ylp_guard_apply_fail,
		battmgr->ylp_temp_fail_streak,
		battmgr->ylp_power_guard_trips,
		battmgr->ylp_power_guard_recovers,
		battmgr->ylp_power_fail_streak,
		battmgr->ylp_tz_state[YLP_TZ_CHARGER],
		battmgr->ylp_tz_state[YLP_TZ_USB_PORT],
		battmgr->ylp_tz_state[YLP_TZ_HOT_POCK],
		battmgr->ylp_tz_state[YLP_TZ_WIRELESS],
		selftest,
		remaining_ms,
		battmgr->ylp_prop7_ok,
		battmgr->ylp_prop7_fail,
		battmgr->ylp_prop7_streak,
		battmgr->ylp_prop7_fallbacks,
		battmgr->ylp_guard_dc_fallback);
}
static DEVICE_ATTR_RO(ylp_batt_diag);

static ssize_t ylp_guard_selftest_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	unsigned long expires;
	u32 remaining_ms = 0;
	bool active;

	if (!battmgr || !battmgr->ylp_guard_enabled)
		return -ENODEV;
	expires = READ_ONCE(battmgr->ylp_test_expires);
	active = READ_ONCE(battmgr->ylp_test_active) &&
		 time_before(jiffies, expires);
	if (active)
		remaining_ms = jiffies_to_msecs(expires - jiffies);

	return sysfs_emit(buf,
			  "active=%u remaining_ms=%u temp_valid=%u temp_invalid=%u temp_dc=%d no_cooling=%u power_valid=%u power_mw=%u ext_idx=%d ext_temp_mc=%d\n",
			  active, remaining_ms,
			  READ_ONCE(battmgr->ylp_test_temp_valid),
			  READ_ONCE(battmgr->ylp_test_temp_invalid),
			  READ_ONCE(battmgr->ylp_test_temp_dc),
			  READ_ONCE(battmgr->ylp_test_no_cooling),
			  READ_ONCE(battmgr->ylp_test_power_valid),
			  READ_ONCE(battmgr->ylp_test_power_mw),
			  READ_ONCE(battmgr->ylp_test_tz_idx),
			  READ_ONCE(battmgr->ylp_test_tz_temp_mc));
}

static ssize_t ylp_guard_selftest_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct qcom_battmgr *battmgr = power_supply_get_drvdata(psy);
	char line[64], *rest, *cmd, *tok;
	s32 sval;
	u32 uval;
	int idx;
	bool active;
	unsigned long expires;

	if (!battmgr || !battmgr->ylp_guard_enabled)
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
		WRITE_ONCE(battmgr->ylp_test_active, false);
		WRITE_ONCE(battmgr->ylp_test_temp_valid, false);
		WRITE_ONCE(battmgr->ylp_test_temp_invalid, false);
		WRITE_ONCE(battmgr->ylp_test_no_cooling, false);
		WRITE_ONCE(battmgr->ylp_test_power_valid, false);
		WRITE_ONCE(battmgr->ylp_test_tz_idx, -1);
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
			WRITE_ONCE(battmgr->ylp_test_temp_valid, false);
			WRITE_ONCE(battmgr->ylp_test_temp_invalid, false);
		} else if (!strcmp(rest, "invalid")) {
			WRITE_ONCE(battmgr->ylp_test_temp_invalid, true);
			WRITE_ONCE(battmgr->ylp_test_temp_valid, false);
		} else {
			if (kstrtos32(rest, 10, &sval) ||
			    sval < YLP_BATT_TEMP_VALID_MIN ||
			    sval > YLP_BATT_TEMP_VALID_MAX)
				return -EINVAL;
			WRITE_ONCE(battmgr->ylp_test_temp_dc, sval);
			WRITE_ONCE(battmgr->ylp_test_temp_valid, true);
			WRITE_ONCE(battmgr->ylp_test_temp_invalid, false);
		}
	} else if (!strcmp(cmd, "no_cooling")) {
		bool en;

		if (!rest || kstrtobool(strim(rest), &en))
			return -EINVAL;
		WRITE_ONCE(battmgr->ylp_test_no_cooling, en);
	} else if (!strcmp(cmd, "power")) {
		if (!rest)
			return -EINVAL;
		rest = strim(rest);
		if (!strcmp(rest, "off")) {
			WRITE_ONCE(battmgr->ylp_test_power_valid, false);
		} else {
			if (kstrtou32(rest, 10, &uval) || uval > 200000)
				return -EINVAL;
			WRITE_ONCE(battmgr->ylp_test_power_mw, uval);
			WRITE_ONCE(battmgr->ylp_test_power_valid, true);
		}
	} else if (!strcmp(cmd, "ext")) {
		if (!rest)
			return -EINVAL;
		rest = strim(rest);
		if (!strcmp(rest, "off")) {
			WRITE_ONCE(battmgr->ylp_test_tz_idx, -1);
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
			WRITE_ONCE(battmgr->ylp_test_tz_idx, (s8)idx);
			WRITE_ONCE(battmgr->ylp_test_tz_temp_mc, sval);
		}
	} else {
		return -EINVAL;
	}

	active = READ_ONCE(battmgr->ylp_test_temp_valid) ||
		 READ_ONCE(battmgr->ylp_test_temp_invalid) ||
		 READ_ONCE(battmgr->ylp_test_no_cooling) ||
		 READ_ONCE(battmgr->ylp_test_power_valid) ||
		 READ_ONCE(battmgr->ylp_test_tz_idx) >= 0;
	WRITE_ONCE(battmgr->ylp_test_active, active);
	if (active > 0) {
		expires = jiffies + msecs_to_jiffies(YLP_SELFTEST_TIMEOUT_MS);
		WRITE_ONCE(battmgr->ylp_test_expires, expires);
	}
	dev_info(battmgr->dev,
		 "YLP guard selftest command=%s active=%u temp_valid=%u temp_invalid=%u temp_dc=%d no_cooling=%u power_valid=%u power_mw=%u ext_idx=%d ext_temp_mc=%d\n",
		 cmd, active,
		 READ_ONCE(battmgr->ylp_test_temp_valid),
		 READ_ONCE(battmgr->ylp_test_temp_invalid),
		 READ_ONCE(battmgr->ylp_test_temp_dc),
		 READ_ONCE(battmgr->ylp_test_no_cooling),
		 READ_ONCE(battmgr->ylp_test_power_valid),
		 READ_ONCE(battmgr->ylp_test_power_mw),
		 READ_ONCE(battmgr->ylp_test_tz_idx),
		 READ_ONCE(battmgr->ylp_test_tz_temp_mc));
kick:
	if (battmgr->thermal_work_inited && battmgr->service_up)
		mod_delayed_work(system_unbound_wq, &battmgr->thermal_work,
				 msecs_to_jiffies(50));
	return count;
}
static DEVICE_ATTR_ADMIN_RW(ylp_guard_selftest);

static struct attribute *qcom_battmgr_bat_extra_attrs[] = {
	&dev_attr_charge_done_status.attr,
	&dev_attr_capacity_level.attr,
	&dev_attr_ylp_batt_diag.attr,
	&dev_attr_ylp_guard_selftest.attr,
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

static void qcom_battmgr_oem_receive(const void *data, size_t len, void *priv)
{
	struct qcom_battmgr *battmgr = priv;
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
		spin_lock_irqsave(&battmgr->oem_lock, flags);
		battmgr->oem_notify_raw_count++;
		battmgr->oem_notify_last_type = le32_to_cpu(hdr->type);
		battmgr->oem_notify_last_len = len;
		if (len != sizeof(struct qcom_battmgr_oem_notify))
			battmgr->oem_notify_bad_len++;
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);

		if (len != sizeof(struct qcom_battmgr_oem_notify))
			return;

		id = le32_to_cpu(*event);
		if (id >= 0x10d)
			return;

		payload_len = len - sizeof(*hdr) - sizeof(*event);
		copy_len = payload_len < YLP_OEM_PAYLOAD_SIZE ?
			payload_len : YLP_OEM_PAYLOAD_SIZE;

		spin_lock_irqsave(&battmgr->oem_lock, flags);
		if (battmgr->oem_up) {
			slot = battmgr->oem_event_count % YLP_OEM_EVENT_HISTORY;
			battmgr->oem_events[slot].ns = ktime_get_boottime_ns();
			battmgr->oem_events[slot].id = id;
			battmgr->oem_events[slot].size = copy_len;
			memcpy(battmgr->oem_events[slot].data, payload, copy_len);
			battmgr->oem_event_count++;
			if (id == 0x16) {
				battmgr->oem_last_16_size = copy_len;
				memcpy(battmgr->oem_last_16, payload, copy_len);
			}
			if (id == 0x42) {
				battmgr->oem_last_42_size = copy_len;
				memcpy(battmgr->oem_last_42, payload, copy_len);
			}
			switch (id) {
			case 0x10a: {
				u32 idx;

				if (copy_len < 4)
					break;
				idx = get_unaligned_le32(payload);
				if (idx < ARRAY_SIZE(battmgr->wls_cfg_acked))
					battmgr->wls_cfg_acked[idx] = true;
				break;
			}
			case 0x28:
				if (copy_len >= 4) {
					u32 st = get_unaligned_le32(payload);

					battmgr->wls_tx_status = st;
					battmgr->wls_aux_tx_status = st;
				}
				break;
			case 0x33:
				if (copy_len >= 4)
					battmgr->wls_prx = get_unaligned_le32(payload);
				break;
			case 0x34:
				if (copy_len >= 4)
					battmgr->wls_rx_type = get_unaligned_le32(payload);
				break;
			case 0x53: {
				size_t l = min_t(size_t, copy_len,
						 sizeof(battmgr->wls_acc_payload) - 1);

				memcpy(battmgr->wls_acc_payload, payload, l);
				battmgr->wls_acc_payload[l] = '\0';
				wls_acc_sched = true;
				break;
			}
			default:
				break;
			}
		}
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
		if (wls_acc_sched)
			schedule_work(&battmgr->wls_acc_work);
		return;
	}

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	if (!battmgr->oem_pending ||
	    le32_to_cpu(hdr->owner) != YLP_OEM_OWNER)
		goto out;

	if (le32_to_cpu(hdr->type) != PMIC_GLINK_REQ_RESP ||
	    le32_to_cpu(hdr->opcode) != battmgr->oem_opcode) {
		error = -EPROTO;
	} else if (battmgr->oem_opcode == YLP_OEM_SET ||
		   battmgr->oem_opcode == YLP_OEM_UPDATE_CONFIG) {
		const struct qcom_battmgr_oem_set_reply *r = data;

		if (len != sizeof(*r))
			error = -EPROTO;
		else if (le32_to_cpu(r->status))
			error = -EREMOTEIO;
	} else if (battmgr->oem_opcode == YLP_OEM_GET) {
		const struct qcom_battmgr_oem_get_reply *r = data;
		u32 reply_size;

		if (len != sizeof(*r) ||
		    le32_to_cpu(r->property) != battmgr->oem_property) {
			error = -EPROTO;
		} else {
			reply_size = le32_to_cpu(r->actual_size);
			if (reply_size > sizeof(battmgr->oem_reply)) {
				error = -EPROTO;
			} else {
				battmgr->oem_reply_size = reply_size;
				memcpy(battmgr->oem_reply, r->data, reply_size);
			}
		}
	} else {
		error = -EPROTO;
	}

	if (error == -EPROTO)
		battmgr->oem_faulted = true;
	battmgr->oem_error = error;
	battmgr->oem_pending = false;
	complete(&battmgr->oem_ack);
out:
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);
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
	unsigned long flags;
	int ret, i;

	lockdep_assert_held(&battmgr->oem_transaction);
	if (submitted)
		*submitted = false;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	if (!battmgr->oem_up || battmgr->oem_faulted ||
	    battmgr->oem_retired) {
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
		return -ENOTCONN;
	}
	if (pmic_glink_session(battmgr->oem_client) != session) {
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
		return -ENODATA;
	}
	reinit_completion(&battmgr->oem_ack);
	battmgr->oem_opcode = opcode;
	battmgr->oem_property = property;
	battmgr->oem_reply_size = 0;
	battmgr->oem_error = -EINPROGRESS;
	battmgr->oem_pending = true;
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

	ret = -EBUSY;
	for (i = 0; i < 3; i++) {
		ret = pmic_glink_send_session(battmgr->oem_client, session,
					      frame, len);
		if (ret != -EBUSY && ret != -EAGAIN)
			break;
		msleep(20);
	}
	if (ret) {
		spin_lock_irqsave(&battmgr->oem_lock, flags);
		battmgr->oem_pending = false;
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
		return ret;
	}
	if (submitted)
		*submitted = true;

	if (!wait_for_completion_timeout(&battmgr->oem_ack, HZ))
		ret = -ETIMEDOUT;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	if (!battmgr->oem_up ||
	    pmic_glink_session(battmgr->oem_client) != session) {
		battmgr->oem_pending = false;
		ret = -ENOTCONN;
	} else if (ret) {
		battmgr->oem_pending = false;
		battmgr->oem_retired = true;
	} else {
		ret = battmgr->oem_error;
	}
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

	return ret;
}

static int qcom_battmgr_oem_send_notify(struct qcom_battmgr *battmgr, u32 session,
					u32 event)
{
	struct qcom_battmgr_oem_notify frame = {
		.hdr.owner = cpu_to_le32(YLP_OEM_OWNER),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(YLP_OEM_NOTIFY),
		.event = cpu_to_le32(event),
	};
	int ret, i;

	for (i = 0; i < 3; i++) {
		ret = pmic_glink_send_session(battmgr->oem_client, session,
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
	struct qcom_battmgr_oem_set_request req = {
		.hdr.owner = cpu_to_le32(YLP_OEM_OWNER),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(YLP_OEM_SET),
		.property = cpu_to_le32(property),
		.data = { [0] = cpu_to_le32(value) },
		.size = cpu_to_le32(sizeof(__le32)),
	};

	guard(mutex)(&battmgr->oem_transaction);
	return qcom_battmgr_oem_exchange(battmgr, session, &req, sizeof(req),
					 YLP_OEM_SET, property, submitted);
}

static int qcom_battmgr_oem_set_u64(struct qcom_battmgr *battmgr, u32 session,
				    u32 property, u64 value, bool *submitted)
{
	struct qcom_battmgr_oem_set_request req = {
		.hdr.owner = cpu_to_le32(YLP_OEM_OWNER),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(YLP_OEM_SET),
		.property = cpu_to_le32(property),
		.size = cpu_to_le32(sizeof(value)),
	};

	memcpy(req.data, &value, sizeof(value));
	guard(mutex)(&battmgr->oem_transaction);
	return qcom_battmgr_oem_exchange(battmgr, session, &req, sizeof(req),
					 YLP_OEM_SET, property, submitted);
}

static void qcom_battmgr_ylp_dc_guard_update(struct qcom_battmgr *battmgr,
					     int temp, bool valid, bool force_off)
{
	static const u32 props[] = {
		YLP_DC_GUARD_SC_ENABLE,
		YLP_DC_GUARD_HSC_ENABLE,
	};
	unsigned long flags;
	bool disable, enable, off;
	u32 session;
	size_t i;
	int ret = 0;

	guard(mutex)(&battmgr->oem_policy_lock);
	if (!battmgr->oem_dc_guard_enabled || !battmgr->oem_client ||
	    !battmgr->oem_sync_enabled)
		return;

	disable = !valid || qcom_battmgr_ylp_dc_temp_disable(temp) || force_off;
	enable = valid && qcom_battmgr_ylp_dc_temp_allowed(temp) && !force_off;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	battmgr->oem_dc_guard_temp = valid ? temp : -1;
	if (!battmgr->oem_up || battmgr->oem_faulted || battmgr->oem_retired) {
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
		return;
	}
	off = battmgr->oem_dc_guard_off;
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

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

	session = pmic_glink_session(battmgr->oem_client);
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

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	if (battmgr->oem_up)
		battmgr->oem_dc_guard_off = off;
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);
	dev_info(battmgr->dev,
		 "YLP DC guard temp=%d power_off=%u %s SC/HSC\n",
		 valid ? temp : -1, force_off, off ? "disabled" : "enabled");
}

static int qcom_battmgr_oem_update_config(struct qcom_battmgr *battmgr,
					 u32 session, u32 config_id,
					 const void *data, u32 size,
					 bool *submitted)
{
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

	guard(mutex)(&battmgr->oem_transaction);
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

	if (size > sizeof(battmgr->oem_reply))
		return -EINVAL;

	guard(mutex)(&battmgr->oem_transaction);
	ret = qcom_battmgr_oem_exchange(battmgr, session, &req, sizeof(req),
					YLP_OEM_GET, property, NULL);
	if (ret)
		return ret;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	reply_size = battmgr->oem_reply_size;
	if (!battmgr->oem_up || reply_size > size) {
		ret = battmgr->oem_up ? -EPROTO : -ENOTCONN;
	} else {
		memcpy(out, battmgr->oem_reply, reply_size);
		*out_size = reply_size;
	}
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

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
						    wls_acc_work);
	char t0[24], t1[24], t2[40], t3[24], t4[16], t5[16], t6[16];
	char env0[64], env1[64], env2[96], env3[64], env4[64], env5[64], env6[64];
	char payload[512], *envp[8];
	unsigned long flags;
	int state, n, rc;

	if (!battmgr->wls_monitor_dev)
		return;
	spin_lock_irqsave(&battmgr->oem_lock, flags);
	memcpy(payload, battmgr->wls_acc_payload, sizeof(payload));
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);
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
	rc = kobject_uevent_env(&battmgr->wls_monitor_dev->kobj, KOBJ_CHANGE, envp);
	if (rc)
		dev_warn(battmgr->dev, "YLP WLS acc uevent failed: %d\n", rc);
}

static void qcom_battmgr_wls_config_work(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr,
						    wls_config_work);
	unsigned long flags;
	bool retry_only, up, all_acked = true;
	u32 session, tries;
	size_t i;
	int ret;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	up = battmgr->oem_enabled && battmgr->oem_up &&
		!battmgr->oem_faulted && !battmgr->oem_retired &&
		battmgr->oem_module_up_sent;
	retry_only = battmgr->wls_cfg_retry_count > 0;
	battmgr->wls_cfg_retry_count++;
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);
	if (!up)
		return;
	if (!retry_only)
		dev_info(battmgr->dev, "YLP WLS sending wireless configs\n");

	session = pmic_glink_session(battmgr->oem_client);
	for (i = 0; i < ARRAY_SIZE(ylp_wls_configs); i++) {
		const struct ylp_wls_config_desc *cfg = &ylp_wls_configs[i];
		bool acked;

		if (retry_only && !cfg->need_ack)
			continue;
		spin_lock_irqsave(&battmgr->oem_lock, flags);
		acked = cfg->table_idx < ARRAY_SIZE(battmgr->wls_cfg_acked) &&
			battmgr->wls_cfg_acked[cfg->table_idx];
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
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

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	for (i = 0; i < ARRAY_SIZE(ylp_wls_configs); i++) {
		const struct ylp_wls_config_desc *cfg = &ylp_wls_configs[i];

		if (!cfg->need_ack)
			continue;
		if (!battmgr->wls_cfg_acked[cfg->table_idx])
			all_acked = false;
	}
	tries = battmgr->wls_cfg_retry_count;
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

	if (all_acked) {
		dev_info(battmgr->dev, "YLP WLS all wireless configs acked\n");
		return;
	}
	if (tries < 20) {
		mod_delayed_work(system_freezable_wq, &battmgr->wls_config_work,
				 msecs_to_jiffies(2500));
	} else {
		dev_warn(battmgr->dev, "YLP WLS wireless config retry limit reached\n");
	}
}

static int qcom_battmgr_wls_get_prop(struct qcom_battmgr *battmgr, u32 property,
				     void *out, u32 size)
{
	u32 reply_size = 0;

	if (!battmgr->oem_client || !battmgr->wls_probe_ok)
		return -ENODEV;
	memset(out, 0, size);
	return qcom_battmgr_oem_get_prop(battmgr,
					 pmic_glink_session(battmgr->oem_client),
					 property, size, out, &reply_size);
}

static int qcom_battmgr_wls_set_prop(struct qcom_battmgr *battmgr, u32 property,
				     u64 value)
{
	if (!battmgr->oem_client || !battmgr->wls_probe_ok)
		return -ENODEV;
	return qcom_battmgr_oem_set_u64(battmgr,
					pmic_glink_session(battmgr->oem_client),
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
	long long val;
	unsigned long flags;
	int ret;

	if (kstrtoll(buf, 10, &val))
		return -EINVAL;
	if (val) {
		spin_lock_irqsave(&battmgr->oem_lock, flags);
		battmgr->wls_tx_status = 0;
		battmgr->wls_prx = 0;
		battmgr->wls_rx_type = 0;
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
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

	return sysfs_emit(buf, "%u\n", READ_ONCE(battmgr->wls_tx_status));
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

	return sysfs_emit(buf, "%u\n", READ_ONCE(battmgr->wls_prx));
}

static struct device_attribute dev_attr_ylp_wtx_prx =
	__ATTR(prx, 0444, ylp_wtx_prx_show, NULL);

static ssize_t ylp_wtx_rx_product_type_show(struct device *dev,
					    struct device_attribute *attr,
					    char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(battmgr->wls_rx_type));
}

static struct device_attribute dev_attr_ylp_wtx_rx_product_type =
	__ATTR(rx_product_type, 0444, ylp_wtx_rx_product_type_show, NULL);

static ssize_t ylp_wtx_kp_power_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%x\n", READ_ONCE(battmgr->wls_kp_power));
}

static ssize_t ylp_wtx_kp_power_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	unsigned long long val;
	int ret;

	if (kstrtoull(buf, 16, &val))
		return -EINVAL;
	if (val > U32_MAX)
		return -EINVAL;
	WRITE_ONCE(battmgr->wls_kp_power, (u32)val);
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

	return sysfs_emit(buf, "%u\n", READ_ONCE(battmgr->wls_kp_attach));
}

static ssize_t ylp_wtx_kp_attach_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	unsigned long long val;
	int ret;

	if (kstrtoull(buf, 10, &val) || val > U32_MAX)
		return -EINVAL;
	WRITE_ONCE(battmgr->wls_kp_attach, (u32)val);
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

	return sysfs_emit(buf, "%u\n", READ_ONCE(battmgr->wls_aux_tx_status));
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
	if (battmgr->wls_monitor_dev) {
		device_destroy(battmgr->wls_acc_class, battmgr->wls_monitor_dev->devt);
		battmgr->wls_monitor_dev = NULL;
	}
	if (battmgr->wls_acc_class) {
		class_destroy(battmgr->wls_acc_class);
		battmgr->wls_acc_class = NULL;
	}
	if (battmgr->wls_wtx_dev) {
		sysfs_remove_group(&battmgr->wls_wtx_dev->kobj, &ylp_wtx_group);
		device_destroy(battmgr->wls_hw_power_class, battmgr->wls_wtx_dev->devt);
		battmgr->wls_wtx_dev = NULL;
	}
	if (battmgr->wls_waux_dev) {
		sysfs_remove_group(&battmgr->wls_waux_dev->kobj, &ylp_waux_group);
		device_destroy(battmgr->wls_hw_power_class, battmgr->wls_waux_dev->devt);
		battmgr->wls_waux_dev = NULL;
	}
	if (battmgr->wls_charger_dev) {
		device_destroy(battmgr->wls_hw_power_class, battmgr->wls_charger_dev->devt);
		battmgr->wls_charger_dev = NULL;
	}
	if (battmgr->wls_hw_power_class) {
		class_destroy(battmgr->wls_hw_power_class);
		battmgr->wls_hw_power_class = NULL;
	}
	battmgr->wls_probe_ok = false;
}

static void qcom_battmgr_wls_cleanup_action(void *data)
{
	qcom_battmgr_wls_cleanup(data);
}

static int qcom_battmgr_wls_probe(struct qcom_battmgr *battmgr)
{
	int ret;

	INIT_WORK(&battmgr->wls_acc_work, qcom_battmgr_wls_acc_work);
	INIT_DELAYED_WORK(&battmgr->wls_config_work,
			  qcom_battmgr_wls_config_work);
	battmgr->wls_works_inited = true;

	battmgr->wls_hw_power_class = class_create("hw_power");
	if (IS_ERR(battmgr->wls_hw_power_class)) {
		ret = PTR_ERR(battmgr->wls_hw_power_class);
		battmgr->wls_hw_power_class = NULL;
		dev_warn(battmgr->dev, "YLP WLS class hw_power failed: %d\n", ret);
		return ret;
	}
	battmgr->wls_charger_dev = device_create(battmgr->wls_hw_power_class,
						 NULL, 0, battmgr, "charger");
	if (IS_ERR(battmgr->wls_charger_dev)) {
		ret = PTR_ERR(battmgr->wls_charger_dev);
		battmgr->wls_charger_dev = NULL;
		goto err;
	}
	battmgr->wls_wtx_dev = device_create(battmgr->wls_hw_power_class,
					     battmgr->wls_charger_dev, 0,
					     battmgr, "wireless_tx");
	if (IS_ERR(battmgr->wls_wtx_dev)) {
		ret = PTR_ERR(battmgr->wls_wtx_dev);
		battmgr->wls_wtx_dev = NULL;
		goto err;
	}
	battmgr->wls_waux_dev = device_create(battmgr->wls_hw_power_class,
					      battmgr->wls_charger_dev, 0,
					      battmgr, "wireless_aux_tx");
	if (IS_ERR(battmgr->wls_waux_dev)) {
		ret = PTR_ERR(battmgr->wls_waux_dev);
		battmgr->wls_waux_dev = NULL;
		goto err;
	}
	ret = sysfs_create_group(&battmgr->wls_wtx_dev->kobj, &ylp_wtx_group);
	if (ret)
		goto err;
	sysfs_group_change_owner(&battmgr->wls_wtx_dev->kobj, &ylp_wtx_group,
				 KUIDT_INIT(1000), KGIDT_INIT(1000));
	ret = sysfs_create_group(&battmgr->wls_waux_dev->kobj, &ylp_waux_group);
	if (ret)
		goto err;
	sysfs_group_change_owner(&battmgr->wls_waux_dev->kobj, &ylp_waux_group,
				 KUIDT_INIT(1000), KGIDT_INIT(1000));

	battmgr->wls_acc_class = class_create("hw_accessory");
	if (IS_ERR(battmgr->wls_acc_class)) {
		ret = PTR_ERR(battmgr->wls_acc_class);
		battmgr->wls_acc_class = NULL;
		goto err;
	}
	battmgr->wls_monitor_dev = device_create(battmgr->wls_acc_class, NULL, 0,
						 battmgr, "monitor");
	if (IS_ERR(battmgr->wls_monitor_dev)) {
		ret = PTR_ERR(battmgr->wls_monitor_dev);
		battmgr->wls_monitor_dev = NULL;
		goto err;
	}
	ret = devm_add_action_or_reset(battmgr->dev,
				       qcom_battmgr_wls_cleanup_action, battmgr);
	if (ret) {
		dev_warn(battmgr->dev, "YLP WLS cleanup action failed: %d\n", ret);
		return ret;
	}
	battmgr->wls_probe_ok = true;
	return 0;

err:
	dev_warn(battmgr->dev, "YLP WLS sysfs setup failed: %d\n", ret);
	qcom_battmgr_wls_cleanup(battmgr);
	return ret;
}

static void qcom_battmgr_wls_start(struct qcom_battmgr *battmgr)
{
	unsigned long flags;
	bool start = false;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	if (battmgr->oem_enabled && battmgr->oem_up &&
	    !battmgr->oem_faulted && !battmgr->oem_retired &&
	    battmgr->oem_module_up_sent && battmgr->wls_probe_ok &&
	    !battmgr->wls_config_started) {
		battmgr->wls_config_started = true;
		start = true;
	}
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);
	if (start)
		mod_delayed_work(system_freezable_wq, &battmgr->wls_config_work,
				 msecs_to_jiffies(100));
}

static void qcom_battmgr_oem_batt_work(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr,
						    oem_batt_work);
	unsigned long flags;
	u32 session, retries;
	int ret;
	bool submitted = false;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	if (!battmgr->oem_batt_sync_enabled || battmgr->oem_batt_sent ||
	    !battmgr->oem_enabled || !battmgr->oem_up ||
	    battmgr->oem_faulted || battmgr->oem_retired ||
	    !battmgr->oem_ap_sent || !battmgr->oem_module_up_sent) {
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
		return;
	}
	retries = ++battmgr->oem_batt_retries;
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

	session = pmic_glink_session(battmgr->oem_client);
	ret = qcom_battmgr_oem_update_config(battmgr, session, 9,
					     ylp_battery_ui_config,
					     sizeof(ylp_battery_ui_config),
					     &submitted);
	spin_lock_irqsave(&battmgr->oem_lock, flags);
	if (battmgr->oem_up) {
		battmgr->oem_batt_sync_rc = ret;
		if (!ret) {
			battmgr->oem_batt_sent = true;
			battmgr->oem_batt_configs_sent++;
		}
	}
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);
	if (ret) {
		dev_warn_ratelimited(battmgr->dev,
				     "YLP SoCCP battery UI config 9 sync failed: %d (submitted=%u try=%u)\n",
				     ret, submitted, retries);
		if (retries < 60)
			mod_delayed_work(system_freezable_wq,
					 &battmgr->oem_batt_work, HZ);
	} else {
		dev_info(battmgr->dev,
			 "YLP SoCCP battery UI config 9 sent (1256 bytes)\n");
	}
}

static void qcom_battmgr_oem_batt_start(struct qcom_battmgr *battmgr)
{
	unsigned long flags;
	bool start = false;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	if (battmgr->oem_batt_sync_enabled && !battmgr->oem_batt_sent &&
	    battmgr->oem_enabled && battmgr->oem_up &&
	    !battmgr->oem_faulted && !battmgr->oem_retired &&
	    battmgr->oem_module_up_sent)
		start = true;
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);
	if (start)
		mod_delayed_work(system_freezable_wq, &battmgr->oem_batt_work,
				 msecs_to_jiffies(100));
}

static void qcom_battmgr_oem_announce_failed(struct qcom_battmgr *battmgr,
					     int ret)
{
	unsigned long flags;
	bool retry = false;
	u32 retries = 0;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	if (battmgr->oem_enabled && battmgr->oem_up &&
	    !battmgr->oem_faulted && !battmgr->oem_retired &&
	    qcom_battmgr_oem_retryable(ret)) {
		battmgr->oem_attempted = false;
		retries = ++battmgr->oem_retry_count;
		retry = true;
	}
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

	if (retry) {
		dev_warn_ratelimited(battmgr->dev,
				     "YLP SoCCP OEM sync transient error %d, retry %u\n",
				     ret, retries);
		mod_delayed_work(system_freezable_wq, &battmgr->oem_announce,
				 msecs_to_jiffies(500));
	}
}

static void qcom_battmgr_oem_announce(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr,
						    oem_announce);
	unsigned long flags;
	bool do_sync, dc_allowed = true, submitted;
	u32 session;
	int batt_temp = 0;
	size_t sync_start, i;
	int ret, rc12, rc13, dc_rc, temp_rc;

	/* Serialize charge-sync writes with the runtime DC guard. */
	guard(mutex)(&battmgr->oem_policy_lock);

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	if (!battmgr->oem_enabled || !battmgr->oem_up ||
	    battmgr->oem_attempted || battmgr->oem_faulted ||
	    battmgr->oem_retired) {
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
		return;
	}
	session = pmic_glink_session(battmgr->oem_client);
	do_sync = battmgr->oem_sync_enabled;
	battmgr->oem_attempted = true;
	battmgr->oem_attempts++;
	if (!battmgr->oem_ap_sent) {
		battmgr->oem_ap_rc = -EINPROGRESS;
		battmgr->oem_sync_rc = do_sync ? -EINPROGRESS : 0;
		battmgr->oem_dts_sync_rc = do_sync ? -EINPROGRESS : 0;
		battmgr->oem_module_up_rc = do_sync ? -EINPROGRESS : 0;
	}
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

	if (!battmgr->oem_ap_sent) {
		ret = qcom_battmgr_oem_send_notify(battmgr, session,
						   YLP_OEM_EVENT_AP_UP);
		spin_lock_irqsave(&battmgr->oem_lock, flags);
		if (!battmgr->oem_up) {
			spin_unlock_irqrestore(&battmgr->oem_lock, flags);
			return;
		}
		battmgr->oem_ap_rc = ret;
		if (ret) {
			if (do_sync) {
				battmgr->oem_sync_rc = -ECANCELED;
				battmgr->oem_dts_sync_rc = -ECANCELED;
				battmgr->oem_module_up_rc = -ECANCELED;
			}
			spin_unlock_irqrestore(&battmgr->oem_lock, flags);
			qcom_battmgr_oem_announce_failed(battmgr, ret);
			return;
		}
		battmgr->oem_ap_sent = true;
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
	}

	if (!do_sync)
		return;

	if (!battmgr->oem_dts_sent) {
		ret = qcom_battmgr_oem_update_config(battmgr, session, 2,
						     ylp_charger_dts_config,
						     sizeof(ylp_charger_dts_config),
						     &submitted);
		spin_lock_irqsave(&battmgr->oem_lock, flags);
		if (!battmgr->oem_up) {
			spin_unlock_irqrestore(&battmgr->oem_lock, flags);
			return;
		}
		battmgr->oem_dts_sync_rc = ret;
		if (!ret) {
			battmgr->oem_dts_sent = true;
			battmgr->oem_dts_configs_sent++;
		}
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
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

	if (battmgr->ylp_guard_enabled && battmgr->oem_dc_guard_enabled) {
		temp_rc = qcom_battmgr_ylp_read_batt_temp(battmgr, &batt_temp);
		dc_allowed = !temp_rc &&
			qcom_battmgr_ylp_dc_temp_allowed((int)batt_temp) &&
			!READ_ONCE(battmgr->ylp_power_guard_off) &&
			!READ_ONCE(battmgr->ylp_ext_dc_off);
		spin_lock_irqsave(&battmgr->oem_lock, flags);
		battmgr->oem_dc_guard_temp = temp_rc ? -1 : (int)batt_temp;
		battmgr->oem_dc_guard_off = !dc_allowed;
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
		if (!dc_allowed)
			dev_warn(battmgr->dev,
				 "YLP DC guard temp=%d rc=%d: SC/HSC disabled\n",
				 temp_rc ? -1 : (int)batt_temp, temp_rc);
	}

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	sync_start = battmgr->oem_sync_done;
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

	for (i = sync_start; i < ARRAY_SIZE(ylp_charge_sync_items); i++) {
		u32 value;

		spin_lock_irqsave(&battmgr->oem_lock, flags);
		if (!battmgr->oem_enabled || !battmgr->oem_up ||
		    battmgr->oem_faulted || battmgr->oem_retired) {
			if (battmgr->oem_up) {
				battmgr->oem_sync_rc = -ECANCELED;
				battmgr->oem_module_up_rc = -ECANCELED;
			}
			spin_unlock_irqrestore(&battmgr->oem_lock, flags);
			return;
		}
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);

		value = ylp_charge_sync_items[i].value;
		if (!dc_allowed &&
		    (ylp_charge_sync_items[i].property == YLP_DC_GUARD_SC_ENABLE ||
		     ylp_charge_sync_items[i].property == YLP_DC_GUARD_HSC_ENABLE))
			value = 0;
		ret = qcom_battmgr_oem_set_u32(battmgr, session,
					       ylp_charge_sync_items[i].property,
					       value, &submitted);

		spin_lock_irqsave(&battmgr->oem_lock, flags);
		if (!battmgr->oem_up) {
			spin_unlock_irqrestore(&battmgr->oem_lock, flags);
			return;
		}
		if (ret) {
			battmgr->oem_sync_failed_prop =
				ylp_charge_sync_items[i].property;
			battmgr->oem_sync_rc = ret;
			battmgr->oem_module_up_rc = -ECANCELED;
			spin_unlock_irqrestore(&battmgr->oem_lock, flags);
			dev_warn(battmgr->dev,
				 "YLP SoCCP OEM_SET prop=%#x failed: %d (submitted=%u)\n",
				 ylp_charge_sync_items[i].property, ret,
				 submitted);
			qcom_battmgr_oem_announce_failed(battmgr, ret);
			return;
		}
		battmgr->oem_sync_done = i + 1;
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
	}

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	if (!battmgr->oem_enabled || !battmgr->oem_up) {
		if (battmgr->oem_up) {
			battmgr->oem_sync_rc = 0;
			battmgr->oem_module_up_rc = -ECANCELED;
		}
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
		return;
	}
	battmgr->oem_sync_rc = 0;
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

	if (ylp_soccp_thermal_sync && !battmgr->oem_thermal_sent) {
		spin_lock_irqsave(&battmgr->oem_lock, flags);
		if (!battmgr->oem_enabled || !battmgr->oem_up ||
		    battmgr->oem_faulted || battmgr->oem_retired) {
			if (battmgr->oem_up)
				battmgr->oem_module_up_rc = -ECANCELED;
			spin_unlock_irqrestore(&battmgr->oem_lock, flags);
			return;
		}
		battmgr->oem_thermal_sync_rc = -EINPROGRESS;
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);

		ret = qcom_battmgr_oem_sync_thermal(battmgr, session);

		spin_lock_irqsave(&battmgr->oem_lock, flags);
		if (battmgr->oem_up) {
			battmgr->oem_thermal_sync_rc = ret;
			if (!ret) {
				battmgr->oem_thermal_sent = true;
				battmgr->oem_thermal_configs_sent += 4;
			}
		}
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
		if (ret) {
			dev_warn(battmgr->dev,
				 "YLP SoCCP thermal sync failed: %d\n", ret);
			qcom_battmgr_oem_announce_failed(battmgr, ret);
			return;
		}
		dev_info(battmgr->dev,
			 "YLP SoCCP thermal sync sent (config 15/16/17)\n");
	}

	if (battmgr->oem_dc_sync_enabled && !battmgr->oem_dc_force_sent) {
		rc12 = qcom_battmgr_oem_update_config(battmgr, session, 12,
						      ylp_dc_sc_sysfs_state,
						      sizeof(ylp_dc_sc_sysfs_state),
						      NULL);
		rc13 = qcom_battmgr_oem_update_config(battmgr, session, 13,
						      ylp_dc_hsc_sysfs_state,
						      sizeof(ylp_dc_hsc_sysfs_state),
						      NULL);
		dc_rc = rc12 ? rc12 : rc13;
		spin_lock_irqsave(&battmgr->oem_lock, flags);
		if (battmgr->oem_up) {
			battmgr->oem_dc_sync_rc = dc_rc;
			if (!rc12)
				battmgr->oem_dc_configs_sent++;
			if (!rc13)
				battmgr->oem_dc_configs_sent++;
			if (!dc_rc)
				battmgr->oem_dc_force_sent = true;
		}
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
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

	if (!battmgr->oem_module_up_sent) {
		ret = qcom_battmgr_oem_send_notify(battmgr, session,
						   YLP_OEM_EVENT_MODULE_UP);
		spin_lock_irqsave(&battmgr->oem_lock, flags);
		if (battmgr->oem_up) {
			battmgr->oem_module_up_rc = ret;
			if (!ret)
				battmgr->oem_module_up_sent = true;
		}
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
		if (ret)
			qcom_battmgr_oem_announce_failed(battmgr, ret);
	}
	qcom_battmgr_oem_batt_start(battmgr);
	qcom_battmgr_wls_start(battmgr);
}

static bool qcom_battmgr_ylp_dc_guard_blocked(struct qcom_battmgr *battmgr)
{
	unsigned long flags;
	bool guarded;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	guarded = battmgr->oem_dc_guard_off;
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

	return guarded || READ_ONCE(battmgr->ylp_power_guard_off) ||
	       READ_ONCE(battmgr->ylp_ext_dc_off);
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
	unsigned long flags;
	u8 old_state, old_attempts, old_failures, new_state, new_failures;
	u32 prop, value;
	bool fcp_step;
	int ret;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	old_state = battmgr->oem_dc_prearm_state;
	old_attempts = battmgr->oem_dc_prearm_attempts;
	old_failures = battmgr->oem_dc_prearm_failures;
	if (old_state >= YLP_DC_PREARM_EXHAUSTED ||
	    old_attempts >= YLP_DC_PREARM_MAX_ATTEMPTS ||
	    old_failures >= YLP_DC_PREARM_MAX_ATTEMPTS) {
		if (old_state != YLP_DC_PREARM_EXHAUSTED) {
			battmgr->oem_dc_prearm_state = YLP_DC_PREARM_EXHAUSTED;
			spin_unlock_irqrestore(&battmgr->oem_lock, flags);
			dev_info(battmgr->dev,
				 "YLP OCP pre-arm did not change real charger type, stopping retries\n");
			return;
		}
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
		return;
	}
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

	fcp_step = old_state == YLP_DC_PREARM_IDLE;
	prop = fcp_step ? YLP_OEM_PROP_FCP_EN : YLP_OEM_PROP_CHG_TYPE;
	value = fcp_step ? 1 : YLP_OEM_CHG_TYPE_DCP;
	ret = qcom_battmgr_oem_set_u32(battmgr, session, prop, value, NULL);

	new_state = old_state;
	new_failures = old_failures;
	spin_lock_irqsave(&battmgr->oem_lock, flags);
	if (battmgr->oem_up) {
		battmgr->oem_dc_prearm_rc = ret;
		if (!ret) {
			/*
			 * Count only successful state-machine writes so a
			 * transient OEM_SET failure cannot exhaust the bounded
			 * pre-arm sequence before the actual type switch.
			 */
			battmgr->oem_dc_prearm_attempts = old_attempts + 1;
			battmgr->oem_dc_prearm_failures = 0;
			if (fcp_step) {
				new_state = YLP_DC_PREARM_FCP_ENABLED;
			} else {
				new_state = YLP_DC_PREARM_TYPE_SET;
				if (old_state != YLP_DC_PREARM_TYPE_SET)
					battmgr->oem_dc_prearm_count++;
			}
		} else {
			new_failures = old_failures + 1;
			battmgr->oem_dc_prearm_failures = new_failures;
			if (new_failures >= YLP_DC_PREARM_MAX_ATTEMPTS)
				new_state = YLP_DC_PREARM_EXHAUSTED;
		}
		battmgr->oem_dc_prearm_state = new_state;
	}
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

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
	unsigned long flags;
	u8 old_state;
	int ret;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	old_state = battmgr->oem_dc_prearm_state;
	battmgr->oem_dc_prearm_state = YLP_DC_PREARM_IDLE;
	battmgr->oem_dc_prearm_attempts = 0;
	battmgr->oem_dc_prearm_failures = 0;
	battmgr->oem_dc_prearm_rc = 0;
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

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

static void qcom_battmgr_oem_dc_work(struct work_struct *work)
{
	struct qcom_battmgr *battmgr = container_of(to_delayed_work(work),
						    struct qcom_battmgr,
						    oem_dc_work);
	unsigned long flags;
	unsigned int online = 0, adap_type = 0, real_type = 0;
	u8 reply[4];
	u32 reply_size = 0;
	bool ready, sent, dc_capable, prearm_enabled;
	u32 session;
	int ret_online, ret_type, ret_real, rc12, rc13, dc_rc;
	unsigned long delay = YLP_DC_AUTO_POLL_MS;

	if (!battmgr->oem_enabled || !battmgr->oem_dc_auto_enabled)
		return;

	guard(mutex)(&battmgr->oem_policy_lock);
	if (!battmgr->service_up)
		goto reschedule;

	prearm_enabled = READ_ONCE(ylp_soccp_dc_prearm);
	spin_lock_irqsave(&battmgr->oem_lock, flags);
	ready = battmgr->oem_up && !battmgr->oem_faulted &&
		!battmgr->oem_retired && battmgr->oem_attempted &&
		battmgr->oem_sync_rc == 0 && battmgr->oem_module_up_rc == 0;
	sent = battmgr->oem_dc_auto_sent;
	delay = sent ? YLP_DC_AUTO_SENT_POLL_MS : YLP_DC_AUTO_POLL_MS;
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);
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
	session = pmic_glink_session(battmgr->oem_client);
	if (!online) {
		qcom_battmgr_oem_dc_prearm_reset(battmgr, session);
		if (sent) {
			spin_lock_irqsave(&battmgr->oem_lock, flags);
			battmgr->oem_dc_auto_sent = false;
			spin_unlock_irqrestore(&battmgr->oem_lock, flags);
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

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	if (battmgr->oem_up) {
		battmgr->oem_dc_auto_real_type = real_type;
		battmgr->oem_dc_real_rc = ret_real;
		if (ret_real)
			battmgr->oem_dc_real_fail++;
	}
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

	dc_capable = adap_type == POWER_SUPPLY_USB_TYPE_DCP ||
		real_type == YLP_OEM_REAL_TYPE_DCP ||
		real_type == YLP_OEM_REAL_TYPE_FCP;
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
	if (battmgr->ylp_guard_enabled && battmgr->oem_dc_guard_enabled) {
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

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	if (battmgr->oem_up) {
		battmgr->oem_dc_sync_rc = dc_rc;
		if (!rc12)
			battmgr->oem_dc_configs_sent++;
		if (!rc13)
			battmgr->oem_dc_configs_sent++;
		if (!dc_rc && !battmgr->oem_dc_guard_off)
			battmgr->oem_dc_auto_sent = true;
	}
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

	if (dc_rc) {
		dev_warn(battmgr->dev,
			 "YLP SoCCP DC auto sync failed: %d (12=%d 13=%d, usb_type=%u real_type=%u)\n",
			 dc_rc, rc12, rc13, adap_type, real_type);
	} else {
		delay = YLP_DC_AUTO_SENT_POLL_MS;
		dev_info(battmgr->dev,
			 "YLP SoCCP DC auto sync sent config 12/13 after charger detection (usb_type=%u real_type=%u)\n",
			 adap_type, real_type);
	}

reschedule:
	if (battmgr->oem_enabled && battmgr->oem_dc_auto_enabled)
		mod_delayed_work(system_unbound_wq, &battmgr->oem_dc_work,
				 msecs_to_jiffies(delay));
}

static void qcom_battmgr_teardown(void *data)
{
	struct qcom_battmgr *battmgr = data;
	unsigned long flags;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	battmgr->oem_enabled = false;
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

	/*
	 * Stop callbacks first so no work can be requeued after cancellation.
	 * pmic_glink_client_unregister() serializes with the callback under
	 * client_lock, so the work cancellation below is final.
	 */
	if (battmgr->client)
		pmic_glink_client_unregister(battmgr->client);
	if (battmgr->oem_client)
		pmic_glink_client_unregister(battmgr->oem_client);

	if (battmgr->enable_work_inited)
		cancel_work_sync(&battmgr->enable_work);
	if (battmgr->notify_retry_inited)
		cancel_delayed_work_sync(&battmgr->notify_retry_work);
	if (battmgr->ylp_poll_inited)
		cancel_delayed_work_sync(&battmgr->ylp_poll_work);
	if (battmgr->thermal_work_inited)
		cancel_delayed_work_sync(&battmgr->thermal_work);
	if (battmgr->oem_announce_inited)
		cancel_delayed_work_sync(&battmgr->oem_announce);
	if (battmgr->oem_dc_work_inited)
		cancel_delayed_work_sync(&battmgr->oem_dc_work);
	if (battmgr->oem_batt_work_inited)
		cancel_delayed_work_sync(&battmgr->oem_batt_work);
	if (battmgr->wls_works_inited) {
		cancel_delayed_work_sync(&battmgr->wls_config_work);
		cancel_work_sync(&battmgr->wls_acc_work);
	}
	qcom_battmgr_wls_cleanup(battmgr);
}

static void qcom_battmgr_oem_pdr_notify(void *priv, int state)
{
	struct qcom_battmgr *battmgr = priv;
	unsigned long flags;
	bool up = state == SERVREG_SERVICE_STATE_UP;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	if (battmgr->oem_up != up) {
		battmgr->oem_transitions++;
		battmgr->oem_up = up;
		battmgr->oem_attempted = false;
		battmgr->oem_faulted = false;
		battmgr->oem_retired = false;
		battmgr->oem_ap_sent = false;
		battmgr->oem_dts_sent = false;
		battmgr->oem_thermal_sent = false;
		battmgr->oem_dc_force_sent = false;
		battmgr->oem_module_up_sent = false;
		battmgr->oem_ap_rc = 0;
		battmgr->oem_sync_done = 0;
		battmgr->oem_sync_failed_prop = 0;
		battmgr->oem_retry_count = 0;
		battmgr->oem_sync_rc = 0;
		battmgr->oem_module_up_rc = 0;
		battmgr->oem_event_count = 0;
		battmgr->oem_dc_sync_rc = 0;
		battmgr->oem_dc_configs_sent = 0;
		battmgr->oem_dc_auto_sent = false;
		battmgr->oem_dc_auto_real_type = 0;
		battmgr->oem_dc_prearm_state = YLP_DC_PREARM_IDLE;
		battmgr->oem_dc_prearm_attempts = 0;
		battmgr->oem_dc_prearm_failures = 0;
		battmgr->oem_dc_prearm_rc = 0;
		battmgr->oem_dc_prearm_count = 0;
		battmgr->oem_dc_real_rc = 0;
		battmgr->oem_dc_real_fail = 0;
		battmgr->oem_dts_sync_rc = 0;
		battmgr->oem_dts_configs_sent = 0;
		battmgr->oem_batt_sent = false;
		battmgr->oem_batt_sync_rc = 0;
		battmgr->oem_batt_configs_sent = 0;
		battmgr->oem_batt_retries = 0;
		battmgr->oem_thermal_sync_rc = 0;
		battmgr->oem_thermal_configs_sent = 0;
		battmgr->oem_notify_raw_count = 0;
		battmgr->oem_notify_last_type = 0;
		battmgr->oem_notify_last_len = 0;
		battmgr->oem_notify_bad_len = 0;
		battmgr->oem_dc_guard_off = false;
		battmgr->oem_dc_guard_temp = 0;
		memset(battmgr->wls_cfg_acked, 0, sizeof(battmgr->wls_cfg_acked));
		battmgr->wls_cfg_retry_count = 0;
		battmgr->wls_config_started = false;
		battmgr->wls_tx_status = 0;
		battmgr->wls_aux_tx_status = 0;
		battmgr->wls_prx = 0;
		battmgr->wls_rx_type = 0;
		/*
		 * Keep ylp_power_guard_off across a service transition until a
		 * fresh valid power sample recovers it; clearing it here could
		 * briefly re-enable direct charge while the pack is still hot or
		 * over-power.  The thermal work poll clears it on recovery.
		 */
		WRITE_ONCE(battmgr->ylp_last_power_mw, 0);
		WRITE_ONCE(battmgr->ylp_last_current_ma, 0);
		WRITE_ONCE(battmgr->ylp_last_voltage_uv, 0);
		WRITE_ONCE(battmgr->ylp_prop7_streak, 0);
		WRITE_ONCE(battmgr->ylp_power_fail_streak, 0);
		battmgr->oem_pending = false;
	}
	if (up && battmgr->oem_enabled && !battmgr->oem_attempted)
		mod_delayed_work(system_freezable_wq, &battmgr->oem_announce, HZ);
	if (up && battmgr->oem_enabled && battmgr->oem_dc_auto_enabled &&
	    battmgr->oem_dc_work_inited)
		mod_delayed_work(system_unbound_wq, &battmgr->oem_dc_work,
				 msecs_to_jiffies(YLP_DC_AUTO_POLL_MS));
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);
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
	struct qcom_battmgr_oem_event entry;
	u8 last_16[YLP_OEM_PAYLOAD_SIZE], last_42[YLP_OEM_PAYLOAD_SIZE];
	unsigned long flags;
	u32 transitions, attempts, events_count, sync_done, failed_prop;
	u32 retry_count, real_type;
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
	int ap_rc, sync_rc, module_up_rc, dc_sync_rc, dc_guard_temp;
	int thermal_sync_rc, dts_sync_rc;
	u32 dts_sent;
	ssize_t n;
	u64 i;
	u32 slot;

	if (!battmgr)
		return -ENODEV;

	mutex_lock(&battmgr->oem_config_lock);
	config_id = battmgr->oem_config_id;
	config_size = battmgr->oem_config_size;
	config_staged = battmgr->oem_config_staged;
	mutex_unlock(&battmgr->oem_config_lock);

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	transitions = battmgr->oem_transitions;
	attempts = battmgr->oem_attempts;
	up = battmgr->oem_up;
	attempted = battmgr->oem_attempted;
	faulted = battmgr->oem_faulted;
	retired = battmgr->oem_retired;
	ap_rc = battmgr->oem_ap_rc;
	retry_count = battmgr->oem_retry_count;
	sync_done = battmgr->oem_sync_done;
	failed_prop = battmgr->oem_sync_failed_prop;
	sync_rc = battmgr->oem_sync_rc;
	module_up_rc = battmgr->oem_module_up_rc;
	dc_enabled = battmgr->oem_dc_sync_enabled;
	auto_enabled = battmgr->oem_dc_auto_enabled;
	auto_sent = battmgr->oem_dc_auto_sent;
	real_type = battmgr->oem_dc_auto_real_type;
	prearm_state = battmgr->oem_dc_prearm_state;
	prearm_attempts = battmgr->oem_dc_prearm_attempts;
	prearm_failures = battmgr->oem_dc_prearm_failures;
	prearm_rc = battmgr->oem_dc_prearm_rc;
	prearm_count = battmgr->oem_dc_prearm_count;
	real_rc = battmgr->oem_dc_real_rc;
	real_fail = battmgr->oem_dc_real_fail;
	dc_sync_rc = battmgr->oem_dc_sync_rc;
	dc_sent = battmgr->oem_dc_configs_sent;
	dts_sync_rc = battmgr->oem_dts_sync_rc;
	dts_sent = battmgr->oem_dts_configs_sent;
	dc_guard_enabled = battmgr->oem_dc_guard_enabled;
	dc_guard_off = battmgr->oem_dc_guard_off;
	dc_guard_temp = battmgr->oem_dc_guard_temp;
	thermal_sync_rc = battmgr->oem_thermal_sync_rc;
	thermal_sent = battmgr->oem_thermal_configs_sent;
	batt_sync_rc = battmgr->oem_batt_sync_rc;
	batt_sent = battmgr->oem_batt_configs_sent;
	batt_retries = battmgr->oem_batt_retries;
	notify_raw = battmgr->oem_notify_raw_count;
	notify_bad = battmgr->oem_notify_bad_len;
	notify_last_type = battmgr->oem_notify_last_type;
	notify_last_len = battmgr->oem_notify_last_len;
	events_count = battmgr->oem_event_count;
	last_16_size = battmgr->oem_last_16_size;
	last_42_size = battmgr->oem_last_42_size;
	memcpy(last_16, battmgr->oem_last_16, sizeof(last_16));
	memcpy(last_42, battmgr->oem_last_42, sizeof(last_42));
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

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
		spin_lock_irqsave(&battmgr->oem_lock, flags);
		slot = i % YLP_OEM_EVENT_HISTORY;
		entry = battmgr->oem_events[slot];
		spin_unlock_irqrestore(&battmgr->oem_lock, flags);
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
	u8 data[512];
	unsigned long flags;
	u32 property, size;

	if (!battmgr)
		return -ENODEV;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	property = battmgr->oem_get_last_property;
	size = battmgr->oem_get_last_size;
	memcpy(data, battmgr->oem_get_last_data, sizeof(data));
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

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
	char line[64], *rest, *tok;
	u8 reply[512];
	unsigned long flags;
	u32 property, size = 4, got = 0;
	ssize_t ret;

	if (!battmgr || !battmgr->oem_client)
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

	ret = qcom_battmgr_oem_get_prop(battmgr, pmic_glink_session(battmgr->oem_client),
					property, size, reply, &got);
	if (ret)
		return ret;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	battmgr->oem_get_last_property = property;
	battmgr->oem_get_last_size = got;
	memcpy(battmgr->oem_get_last_data, reply, got);
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

	return count;
}
static DEVICE_ATTR_ADMIN_RW(soccp_get);

static ssize_t soccp_set_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	unsigned long flags;
	u32 property, value, count;
	int rc;

	if (!battmgr)
		return -ENODEV;

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	property = battmgr->oem_set_last_property;
	value = battmgr->oem_set_last_value;
	rc = battmgr->oem_set_last_rc;
	count = battmgr->oem_set_count;
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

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
	char line[64], *rest, *tok;
	unsigned long flags;
	u32 property, value;
	int ret;

	if (!battmgr || !battmgr->oem_client)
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

	mutex_lock(&battmgr->oem_policy_lock);
	ret = qcom_battmgr_oem_set_u32(battmgr,
				       pmic_glink_session(battmgr->oem_client),
				       property, value, NULL);
	mutex_unlock(&battmgr->oem_policy_lock);

	spin_lock_irqsave(&battmgr->oem_lock, flags);
	battmgr->oem_set_last_property = property;
	battmgr->oem_set_last_value = value;
	battmgr->oem_set_last_rc = ret;
	battmgr->oem_set_count++;
	spin_unlock_irqrestore(&battmgr->oem_lock, flags);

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
	u32 id, size, offset;
	bool staged;

	if (!battmgr)
		return -ENODEV;
	mutex_lock(&battmgr->oem_config_lock);
	id = battmgr->oem_config_id;
	size = battmgr->oem_config_size;
	offset = battmgr->oem_config_offset;
	staged = battmgr->oem_config_staged;
	mutex_unlock(&battmgr->oem_config_lock);
	return sysfs_emit(buf, "staged=%u id=%u size=%u offset=%u\n",
			  staged, id, size, offset);
}

static ssize_t soccp_config_store(struct device *dev,
				  struct device_attribute *attr, const char *buf,
				  size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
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
	mutex_lock(&battmgr->oem_config_lock);
	staging = battmgr->oem_config_size && !battmgr->oem_config_staged;
	if (!staging && count == sizeof(hdr)) {
		memcpy(hdr, buf, sizeof(hdr));
		id = le32_to_cpu(hdr[0]);
		size = le32_to_cpu(hdr[1]);
		if ((id == 12 || id == 13) && size != YLP_OEM_DC_STATE_SIZE) {
			mutex_unlock(&battmgr->oem_config_lock);
			return -EINVAL;
		}
		if ((id == 4 || id == 5) && size != YLP_OEM_DC_DTS_SIZE) {
			mutex_unlock(&battmgr->oem_config_lock);
			return -EINVAL;
		}
		if (id == 9 && size != sizeof(ylp_battery_ui_config)) {
			mutex_unlock(&battmgr->oem_config_lock);
			return -EINVAL;
		}
		if (id != 4 && id != 5 && id != 9 && id != 12 && id != 13) {
			mutex_unlock(&battmgr->oem_config_lock);
			return -EINVAL;
		}
		battmgr->oem_config_id = id;
		battmgr->oem_config_size = size;
		battmgr->oem_config_offset = 0;
		battmgr->oem_config_staged = false;
		mutex_unlock(&battmgr->oem_config_lock);
		dev_info(battmgr->dev,
			 "YLP staging SoCCP config id=%u size=%u\n", id, size);
		return count;
	}

	if (!staging ||
	    count > battmgr->oem_config_size - battmgr->oem_config_offset) {
		mutex_unlock(&battmgr->oem_config_lock);
		return -EINVAL;
	}
	memcpy(battmgr->oem_config_data + battmgr->oem_config_offset, buf,
	       count);
	battmgr->oem_config_offset += count;
	if (battmgr->oem_config_offset == battmgr->oem_config_size) {
		battmgr->oem_config_staged = true;
		dev_info(battmgr->dev,
			 "YLP staged SoCCP config id=%u size=%u\n",
			 battmgr->oem_config_id, battmgr->oem_config_size);
	}
	mutex_unlock(&battmgr->oem_config_lock);
	return count;
}
static DEVICE_ATTR_ADMIN_RW(soccp_config);

static ssize_t soccp_config_apply_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct qcom_battmgr *battmgr = dev_get_drvdata(dev);
	const u8 *data;
	u32 id, size;
	bool gate_dc;
	int ret;

	if (!battmgr || !battmgr->oem_client)
		return -ENODEV;
	if (kstrtou32(buf, 0, &id))
		return -EINVAL;
	gate_dc = id == 12 || id == 13;

	mutex_lock(&battmgr->oem_config_lock);
	if (battmgr->oem_config_staged && battmgr->oem_config_id == id) {
		data = battmgr->oem_config_data;
		size = battmgr->oem_config_size;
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
		mutex_unlock(&battmgr->oem_config_lock);
		return -ENOENT;
	}

	mutex_lock(&battmgr->oem_policy_lock);
	if (gate_dc && battmgr->ylp_guard_enabled &&
	    battmgr->oem_dc_guard_enabled) {
		int batt_temp = 0;
		int temp_rc = qcom_battmgr_ylp_read_batt_temp(battmgr, &batt_temp);

		if (qcom_battmgr_ylp_dc_guard_blocked(battmgr) || temp_rc ||
		    !qcom_battmgr_ylp_dc_temp_allowed(batt_temp)) {
			mutex_unlock(&battmgr->oem_policy_lock);
			mutex_unlock(&battmgr->oem_config_lock);
			dev_warn_ratelimited(battmgr->dev,
					     "YLP manual DC config %u blocked by guard (temp=%d rc=%d)\n",
					     id, temp_rc ? -1 : batt_temp, temp_rc);
			return -EBUSY;
		}
	}
	ret = qcom_battmgr_oem_update_config(battmgr,
					     pmic_glink_session(battmgr->oem_client),
					     id, data, size, NULL);
	mutex_unlock(&battmgr->oem_policy_lock);
	mutex_unlock(&battmgr->oem_config_lock);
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
		if (!ylp_notify_retry) {
			dev_err(battmgr->dev, "failed to request power notifications\n");
			goto setup_guard;
		}
		delay = battmgr->notify_retry_delay_ms;
		if (!delay)
			delay = YLP_NOTIFY_RETRY_MIN_MS;
		else if (delay < YLP_NOTIFY_RETRY_MAX_MS)
			delay *= 2;
		if (delay > YLP_NOTIFY_RETRY_MAX_MS)
			delay = YLP_NOTIFY_RETRY_MAX_MS;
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
	if (battmgr->ylp_guard_enabled)
		mod_delayed_work(system_unbound_wq, &battmgr->thermal_work,
				 msecs_to_jiffies(YLP_GUARD_POLL_MS));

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

static const struct power_supply_desc *qcom_battmgr_prepare_desc(
		struct device *dev, const struct power_supply_desc *src,
		const char *ylp_name)
{
	struct power_supply_desc *desc;

	if (!of_machine_is_compatible("honor,ylp-w00"))
		return src;

	desc = devm_kzalloc(dev, sizeof(*desc), GFP_KERNEL);
	if (!desc)
		return ERR_PTR(-ENOMEM);

	*desc = *src;
	desc->name = ylp_name;
	return desc;
}

static int qcom_battmgr_probe(struct auxiliary_device *adev,
			      const struct auxiliary_device_id *id)
{
	const struct power_supply_desc *psy_desc;
	struct power_supply_config psy_cfg_supply = {};
	struct power_supply_config psy_cfg = {};
	const struct of_device_id *match;
	struct qcom_battmgr *battmgr;
	struct device *dev = &adev->dev;
	int i, ret;

	battmgr = devm_kzalloc_obj(dev, *battmgr);
	if (!battmgr)
		return -ENOMEM;

	battmgr->dev = dev;
	battmgr->restrict_fcc_ua = 1000000;
	for (i = 0; i < YLP_TZ_COUNT; i++)
		battmgr->ylp_tz_temp[i] = -1;
	battmgr->ylp_test_tz_idx = -1;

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
	mutex_init(&battmgr->oem_policy_lock);
	mutex_init(&battmgr->oem_transaction);
	mutex_init(&battmgr->oem_config_lock);
	spin_lock_init(&battmgr->oem_lock);
	init_completion(&battmgr->oem_ack);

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

		psy_desc = qcom_battmgr_prepare_desc(dev, psy_desc, "battery");
		if (IS_ERR(psy_desc))
			return PTR_ERR(psy_desc);
		battmgr->bat_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg);
		if (IS_ERR(battmgr->bat_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->bat_psy),
					     "failed to register battery power supply\n");

		psy_desc = qcom_battmgr_prepare_desc(dev, &sc8280xp_ac_psy_desc, "ac");
		if (IS_ERR(psy_desc))
			return PTR_ERR(psy_desc);
		battmgr->ac_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->ac_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->ac_psy),
					     "failed to register AC power supply\n");

		psy_desc = qcom_battmgr_prepare_desc(dev, &sc8280xp_usb_psy_desc, "usb");
		if (IS_ERR(psy_desc))
			return PTR_ERR(psy_desc);
		battmgr->usb_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->usb_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->usb_psy),
					     "failed to register USB power supply\n");

		psy_desc = qcom_battmgr_prepare_desc(dev, &sc8280xp_wls_psy_desc, "wireless");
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

		psy_desc = qcom_battmgr_prepare_desc(dev, psy_desc, "battery");
		if (IS_ERR(psy_desc))
			return PTR_ERR(psy_desc);
		battmgr->bat_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg);
		if (IS_ERR(battmgr->bat_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->bat_psy),
					     "failed to register battery power supply\n");

		psy_desc = qcom_battmgr_prepare_desc(dev, &sm8350_usb_psy_desc, "usb");
		if (IS_ERR(psy_desc))
			return PTR_ERR(psy_desc);
		battmgr->usb_psy = devm_power_supply_register(dev, psy_desc, &psy_cfg_supply);
		if (IS_ERR(battmgr->usb_psy))
			return dev_err_probe(dev, PTR_ERR(battmgr->usb_psy),
					     "failed to register USB power supply\n");

		psy_desc = qcom_battmgr_prepare_desc(dev, &sm8350_wls_psy_desc, "wireless");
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

	if (ylp_notify_retry) {
		ret = devm_delayed_work_autocancel(dev,
						   &battmgr->notify_retry_work,
						   qcom_battmgr_notify_retry_work);
		if (ret)
			return ret;
		battmgr->notify_retry_inited = true;
	}

	if (of_machine_is_compatible("honor,ylp-w00")) {
		ret = devm_delayed_work_autocancel(dev, &battmgr->ylp_poll_work,
						   qcom_battmgr_ylp_poll_work);
		if (ret)
			return ret;
		battmgr->ylp_poll_inited = true;
		if (ylp_thermal_guard) {
			ret = devm_delayed_work_autocancel(dev,
							   &battmgr->thermal_work,
							   qcom_battmgr_thermal_work);
			if (ret)
				return ret;
			battmgr->thermal_work_inited = true;
			battmgr->ylp_guard_enabled = true;
		}
	}

	battmgr->client = devm_pmic_glink_client_alloc(dev, PMIC_GLINK_OWNER_BATTMGR,
						       qcom_battmgr_callback,
						       qcom_battmgr_pdr_notify,
						       battmgr);
	if (IS_ERR(battmgr->client))
		return PTR_ERR(battmgr->client);

	dev_set_drvdata(dev, battmgr);

	if (of_machine_is_compatible("honor,ylp-w00") && ylp_soccp_observe) {
		INIT_DELAYED_WORK(&battmgr->oem_announce,
				  qcom_battmgr_oem_announce);
		battmgr->oem_announce_inited = true;
		battmgr->oem_sync_enabled = ylp_soccp_charge_sync;
		battmgr->oem_dc_sync_enabled = ylp_soccp_dc_sync;
		battmgr->oem_dc_auto_enabled = ylp_soccp_dc_auto;
		battmgr->oem_dc_guard_enabled = ylp_soccp_dc_guard;
		battmgr->oem_batt_sync_enabled = ylp_soccp_batt_sync;
		battmgr->oem_enabled = ylp_soccp_link_up;
		if (ylp_soccp_dc_auto) {
			ret = devm_delayed_work_autocancel(dev,
							   &battmgr->oem_dc_work,
							   qcom_battmgr_oem_dc_work);
			if (ret)
				return ret;
			battmgr->oem_dc_work_inited = true;
		}
		battmgr->oem_client = devm_pmic_glink_client_alloc(dev,
						YLP_OEM_OWNER,
						qcom_battmgr_oem_receive,
						qcom_battmgr_oem_pdr_notify,
						battmgr);
		if (IS_ERR(battmgr->oem_client)) {
			dev_warn(dev, "failed to allocate SoCCP OEM client: %ld\n",
				 PTR_ERR(battmgr->oem_client));
			battmgr->oem_client = NULL;
			battmgr->oem_enabled = false;
		} else {
			qcom_battmgr_wls_probe(battmgr);
			if (battmgr->oem_batt_sync_enabled) {
				ret = devm_delayed_work_autocancel(dev,
							   &battmgr->oem_batt_work,
							   qcom_battmgr_oem_batt_work);
				if (ret)
					return ret;
				battmgr->oem_batt_work_inited = true;
			}
			ret = devm_device_add_group(dev,
						    &qcom_battmgr_oem_group);
			if (ret)
				dev_warn(dev, "failed to add SoCCP attributes: %d\n",
					 ret);
		}
	}

	/*
	 * Registered last so this action is released before any of the clients,
	 * work items, sysfs groups or power supplies above.
	 */
	ret = devm_add_action_or_reset(dev, qcom_battmgr_teardown, battmgr);
	if (ret)
		return ret;

	pmic_glink_client_register(battmgr->client);
	if (battmgr->oem_client)
		pmic_glink_client_register(battmgr->oem_client);
	if (battmgr->ylp_poll_inited)
		mod_delayed_work(system_unbound_wq, &battmgr->ylp_poll_work,
				 msecs_to_jiffies(YLP_POLL_MS));
	if (battmgr->oem_client && battmgr->oem_dc_work_inited)
		mod_delayed_work(system_unbound_wq,
				 &battmgr->oem_dc_work,
				 msecs_to_jiffies(YLP_DC_AUTO_POLL_MS));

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
