/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * YLP-W00 board/OEM battery policy and stock configuration blobs.
 *
 * Board layer: tables and pure policy helpers reconstructed from the
 * YLP-W00 vendor adsp_charge/adsp_battery/adsp_dts configuration.  The
 * common qcom_battmgr driver consumes these through this header; generic
 * Qualcomm battery handling stays in qcom_battmgr_core.c.
 */
#ifndef _QCOM_BATTMGR_YLP_H
#define _QCOM_BATTMGR_YLP_H

#include <linux/types.h>

#define YLP_OEM_DC_STATE_SIZE		80
#define YLP_BATT_UI_CFG_WORDS		(1256 / 4)
#define YLP_CHARGE_SYNC_ITEM_COUNT	14

/* Battery temperature guard thresholds (tenths of a degree C). */
#define YLP_GUARD_TEMP_STEP		450
#define YLP_GUARD_TEMP_HALF		500
#define YLP_GUARD_TEMP_MAX		550
#define YLP_GUARD_HYST			30

/* Direct-charge guard thresholds (tenths of a degree C). */
#define YLP_DC_GUARD_TEMP_MIN		150
#define YLP_DC_GUARD_TEMP_MAX		450
#define YLP_DC_GUARD_TEMP_DISABLE_LOW	50
#define YLP_DC_GUARD_TEMP_DISABLE_HIGH	460

struct qcom_battmgr_oem_sync_item {
	u32 property;
	u32 value;
};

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

#define YLP_EXT_GUARD_HYST	3000	/* 3.0 C recovery hysteresis */

extern const struct ylp_thermal_zone_guard ylp_tz_guards[YLP_TZ_COUNT];
extern const struct qcom_battmgr_oem_sync_item
	ylp_charge_sync_items[YLP_CHARGE_SYNC_ITEM_COUNT];
extern const u8 ylp_dc_sc_sysfs_state[YLP_OEM_DC_STATE_SIZE];
extern const u8 ylp_dc_hsc_sysfs_state[YLP_OEM_DC_STATE_SIZE];
extern const u8 ylp_charger_dts_config[184];
extern const u32 ylp_battery_ui_config[YLP_BATT_UI_CFG_WORDS];
extern const u8 ylp_wls_priority_config[16];
extern const u8 ylp_wls_psy_config[80];
extern const u8 ylp_wls_acc_tx_config[86];
extern const u8 ylp_wls_cps8601_tx_config[156];
extern const u8 ylp_wls_mt5806_tx_config[156];
extern const u8 ylp_wls_reverse_charge_config[1264];

int qcom_battmgr_ylp_guard_target_ranges(int temp, int cur, int max,
					 int temp_step, int temp_half,
					 int temp_max, int hyst);
int qcom_battmgr_ylp_guard_target(int temp, int cur, int max);
bool qcom_battmgr_ylp_dc_temp_allowed(int temp);
bool qcom_battmgr_ylp_dc_temp_disable(int temp);

#endif /* _QCOM_BATTMGR_YLP_H */
