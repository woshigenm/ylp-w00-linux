/* SPDX-License-Identifier: BSD-3-Clause-Clear */
/*
 * YLP-W00 WCN7861 (Peach) board layer.
 *
 * Board identity, firmware naming/profile and platform-capability decisions
 * for Honor YLP-W00 live here so shared ath12k and wifi7 code only consumes
 * narrow helpers and never open-codes board data.
 */

#ifndef ATH12K_YLP_W00_H
#define ATH12K_YLP_W00_H

#include <linux/bits.h>
#include <linux/of.h>
#include <linux/soc/qcom/ylp-w00-quirks.h>
#include <linux/types.h>

#include "core.h"

#define ATH12K_YLP_W00_HOST_MODEL \
	"Honor Technologies, Inc. YLP base on Canoe QRD + ST54L + " \
	"Pandeiro"
#define ATH12K_YLP_W00_BOARD_FILE	"ylp_w10_bdwlan.elf"
#define ATH12K_YLP_W00_QDSS_FILE	"qdss_trace_config_v2.cfg"
#define ATH12K_PEACH_FW_DIR		"WCN7861/hw2.0"

/* CNSS reads this unwindowed MHI register before controller registration. */
#define ATH12K_PEACH_MHI_SOC_INFO	0x224
#define ATH12K_PEACH_HW_MAJOR		GENMASK(11, 8)
#define ATH12K_PEACH_HW_MINOR		GENMASK(7, 0)

struct firmware;
struct qmi_wlanfw_host_cap_req_msg_v01;

/* True for the WCN7861/Peach hardware profile regardless of board. */
static inline bool ath12k_is_peach_hw(const struct ath12k_base *ab)
{
	return ab->hw_rev == ATH12K_HW_WCN7861_HW20;
}

/* YLP-W00 board quirk on top of the WCN7861/Peach hardware profile. */
static inline bool ath12k_is_ylp_w00_peach(const struct ath12k_base *ab)
{
	return ath12k_is_peach_hw(ab) && ylp_w00_machine();
}

/*
 * YLP-W00 Peach CNSS node has no qcom,sleep-clk-support property. Its stock
 * host request omits TLV 0x13, including the non-QCOM bits.
 */
static inline bool ath12k_ylp_w00_platform_caps(const struct ath12k_base *ab,
						bool internal_sleep_clock)
{
	return internal_sleep_clock && !ath12k_is_ylp_w00_peach(ab);
}

/*
 * Peach advertises host feature 6, but target capability 2 in TLV 0x1a
 * independently controls whether WLFW accepts AUX after M3.
 */
static inline bool ath12k_peach_aux_allowed(const struct ath12k_base *ab,
					    bool enabled, bool valid, u64 caps)
{
	if (!enabled)
		return false;
	if (!ath12k_is_peach_hw(ab))
		return true;

	return valid && (caps & BIT_ULL(2));
}

/* WCN7861 is only bound on YLP-W00 with the board radio resources. */
static inline bool ath12k_ylp_w00_pci_allowed(struct device_node *np)
{
	return ylp_w00_machine() &&
	       of_device_is_compatible(np, "pci17cb,110e") &&
	       of_property_present(np, "honor,radio-sequencer");
}

void ath12k_ylp_w00_host_cap_identity(struct qmi_wlanfw_host_cap_req_msg_v01 *req);
const struct firmware *
ath12k_ylp_w00_firmware_request(struct ath12k_base *ab, const char *file);
int ath12k_core_peach_preflight(struct ath12k_base *ab);

#endif /* ATH12K_YLP_W00_H */
