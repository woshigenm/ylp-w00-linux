/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Honor YLP-W00 WCN7861 (Peach) Bluetooth board layer.
 *
 * Board firmware names, NVM tag rules, baud-rate decisions and quirk
 * predicates for YLP-W00/WCN7861 live here so shared btqca and hci_qca
 * code only consumes narrow helpers.
 */
#ifndef BTQCA_YLP_W00_H
#define BTQCA_YLP_W00_H

#include <asm/byteorder.h>
#include <linux/stddef.h>
#include <linux/types.h>

#include "btqca.h"

#define BTQCA_YLP_W00_BAUDRATE_8000000		0x15

#define BTQCA_YLP_W00_PATCH_MBN_FMT		"qca/brhbtfw%02x.mbn"
#define BTQCA_YLP_W00_PATCH_TLV_FMT		"qca/brhbtfw%02x.tlv"
#define BTQCA_YLP_W00_NVM_STEM			"brhbtnv"

#define BTQCA_YLP_W00_FW_PATCH_MBN		"qca/brhbtfw20.mbn"
#define BTQCA_YLP_W00_FW_PATCH_TLV		"qca/brhbtfw20.tlv"
#define BTQCA_YLP_W00_FW_NVM			"qca/brhbtnv20.b34"

/* Bound unacknowledged patch data to this many TLV segments. */
#define BTQCA_YLP_W00_PATCH_WINDOW_SEGMENTS	32

static inline bool btqca_ylp_w00_is_wcn7861(enum qca_btsoc_type soc_type)
{
	return soc_type == QCA_WCN7861;
}

/*
 * True for the WCN7861/Peach UART rate tuples where the vendor HAL skips
 * SetBaudRateReq and keeps the rate already negotiated by the peripheral
 * protocol. Sending 0xfc48 instead leaves the controller silent.
 */
static inline bool
btqca_ylp_w00_keep_current_baudrate(enum qca_btsoc_type soc_type,
				    const struct qca_btsoc_version *ver)
{
	u32 product_id = le32_to_cpu(ver->product_id);
	u32 soc_id = le32_to_cpu(ver->soc_id);
	u16 rom_ver = le16_to_cpu(ver->rom_ver);

	if (!btqca_ylp_w00_is_wcn7861(soc_type))
		return false;

	return ((soc_id == 0x40210100 && rom_ver == 0x0100) ||
		(soc_id == 0x40210200 && rom_ver == 0x0200)) &&
	       (product_id == 0x1e || product_id == 0x21);
}

/*
 * WCN7861 carries IBS configuration in the deep-sleep tag byte 1, while
 * older QCA SoCs enable IBS and deep sleep in byte 0 of each tag.
 */
static inline bool btqca_ylp_w00_nvm_hci_byte0_ibs(enum qca_btsoc_type soc_type)
{
	return !btqca_ylp_w00_is_wcn7861(soc_type);
}

static inline bool
btqca_ylp_w00_nvm_deep_sleep_byte1_ibs(enum qca_btsoc_type soc_type)
{
	return btqca_ylp_w00_is_wcn7861(soc_type);
}

static inline bool btqca_ylp_w00_baudrate_allowed(u8 baudrate)
{
	return baudrate <= QCA_BAUDRATE_3200000 ||
	       baudrate == BTQCA_YLP_W00_BAUDRATE_8000000;
}

static inline bool btqca_ylp_w00_speed_to_baudrate(int speed, u8 *baudrate)
{
	if (speed != 8000000)
		return false;

	*baudrate = BTQCA_YLP_W00_BAUDRATE_8000000;
	return true;
}

/*
 * The YLP-W00 peripheral setup switches the shared UART to 8 Mbps before
 * Bluetooth setup, so ELF rampatch segments can be paced by queued UART
 * bytes instead of per-segment delays.
 */
static inline bool
btqca_ylp_w00_patch_byte_pacing(enum qca_btsoc_type soc_type,
				const struct qca_fw_config *config)
{
	return btqca_ylp_w00_is_wcn7861(soc_type) &&
	       config->type == ELF_TYPE_PATCH &&
	       config->dnld_type == QCA_SKIP_EVT_VSE_CC;
}

void btqca_ylp_w00_rampatch_name(char *fwname, size_t max_size, u8 rom_ver,
				 u8 *type);
void btqca_ylp_w00_rampatch_fallback_name(char *fwname, size_t max_size,
					  u8 rom_ver, u8 *type);
void btqca_ylp_w00_nvm_name(char *fwname, size_t max_size,
			    const struct qca_btsoc_version *ver, u8 rom_ver,
			    u16 boardid);

#endif /* BTQCA_YLP_W00_H */
