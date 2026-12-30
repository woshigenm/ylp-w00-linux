// SPDX-License-Identifier: GPL-2.0-only
/*
 * Honor YLP-W00 WCN7861 (Peach) Bluetooth board firmware naming.
 */
#include <linux/kernel.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#include "btqca-internal.h"
#include "btqca-ylp-w00.h"

void btqca_ylp_w00_rampatch_name(char *fwname, size_t max_size, u8 rom_ver,
				 u8 *type)
{
	/* Brahma/YLP stock ships the patch as .mbn (ELF). */
	*type = ELF_TYPE_PATCH;
	snprintf(fwname, max_size, BTQCA_YLP_W00_PATCH_MBN_FMT, rom_ver);
}

void btqca_ylp_w00_rampatch_fallback_name(char *fwname, size_t max_size,
					  u8 rom_ver, u8 *type)
{
	/* Fall back to a TLV rampatch if the ELF image is absent. */
	*type = TLV_TYPE_PATCH;
	snprintf(fwname, max_size, BTQCA_YLP_W00_PATCH_TLV_FMT, rom_ver);
}

void btqca_ylp_w00_nvm_name(char *fwname, size_t max_size,
			    const struct qca_btsoc_version *ver, u8 rom_ver,
			    u16 boardid)
{
	qca_get_nvm_name_by_board(fwname, max_size, BTQCA_YLP_W00_NVM_STEM,
				  QCA_WCN7861, *ver, rom_ver, boardid);
}
