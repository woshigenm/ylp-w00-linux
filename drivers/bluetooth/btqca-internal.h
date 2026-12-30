/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef BTQCA_INTERNAL_H
#define BTQCA_INTERNAL_H

#include <linux/stddef.h>
#include <linux/types.h>

#include "btqca.h"

void qca_get_nvm_name_by_board(char *fwname, size_t max_size,
			       const char *stem, enum qca_btsoc_type soc_type,
			       struct qca_btsoc_version ver, u8 rom_ver, u16 bid);

#endif /* BTQCA_INTERNAL_H */
