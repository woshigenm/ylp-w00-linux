// SPDX-License-Identifier: BSD-3-Clause-Clear
/*
 * YLP-W00 WCN7861 (Peach) board firmware profile and host identity.
 */

#include <crypto/sha2.h>
#include <linux/export.h>
#include <linux/firmware.h>
#include <linux/hex.h>
#include <linux/string.h>

#include "core.h"
#include "debug.h"
#include "qmi.h"
#include "ylp-w00.h"

/* YLP-W00 VB stock profile. Keep the original file names, including W10.
 * Check the same buffer that is subsequently passed to MHI or WLFW.
 */
static const struct ylp_w00_fw_file {
	const char *key;
	const char *name;
	size_t size;
	const char *digest;
} ylp_w00_files[] = {
	{ ATH12K_AMSS_FILE, "amss20.bin", 7331904,
	  "3f5ba8a9a6c578628a40213454c533fbf6f6d1fb6c6989126bae392747a021bf" },
	{ ATH12K_YLP_W00_BOARD_FILE, ATH12K_YLP_W00_BOARD_FILE, 125432,
	  "03e4883fea8747a93fce5c4423120d2fc4e270c6546786ae216e60e600565155" },
	{ ATH12K_REGDB_FILE_NAME, "regdb.bin", 24278,
	  "0adb724bc932a8e1aa9aadea35d9a9b68295c7a5d779c69aecea0d1ea773ecab" },
	{ ATH12K_AUX_UC_FILE, "aux_ucode20.elf", 61440,
	  "65be6319f01593673b576bb4a420ec7d19554f529c5d5cb7b6e83d612ef2c7a8" },
	{ ATH12K_YLP_W00_QDSS_FILE, ATH12K_YLP_W00_QDSS_FILE, 6245,
	  "4683d8683437a11172723dc5820801aaaf5eb082336875a7664142582cc90cbb" },
	{ ATH12K_M3_FILE, "phy_ucode20.elf", 290816,
	  "a743050f00790ebc40a07bb11b46c414f9fc3aaa58e8d447f87cf64a50e4324c" },
};

/* CNSS copies the stock root model into a 64-byte buffer (including NUL).
 * This firmware identity is distinct from the mainline DT model.
 */
void ath12k_ylp_w00_host_cap_identity(struct qmi_wlanfw_host_cap_req_msg_v01 *req)
{
	static const char model[] = ATH12K_YLP_W00_HOST_MODEL;

	memcpy(req->platform_name, model, 63);
	req->platform_name[63] = '\0';
	req->platform_name_valid = 1;
	req->host_build_type = QMI_WLANFW_HOST_BUILD_TYPE_SECONDARY_V01;
	req->host_build_type_valid = 1;

	/* GNG 2.0 treats QDSS_CFG_MISS as permission to finish init at M3.
	 * Keep its AUX window open and supply the stock config after AUX.
	 */
	req->feature_list &= ~BIT_ULL(CNSS_QDSS_CFG_MISS_V01);
}

const struct firmware *
ath12k_ylp_w00_firmware_request(struct ath12k_base *ab, const char *file)
{
	u8 expected[SHA256_DIGEST_SIZE], digest[SHA256_DIGEST_SIZE];
	const struct firmware *fw;
	char path[100];
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(ylp_w00_files); i++) {
		const struct ylp_w00_fw_file *f = &ylp_w00_files[i];

		if (strcmp(f->key, file))
			continue;
		ath12k_core_create_firmware_path(ab, f->name, path, sizeof(path));
		ret = request_firmware(&fw, path, ab->dev);
		if (ret)
			return ERR_PTR(ret);
		sha256(fw->data, fw->size, digest);
		if (fw->size != f->size ||
		    hex2bin(expected, f->digest, sizeof(expected)) ||
		    memcmp(expected, digest, sizeof(expected))) {
			ath12k_err(ab, "Peach rejected %s\n", path);
			release_firmware(fw);
			return ERR_PTR(-EBADMSG);
		}
		ath12k_dbg(ab, ATH12K_DBG_BOOT, "Peach verified %s (%zu bytes)\n",
			   f->name, fw->size);
		return fw;
	}
	return ERR_PTR(-ENOENT);
}

/* Reject an incomplete deployment before allocating MHI resources. */
int ath12k_core_peach_preflight(struct ath12k_base *ab)
{
	const struct firmware *fw;
	int i;

	if (!ath12k_is_peach_hw(ab))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(ylp_w00_files); i++) {
		fw = ath12k_ylp_w00_firmware_request(ab, ylp_w00_files[i].key);
		if (IS_ERR(fw))
			return PTR_ERR(fw);
		release_firmware(fw);
	}
	return 0;
}
EXPORT_SYMBOL_GPL(ath12k_core_peach_preflight);
