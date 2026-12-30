/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * YLP-W00 board rail votes for the shared Qualcomm WCN7861 power sequencer.
 * Board-specific voltage/load constraints stay here; the generic qcom-wcn
 * driver only consumes the selected table.
 */
#ifndef _PWRSEQ_QCOM_WCN_YLP_H
#define _PWRSEQ_QCOM_WCN_YLP_H

#include <linux/types.h>
#include <linux/soc/qcom/ylp-w00-quirks.h>

struct pwrseq_qcom_wcn_vreg_cfg {
	unsigned int min_uV;
	unsigned int max_uV;
	unsigned int load_uA;
};

/*
 * Honor YLP-W00 rail votes derived from the stock Bluetooth/WLAN regulator
 * configuration.  Applied only on that machine so other qcom,wcn7861-pmu
 * users keep their bootloader/default constraints.
 */
static const struct pwrseq_qcom_wcn_vreg_cfg pwrseq_wcn7861_ylp_vreg_cfgs[] = {
	/* vdd - S2J (shared with vdddig, stock 892-1036 mV) */
	{ 892000, 1036000, 0 },
	/* vddio - L2G 1.8 V */
	{ 1800000, 1800000, 30000 },
	/* vddio1p2 - L3G 1.2 V */
	{ 1200000, 1200000, 30000 },
	/* vddaon - S1J (stock wlan-aon 892-1000 mV) */
	{ 892000, 1000000, 0 },
	/* vdddig - S2J (stock 892-1036 mV) */
	{ 892000, 1036000, 0 },
	/* vddrfa1p2 - S7F (board max 1372 mV; stock 1328-1430 mV) */
	{ 1328000, 1372000, 0 },
	/* vddrfa1p8 - S8F (stock 1876-2000 mV) */
	{ 1876000, 2000000, 0 },
};

static inline const struct pwrseq_qcom_wcn_vreg_cfg *
pwrseq_qcom_wcn_ylp_vreg_cfgs(void)
{
	if (!ylp_w00_machine())
		return NULL;

	return pwrseq_wcn7861_ylp_vreg_cfgs;
}

#endif /* _PWRSEQ_QCOM_WCN_YLP_H */
