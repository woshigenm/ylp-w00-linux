/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_SOC_QCOM_YLP_W00_QUIRKS_H
#define _LINUX_SOC_QCOM_YLP_W00_QUIRKS_H

#include <linux/of.h>
#include <linux/types.h>

/*
 * Board-layer quirk decisions for Honor YLP-W00 (HNYLP-Q).
 *
 * Shared drivers use these helpers instead of open-coding the machine
 * compatible check, so board-specific policy stays narrow and auditable.
 */

#define YLP_W00_MACHINE_COMPATIBLE	"honor,ylp-w00"

static inline bool ylp_w00_machine(void)
{
	return of_machine_is_compatible(YLP_W00_MACHINE_COMPATIBLE);
}

/* ASoC q6apm-dai: skip the generic 480-frame DSP step on YLP-W00. */
static inline bool ylp_w00_q6apm_waive_480_frame_step(void)
{
	return ylp_w00_machine();
}

/* pinctrl-lpass-lpi: manage LPI clocks as a bulk clock group on YLP-W00. */
static inline bool ylp_w00_lpi_use_bulk_clks(void)
{
	return ylp_w00_machine();
}

/* SoundWire: verify the fixed WCD939x slave after resume on YLP-W00. */
static inline bool ylp_w00_sdw_verify_wcd(void)
{
	return ylp_w00_machine();
}

/* SoundWire: retain the controller across system suspend on YLP-W00. */
static inline bool ylp_w00_sdw_system_sleep_quirk(void)
{
	return ylp_w00_machine();
}

#endif /* _LINUX_SOC_QCOM_YLP_W00_QUIRKS_H */
