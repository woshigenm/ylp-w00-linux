/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Honor YLP-W00 VADC board data and vendor DT scale-function compatibility.
 */
#ifndef _QCOM_VADC_HONOR_H
#define _QCOM_VADC_HONOR_H

#include <linux/iio/adc/qcom-vadc-common.h>
#include <linux/stddef.h>

#define QCOM_VADC_HONOR_100K_SCALE_FN_TYPE	0x1c

struct vadc_map_pt;

int qcom_vadc7_scale_hw_calib_therm_honor_100k(const struct u32_fract *prescale,
					       const struct adc5_data *data,
					       u16 adc_code, int *result_mdec);
const struct vadc_map_pt *qcom_vadc_honor_100k_map(u32 *size);

static inline bool qcom_vadc_honor_parse_scale_fn_type(u32 value,
						       enum vadc_scale_fn_type *scale_fn_type)
{
	if (value != QCOM_VADC_HONOR_100K_SCALE_FN_TYPE)
		return false;

	*scale_fn_type = SCALE_HW_CALIB_THERM_100K_HONOR;
	return true;
}

#endif /* _QCOM_VADC_HONOR_H */
