/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _QCOM_VADC_COMMON_INTERNAL_H
#define _QCOM_VADC_COMMON_INTERNAL_H

#include <linux/types.h>

/**
 * struct vadc_map_pt - Map the graph representation for ADC channel
 * @x: Represent the ADC digitized code.
 * @y: Represent the physical data which can be temperature, voltage,
 *     resistance.
 */
struct vadc_map_pt {
	s32 x;
	s32 y;
};

int qcom_vadc_map_voltage_temp(const struct vadc_map_pt *pts,
			       u32 tablesize, s32 input, int *output);

#endif /* _QCOM_VADC_COMMON_INTERNAL_H */
