/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef PHY_QCOM_REFGEN_H
#define PHY_QCOM_REFGEN_H

#include <linux/device.h>
#include <linux/regulator/consumer.h>

/*
 * On PHYs with a separate REFGEN supply the order is REFGEN, core, PLL.
 * The PHY core serializes the callbacks. Track the enabled prefix so an
 * interrupted unwind cannot consume another user's reference on retry.
 */
struct qcom_phy_refgen {
	struct regulator *supply;
	unsigned int held;
};

static inline int qcom_phy_refgen_disable(struct qcom_phy_refgen *ref,
					  struct regulator_bulk_data *vregs)
{
	while (ref->held) {
		unsigned int i = ref->held - 1;
		struct regulator *r = i ? vregs[i - 1].consumer : ref->supply;
		int ret;

		ret = regulator_disable(r);
		if (ret)
			return ret;
		ref->held--;
	}

	return 0;
}

static inline int qcom_phy_refgen_enable(struct device *dev, struct qcom_phy_refgen *ref,
					 struct regulator_bulk_data *vregs, unsigned int count)
{
	unsigned int i;
	int ret, err;

	/* Finish any incomplete unwind of a failed start before trying again. */
	ret = qcom_phy_refgen_disable(ref, vregs);
	if (ret)
		return ret;

	ret = regulator_enable(ref->supply);
	if (ret)
		return ret;

	ref->held = 1;
	for (i = 0; i < count; i++) {
		ret = regulator_enable(vregs[i].consumer);
		if (ret) {
			err = qcom_phy_refgen_disable(ref, vregs);
			if (err)
				dev_err(dev, "PHY supply rollback failed: %d\n", err);
			return ret;
		}
		ref->held++;
	}

	return 0;
}

#endif
