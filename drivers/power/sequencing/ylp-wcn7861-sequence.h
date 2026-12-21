/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef YLP_WCN7861_SEQUENCE_H
#define YLP_WCN7861_SEQUENCE_H

#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/pwrseq/provider.h>

#define YLP_BT		BIT(0)
#define YLP_WLAN	BIT(1)
#define YLP_RAILS	6

enum ylp_step {
	YLP_PREPARE, YLP_VOTE, YLP_DROP, YLP_CLAMP, YLP_RELAX,
	YLP_PA_HIGH, YLP_PA_RESTORE, YLP_BT_LOW, YLP_BT_HIGH,
	YLP_WLAN_LOW, YLP_WLAN_HIGH, YLP_WAIT,
};

/* pwrseq serializes transitions and counts multiple references per target.
 * active tracks the two distinct consumers of the common rails and PA.
 */
struct ylp_power {
	int (*step)(struct ylp_power *p, enum ylp_step op, unsigned int arg);
	unsigned int active;
	unsigned int enabled;
	unsigned int blocked;
	bool unsafe;
	bool wlan_vote;
	bool inherited_pa;
};

static int ylp_drop(struct ylp_power *p)
{
	int ret;

	while (p->enabled) {
		ret = p->step(p, YLP_DROP, p->enabled - 1);
		if (ret)
			return ret;
		p->enabled--;
	}
	return 0;
}

static int ylp_reset(struct ylp_power *p, unsigned int side)
{
	int ret;

	if (side == YLP_WLAN)
		return p->step(p, YLP_WLAN_LOW, 0);

	ret = p->step(p, YLP_BT_LOW, 0);
	if (ret)
		return ret;
	return p->step(p, YLP_WAIT, 100);
}

static int ylp_start(struct ylp_power *p, unsigned int side)
{
	bool first = !p->active;
	bool wlan = side == YLP_WLAN;
	bool pa_attempted = false;
	int ret, undo = 0;

	if (p->unsafe || (p->blocked & side))
		return -EIO;
	if (first) {
		ret = p->step(p, YLP_PREPARE, 0);
		if (ret) {
			p->unsafe = true;
			goto fail;
		}
		p->wlan_vote = wlan;
		while (p->enabled < YLP_RAILS) {
			ret = p->step(p, YLP_VOTE, p->enabled);
			if (ret)
				goto drop;
			p->enabled++;
		}
	} else if (wlan) {
		ret = p->step(p, YLP_CLAMP, 0);
		if (ret)
			goto fail;
		p->wlan_vote = true;
	}

	if (!wlan) {
		ret = p->step(p, YLP_BT_LOW, 0);
		if (ret) {
			/* Unknown BT_EN level. Do not remove its supplies. */
			p->unsafe = true;
			goto fail;
		}
		p->step(p, YLP_WAIT, first ? 150 : 50);
		ret = p->step(p, YLP_BT_HIGH, 0);
		if (ret)
			goto reset;
		p->step(p, YLP_WAIT, 50);
	}
	if (first && !p->inherited_pa) {
		pa_attempted = true;
		ret = p->step(p, YLP_PA_HIGH, 0);
		if (ret)
			goto reset;
	}
	if (wlan) {
		ret = p->step(p, YLP_WLAN_HIGH, 0);
		if (ret)
			goto reset;
		p->step(p, YLP_WAIT, 10);
	}
	p->active |= side;
	return 0;

reset:
	undo = ylp_reset(p, side);
	if (undo)
		goto fail;
	if (pa_attempted) {
		undo = p->step(p, YLP_PA_RESTORE, 0);
		if (undo)
			goto fail;
	}
drop:
	if (first)
		undo = ylp_drop(p);
	else if (wlan)
		undo = p->step(p, YLP_RELAX, 0);
	if (!undo && wlan)
		p->wlan_vote = false;
fail:
	p->blocked |= side;
	if (undo || (first && p->enabled))
		p->unsafe = true;
	return ret;
}

static int ylp_stop(struct ylp_power *p, unsigned int side)
{
	int ret;

	if (p->unsafe)
		return -EIO;
	ret = ylp_reset(p, side);
	if (ret)
		goto fail;
	if (p->active == side) {
		if (!p->inherited_pa) {
			ret = p->step(p, YLP_PA_RESTORE, 0);
			if (ret)
				goto fail;
		}
		ret = ylp_drop(p);
		if (ret)
			goto fail;
	} else if (side == YLP_WLAN) {
		ret = p->step(p, YLP_RELAX, 0);
		if (ret)
			goto fail;
	}
	p->active &= ~side;
	if (side == YLP_WLAN)
		p->wlan_vote = false;
	return 0;
fail:
	p->unsafe = true;
	return ret;
}

static int ylp_bt_on(struct pwrseq_device *seq)
{
	return ylp_start(pwrseq_device_get_drvdata(seq), YLP_BT);
}

static int ylp_bt_off(struct pwrseq_device *seq)
{
	return ylp_stop(pwrseq_device_get_drvdata(seq), YLP_BT);
}

static int ylp_wlan_on(struct pwrseq_device *seq)
{
	return ylp_start(pwrseq_device_get_drvdata(seq), YLP_WLAN);
}

static int ylp_wlan_off(struct pwrseq_device *seq)
{
	return ylp_stop(pwrseq_device_get_drvdata(seq), YLP_WLAN);
}

static const struct pwrseq_unit_data bt_unit = {
	.name = "brahma", .enable = ylp_bt_on, .disable = ylp_bt_off,
};

static const struct pwrseq_unit_data wlan_unit = {
	.name = "peach", .enable = ylp_wlan_on, .disable = ylp_wlan_off,
};

static const struct pwrseq_target_data bt_target = {
	.name = "bluetooth", .unit = &bt_unit,
};

static const struct pwrseq_target_data wlan_target = {
	.name = "wlan", .unit = &wlan_unit,
};

static const struct pwrseq_target_data *dual_targets[] = {
	&wlan_target, &bt_target, NULL
};
#endif
