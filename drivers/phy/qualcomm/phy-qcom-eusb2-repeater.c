// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2023, Linaro Limited
 */

#include <linux/delay.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/regmap.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/spmi.h>
#include <linux/soc/qcom/ylp-w00-quirks.h>

/* eUSB2 status registers */
#define EUSB2_RPTR_STATUS		0x08
#define	RPTR_OK				BIT(7)

/* eUSB2 control registers */
#define EUSB2_EN_CTL1			0x46
#define EUSB2_RPTR_EN			BIT(7)

#define EUSB2_FORCE_EN_5		0xe8
#define F_CLK_19P2M_EN			BIT(6)

#define EUSB2_FORCE_VAL_5		0xeD
#define V_CLK_19P2M_EN			BIT(6)

#define EUSB2_TUNE_USB2_CROSSOVER	0x50
#define EUSB2_TUNE_IUSB2		0x51
#define EUSB2_TUNE_RES_FSDIF		0x52
#define EUSB2_TUNE_HSDISC		0x53
#define EUSB2_TUNE_SQUELCH_U		0x54
#define EUSB2_TUNE_USB2_SLEW		0x55
#define EUSB2_TUNE_USB2_EQU		0x56
#define EUSB2_TUNE_USB2_PREEM		0x57
#define EUSB2_TUNE_USB2_HS_COMP_CUR	0x58
#define EUSB2_TUNE_EUSB_SLEW		0x59
#define EUSB2_TUNE_EUSB_EQU		0x5A
#define EUSB2_TUNE_EUSB_HS_COMP_CUR	0x5B

static const int squelch_detector[] = {
	[0] = -6000,
	[1] = -5000,
	[2] = -4000,
	[3] = -3000,
	[4] = -2000,
	[5] = -1000,
	[6] = 0,
	[7] = 1000,
};

struct eusb2_repeater_init_tbl_reg {
	unsigned int reg;
	unsigned int value;
};

struct eusb2_repeater_cfg {
	const struct eusb2_repeater_init_tbl_reg *init_tbl;
	int init_tbl_num;
	const char * const *vreg_list;
	int num_vregs;
};

struct eusb2_repeater {
	struct device *dev;
	struct regmap *regmap;
	struct phy *phy;
	struct regulator_bulk_data *vregs;
	const struct eusb2_repeater_cfg *cfg;
	bool vregs_on;
	bool rptr_owned;
};

static const char * const pm8550b_vreg_l[] = {
	"vdd18", "vdd3",
};

static const struct eusb2_repeater_init_tbl_reg pm8550b_init_tbl[] = {
	{ EUSB2_TUNE_IUSB2, 0x8 },
	{ EUSB2_TUNE_SQUELCH_U, 0x3 },
	{ EUSB2_TUNE_USB2_PREEM, 0x5 },
};

static const struct eusb2_repeater_init_tbl_reg smb2360_init_tbl[] = {
	{ EUSB2_TUNE_IUSB2, 0x5 },
	{ EUSB2_TUNE_SQUELCH_U, 0x3 },
	{ EUSB2_TUNE_USB2_PREEM, 0x2 },
};

static const struct eusb2_repeater_init_tbl_reg smb2370_init_tbl[] = {
	{ EUSB2_TUNE_IUSB2, 0x4 },
	{ EUSB2_TUNE_SQUELCH_U, 0x3 },
	{ EUSB2_TUNE_USB2_SLEW, 0x7 },
	{ EUSB2_TUNE_USB2_PREEM, 0x0 },
};

static const struct eusb2_repeater_cfg pm8550b_eusb2_cfg = {
	.init_tbl	= pm8550b_init_tbl,
	.init_tbl_num	= ARRAY_SIZE(pm8550b_init_tbl),
	.vreg_list	= pm8550b_vreg_l,
	.num_vregs	= ARRAY_SIZE(pm8550b_vreg_l),
};

static const struct eusb2_repeater_cfg pmiv0104_eusb2_cfg = {
	/* No PMIC-specific init sequence, only board level tuning via DT */
	.init_tbl	= (struct eusb2_repeater_init_tbl_reg[]) {},
	.init_tbl_num	= 0,
	.vreg_list	= pm8550b_vreg_l,
	.num_vregs	= ARRAY_SIZE(pm8550b_vreg_l),
};

static const struct eusb2_repeater_cfg smb2360_eusb2_cfg = {
	.init_tbl	= smb2360_init_tbl,
	.init_tbl_num	= ARRAY_SIZE(smb2360_init_tbl),
	.vreg_list	= pm8550b_vreg_l,
	.num_vregs	= ARRAY_SIZE(pm8550b_vreg_l),
};

static const struct eusb2_repeater_cfg smb2370_eusb2_cfg = {
	.init_tbl	= smb2370_init_tbl,
	.init_tbl_num	= ARRAY_SIZE(smb2370_init_tbl),
	.vreg_list	= pm8550b_vreg_l,
	.num_vregs	= ARRAY_SIZE(pm8550b_vreg_l),
};

static int eusb2_repeater_init_vregs(struct eusb2_repeater *rptr)
{
	int num = rptr->cfg->num_vregs;
	struct device *dev = rptr->dev;
	int i;

	rptr->vregs = devm_kzalloc_objs(dev, *rptr->vregs, num);
	if (!rptr->vregs)
		return -ENOMEM;

	for (i = 0; i < num; i++)
		rptr->vregs[i].supply = rptr->cfg->vreg_list[i];

	return devm_regulator_bulk_get(dev, num, rptr->vregs);
}

struct eusb2_tune {
	const char *property;
	u8 reg;
	u8 mask;
};

static const struct eusb2_tune eusb2_tunes[] = {
	{ "qcom,tune-usb2-amplitude", EUSB2_TUNE_IUSB2, GENMASK(3, 0) },
	{ "qcom,squelch-detector-bp", EUSB2_TUNE_SQUELCH_U, GENMASK(2, 0) },
	{ NULL, EUSB2_TUNE_USB2_SLEW, GENMASK(2, 0) },
	{ "qcom,tune-usb2-preem", EUSB2_TUNE_USB2_PREEM, GENMASK(2, 0) },
	{ "qcom,tune-usb2-disc-thres", EUSB2_TUNE_HSDISC, GENMASK(2, 0) },
	{ "qcom,tune-res-fsdif", EUSB2_TUNE_RES_FSDIF, GENMASK(2, 0) },
};

static int eusb2_repeater_tune(struct eusb2_repeater *rptr, const struct eusb2_tune *tune)
{
	struct device_node *np = rptr->dev->of_node;
	s32 bp;
	u8 val;
	int i;

	if (tune->reg == EUSB2_TUNE_SQUELCH_U) {
		if (!of_property_read_s32(np, tune->property, &bp)) {
			for (i = 0; i < ARRAY_SIZE(squelch_detector); i++)
				if (squelch_detector[i] == bp)
					return regmap_update_bits(rptr->regmap, tune->reg,
								  tune->mask, i);
			return -EINVAL;
		}
	} else if (tune->property && !of_property_read_u8(np, tune->property, &val)) {
		if (val & ~tune->mask)
			return -EINVAL;
		return regmap_update_bits(rptr->regmap, tune->reg, tune->mask, val);
	}

	for (i = 0; i < rptr->cfg->init_tbl_num; i++) {
		const struct eusb2_repeater_init_tbl_reg *init = &rptr->cfg->init_tbl[i];

		if (init->reg == tune->reg)
			return regmap_update_bits(rptr->regmap, tune->reg, tune->mask, init->value);
	}
	return 0;
}

static bool eusb2_repeater_is_ylp(struct eusb2_repeater *rptr)
{
	return rptr->cfg == &pm8550b_eusb2_cfg &&
	       ylp_w00_machine();
}

static int eusb2_repeater_wait_ready(struct eusb2_repeater *rptr)
{
	unsigned int status;
	int i, ret;

	if (!eusb2_repeater_is_ylp(rptr))
		return regmap_read_poll_timeout(rptr->regmap, EUSB2_RPTR_STATUS, status,
						status & RPTR_OK, 10, 5);

	/* YLP checks READY up to five times, not for five microseconds. */
	for (i = 0; i < 5; i++) {
		if (i)
			usleep_range(10, 20);
		ret = regmap_read(rptr->regmap, EUSB2_RPTR_STATUS, &status);
		if (ret)
			return ret;
		if (status & RPTR_OK)
			return 0;
	}

	return -ETIMEDOUT;
}

/* The PMIC can retain RPTR_EN across a release of the supply votes. */
static int eusb2_repeater_disable(struct eusb2_repeater *rptr)
{
	unsigned int val;
	int ret;

	ret = regmap_clear_bits(rptr->regmap, EUSB2_EN_CTL1, EUSB2_RPTR_EN);
	if (ret)
		return ret;

	ret = regmap_read(rptr->regmap, EUSB2_EN_CTL1, &val);
	if (ret)
		return ret;

	return (val & EUSB2_RPTR_EN) ? -EIO : 0;
}

static int eusb2_repeater_cleanup(struct eusb2_repeater *rptr)
{
	int ret;

	if (rptr->rptr_owned) {
		ret = eusb2_repeater_disable(rptr);
		if (ret)
			return ret;
		rptr->rptr_owned = false;
	}
	if (rptr->vregs_on) {
		ret = regulator_bulk_disable(rptr->cfg->num_vregs, rptr->vregs);
		if (ret)
			return ret;
		rptr->vregs_on = false;
	}
	return 0;
}

static int eusb2_repeater_init(struct phy *phy)
{
	struct eusb2_repeater *rptr = phy_get_drvdata(phy);
	struct regmap *regmap = rptr->regmap;
	bool changed = false;
	int i, ret, err;

	/* Finish any incomplete unwind from a previous failed init/exit. */
	ret = eusb2_repeater_cleanup(rptr);
	if (ret)
		return ret;

	ret = regulator_bulk_enable(rptr->cfg->num_vregs, rptr->vregs);
	if (ret)
		return ret;
	rptr->vregs_on = true;

	ret = regmap_update_bits_check(regmap, EUSB2_EN_CTL1, EUSB2_RPTR_EN,
				       EUSB2_RPTR_EN, &changed);
	if (ret)
		goto err_cleanup;

	/* Apply the board setting or its PMIC default once per field. */
	for (i = 0; i < ARRAY_SIZE(eusb2_tunes); i++) {
		ret = eusb2_repeater_tune(rptr, &eusb2_tunes[i]);
		if (ret) {
			dev_err(rptr->dev, "failed to tune register %#x: %d\n",
				eusb2_tunes[i].reg, ret);
			goto err_cleanup;
		}
	}

	ret = eusb2_repeater_wait_ready(rptr);
	if (ret) {
		dev_err(rptr->dev, "failed to obtain repeater ready status: %d\n", ret);
		goto err_cleanup;
	}

	if (eusb2_repeater_is_ylp(rptr))
		rptr->rptr_owned = true;
	return 0;

err_cleanup:
	/* On failed init undo only an enable we actually changed on YLP. */
	if (changed && eusb2_repeater_is_ylp(rptr))
		rptr->rptr_owned = true;
	err = eusb2_repeater_cleanup(rptr);
	if (err)
		dev_err(rptr->dev, "repeater cleanup incomplete (retryable): %d\n",
			err);
	return ret;
}

static int eusb2_repeater_set_mode(struct phy *phy,
				   enum phy_mode mode, int submode)
{
	struct eusb2_repeater *rptr = phy_get_drvdata(phy);
	bool force;
	int ret;

	switch (mode) {
	case PHY_MODE_USB_HOST:
		/* Avoid CM.Lx while the repeater is already in Lx. */
		force = true;
		break;
	case PHY_MODE_USB_DEVICE:
		/* Shared rails can leave the host override set across role changes. */
		force = false;
		break;
	default:
		return -EINVAL;
	}

	ret = regmap_update_bits(rptr->regmap, EUSB2_FORCE_EN_5, F_CLK_19P2M_EN,
				 force ? F_CLK_19P2M_EN : 0);
	if (ret)
		return ret;
	return regmap_update_bits(rptr->regmap, EUSB2_FORCE_VAL_5, V_CLK_19P2M_EN,
				  force ? V_CLK_19P2M_EN : 0);
}

static int eusb2_repeater_exit(struct phy *phy)
{
	struct eusb2_repeater *rptr = phy_get_drvdata(phy);
	int ret;

	ret = eusb2_repeater_cleanup(rptr);
	if (ret)
		dev_err(rptr->dev, "partial repeater shutdown (retryable): %d\n", ret);
	return ret;
}

static void eusb2_repeater_devm_cleanup(void *data)
{
	struct eusb2_repeater *rptr = data;
	int ret;

	ret = eusb2_repeater_cleanup(rptr);
	if (ret)
		dev_err(rptr->dev, "remove cleanup incomplete: %d\n", ret);
}

static const struct phy_ops eusb2_repeater_ops = {
	.init		= eusb2_repeater_init,
	.exit		= eusb2_repeater_exit,
	.set_mode	= eusb2_repeater_set_mode,
	.owner		= THIS_MODULE,
};

static int eusb2_repeater_probe(struct platform_device *pdev)
{
	struct regmap_config eusb2_regmap_config = {
		.reg_bits = 16,
		.val_bits = 8,
		.max_register = 0xff,
		.fast_io = true,
	};
	struct spmi_device *sparent;
	struct eusb2_repeater *rptr;
	struct spmi_subdevice *sub_sdev;
	struct device *dev = &pdev->dev;
	struct phy_provider *phy_provider;
	struct device_node *np = dev->of_node;
	int ret;

	rptr = devm_kzalloc_obj(dev, *rptr);
	if (!rptr)
		return -ENOMEM;

	rptr->dev = dev;
	dev_set_drvdata(dev, rptr);

	rptr->cfg = of_device_get_match_data(dev);
	if (!rptr->cfg)
		return -EINVAL;

	sparent = spmi_get_parent_spmi_device(dev);
	if (!sparent)
		return -ENODEV;

	sub_sdev = devm_spmi_subdevice_alloc_and_add(dev, sparent);
	if (IS_ERR(sub_sdev))
		return PTR_ERR(sub_sdev);

	ret = device_property_read_u32(dev, "reg", &eusb2_regmap_config.reg_base);
	if (ret < 0)
		return ret;

	rptr->regmap = devm_regmap_init_spmi_ext(&sub_sdev->sdev, &eusb2_regmap_config);
	if (IS_ERR(rptr->regmap))
		return PTR_ERR(rptr->regmap);

	ret = eusb2_repeater_init_vregs(rptr);
	if (ret < 0) {
		dev_err(dev, "unable to get supplies\n");
		return ret;
	}

	rptr->phy = devm_phy_create(dev, np, &eusb2_repeater_ops);
	if (IS_ERR(rptr->phy)) {
		dev_err(dev, "failed to create PHY: %d\n", ret);
		return PTR_ERR(rptr->phy);
	}

	phy_set_drvdata(rptr->phy, rptr);

	phy_provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	if (IS_ERR(phy_provider))
		return PTR_ERR(phy_provider);

	return devm_add_action_or_reset(dev, eusb2_repeater_devm_cleanup, rptr);
}

static const struct of_device_id eusb2_repeater_of_match_table[] = {
	{
		.compatible = "qcom,pm8550b-eusb2-repeater",
		.data = &pm8550b_eusb2_cfg,
	},
	{
		.compatible = "qcom,pmiv0104-eusb2-repeater",
		.data = &pmiv0104_eusb2_cfg,
	},
	{
		.compatible = "qcom,smb2360-eusb2-repeater",
		.data = &smb2360_eusb2_cfg,
	},
	{
		.compatible = "qcom,smb2370-eusb2-repeater",
		.data = &smb2370_eusb2_cfg,
	},
	{ },
};
MODULE_DEVICE_TABLE(of, eusb2_repeater_of_match_table);

static struct platform_driver eusb2_repeater_driver = {
	.probe		= eusb2_repeater_probe,
	.driver = {
		.name	= "qcom-eusb2-repeater",
		.of_match_table = eusb2_repeater_of_match_table,
	},
};

module_platform_driver(eusb2_repeater_driver);

MODULE_DESCRIPTION("Qualcomm PMIC eUSB2 Repeater driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("SPMI");
