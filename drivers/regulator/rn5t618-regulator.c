// SPDX-License-Identifier: GPL-2.0-only
/*
 * Regulator driver for Ricoh RN5T618 PMIC
 *
 * Copyright (C) 2014 Beniamino Galvani <b.galvani@gmail.com>
 */

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/math.h>
#include <linux/mfd/rn5t618.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>

#include <dt-bindings/regulator/ricoh,rc5t619-regulator.h>

static const struct regulator_ops rn5t618_reg_ops = {
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.is_enabled		= regulator_is_enabled_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.list_voltage		= regulator_list_voltage_linear,
};

#define REG(rid, ereg, emask, vreg, vmask, min, max, step)		\
	{								\
		.name		= #rid,					\
		.of_match	= of_match_ptr(#rid),			\
		.regulators_node = of_match_ptr("regulators"),		\
		.id		= RN5T618_##rid,			\
		.type		= REGULATOR_VOLTAGE,			\
		.owner		= THIS_MODULE,				\
		.ops		= &rn5t618_reg_ops,			\
		.n_voltages	= ((max) - (min)) / (step) + 1,		\
		.min_uV		= (min),				\
		.uV_step	= (step),				\
		.enable_reg	= RN5T618_##ereg,			\
		.enable_mask	= (emask),				\
		.vsel_reg	= RN5T618_##vreg,			\
		.vsel_mask	= (vmask),				\
	}

static const struct regulator_desc rn5t567_regulators[] = {
	/* DCDC */
	REG(DCDC1, DC1CTL, BIT(0), DC1DAC, 0xff, 600000, 3500000, 12500),
	REG(DCDC2, DC2CTL, BIT(0), DC2DAC, 0xff, 600000, 3500000, 12500),
	REG(DCDC3, DC3CTL, BIT(0), DC3DAC, 0xff, 600000, 3500000, 12500),
	REG(DCDC4, DC4CTL, BIT(0), DC4DAC, 0xff, 600000, 3500000, 12500),
	/* LDO */
	REG(LDO1, LDOEN1, BIT(0), LDO1DAC, 0x7f, 900000, 3500000, 25000),
	REG(LDO2, LDOEN1, BIT(1), LDO2DAC, 0x7f, 900000, 3500000, 25000),
	REG(LDO3, LDOEN1, BIT(2), LDO3DAC, 0x7f, 600000, 3500000, 25000),
	REG(LDO4, LDOEN1, BIT(3), LDO4DAC, 0x7f, 900000, 3500000, 25000),
	REG(LDO5, LDOEN1, BIT(4), LDO5DAC, 0x7f, 900000, 3500000, 25000),
	/* LDO RTC */
	REG(LDORTC1, LDOEN2, BIT(4), LDORTCDAC, 0x7f, 1200000, 3500000, 25000),
	REG(LDORTC2, LDOEN2, BIT(5), LDORTC2DAC, 0x7f, 900000, 3500000, 25000),
};

static const struct regulator_desc rn5t618_regulators[] = {
	/* DCDC */
	REG(DCDC1, DC1CTL, BIT(0), DC1DAC, 0xff, 600000, 3500000, 12500),
	REG(DCDC2, DC2CTL, BIT(0), DC2DAC, 0xff, 600000, 3500000, 12500),
	REG(DCDC3, DC3CTL, BIT(0), DC3DAC, 0xff, 600000, 3500000, 12500),
	/* LDO */
	REG(LDO1, LDOEN1, BIT(0), LDO1DAC, 0x7f, 900000, 3500000, 25000),
	REG(LDO2, LDOEN1, BIT(1), LDO2DAC, 0x7f, 900000, 3500000, 25000),
	REG(LDO3, LDOEN1, BIT(2), LDO3DAC, 0x7f, 600000, 3500000, 25000),
	REG(LDO4, LDOEN1, BIT(3), LDO4DAC, 0x7f, 900000, 3500000, 25000),
	REG(LDO5, LDOEN1, BIT(4), LDO5DAC, 0x7f, 900000, 3500000, 25000),
	/* LDO RTC */
	REG(LDORTC1, LDOEN2, BIT(4), LDORTCDAC, 0x7f, 1700000, 3500000, 25000),
	REG(LDORTC2, LDOEN2, BIT(5), LDORTC2DAC, 0x7f, 900000, 3500000, 25000),
};

static const struct regulator_desc rc5t619_regulators[] = {
	/* DCDC */
	REG(DCDC1, DC1CTL, BIT(0), DC1DAC, 0xff, 600000, 3500000, 12500),
	REG(DCDC2, DC2CTL, BIT(0), DC2DAC, 0xff, 600000, 3500000, 12500),
	REG(DCDC3, DC3CTL, BIT(0), DC3DAC, 0xff, 600000, 3500000, 12500),
	REG(DCDC4, DC4CTL, BIT(0), DC4DAC, 0xff, 600000, 3500000, 12500),
	REG(DCDC5, DC5CTL, BIT(0), DC5DAC, 0xff, 600000, 3500000, 12500),
	/* LDO */
	REG(LDO1, LDOEN1, BIT(0), LDO1DAC, 0x7f, 900000, 3500000, 25000),
	REG(LDO2, LDOEN1, BIT(1), LDO2DAC, 0x7f, 900000, 3500000, 25000),
	REG(LDO3, LDOEN1, BIT(2), LDO3DAC, 0x7f, 900000, 3500000, 25000),
	REG(LDO4, LDOEN1, BIT(3), LDO4DAC, 0x7f, 900000, 3500000, 25000),
	REG(LDO5, LDOEN1, BIT(4), LDO5DAC, 0x7f, 600000, 3500000, 25000),
	REG(LDO6, LDOEN1, BIT(5), LDO6DAC, 0x7f, 600000, 3500000, 25000),
	REG(LDO7, LDOEN1, BIT(6), LDO7DAC, 0x7f, 900000, 3500000, 25000),
	REG(LDO8, LDOEN1, BIT(7), LDO8DAC, 0x7f, 900000, 3500000, 25000),
	REG(LDO9, LDOEN2, BIT(0), LDO9DAC, 0x7f, 900000, 3500000, 25000),
	REG(LDO10, LDOEN2, BIT(1), LDO10DAC, 0x7f, 900000, 3500000, 25000),
	/* LDO RTC */
	REG(LDORTC1, LDOEN2, BIT(4), LDORTCDAC, 0x7f, 1700000, 3500000, 25000),
	REG(LDORTC2, LDOEN2, BIT(5), LDORTC2DAC, 0x7f, 900000, 3500000, 25000),
};

/*
 * What the RC5T619's outputs do while the SoC asks for standby. The registers
 * can be written at any time, they count only then. Two of them are not in a
 * public document: the vendor's kernel for e-readers with this chip uses them
 * this way.
 *
 * The cache can't be trusted here: hibernation switches the chip off, and it
 * comes back with its own values. regmap_write_bits() always writes.
 */
#define RC5T619_SLOT_SLP	GENMASK(3, 0)	/* slot of the standby sequence */
#define RC5T619_SLOT_SLP_OFF	0xe		/* its last slot */
#define RC5T619_SLOT_SLP_ON	0xf		/* takes no part, stays on */
#define RC5T619_DCCTL_SLP_PSM	BIT(7)
#define RC5T619_DCDC_SLP_OFFSET	(RN5T618_DC1DAC_SLP - RN5T618_DC1DAC)

static int rc5t619_set_slot(struct regulator_dev *rdev, unsigned int slot)
{
	return regmap_write_bits(rdev->regmap,
				 RN5T618_DC1_SLOT + rdev->desc->id - RN5T618_DCDC1,
				 RC5T619_SLOT_SLP, slot);
}

static int rc5t619_set_suspend_enable(struct regulator_dev *rdev)
{
	return rc5t619_set_slot(rdev, RC5T619_SLOT_SLP_ON);
}

static int rc5t619_set_suspend_disable(struct regulator_dev *rdev)
{
	return rc5t619_set_slot(rdev, RC5T619_SLOT_SLP_OFF);
}

/* rounds up: some device trees give a voltage between two steps */
static int rc5t619_dcdc_set_suspend_voltage(struct regulator_dev *rdev, int uV)
{
	const struct regulator_desc *desc = rdev->desc;
	unsigned int sel;

	if (uV < (int)desc->min_uV)
		return -EINVAL;
	sel = DIV_ROUND_UP(uV - desc->min_uV, desc->uV_step);
	if (sel >= desc->n_voltages)
		return -EINVAL;

	return regmap_write_bits(rdev->regmap,
				 desc->vsel_reg + RC5T619_DCDC_SLP_OFFSET,
				 desc->vsel_mask, sel);
}

static unsigned int rc5t619_of_map_mode(unsigned int mode)
{
	switch (mode) {
	case RC5T619_REGULATOR_MODE_NORMAL:
		return REGULATOR_MODE_NORMAL;
	case RC5T619_REGULATOR_MODE_LOW_POWER:
		return REGULATOR_MODE_STANDBY;
	default:
		return REGULATOR_MODE_INVALID;
	}
}

static int rc5t619_set_suspend_mode(struct regulator_dev *rdev, unsigned int mode)
{
	const struct regulator_desc *desc = rdev->desc;
	unsigned int reg, bit;

	if (desc->id <= RN5T618_DCDC5) {
		reg = desc->enable_reg;
		bit = RC5T619_DCCTL_SLP_PSM;
	} else {
		/* same order as the enable bits */
		reg = RN5T618_LDOECO_SLP;
		bit = desc->enable_mask;
	}

	switch (mode) {
	case REGULATOR_MODE_NORMAL:
		return regmap_write_bits(rdev->regmap, reg, bit, 0);
	case REGULATOR_MODE_STANDBY:
		return regmap_write_bits(rdev->regmap, reg, bit, bit);
	default:
		return -EINVAL;
	}
}

/*
 * The chip keeps its registers over a restart of the SoC. Take back what the
 * device tree asked for, so that another system finds outputs that stay on.
 * The voltage may stay, every system that uses standby has to choose one.
 */
static int rc5t619_resume(struct regulator_dev *rdev)
{
	const struct regulation_constraints *c = rdev->constraints;
	int ret = 0, err = 0;

	if (c->state_mem.enabled == DISABLE_IN_SUSPEND ||
	    c->state_standby.enabled == DISABLE_IN_SUSPEND)
		ret = rc5t619_set_slot(rdev, RC5T619_SLOT_SLP_ON);
	if (c->state_mem.mode || c->state_standby.mode)
		err = rc5t619_set_suspend_mode(rdev, REGULATOR_MODE_NORMAL);

	return ret ?: err;
}

#define RC5T619_OPS							\
	.enable			= regulator_enable_regmap,		\
	.disable		= regulator_disable_regmap,		\
	.is_enabled		= regulator_is_enabled_regmap,		\
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,	\
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,	\
	.list_voltage		= regulator_list_voltage_linear,	\
	.set_suspend_enable	= rc5t619_set_suspend_enable,		\
	.set_suspend_disable	= rc5t619_set_suspend_disable,		\
	.resume			= rc5t619_resume

static const struct regulator_ops rc5t619_dcdc_ops = {
	RC5T619_OPS,
	.set_suspend_voltage	= rc5t619_dcdc_set_suspend_voltage,
	.set_suspend_mode	= rc5t619_set_suspend_mode,
};

/* LDO1 to 6 have a low-power mode, "eco" */
static const struct regulator_ops rc5t619_ldo_eco_ops = {
	RC5T619_OPS,
	.set_suspend_mode	= rc5t619_set_suspend_mode,
};

static const struct regulator_ops rc5t619_ldo_ops = {
	RC5T619_OPS,
};

static bool rc5t619_has_suspend_state(struct device_node *regulators, const char *name)
{
	struct device_node *np __free(device_node) =
		of_get_child_by_name(regulators, name);
	struct device_node *mem __free(device_node) =
		of_get_child_by_name(np, "regulator-state-mem");
	struct device_node *standby __free(device_node) =
		of_get_child_by_name(np, "regulator-state-standby");

	return mem || standby;
}

/*
 * Only for an output whose node says what to do in standby. The core warns at
 * every standby about the others if they have these operations.
 */
static void rc5t619_add_suspend(struct regulator_desc *desc)
{
	switch (desc->id) {
	case RN5T618_DCDC1 ... RN5T618_DCDC5:
		desc->ops = &rc5t619_dcdc_ops;
		desc->of_map_mode = rc5t619_of_map_mode;
		break;
	case RN5T618_LDO1 ... RN5T618_LDO6:
		desc->ops = &rc5t619_ldo_eco_ops;
		desc->of_map_mode = rc5t619_of_map_mode;
		break;
	case RN5T618_LDO7 ... RN5T618_LDO10:
		desc->ops = &rc5t619_ldo_ops;
		break;
	}
}

static int rn5t618_regulator_probe(struct platform_device *pdev)
{
	struct rn5t618 *rn5t618 = dev_get_drvdata(pdev->dev.parent);
	struct regulator_config config = { };
	struct regulator_dev *rdev;
	struct device_node *np __free(device_node) =
		of_get_child_by_name(pdev->dev.parent->of_node, "regulators");
	const struct regulator_desc *regulators;
	int i;
	int num_regulators = 0;

	switch (rn5t618->variant) {
	case RN5T567:
		regulators = rn5t567_regulators;
		num_regulators = ARRAY_SIZE(rn5t567_regulators);
		break;
	case RN5T618:
		regulators = rn5t618_regulators;
		num_regulators = ARRAY_SIZE(rn5t618_regulators);
		break;
	case RC5T619:
		regulators = rc5t619_regulators;
		num_regulators = ARRAY_SIZE(rc5t619_regulators);
		break;
	default:
		return -EINVAL;
	}

	config.dev = pdev->dev.parent;
	config.regmap = rn5t618->regmap;

	for (i = 0; i < num_regulators; i++) {
		const struct regulator_desc *desc = &regulators[i];

		if (rn5t618->variant == RC5T619 &&
		    rc5t619_has_suspend_state(np, desc->name)) {
			struct regulator_desc *own;

			own = devm_kmemdup(&pdev->dev, desc, sizeof(*desc), GFP_KERNEL);
			if (!own)
				return -ENOMEM;
			rc5t619_add_suspend(own);
			desc = own;
		}

		rdev = devm_regulator_register(&pdev->dev, desc, &config);
		if (IS_ERR(rdev)) {
			dev_err(&pdev->dev, "failed to register %s regulator\n",
				regulators[i].name);
			return PTR_ERR(rdev);
		}
	}

	return 0;
}

static struct platform_driver rn5t618_regulator_driver = {
	.probe = rn5t618_regulator_probe,
	.driver = {
		.name	= "rn5t618-regulator",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};

module_platform_driver(rn5t618_regulator_driver);

MODULE_ALIAS("platform:rn5t618-regulator");
MODULE_AUTHOR("Beniamino Galvani <b.galvani@gmail.com>");
MODULE_DESCRIPTION("RN5T618 regulator driver");
MODULE_LICENSE("GPL v2");

#if IS_ENABLED(CONFIG_REGULATOR_RN5T618_KUNIT_TEST)
#include "rn5t618-regulator-kunit.c"
#endif
