// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the RN5T618 regulators, included by rn5t618-regulator.c
 *
 * Copyright 2026 GlassineOS contributors
 */

#include <kunit/device.h>
#include <kunit/test.h>

static int t_read(void *context, unsigned int reg, unsigned int *val)
{
	*val = ((u8 *)context)[reg];
	return 0;
}

static int t_write(void *context, unsigned int reg, unsigned int val)
{
	((u8 *)context)[reg] = val;
	return 0;
}

static const struct regmap_config t_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
	.reg_read = t_read,
	.reg_write = t_write,
};

static struct regulator_dev *t_rdev(struct kunit *test, u8 **regs)
{
	struct regulator_dev *rdev;
	struct device *dev;

	*regs = kunit_kzalloc(test, 0x100, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, *regs);
	rdev = kunit_kzalloc(test, sizeof(*rdev), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, rdev);
	dev = kunit_device_register(test, "rn5t618-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	rdev->regmap = devm_regmap_init(dev, NULL, *regs, &t_config);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, rdev->regmap);

	return rdev;
}

/* Only the converter's own standby register changes, not the running voltage. */
static void t_suspend_voltage(struct kunit *test)
{
	static const u8 slp[] = {
		RN5T618_DC1DAC_SLP, RN5T618_DC2DAC_SLP, RN5T618_DC3DAC_SLP,
		RN5T618_DC4DAC_SLP, 0x3f,
	};
	struct regulator_dev *rdev;
	u8 *regs;
	int i, r;

	rdev = t_rdev(test, &regs);
	for (i = 0; i < ARRAY_SIZE(slp); i++) {
		memset(regs, 0x40, 0x100);
		rdev->desc = &rc5t619_regulators[i];
		KUNIT_ASSERT_NOT_NULL(test, rdev->desc->ops->set_suspend_voltage);
		KUNIT_EXPECT_EQ(test, 0, rdev->desc->ops->set_suspend_voltage(rdev, 975000));
		for (r = 0; r < 0x100; r++)
			KUNIT_EXPECT_EQ_MSG(test, regs[r], r == slp[i] ? 0x1e : 0x40,
					    "%s, register %#x", rdev->desc->name, r);
	}
}

/* A voltage the converter cannot make is refused and nothing is written. */
static void t_suspend_voltage_range(struct kunit *test)
{
	static const int bad[] = { 0, 599999, 980000, 3512500 };
	struct regulator_dev *rdev;
	u8 *regs;
	int i;

	rdev = t_rdev(test, &regs);
	rdev->desc = &rc5t619_regulators[0];
	regs[RN5T618_DC1DAC_SLP] = 0x40;
	for (i = 0; i < ARRAY_SIZE(bad); i++)
		KUNIT_EXPECT_LT(test, rdev->desc->ops->set_suspend_voltage(rdev, bad[i]), 0);
	KUNIT_EXPECT_EQ(test, regs[RN5T618_DC1DAC_SLP], 0x40);
}

/* The other regulators' standby registers are elsewhere: they offer nothing. */
static void t_only_converters(struct kunit *test)
{
	int i;

	for (i = 5; i < ARRAY_SIZE(rc5t619_regulators); i++)
		KUNIT_EXPECT_NULL_MSG(test, rc5t619_regulators[i].ops->set_suspend_voltage,
				      "%s", rc5t619_regulators[i].name);
}

static struct kunit_case rn5t618_cases[] = {
	KUNIT_CASE(t_suspend_voltage),
	KUNIT_CASE(t_suspend_voltage_range),
	KUNIT_CASE(t_only_converters),
	{ }
};

static struct kunit_suite rn5t618_suite = {
	.name = "rn5t618-regulator",
	.test_cases = rn5t618_cases,
};
kunit_test_suite(rn5t618_suite);
