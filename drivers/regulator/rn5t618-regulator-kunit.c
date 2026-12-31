// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the RC5T619 regulators, included by rn5t618-regulator.c
 *
 * Copyright 2026 GlassineOS contributors
 */

#include <kunit/device.h>
#include <kunit/test.h>

#define T_FILL	0x4b	/* no register may change that isn't meant to */

struct t_chip {
	u8 regs[0x100];
	struct regulator_dev rdev;
	struct regulator_desc desc;
	struct regulation_constraints constraints;
};

static int t_read(void *context, unsigned int reg, unsigned int *val)
{
	*val = ((struct t_chip *)context)->regs[reg];
	return 0;
}

static int t_write(void *context, unsigned int reg, unsigned int val)
{
	((struct t_chip *)context)->regs[reg] = val;
	return 0;
}

static const struct regmap_config t_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
	.reg_read = t_read,
	.reg_write = t_write,
	.cache_type = REGCACHE_MAPLE,	/* like the chip's driver */
};

static struct t_chip *t_chip(struct kunit *test)
{
	struct t_chip *chip;
	struct device *dev;

	chip = kunit_kzalloc(test, sizeof(*chip), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, chip);
	memset(chip->regs, T_FILL, sizeof(chip->regs));
	dev = kunit_device_register(test, "rc5t619-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	chip->rdev.regmap = devm_regmap_init(dev, NULL, chip, &t_config);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, chip->rdev.regmap);
	chip->rdev.desc = &chip->desc;
	chip->rdev.constraints = &chip->constraints;

	return chip;
}

static const struct regulator_ops *t_select(struct t_chip *chip, int i)
{
	memset(&chip->constraints, 0, sizeof(chip->constraints));
	chip->desc = rc5t619_regulators[i];
	rc5t619_add_suspend(&chip->desc);

	return chip->desc.ops;
}

/* exactly one register differs from what the chip held, and has this value */
static void t_only(struct kunit *test, struct t_chip *chip, int reg, u8 val)
{
	int r;

	for (r = 0; r < 0x100; r++)
		KUNIT_EXPECT_EQ_MSG(test, chip->regs[r], r == reg ? val : T_FILL,
				    "%s, register %#x", chip->desc.name, r);
}

static const u8 t_slots[] = {
	RN5T618_DC1_SLOT, RN5T618_DC2_SLOT, RN5T618_DC3_SLOT, RN5T618_DC4_SLOT,
	RN5T618_DC5_SLOT, RN5T618_LDO1_SLOT, RN5T618_LDO2_SLOT, RN5T618_LDO3_SLOT,
	RN5T618_LDO4_SLOT, RN5T618_LDO5_SLOT, RN5T618_LDO6_SLOT, RN5T618_LDO7_SLOT,
	RN5T618_LDO8_SLOT, RN5T618_LDO9_SLOT, RN5T618_LDO10_SLOT,
};

/* off in standby, on again after it; the power-on sequence (high half) stays */
static void t_off(struct kunit *test)
{
	struct t_chip *chip = t_chip(test);
	int i;

	for (i = 0; i < ARRAY_SIZE(t_slots); i++) {
		const struct regulator_ops *ops = t_select(chip, i);

		chip->constraints.state_mem.enabled = DISABLE_IN_SUSPEND;
		KUNIT_EXPECT_EQ(test, 0, ops->set_suspend_disable(&chip->rdev));
		t_only(test, chip, t_slots[i], 0x4e);
		KUNIT_EXPECT_EQ(test, 0, ops->resume(&chip->rdev));
		t_only(test, chip, t_slots[i], 0x4f);
		KUNIT_EXPECT_EQ(test, 0, regmap_write(chip->rdev.regmap, t_slots[i], T_FILL));
	}
}

static void t_on(struct kunit *test)
{
	struct t_chip *chip = t_chip(test);
	const struct regulator_ops *ops = t_select(chip, 6);	/* LDO2 */

	chip->constraints.state_mem.enabled = ENABLE_IN_SUSPEND;
	KUNIT_EXPECT_EQ(test, 0, ops->set_suspend_enable(&chip->rdev));
	t_only(test, chip, RN5T618_LDO2_SLOT, 0x4f);
}

/* the low-power mode: bit 7 of a converter's own register, one bit per LDO */
static void t_mode(struct kunit *test)
{
	static const u8 ctl[] = {
		RN5T618_DC1CTL, RN5T618_DC2CTL, RN5T618_DC3CTL, RN5T618_DC4CTL, RN5T618_DC5CTL,
	};
	struct t_chip *chip = t_chip(test);
	int i;

	for (i = 0; i < 11; i++) {
		const struct regulator_ops *ops = t_select(chip, i);
		u8 reg = i < 5 ? ctl[i] : RN5T618_LDOECO_SLP;
		u8 bit = i < 5 ? BIT(7) : BIT(i - 5);

		chip->constraints.state_mem.enabled = ENABLE_IN_SUSPEND;
		chip->constraints.state_mem.mode = REGULATOR_MODE_STANDBY;
		KUNIT_EXPECT_EQ(test, 0, ops->set_suspend_mode(&chip->rdev,
							 REGULATOR_MODE_STANDBY));
		t_only(test, chip, reg, T_FILL | bit);
		KUNIT_EXPECT_EQ(test, 0, ops->resume(&chip->rdev));
		t_only(test, chip, reg, T_FILL & ~bit);
		KUNIT_EXPECT_NE(test, 0, ops->set_suspend_mode(&chip->rdev, REGULATOR_MODE_FAST));
		t_only(test, chip, reg, T_FILL & ~bit);
		KUNIT_EXPECT_EQ(test, 0, regmap_write(chip->rdev.regmap, reg, T_FILL));
	}
	KUNIT_EXPECT_EQ(test, rc5t619_of_map_mode(RC5T619_REGULATOR_MODE_LOW_POWER),
			REGULATOR_MODE_STANDBY);
	KUNIT_EXPECT_EQ(test, rc5t619_of_map_mode(0), REGULATOR_MODE_INVALID);
}

/* a node that only says "on" leaves everything else as it was */
static void t_resume_unasked(struct kunit *test)
{
	struct t_chip *chip = t_chip(test);
	int i;

	for (i = 0; i < ARRAY_SIZE(t_slots); i++) {
		const struct regulator_ops *ops = t_select(chip, i);

		chip->constraints.state_mem.enabled = ENABLE_IN_SUSPEND;
		KUNIT_EXPECT_EQ(test, 0, ops->resume(&chip->rdev));
		t_only(test, chip, -1, 0);
	}
}

static void t_voltage(struct kunit *test)
{
	static const struct { int uV; u8 sel; } ok[] = {
		{ 975000, 0x1e }, { 900000, 0x18 }, { 600000, 0 }, { 3500000, 0xe8 },
		{ 1140000, 0x2c },	/* between two steps: 1.15 V */
	};
	static const int bad[] = { 0, 599999, 3500001 };
	struct t_chip *chip = t_chip(test);
	int i, v;

	for (i = 0; i < 5; i++) {
		const struct regulator_ops *ops = t_select(chip, i);
		u8 reg = RN5T618_DC1DAC_SLP + i;

		for (v = 0; v < ARRAY_SIZE(bad); v++)
			KUNIT_EXPECT_LT(test, ops->set_suspend_voltage(&chip->rdev, bad[v]), 0);
		t_only(test, chip, -1, 0);
		for (v = 0; v < ARRAY_SIZE(ok); v++) {
			KUNIT_EXPECT_EQ(test, 0, ops->set_suspend_voltage(&chip->rdev, ok[v].uV));
			t_only(test, chip, reg, ok[v].sel);
		}
		KUNIT_EXPECT_EQ(test, 0, regmap_write(chip->rdev.regmap, reg, T_FILL));
	}
}

/* hibernation resets the chip behind the cache: the next standby writes again */
static void t_after_power_loss(struct kunit *test)
{
	struct t_chip *chip = t_chip(test);
	const struct regulator_ops *ops = t_select(chip, 0);
	int i;

	for (i = 0; i < 2; i++) {
		KUNIT_EXPECT_EQ(test, 0, ops->set_suspend_voltage(&chip->rdev, 975000));
		KUNIT_EXPECT_EQ(test, 0, ops->set_suspend_disable(&chip->rdev));
		KUNIT_EXPECT_EQ(test, chip->regs[RN5T618_DC1DAC_SLP], 0x1e);
		KUNIT_EXPECT_EQ(test, chip->regs[RN5T618_DC1_SLOT], 0x4e);
		chip->regs[RN5T618_DC1DAC_SLP] = 0x40;
		chip->regs[RN5T618_DC1_SLOT] = 0x3f;
	}
}

/* without a state in the device tree the regulators have nothing for standby */
static void t_unasked(struct kunit *test)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(rc5t619_regulators); i++) {
		KUNIT_EXPECT_PTR_EQ(test, rc5t619_regulators[i].ops, &rn5t618_reg_ops);
		KUNIT_EXPECT_NULL(test, rc5t619_regulators[i].of_map_mode);
	}
	KUNIT_EXPECT_NULL(test, rn5t618_reg_ops.set_suspend_disable);
	KUNIT_EXPECT_NULL(test, rn5t618_reg_ops.resume);
	KUNIT_EXPECT_FALSE(test, rc5t619_has_suspend_state(NULL, "LDO1"));
}

static struct kunit_case rn5t618_cases[] = {
	KUNIT_CASE(t_off),
	KUNIT_CASE(t_on),
	KUNIT_CASE(t_mode),
	KUNIT_CASE(t_resume_unasked),
	KUNIT_CASE(t_voltage),
	KUNIT_CASE(t_after_power_loss),
	KUNIT_CASE(t_unasked),
	{ }
};

static struct kunit_suite rn5t618_suite = {
	.name = "rn5t618-regulator",
	.test_cases = rn5t618_cases,
};
kunit_test_suite(rn5t618_suite);
