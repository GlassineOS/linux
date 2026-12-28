// SPDX-License-Identifier: GPL-2.0-only
/*
 * i.MX6SL: what a power loss takes from the SoC's registers and no driver of
 * its own puts back.
 *
 * A suspend to RAM keeps these registers. Hibernation does not: the image is
 * resumed by a kernel which has just started, so they hold what that kernel's
 * built-in drivers set up. Clocks, pads and wake-up masks which drivers set
 * up later (modules, among them the display's) are missing.
 *
 * The clocks everything runs from (ARM, AHB, IPG, MMDC, the PFDs in use) are
 * those of the resuming kernel, which is the same one, so they are left out
 * or already hold the saved value: a register is written only if it differs.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/of_address.h>
#include <linux/printk.h>
#include <linux/syscore_ops.h>

#include "common.h"

struct imx6sl_range {
	u16 first, last;	/* offsets, both included, 32 bit registers */
	u32 mask;		/* the bits which are put back */
};

struct imx6sl_block {
	const char *compatible;
	const struct imx6sl_range *ranges;
	unsigned int num_ranges;
	void __iomem *base;
};

/* muxes and pads before the gates open: the order of the blocks matters */
static const struct imx6sl_range iomuxc_ranges[] = {
	/* general purpose registers, pad muxes, pad settings, input selects */
	{ 0x000, 0x034, ~0 },
	{ 0x04c, 0x884, ~0 },
};

static const struct imx6sl_range anatop_ranges[] = {
	/* the PFDs of PLL3 and PLL2, without the bits which toggle when they settle */
	{ 0x0f0, 0x0f0, ~0x40404040 },
	{ 0x100, 0x100, ~0x40404040 },
	{ 0x170, 0x170, 0xc0008000 },	/* the video and audio post dividers */
};

static const struct imx6sl_range ccm_ranges[] = {
	/* CBCMR without the muxes of the buses: the 2D cores, the EPDC pixel divider */
	{ 0x018, 0x018, 0xff800330 },
	{ 0x034, 0x03c, ~0 },		/* CHSCCDR, CSCDR2, CSCDR3: EPDC, LCDIF, PXP, CSI */
	{ 0x068, 0x080, ~0 },		/* CCGR0 to CCGR6, the gates */
};

static const struct imx6sl_range gpc_ranges[] = {
	{ 0x008, 0x014, ~0 },		/* IMR1 to IMR4 */
};

#define BLOCK(c, r) { .compatible = c, .ranges = r, .num_ranges = ARRAY_SIZE(r) }
static struct imx6sl_block blocks[] = {
	BLOCK("fsl,imx6sl-iomuxc", iomuxc_ranges),
	BLOCK("fsl,imx6sl-anatop", anatop_ranges),
	BLOCK("fsl,imx6sl-ccm", ccm_ranges),
	BLOCK("fsl,imx6sl-gpc", gpc_ranges),
};

#define ANATOP	(&blocks[1])

/* the video PLL, a source of the pixel clocks */
#define PLL5_CTRL	0x0a0
#define PLL5_NUM	0x0b0
#define PLL5_DENOM	0x0c0
#define PLL_LOCK	BIT(31)
#define PLL_BYPASS	BIT(16)
#define PLL_POWERDOWN	BIT(12)
#define PLL_LOCK_US	10000

#define SAVED_MAX	640
static u32 saved[SAVED_MAX];
static u32 saved_pll5[3];

static int imx6sl_hib_save(void *data)
{
	unsigned int n = 0;

	for (int b = 0; b < ARRAY_SIZE(blocks); b++)
		for (int r = 0; r < blocks[b].num_ranges; r++) {
			const struct imx6sl_range *g = &blocks[b].ranges[r];

			for (u32 o = g->first; o <= g->last; o += 4)
				saved[n++] = readl_relaxed(blocks[b].base + o);
		}

	saved_pll5[0] = readl_relaxed(ANATOP->base + PLL5_NUM);
	saved_pll5[1] = readl_relaxed(ANATOP->base + PLL5_DENOM);
	saved_pll5[2] = readl_relaxed(ANATOP->base + PLL5_CTRL) & ~PLL_LOCK;

	return 0;
}

static void imx6sl_hib_restore_pll5(void)
{
	void __iomem *base = ANATOP->base;
	u32 now = readl_relaxed(base + PLL5_CTRL) & ~PLL_LOCK;
	u32 want = saved_pll5[2];

	if (now == want &&
	    readl_relaxed(base + PLL5_NUM) == saved_pll5[0] &&
	    readl_relaxed(base + PLL5_DENOM) == saved_pll5[1])
		return;

	writel_relaxed(saved_pll5[0], base + PLL5_NUM);
	writel_relaxed(saved_pll5[1], base + PLL5_DENOM);
	if (want & PLL_POWERDOWN) {
		writel_relaxed(want, base + PLL5_CTRL);
		return;
	}

	/* bypassed until it has locked */
	writel_relaxed(want | PLL_BYPASS, base + PLL5_CTRL);
	if (readl_relaxed_poll_timeout_atomic(base + PLL5_CTRL, now,
					      now & PLL_LOCK, 10, PLL_LOCK_US))
		pr_err("imx6sl: the video PLL did not lock after the resume\n");
	writel_relaxed(want, base + PLL5_CTRL);
}

static void imx6sl_hib_restore(void *data)
{
	unsigned int n = 0, written = 0;

	for (int b = 0; b < ARRAY_SIZE(blocks); b++) {
		for (int r = 0; r < blocks[b].num_ranges; r++) {
			const struct imx6sl_range *g = &blocks[b].ranges[r];

			for (u32 o = g->first; o <= g->last; o += 4, n++) {
				u32 now = readl_relaxed(blocks[b].base + o);

				if (!((now ^ saved[n]) & g->mask))
					continue;
				writel_relaxed((now & ~g->mask) | (saved[n] & g->mask),
					       blocks[b].base + o);
				written++;
			}
		}
		if (&blocks[b] == ANATOP)
			imx6sl_hib_restore_pll5();
	}
	/* the gates are open before a driver touches what is behind them */
	wmb();
	/* after a suspend to RAM: none */
	if (written)
		pr_info("imx6sl: %u registers put back after a power loss\n", written);
}

static const struct syscore_ops imx6sl_hib_syscore_ops = {
	.suspend = imx6sl_hib_save,
	.resume = imx6sl_hib_restore,
};

static struct syscore imx6sl_hib_syscore = {
	.ops = &imx6sl_hib_syscore_ops,
};

/*
 * Before the GPIO driver registers its own: resumes run in the order of the
 * registration, and the pads come before the levels.
 */
void __init imx6sl_hibernate_init(void)
{
	unsigned int n = 0;

	for (int b = 0; b < ARRAY_SIZE(blocks); b++) {
		struct device_node *np;

		np = of_find_compatible_node(NULL, NULL, blocks[b].compatible);
		blocks[b].base = of_iomap(np, 0);
		of_node_put(np);
		if (WARN_ON(!blocks[b].base))
			return;
		for (int r = 0; r < blocks[b].num_ranges; r++)
			n += (blocks[b].ranges[r].last - blocks[b].ranges[r].first) / 4 + 1;
	}
	if (WARN_ON(n > SAVED_MAX))
		return;

	register_syscore(&imx6sl_hib_syscore);
}
