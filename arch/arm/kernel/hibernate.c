// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hibernation support specific for ARM
 *
 * Derived from work on ARM hibernation support by:
 *
 * Ubuntu project, hibernation support for mach-dove
 * Copyright (C) 2010 Nokia Corporation (Hiroshi Doyu)
 * Copyright (C) 2010 Texas Instruments, Inc. (Teerth Reddy et al.)
 *  https://lkml.org/lkml/2010/6/18/4
 *  https://lists.linux-foundation.org/pipermail/linux-pm/2010-June/027422.html
 *  https://patchwork.kernel.org/patch/96442/
 *
 * Copyright (C) 2006 Rafael J. Wysocki <rjw@sisk.pl>
 */

#include <linux/memblock.h>
#include <linux/mm.h>
#include <linux/suspend.h>
#include <asm/system_misc.h>
#include <asm/idmap.h>
#include <asm/suspend.h>
#include <asm/page.h>
#include <asm/sections.h>
#include <asm/tlbflush.h>
#include <asm/uaccess.h>
#include "reboot.h"

int pfn_is_nosave(unsigned long pfn)
{
	unsigned long nosave_begin_pfn = virt_to_pfn(&__nosave_begin);
	unsigned long nosave_end_pfn = virt_to_pfn(&__nosave_end - 1);

	/*
	 * "no-map" memory (reserved-memory nodes, EFI runtime regions) has a
	 * struct page but is not in the linear map: copying it would fault.
	 */
	if (!memblock_is_map_memory(__pfn_to_phys(pfn)))
		return 1;

	return (pfn >= nosave_begin_pfn) && (pfn <= nosave_end_pfn);
}

void notrace save_processor_state(void)
{
	WARN_ON(num_online_cpus() != 1);
	local_fiq_disable();
}

void notrace restore_processor_state(void)
{
	local_fiq_enable();
}

/*
 * Snapshot kernel memory and reset the system.
 *
 * swsusp_save() is executed in the suspend finisher so that the CPU
 * context pointer and memory are part of the saved image, which is
 * required by the resume kernel image to restart execution from
 * swsusp_arch_suspend().
 *
 * soft_restart is not technically needed, but is used to get success
 * returned from cpu_suspend.
 *
 * When soft reboot completes, the hibernation snapshot is written out.
 */
static int notrace arch_save_image(unsigned long unused)
{
	int ret;

	ret = swsusp_save();
	if (ret == 0)
		_soft_restart(virt_to_idmap(cpu_resume), false);
	return ret;
}

/*
 * Save the current CPU state before suspend / poweroff.
 */
int notrace swsusp_arch_suspend(void)
{
	return cpu_suspend(0, arch_save_image);
}

#ifndef CONFIG_ARM_LPAE
/*
 * The page tables to copy the image back with. Those of this kernel are no use
 * for that: the image overwrites them, and what it has in their place are the
 * same tables only if both kernels laid out their memory alike. They do not if,
 * say, the boot loader used other memory this time and CMA, which is mapped
 * with pages, went somewhere else. Then the copy goes on through whatever the
 * image has there.
 *
 * So map all of lowmem with sections, which need no second level, in a table
 * the image does not hold.
 */
static pgd_t resume_pgd[PTRS_PER_PGD] __nosavedata __aligned(PTRS_PER_PGD * sizeof(pgd_t));

static pgd_t *resume_map_lowmem(void)
{
	idmap_copy_with_lowmem(resume_pgd);

	return resume_pgd;
}
#else
static pgd_t *resume_map_lowmem(void)
{
	return idmap_pgd;
}
#endif

/*
 * Restore page contents for physical pages that were in use during loading
 * hibernation image.
 */
static void notrace arch_restore_image(void *pgd)
{
	struct pbe *pbe;

	/*
	 * With CONFIG_CPU_TTBR0_PAN enabled, TTBCR.EPD0 is set to block
	 * TTBR0 page-table walks.  The identity mapping used here lives at
	 * low (user-space) virtual addresses and is only reachable via
	 * TTBR0, so re-enable those walks before switching page tables.
	 * On non-PAN kernels this is a no-op.
	 */
	if (IS_ENABLED(CONFIG_CPU_TTBR0_PAN))
		uaccess_save_and_enable();
	cpu_switch_mm((pgd_t *)pgd, &init_mm);
	/* nothing may be left of the tables that are overwritten next */
	local_flush_tlb_all();
	for (pbe = restore_pblist; pbe; pbe = pbe->next)
		copy_page(pbe->orig_address, pbe->address);

	_soft_restart(virt_to_idmap(cpu_resume), false);
}

static u64 resume_stack[PAGE_SIZE/2/sizeof(u64)] __nosavedata;

/*
 * Resume from the hibernation image.
 * Due to the kernel heap / data restore, stack contents change underneath
 * and that would make function calls impossible; switch to a temporary
 * stack within the nosave region to avoid that problem.
 */
int swsusp_arch_resume(void)
{
	call_with_stack(arch_restore_image, resume_map_lowmem(),
		resume_stack + ARRAY_SIZE(resume_stack));
	return 0;
}
