/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The Lisa's MMU and the memory of user programs (arch/m68k/68000/lisa/mmu.c):
 * each private mapping of a process (its data and stack, its heap, ...) is
 * shown to it through a window, segments of logical addresses from
 * 0x200000 up that the MMU maps onto where the mapping is in RAM. Only the
 * current process's windows are there, in the kernel's context too.
 */
#ifndef _ASM_M68K_LISA_MMU_H
#define _ASM_M68K_LISA_MMU_H

#include <linux/mm_types.h>

struct mm_struct;

/*
 * A private mapping's memory may be two runs of RAM (no run long enough
 * for it): the first at vm_start, lisa_split bytes, the rest at
 * lisa_phys2, its window making them one -- the first run at the top of a
 * segment (a stack segment, which reaches a segment's last pages), the
 * rest from the start of the next. Where offset off of a region is in RAM:
 */
static inline unsigned long lisa_region_phys(struct vm_region *r, unsigned long off)
{
	if (r->lisa_split && off >= r->lisa_split)
		return r->lisa_phys2 + off - r->lisa_split;
	return r->vm_start + off;
}

/* the MMU's windows are in use (else a mapping must be one run) */
bool lisa_windows_on(void);
/*
 * n pages for region r: one run, or (split) two, the first k pages (k 0:
 * as long as can be, at most a segment's; r's lisa_split and lisa_phys2
 * set) -- no compaction or swapping; NULL if neither's there
 */
void *lisa_take_runs(unsigned long n, unsigned long k, bool split, struct vm_region *r);
/* a mapping of phys (and, split, phys2 after split bytes) in a window */
unsigned long lisa_window_map2(struct mm_struct *mm, unsigned long phys,
			       unsigned long split, unsigned long phys2,
			       unsigned long len, bool write);

/* the address the mapping is to have: a window's, or phys if the MMU isn't
 * in use; 0 if no window is free */
unsigned long lisa_window_map(struct mm_struct *mm, unsigned long phys,
			      unsigned long len, bool write);
void lisa_window_unmap(struct mm_struct *mm, unsigned long addr, unsigned long len);
/* the same for a direct mapping (a device's memory); phys for the romfs */
unsigned long lisa_window_direct(struct mm_struct *mm, unsigned long phys,
				 unsigned long len, bool write);
/* the window at addr, to len: 0, or -ENOMEM if it can't grow there */
int lisa_window_resize(struct mm_struct *mm, unsigned long addr,
		       unsigned long old_len, unsigned long len);
void lisa_switch_mm(struct mm_struct *next);

/*
 * Swap (arch/m68k/68000/lisa/swap.c): whole processes to the ProFile.
 * lisa_swap_out_one: a sleeping one out, with nommu_region_sem held for
 * writing (do_mmap_private, when there's no memory); false if none could
 * go. lisa_swap_drop: a swapped region's slots freed. lisa_swap_read: from
 * a swapped region, at off (from 0) of it. lisa_swap_in_return: before a
 * process returns to user mode.
 */
struct vm_region;
bool lisa_swap_out_one(struct mm_struct *except);
/* n pages in a row for a process's memory: free, or made by moving others'
 * (compaction), or by swapping; nommu_region_sem held for writing */
void *lisa_get_run(unsigned long n, struct mm_struct *except);
void *lisa_alloc_run(unsigned long nr);	/* for the RAM disk (mm/nommu.c) */
void lisa_swap_drop(struct vm_region *r);
bool lisa_mmu_kernel_ro(unsigned long a);	/* (mmu.c: the kernel's read-only segments) */
void lisa_swap_forget(struct vm_region *r, bool locked);	/* (its kept slots) */
int lisa_swap_read(struct vm_region *r, unsigned long off, void *buf, int len);
void lisa_swap_in_return(void);
void nommu_region_release(struct vm_region *r);
void nommu_region_place(struct vm_region *r, unsigned long base);
void nommu_region_move(struct vm_region *r, unsigned long base);
void lisa_destroy_context(struct mm_struct *mm);

#endif
