/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The windows of a process (mmu.c), for swap.c too.
 */
#ifndef _LISA_WINDOWS_H
#define _LISA_WINDOWS_H

#include <linux/mutex.h>

#define WIN_FIRST	0x10		/* logical 0x200000: past the RAM */
#define WIN_SEGS	(0x7e - WIN_FIRST)	/* to the I/O space */

struct lisa_windows {
	u32 seg[WIN_SEGS];		/* SLR << 16 | SOR; 0: free */
	int hi;				/* the segments in use are below */
	bool swapped;			/* its memory (some of it) on the ProFile:
					 * its windows out of the MMU (swap.c) */
	unsigned long last_run;		/* jiffies, when it was last switched to */
	struct mutex swap_lock;		/* swapping it out or in */
};

/* a window set again where it was (after swap-in), and the MMU told */
void lisa_window_set(struct mm_struct *mm, unsigned long addr, unsigned long phys,
		     unsigned long split, unsigned long phys2, unsigned long len, bool write);
void lisa_windows_hide(struct mm_struct *mm);	/* swapped out: none in the MMU */
void lisa_windows_show(struct mm_struct *mm);	/* back */

/* swap.c */
bool lisa_swap_in_here(void);	/* current's memory back, if it can wait for it */

#endif
