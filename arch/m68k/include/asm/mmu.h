/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __MMU_H
#define __MMU_H

#ifdef CONFIG_MMU
/* Default "unsigned long" context */
typedef unsigned long mm_context_t;
#elif defined(CONFIG_LISA)
/* asm-generic/mmu.h's, and the windows the Lisa's MMU shows a process
 * (arch/m68k/68000/lisa/mmu.c) */
#ifndef __ASSEMBLER__
struct lisa_windows;
typedef struct {
	unsigned long		end_brk;
	struct lisa_windows	*lisa;
} mm_context_t;
#endif
#else
#include <asm-generic/mmu.h>
#endif

#endif
