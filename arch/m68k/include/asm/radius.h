/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Radius Accelerator 16 (Macintosh SE) hardware definitions and driver API.
 *
 * Register map reverse-engineered from Radius SE Accelerator v1.8 ROM:
 *   0xC80000 - 64 KB Radius Accelerator ROM (magic 0x55AAAA55, id "RA\x04\x00")
 *   0x800000 - Write (st): enable 32 KB external SRAM cache
 *              Read  (move.b): disable 32 KB external SRAM cache
 *   0x880000 - Read  (move.b): switch to motherboard 68000 and reset
 */
#ifndef _ASM_M68K_RADIUS_H
#define _ASM_M68K_RADIUS_H

#define RADIUS_ROM_BASE		0x00C80000UL
#define RADIUS_ROM_MAGIC	0x55AAAA55UL
#define RADIUS_ROM_ID_MASK	0xFFFF0000UL
#define RADIUS_ROM_ID_RA	0x52410000UL	/* "RA" */

#define RADIUS_CACHE_REG	0x00800000UL
#define RADIUS_FALLBACK_REG	0x00880000UL

#define M68020_CACR_E		0x00000001UL	/* Enable instruction cache */
#define M68020_CACR_F		0x00000002UL	/* Freeze instruction cache */
#define M68020_CACR_C		0x00000008UL	/* Clear instruction cache */

#ifndef __ASSEMBLY__
#include <linux/types.h>

extern bool radius_present;
extern bool radius_has_fpu;

void radius_init(void);
void radius_icache_flush(void);
unsigned long radius_cache_suspend(void);
void radius_cache_resume(unsigned long state);
void radius_prepare_reset(void);
struct thread_struct;
asmlinkage void radius_fpu_reset(void);
asmlinkage void radius_fpu_save(struct thread_struct *t);
#endif

#endif /* _ASM_M68K_RADIUS_H */
