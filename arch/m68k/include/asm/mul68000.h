/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _M68K_MUL68000_H
#define _M68K_MUL68000_H
/*
 * 32x32->64 on the 68000, from four mulu.w (16x16->32), always inline
 * (Nugget Linux). The C version was out of line under -Os: a call, four
 * registers saved and restored, for each of the scheduler's sums. Needs
 * u32, u64 and __always_inline (lisa/test/asmtest.c includes it alone).
 */
static __always_inline u64 mul_u32_u32(u32 a, u32 b)
{
	u32 hi, lo, t;

	asm("move.l	%3,%1\n\t"	/* lo = al * bl */
	    "mulu.w	%4,%1\n\t"
	    "move.l	%3,%2\n\t"
	    "swap	%2\n\t"		/* (t.w: ah) */
	    "swap	%4\n\t"		/* (b.w: bh) */
	    "move.l	%2,%0\n\t"	/* hi = ah * bh */
	    "mulu.w	%4,%0\n\t"
	    "mulu.w	%4,%3\n\t"	/* a = al * bh */
	    "swap	%4\n\t"		/* (b.w: bl) */
	    "mulu.w	%4,%2\n\t"	/* t = ah * bl */
	    "add.l	%2,%3\n\t"	/* the middle sum, */
	    "jcc	1f\n\t"
	    "add.l	#0x10000,%0\n"	/* (its carry) */
	    "1:\tswap	%3\n\t"
	    "moveq	#0,%2\n\t"
	    "move.w	%3,%2\n\t"	/* >> 16 to hi */
	    "clr.w	%3\n\t"		/* << 16 to lo */
	    "add.l	%3,%1\n\t"
	    "addx.l	%2,%0"
	    : "=&d" (hi), "=&d" (lo), "=&d" (t), "+d" (a), "+d" (b)
	    : : "cc");
	return ((u64)hi << 32) | lo;
}
#define mul_u32_u32 mul_u32_u32

#endif
