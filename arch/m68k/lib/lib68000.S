/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The 68000's 64-bit helpers, memcpy and memset, by hand (Nugget Linux).
 *
 * The 68000 has 32-bit registers but only 16x16 multiplies and no 64-bit
 * shifts, so GCC calls these for u64 arithmetic -- the scheduler's sums at
 * every switch, the clock at every read (nanoseconds = cycles * mult >>
 * shift). In C they were short, but each call saved registers on the stack
 * and __muldi3 called __mulsi3 twice more. Here: registers only, no calls.
 *
 * memset: the byte made a long, 32 bytes a turn with move.l.
 *
 * memcpy: 32 bytes a turn with move.l (An)+,(An)+ (5 cycles a byte, the C
 * version's d16(An) moves ~8), and, when the two addresses differ in
 * parity (no word moves possible: the 68000 faults on odd ones), 4 bytes
 * a turn with move.b (An)+,(An)+ rather than an indexed byte loop.
 *
 * Shift counts from a data register go modulo 64 on the 68000: a shift
 * by 32 leaves 0 (lsl, lsr) or the sign (asr), which the code relies on.
 *
 * Only for the 68000 (arch/m68k/lib/Makefile): ColdFire has none of
 * cmp.w, dbra or movem's -(sp).
 *
 * ASMTEST: built into lisa/test/asmtest (each name with "test" in front),
 * to check against libgcc's on the machine itself.
 */
#ifdef ASMTEST
#define FN(x) test##x
#define EXPORT_SYMBOL(x)
#else
#include <linux/linkage.h>
#include <linux/export.h>
#define FN(x) x
#endif

	.text

/*
 * long long __muldi3(long long u, long long v): the low 64 bits of u * v.
 * u: hi 4(sp), lo 8(sp); v: hi 12(sp), lo 16(sp). Result in d0:d1.
 * ul * vl in full (four mulu.w), then the low 32 bits of ul * vh and of
 * uh * vl added to the top (three each, skipped when a top half is 0,
 * the usual case).
 */
	.globl	FN(__muldi3)
FN(__muldi3):
#ifdef __mc68020__
	/* 68020: hardware 32x32->64 mulu.l (args after push: 8=uh, 12=ul, 16=vh, 20=vl) */
	move.l	%d2,-(%sp)
	move.l	12(%sp),%d1		/* ul */
	mulu.l	20(%sp),%d0:%d1		/* d0:d1 = (u64)ul * (u64)vl */
	move.l	16(%sp),%d2		/* vh */
	jeq	1f
	mulu.l	12(%sp),%d2		/* d2 = vh * ul (low 32) */
	add.l	%d2,%d0
1:	move.l	8(%sp),%d2		/* uh */
	jeq	2f
	mulu.l	20(%sp),%d2		/* d2 = uh * vl (low 32) */
	add.l	%d2,%d0
2:	move.l	(%sp)+,%d2
	rts
#else
	movem.l	%d2-%d5,-(%sp)		/* (the arguments now from 20(sp)) */
	move.l	24(%sp),%d2		/* ul */
	move.l	32(%sp),%d3		/* vl */
	move.l	%d2,%d1
	mulu.w	%d3,%d1			/* ul.l * vl.l */
	move.l	%d2,%d4
	swap	%d4			/* (d4.w: ul.h) */
	move.l	%d4,%d0
	swap	%d3			/* (d3.w: vl.h) */
	mulu.w	%d3,%d0			/* ul.h * vl.h */
	move.l	%d2,%d5
	mulu.w	%d3,%d5			/* ul.l * vl.h */
	swap	%d3			/* (d3: vl again) */
	mulu.w	%d3,%d4			/* ul.h * vl.l */
	add.l	%d4,%d5			/* the middle sum */
	jcc	1f
	add.l	#0x10000,%d0		/* (its carry) */
1:	swap	%d5
	moveq	#0,%d4
	move.w	%d5,%d4			/* middle >> 16 */
	clr.w	%d5			/* middle << 16 */
	add.l	%d5,%d1
	addx.l	%d4,%d0
	move.l	28(%sp),%d4		/* vh: d0 += ul * vh (low 32) */
	jeq	2f
	move.l	%d2,%d5
	mulu.w	%d4,%d5			/* ul.l * vh.l */
	add.l	%d5,%d0
	move.l	%d2,%d5
	swap	%d5
	mulu.w	%d4,%d5			/* ul.h * vh.l */
	swap	%d4
	mulu.w	%d2,%d4			/* vh.h * ul.l */
	add.l	%d5,%d4
	swap	%d4
	clr.w	%d4
	add.l	%d4,%d0
2:	move.l	20(%sp),%d4		/* uh: d0 += uh * vl (low 32) */
	jeq	3f
	move.l	%d4,%d5
	mulu.w	%d3,%d5			/* uh.l * vl.l */
	add.l	%d5,%d0
	move.l	%d4,%d5
	swap	%d5
	mulu.w	%d3,%d5			/* uh.h * vl.l */
	swap	%d3
	mulu.w	%d3,%d4			/* uh.l * vl.h */
	add.l	%d5,%d4
	swap	%d4
	clr.w	%d4
	add.l	%d4,%d0
3:	movem.l	(%sp)+,%d2-%d5
	rts
#endif
	EXPORT_SYMBOL(__muldi3)

/*
 * The shifts: (u64 a, int n), a: hi 4(sp), lo 8(sp); n (0..63) 12(sp).
 * Result in d0:d1. d2 and d3 kept in a0 and a1 (no stack).
 * n < 32: the bits crossing the halves shifted the other way by 32 - n
 * (by 32 when n is 0: none cross).
 */
	.globl	FN(__lshrdi3)
FN(__lshrdi3):
	move.l	%d2,%a0
	move.l	%d3,%a1
	movem.l	4(%sp),%d0-%d1
	move.l	12(%sp),%d2
	cmp.w	#32,%d2
	jcc	1f
	lsr.l	%d2,%d1
	move.l	%d0,%d3
	lsr.l	%d2,%d0
	neg.w	%d2
	add.w	#32,%d2
	lsl.l	%d2,%d3			/* (hi's low n bits, to the top) */
	or.l	%d3,%d1
	move.l	%a0,%d2
	move.l	%a1,%d3
	rts
1:	sub.w	#32,%d2			/* n >= 32: lo = hi >> (n - 32) */
	move.l	%d0,%d1
	lsr.l	%d2,%d1
	moveq	#0,%d0
	move.l	%a0,%d2
	move.l	%a1,%d3
	rts
	EXPORT_SYMBOL(__lshrdi3)

	.globl	FN(__ashrdi3)
FN(__ashrdi3):
	move.l	%d2,%a0
	move.l	%d3,%a1
	movem.l	4(%sp),%d0-%d1
	move.l	12(%sp),%d2
	cmp.w	#32,%d2
	jcc	1f
	lsr.l	%d2,%d1
	move.l	%d0,%d3
	asr.l	%d2,%d0
	neg.w	%d2
	add.w	#32,%d2
	lsl.l	%d2,%d3
	or.l	%d3,%d1
	move.l	%a0,%d2
	move.l	%a1,%d3
	rts
1:	sub.w	#32,%d2			/* n >= 32: lo = hi >> (n - 32), hi its sign */
	move.l	%d0,%d1
	asr.l	%d2,%d1
	add.l	%d0,%d0
	subx.l	%d0,%d0
	move.l	%a0,%d2
	move.l	%a1,%d3
	rts
	EXPORT_SYMBOL(__ashrdi3)

	.globl	FN(__ashldi3)
FN(__ashldi3):
	move.l	%d2,%a0
	move.l	%d3,%a1
	movem.l	4(%sp),%d0-%d1
	move.l	12(%sp),%d2
	cmp.w	#32,%d2
	jcc	1f
	lsl.l	%d2,%d0
	move.l	%d1,%d3
	lsl.l	%d2,%d1
	neg.w	%d2
	add.w	#32,%d2
	lsr.l	%d2,%d3			/* (lo's top n bits, to the bottom) */
	or.l	%d3,%d0
	move.l	%a0,%d2
	move.l	%a1,%d3
	rts
1:	sub.w	#32,%d2			/* n >= 32: hi = lo << (n - 32) */
	move.l	%d1,%d0
	lsl.l	%d2,%d0
	moveq	#0,%d1
	move.l	%a0,%d2
	move.l	%a1,%d3
	rts
	EXPORT_SYMBOL(__ashldi3)

/*
 * void *memcpy(void *to, const void *from, size_t n): to 4(sp), from
 * 8(sp), n 12(sp). Returned in d0 (and a0, as GCC's C version did).
 */
	.globl	FN(memcpy)
FN(memcpy):
	move.l	4(%sp),%a0
	move.l	8(%sp),%a1
	move.l	12(%sp),%d1
	cmp.l	#8,%d1
	jcs	8f			/* (short: bytes) */
#ifdef __mc68020__
	/* 68020 allows misaligned accesses: align dest to 4-byte boundary */
	move.l	%a0,%d0
	btst	#0,%d0
	jeq	0f
	move.b	(%a1)+,(%a0)+
	subq.l	#1,%d1
0:	move.l	%a0,%d0
	btst	#1,%d0
	jeq	1f
	move.w	(%a1)+,(%a0)+
	subq.l	#2,%d1
#else
	move.l	%a1,%d0
	add.l	%a0,%d0
	btst	#0,%d0
	jne	8f			/* (parities differ: bytes) */
	move.l	%a1,%d0
	btst	#0,%d0
	jeq	1f
	move.b	(%a1)+,(%a0)+		/* (both odd: one byte, then even) */
	subq.l	#1,%d1
#endif
1:	move.l	%d1,%d0
	lsr.l	#5,%d0			/* 32 bytes a turn */
	jeq	3f
2:	move.l	(%a1)+,(%a0)+
	move.l	(%a1)+,(%a0)+
	move.l	(%a1)+,(%a0)+
	move.l	(%a1)+,(%a0)+
	move.l	(%a1)+,(%a0)+
	move.l	(%a1)+,(%a0)+
	move.l	(%a1)+,(%a0)+
	move.l	(%a1)+,(%a0)+
	subq.l	#1,%d0
	jne	2b
3:	move.w	%d1,%d0			/* then up to 7 longs */
	lsr.w	#2,%d0
	and.w	#7,%d0
	jra	5f
4:	move.l	(%a1)+,(%a0)+
5:	dbra	%d0,4b
	btst	#1,%d1
	jeq	6f
	move.w	(%a1)+,(%a0)+
6:	btst	#0,%d1
	jeq	7f
	move.b	(%a1),(%a0)
7:	move.l	4(%sp),%d0
	move.l	%d0,%a0
	rts
8:	move.l	%d1,%d0			/* bytes: 4 a turn */
	lsr.l	#2,%d0
	jeq	10f
9:	move.b	(%a1)+,(%a0)+
	move.b	(%a1)+,(%a0)+
	move.b	(%a1)+,(%a0)+
	move.b	(%a1)+,(%a0)+
	subq.l	#1,%d0
	jne	9b
10:	and.w	#3,%d1
	jra	12f
11:	move.b	(%a1)+,(%a0)+
12:	dbra	%d1,11b
	jra	7b
	EXPORT_SYMBOL(memcpy)

/* void *memset(void *s, int c, size_t n): n kept in a1, d1 the tests and
 * the turns */
	.globl	FN(memset)
FN(memset):
	move.l	4(%sp),%a0
	move.b	11(%sp),%d0		/* c, in all four bytes */
	lsl.w	#8,%d0
	move.b	11(%sp),%d0
	move.w	%d0,%a1
	swap	%d0
	move.w	%a1,%d0
	move.l	12(%sp),%a1
	move.l	%a1,%d1
	cmp.l	#8,%d1
	jcs	8f			/* (short: bytes) */
	move.l	%a0,%d1
	btst	#0,%d1
	jeq	0f
	move.b	%d0,(%a0)+		/* (odd: one byte, then even) */
	subq.l	#1,%a1
0:
#ifdef __mc68020__
	move.l	%a0,%d1
	btst	#1,%d1
	jeq	1f
	move.w	%d0,(%a0)+		/* (68020: align dest to 4-byte boundary) */
	subq.l	#2,%a1
#endif
1:	move.l	%a1,%d1
	lsr.l	#5,%d1			/* 32 bytes a turn */
	jeq	3f
2:	move.l	%d0,(%a0)+
	move.l	%d0,(%a0)+
	move.l	%d0,(%a0)+
	move.l	%d0,(%a0)+
	move.l	%d0,(%a0)+
	move.l	%d0,(%a0)+
	move.l	%d0,(%a0)+
	move.l	%d0,(%a0)+
	subq.l	#1,%d1
	jne	2b
3:	move.l	%a1,%d1			/* then up to 7 longs */
	lsr.w	#2,%d1
	and.w	#7,%d1
	jra	5f
4:	move.l	%d0,(%a0)+
5:	dbra	%d1,4b
	move.l	%a1,%d1
	btst	#1,%d1
	jeq	6f
	move.w	%d0,(%a0)+
6:	btst	#0,%d1
	jeq	7f
	move.b	%d0,(%a0)
7:	move.l	4(%sp),%d0
	move.l	%d0,%a0
	rts
8:	jra	10f			/* bytes (n < 8) */
9:	move.b	%d0,(%a0)+
10:	dbra	%d1,9b
	jra	7b
	EXPORT_SYMBOL(memset)
