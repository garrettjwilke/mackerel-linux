/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The sound's samples (sound.c), into the sound buffer's high bytes (each
 * word's: the low byte, the 400K drive's motor speed, isn't touched), in
 * one of two ways: a square wave's long runs of the same byte (its low
 * notes) with a jump into a row of movep.l stores, 6 cycles a sample and
 * some 150 a run; or, for its high notes (runs of a few samples), sample by sample
 * without a branch, 25 cycles each.
 *
 *   void snd_runs(volatile u8 *p, unsigned int n, u32 y, u32 hp,
 *                 unsigned int v, unsigned int tog)
 *     n samples (up to 370) from p: v, till sample y >> 16 (y: 16.16),
 *     then v ^ tog till (y + hp) >> 16, and so on
 *
 *   void snd_samples(volatile u8 *p, unsigned int n, unsigned int ph,
 *                    unsigned int st, unsigned int hi)
 *     n samples from p: each hi, or ~hi where the phase (16 bits, a wave)
 *     has its top bit, the phase ph then ph + st and so on
 */
	.text
	.even
	.globl	snd_runs
/*
 * (A run: its odd few samples a byte at a time, then four at a time with
 * movep.l -- which writes a long's bytes to every other byte, as the
 * buffer has its samples: 6 cycles a sample, not 12 -- by a jump into a
 * row of them.)
 */
snd_runs:
	movem.l	%d2-%d7/%a2,-(%sp)	/* (7: 28 bytes) */
	move.l	32(%sp),%a0		/* p */
	move.l	36(%sp),%d7		/* n */
	move.l	40(%sp),%d1		/* y */
	move.l	44(%sp),%d0		/* hp */
	move.l	48(%sp),%d4		/* v */
	move.l	52(%sp),%d5		/* tog */
	move.b	%d4,%d2			/* v and tog: each in all four bytes */
	lsl.w	#8,%d4
	move.b	%d2,%d4
	move.w	%d4,%d2
	swap	%d4
	move.w	%d2,%d4
	move.b	%d5,%d2
	lsl.w	#8,%d5
	move.b	%d2,%d5
	move.w	%d5,%d2
	swap	%d5
	move.w	%d2,%d5
	lea	9f(%pc),%a2
	moveq	#0,%d6			/* (the samples done) */
	tst.w	%d7
	jeq	8f
1:	move.l	%d1,%d3			/* the run's end: y's whole part, at most n */
	swap	%d3
	cmp.w	%d7,%d3
	jls	2f
	move.w	%d7,%d3
2:	sub.w	%d6,%d3			/* its length */
	add.w	%d3,%d6
	move.w	%d3,%d2			/* its odd few, one by one */
	and.w	#3,%d2
	jra	4f
3:	move.b	%d4,(%a0)
	addq.l	#2,%a0
4:	dbra	%d2,3b
	lsr.w	#2,%d3			/* then fours: p past them, the stores back */
	move.w	%d3,%d2
	lsl.w	#3,%d2
	add.w	%d2,%a0
	add.w	%d3,%d3
	add.w	%d3,%d3
	neg.w	%d3
	jmp	0(%a2,%d3.w)		/* (4 bytes a movep) */
	.set	.Lk, 93
	.rept	93
	movep.l	%d4,-8*.Lk(%a0)
	.set	.Lk, .Lk-1
	.endr
9:	eor.l	%d5,%d4			/* the other half wave */
	add.l	%d0,%d1
	cmp.w	%d7,%d6
	jcs	1b
8:	movem.l	(%sp)+,%d2-%d7/%a2
	rts

	.even
	.globl	snd_samples
snd_samples:
	movem.l	%d2-%d6,-(%sp)		/* (5: 20 bytes) */
	move.l	24(%sp),%a0		/* p */
	move.l	28(%sp),%d1		/* n */
	move.l	32(%sp),%d0		/* ph */
	move.l	36(%sp),%d2		/* st */
	move.l	40(%sp),%d6		/* hi */
	sub.w	%d2,%d0			/* (each sample: its phase, then its byte) */
	move.w	%d1,%d4			/* the odd ones */
	and.w	#7,%d4
	jra	2f
1:	add.w	%d2,%d0
	smi	%d3
	eor.b	%d6,%d3
	move.b	%d3,(%a0)
	addq.l	#2,%a0
2:	dbra	%d4,1b
	lsr.w	#3,%d1			/* then eight at a time */
	jra	4f
3:	.irp	o,0,2,4,6,8,10,12,14
	add.w	%d2,%d0
	smi	%d3
	eor.b	%d6,%d3
	move.b	%d3,\o(%a0)
	.endr
	lea	16(%a0),%a0
4:	dbra	%d1,3b
	movem.l	(%sp)+,%d2-%d6
	rts
