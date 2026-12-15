/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Mac Plus floppy: the loops that must keep pace with the disk.
 * The IWM delivers or takes one byte every ~16 us (~125 CPU clocks).
 * Both run with every interrupt masked; the C side decodes and encodes
 * the GCR outside them. Modeled on NetBSD's mac68k iwm.s (Hauke Fath).
 *
 * IWM lines: base + n * 0x200; even n = line off, odd n = line on.
 */
#include <linux/linkage.h>

#define IWM		0xDFE1FF
#define PH0H		(IWM + 1 * 0x200)
#define PH1L		(IWM + 2 * 0x200)
#define PH1H		(IWM + 3 * 0x200)
#define Q6L		(IWM + 12 * 0x200)
#define Q6H		(IWM + 13 * 0x200)
#define Q7L		(IWM + 14 * 0x200)
#define Q7H		(IWM + 15 * 0x200)

/* Polls of the data register (~28 clocks each) before giving up on a byte */
#define IDLE_POLLS	600
/* Bytes looked at while hunting for an address mark: ~1.5 sectors */
#define HUNT_BYTES	1200

/* Next byte from the disk into %d0; bail out to 9f if none comes. */
.macro	GETB
	movew	%d4,%d2
1:	moveb	%a0@,%d0
	bmis	2f
	dbra	%d2,1b
	bra	9f		/* (word: 9 may be far) */
2:
.endm

/*
 * int macplus_iwm_read_track(u8 *slots, u8 *slotof, int count, int headers,
 *			      int *bytes)
 * Capture sectors as they pass, without stopping between them: the next
 * sector's header is only a few bytes behind the last one's data, too
 * close to go back to C. For each header whose sector byte has
 * slotof[byte] set (its slot + 1), store the sector in slots + slot *
 * SLOT_LEN -- the header's track, sector, side, format, checksum and DE
 * AA (7 bytes), then from the data mark (D5 AA AD, within 64 bytes) the
 * data field's 706: the sector byte, 699 data, 4 checksum, DE AA -- and
 * clear slotof[byte]. Stop when 'count' are stored or 'headers' headers
 * have passed. The caller checks and decodes them. *bytes += the disk
 * bytes it took (for the time it ran with interrupts off).
 * Returns 0, 1 (no data from the drive) or 2 (no header mark).
 */
#define SLOT_LEN	714

ENTRY(macplus_iwm_read_track)
	moveml	%d2-%d7/%a2-%a4,%sp@-
	movel	%sp@(40),%a3		/* slots */
	movel	%sp@(44),%a2		/* slotof */
	movel	%sp@(48),%d7		/* sectors still to store */
	subql	#8,%sp			/* scratch for a header */
	movel	%sp,%a4
	lea	Q6L,%a0
	tstb	Q7L
	movew	#IDLE_POLLS,%d4
	moveq	#0,%d6			/* bytes taken */
.Lthunt0:
	movew	#HUNT_BYTES,%d3
.Lthunt:
	GETB
	addql	#1,%d6
	subqw	#1,%d3
	bcs	.Ltnomark
.Lthunt1:
	cmpib	#0xd5,%d0
	bnes	.Lthunt
	GETB
	cmpib	#0xaa,%d0
	bnes	.Lthunt1
	GETB
	cmpib	#0x96,%d0
	bnes	.Lthunt1
	subql	#1,%sp@(60)		/* a header: any left of the budget? */
	bmi	.Ltdone
	/*
	 * The header's bytes go to the scratch at %a4 as they come: between
	 * two of them there's only a byte's time (125 clocks, less on a real
	 * Plus, where the video takes RAM cycles), and working out the slot
	 * here (a mulu) lost the next byte -- most headers came out bad. That
	 * is done after, in the gap's sync bytes, where a byte lost is none
	 * missed.
	 */
	GETB				/* track */
	moveb	%d0,%a4@
	GETB				/* sector */
	moveq	#0,%d5
	moveb	%d0,%d5			/* (to clear its slotof later) */
	tstb	%a2@(0,%d5:w)		/* wanted? */
	beq	.Lthunt0
	moveb	%d0,%a4@(1)
	GETB				/* side */
	moveb	%d0,%a4@(2)
	GETB				/* format */
	moveb	%d0,%a4@(3)
	GETB				/* checksum */
	moveb	%d0,%a4@(4)
	GETB				/* DE */
	moveb	%d0,%a4@(5)
	GETB				/* AA */
	moveb	%d0,%a4@(6)
	moveq	#0,%d1			/* now its slot: slotof[sector] - 1 */
	moveb	%a2@(0,%d5:w),%d1
	subqw	#1,%d1
	mulu	#SLOT_LEN,%d1
	lea	%a3@(0,%d1:l),%a1
	movel	%a4@,%a1@+		/* (both even: slots, SLOT_LEN, the stack) */
	movew	%a4@(4),%a1@+
	moveb	%a4@(6),%a1@+
	moveq	#63,%d1			/* the data mark, close behind */
.Ltdm:
	GETB
	cmpib	#0xd5,%d0
	dbeq	%d1,.Ltdm
	bne	.Ltnodm
	GETB
	cmpib	#0xaa,%d0
	bne	.Ltnodm
	GETB
	cmpib	#0xad,%d0
	bne	.Ltnodm
	movew	#705,%d1		/* the data field: 706 bytes */
	moveq	#0,%d3			/* the polls left over, summed (below) */
.Ltcopy:
	GETB
	addw	%d2,%d3
	moveb	%d0,%a1@+
	dbra	%d1,.Ltcopy
	/* The polls that found no byte yet: the CPU's time to spare (floppy.c,
	 * MACFD_RSTATS). Each byte left IDLE_POLLS - waited in %d2: the sum,
	 * mod 64K, is 706 * IDLE_POLLS - waited. */
	moveq	#0,%d2
	movew	#(706 * IDLE_POLLS) & 0xffff,%d2
	subw	%d3,%d2
	addl	%d2,macplus_iwm_waited
	addil	#720,%d6		/* header, gap, field: about */
	clrb	%a2@(0,%d5:w)		/* stored */
	subql	#1,%d7
	bne	.Lthunt0
.Ltdone:
	moveq	#0,%d0
	bras	.Ltout
.Ltnodm:
	addil	#80,%d6
	bra	.Lthunt0
.Ltnomark:
	moveq	#2,%d0
	bras	.Ltout
9:	moveq	#1,%d0
.Ltout:
	movel	%sp@(64),%a1
	addl	%d6,%a1@
	addql	#8,%sp
	moveml	%sp@+,%d2-%d7/%a2-%a4
	rts

/*
 * int macplus_gcr_decode(const u8 *p, u8 *out, u8 *tags, u8 *sums,
 *			  const u8 *dec)
 * Decode a sector's data field: p is the first GCR byte after the sector
 * byte. 175 groups of 4 GCR bytes (the last of 3) give 524 bytes: the 12
 * tags (to tags) and the 512 (to out). The three running sums (ca, cb, cc)
 * go to sums[0..2], for the caller to check against the recorded ones.
 * dec[] is the GCR decoding table (bit 7 set: not GCR).
 * Returns 0, or 1 if a byte isn't GCR.
 *
 * (In C, gcc made each group ~85 instructions: 18 ms a sector. Here the
 * carries go through X, addx: ~25.)
 */
.macro	DNIB reg
	moveq	#0,\reg
	moveb	%a0@+,\reg
	moveb	%a2@(0,\reg:w),\reg
	bmi	.Ldbad
.endm

.macro	GROUP last=0
	DNIB	%d0
	DNIB	%d1
	DNIB	%d2
	.if \last == 0
	DNIB	%d3
	.endif
	moveb	%d0,%d4			/* va0 = (e0 << 2 & c0) | e1 */
	lslb	#2,%d4
	andib	#0xc0,%d4
	orb	%d4,%d1
	moveb	%d0,%d4			/* vb0 = (e0 << 4 & c0) | e2 */
	lslb	#4,%d4
	andib	#0xc0,%d4
	orb	%d4,%d2
	.if \last == 0
	lslb	#6,%d0			/* vc0 = (e0 << 6) | e3 */
	orb	%d0,%d3
	.endif
	rolb	#1,%d7			/* cc rotates */
	eorb	%d7,%d1			/* va */
	moveb	%d7,%d4
	lsrb	#1,%d4			/* X = cc's bit 0 */
	addxb	%d1,%d5			/* ca += va + X; X = its carry */
	eorb	%d5,%d2			/* vb */
	addxb	%d2,%d6			/* cb += vb + X */
	moveb	%d1,%a1@+
	moveb	%d2,%a1@+
	.if \last == 0
	eorb	%d6,%d3			/* vc */
	addxb	%d3,%d7			/* cc += vc + X */
	moveb	%d3,%a1@+
	.endif
.endm

ENTRY(macplus_gcr_decode)
	moveml	%d2-%d7/%a2-%a3,%sp@-
	movel	%sp,%a3			/* for a way out from anywhere */
	movel	%sp@(36),%a0		/* p */
	movel	%sp@(44),%a1		/* tags */
	movel	%sp@(52),%a2		/* dec */
	moveq	#0,%d5			/* ca */
	moveq	#0,%d6			/* cb */
	moveq	#0,%d7			/* cc */
	GROUP
	GROUP
	GROUP
	GROUP
	movel	%sp@(40),%a1		/* out */
	movel	#170,%sp@-
.Ldloop:
	GROUP
	subql	#1,%sp@
	bne	.Ldloop
	addql	#4,%sp
	GROUP	1
	movel	%sp@(48),%a1		/* sums */
	moveb	%d5,%a1@+
	moveb	%d6,%a1@+
	moveb	%d7,%a1@
	moveq	#0,%d0
	bras	.Ldout
.Ldbad:
	movel	%a3,%sp
	moveq	#1,%d0
.Ldout:
	moveml	%sp@+,%d2-%d7/%a2-%a3
	rts

/*
 * int macplus_iwm_write_raw(const u8 *buf, int n, int period)
 * Write n bytes, starting now; the source restarts at buf every 'period'
 * bytes (period >= n for a plain buffer, 6 to repeat a sync group).
 * The drive and head must be selected.
 * Returns 0, 1 (the IWM stopped taking bytes) or 2 (underrun: a byte came
 * too late, and the IWM stopped writing).
 *
 * On a real Plus the video takes RAM cycles from the 68000, and this loop's
 * code and buffer are in RAM: it must be well inside a byte's 16 us (125
 * clocks). The loop per byte is a load, a dbmi poll and a store (~58
 * clocks); the restart at buf is done once per period, not tested per byte.
 */
ENTRY(macplus_iwm_write_raw)
	moveml	%d2-%d5/%a2-%a3,%sp@-
	movel	%sp@(28),%a1		/* buf */
	movel	%sp@(32),%d1		/* n */
	movel	%sp@(36),%d3		/* period */
	movel	%a1,%a3
	lea	Q6H,%a0			/* data register, written with Q6 and Q7 on */
	lea	Q6L,%a2			/* handshake register, read with Q7 on */
	movew	#IDLE_POLLS,%d4
	movel	%d3,%d5			/* this run: period bytes, or what's left */
	cmpl	%d1,%d5
	bles	1f
	movel	%d1,%d5
1:	subl	%d5,%d1			/* %d1: bytes after this run */
	tstb	%a0@
	moveb	%a1@+,Q7H		/* Q7 on: write mode, first byte */
	subqw	#1,%d5
	bras	.Lwnext
.Lwbyte:
	moveb	%a1@+,%d0
	movew	%d4,%d2
1:	tstb	%a2@			/* buffer free? (bit 7) */
	dbmi	%d2,1b
	bpls	.Lwstuck
	moveb	%d0,%a0@
.Lwnext:
	dbra	%d5,.Lwbyte
	tstl	%d1			/* more: from buf again */
	beqs	.Lwlast
	movel	%a3,%a1
	movel	%d3,%d5
	cmpl	%d1,%d5
	bles	2f
	movel	%d1,%d5
2:	subl	%d5,%d1
	bras	.Lwnext
	/* wait for the last byte to move to the shift register */
.Lwlast:
	movew	#IDLE_POLLS,%d2
1:	moveb	%a2@,%d0
	bmis	2f
	dbra	%d2,1b
	bras	.Lwstuck
2:	tstb	Q7L			/* back to read mode */
	btst	#6,%d0			/* 0: the IWM ran dry at some point */
	beqs	.Lunder
	moveq	#0,%d0
	bras	.Lwout
.Lwstuck:
	moveb	%a2@,%d0		/* why: an underrun stopped it? */
	tstb	Q7L
	btst	#6,%d0
	beqs	.Lunder
	moveq	#1,%d0
	bras	.Lwout
.Lunder:
	tstb	Q7L
	moveq	#2,%d0
.Lwout:
	moveml	%sp@+,%d2-%d5/%a2-%a3
	rts

/*
 * The HD20 (Apple's DCD protocol on the external drive port; floppy.c):
 * the two transfers, each as the Plus ROM's .Sony driver has it (its
 * $419A20 and $41980E). The drive's selected, and every interrupt masked.
 *
 * int macplus_dcd_send(const u8 *wire, int n)
 * From state 3 (the drive's handshake seen): state 1, the n bytes as they
 * are (the sync, the counts, the groups, two 0s), state 3, read mode.
 * Returns 0, 1 (the IWM stopped taking bytes) or 2 (an underrun).
 */
ENTRY(macplus_dcd_send)
	moveml	%d2/%a2,%sp@-
	movel	%sp@(12),%a1		/* wire */
	movel	%sp@(16),%d1		/* n */
	lea	Q6H,%a0
	lea	Q6L,%a2			/* the handshake register, with Q7 on */
	tstb	PH1L			/* state 3 -> 1 */
	tstb	%a0@
	moveb	%a1@+,Q7H		/* write mode, the first byte */
	subql	#2,%d1
	bmis	3f
1:	movew	#IDLE_POLLS,%d2
2:	tstb	%a2@			/* room for the next? (bit 7) */
	dbmi	%d2,2b
	bpls	8f
	moveb	%a1@+,%a0@
	dbra	%d1,1b
3:	moveb	%a2@,%d0		/* (bit 6 0: it ran dry) */
	tstb	PH1H			/* state 1 -> 3 */
	tstb	Q7L			/* read mode */
	btst	#6,%d0
	beqs	9f
	moveq	#0,%d0
	bras	0f
8:	tstb	PH1H
	tstb	Q7L
	moveq	#1,%d0
	bras	0f
9:	moveq	#2,%d0
0:	moveml	%sp@+,%d2/%a2
	rts

/*
 * int macplus_dcd_recv(u8 *buf, int n)
 * From state 2 (the drive's handshake seen): states 3 and 1, the sync
 * (0xAA) and then n bytes to buf, state 3.
 * Returns 0, 1 (no sync) or 2 (a byte didn't come).
 */
ENTRY(macplus_dcd_recv)
	moveml	%d2-%d3,%sp@-
	movel	%sp@(12),%a1		/* buf */
	movel	%sp@(16),%d1		/* n */
	lea	Q6L,%a0
	tstb	PH0H			/* state 2 -> 3 */
	tstb	PH1L			/* state 3 -> 1 */
	tstb	Q7L
	tstb	%a0@
	movel	#0xffff,%d3		/* (the ROM's wait for it) */
1:	cmpib	#0xaa,%a0@
	beqs	2f
	subql	#1,%d3
	bnes	1b
	moveq	#1,%d0
	bras	0f
2:	subql	#1,%d1
3:	movew	#IDLE_POLLS,%d2
4:	moveb	%a0@,%d0
	bmis	5f
	dbra	%d2,4b
	moveq	#2,%d0
	bras	0f
5:	moveb	%d0,%a1@+
	dbra	%d1,3b
	moveq	#0,%d0
0:	tstb	PH1H			/* state 1 -> 3 */
	moveml	%sp@+,%d2-%d3
	rts
