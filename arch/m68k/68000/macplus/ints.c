// SPDX-License-Identifier: GPL-2.0
/*
 * Mac Plus interrupt and exception setup.
 *
 * The Plus uses 68000 autovectors only: level 1 = VIA, level 2 = SCC,
 * level 3 = both at once, levels 4-7 = the programmer's interrupt switch.
 */
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/sched/debug.h>
#include <linux/sched.h>
#include <linux/sched/signal.h>
#include <linux/mm_types.h>
#include <linux/ratelimit.h>
#include <linux/uaccess.h>
#include <asm/traps.h>
#include <asm/irq_regs.h>
#include <asm/machdep.h>
#include <asm/macplus.h>

asmlinkage void system_call(void);
asmlinkage irqreturn_t bad_interrupt(int, void *);
asmlinkage irqreturn_t inthandler1(void);
asmlinkage irqreturn_t inthandler2(void);
asmlinkage irqreturn_t inthandler3(void);
asmlinkage irqreturn_t inthandler4(void);
asmlinkage irqreturn_t inthandler5(void);
asmlinkage irqreturn_t inthandler6(void);
asmlinkage irqreturn_t inthandler7(void);

/*
 * The serial driver's handler runs straight from the level 2 vector, like
 * an FIQ: local_irq_disable() only goes to IPL 1 on the Plus (irqflags.h),
 * so it can interrupt code that Linux considers to have interrupts off. It
 * must not call into the kernel; anything it needs done (tty pushes,
 * wakeups) is done by macplus_scc_kick(), straight away if the interrupted
 * code had interrupts on, otherwise from the next VIA interrupt.
 * Skipping do_IRQ() also saves ~600 instructions per byte.
 */
bool (*macplus_scc_fast_irq)(void);
#ifndef CONFIG_SERIAL_MACPLUS_SCC
bool macplus_scc_mouse_on;
#endif
void (*macplus_scc_kick)(void);

/* Interrupted code had interrupts on (IPL 0)? */
static inline bool macplus_irqs_were_on(struct pt_regs *fp)
{
	return !(fp->sr & 0x0700);
}

static void macplus_scc_irq(struct pt_regs *fp)
{
	struct pt_regs *old_regs;
	unsigned short sr;
	bool kick;

	if (!macplus_scc_fast_irq) {
		if (macplus_irqs_were_on(fp))
			do_IRQ(IRQ_MACPLUS_SCC, fp);
		return;
	}
	sr = macplus_hard_irq_save();		/* no nesting via level 3 */
	kick = macplus_scc_fast_irq();
	macplus_hard_irq_restore(sr);

	/* (only when there's enough to do: irq_enter and irq_exit cost the
	 * 68000 more than the byte itself; the tick kicks as well) */
	if (kick && macplus_irqs_were_on(fp) && macplus_scc_kick) {
		/* IPL 1 (Linux's "off"), so the SCC gets in while the kick
		 * hands the bytes on */
		asm volatile ("andiw #0xf8ff,%%sr\n\toriw #0x0100,%%sr" : : : "memory");
		old_regs = set_irq_regs(fp);
		irq_enter();
		macplus_scc_kick();
		irq_exit();
		set_irq_regs(old_regs);
	}
}

/*
 * The blanks' count (config.c's VIA interrupt), and after it, in this
 * order: the SCC's interrupts (the mouse's steps done by the fast path
 * below, and the rest: inthandler2); "NMS1", saying what follows; the
 * mouse's moves so far, x and y (as REL_X and REL_Y: right, down), and
 * its button (bit 0 down, the rest its changes' count) -- mouse.c's, at
 * each blank. A game reads them in place, from MACPLUSFB_VBLADDR's
 * address: the mouse with no system call (the SDK's nug_capture), and
 * Chuck-a Puck's F line.
 */
asm(".data\n"
"	.even\n"
"	.globl	macplus_vbls\n"
"	.globl	macplus_scc_irqs\n"
"macplus_vbls:\n"
"	.long	0\n"
"macplus_scc_irqs:\n"
"	.long	0, 0\n"
"	.long	0x4E4D5331\n"
"	.globl	macplus_mouse_tot\n"
"macplus_mouse_tot:\n"
"	.long	0, 0, 0\n"
"	.long	0x4E515431\n"
"	.globl	macplus_quiet\n"
"macplus_quiet:\n"
"	.long	0\n"
"	.text\n");

/*
 * The blank's interrupt, a full-screen game running flat out (after the
 * mouse's totals above: "NQT1", then macplus_quiet -- set by the game, in
 * place; cleared when /dev/fb0 is let go, macplusfb's): counted, and
 * back. Through inthandler1 and the VIA's handler -- the sound, the
 * mouse, the pointer, the waiters woken -- each blank cost some 2 ms of
 * 16.6, with nothing of it wanted: no pointer on the screen, the game
 * reading the count in place. The VIA's other interrupts (the tick, the
 * keyboard), or any with it: inthandler1, as before.
 *   1: counted, no more (GB Emu: no mouse; its steps kept by the SCC's,
 *      taken up when it's quiet no more).
 *   2: the mouse's steps added to its totals and its button looked at
 *      here, as mouse.c does (a game reading them in place: Time Guy) --
 *      three blanks in four; the fourth the whole way (the SCC's latch
 *      looked at, the rest kept going). Not while a sound plays (its
 *      buffer's filled each blank), nor on an ADB machine (its mouse
 *      isn't the SCC's).
 * (The VIA's flags 0xEFFBFE, its enables 0xEFFDFE, CA1 0x02; port B
 * 0xEFE1FE, the button bit 3, down 0.)
 */
asmlinkage void macplus_via_l1(void);
asm(".data\n"
"via_l1_n:\n"
"	.byte	0\n"
"	.even\n"
"	.text\n"
"	.globl	macplus_via_l1\n"
"macplus_via_l1:\n"
"	tstb	macplus_quiet+3\n"
"	jeq	9f\n"
"	movel	%d0,%sp@-\n"
"	moveb	0xEFFBFE,%d0\n"
"	andb	0xEFFDFE,%d0\n"
"	andib	#0x7f,%d0\n"
"	cmpib	#0x02,%d0\n"
"	jne	8f\n"
"	cmpib	#2,macplus_quiet+3\n"
"	jne	1f\n"
#ifdef CONFIG_NET
"	tstl	macplus_snd_playing\n"
"	jne	8f\n"
#endif
#ifdef CONFIG_MACPLUS_MOUSE
"	tstl	macplus_adb\n"
"	jne	8f\n"
"	addqb	#1,via_l1_n\n"
"	moveb	via_l1_n,%d0\n"
"	andib	#3,%d0\n"
"	jeq	8f\n"
"	oriw	#0x0700,%sr\n"		/* (the SCC's adds to them: the rte's SR after) */
"	movew	macplus_mouse_dx,%d0\n"
"	clrw	macplus_mouse_dx\n"
"	extl	%d0\n"
"	addl	%d0,macplus_mouse_tot\n"
"	movew	macplus_mouse_dy,%d0\n"
"	clrw	macplus_mouse_dy\n"
"	extl	%d0\n"
"	addl	%d0,macplus_mouse_tot+4\n"
"	btst	#3,0xEFE1FE\n"
"	seq	%d0\n"
"	andib	#1,%d0\n"		/* (down: 1) */
"	movel	%d1,%sp@-\n"
"	movel	macplus_mouse_tot+8,%d1\n"
"	eorb	%d0,%d1\n"
"	btst	#0,%d1\n"
"	jeq	2f\n"			/* (as it was) */
"	movel	macplus_mouse_tot+8,%d1\n"
"	addql	#2,%d1\n"
"	andib	#0xfe,%d1\n"
"	orb	%d0,%d1\n"
"	movel	%d1,macplus_mouse_tot+8\n"
"2:	movel	%sp@+,%d1\n"
#else
"	jra	8f\n"
#endif
"1:	moveb	#0x02,0xEFFBFE\n"
"	addql	#1,macplus_vbls\n"
"	movel	%sp@+,%d0\n"
"	rte\n"
"8:	movel	%sp@+,%d0\n"
"9:	jmp	inthandler1\n");

#ifdef CONFIG_MACPLUS_MOUSE
/*
 * The mouse's steps, straight from the level 2 vector. Each is an SCC
 * interrupt (DCD, X1 or Y1, changing): a fast swipe, a few thousand a
 * second. Through inthandler2 -- all the registers saved, process_int,
 * scc_fast_irq and its calls, ret_from_exception -- each cost the 68000
 * some 200 us: half the machine and more, a game in play down to a few
 * frames a second while the mouse moved. Here, when the SCC has only
 * those pending (RR3: an ext/status bit, no Rx or Tx), each channel's
 * is done as scc_mouse_chan and macplus_mouse_step do it (the same
 * accesses, MAME's latch quirk too), and back. Anything else, or nothing
 * in RR3 (Mini vMac has none): inthandler2, as before. At IPL 7 while
 * the SCC is touched, as macplus_scc_irq's (a level 3 -- the VIA and
 * the SCC both -- would get in, and at the SCC between a register's
 * pointer and its access).
 *
 * Addresses: the SCC's read base 0x9FFFF8, write 0xBFFFF9; control A +2,
 * B +0. The VIA's port B, 0xEFE1FE: X2 bit 4, Y2 bit 5.
 */
asm(".text\n"
"	.globl	macplus_scc_l2\n"
"macplus_scc_l2:\n"
"	oriw	#0x0700,%sr\n"
"	moveml	%d0-%d5/%a0-%a1,%sp@-\n"
"	tstb	macplus_scc_mouse_on\n"
"	jeq	9f\n"
"	moveb	#3,0xBFFFFB\n"		/* (A's WR0: RR3 next) */
"	nop\n"
"	moveb	0x9FFFFA,%d0\n"		/* RR3 */
"	nop\n"
"	moveb	%d0,%d1\n"
"	andib	#0x36,%d1\n"		/* (Rx, Tx: the full handler) */
"	jne	9f\n"
"	andib	#0x09,%d0\n"		/* (ext/status: A 0x08, B 0x01) */
"	jeq	9f\n"
"	btst	#3,%d0\n"
"	jeq	1f\n"
"	lea	0xBFFFFB,%a0\n"		/* (A: X) */
"	lea	0x9FFFFA,%a1\n"
"	moveq	#0,%d3\n"
"	jbsr	5f\n"
"1:	btst	#0,%d0\n"
"	jeq	2f\n"
"	lea	0xBFFFF9,%a0\n"		/* (B: Y) */
"	lea	0x9FFFF8,%a1\n"
"	moveq	#1,%d3\n"
"	jbsr	5f\n"
"2:	addql	#1,macplus_scc_irqs\n"
"	moveb	#0x38,0xBFFFFB\n"	/* reset highest IUS */
"	nop\n"
"	moveml	%sp@+,%d0-%d5/%a0-%a1\n"
"	rte\n"
"9:	addql	#1,macplus_scc_irqs+4\n"
"	moveml	%sp@+,%d0-%d5/%a0-%a1\n"
"	movew	#0x2200,%sr\n"		/* (IPL 2, as the vector came: in one --
					 * through 0, the SCC, still asking, came
					 * in again, and again, and the stack ran
					 * out) */
"	jmp	inthandler2\n"
/* a channel: %a0 its control (write), %a1 (read), %d3 0 (X) or 1 (Y) */
"5:	moveb	%a1@,%d1\n"		/* RR0, as latched */
"	nop\n"
"	moveb	#15,%a0@\n"		/* (DCD's interrupt off: MAME's latch) */
"	nop\n"
"	moveb	#0,%a0@\n"
"	nop\n"
"	moveb	#0x10,%a0@\n"		/* reset ext/status */
"	nop\n"
"	moveb	#15,%a0@\n"
"	nop\n"
"	moveb	#0x08,%a0@\n"		/* (and on again) */
"	nop\n"
"	moveb	%a1@,%d2\n"		/* RR0 now */
"	moveb	0xEFE1FE,%d5\n"		/* X2, Y2: with it */
"	lsrb	#3,%d1\n"
"	andib	#1,%d1\n"		/* (was) */
"	lsrb	#3,%d2\n"
"	andib	#1,%d2\n"		/* (now) */
"	lea	macplus_dcd,%a1\n"
"	addaw	%d3,%a1\n"
"	moveq	#0,%d4\n"		/* (steps: a change since, a change in it) */
"	cmpb	%a1@,%d1\n"
"	jeq	6f\n"
"	addqw	#1,%d4\n"
"6:	cmpb	%d1,%d2\n"
"	jeq	7f\n"
"	addqw	#1,%d4\n"
"7:	tstw	%d4\n"
"	jeq	8f\n"
"	moveb	%d2,%a1@\n"
"	tstw	%d3\n"
"	jne	3f\n"
"	lsrb	#4,%d5\n"		/* X: X2 the same as X1, left */
"	andib	#1,%d5\n"
"	cmpb	%d5,%d2\n"
"	jne	4f\n"
"	subw	%d4,macplus_mouse_dx\n"
"	rts\n"
"4:	addw	%d4,macplus_mouse_dx\n"
"	rts\n"
"3:	lsrb	#5,%d5\n"		/* Y: Y2 the same as Y1, down */
"	andib	#1,%d5\n"
"	cmpb	%d5,%d2\n"
"	jne	4f\n"
"	addw	%d4,macplus_mouse_dy\n"
"	rts\n"
"4:	subw	%d4,macplus_mouse_dy\n"
"8:	rts\n");
asmlinkage void macplus_scc_l2(void);
#endif

/* entry.S passes 64 + level as the vector number. */
asmlinkage void process_int(int vec, struct pt_regs *fp)
{
	int level = vec - 64;

	switch (level) {
	case 1:
		do_IRQ(IRQ_MACPLUS_VIA, fp);
		break;
	case 2:
		macplus_scc_irq(fp);
		break;
	case 3:
		macplus_scc_irq(fp);
		/*
		 * The VIA is a normal interrupt: leave it pending (it comes
		 * back as level 1) unless interrupts were on, and let the SCC
		 * in while its handler runs.
		 */
		if (macplus_irqs_were_on(fp)) {
			asm volatile ("andiw #0xf8ff,%%sr\n\toriw #0x0100,%%sr"
				      : : : "memory");
			do_IRQ(IRQ_MACPLUS_VIA, fp);
		}
		break;
	default:
		/*
		 * The programmer's switch: show where we are (and carry on),
		 * so a hang can be located on a Plus with no serial cable.
		 */
		pr_emerg("Mac Plus: interrupt switch (level %d), pc=%08lx sr=%04x\n",
			 level, fp->pc, fp->sr);
		show_regs(fp);
		show_stack(current, (unsigned long *)(fp + 1), KERN_EMERG);
		break;
	}
}

/*
 * Exceptions. The 68000 stacks no vector number, so each vector gets a stub
 * that pushes its number. Group 0 (bus/address error) frame:
 *   +0 function code (w), +2 access address (l), +6 instruction (w),
 *   +8 SR (w), +10 PC (l)
 * Other exceptions: +0 SR (w), +2 PC (l).
 */
#define EXC_STUB(n)						\
	asm(".globl macplus_exc_" #n "\n"			\
	    "macplus_exc_" #n ":\n"				\
	    "	move.l	#" #n ",-(%sp)\n"			\
	    "	bra	macplus_exc_common\n");			\
	extern void macplus_exc_##n(void)

EXC_STUB(2); EXC_STUB(3); EXC_STUB(4); EXC_STUB(5); EXC_STUB(6);
EXC_STUB(7); EXC_STUB(8); EXC_STUB(9); EXC_STUB(10); EXC_STUB(11);

/*
 * From user mode: the process gets a signal (fault.S, macplus_user_fault_c).
 * Bus and address errors first lose their 8 extra bytes, leaving the plain
 * SR + PC frame. From the kernel: report and panic.
 */
#ifdef CONFIG_MACPLUS_RADIUS16
/*
 * MC68020 exception frames always have SR at frame+0, PC at frame+2, and
 * Format/Vector at frame+6. Collapse Format 0x2 (+4B), 0xA (+24B), or
 * 0xB (+84B) into a clean 4-word Format 0x0 frame for user faults.
 */
asm(".globl macplus_exc_common\n"
    "macplus_exc_common:\n"
    "	move.w	#0x2700,%sr\n"
    "	movem.l	%d0/%a0-%a1,-(%sp)\n"	/* 12 bytes: d0, a0, a1; +12=vec, +16=frame */
    "	btst	#5,16(%sp)\n"		/* supervisor mode? */
    "	bne	9f\n"
    "	move.l	12(%sp),macplus_fault_vec\n"
    "	clr.l	macplus_fault_addr\n"
    "	move.w	22(%sp),%d0\n"		/* Format/Vector word */
    "	lsr.w	#8,%d0\n"
    "	lsr.w	#4,%d0\n"			/* d0 = format nibble */
    "	cmp.w	#0x0a,%d0\n"
    "	beq.s	.Lfmt_a\n"
    "	cmp.w	#0x0b,%d0\n"
    "	beq.s	.Lfmt_b\n"
    "	cmp.w	#0x02,%d0\n"
    "	beq.s	.Lfmt_2\n"
    "	movem.l	(%sp)+,%d0/%a0-%a1\n"
    "	addq.l	#4,%sp\n"			/* drop vector -> 4-word Format 0 frame */
    "	jra	macplus_user_fault\n"
    ".Lfmt_a:\n"
    "	move.l	32(%sp),macplus_fault_addr\n"	/* frame+16 = DCFA */
    "	moveq	#24,%d0\n"
    "	bra.s	.Lcollapse\n"
    ".Lfmt_b:\n"
    "	move.l	32(%sp),macplus_fault_addr\n"	/* frame+16 = DCFA */
    "	moveq	#84,%d0\n"
    "	bra.s	.Lcollapse\n"
    ".Lfmt_2:\n"
    "	moveq	#4,%d0\n"
    ".Lcollapse:\n"
    "	lea	16(%sp),%a0\n"		/* src: original frame */
    "	lea	0(%a0,%d0.w),%a1\n"	/* dst: shifted up by extra bytes */
    "	move.w	6(%a0),%d0\n"
    "	and.w	#0x0fff,%d0\n"		/* force Format 0x0 */
    "	move.w	%d0,6(%a1)\n"
    "	move.l	2(%a0),2(%a1)\n"
    "	move.w	(%a0),(%a1)\n"
    "	move.l	%a1,%a0\n"			/* a0 = new frame base */
    "	move.l	8(%sp),%a1\n"		/* restore a1 */
    "	move.l	(%sp),%d0\n"		/* restore d0 */
    "	move.l	4(%sp),-(%a0)\n"		/* stash saved a0 just below new frame */
    "	move.l	%a0,%sp\n"
    "	move.l	(%sp)+,%a0\n"		/* restore a0; sp -> clean Format 0 frame */
    "	jra	macplus_user_fault\n"
    "9:	movem.l	(%sp)+,%d0/%a0-%a1\n"
    "	lea	4(%sp),%a0\n"		/* the exception frame */
    "	move.l	%a0,-(%sp)\n"
    "	move.l	4(%sp),-(%sp)\n"	/* vector number */
    "	jsr	macplus_exception_c\n"
    "0:	bra.s	0b\n");
#else
asm(".globl macplus_exc_common\n"
    "macplus_exc_common:\n"
    "	move.w	#0x2700,%sr\n"
    "	move.l	%d0,-(%sp)\n"		/* d0, vector, frame */
    "	move.l	4(%sp),%d0\n"
    "	cmp.l	#3,%d0\n"
    "	bhi.s	1f\n"
    "	btst	#5,16(%sp)\n"		/* group 0: SR at frame + 8 */
    "	bne.s	9f\n"
    "	move.l	10(%sp),macplus_fault_addr\n"
    "	move.l	(%sp),8(%sp)\n"
    "	move.l	4(%sp),12(%sp)\n"
    "	addq.l	#8,%sp\n"
    "	bra.s	2f\n"
    "1:	btst	#5,8(%sp)\n"
    "	bne.s	9f\n"
    "	clr.l	macplus_fault_addr\n"
    "2:	move.l	4(%sp),macplus_fault_vec\n"
    "	move.l	(%sp)+,%d0\n"
    "	addq.l	#4,%sp\n"			/* just SR + PC left */
    "	jra	macplus_user_fault\n"
    "9:	move.l	(%sp)+,%d0\n"
    "	lea	4(%sp),%a0\n"		/* the exception frame */
    "	move.l	%a0,-(%sp)\n"
    "	move.l	4(%sp),-(%sp)\n"	/* vector number */
    "	jsr	macplus_exception_c\n"
    "0:	bra.s	0b\n");
#endif

static const char * const exc_names[] = {
	[2] = "Bus error", [3] = "Address error", [4] = "Illegal instruction",
	[5] = "Divide by zero", [6] = "CHK", [7] = "TRAPV",
	[8] = "Privilege violation", [9] = "Trace", [10] = "Line A",
	[11] = "Line F",
};

asmlinkage void macplus_exception_c(unsigned long vec, u16 *frame)
{
	unsigned long pc, addr = 0;
	u16 sr;

#ifdef CONFIG_MACPLUS_RADIUS16
	sr = frame[0];
	pc = ((unsigned long)frame[1] << 16) | frame[2];
	if (vec <= 3 && ((frame[3] >> 12) == 0xA || (frame[3] >> 12) == 0xB)) {
		addr = ((unsigned long)frame[8] << 16) | frame[9];
		pr_emerg("%s: access 0x%08lx fmt=%x ssw=%04x sr=%04x pc=0x%08lx\n",
			 exc_names[vec], addr, frame[3] >> 12, frame[5], sr, pc);
	} else {
		pr_emerg("%s: fmt=%x sr=%04x pc=0x%08lx\n",
			 exc_names[vec], frame[3] >> 12, sr, pc);
	}
#else
	if (vec <= 3) {
		addr = ((unsigned long)frame[1] << 16) | frame[2];
		sr = frame[4];
		pc = ((unsigned long)frame[5] << 16) | frame[6];
		pr_emerg("%s: access 0x%08lx fc=%x ir=%04x sr=%04x pc~0x%08lx\n",
			 exc_names[vec], addr, frame[0] & 0x1f, frame[3], sr, pc);
	} else {
		sr = frame[0];
		pc = ((unsigned long)frame[1] << 16) | frame[2];
		pr_emerg("%s: sr=%04x pc=0x%08lx\n", exc_names[vec], sr, pc);
	}
#endif
	if (!(sr & 0x2000) && current->mm)
		pr_emerg("%s[%d]: code 0x%08lx-0x%08lx data 0x%08lx-0x%08lx brk 0x%08lx\n",
			 current->comm, task_pid_nr(current),
			 current->mm->start_code, current->mm->end_code,
			 current->mm->start_data, current->mm->end_data,
			 current->mm->brk);
	if (!(sr & 0x2000)) {
		u16 *ip = (u16 *)(pc & ~1UL);
		u32 *usp = (u32 *)rdusp();
		int k;

		pr_emerg("at pc: %04x %04x %04x %04x %04x %04x %04x %04x\n",
			 ip[-2], ip[-1], ip[0], ip[1], ip[2], ip[3], ip[4], ip[5]);
		pr_emerg("usp 0x%08lx:", (unsigned long)usp);
		for (k = 0; k < 12; k++)
			pr_cont(" %08x", usp[k]);
		pr_cont("\n");
	}
	panic("%s in %s mode", exc_names[vec], (sr & 0x2000) ? "kernel" : "user");
}

/* Set by macplus_exc_common for a fault in user mode. */
unsigned long macplus_fault_vec, macplus_fault_addr;

/* A user program faulted: give it the signal (fault.S returns to it). */
static DEFINE_RATELIMIT_STATE(fault_rs, DEFAULT_RATELIMIT_INTERVAL, DEFAULT_RATELIMIT_BURST);

asmlinkage void macplus_user_fault_c(struct pt_regs *regs)
{
	unsigned long vec = macplus_fault_vec, addr = macplus_fault_addr;
	int sig = SIGILL, code = ILL_ILLOPC;

	switch (vec) {
	case 2: sig = SIGBUS; code = BUS_ADRERR; break;
	case 3: sig = SIGBUS; code = BUS_ADRALN; break;
	case 5: sig = SIGFPE; code = FPE_INTDIV; break;
	case 6:
	case 7: sig = SIGFPE; code = FPE_INTOVF; break;
	case 8: code = ILL_PRVOPC; break;
	case 9: sig = SIGTRAP; code = TRAP_TRACE; break;
	}
	if (vec != 9 && vec < ARRAY_SIZE(exc_names) && __ratelimit(&fault_rs)) {
		unsigned long usp = rdusp(), w[6] = { 0 };

		/* the top of the user stack: return addresses, mostly */
		if (copy_from_user(w, (void __user *)usp, sizeof(w)))
			w[0] = w[1] = w[2] = w[3] = w[4] = w[5] = 0;
		pr_info("%s[%d]: %s at pc 0x%08lx (code 0x%08lx-0x%08lx), sp 0x%08lx: %08lx %08lx %08lx %08lx %08lx %08lx\n",
			current->comm, task_pid_nr(current), exc_names[vec],
			regs->pc, current->mm ? current->mm->start_code : 0,
			current->mm ? current->mm->end_code : 0,
			usp, w[0], w[1], w[2], w[3], w[4], w[5]);
	}
	force_sig_fault(sig, code, (void __user *)(addr ? addr : regs->pc));
}

/* Called from config_BSP so faults before trap_init() still get reported. */
void __init macplus_early_traps(void)
{
	_ramvec[2]  = macplus_exc_2;
	_ramvec[3]  = macplus_exc_3;
	_ramvec[4]  = macplus_exc_4;
	_ramvec[5]  = macplus_exc_5;
	_ramvec[6]  = macplus_exc_6;
	_ramvec[7]  = macplus_exc_7;
	_ramvec[8]  = macplus_exc_8;
	_ramvec[9]  = macplus_exc_9;
	_ramvec[10] = macplus_exc_10;
	_ramvec[11] = macplus_exc_11;
}

void __init trap_init(void)
{
	int i;

	for (i = 0; i < 256; i++)
		_ramvec[i] = (e_vector)bad_interrupt;
	macplus_early_traps();

	/* Autovectors 25-31 = levels 1-7 */
	_ramvec[25] = (e_vector)macplus_via_l1;	/* (a quiet blank: counted, no more) */
#ifdef CONFIG_MACPLUS_MOUSE
	_ramvec[26] = (e_vector)macplus_scc_l2;	/* (the mouse's steps, at once) */
#else
	_ramvec[26] = (e_vector)inthandler2;
#endif
	_ramvec[27] = (e_vector)inthandler3;
	_ramvec[28] = (e_vector)inthandler4;
	_ramvec[29] = (e_vector)inthandler5;
	_ramvec[30] = (e_vector)inthandler6;
	_ramvec[31] = (e_vector)inthandler7;

	_ramvec[32] = system_call;		/* trap #0 */
}

void __init init_IRQ(void)
{
	int i;

	for (i = 1; i < 8; i++)
		irq_set_chip_and_handler(i, &dummy_irq_chip, handle_simple_irq);
}
