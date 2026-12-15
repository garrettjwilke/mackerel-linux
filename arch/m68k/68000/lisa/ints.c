// SPDX-License-Identifier: GPL-2.0
/*
 * Lisa interrupt and exception setup.
 *
 * Autovectors only: level 1 = VIA 2 (the tick), the floppy controller and
 * the vertical retrace; level 2 = VIA 1 (the COPS: keyboard, mouse, clock,
 * the power button); level 6 = the SCC; level 7 = NMI (parity, the
 * keyboard's reset). The exception handling is the Plus's (macplus/ints.c).
 */
#include <linux/kernel.h>
#include <linux/string.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/sched/debug.h>
#include <linux/sched.h>
#include <linux/sched/signal.h>
#include <linux/mm_types.h>
#include <asm/lisa_mmu.h>
#include <linux/ratelimit.h>
#include <linux/uaccess.h>
#include <asm/traps.h>
#include <asm/irq_regs.h>
#include <asm/machdep.h>
#include <asm/lisa.h>

asmlinkage void system_call(void);
asmlinkage irqreturn_t bad_interrupt(int, void *);
asmlinkage irqreturn_t inthandler1(void);
asmlinkage irqreturn_t inthandler2(void);
asmlinkage irqreturn_t inthandler3(void);
asmlinkage irqreturn_t inthandler4(void);
asmlinkage irqreturn_t inthandler5(void);
asmlinkage irqreturn_t inthandler6(void);
asmlinkage irqreturn_t inthandler7(void);

/* entry.S passes 64 + level as the vector number. */
/*
 * A storm watch: interrupts at each level since the last tick. A source
 * nothing clears (one the real machine has and the emulator doesn't, say)
 * would otherwise freeze the machine without a word.
 */
static unsigned int lisa_irq_count[8];
static u8 lisa_irq_told;

void lisa_irq_tick(void)
{
	memset(lisa_irq_count, 0, sizeof(lisa_irq_count));
}

bool (*lisa_scc_fast_irq)(void);
void (*lisa_scc_kick)(void);

/*
 * The level 6 vector: received bytes straight into the serial driver's ring
 * (scc.c; lisa_scc_rxq, which it fills in: see asm/lisa.h), in a few
 * instructions a byte. The C path (inthandler6, process_int, scc.c) cost
 * ~3500 cycles an interrupt, most of the CPU at 9600 baud, and it couldn't
 * keep up at 19200. Anything else goes on to it, as it did: a channel not
 * open with a byte for it, a receive error, a full ring, a transmit or status interrupt, and
 * SCC_RX_BATCH bytes waiting when the interrupted code had interrupts on
 * (the driver's kick hands them on).
 *
 * Each channel's entry: &head, &tail, buf, flags, &count, on.
 */
unsigned long lisa_scc_rxq[2][LISA_SCC_RXQ_LONGS];

asm(".globl lisa_scc_entry\n"
    "lisa_scc_entry:\n"
    "	movem.l	%d0-%d2/%a0-%a3,-(%sp)\n"	/* 28 bytes: SR at 28(%sp) */
    "	moveq	#0,%d2\n"			/* the C path wanted? */
    "	lea	lisa_scc_rxq,%a2\n"		/* channel A */
    "	move.l	#0xfcd243,%a0\n"
    "	bsr.s	9f\n"
    "	lea	lisa_scc_rxq+24,%a2\n"		/* channel B */
    "	move.l	#0xfcd241,%a0\n"
    "	bsr.s	9f\n"
    "	tst.b	%d2\n"
    "	bne.s	8f\n"
    "	move.b	#3,0xfcd243\n"			/* RR3: anything else? */
    "	move.b	0xfcd243,%d0\n"
    "	and.b	#0x3f,%d0\n"
    "	bne.s	8f\n"
    "	move.b	#0x38,0xfcd243\n"		/* reset highest IUS */
    "	movem.l	(%sp)+,%d0-%d2/%a0-%a3\n"
    "	rte\n"
    "8:	movem.l	(%sp)+,%d0-%d2/%a0-%a3\n"
    "	jra	inthandler6\n"
    /* one channel: a0 its control register (data at a0 + 4), a2 its
     * entry; sets d2 for the C path */
    "9:	btst	#0,(%a0)\n"			/* RR0: a byte? */
    "	beq.s	4f\n"
    "	tst.l	20(%a2)\n"			/* open? */
    "	beq.s	7f\n"
    "	move.l	(%a2),%a3\n"			/* &head */
    "	move.l	(%a3),%d1\n"
    "1:	btst	#0,(%a0)\n"			/* RR0: a byte? */
    "	beq.s	3f\n"
    "	move.b	#1,(%a0)\n"
    "	move.b	(%a0),%d0\n"			/* RR1: its errors */
    "	and.b	#0x70,%d0\n"
    "	bne.s	7f\n"
    "	move.l	4(%a2),%a1\n"
    "	move.l	%d1,%d0\n"
    "	sub.l	(%a1),%d0\n"			/* head - tail */
    "	cmp.l	#" __stringify(LISA_SCC_RXQ_RING) ",%d0\n"
    "	bcc.s	7f\n"				/* full */
    "	move.l	%d1,%d0\n"
    "	and.l	#" __stringify(LISA_SCC_RXQ_RING - 1) ",%d0\n"
    "	move.l	12(%a2),%a1\n"
    "	clr.b	(%a1,%d0.l)\n"			/* TTY_NORMAL */
    "	move.l	8(%a2),%a1\n"
    "	move.b	4(%a0),(%a1,%d0.l)\n"		/* the byte */
    "	addq.l	#1,%d1\n"
    "	move.l	%d1,(%a3)\n"			/* head, at once */
    "	move.l	16(%a2),%a1\n"
    "	addq.l	#1,(%a1)\n"			/* icount.rx */
    "	bra.s	1b\n"
    "3:	move.l	4(%a2),%a1\n"
    "	sub.l	(%a1),%d1\n"
    "	cmp.l	#" __stringify(LISA_SCC_RXQ_BATCH) ",%d1\n"
    "	bcs.s	4f\n"				/* (few waiting) */
    "	move.w	28+4(%sp),%d0\n"		/* the interrupted SR (past our rts) */
    "	and.w	#0x0700,%d0\n"
    "	beq.s	7f\n"				/* interrupts were on: kick */
    "4:	rts\n"
    "7:	moveq	#1,%d2\n"
    "	rts\n");
extern void lisa_scc_entry(void);

/* Interrupted code had interrupts on (IPL 0)? */
static inline bool lisa_irqs_were_on(struct pt_regs *fp)
{
	return !(fp->sr & 0x0700);
}

/* The SCC (level 6): as the Plus's macplus_scc_irq() */
static void lisa_scc_irq(struct pt_regs *fp)
{
	struct pt_regs *old_regs;
	unsigned short sr;
	bool kick;

	if (!lisa_scc_fast_irq) {
		if (lisa_irqs_were_on(fp))
			do_IRQ(IRQ_LISA_SCC, fp);
		return;
	}
	sr = lisa_hard_irq_save();
	kick = lisa_scc_fast_irq();
	lisa_hard_irq_restore(sr);

	/* (only when there's enough to do: irq_enter and irq_exit cost the
	 * 68000 more than the byte itself; the tick kicks as well) */
	if (kick && lisa_irqs_were_on(fp) && lisa_scc_kick) {
		/* IPL 5 (Linux's "off"), so the SCC gets in while the kick
		 * hands the bytes on: at 6 it would overrun */
		asm volatile ("andiw #0xf8ff,%%sr\n\toriw #0x0500,%%sr" : : : "memory");
		old_regs = set_irq_regs(fp);
		irq_enter();
		lisa_scc_kick();
		irq_exit();
		set_irq_regs(old_regs);
	}
}

asmlinkage void process_int(int vec, struct pt_regs *fp)
{
	int level = vec - 64;

	if (level > 0 && level < 8 && ++lisa_irq_count[level] == 200 &&
	    !(lisa_irq_told & (1 << level))) {
		lisa_irq_told |= 1 << level;
		pr_err("Lisa: an interrupt storm at level %d (pc=%08lx)\n",
		       level, fp->pc);
	}

	if (level == IRQ_LISA_SCC) {
		lisa_scc_irq(fp);
		return;
	}
	if (level == IRQ_LISA_NMI) {
		pr_emerg("Lisa: NMI, pc=%08lx sr=%04x\n", fp->pc, fp->sr);
		show_regs(fp);
		return;
	}
	do_IRQ(level, fp);
}

/*
 * Exceptions. The 68000 stacks no vector number, so each vector gets a stub
 * that pushes its number. Group 0 (bus/address error) frame:
 *   +0 function code (w), +2 access address (l), +6 instruction (w),
 *   +8 SR (w), +10 PC (l)
 * Other exceptions: +0 SR (w), +2 PC (l).
 */
#define EXC_STUB(n)						\
	asm(".globl lisa_exc_" #n "\n"			\
	    "lisa_exc_" #n ":\n"				\
	    "	move.l	#" #n ",-(%sp)\n"			\
	    "	bra	lisa_exc_common\n");			\
	extern void lisa_exc_##n(void)

EXC_STUB(2); EXC_STUB(3); EXC_STUB(4); EXC_STUB(5); EXC_STUB(6);
EXC_STUB(7); EXC_STUB(8); EXC_STUB(9); EXC_STUB(10); EXC_STUB(11);

/*
 * From user mode: the process gets a signal (fault.S, lisa_user_fault_c).
 * Bus and address errors first lose their 8 extra bytes, leaving the plain
 * SR + PC frame. From the kernel: report and panic -- unless it's a bus
 * error in a probe of the MMU's limits (mmu.c), which goes on at
 * lisa_probe_fixup.
 */
asm(".globl lisa_exc_common\n"
    "lisa_exc_common:\n"
    "	move.w	#0x2700,%sr\n"
    "	move.l	%d0,-(%sp)\n"		/* d0, vector, frame */
    "	move.l	4(%sp),%d0\n"
    "	cmp.l	#3,%d0\n"
    "	bhi.s	1f\n"
    "	btst	#5,16(%sp)\n"		/* group 0: SR at frame + 8 */
    "	bne.s	9f\n"
    "	move.l	10(%sp),lisa_fault_addr\n"
    "	move.l	(%sp),8(%sp)\n"
    "	move.l	4(%sp),12(%sp)\n"
    "	addq.l	#8,%sp\n"
    "	bra.s	2f\n"
    "1:	btst	#5,8(%sp)\n"
    "	bne.s	9f\n"
    "	clr.l	lisa_fault_addr\n"
    "2:	move.l	4(%sp),lisa_fault_vec\n"
    "	move.l	(%sp)+,%d0\n"
    "	addq.l	#4,%sp\n"			/* just SR + PC left */
    "	jra	lisa_user_fault\n"
    "9:	tst.l	lisa_probe_fixup\n"	/* a probe (mmu.c) that faulted */
    "	beq.s	8f\n"
    "	cmp.l	#2,4(%sp)\n"
    "	bne.s	8f\n"
    "	move.l	lisa_probe_fixup,18(%sp)\n"	/* its PC: the way out */
    "	move.l	(%sp)+,%d0\n"
    "	lea	12(%sp),%sp\n"		/* the vector, the 8 extra bytes */
    "	rte\n"
    "8:	move.l	(%sp)+,%d0\n"
    "	lea	4(%sp),%a0\n"		/* the exception frame */
    "	move.l	%a0,-(%sp)\n"
    "	move.l	4(%sp),-(%sp)\n"	/* vector number */
    "	jsr	lisa_exception_c\n"
    "0:	bra.s	0b\n");

static const char * const exc_names[] = {
	[2] = "Bus error", [3] = "Address error", [4] = "Illegal instruction",
	[5] = "Divide by zero", [6] = "CHK", [7] = "TRAPV",
	[8] = "Privilege violation", [9] = "Trace", [10] = "Line A",
	[11] = "Line F",
};

asmlinkage void lisa_exception_c(unsigned long vec, u16 *frame)
{
	unsigned long pc, addr = 0;
	u16 sr;

	if (vec <= 3) {
		addr = ((unsigned long)frame[1] << 16) | frame[2];
		sr = frame[4];
		pc = ((unsigned long)frame[5] << 16) | frame[6];
		pr_emerg("%s: access 0x%08lx fc=%x ir=%04x sr=%04x pc~0x%08lx\n",
			 exc_names[vec], addr, frame[0] & 0x1f, frame[3], sr, pc);
		if (vec == 2 && (sr & 0x2000) && lisa_mmu_kernel_ro(addr))
			pr_emerg("(a write by the kernel to its own code or the romfs, which are read-only: pc is the culprit)\n");
		if (vec == 2 && addr >= 0x200000 && addr < 0xfc0000) {	/* a window's */
			extern void lisa_mmu_explain(unsigned long addr);

			lisa_mmu_explain(addr);
		}
	} else {
		sr = frame[0];
		pc = ((unsigned long)frame[1] << 16) | frame[2];
		pr_emerg("%s: sr=%04x pc=0x%08lx\n", exc_names[vec], sr, pc);
	}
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
	if (sr & 0x2000)
		show_stack(NULL, NULL, KERN_EMERG);	/* (who was there) */
	panic("%s in %s mode", exc_names[vec], (sr & 0x2000) ? "kernel" : "user");
}

/* Set by lisa_exc_common for a fault in user mode. */
unsigned long lisa_fault_vec, lisa_fault_addr;
unsigned long lisa_probe_fixup;

/* A user program faulted: give it the signal (fault.S returns to it). */
static DEFINE_RATELIMIT_STATE(fault_rs, DEFAULT_RATELIMIT_INTERVAL, DEFAULT_RATELIMIT_BURST);

asmlinkage void lisa_user_fault_c(struct pt_regs *regs)
{
	unsigned long vec = lisa_fault_vec, addr = lisa_fault_addr;
	int sig = SIGILL, code = ILL_ILLOPC;

	switch (vec) {
	case 2: sig = SIGSEGV; code = SEGV_ACCERR; break;	/* the MMU */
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
		pr_info("%s[%d]: %s (0x%08lx) at pc 0x%08lx (code 0x%08lx-0x%08lx), sp 0x%08lx: %08lx %08lx %08lx %08lx %08lx %08lx\n",
			current->comm, task_pid_nr(current), exc_names[vec],
			addr, regs->pc, current->mm ? current->mm->start_code : 0,
			current->mm ? current->mm->end_code : 0,
			usp, w[0], w[1], w[2], w[3], w[4], w[5]);
	}
	force_sig_fault(sig, code, (void __user *)(addr ? addr : regs->pc));
}

/* Called from config_BSP so faults before trap_init() still get reported. */
void __init lisa_early_traps(void)
{
	_ramvec[2]  = lisa_exc_2;
	_ramvec[3]  = lisa_exc_3;
	_ramvec[4]  = lisa_exc_4;
	_ramvec[5]  = lisa_exc_5;
	_ramvec[6]  = lisa_exc_6;
	_ramvec[7]  = lisa_exc_7;
	_ramvec[8]  = lisa_exc_8;
	_ramvec[9]  = lisa_exc_9;
	_ramvec[10] = lisa_exc_10;
	_ramvec[11] = lisa_exc_11;
}

void __init trap_init(void)
{
	int i;

	for (i = 0; i < 256; i++)
		_ramvec[i] = (e_vector)bad_interrupt;
	lisa_early_traps();

	/* Autovectors 25-31 = levels 1-7 */
	_ramvec[25] = (e_vector)inthandler1;
	_ramvec[26] = (e_vector)inthandler2;
	_ramvec[27] = (e_vector)inthandler3;
	_ramvec[28] = (e_vector)inthandler4;
	_ramvec[29] = (e_vector)inthandler5;
	_ramvec[30] = (e_vector)lisa_scc_entry;	/* the SCC: see above */
	_ramvec[31] = (e_vector)inthandler7;

	_ramvec[32] = system_call;		/* trap #0 */
}

void __init init_IRQ(void)
{
	int i;

	for (i = 1; i < 8; i++)
		irq_set_chip_and_handler(i, &dummy_irq_chip, handle_simple_irq);
}
