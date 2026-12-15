// SPDX-License-Identifier: GPL-2.0
/*
 * Apple Lisa 2/10 board setup: the MMU as the boot ROM left it, the timer,
 * the screen console, reset and halt.
 */
#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/sched/clock.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/delay.h>
#include <linux/string.h>
#include <linux/clocksource.h>
#include <asm/machdep.h>
#include <asm/lisa.h>

extern void legacy_timer_tick(unsigned long ticks);
extern void lisa_irq_tick(void);

static bool lisa_fdc_late __initdata;

/* VIA 2's timer 1, free running, is the tick (level 1). */
#define T1_LATCH	(LISA_VIA_HZ / HZ - 2)
#define T1_PERIOD	(T1_LATCH + 2)		/* (counts a tick: N + 2) */

/*
 * The clock between ticks: the ticks' counts so far, and how far timer 1
 * has counted down in this one -- its high byte (the low byte's read
 * clears the tick's flag), so to 256 counts, 0.2 ms. Without it the time
 * of day moved in 40 ms steps: a game timing its frames by it ran on in
 * jumps, or guessed between them and drifted. A tick due but not yet
 * taken (its flag up, interrupts off): its count added, the counter read
 * again (reloaded by then).
 */
static u32 lisa_clk_ticks;

static u64 lisa_read_clk(struct clocksource *cs)
{
	unsigned long flags;
	u32 t;
	u8 hi;

	local_irq_save(flags);
	hi = VIA1_REG(VIA_T1CH);
	t = lisa_clk_ticks;
	if (VIA1_REG(VIA_IFR) & VIA_INT_T1) {
		hi = VIA1_REG(VIA_T1CH);
		t += T1_PERIOD;
	}
	local_irq_restore(flags);
	if (hi > (T1_LATCH >> 8))
		hi = T1_LATCH >> 8;
	return t + (((T1_LATCH >> 8) - hi) << 8);
}

static struct clocksource lisa_clk = {
	.name	= "via2-t1",
	.rating	= 250,
	.read	= lisa_read_clk,
	.mask	= CLOCKSOURCE_MASK(32),
	.flags	= CLOCK_SOURCE_IS_CONTINUOUS,
};

/* a floppy controller command; false if it doesn't take it in time */
static bool lisa_fdc_cmd(u8 cmd, u8 func)
{
	int i;

	LISA_FDC(LISA_FDC_FUNC) = func;
	LISA_FDC(LISA_FDC_GO) = cmd;
	for (i = 0; i < 200000; i++)
		if (!LISA_FDC(LISA_FDC_GO))
			return true;
	return false;
}

static irqreturn_t lisa_io_isr(int irq, void *dev_id)
{
	u8 ifr = VIA1_REG(VIA_IFR) & VIA1_REG(VIA_IER) & 0x7f;

	/* (the floppy controller's interrupts are off, but if it wants us
	 * anyway, it would hold level 1 for good) */
	if (VIA0_REG(VIA_ORB) & LISA_FDIR) {
		LISA_FDC(LISA_FDC_FUNC) = 0xcc;
		LISA_FDC(LISA_FDC_GO) = 0x85;
	}
	if (ifr & VIA_INT_T1) {
		(void)VIA1_REG(VIA_T1CL);	/* reading T1C-L clears the flag */
		lisa_clk_ticks += T1_PERIOD;
		lisa_irq_tick();
		if (lisa_scc_kick)
			lisa_scc_kick();	/* serial work the SCC deferred */
		legacy_timer_tick(1);
		return IRQ_HANDLED;
	}
	if (ifr) {				/* nothing else is enabled */
		VIA1_REG(VIA_IFR) = ifr;
		return IRQ_HANDLED;
	}
	return IRQ_NONE;
}

static void __init lisa_sched_init(void)
{
	int ret;

	VIA1_REG(VIA_ACR) = (VIA1_REG(VIA_ACR) & 0x3f) | 0x40;	/* T1 continuous */
	VIA1_REG(VIA_T1LL) = T1_LATCH & 0xff;
	VIA1_REG(VIA_T1LH) = (T1_LATCH >> 8) & 0xff;
	VIA1_REG(VIA_T1CL) = T1_LATCH & 0xff;
	VIA1_REG(VIA_T1CH) = (T1_LATCH >> 8) & 0xff;	/* loads and starts it */

	ret = request_irq(IRQ_LISA_IO, lisa_io_isr, 0, "via2-timer", NULL);
	if (ret)
		pr_err("Lisa: cannot get the level 1 interrupt: %d\n", ret);
	VIA1_REG(VIA_IER) = VIA_IER_SET | VIA_INT_T1;
	clocksource_register_hz(&lisa_clk, LISA_VIA_HZ);
}

/*
 * Back to the boot ROM, as after a reset: the reset instruction resets the
 * other chips, not the MMU, and the ROM starts as from a real reset, in
 * setup mode (its first thing is the MMU's registers, $FC8000) -- so
 * lisa_mmu_rom (mmu.c, where setup mode leaves RAM in reach) turns it on
 * and jumps.
 */
void lisa_mmu_rom(unsigned long entry);

static void lisa_reset(void)
{
	local_irq_disable();
	__asm__ __volatile__(
		"	tst.b	0xfce008\n"	/* user mode back in context 0 */
		"	tst.b	0xfce00c\n"
		"	reset\n" : : : "memory");
	lisa_mmu_rom(*(u32 *)(LISA_ROM_BASE + 4));
}

/*
 * A command to the COPS, through the boot ROM's own COPSCMD (its jump
 * table, $FE00A8: d0 the command; carry set if the COPS didn't take it).
 * It puts the byte on the keyboard VIA's port A and drives it to the COPS
 * as COPS-ready (PB6) says, with its own small delays; a copy in C
 * completed the handshake but the COPS didn't act on it (MAME, which runs
 * the real COPS code, switched off only with the ROM's). 0 if it took it.
 */
int lisa_cops_cmd(u8 cmd)
{
	u8 failed;

	__asm__ __volatile__(
		"	move.l	%1, %%d0\n"
		"	jsr	%2\n"
		"	scs	%0\n"
		: "=d" (failed)
		: "d" ((u32)cmd), "m" (*(u8 *)(LISA_ROM_BASE + 0xa8))
		: "d0", "d1", "d2", "d3", "d4", "a0", "a1", "a2", "memory", "cc");
	return failed ? 1 : 0;
}

/* (a floppy controller command that ends with its interrupt line) */
static void lisa_fdc_wait_fdir(u8 drive, u8 func)
{
	int i;

	LISA_FDC(2) = drive;
	LISA_FDC(LISA_FDC_FUNC) = func;
	LISA_FDC(LISA_FDC_GO) = 0x81;
	for (i = 0; i < 400000 && !(VIA0_REG(VIA_ORB) & LISA_FDIR); i++)
		;
	lisa_fdc_cmd(0x85, 0xff);	/* clear it */
}

static void lisa_halt(void)
{
	local_irq_disable();
	lisa_screen_message("You can now switch off your Lisa.");
	for (;;)
		;
}

/*
 * Off, as the boot ROM does it ($FE2DDE): the floppies ejected (the
 * controller's interrupts on for it: its line says when it's done; ours
 * stay masked), the controller put to sleep ($89), and the COPS told to
 * switch the power off and keep it off ($21). If it's still on after
 * that, say so.
 */
static void lisa_power_off(void)
{
	int err;

	local_irq_disable();
	lisa_fdc_cmd(0x86, 0x88);
	lisa_fdc_wait_fdir(0x00, 2);
	lisa_fdc_wait_fdir(0x80, 2);
	lisa_fdc_cmd(0x89, 0xff);
	mdelay(250);
	err = lisa_cops_cmd(0x21);
	mdelay(2000);
	/* still here: */
	lisa_screen_message(err ? "The Lisa didn't take the power-off command. You can switch it off." :
			    "The Lisa didn't switch itself off. You can switch it off.");
	for (;;)
		;
}

void __init config_BSP(char *command, int len)
{
	/* Quiet everything the boot ROM may have left on. */
	VIA0_REG(VIA_IER) = 0x7f;
	VIA0_REG(VIA_IFR) = 0x7f;
	VIA1_REG(VIA_IER) = 0x7f;
	VIA1_REG(VIA_IFR) = 0x7f;
	LISA_VTMSK_SET = 0;		/* no vertical retrace interrupts */
	/*
	 * The floppy controller's interrupts off and cleared (the boot ROM's
	 * $FE1D46; whatever booted us may have ejected a disk, which leaves
	 * one waiting), and the SCC reset (WR9 $C0: its interrupts off).
	 */
	if (!lisa_fdc_cmd(0x87, 0x88) || !lisa_fdc_cmd(0x85, 0xcc))
		lisa_fdc_late = true;
	(void)LISA_SCC_A_CTL;
	__asm__ __volatile__("nop; nop; nop; nop");
	LISA_SCC_A_CTL = 9;
	__asm__ __volatile__("nop; nop; nop; nop");
	LISA_SCC_A_CTL = 0xc0;
	/* user mode uses context 0 as well: the same one-to-one map */
	LISA_SEG1_CLR = 0;
	LISA_SEG2_CLR = 0;
	lisa_early_traps();

	lisa_screen_console_start();
	pr_info("Apple Lisa 2/10, 68000 without MMU\n");
	if (lisa_fdc_late)
		pr_warn("Lisa: the floppy controller didn't take its commands\n");

	mach_sched_init = lisa_sched_init;
	mach_reset = lisa_reset;
	mach_halt = lisa_halt;
	pm_power_off = lisa_power_off;
}

/* The screen, for the framebuffer driver (macplusfb, built for the Lisa) */
static struct resource lisa_fb_res[] = {
	{
		.start	= LISA_SCREEN_ADDR,
		.end	= LISA_SCREEN_ADDR + LISA_SCREEN_BYTES - 1,
		.flags	= IORESOURCE_MEM,
	},
};

static struct platform_device lisa_fb_device = {
	.name		= "macplusfb",
	.id		= -1,
	.num_resources	= ARRAY_SIZE(lisa_fb_res),
	.resource	= lisa_fb_res,
};

static int __init lisa_platform_init(void)
{
	return platform_device_register(&lisa_fb_device);
}
arch_initcall(lisa_platform_init);

/* The scheduler's clock: jiffies in nanoseconds, a 32x32 multiply. */
unsigned long long notrace sched_clock(void)
{
	return mul_u32_u32(jiffies - INITIAL_JIFFIES, NSEC_PER_SEC / HZ);
}
