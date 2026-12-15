/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Apple Lisa 2/10 (68000, its MMU left as the boot ROM set it) hardware.
 *
 * With the boot ROM's mapping, RAM is at 0 (2 MB) and the I/O space at
 * 0xFC0000. From the Lisa Hardware Reference Manual and MAME's lisa.cpp.
 */
#ifndef _ASM_M68K_LISA_H
#define _ASM_M68K_LISA_H

#include <linux/types.h>

#define LISA_REG8(a)		(*(volatile u8 *)(a))
#define LISA_REG16(a)		(*(volatile u16 *)(a))

#define LISA_ROM_BASE		0xFE0000

/* Screen: 720 x 364, 1 bit per pixel (1 black), 90 bytes a row: the last
 * 32 KB of the 2 MB, where the boot ROM puts it (video base register 0x3F) */
#define LISA_SCREEN_ADDR	0x1F8000
#define LISA_SCREEN_W		720
#define LISA_SCREEN_H		364
#define LISA_SCREEN_STRIDE	90
#define LISA_SCREEN_BYTES	(LISA_SCREEN_STRIDE * LISA_SCREEN_H)
#define LISA_VIDEO_BASE		LISA_REG8(0xFCE800)	/* screen address >> 15 */

/*
 * Control latches: any access to the address sets or clears the line.
 * VTMSK: the vertical retrace interrupt (level 1) off (set) or on (clear).
 * SEG1/SEG2: the MMU context user mode uses (supervisor mode always uses
 * context 0, the one the boot ROM set up).
 */
#define LISA_VTMSK_SET		LISA_REG16(0xFCE018)
#define LISA_VTMSK_CLR		LISA_REG16(0xFCE01A)
#define LISA_SEG1_CLR		LISA_REG16(0xFCE008)
#define LISA_SEG2_CLR		LISA_REG16(0xFCE00C)

/*
 * VIA 1 (6522): the keyboard/mouse/clock COPS on port A, the floppy
 * controller's interrupt on PB4; interrupts on level 2. Registers on odd
 * bytes, 2 apart.
 */
#define VIA0_BASE		0xFCDD81
#define VIA0_REG(n)		LISA_REG8(VIA0_BASE + ((n) << 1))

/*
 * VIA 2 (6522): the parallel port (ProFile); its timer 1 is the system
 * tick. Interrupts on level 1, shared with the floppy controller and the
 * vertical retrace. Registers 8 apart.
 */
#define VIA1_BASE		0xFCD901
#define VIA1_REG(n)		LISA_REG8(VIA1_BASE + ((n) << 3))

/* 6522 register numbers and interrupt bits */
#define VIA_ORB		0
#define VIA_ORA		1
#define VIA_DDRB	2
#define VIA_DDRA	3
#define VIA_T1CL	4
#define VIA_T1CH	5
#define VIA_T1LL	6
#define VIA_T1LH	7
#define VIA_T2CL	8
#define VIA_T2CH	9
#define VIA_SR		10
#define VIA_ACR		11
#define VIA_PCR		12
#define VIA_IFR		13
#define VIA_IER		14
#define VIA_ORA_NH	15

#define VIA_INT_CA2	0x01
#define VIA_INT_CA1	0x02
#define VIA_INT_SR	0x04
#define VIA_INT_CB2	0x08
#define VIA_INT_CB1	0x10
#define VIA_INT_T2	0x20
#define VIA_INT_T1	0x40
#define VIA_IER_SET	0x80

/* The 2/10's VIAs run at 20.37504 MHz / 16 */
#define LISA_VIA_HZ		1273440UL

/* SCC (Z8530): one address range for reading and writing (scc.c) */
#define LISA_SCC_B_CTL		LISA_REG8(0xFCD241)
#define LISA_SCC_A_CTL		LISA_REG8(0xFCD243)
#define LISA_SCC_B_DATA		LISA_REG8(0xFCD245)
#define LISA_SCC_A_DATA		LISA_REG8(0xFCD247)

/*
 * The floppy controller (the I/O board's 6504): its shared memory, odd
 * bytes. Commands go in the "go byte" (0), with a parameter in the
 * function byte (2); it reads 0 when they're taken. $86/$87 enable/disable
 * its interrupts (mask $88: both drives), $85 clears them ($CC). Its
 * interrupt (FDIR) is on level 1, and shows on VIA 1's PB4.
 */
#define LISA_FDC(o)		LISA_REG8(0xFCC001 + 2 * (o))
#define LISA_FDC_GO		0
#define LISA_FDC_FUNC		1
#define LISA_FDIR		0x10	/* VIA0 port B */

/* Interrupt levels (autovectored) */
#define IRQ_LISA_IO		1	/* VIA 2 (the tick), floppy, retrace */
#define IRQ_LISA_KBD		2	/* VIA 1: the COPS */
#define IRQ_LISA_SCC		6
#define IRQ_LISA_NMI		7

#ifndef __ASSEMBLY__
void lisa_screen_console_start(void);
void lisa_boot_status(const char *msg, int eighths);	/* (no printk: early.c) */
void lisa_screen_console_stop(void);
void lisa_screen_message(const char *msg);
void lisa_early_traps(void);
int lisa_cops_cmd(u8 cmd);	/* config.c: through the ROM's COPSCMD; 0 if taken */

/*
 * The serial driver's handler (scc.c) runs like
 * an FIQ, as on the Plus: local_irq_disable() goes only to IPL 5
 * (irqflags.h), so the SCC's level 6 gets in. It must not call into the
 * kernel; what it leaves (tty pushes, wakeups) is done by lisa_scc_kick().
 */
extern bool (*lisa_scc_fast_irq)(void);	/* level 6, at IPL 7: true for a kick */
extern void (*lisa_scc_kick)(void);	/* deferred work, irq context */

/* The level 6 vector's fast path (ints.c): each channel's receive ring, as
 * scc.c keeps it: &head, &tail, the bytes, their flags, &(its count of
 * bytes), and whether the channel's open. [0] channel A. */
#define LISA_SCC_RXQ_LONGS	6
#define LISA_SCC_RXQ_RING	512
#define LISA_SCC_RXQ_BATCH	64
extern unsigned long lisa_scc_rxq[2][LISA_SCC_RXQ_LONGS];

/* Really mask everything, the SCC included. */
static inline unsigned short lisa_hard_irq_save(void)
{
	unsigned short sr;

	asm volatile ("movew %%sr,%0\n\toriw #0x0700,%%sr" : "=d" (sr) : : "memory");
	return sr;
}

static inline void lisa_hard_irq_restore(unsigned short sr)
{
	asm volatile ("movew %0,%%sr" : : "d" (sr) : "memory");
}
#endif

#endif /* _ASM_M68K_LISA_H */
