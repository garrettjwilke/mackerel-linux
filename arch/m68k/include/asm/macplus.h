/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Apple Macintosh Plus (68000, no MMU) hardware definitions.
 *
 * Addresses from Inside Macintosh Vol. III / Guide to the Macintosh Family
 * Hardware. All of these devices are byte-wide.
 */
#ifndef _ASM_M68K_MACPLUS_H
#define _ASM_M68K_MACPLUS_H

#include <linux/types.h>

#define MACPLUS_REG8(a)		(*(volatile u8 *)(a))

/* ROM */
#define MACPLUS_ROM_BASE	0x400000

/* Screen: 512 x 342, 1 bit per pixel, 64 bytes per row, at RAM top - 0x5900 */
#define MACPLUS_SCREEN_W	512
#define MACPLUS_SCREEN_H	342
#define MACPLUS_SCREEN_STRIDE	64
/* The misc devices' minors: fixed (none Linux has taken), the same every
 * boot, so a root without devtmpfs could carry their /dev nodes; the
 * floppies' are fd0's + the drive */
#define MACPLUS_MINOR_HD0	246
#define MACPLUS_MINOR_FD0	247	/* (and fd1, 248) */
#define MACPLUS_MINOR_SOUND	249
#define MACPLUS_MINOR_KCURSOR	250

#define MACPLUS_SCREEN_OFFSET	0x5900
#define MACPLUS_SCREEN_BYTES	(MACPLUS_SCREEN_STRIDE * MACPLUS_SCREEN_H)
#ifndef __ASSEMBLY__
#include <linux/ioctl.h>

struct machd_info {
	__u32 base_block;	/* HFS partition start LBA (e.g. 96 on SCSI, 0 on HD20) */
	__u32 hfs_blocks;	/* HFS partition length in 512-byte blocks */
	__u32 total_blocks;	/* Full disk capacity in 512-byte blocks */
	__s32 scsi_id;		/* SCSI target ID (0..6) or -1 */
	__u32 ro;		/* 1 if write-protected, 0 if read/write */
};

#define MACHD_GET_INFO	_IOR('M', 0x20, struct machd_info)
#define MACHD_SET_RAW	_IOW('M', 0x21, int)

extern unsigned long macplus_memtop;	/* (head.S: the ROM's MemTop -- 4 MB, 2, ...) */
#endif
#define MACPLUS_SCREEN_ADDR	(macplus_memtop - MACPLUS_SCREEN_OFFSET)

/*
 * VIA (Rockwell/Synertek 6522). Registers live on the upper data byte,
 * 0x200 apart.
 */
#define VIA_BASE		0xEFE1FE
#define VIA_REG(n)		MACPLUS_REG8(VIA_BASE + ((n) << 9))
#define VIA_ORB			VIA_REG(0)
#define VIA_DDRB		VIA_REG(2)
#define VIA_DDRA		VIA_REG(3)
#define VIA_T1CL		VIA_REG(4)
#define VIA_T1CH		VIA_REG(5)
#define VIA_T1LL		VIA_REG(6)
#define VIA_T1LH		VIA_REG(7)
#define VIA_T2CL		VIA_REG(8)
#define VIA_T2CH		VIA_REG(9)
#define VIA_SR			VIA_REG(10)
#define VIA_ACR			VIA_REG(11)
#define VIA_PCR			VIA_REG(12)
#define VIA_IFR			VIA_REG(13)
#define VIA_IER			VIA_REG(14)
#define VIA_ORA			VIA_REG(15)	/* port A, no handshake */

#define VIA_INT_CA2		0x01	/* one-second interrupt (RTC) */
#define VIA_INT_CA1		0x02	/* vertical blanking */
#define VIA_INT_SR		0x04	/* keyboard shift register */
#define VIA_INT_CB2		0x08
#define VIA_INT_CB1		0x10
#define VIA_INT_T2		0x20
#define VIA_INT_T1		0x40
#define VIA_INT_ANY		0x80
#define VIA_IER_SET		0x80

#define VIA_CLOCK_HZ		783360UL	/* E clock: 7.8336 MHz / 10 */

/*
 * SCC (Zilog 8530). Separate read and write address ranges.
 * Channel A is the modem port, channel B the printer port.
 */
#define SCC_RD_BASE		0x9FFFF8
#define SCC_WR_BASE		0xBFFFF9
#define SCC_B_CTL		0
#define SCC_A_CTL		2
#define SCC_B_DATA		4
#define SCC_A_DATA		6
#define SCC_RD(off)		MACPLUS_REG8(SCC_RD_BASE + (off))
#define SCC_WR(off)		MACPLUS_REG8(SCC_WR_BASE + (off))

/*
 * IWM floppy controller: a state machine, not registers. Touching base +
 * n * 0x200 (n = 0..15) switches line n/2 off (n even) or on (n odd). Data
 * is on the low byte. The drive's SEL line is VIA port A bit 5.
 */
#define IWM_BASE		0xDFE1FF
#define IWM_REG(n)		MACPLUS_REG8(IWM_BASE + ((n) << 9))
#define VIA_PA_HEADSEL		0x20
/* VIA port A bit 6: the screen shown -- 1 the main buffer (RAM top -
 * 0x5900), 0 the alternate (RAM top - 0xD900: kept out of Linux's RAM,
 * CONFIG_RAMSIZE, for a game's page flipping: macplusfb's ioctls) */
#define VIA_PA_PAGE2		0x40
#define MACPLUS_ALT_SCREEN	(macplus_memtop - 0xD900)

/* RTxC on both channels (C3.7M). MAME models it as 3.9168 MHz. */
#define SCC_PCLK_HZ		3672000UL

/*
 * Interrupt levels (68000 autovectors). The VIA drives IPL0, the SCC IPL1
 * and the programmer's switch IPL2, so level 3 means VIA + SCC together
 * and levels 4-7 mean the switch is pressed.
 */
#define IRQ_MACPLUS_VIA		1
#define IRQ_MACPLUS_SCC		2
#define IRQ_MACPLUS_NMI		4

#ifndef __ASSEMBLY__
void macplus_scc_early_init(unsigned int baud);
extern unsigned int macplus_scc_tc, macplus_scc_ticks;
extern int macplus_boot_scsi;
extern u32 macplus_root_off;		/* (config.c: the root on /dev/hd0's byte, or 0) */
void macplus_scc_putc(char c);
int macplus_scc_getc_poll(void);
void macplus_screen_console_start(void);
void macplus_screen_console_stop(void);
void macplus_screen_message(const char *msg);	/* halted: alone on the screen */
void macplus_boot_cmdline(char *cmd, int size);
/* Mouse (mouse.c): steps counted by the SCC's handler, reported at VBL. */
void macplus_mouse_step(int chan, u8 rr0_latched, u8 rr0_now);
void macplus_mouse_vbl(void);
void macplus_prof_sample(void);
void macplus_scc_mouse(bool on, bool *dcd_a, bool *dcd_b);
void macplus_scc_mouse_poll(void);	/* DCD interrupts on/off */
/* For code that must mask interrupts for longer than one tick. */
unsigned int macplus_tick_mark(void);
void macplus_tick_catchup(unsigned int mark, unsigned long via_ticks);
void macplus_kbd_interrupt(void);
void macplus_kbd_t2(void);
/* ADB (the SE, the Classic: keyboard.c's): not the Plus's keyboard and mouse */
extern int macplus_adb;
void macplus_adb_interrupt(void);
void macplus_adb_poll(void);		/* (from the tick and the blank: a Talk, if idle) */
void macplus_mouse_adb(int dx, int dy, bool down);	/* (mouse.c: an ADB mouse's move) */
extern bool (*macplus_scc_fast_irq)(void);	/* level 2, at IPL 7: true for a kick */
extern void (*macplus_scc_kick)(void);		/* deferred work, irq context */
/* f called at each vertical blank (while the mouse is open: the desktop),
 * irq context; two at most */
void macplus_vbl_add(void (*f)(void));
void macplus_sound_vbl(void);		/* sound.c: the next frame's samples */
void macplus_sound_vbl_end(void);	/* (and, after the rest, its first words) */
void macplus_sound_tick(void);		/* (and more of them, from the timer tick) */
u32 macplus_via_clock(void);		/* VIA ticks, in the VIA's interrupt */
void macplus_vbl_del(void (*f)(void));
void macplus_game_mode(int on);		/* config.c: the tick half as often, or not */
int macplus_game_mode_on(void);		/* (and whether it is) */
int macplus_game_mouse(void);		/* (on as 2: the game reads the mouse) */
int macplus_game_counts(void);		/* (3: from macplus_mouse_tot only) */
extern long macplus_mouse_tot[3];	/* (ints.c: x, y, the button) */

/* Really mask everything, the SCC included (see irqflags.h). */
static inline unsigned short macplus_hard_irq_save(void)
{
	unsigned short sr;

	asm volatile ("movew %%sr,%0\n\toriw #0x0700,%%sr" : "=d" (sr) : : "memory");
	return sr;
}

static inline void macplus_hard_irq_restore(unsigned short sr)
{
	asm volatile ("movew %0,%%sr" : : "d" (sr) : "memory");
}
#endif

#endif /* _ASM_M68K_MACPLUS_H */
