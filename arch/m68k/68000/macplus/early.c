// SPDX-License-Identifier: GPL-2.0
/*
 * Mac Plus low-level I/O: polled SCC channel A (modem port) and a screen
 * marker for bring-up without a serial cable.
 */
#include <linux/kernel.h>
#include <linux/init.h>
#include <asm/macplus.h>

/* The 8530 needs a few PCLK cycles between accesses; the 68000 is slow
 * enough that one nop is plenty, but keep it explicit. */
static inline void scc_delay(void)
{
#ifdef CONFIG_MACPLUS_RADIUS16
	/* Bus-paced delay via motherboard VIA read (>1.1 us for 8530 PCLK recovery) */
	(void)VIA_IFR;
#else
	__asm__ __volatile__("nop");
#endif
}

static void scc_a_write(u8 reg, u8 val)
{
	if (reg) {
		SCC_WR(SCC_A_CTL) = reg;
		scc_delay();
	}
	SCC_WR(SCC_A_CTL) = val;
	scc_delay();
}

static void scc_b_write(u8 reg, u8 val)
{
	if (reg) {
		SCC_WR(SCC_B_CTL) = reg;
		scc_delay();
	}
	SCC_WR(SCC_B_CTL) = val;
	scc_delay();
}

static u8 scc_a_rr0(void)
{
	u8 v = SCC_RD(SCC_A_CTL);

	scc_delay();
	return v;
}

/* Baud rate generator time constant for x16 clock mode. */
static unsigned int scc_tc(unsigned int baud)
{
	int tc = (int)((SCC_PCLK_HZ + 16 * baud) / (32 * baud)) - 2;

	return tc < 0 ? 0 : tc;
}

/* The 9600-baud time constant: 10 on a Plus, 11 in MAME (scc_measure) */
unsigned int macplus_scc_tc = 10;
unsigned int macplus_scc_ticks;

static int scc_tbe_wait(void)
{
	int n = 20000;

	while (!(scc_a_rr0() & 0x04))	/* Tx buffer empty */
		if (!--n)
			return 0;
	return 1;
}

/*
 * MAME clocks the SCC at 3.9168 MHz, a Plus at 3.672 (about 7% slower).
 * Time the second of two carriage returns (from when the first moves into
 * the shift register to when the second does) with VIA timer 2: 718 ticks
 * in MAME. Anything else (a Plus, or an emulator that sends at once, or
 * never) keeps 10.
 */
static void __init scc_measure(void)
{
	unsigned int hi, lo, t;

	if (!scc_tbe_wait())
		return;
	SCC_WR(SCC_A_DATA) = '\r';
	scc_delay();
	if (!scc_tbe_wait())
		return;
	VIA_ACR &= ~0x20;		/* T2 one-shot, counting E clocks */
	VIA_T2CL = 0xff;
	VIA_T2CH = 0xff;		/* starts it */
	SCC_WR(SCC_A_DATA) = '\r';
	scc_delay();
	if (!scc_tbe_wait())
		return;
	do {
		hi = VIA_T2CH;
		lo = VIA_T2CL;
	} while (hi != VIA_T2CH);
	t = 0xffff - (hi << 8 | lo);
	macplus_scc_ticks = t;
	if (t > 698 && t < 738)
		macplus_scc_tc = 11;
}

void macplus_scc_early_init(unsigned int baud)
{
	unsigned int tc = baud ? scc_tc(baud) : 10;

	(void)scc_a_rr0();		/* sync the register pointer */
	scc_a_write(9, 0xC0);		/* force hardware reset, both channels */
	scc_delay(); scc_delay(); scc_delay(); scc_delay();

	/* Channel B: keep quiet (its DCD line is the mouse Y axis). */
	scc_b_write(1, 0x00);
	scc_b_write(15, 0x00);

	scc_a_write(4, 0x44);		/* x16 clock, 1 stop bit, no parity */
	scc_a_write(3, 0xC0);		/* Rx 8 bits, disabled */
	scc_a_write(5, 0xE2);		/* DTR, Tx 8 bits, RTS, Tx disabled */
	scc_a_write(10, 0x00);		/* NRZ */
	scc_a_write(11, 0x50);		/* Rx and Tx clock from the BRG */
	scc_a_write(14, 0x00);		/* BRG off, source RTxC (3.672 MHz) */
	scc_a_write(12, tc & 0xff);
	scc_a_write(13, (tc >> 8) & 0xff);
	scc_a_write(14, 0x01);		/* BRG on */
	scc_a_write(3, 0xC1);		/* Rx enable */
	scc_a_write(5, 0xEA);		/* Tx enable */
	scc_a_write(1, 0x00);		/* no interrupts yet */
	scc_a_write(15, 0x00);		/* no external/status interrupts */
	scc_a_write(0, 0x10);		/* reset ext/status, twice */
	scc_a_write(0, 0x10);
	if (baud)
		return;
	scc_measure();
	if (macplus_scc_tc != 10) {
		scc_a_write(14, 0x00);
		scc_a_write(12, macplus_scc_tc);
		scc_a_write(14, 0x01);
	}
}

void macplus_scc_putc(char c)
{
	if (c == '\n')
		macplus_scc_putc('\r');
	while (!(scc_a_rr0() & 0x04))	/* Tx buffer empty */
		;
	SCC_WR(SCC_A_DATA) = c;
	scc_delay();
}

int macplus_scc_getc_poll(void)
{
	if (!(scc_a_rr0() & 0x01))	/* Rx character available */
		return -1;
	return SCC_RD(SCC_A_DATA);
}

/*
 * Early screen console: kernel messages on the Plus screen from the first
 * printk until the framebuffer console takes over (~20 s later on a Plus).
 * Without it, a real Plus shows nothing but the loader's screen in that
 * time, and an early crash is only visible on the serial port.
 *
 * Not a boot console: those are dropped as soon as the dummy tty console
 * registers, long before fbcon is up. macplusfb unregisters it instead.
 */
#include <linux/console.h>
#include <linux/font.h>
#include <linux/string.h>

#include "nugget_logo.h"	/* made from asciilogo.txt by mklogo.py */

#define SCR_COLS	(MACPLUS_SCREEN_W / 6)
#define SCR_ROWS	(MACPLUS_SCREEN_H / 11)
#define SCR_LINE	(11 * MACPLUS_SCREEN_STRIDE)	/* bytes per text row */

static int scr_row, scr_col;

static u8 *scr_fb(void)
{
	return (u8 *)MACPLUS_SCREEN_ADDR;
}

static void scr_newline(void)
{
	u8 *fb = scr_fb();

	scr_col = 0;
	if (++scr_row < SCR_ROWS)
		return;
	memmove(fb, fb + SCR_LINE, (SCR_ROWS - 1) * SCR_LINE);
	memset(fb + (SCR_ROWS - 1) * SCR_LINE, 0, SCR_LINE);
	scr_row = SCR_ROWS - 1;
}

static void scr_putc(char c)
{
#ifdef CONFIG_FONT_6x11	/* (none in DOOM's kernel: no console, nothing to write) */
	const u8 *glyph = (const u8 *)font_vga_6x11.data + 11 * (u8)c;
	int x = scr_col * 6, y;
	u8 *p = scr_fb() + scr_row * SCR_LINE + x / 8;
	unsigned int shift = 10 - x % 8;	/* 6 pixels, MSB first, in a 16-bit window */
	u16 mask = (u16)(0x3f << shift);
	for (y = 0; y < 11; y++, p += MACPLUS_SCREEN_STRIDE) {
		u16 bits = (u16)((glyph[y] >> 2) << shift);
		u16 w = (p[0] << 8 | p[1]) & ~mask;

		w |= bits & mask;
		p[0] = w >> 8;
		p[1] = w;
	}
#endif
	if (++scr_col == SCR_COLS)
		scr_newline();
}

static void scr_write(struct console *co, const char *s, unsigned int n)
{
	while (n--) {
		char c = *s++;

		if (c == '\n')
			scr_newline();
		else if (c != '\r')
			scr_putc(c);
	}
}

static struct console macplus_screen_console = {
	.name	= "macplusscr",
	.write	= scr_write,
	.flags	= CON_PRINTBUFFER | CON_ENABLED,
	.index	= -1,
};

static bool scr_active;


#ifdef CONFIG_MACPLUS_BOOTLOG
void __init macplus_screen_console_start(void)
{
	scr_active = true;
	memset(scr_fb(), 0, MACPLUS_SCREEN_BYTES);	/* white */
#ifndef CONFIG_MACPLUS_RADIUS16
	/* The Nugget Linux banner first, then the log replayed below it. */
	scr_write(NULL, nugget_logo, sizeof(nugget_logo) - 1);
	scr_newline();
#endif
	register_console(&macplus_screen_console);
}
#else
/*
 * As the Lisa's boot looks (no messages on the screen: "quiet", they're
 * kept for dmesg; a warning still shows): the loader's screen (floppy/stage2.c:
 * the penguin, the name, a bar and a line) stays, and what the kernel's
 * doing goes on its line, the bar filling in eighths -- until the
 * framebuffer console takes the screen at the first text a program writes
 * (FRAMEBUFFER_CONSOLE_DEFERRED_TAKEOVER, "quiet": macplus_boot_cmdline).
 * The same places as the loader's, and its letters: the 6x11 font, each in
 * 8 pixels.
 */
#define ST_BAR_Y	220
#define ST_BAR_H	10
#define ST_BAR_X0	11		/* in bytes */
#define ST_BAR_X1	53
#define ST_MSG_Y	242

static void __init st_hline(int y, int x0, int x1, u8 v)
{
	u8 *p = scr_fb() + y * MACPLUS_SCREEN_STRIDE;

	for (; x0 < x1; x0++)
		p[x0] = v;
}

static void __init macplus_boot_status(const char *msg, int eighths)
{
	int y, n = (ST_BAR_X1 - ST_BAR_X0) * eighths / 8;
#ifdef CONFIG_FONT_6x11
	int len = strlen(msg), x = (MACPLUS_SCREEN_STRIDE - len) / 2, i;
#endif

	for (y = ST_BAR_Y; y < ST_BAR_Y + ST_BAR_H; y++) {
		st_hline(y, ST_BAR_X0, ST_BAR_X0 + n, 0xff);
		st_hline(y, ST_BAR_X0 + n, ST_BAR_X1, 0);
	}
#ifdef CONFIG_FONT_6x11	/* (no font, DOOM's kernel: the loader's line stays) */
	for (y = ST_MSG_Y - 2; y < ST_MSG_Y + 13; y++)
		st_hline(y, 0, MACPLUS_SCREEN_STRIDE, 0);
	for (i = 0; i < len && x >= 0; i++, x++) {
		const u8 *g = (const u8 *)font_vga_6x11.data + 11 * (u8)msg[i];

		for (y = 0; y < 11; y++)
			scr_fb()[(ST_MSG_Y + y) * MACPLUS_SCREEN_STRIDE + x] = g[y] >> 1;
	}
#endif
}

void __init macplus_screen_console_start(void)
{
	macplus_boot_status("STARTING LINUX", 1);
}

/* (the kernel's steps, as they come) */
static int __init macplus_status_devices(void)
{
	macplus_boot_status("STARTING THE DEVICES", 4);
	return 0;
}
subsys_initcall(macplus_status_devices);

static int __init macplus_status_system(void)
{
	macplus_boot_status("STARTING THE SYSTEM", 7);
	return 0;
}
late_initcall_sync(macplus_status_system);
#endif

/*
 * A message alone in the middle of a white screen, in the boot console's
 * font: the last thing shown when the system halts (the Plus can't switch
 * itself off: "You can now switch off your Macintosh.").
 */
void macplus_screen_message(const char *msg)
{
	int n = strlen(msg);

	memset(scr_fb(), 0, MACPLUS_SCREEN_BYTES);
	scr_row = SCR_ROWS / 2 - 1;
	scr_col = n < SCR_COLS ? (SCR_COLS - n) / 2 : 0;
	while (*msg)
		scr_putc(*msg++);
}

/* Called by macplusfb just before fbcon takes the screen. */
void macplus_screen_console_stop(void)
{
	scr_active = false;
	if (console_is_registered(&macplus_screen_console))
		unregister_console(&macplus_screen_console);
}

