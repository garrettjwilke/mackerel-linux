// SPDX-License-Identifier: GPL-2.0
/*
 * Lisa screen console: kernel messages on the Lisa's screen, in the Mac's
 * 6x11 font (120 columns, 33 rows), from the first printk until the
 * framebuffer console takes over (macplusfb calls lisa_screen_console_stop).
 */
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/console.h>
#include <linux/font.h>
#include <linux/string.h>
#include <asm/lisa.h>

#if !IS_ENABLED(CONFIG_FONT_6x11)
/* (no framebuffer console to bring the font in: take it ourselves) */
#include "../../../../lib/fonts/font_6x11.c"
#endif

#include "../macplus/nugget_logo.h"	/* made from asciilogo.txt by mklogo.py */

#define FW		6
#define FH		11
#define SCR_COLS	(LISA_SCREEN_W / FW)
#define SCR_ROWS	(LISA_SCREEN_H / FH)
#define SCR_LINE	(FH * LISA_SCREEN_STRIDE)	/* bytes a text row */

static int scr_row, scr_col;

static u8 *scr_fb(void)
{
	return (u8 *)LISA_SCREEN_ADDR;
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
	const u8 *glyph = (const u8 *)font_vga_6x11.data + FH * (u8)c;
	int x = scr_col * FW, y;
	/* (volatile: one byte at a time; gcc would merge the two reads into
	 * a word read, an address error when p is odd) */
	volatile u8 *p = scr_fb() + scr_row * SCR_LINE + x / 8;
	unsigned int shift = 10 - x % 8;	/* 6 pixels, MSB first, in a 16-bit window */
	u16 mask = (u16)(0x3f << shift);

	for (y = 0; y < FH; y++, p += LISA_SCREEN_STRIDE) {
		u16 bits = (u16)((glyph[y] >> 2) << shift);
		u16 w = (p[0] << 8 | p[1]) & ~mask;

		w |= bits & mask;
		p[0] = w >> 8;
		p[1] = w;
	}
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

static struct console lisa_screen_console = {
	.name	= "lisascr",
	.write	= scr_write,
	.flags	= CON_PRINTBUFFER | CON_ENABLED,
	.index	= -1,
};

#ifdef CONFIG_PRINTK
void __init lisa_screen_console_start(void)
{
	memset(scr_fb(), 0, LISA_SCREEN_BYTES);	/* white */
	scr_write(NULL, nugget_logo, sizeof(nugget_logo) - 1);
	scr_newline();
	register_console(&lisa_screen_console);
}
#else
/*
 * No printk (lisa_defconfig): no messages to show. The loader's screen
 * (lisa/stage2.c: the penguin, the name, a bar and a line) stays, and
 * what the kernel's doing goes on its line, the bar filling in eighths --
 * until the framebuffer console takes the screen at the first text a
 * program writes (FRAMEBUFFER_CONSOLE_DEFERRED_TAKEOVER; macplusfb blacks
 * it then). The same places as the loader's, and its letters: the 6x11
 * font, doubled across, each in 16 pixels.
 */
#define ST_BAR_Y	234
#define ST_BAR_H	10
#define ST_BAR_X0	15		/* in bytes */
#define ST_BAR_X1	75
#define ST_MSG_Y	258

static void __init st_hline(int y, int x0, int x1, u8 v)
{
	volatile u8 *p = scr_fb() + y * LISA_SCREEN_STRIDE;

	for (; x0 < x1; x0++)
		p[x0] = v;
}

static u16 __init st_doubled(u8 b)
{
	u16 r = 0;
	int i;

	for (i = 0; i < 8; i++)
		if (b & (0x80 >> i))
			r |= 0xC000 >> (2 * i);
	return r;
}

void __init lisa_boot_status(const char *msg, int eighths)
{
	int len = strlen(msg), x = (LISA_SCREEN_STRIDE - 2 * len) / 2, y, i;
	int n = (ST_BAR_X1 - ST_BAR_X0) * eighths / 8;

	for (y = ST_BAR_Y; y < ST_BAR_Y + ST_BAR_H; y++) {
		st_hline(y, ST_BAR_X0, ST_BAR_X0 + n, 0xff);
		st_hline(y, ST_BAR_X0 + n, ST_BAR_X1, 0);
	}
	for (y = ST_MSG_Y - 2; y < ST_MSG_Y + 13; y++)
		st_hline(y, 0, LISA_SCREEN_STRIDE, 0);
	for (i = 0; i < len && x >= 0; i++, x += 2) {
		const u8 *g = (const u8 *)font_vga_6x11.data + FH * (u8)msg[i];

		for (y = 0; y < FH; y++) {
			u16 w = st_doubled(g[y]) >> 2;
			volatile u8 *p = scr_fb() + (ST_MSG_Y + y) * LISA_SCREEN_STRIDE + x;

			p[0] = w >> 8;
			p[1] = w;
		}
	}
}

void __init lisa_screen_console_start(void)
{
	lisa_boot_status("STARTING LINUX", 1);
}

/* (the kernel's steps, as they come) */
static int __init lisa_status_devices(void)
{
	lisa_boot_status("STARTING THE DEVICES", 4);
	return 0;
}
subsys_initcall(lisa_status_devices);

static int __init lisa_status_system(void)
{
	lisa_boot_status("STARTING THE SYSTEM", 7);
	return 0;
}
late_initcall_sync(lisa_status_system);
#endif

/* Called by the framebuffer driver just before fbcon takes the screen. */
void lisa_screen_console_stop(void)
{
	if (console_is_registered(&lisa_screen_console))
		unregister_console(&lisa_screen_console);
}

/* A message alone in the middle of a white screen (halted). */
void lisa_screen_message(const char *msg)
{
	int n = strlen(msg);

	memset(scr_fb(), 0, LISA_SCREEN_BYTES);
	scr_row = SCR_ROWS / 2 - 1;
	scr_col = n < SCR_COLS ? (SCR_COLS - n) / 2 : 0;
	while (*msg)
		scr_putc(*msg++);
}
