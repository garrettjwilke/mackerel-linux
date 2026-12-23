// SPDX-License-Identifier: GPL-2.0
/*
 * Framebuffer for the Apple Macintosh Plus built-in screen:
 * 512 x 342, 1 bit per pixel (1 = black), 64 bytes per row, in main RAM
 * just below the top of memory. The video hardware scans it continuously,
 * so all we do is describe it. The Lisa's (CONFIG_LISA) is the same kind:
 * 720 x 364, 90 bytes a row.
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#ifdef CONFIG_LISA
#include <asm/lisa.h>
#define SCR_W		LISA_SCREEN_W
#define SCR_H		LISA_SCREEN_H
#define SCR_STRIDE	LISA_SCREEN_STRIDE
#define SCR_NAME	"Lisa"
#define screen_console_stop	lisa_screen_console_stop
#else
#include <asm/macplus.h>
#define SCR_W		512
#define SCR_H		342
#define SCR_STRIDE	64
#define SCR_NAME	"Mac Plus"
#define screen_console_stop	macplus_screen_console_stop
#endif
#include <linux/fb.h>
#include <linux/init.h>
#include <linux/string.h>
#ifndef CONFIG_LISA
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/sched.h>

/*
 * The Plus's two screens, for a game's page flipping: the main buffer (this
 * framebuffer's) and the alternate, 32 KB below it, out of Linux's RAM
 * (CONFIG_RAMSIZE). A program draws into the one not shown (the Plus has no
 * MMU: at its address), then shows it: it's shown from the next vertical
 * blank, so it waits for that (FBIO_WAITFORVSYNC) before drawing into the
 * other. The desktop shows the main one again when the program's done.
 *
 * Each system call is a millisecond or so of a game's frame, so a flip
 * answers with the blanks so far (MACPLUSFB_VBLS's, the low 31 bits), and
 * MACPLUSFB_WAITVBL waits, if need be, till there's been one since: the
 * page then free in one call, not two.
 */
#define MACPLUSFB_PAGE		_IOW('F', 0x90, int)		/* 0 main, 1 alternate */
#define MACPLUSFB_VBLS		_IOR('F', 0x91, unsigned long)	/* the blanks so far */
#define MACPLUSFB_ALT		_IOR('F', 0x92, unsigned long)	/* the alternate's address */
#define MACPLUSFB_WAITVBL	_IOW('F', 0x93, unsigned long)	/* a blank after that count */
/*
 * Game mode: the system's tick half as often while a game has the whole
 * screen (macplus_game_mode, config.c) -- asked for by the SDK's
 * nug_fullscreen, and over when the process that asked closes the screen
 * (it's done, or it died).
 */
#define MACPLUSFB_GAME		_IOW('F', 0x94, int)		/* 1 on, 0 off */
/*
 * The blanks' count's own address: no MMU, so a program can read it
 * itself (its low 31 bits) -- a wait for a blank by looking at it, no
 * system call and no sleep (each a trip through the scheduler: tens of
 * thousands of cycles), and the wait's time free for its own work.
 */
#define MACPLUSFB_VBLADDR	_IOR('F', 0x95, unsigned long)
/*
 * Where the beam is: the screen's row it's drawing now (0..341; below 0, or
 * from 342, the blank between frames), to some 7 rows (the VIA clock's
 * grain) -- for a game that draws where the beam isn't, so a thing's never
 * seen half moved. The blank's interrupt comes as the last row's done; the
 * frame is 370 rows of 35.2 VIA ticks, 28 of them the blank. (The
 * networking kernels': -ENOTTY without.)
 */
#define MACPLUSFB_BEAM		_IOR('F', 0x96, int)
static pid_t game_tgid;
extern unsigned long macplus_vbls;
extern struct wait_queue_head macplus_vbl_wq;
#ifdef CONFIG_NET
extern u32 macplus_vbl_t;
u32 macplus_via_clock(void);
#endif

static int macplusfb_ioctl(struct fb_info *info, unsigned int cmd, unsigned long arg)
{
	unsigned long n = macplus_vbls, flags;

	switch (cmd) {
	case FBIO_WAITFORVSYNC:		/* (the next blank; a tenth of a second at most) */
		wait_event_interruptible_timeout(macplus_vbl_wq, macplus_vbls != n, HZ / 10 + 1);
		return 0;
	case MACPLUSFB_WAITVBL:		/* (the same, unless one's come since arg) */
		wait_event_interruptible_timeout(macplus_vbl_wq,
						 (macplus_vbls & 0x7fffffff) != arg, HZ / 10 + 1);
		return 0;
	case MACPLUSFB_PAGE:
		local_irq_save(flags);	/* (port A's other bits: the floppy's, the sound's) */
		n = macplus_vbls;	/* (with the switch: no blank between) */
		if (arg)
			VIA_ORA &= ~VIA_PA_PAGE2;
		else
			VIA_ORA |= VIA_PA_PAGE2;
		local_irq_restore(flags);
		return n & 0x7fffffff;	/* (shown from the blank after this one) */
	case MACPLUSFB_VBLS:
		return put_user(n, (unsigned long __user *)arg);
	case MACPLUSFB_GAME:
		game_tgid = arg ? current->tgid : 0;
		macplus_game_mode(arg == 2 || arg == 3 ? arg : arg != 0);	/* (2: a game reading
						 * the mouse; 3: its totals, in place) */
		return 0;
	case MACPLUSFB_VBLADDR:
		return put_user((unsigned long)&macplus_vbls, (unsigned long __user *)arg);
	case MACPLUSFB_ALT:
		return put_user((unsigned long)MACPLUS_ALT_SCREEN, (unsigned long __user *)arg);
#ifdef CONFIG_NET
	case MACPLUSFB_BEAM: {
		u32 e;
		int row;

		local_irq_save(flags);	/* (the clock's own: a wrap not yet seen, counted) */
		e = macplus_via_clock() - macplus_vbl_t;
		local_irq_restore(flags);
		if (e >= 13024)		/* (a blank missed: as far into this frame) */
			e %= 13024;
		row = (int)((e * 1862) >> 16) - 28;	/* (35.2 ticks a row) */
		return put_user(row, (int __user *)arg);
	}
#endif
	}
	return -ENOTTY;
}
#endif

static const struct fb_fix_screeninfo macplusfb_fix = {
	.id		= "macplus",
	.type		= FB_TYPE_PACKED_PIXELS,
	.visual		= FB_VISUAL_MONO01,
	.line_length	= SCR_STRIDE,
	.accel		= FB_ACCEL_NONE,
};

static const struct fb_var_screeninfo macplusfb_var = {
	.xres		= SCR_W,
	.yres		= SCR_H,
	.xres_virtual	= SCR_W,
	.yres_virtual	= SCR_H,
	.bits_per_pixel	= 1,
	.red		= { 0, 1, 0 },
	.green		= { 0, 1, 0 },
	.blue		= { 0, 1, 0 },
	.height		= -1,
	.width		= -1,
	.vmode		= FB_VMODE_NONINTERLACED,
};

static int macplusfb_check_var(struct fb_var_screeninfo *var,
			       struct fb_info *info)
{
	if (var->xres != SCR_W || var->yres != SCR_H || var->bits_per_pixel != 1)
		return -EINVAL;
	*var = info->var;
	return 0;
}

/*
 * mmap of /dev/fb0 (Nano-X). Without an MMU there's nothing to map: the
 * kernel hands out the screen's own address (get_fb_unmapped_area, from
 * FB_PROVIDE_GET_FB_UNMAPPED_AREA), and this only has to agree. The
 * generic sysmem mmap can't, because the screen isn't page aligned.
 */
static int macplusfb_mmap(struct fb_info *info, struct vm_area_struct *vma)
{
	if (vma->vm_start != (unsigned long)info->screen_base + vma->vm_pgoff)
		return -EINVAL;
	return 0;
}

#ifdef CONFIG_FRAMEBUFFER_CONSOLE
/*
 * The console's drawing, for this screen. The generic sys_imageblit draws a
 * 1-bit image onto a 1-bit screen a pixel at a time when it isn't 32-bit
 * aligned -- always, with the 6-pixel font -- and sys_copyarea moves bits
 * with masks and shifts per long. These move bytes: about three times
 * faster text on the console.
 */

/* w bits from s (MSB first, from its bit 0) into the row d from bit 'bit':
 * each a bit of fg where s has a 1, of bg where a 0 (fgm, bgm: 0 or 0xff) */
static void mono_bits(u8 *d, unsigned int bit, const u8 *s, unsigned int w,
		      u8 fgm, u8 bgm)
{
	unsigned int sp = 0;

	if (!bit && fgm == 0xff && !bgm) {	/* the usual: byte aligned, as is */
		for (; w >= 8; w -= 8)
			*d++ = *s++;
		if (w) {
			u8 m = 0xff << (8 - w);

			*d = (*d & ~m) | (*s & m);
		}
		return;
	}
	while (w) {
		unsigned int n = 8 - bit, i = sp >> 3, o = sp & 7;
		u8 v, m;

		if (n > w)
			n = w;
		/* the next n bits of s, at the top of v */
		v = s[i] << o;
		if (o + n > 8)
			v |= s[i + 1] >> (8 - o);
		v = (v & fgm) | (~v & bgm);
		m = (u8)(0xff << (8 - n)) >> bit;
		*d = (*d & ~m) | ((v >> bit) & m);
		d++;
		bit = 0;
		sp += n;
		w -= n;
	}
}

static void macplusfb_imageblit(struct fb_info *info, const struct fb_image *image)
{
	unsigned int y, pitch = (image->width + 7) / 8, bit = image->dx & 7;
	u8 fgm = (image->fg_color & 1) ? 0xff : 0, bgm = (image->bg_color & 1) ? 0xff : 0;
	u8 *d = (u8 *)info->screen_buffer + image->dy * SCR_STRIDE + image->dx / 8;
	const u8 *s = (const u8 *)image->data;

	if (image->depth != 1 || image->dx + image->width > SCR_W ||
	    image->dy + image->height > SCR_H) {
		sys_imageblit(info, image);
		return;
	}
	for (y = 0; y < image->height; y++, d += SCR_STRIDE, s += pitch)
		mono_bits(d, bit, s, image->width, fgm, bgm);
}

/*
 * Whole rows of the screen moved up (to a lower address), n bytes, a
 * multiple of 32: 32 at a time through eight registers (movem), about
 * twice as fast as a long at a time.
 */
static void rows_up(u8 *d, const u8 *s, unsigned int n)
{
	n /= 32;
	asm volatile("1:	movem.l (%1)+,%%d0-%%d6/%%a2\n"
		     "	movem.l %%d0-%%d6/%%a2,(%0)\n"
		     "	lea 32(%0),%0\n"
		     "	subq.l #1,%2\n"
		     "	jne 1b"
		     : "+a" (d), "+a" (s), "+d" (n)
		     :
		     : "d0", "d1", "d2", "d3", "d4", "d5", "d6", "a2", "memory", "cc");
}

static void macplusfb_copyarea(struct fb_info *info, const struct fb_copyarea *a)
{
	u8 *base = info->screen_buffer;
	/* bytes x0 (from bit dx & 7: lm) to xe, and xe's first bits (rm) */
	unsigned int x0 = a->dx / 8, xe = (a->dx + a->width) / 8, y;
	u8 lm = 0xff >> (a->dx & 7), rm = (u8)(0xff << (8 - ((a->dx + a->width) & 7)));

	if (a->dx != a->sx || !a->width || a->dx + a->width > SCR_W ||
	    a->sy + a->height > SCR_H || a->dy + a->height > SCR_H) {
		sys_copyarea(info, a);	/* (moving sideways: not the console's) */
		return;
	}
	/*
	 * Whole rows: in one. The console's (85 columns of 6 pixels) end 2
	 * pixels short of the right edge, on a strip it never draws in (black
	 * from the start), so its rows count as whole too.
	 */
	if (a->dx == 0 && a->width >= SCR_W - 2) {
		unsigned int n = a->height * SCR_STRIDE;

		if (a->dy < a->sy && !(n % 32))
			rows_up(base + a->dy * SCR_STRIDE, base + a->sy * SCR_STRIDE, n);
		else
			memmove(base + a->dy * SCR_STRIDE, base + a->sy * SCR_STRIDE, n);
		return;
	}
	for (y = 0; y < a->height; y++) {
		/* top down when moving up, else bottom up (they may overlap) */
		unsigned int r = a->dy <= a->sy ? y : a->height - 1 - y, i = x0;
		u8 *d = base + (a->dy + r) * SCR_STRIDE, *s = base + (a->sy + r) * SCR_STRIDE, m;

		if (x0 == xe) {		/* all within one byte */
			m = lm & rm;
			d[x0] = (d[x0] & ~m) | (s[x0] & m);
			continue;
		}
		if (lm != 0xff) {
			d[i] = (d[i] & ~lm) | (s[i] & lm);
			i++;
		}
		if (xe > i)
			memmove(d + i, s + i, xe - i);
		if (rm)
			d[xe] = (d[xe] & ~rm) | (s[xe] & rm);
	}
}
#endif /* CONFIG_FRAMEBUFFER_CONSOLE */

#ifdef CONFIG_FRAMEBUFFER_CONSOLE_DEFERRED_TAKEOVER
/*
 * fbcon taking the screen (deferred: at the first text, the loader's
 * screen kept till then): all black first, as the probe did without it
 * (fbcon never draws a strip on the right and a row at the bottom).
 */
static int macplusfb_open(struct fb_info *info, int user)
{
	static bool blacked;

	if (!user && !blacked) {
		blacked = true;
		memset(info->screen_buffer, 0xff, SCR_H * SCR_STRIDE);
	}
	return 0;
}
#endif

#ifndef CONFIG_LISA
static int macplusfb_release(struct fb_info *info, int user)
{
	extern unsigned long macplus_quiet;	/* (ints.c: the blanks only counted -- a game
						 * sets it each frame; one gone leaves none) */

	if (user)
		macplus_quiet = 0;
	if (user && game_tgid && game_tgid == current->tgid) {
		game_tgid = 0;
		macplus_game_mode(0);
	}
	return 0;
}
#endif

static const struct fb_ops macplusfb_ops = {
	.owner		= THIS_MODULE,
	__FB_DEFAULT_SYSMEM_OPS_RDWR,
	.fb_check_var	= macplusfb_check_var,
#ifdef CONFIG_FRAMEBUFFER_CONSOLE_DEFERRED_TAKEOVER
	.fb_open	= macplusfb_open,
#endif
#ifdef CONFIG_FRAMEBUFFER_CONSOLE
	.fb_fillrect	= sys_fillrect,
	.fb_copyarea	= macplusfb_copyarea,
	.fb_imageblit	= macplusfb_imageblit,
#endif
	.fb_mmap	= macplusfb_mmap,
#ifndef CONFIG_LISA
	.fb_ioctl	= macplusfb_ioctl,
	.fb_release	= macplusfb_release,
#endif
};

#ifdef CONFIG_FRAMEBUFFER_CONSOLE
/*
 * fbcon builds each run of characters here before drawing it. fbdev
 * would kmalloc 8 KB; fbcon splits a run to fit, and a whole row (120
 * characters of 6x11: 990 bytes) fits in 1 KB.
 */
static u8 macplusfb_pixmap[1024] __aligned(4);
#endif

static int macplusfb_probe(struct platform_device *pdev)
{
	struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	struct fb_info *info;
	int ret;

	if (!res)
		return -ENODEV;

	info = framebuffer_alloc(0, &pdev->dev);
	if (!info)
		return -ENOMEM;

	info->fix = macplusfb_fix;
	info->fix.smem_start = res->start;
	info->fix.smem_len = resource_size(res);
	info->var = macplusfb_var;
	info->fbops = &macplusfb_ops;
	/*
	 * READS_FAST: the screen is ordinary RAM, so fbcon scrolls by moving
	 * pixels. Without it fbcon redraws all 85x31 characters per new line,
	 * which on a 68000 takes several seconds per line.
	 */
	info->flags = FBINFO_VIRTFB | FBINFO_READS_FAST;
	info->screen_buffer = (void *)res->start;	/* no MMU: physical = virtual */
#ifdef CONFIG_FRAMEBUFFER_CONSOLE
	info->pixmap.addr = macplusfb_pixmap;
	info->pixmap.size = sizeof(macplusfb_pixmap);
	info->pixmap.flags = FB_PIXMAP_SYSTEM;
	info->pixmap.buf_align = 1;	/* (what fbdev sets for its own) */
	info->pixmap.scan_align = 1;
	info->pixmap.access_align = 32;
#endif

	screen_console_stop();	/* fbcon takes the screen from here */
#if defined(CONFIG_FRAMEBUFFER_CONSOLE) && !defined(CONFIG_FRAMEBUFFER_CONSOLE_DEFERRED_TAKEOVER)
	/*
	 * Start from all black: fbcon's text grid (85x31 of 6x11) leaves a
	 * 2-pixel strip on the right and a row at the bottom that it never
	 * draws over, which would otherwise keep the early console's white.
	 */
	memset(info->screen_buffer, 0xff, SCR_H * SCR_STRIDE);
#endif
	ret = register_framebuffer(info);
	if (ret) {
		framebuffer_release(info);
		return ret;
	}
	platform_set_drvdata(pdev, info);
	fb_info(info, SCR_NAME " screen, %dx%d mono at 0x%lx\n",
		SCR_W, SCR_H, info->fix.smem_start);
	return 0;
}

static struct platform_driver macplusfb_driver = {
	.probe	= macplusfb_probe,
	.driver	= {
		.name = "macplusfb",
	},
};
builtin_platform_driver(macplusfb_driver);
