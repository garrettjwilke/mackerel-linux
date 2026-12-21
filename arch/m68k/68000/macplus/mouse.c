// SPDX-License-Identifier: GPL-2.0
/*
 * Macintosh Plus mouse.
 *
 * The mouse sends two quadrature signals per axis. X1 and Y1 reach the
 * SCC's DCD inputs (channel A and channel B), X2 and Y2 are VIA port B
 * bits 4 and 5, and the button is port B bit 3 (0 while pressed). Every
 * change of X1 or Y1 is one step; comparing it with X2 or Y2 gives the
 * direction.
 *
 * The SCC interrupts on each DCD change (an external/status interrupt).
 * Its handler runs like an FIQ (see ints.c) and may not call into the
 * kernel, so it only counts steps, here in macplus_mouse_step(): one per
 * change of DCD (as latched, then as it is now), in the direction that DCD
 * and X2/Y2 show together now (see scc_mouse_chan() for MAME quirks). The
 * counts and the button go to the input layer 60 times a second, from the
 * vertical blanking interrupt (VIA CA1), which is on only while the mouse
 * is open.
 *
 * With the desktop, the cursor is ours too (see asm/macplus_cursor.h): at
 * each vertical blank the steps move it, with Nano-X's acceleration, and
 * it's redrawn there unless the server is drawing. The server finds it
 * through /dev/kcursor.
 */
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <asm/macplus.h>
#include <asm/macplus_cursor.h>

#define KCURSOR		IS_ENABLED(CONFIG_INPUT_MOUSEDEV)

#define PB_BUTTON	0x08	/* 0 = pressed */
#define PB_X2		0x10
#define PB_Y2		0x20
#define RR0_DCD		0x08

static struct input_dev *mouse_dev;
/* (the level 2 fast path in ints.c counts steps into these too) */
s16 macplus_mouse_dx, macplus_mouse_dy;	/* steps not yet reported */
static bool mouse_down;
bool macplus_dcd[2];			/* X1 and Y1 as last seen (0 or 1) */
static struct macplus_cursor kcur;
static s16 mouse_speed_rem_x, mouse_speed_rem_y;	/* (percent's fraction) */

/* Nano-X's acceleration: steps beyond thresh count scale times */
static int accel(int d)
{
	int a = d < 0 ? -d : d;

	if (a > kcur.thresh)
		a = kcur.thresh + (a - kcur.thresh) * kcur.scale;
	return d < 0 ? -a : a;
}

/* the pointer's speed, as a percent of the normal (keeps the fraction
 * between reports, so a slow pointer still moves) */
static int speed_scale(int d, s16 *rem)
{
	int speed = kcur.speed > 0 ? kcur.speed : 100;
	int v = d * speed + *rem;
	int q = v / 100;

	*rem = v - q * 100;
	return q;
}

/* the steps move the cursor, which is redrawn unless the server is drawing */
static void kcursor_vbl(int dx, int dy)
{
	struct macplus_cursor *c = &kcur;

	if (!c->on)
		return;
	if (dx || dy) {
		int x = c->x + speed_scale(accel(dx), &mouse_speed_rem_x);
		int y = c->y + speed_scale(accel(dy), &mouse_speed_rem_y);

		c->x = clamp(x, (int)c->minx, (int)c->maxx);
		c->y = clamp(y, (int)c->miny, (int)c->maxy);
	}
	if (c->busy)
		return;
	/* (over a leased window, its part there left to its app: mpc_put) */
	if (!c->drawn || c->x - c->hotx != c->dx || c->y - c->hoty != c->dy) {
		mpc_update(c);
		c->kmoves++;
	}
}

/*
 * From the SCC's handler: channel 0 (A: X1) or 1 (B: Y1), its RR0 as
 * latched by the interrupt and as it is now. Read X2/Y2 straight away, so
 * they go with the DCD read just before.
 */
void macplus_mouse_step(int chan, u8 rr0_latched, u8 rr0_now)
{
	u8 pb = VIA_ORB;
	bool *last = &macplus_dcd[chan ? 1 : 0];
	bool was = rr0_latched & RR0_DCD, now = rr0_now & RR0_DCD;
	int n = (was != *last) + (now != was);
	int dir;

	if (!n)
		return;
	*last = now;
	if (chan == 0) {
		dir = (now == !!(pb & PB_X2)) ? -1 : 1;
		macplus_mouse_dx += n * dir;
	} else {
		dir = (now == !!(pb & PB_Y2)) ? 1 : -1;
		macplus_mouse_dy += n * dir;
	}
}

/*
 * Emulators can give the pointer's position outright, as they do to Mac
 * OS (an "absolute" mouse): Snow (and Infinite Mac, built on it) writes it
 * into Mac OS's MTemp and sets CrsrNew, where Mac OS's cursor code picks it
 * up at each vertical blank; Mini vMac writes RawMouse. Linux leaves the
 * low memory below the kernel (0x1000) alone, and on a real Plus nothing
 * writes these, so a new position there is the emulator's: the cursor
 * goes there, the difference reported as motion. At start they're set as
 * Mac OS sets them (15, 15, the cursor coupled: Snow waits for that before
 * it writes positions). (After ozbenh's pull request #7 on GitHub.)
 */
#define LM_MTEMP_Y	(*(volatile s16 *)0x828)	/* the new position */
#define LM_MTEMP_X	(*(volatile s16 *)0x82A)
#define LM_RAWMOUSE_Y	(*(volatile s16 *)0x82C)	/* the current one */
#define LM_RAWMOUSE_X	(*(volatile s16 *)0x82E)
#define LM_CRSRNEW	(*(volatile u8 *)0x8CE)		/* set: MTemp is new */
#define LM_CRSRCOUPLE	(*(volatile u8 *)0x8CF)		/* the cursor follows the mouse */

static s16 abs_x = 15, abs_y = 15;

static bool vmac_moved(int *dx, int *dy, s16 *v, s16 *h)
{
	s16 x, y;

	if (LM_CRSRNEW) {			/* (Snow's) */
		x = LM_MTEMP_X;
		y = LM_MTEMP_Y;
		LM_CRSRNEW = 0;
		LM_RAWMOUSE_X = x;
		LM_RAWMOUSE_Y = y;
	} else {				/* (Mini vMac's: RawMouse alone) */
		x = LM_RAWMOUSE_X;
		y = LM_RAWMOUSE_Y;
	}
	if (x == abs_x && y == abs_y)
		return false;
	*dx = x - abs_x;
	*dy = y - abs_y;
	abs_x = x;
	abs_y = y;
	*v = y;
	*h = x;
	return true;
}

static void __init abs_mouse_init(void)
{
	LM_MTEMP_X = LM_MTEMP_Y = LM_RAWMOUSE_X = LM_RAWMOUSE_Y = 15;
	abs_x = abs_y = 15;
	LM_CRSRNEW = 0;
	LM_CRSRCOUPLE = 0xff;
}

static bool adb_down;			/* (an ADB mouse's button) */

/* an ADB mouse's move (keyboard.c's, from the VIA interrupt) */
void macplus_mouse_adb(int dx, int dy, bool down)
{
	macplus_mouse_dx += dx;
	macplus_mouse_dy += dy;
	adb_down = down;
}

/* From the VIA interrupt, 60 times a second while the mouse is open. */
void macplus_mouse_vbl(void)
{
	unsigned short sr;
	bool down = macplus_adb ? adb_down : !(VIA_ORB & PB_BUTTON);
	s16 dx, dy, v, h;
	int vdx = 0, vdy = 0;	/* Mini vMac's pointer (vmac_moved) */

	VIA_IFR = VIA_INT_CA1;
	if (!mouse_dev)
		return;
	{
		static u8 poll;			/* (every 4th blank: it was 2.6% of the
						 * machine each one; the moves come by the
						 * SCC's interrupts anyway) */

		if (!(++poll & 3) && !macplus_adb)
#ifdef CONFIG_SERIAL_MACPLUS_SCC
			macplus_scc_mouse_poll();	/* catch a stuck DCD latch */
#else
			(void)0;
#endif
	}
	sr = macplus_hard_irq_save();		/* the SCC handler adds to these */
	dx = macplus_mouse_dx;
	dy = macplus_mouse_dy;
	macplus_mouse_dx = macplus_mouse_dy = 0;
	macplus_hard_irq_restore(sr);

	if (vmac_moved(&vdx, &vdy, &v, &h) && KCURSOR && kcur.on) {
		/* (straight there, not accelerated: kcursor_vbl redraws it) */
		kcur.x = clamp((int)h, (int)kcur.minx, (int)kcur.maxx);
		kcur.y = clamp((int)v, (int)kcur.miny, (int)kcur.maxy);
	}

	if (KCURSOR && kcur.on)
		kcursor_vbl(dx, dy);
	dx += vdx;
	dy += vdy;
	{				/* (the totals a game reads in place: ints.c) */
		macplus_mouse_tot[0] += dx;
		macplus_mouse_tot[1] += dy;
		if (down != (bool)(macplus_mouse_tot[2] & 1)) {	/* (ints.c's quiet blanks
								 * keep it too) */
			macplus_mouse_tot[2] = ((macplus_mouse_tot[2] + 2) & ~1L) | down;
		}
	}
	if (macplus_game_counts())	/* (read there, by the game alone: the input
					 * layer's work each blank -- mousedev, a
					 * read -- some 6% of the machine, spared) */
		return;
	/*
	 * The cursor's moved already (or a full-screen game has the screen, in
	 * game mode, and wants no mouse): tell the server about motion (a
	 * wakeup, five system calls) only every 4th frame, unless the button's
	 * down (a drag) or changing; and when it stops, so the server knows
	 * where it came to rest. No cursor and no game mode -- a game in a
	 * window reading the mouse itself (nug_capture): every frame, or its
	 * paddle moves in jumps -- in game mode too, if it asked for it as
	 * that (MACPLUSFB_GAME 2: the tick half as often, the mouse its own).
	 */
	if ((KCURSOR && kcur.on) || (macplus_game_mode_on() && !macplus_game_mouse())) {
		static s16 held_dx, held_dy;
		static u8 held;

		bool moving = dx || dy;

		dx += held_dx;
		dy += held_dy;
		if (!down && down == mouse_down && moving && ++held < 4) {
			held_dx = dx;
			held_dy = dy;
			return;
		}
		held = 0;
		held_dx = held_dy = 0;
	}
	if (!dx && !dy && down == mouse_down)
		return;
	mouse_down = down;
	input_report_rel(mouse_dev, REL_X, dx);
	input_report_rel(mouse_dev, REL_Y, dy);
	input_report_key(mouse_dev, BTN_LEFT, down);
	input_sync(mouse_dev);
}

static int mouse_open(struct input_dev *dev)
{
	unsigned short sr = macplus_hard_irq_save();

	macplus_mouse_dx = macplus_mouse_dy = 0;
	macplus_hard_irq_restore(sr);
	mouse_down = macplus_adb ? adb_down : !(VIA_ORB & PB_BUTTON);
	if (!macplus_adb)		/* (ADB's: the moves come by the VIA) */
#ifdef CONFIG_SERIAL_MACPLUS_SCC
		macplus_scc_mouse(true, &macplus_dcd[0], &macplus_dcd[1]);
#else
		(void)0;
#endif
	VIA_IFR = VIA_INT_CA1;
	VIA_IER = VIA_IER_SET | VIA_INT_CA1;
	return 0;
}

static void mouse_close(struct input_dev *dev)
{
	VIA_IER = VIA_INT_CA1;
	VIA_IFR = VIA_INT_CA1;
	if (!macplus_adb)
#ifdef CONFIG_SERIAL_MACPLUS_SCC
		macplus_scc_mouse(false, NULL, NULL);
#else
		(void)0;
#endif
}

#if KCURSOR
/*
 * /dev/kcursor: reading it gives the cursor's address. The first to read
 * it is its owner (the server): when the owner closes it (it's gone), the
 * cursor goes too, the screen being the console's again.
 */
static struct file *kcursor_owner;

static ssize_t kcursor_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	struct macplus_cursor *c = &kcur;

	if (n < sizeof(c))
		return -EINVAL;
	if (copy_to_user(buf, &c, sizeof(c)))
		return -EFAULT;
	if (!kcursor_owner)
		kcursor_owner = f;
	return sizeof(c);
}

static int kcursor_release(struct inode *inode, struct file *f)
{
	if (f != kcursor_owner)
		return 0;
	kcursor_owner = NULL;
	kcur.on = 0;
	kcur.screen = NULL;
	kcur.drawn = 0;
	kcur.busy = 0;
	kcur.lx0 = kcur.lx1 = 0;	/* (no lease left behind) */
	return 0;
}

static const struct file_operations kcursor_fops = {
	.owner = THIS_MODULE,
	.read = kcursor_read,
	.release = kcursor_release,
};

static struct miscdevice kcursor_dev = {
	.minor = MACPLUS_MINOR_KCURSOR,
	.name = "kcursor",
	.fops = &kcursor_fops,
};
#endif

static int __init macplus_mouse_init(void)
{
	struct input_dev *dev = input_allocate_device();
	int ret;

	if (!dev)
		return -ENOMEM;
	abs_mouse_init();
	dev->name = "Macintosh Plus mouse";
	dev->phys = "macplus/mouse";
	dev->id.bustype = BUS_HOST;
	dev->open = mouse_open;
	dev->close = mouse_close;
	input_set_capability(dev, EV_REL, REL_X);
	input_set_capability(dev, EV_REL, REL_Y);
	input_set_capability(dev, EV_KEY, BTN_LEFT);
	ret = input_register_device(dev);
	if (ret) {
		input_free_device(dev);
		return ret;
	}
	mouse_dev = dev;
#if KCURSOR
	misc_register(&kcursor_dev);
#endif
	return 0;
}
device_initcall(macplus_mouse_init);
