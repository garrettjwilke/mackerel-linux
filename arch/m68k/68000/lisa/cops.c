// SPDX-License-Identifier: GPL-2.0
/*
 * The Lisa's keyboard and mouse through the COPS: the I/O
 * board's microcontroller hands the 68000 a byte at a time on VIA 1's
 * port A, raising CA1 (level 2); reading port A takes it and clears the
 * flag.
 *
 * Its bytes (from LisaEm's cops.c and keyscan.h; MAME runs the real COPS):
 *   key code | 0x80    a key down, without 0x80 up (codes 0x20-0x7F)
 *   0x00 dx dy         the mouse moved (signed bytes)
 *   0x86 / 0x06        the mouse button down / up
 *   0x87 / 0x07        a mouse plugged in / unplugged
 *   0x80 c             a "reset" code: 0xFB the power key, 0xFC the
 *                      clock's timer, 0xFD the keyboard unplugged,
 *                      0xE0-0xEF the clock (five more bytes follow),
 *                      else the keyboard's ID
 *
 * The Lisa keyboard has no Control or Escape. As on the Plus, Command is
 * Ctrl and Option is Alt; Clear (on the keypad) is Escape. The rest of the
 * keypad types what's on its keys: as the main keyboard's keys, since the
 * console's keypad digits follow Num Lock (off: Home, Up, ...), and the
 * Lisa has no Num Lock key. (Its + * / , carry arrows too, but the shell
 * has no line editing to use them.)
 */
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/input.h>
#include <linux/reboot.h>
#include <linux/proc_fs.h>
#include <linux/timekeeping.h>
#include <linux/wait.h>
#include <linux/uaccess.h>
#include <linux/time.h>
#include <asm/lisa.h>

static const u16 lisa_keys[128] = {
	[0x20] = KEY_ESC,	/* Clear */
	[0x21] = KEY_KPMINUS, [0x22] = KEY_KPPLUS,
	[0x23] = KEY_KPASTERISK,
	[0x24] = KEY_7, [0x25] = KEY_8, [0x26] = KEY_9,
	[0x27] = KEY_KPSLASH,
	[0x28] = KEY_4, [0x29] = KEY_5, [0x2a] = KEY_6,
	[0x2b] = KEY_COMMA,
	[0x2c] = KEY_DOT, [0x2d] = KEY_2, [0x2e] = KEY_3,
	[0x2f] = KEY_KPENTER,
	[0x40] = KEY_MINUS, [0x41] = KEY_EQUAL, [0x42] = KEY_BACKSLASH,
	[0x44] = KEY_P, [0x45] = KEY_BACKSPACE,
	[0x46] = KEY_ENTER,	/* Enter, by the space bar */
	[0x48] = KEY_ENTER,	/* Return */
	[0x49] = KEY_0, [0x4c] = KEY_SLASH, [0x4d] = KEY_1,
	[0x4e] = KEY_RIGHTALT,	/* right Option */
	[0x50] = KEY_9, [0x51] = KEY_0, [0x52] = KEY_U, [0x53] = KEY_I,
	[0x54] = KEY_J, [0x55] = KEY_K, [0x56] = KEY_LEFTBRACE,
	[0x57] = KEY_RIGHTBRACE, [0x58] = KEY_M, [0x59] = KEY_L,
	[0x5a] = KEY_SEMICOLON, [0x5b] = KEY_APOSTROPHE, [0x5c] = KEY_SPACE,
	[0x5d] = KEY_COMMA, [0x5e] = KEY_DOT, [0x5f] = KEY_O,
	[0x60] = KEY_E, [0x61] = KEY_6, [0x62] = KEY_7, [0x63] = KEY_8,
	[0x64] = KEY_5, [0x65] = KEY_R, [0x66] = KEY_T, [0x67] = KEY_Y,
	[0x68] = KEY_GRAVE, [0x69] = KEY_F, [0x6a] = KEY_G, [0x6b] = KEY_H,
	[0x6c] = KEY_V, [0x6d] = KEY_C, [0x6e] = KEY_B, [0x6f] = KEY_N,
	[0x70] = KEY_A, [0x71] = KEY_2, [0x72] = KEY_3, [0x73] = KEY_4,
	[0x74] = KEY_1, [0x75] = KEY_Q, [0x76] = KEY_S, [0x77] = KEY_W,
	[0x78] = KEY_TAB, [0x79] = KEY_Z, [0x7a] = KEY_X, [0x7b] = KEY_D,
	[0x7c] = KEY_LEFTALT,	/* Option */
	[0x7d] = KEY_CAPSLOCK,	/* Alpha Lock */
	[0x7e] = KEY_LEFTSHIFT,
	[0x7f] = KEY_LEFTCTRL,	/* Command */
};

static struct input_dev *kbd_dev, *mouse_dev;

enum { S_IDLE, S_RESET, S_MOUSE_X, S_MOUSE_Y, S_CLOCK };
static int state, clock_left;
static u8 clock_buf[6];		/* the COPS's clock: Ey dd dh hm ms st */
static bool clock_got;
static DECLARE_WAIT_QUEUE_HEAD(clock_wait);
static s8 mouse_dx;

/*
 * Command-Option-Clear turns a log of every byte from the COPS on or off
 * (on the screen, past dmesg -n 4): for reading a keyboard's codes.
 */
static bool cops_log, cmd_down, opt_down;

static void key(u8 b)
{
	unsigned int k = lisa_keys[b & 0x7f];
	bool down = b & 0x80;

	if (k == KEY_LEFTCTRL)
		cmd_down = down;
	else if (k == KEY_LEFTALT || k == KEY_RIGHTALT)
		opt_down = down;
	else if (k == KEY_ESC && down && cmd_down && opt_down) {
		cops_log = !cops_log;
		pr_err("Lisa: keyboard log %s\n", cops_log ? "on" : "off");
		return;
	}

	if (!k) {
		/* (on the screen, past dmesg -n 4: so a keyboard whose codes
		 * differ from the table can be read off and added) */
		if (down)
			pr_err("Lisa: key code %02x isn't mapped\n", b & 0x7f);
		return;
	}
	if (k == KEY_CAPSLOCK) {
		/* a locking key: each change of position toggles Caps Lock */
		input_report_key(kbd_dev, k, 1);
		input_report_key(kbd_dev, k, 0);
	} else
		input_report_key(kbd_dev, k, down);
	input_sync(kbd_dev);
}

static void mouse_count(void);	/* (below, with /proc/lisa_mouse) */

/*
 * Every key the input layer thinks is down, let go. A key down with no up
 * after it is repeated by the input layer (EV_REP) for good: a letter
 * repeating on the screen, seen at boot on the real Lisa and in MAME
 * (whose keyboard sends $80 $FD, unplugged, after each key: the key's up
 * never comes). $80 starts every reset, unplugging and reply of the
 * COPS's, so at each one, any key still down is taken as up.
 */
static void keys_up(void)
{
	unsigned int k;
	bool any = false;

	if (!kbd_dev)
		return;
	for_each_set_bit(k, kbd_dev->key, KEY_CNT) {
		input_report_key(kbd_dev, k, 0);
		any = true;
	}
	if (any)
		input_sync(kbd_dev);
	cmd_down = opt_down = false;
}

static void cops_byte(u8 b)
{
	if (cops_log)
		pr_err("Lisa: COPS %02x\n", b);
	/*
	 * $80 starts a reset or a reply (the clock's), even in the middle of
	 * a mouse report. The bytes can be out of step: the one waiting at
	 * start is taken unread (lisa_cops_init), and if it began a mouse
	 * report (00 dx dy), the clock's reply at boot (80 Ey ...) was read
	 * as its dy and then keys -- ff is Command down, which the input
	 * layer then repeated every tick, for good, the CPU's time at idle.
	 * (A mouse that moves 128 in one report doesn't.)
	 */
	if (b == 0x80 && (state == S_MOUSE_X || state == S_MOUSE_Y)) {
		state = S_RESET;
		keys_up();
		return;
	}
	switch (state) {
	case S_RESET:
		state = S_IDLE;
		if (b == 0xfb) {		/* the power key */
			pr_info("Lisa: power key\n");
			orderly_poweroff(true);
		} else if (b >= 0xe0 && b <= 0xef) {
			state = S_CLOCK;
			clock_buf[0] = b;
			clock_left = 5;
		}
		return;
	case S_CLOCK:
		clock_buf[6 - clock_left] = b;
		if (!--clock_left) {
			state = S_IDLE;
			clock_got = true;
			wake_up(&clock_wait);
		}
		return;
	case S_MOUSE_X:
		mouse_dx = b;
		state = S_MOUSE_Y;
		return;
	case S_MOUSE_Y:
		state = S_IDLE;
		mouse_count();
		if (mouse_dev) {
			input_report_rel(mouse_dev, REL_X, mouse_dx);
			input_report_rel(mouse_dev, REL_Y, (s8)b);
			input_sync(mouse_dev);
		}
		return;
	}
	if (b == 0x80) {
		state = S_RESET;
		keys_up();
	} else if (b == 0x00)
		state = S_MOUSE_X;
	else if ((b & 0x7f) >= 0x20)
		key(b);
	else if ((b & 0x7f) == 0x06) {
		if (mouse_dev) {
			input_report_key(mouse_dev, BTN_LEFT, !!(b & 0x80));
			input_sync(mouse_dev);
		}
	} else if ((b & 0x7f) != 0x07)		/* (0x07/0x87: plugged in, out) */
		pr_err("Lisa: COPS sent %02x\n", b);
}

/* the mouse: moves (as the COPS counts them) and its one button */
static void __init cops_mouse_init(void)
{
	mouse_dev = input_allocate_device();
	if (!mouse_dev)
		return;
	mouse_dev->name = "Lisa mouse";
	mouse_dev->phys = "lisa/cops/mouse";
	mouse_dev->id.bustype = BUS_HOST;
	__set_bit(EV_REL, mouse_dev->evbit);
	__set_bit(REL_X, mouse_dev->relbit);
	__set_bit(REL_Y, mouse_dev->relbit);
	__set_bit(EV_KEY, mouse_dev->evbit);
	__set_bit(BTN_LEFT, mouse_dev->keybit);
	if (input_register_device(mouse_dev)) {
		input_free_device(mouse_dev);
		mouse_dev = NULL;
	}
}

/*
 * /proc/lisa_mouse: how often the COPS reports the mouse (read: the
 * reports, and how far apart while it moves: those under 100 ms), and its
 * mouse commands, $70-$7F, to send (written as hex: "7c"). Each report
 * is an interrupt, an input event and the desktop woken; fewer, with the
 * same motion in each, cost less. Measured on the real Lisa (2026-12-03):
 * $70 the mouse off; $78 + n on, a report each ~4n + 5 ms while it moves
 * -- $7C 21 ms apart (46 a second), $7F 34 ms (29); and as the COPS
 * starts, 24 ms (42). Left so: $7C would gain nothing, $7F a pointer
 * visibly coarser for ~30% fewer (and a game in play reads the mouse
 * itself, nug_capture: the desktop isn't woken for them then).
 */
static u32 mouse_reports, mouse_gaps, mouse_gap_us;
static u64 mouse_last_ns;

static void mouse_count(void)
{
	u64 now = ktime_get_ns(), gap = now - mouse_last_ns;

	mouse_reports++;
	if (mouse_last_ns && gap < 100 * NSEC_PER_MSEC) {
		mouse_gaps++;
		mouse_gap_us += (u32)gap / 1000;
	}
	mouse_last_ns = now;
}

static ssize_t mouse_proc_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	char s[120];
	u32 avg = mouse_gaps ? mouse_gap_us / mouse_gaps : 0;
	int len;

	len = scnprintf(s, sizeof(s), "%u reports; moving: %u, %u.%u ms apart (%u a second)\n",
			mouse_reports, mouse_gaps, avg / 1000, avg % 1000 / 100,
			avg ? 1000000 / avg : 0);
	return simple_read_from_buffer(buf, n, pos, s, len);
}

static ssize_t mouse_proc_write(struct file *f, const char __user *buf, size_t n, loff_t *pos)
{
	char s[8];
	unsigned long flags;
	u8 cmd;
	int err;

	if (n >= sizeof(s))
		return -EINVAL;
	if (copy_from_user(s, buf, n))
		return -EFAULT;
	s[n] = 0;
	if (kstrtou8(strim(s), 16, &cmd) || cmd < 0x70 || cmd > 0x7f)
		return -EINVAL;		/* (only the mouse's: no power off here) */
	local_irq_save(flags);
	err = lisa_cops_cmd(cmd);
	mouse_reports = mouse_gaps = mouse_gap_us = 0;	/* (counted afresh) */
	mouse_last_ns = 0;
	local_irq_restore(flags);
	return err ? -EIO : n;
}

static const struct proc_ops mouse_proc_ops = {
	.proc_read = mouse_proc_read,
	.proc_write = mouse_proc_write,
};

static int __init lisa_mouse_proc(void)
{
	proc_create("lisa_mouse", 0600, NULL, &mouse_proc_ops);
	return 0;
}
late_initcall(lisa_mouse_proc);

static irqreturn_t cops_isr(int irq, void *dev_id)
{
	irqreturn_t ret = IRQ_NONE;
	int n = 0;

	/*
	 * At most 32 a time: more and the VIA's still asking, so we're back.
	 * (LisaEm's COPS had a byte at every read; one that never stopped
	 * kept us here for good, the tick shut out below us.)
	 */
	while (n++ < 32 && (VIA0_REG(VIA_IFR) & VIA_INT_CA1)) {
		cops_byte(VIA0_REG(VIA_ORA));	/* reading clears CA1 */
		ret = IRQ_HANDLED;
	}
	return ret;
}

/*
 * The COPS's clock (it runs on the Lisa's standby power): read with
 * command $02, which it answers with the reset code and Ey dd dh hm ms st
 * -- y the year 0-15 (binary), ddd the day of the year 1-366, hh mm ss
 * and tenths, BCD. Set with $2C (set mode, the power kept on, the clock
 * and timer stopped), sixteen $1n nibbles (the timer's five, 0, then y
 * ddd hh mm ss t), and $25 (set mode off, the power on, the clock running,
 * the timer off). The year is read as one of 2024-2039 (it's 4 bits from
 * 1980). Like the Mac's chip, it keeps local time (there are no zones).
 *
 * /proc/lisa_rtc, as the Plus's /proc/macplus_rtc: a Unix time written to
 * it sets the system time and the clock (the desktop's Settings); read,
 * it's the clock's time. The system time from it at boot.
 */
#define BCD(b)	(((b) >> 4) * 10 + ((b) & 15))

static int clock_cmd(u8 cmd)
{
	unsigned long flags;
	int err;

	local_irq_save(flags);
	err = lisa_cops_cmd(cmd);
	local_irq_restore(flags);
	return err;
}

/* the clock as a Unix time; -1 if the COPS didn't answer or it isn't set */
static long long clock_read(void)
{
	int year, day, h, m, sec;

	clock_got = false;
	if (clock_cmd(0x02) ||
	    !wait_event_timeout(clock_wait, clock_got, HZ))
		return -1;
	year = 2024 + (((clock_buf[0] & 15) - (2024 - 1980)) & 15);
	day = BCD(clock_buf[1]) * 10 + (clock_buf[2] >> 4);
	h = (clock_buf[2] & 15) * 10 + (clock_buf[3] >> 4);
	m = (clock_buf[3] & 15) * 10 + (clock_buf[4] >> 4);
	sec = (clock_buf[4] & 15) * 10 + (clock_buf[5] >> 4);
	if (day < 1 || day > 366 || h > 23 || m > 59 || sec > 59)
		return -1;
	/* (January 1st, then the day's number on) */
	return mktime64(year, 1, 1, 0, 0, 0) + (long long)(day - 1) * 86400 + h * 3600 + m * 60 + sec;
}

static int clock_write(long long t)
{
	struct tm tm;
	int day, sec, n[16], i, err;

	time64_to_tm(t, 0, &tm);
	if (tm.tm_year + 1900 < 2024 || tm.tm_year + 1900 > 2039)
		return -EINVAL;
	day = tm.tm_yday + 1;
	sec = tm.tm_sec;
	memset(n, 0, sizeof(n));	/* the timer: 0 */
	n[5] = (tm.tm_year + 1900 - 1980) & 15;
	n[6] = day / 100;
	n[7] = day / 10 % 10;
	n[8] = day % 10;
	n[9] = tm.tm_hour / 10;
	n[10] = tm.tm_hour % 10;
	n[11] = tm.tm_min / 10;
	n[12] = tm.tm_min % 10;
	n[13] = sec / 10;
	n[14] = sec % 10;
	n[15] = 0;			/* tenths */
	err = clock_cmd(0x2c);
	for (i = 0; i < 16 && !err; i++)
		err = clock_cmd(0x10 | n[i]);
	err |= clock_cmd(0x25);		/* (always: the clock running again) */
	return err ? -EIO : 0;
}

static ssize_t rtc_proc_write(struct file *f, const char __user *buf, size_t n, loff_t *pos)
{
	char s[24];
	long long t;
	struct timespec64 ts;

	if (n >= sizeof(s))
		return -EINVAL;
	if (copy_from_user(s, buf, n))
		return -EFAULT;
	s[n] = 0;
	if (kstrtoll(strim(s), 10, &t) || t < 0)
		return -EINVAL;
	ts.tv_sec = t;
	ts.tv_nsec = 0;
	do_settimeofday64(&ts);
	return clock_write(t) ?: n;
}

static ssize_t rtc_proc_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	char s[24];
	long long t;
	int len;

	if (*pos)
		return 0;
	t = clock_read();
	if (t < 0)
		return -EIO;
	len = scnprintf(s, sizeof(s), "%lld\n", t);
	return simple_read_from_buffer(buf, n, pos, s, len);
}

static const struct proc_ops rtc_proc_ops = {
	.proc_read = rtc_proc_read,
	.proc_write = rtc_proc_write,
};

/* the system time from the COPS's clock, once at boot */
static int __init lisa_rtc_init(void)
{
	struct timespec64 ts;
	long long t = clock_read();

	proc_create("lisa_rtc", 0600, NULL, &rtc_proc_ops);
	if (t < 0) {
		pr_info("Lisa: the clock isn't set\n");
		return 0;
	}
	ts.tv_sec = t;
	ts.tv_nsec = 0;
	do_settimeofday64(&ts);
	pr_info("Lisa: clock %ptTs\n", &ts.tv_sec);
	return 0;
}
late_initcall(lisa_rtc_init);

static int __init lisa_cops_init(void)
{
	int i, err;

	kbd_dev = input_allocate_device();
	if (!kbd_dev)
		return -ENOMEM;
	kbd_dev->name = "Lisa keyboard";
	kbd_dev->phys = "lisa/cops";
	kbd_dev->id.bustype = BUS_HOST;
	__set_bit(EV_KEY, kbd_dev->evbit);
	__set_bit(EV_REP, kbd_dev->evbit);
	for (i = 0; i < ARRAY_SIZE(lisa_keys); i++)
		if (lisa_keys[i])
			__set_bit(lisa_keys[i], kbd_dev->keybit);
	err = input_register_device(kbd_dev);
	if (err) {
		input_free_device(kbd_dev);
		return err;
	}
	cops_mouse_init();
	err = request_irq(IRQ_LISA_KBD, cops_isr, 0, "cops", NULL);
	if (err) {
		pr_err("Lisa: cannot get the COPS interrupt: %d\n", err);
		return err;
	}
	VIA0_REG(VIA_DDRA) = 0;			/* port A in */
	/*
	 * Take whatever byte is waiting, flag or not: CA2 (the boot ROM sets
	 * it to handshake) tells the COPS a byte was read, and it sends
	 * nothing more until one is. Clearing the flag without reading (as
	 * config_BSP quieting the VIA does) leaves it waiting for good.
	 * At most 16: LisaEm's COPS has the next byte ready at each read
	 * (its mouse's queue too), and cops_isr takes what's left.
	 */
	(void)VIA0_REG(VIA_ORA);
	for (i = 0; i < 16 && (VIA0_REG(VIA_IFR) & VIA_INT_CA1); i++)
		(void)VIA0_REG(VIA_ORA);
	VIA0_REG(VIA_IER) = VIA_IER_SET | VIA_INT_CA1;
	return 0;
}
device_initcall(lisa_cops_init);
