// SPDX-License-Identifier: GPL-2.0
/*
 * Apple Macintosh Plus board setup: timer, early console, reset.
 */
#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/string.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/console.h>
#include <linux/platform_device.h>
#include <linux/random.h>
#include <linux/timekeeping.h>
#include <linux/wait.h>
#include <linux/math64.h>
#include <linux/sched/clock.h>
#include <linux/jiffies.h>
#include <linux/proc_fs.h>
#include <linux/uaccess.h>
#include <linux/timer.h>
#include <asm/machdep.h>
#include <asm/irq_regs.h>
#include <asm/macplus.h>
#ifdef CONFIG_MACPLUS_RADIUS16
#include <asm/radius.h>
#endif

extern void legacy_timer_tick(unsigned long ticks);
extern void macplus_early_traps(void);

/* 0 = 9600, its time constant measured (early.c) */
#define MACPLUS_CONSOLE_BAUD	0

/* VIA timer 1 in free-running mode gives the system tick. */
#define VIA_T1_LATCH	(VIA_CLOCK_HZ / HZ - 2)
#define VIA_T1_PERIOD	(VIA_T1_LATCH + 2)
/* (n ticks a period, n 1 or 2: no multiply -- a library call, here) */
#define T1_LATCH_OF(n)	((n) == 2 ? 2 * VIA_T1_PERIOD - 2 : VIA_T1_PERIOD - 2)
static unsigned int macplus_ticks_lost;

/*
 * Game mode (macplus_game_mode: macplusfb's, while a game has the whole
 * screen): the timer's period two ticks, not one -- its interrupt, a
 * tick's worth of timekeeping and scheduling (some 11% of the machine at
 * 25 a second), half as often. The latch is changed in the tick's
 * interrupt; the period then running was loaded already, so the new one
 * starts the period after: t1_cur, the ticks the running period stands
 * for; t1_latched, the latch's (the next period's); t1_want, asked for.
 */
static u8 t1_cur = 1, t1_latched = 1, t1_want = 1;
static u8 game_mouse;		/* (on as 2: the game reads the mouse itself; 3:
				 * from macplus_mouse_tot, in place -- none of
				 * its moves to the input layer meanwhile) */

void macplus_game_mode(int on)
{
	t1_want = on ? 2 : 1;
	game_mouse = on >= 2 ? on : 0;
}

int macplus_game_mode_on(void)
{
	return t1_want == 2;
}

/* game mode, the game reading the mouse (a game in a window, nug_capture):
 * its moves every blank, not held for the desktop's sake */
int macplus_game_mouse(void)
{
	return t1_want == 2 && game_mouse;
}

/* (and from the totals: the input layer not told of its moves at all) */
int macplus_game_counts(void)
{
	return t1_want == 2 && game_mouse == 3;
}

/* (the running period's time so far, its latch lat) */
static unsigned int t1_elapsed_of(unsigned int lat)
{
	unsigned int left = VIA_T1CH << 8;

	return left <= lat ? lat - left : 0;
}

/*
 * Ticks that went by while interrupts were masked for longer than a tick
 * (the floppy driver writes a whole track that way). Only the high byte of
 * the counter is read: reading the low byte would clear the T1 flag.
 */
static unsigned int macplus_t1_elapsed(void)
{
	return t1_elapsed_of(T1_LATCH_OF(t1_cur));
}

/* a clock for measuring: VIA ticks (1.28 us each) since boot, give or take
 * 330 us (the counter's high byte), wrapping in some 38 hours */
unsigned long macplus_via_now(void)
{
	unsigned long j;
	unsigned int e;

	do {
		j = jiffies;
		e = macplus_t1_elapsed();
	} while (j != jiffies);
	return j * VIA_T1_PERIOD + e;
}

#ifdef CONFIG_NET
/* the VIA ticks at the running period's start: kept by the tick (an add a
 * tick, not jiffies times the period -- a library multiply -- each look:
 * the sound looks several times a frame) */
static u32 via_base;

/* the same in the VIA's interrupt, for the sound (sound.c): a wrap not yet
 * handled -- the tick due, or ticks lost -- counted */
u32 macplus_via_clock(void)
{
	u32 b = via_base;
	unsigned int e = macplus_t1_elapsed();

	if (unlikely(macplus_ticks_lost))
		b += macplus_ticks_lost * VIA_T1_PERIOD;
	/* (a wrap not yet handled: the period that ended counted, and the
	 * time into the one the counter's reloaded for) */
	if ((VIA_IFR & VIA_INT_T1) && e < T1_LATCH_OF(t1_cur) / 2) {
		b += T1_LATCH_OF(t1_cur) + 2;
		e = t1_elapsed_of(T1_LATCH_OF(t1_latched));
	}
	return b + e;
}
#endif

/* Call with interrupts masked, before the long stretch. */
unsigned int macplus_tick_mark(void)
{
	return macplus_t1_elapsed();
}

/*
 * Call before unmasking: via_ticks is roughly how long it took (VIA ticks).
 * The pending T1 interrupt accounts for one tick; the rest are added to it.
 */
void macplus_tick_catchup(unsigned int mark, unsigned long via_ticks)
{
	long per = T1_LATCH_OF(t1_cur) + 2;
	long span = (long)mark + via_ticks - macplus_t1_elapsed();
	long wraps = (span + per / 2) / per;

	if (wraps > 1)
		macplus_ticks_lost += (wraps - 1) * t1_cur;
}

/* what's called at each vertical blank: both network adapters' polls, if
 * both are up (a slot each) */
static void (*macplus_vbl_hooks[2])(void);
/* the vertical blanks so far, and who waits for the next (macplusfb's
 * FBIO_WAITFORVSYNC: a game's page flips, each after the blank) */
extern unsigned long macplus_vbls;	/* (ints.c: the mouse's counts after it) */
DECLARE_WAIT_QUEUE_HEAD(macplus_vbl_wq);
#ifdef CONFIG_NET
/* the last blank's time on the VIA clock (macplusfb's MACPLUSFB_BEAM: where
 * the beam is, for a game drawing where it isn't): locked, as the sound's
 * is, to the earliest the interrupt comes -- a frame's exactly 13024 VIA
 * ticks, so a late one is put back where it should have been */
u32 macplus_vbl_t;
#define VBL_FRAME_T	13024
#endif

void macplus_vbl_add(void (*f)(void))
{
	int i;

	for (i = 0; i < 2; i++)
		if (!macplus_vbl_hooks[i] || macplus_vbl_hooks[i] == f) {
			macplus_vbl_hooks[i] = f;
			return;
		}
}

void macplus_vbl_del(void (*f)(void))
{
	int i;

	for (i = 0; i < 2; i++)
		if (macplus_vbl_hooks[i] == f)
			macplus_vbl_hooks[i] = NULL;
}

static irqreturn_t macplus_via_isr(int irq, void *dev_id)
{
	u8 ifr = VIA_IFR & VIA_IER & 0x7f;

	if (!ifr)
		return IRQ_NONE;
	if (ifr & VIA_INT_CA1) {
#ifdef CONFIG_NET
		u32 now = macplus_via_clock(), pred = macplus_vbl_t + VBL_FRAME_T;
		s32 late = now - pred;

		/* (late: where it should have been, nudged an eighth of the way
		 * to when it came -- the clock's own drift followed) */
		macplus_vbl_t = late > 0 && late < 2600 ? pred + (late >> 3) : now;
#endif
		macplus_vbls++;
		if (wq_has_sleeper(&macplus_vbl_wq))
			wake_up(&macplus_vbl_wq);
	}
#ifdef CONFIG_NET
	/* (the sound, before anything: at the blank the hardware's playing
	 * the buffer's last words, and they're rewritten as it gets to them) */
	if (ifr & VIA_INT_CA1)
		macplus_sound_vbl();
#endif

	if (ifr & VIA_INT_T1) {
#ifdef CONFIG_NET
		macplus_sound_tick();		/* (the blank's sound, if it's near) */
#endif
		(void)VIA_T1CL;			/* reading T1C-L clears the flag */
#ifdef CONFIG_NET
		via_base += T1_LATCH_OF(t1_cur) + 2;
		if (unlikely(macplus_ticks_lost))
			via_base += macplus_ticks_lost * VIA_T1_PERIOD;
#endif
		legacy_timer_tick(t1_cur + macplus_ticks_lost);
		macplus_ticks_lost = 0;
		t1_cur = t1_latched;		/* (what the counter's just been loaded with) */
		if (t1_want != t1_latched) {	/* (game mode, or not: from the period after) */
			t1_latched = t1_want;
			VIA_T1LL = T1_LATCH_OF(t1_latched) & 0xff;
			VIA_T1LH = (T1_LATCH_OF(t1_latched) >> 8) & 0xff;
		}
	}
	if (IS_ENABLED(CONFIG_INPUT) && (ifr & VIA_INT_SR)) {
		if (macplus_adb)
			macplus_adb_interrupt();	/* (the SE, the Classic) */
		else
			macplus_kbd_interrupt();	/* SR access clears the flag */
	}
	if (IS_ENABLED(CONFIG_INPUT) && macplus_adb && (ifr & (VIA_INT_T1 | VIA_INT_CA1)))
		macplus_adb_poll();
	if (IS_ENABLED(CONFIG_INPUT) && (ifr & VIA_INT_T2))
		macplus_kbd_t2();		/* (the keyboard's turnaround) */
	if (IS_ENABLED(CONFIG_MACPLUS_PROF) && (ifr & (VIA_INT_T1 | VIA_INT_CA1)))
		macplus_prof_sample();
	if (IS_ENABLED(CONFIG_MACPLUS_MOUSE) && (ifr & VIA_INT_CA1)) {
		macplus_mouse_vbl();		/* clears the flag */
		if (macplus_vbl_hooks[0])
			macplus_vbl_hooks[0]();
		if (macplus_vbl_hooks[1])
			macplus_vbl_hooks[1]();
	}
	if (macplus_scc_kick)
		macplus_scc_kick();		/* serial work the SCC deferred */
#ifdef CONFIG_NET
	if (ifr & VIA_INT_CA1)
		macplus_sound_vbl_end();	/* (the sound's first words, the next frame's) */
#endif
	/* Anything else that got enabled by accident: clear and ignore. */
	if (ifr & ~(VIA_INT_T1 | VIA_INT_T2 | VIA_INT_SR | VIA_INT_CA1))
		VIA_IFR = ifr & ~(VIA_INT_T1 | VIA_INT_T2 | VIA_INT_SR | VIA_INT_CA1);
	return IRQ_HANDLED;
}

static void __init macplus_sched_init(void)
{
	int ret;

	VIA_ACR = (VIA_ACR & 0x3f) | 0x40;	/* T1 continuous, no PB7 output */
	VIA_T1LL = VIA_T1_LATCH & 0xff;
	VIA_T1LH = (VIA_T1_LATCH >> 8) & 0xff;
	VIA_T1CL = VIA_T1_LATCH & 0xff;
	VIA_T1CH = (VIA_T1_LATCH >> 8) & 0xff;	/* loads and starts the counter */

	ret = request_irq(IRQ_MACPLUS_VIA, macplus_via_isr, 0, "via-timer", NULL);
	if (ret)
		pr_err("Mac Plus: cannot get VIA interrupt: %d\n", ret);

	VIA_IER = VIA_IER_SET | VIA_INT_T1;
}

static void macplus_early_write(struct console *co, const char *s,
				unsigned int count)
{
	while (count--)
		macplus_scc_putc(*s++);
}

static struct console macplus_early_console = {
	.name	= "macplusearly",
	.flags	= CON_PRINTBUFFER | CON_BOOT,
	.index	= -1,
	.write	= macplus_early_write,
};

static void macplus_reset(void)
{
	local_irq_disable();
#ifdef CONFIG_MACPLUS_RADIUS16
	radius_prepare_reset();
#endif
	/*
	 * RESET turns the ROM overlay back on, so RAM at our PC disappears.
	 * The 68000 has already prefetched the jmp, so it still runs. (The
	 * ROM's first longword is its checksum, not a stack pointer: the ROM
	 * sets its own.)
	 */
	__asm__ __volatile__(
		"	move.l	0x400004,%%a0\n"
		"	reset\n"
		"	jmp	(%%a0)\n" : : : "a0", "memory");
}

/* Halted (or "powered off": the Plus can't switch itself off). */
static void macplus_halt(void)
{
	local_irq_disable();
	macplus_screen_message("You can now switch off your Macintosh.");
	for (;;)
		;
}

/*
 * The clock chip (343-0042, battery backed): serial, on VIA port B
 * bits 0 (data), 1 (clock) and 2 (enable, low). A command byte goes out
 * MSB first, data latched on the clock's rising edge; a read's byte then
 * comes back the same way. Its 32-bit seconds count is local time since
 * 1904 (as Mac OS keeps it). After arch/m68k/mac/misc.c (via_rtc_*).
 */
#define RTC_DATA	0x01
#define RTC_CLK		0x02
#define RTC_ENB		0x04
#define RTC_OFFSET	2082844800U	/* seconds from 1904 to 1970 */

static void rtc_send(u8 data)
{
	u8 reg = VIA_ORB & ~(RTC_CLK | RTC_DATA);
	int i;

	for (i = 0; i < 8; i++, data <<= 1) {
		u8 bit = (data & 0x80) ? RTC_DATA : 0;

		VIA_ORB = reg | bit;
		VIA_ORB = reg | bit | RTC_CLK;
	}
}

static u8 rtc_recv(void)
{
	u8 reg = VIA_ORB & ~RTC_CLK, data = 0;
	int i;

	VIA_DDRB &= ~RTC_DATA;
	for (i = 0; i < 8; i++) {
		VIA_ORB = reg;
		VIA_ORB = reg | RTC_CLK;
		data = (data << 1) | (VIA_ORB & RTC_DATA);
	}
	VIA_DDRB |= RTC_DATA;
	return data;
}

/* byte n (0 = least significant) of the seconds count */
static u8 rtc_read_sec(int n)
{
	unsigned short sr = macplus_hard_irq_save();
	u8 v;

	VIA_DDRB |= RTC_DATA | RTC_CLK | RTC_ENB;
	VIA_ORB = (VIA_ORB | RTC_CLK) & ~RTC_ENB;
	rtc_send(0x81 | (n << 2));		/* read, seconds byte n */
	v = rtc_recv();
	VIA_ORB |= RTC_ENB;
	macplus_hard_irq_restore(sr);
	return v;
}

/* a command and its data byte: a write */
static void rtc_write(u8 cmd, u8 data)
{
	unsigned short sr = macplus_hard_irq_save();

	VIA_DDRB |= RTC_DATA | RTC_CLK | RTC_ENB;
	VIA_ORB = (VIA_ORB | RTC_CLK) & ~RTC_ENB;
	rtc_send(cmd);
	rtc_send(data);
	VIA_ORB |= RTC_ENB;
	macplus_hard_irq_restore(sr);
}

/*
 * /proc/macplus_rtc: a Unix time written to it sets the system time and
 * the clock chip (the desktop's Settings); read, it's the chip's time.
 * The chip's write-protect register (13) is cleared for a write (0x55)
 * and set again after (0xd5).
 */
static ssize_t rtc_proc_write(struct file *f, const char __user *buf,
			      size_t n, loff_t *pos)
{
	char s[16];
	unsigned long long t;
	struct timespec64 ts;
	u32 secs;
	int i;

	if (n >= sizeof(s))
		return -EINVAL;
	if (copy_from_user(s, buf, n))
		return -EFAULT;
	s[n] = 0;
	if (kstrtoull(strim(s), 10, &t) || t > 0xffffffffULL - RTC_OFFSET)
		return -EINVAL;
	ts.tv_sec = t;
	ts.tv_nsec = 0;
	do_settimeofday64(&ts);
	secs = t + RTC_OFFSET;
	rtc_write(0x35, 0x55);
	for (i = 0; i < 4; i++)
		rtc_write(0x01 | (i << 2), secs >> (8 * i));
	rtc_write(0x35, 0xd5);
	return n;
}

/* reading it: what the chip holds, as a Unix time */
static ssize_t rtc_proc_read(struct file *f, char __user *buf, size_t n,
			     loff_t *pos)
{
	char s[16];
	u32 secs = 0;
	int i;

	for (i = 3; i >= 0; i--)
		secs = (secs << 8) | rtc_read_sec(i);
	i = scnprintf(s, sizeof(s), "%u\n", secs - RTC_OFFSET);
	return simple_read_from_buffer(buf, n, pos, s, i);
}

static const struct proc_ops rtc_proc_ops = {
	.proc_read = rtc_proc_read,
	.proc_write = rtc_proc_write,
};


/* The system time from the clock chip, once at boot. */
static int __init macplus_rtc_init(void)
{
	u32 secs, last = 0;
	struct timespec64 ts;
	int i, n;

	/* read until two readings agree (it may tick between bytes) */
	for (n = 0; n < 10; n++) {
		secs = 0;
		for (i = 3; i >= 0; i--)
			secs = (secs << 8) | rtc_read_sec(i);
		if (n && secs == last)
			break;
		last = secs;
	}
	proc_create("macplus_rtc", 0600, NULL, &rtc_proc_ops);
	if (secs < RTC_OFFSET) {
		pr_info("macplus: clock chip not set\n");
		return 0;
	}
	ts.tv_sec = secs - RTC_OFFSET;
	ts.tv_nsec = 0;
	do_settimeofday64(&ts);
	pr_info("macplus: clock %ptTs\n", &ts.tv_sec);
	return 0;
}
late_initcall(macplus_rtc_init);

/*
 * The floppy loader's header (floppy/layout.h) is still at 0x3C0000 when
 * we start: nothing has allocated the top of RAM yet. Its boot drive
 * (the Sony driver's number: 1 internal, 2 external) goes on the command
 * line as nugget.boot=fd0/fd1 for nuggetinstall. Not there when MAME loads
 * the kernel directly.
 */
static int macplus_boot_drive __initdata;
int macplus_boot_scsi = -1;		/* booted from this SCSI ID (floppy.c) */
u32 macplus_root_off;			/* (the root's ROMfs on /dev/hd0, not in RAM:
					 * its byte there -- floppy.c's hd0root) */

static void __init macplus_read_loader_header(void)
{
	const u8 *h = (const u8 *)0x3C0000;

	if (0x3C0000 + 64 <= macplus_memtop &&
	    !memcmp(h, "MacPlusLinuxBoot", 16)) {
		s16 ref = *(const s16 *)(h + 26);
		u32 root = *(const u32 *)(h + 44);	/* (S2_ROOT_OFF: in the payload) */

		macplus_boot_drive = *(const u16 *)(h + 24);
		/* a SCSI disk's driver: unit 32 + ID, refnum -(unit + 1) */
		if (ref <= -33 && ref >= -39)
			macplus_boot_scsi = -33 - ref;
		if (root)	/* (the payload's place on the disk, and the root in it) */
			macplus_root_off = *(const u32 *)(h + 16) + root;
	}
}

/* Called by setup_arch once the built-in command line is in place. */
void __init macplus_boot_cmdline(char *cmd, int size)
{
	int n = strlen(cmd);

	if (macplus_boot_scsi >= 0)
		/* floppy.c's /dev/hd0, the disk's HFS partition */
		snprintf(cmd + n, size - n, " nugget.boot=hd0");
	else if (macplus_boot_drive == 1 || macplus_boot_drive == 2)
		snprintf(cmd + n, size - n, " nugget.boot=fd%d",
			 macplus_boot_drive - 1);
	else if (macplus_boot_drive > 2 && macplus_boot_drive < 16)
		/* an HD20 (.Sony's drive 3 on): floppy.c's /dev/hd0 */
		snprintf(cmd + n, size - n, " nugget.boot=hd0 nugget.drive=%d",
			 macplus_boot_drive);
#ifndef CONFIG_MACPLUS_BOOTLOG
	/* (the messages kept for dmesg, not on the screen: early.c) */
	n = strlen(cmd);
	snprintf(cmd + n, size - n, " quiet");
#endif
}

void __init config_BSP(char *command, int len)
{
	/* Silence everything the Mac OS ROM left enabled. */
	VIA_IER = 0x7f;
	VIA_IFR = 0x7f;
	macplus_read_loader_header();
	macplus_scc_early_init(MACPLUS_CONSOLE_BAUD);
	macplus_early_traps();

	register_console(&macplus_early_console);
	macplus_screen_console_start();
	/*
	 * Which Mac: the ROM's version word (at 0x400008, where the ROM is on
	 * all of them) -- the Plus's 0x0075; the SE's and the Classic's 0x0276
	 * (and later), whose keyboard and mouse are on the Apple Desktop Bus.
	 */
	{
		u16 rom = *(volatile u16 *)0x400008;

		macplus_adb = rom != 0x0075;
#ifdef CONFIG_MACPLUS_RADIUS16
		pr_info("Apple Macintosh %s (ROM %04x), 68020 (Radius Accelerator 16) without MMU\n",
			macplus_adb ? "SE or Classic" : "Plus", rom);
		radius_init();
#else
		pr_info("Apple Macintosh %s (ROM %04x), 68000 without MMU\n",
			macplus_adb ? "SE or Classic" : "Plus", rom);
#endif
	}
	pr_info("macplus: serial time constant %u (%u ticks)\n",
		macplus_scc_tc, macplus_scc_ticks);

	mach_sched_init = macplus_sched_init;
	mach_reset = macplus_reset;
	mach_halt = macplus_halt;
}

static struct resource macplus_scc_res[] = {
	{
		.start	= SCC_RD_BASE,
		.end	= SCC_RD_BASE + 7,
		.flags	= IORESOURCE_MEM,
	},
	{
		.start	= IRQ_MACPLUS_SCC,
		.end	= IRQ_MACPLUS_SCC,
		.flags	= IORESOURCE_IRQ,
	},
};

static struct platform_device macplus_scc_device = {
	.name		= "macplus-scc",
	.id		= 0,
	.num_resources	= ARRAY_SIZE(macplus_scc_res),
	.resource	= macplus_scc_res,
};

static struct resource macplus_fb_res[] = {
	{
		/* (MACPLUS_SCREEN_ADDR's, set at macplus_platform_init) */
		.flags	= IORESOURCE_MEM,
	},
};

static struct platform_device macplus_fb_device = {
	.name		= "macplusfb",
	.id		= -1,
	.num_resources	= ARRAY_SIZE(macplus_fb_res),
	.resource	= macplus_fb_res,
};

static int __init macplus_platform_init(void)
{
	macplus_fb_res[0].start = MACPLUS_SCREEN_ADDR;	/* (below the RAM's top) */
	macplus_fb_res[0].end = MACPLUS_SCREEN_ADDR + MACPLUS_SCREEN_BYTES - 1;
	platform_device_register(&macplus_fb_device);
	return platform_device_register(&macplus_scc_device);
}
arch_initcall(macplus_platform_init);

/*
 * The Plus has no source of randomness the kernel would trust, so its
 * random number generator never becomes ready, and every program's start
 * (uClibc reads 4 bytes of /dev/urandom) runs the kernel's jitter loop
 * trying to make some: slow on a 68000. Seed it from what varies from one
 * boot to the next (the clock, how long booting took, the VIA timer and the
 * memory the loader passed through) and call that enough. Not
 * cryptographically sound; this is a hobby machine, not a key server.
 */
static int __init macplus_seed_random(void)
{
	struct {
		u64 now, mono;
		unsigned long jiffies;
		u8 t1h;		/* (reading T1C-L would clear the tick's flag) */
		u32 ram[4];
	} seed;
	const u32 *p = (const u32 *)0x200000;	/* where the loader's data was */
	int i;

	seed.now = ktime_get_real_ns();
	seed.mono = ktime_get_ns();
	seed.jiffies = jiffies;
	seed.t1h = VIA_T1CH;
	for (i = 0; i < 4; i++)
		seed.ram[i] = p[i * 1024];
	add_bootloader_randomness(&seed, sizeof(seed));
	return 0;
}
late_initcall(macplus_seed_random);

/*
 * The scheduler's clock: jiffies in nanoseconds, as the default, but a
 * 32x32 multiply -- the default's (u64) cast makes it a 64-bit library
 * multiply, and the scheduler asks several times a switch.
 */
unsigned long long notrace sched_clock(void)
{
	return mul_u32_u32(jiffies - INITIAL_JIFFIES, NSEC_PER_SEC / HZ);
}
