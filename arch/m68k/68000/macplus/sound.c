// SPDX-License-Identifier: GPL-2.0
/*
 * Sound for the Mac Plus (the networking kernels: the single disk has no
 * room): one voice, a queue of notes, each a square wave from one pitch to
 * another (a glide, for chirps and zaps), fading as it plays if asked (a
 * pluck: a plain square wave is harsh).
 *
 * The Plus plays its sound buffer, 370 words at the top of RAM, a word each
 * scan line, all of it each frame (60.15 a second, 22,255 samples): each
 * word's high byte the sound, its low byte the 400K drive's motor speed
 * (never touched here). A tone whose waves fit the buffer a whole number of
 * times could be left to repeat, but those are 60 Hz apart; any pitch
 * needs the buffer filled again each frame, the wave carried on from where
 * it was -- done at the vertical blank (below), only while a note plays
 * (the samples written by sndfill.S). VIA PB7 low turns the sound on,
 * PA0-2 is the volume, PA3 high picks this (the main) buffer.
 *
 * /dev/sound, written: notes (struct macplus_note), queued, played in
 * turn; a note of hz 0xffff stops all (what's playing and what's queued).
 * /proc/macplus_volume: the volume, 0 (none) to 7 -- 5 to 7 the hardware's
 * own; below, its lowest (still loud) and the waves themselves smaller:
 * hw_of, amp_of. /proc/macplus_beep,
 * written: a short beep.
 */
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/proc_fs.h>
#include <linux/uaccess.h>
#include <linux/delay.h>
#include <asm/macplus.h>

#define SND_BUF		((volatile u8 *)(macplus_memtop - 0x300))	/* (the RAM's top's) */
#define SND_WORDS	370
#define SND_RATE	22255		/* samples a second */
#define VIA_PB_SNDOFF	0x80
#define QLEN		64

struct macplus_note {
	u16 hz, hz2;		/* from, to (0: a rest; hz2 0: as hz) */
	u16 ms;
	u8 vol;			/* 1-255, of the loudest */
	u8 flags;		/* 1: fades */
};

static struct macplus_note q[QLEN];
static int qh, qt;			/* the queue: from qh to qt */
int macplus_snd_playing;		/* (ints.c's quiet blanks: not while it is)*/
#define playing macplus_snd_playing
static int volume = 5;			/* 0 (none) to 7 */
/* (each volume's: the hardware's level, PA0-2; and the waves' height, of
 * 256 -- the hardware's 1 was the quietest there was, too loud for some) */
static const u8 hw_of[8] = { 0, 0, 0, 1, 3, 5, 6, 7 };
static const u16 amp_of[8] = { 0, 64, 128, 256, 256, 256, 256, 256 };

/* the note playing */
static u32 step, step_to;		/* 16.16 of a wave a sample */
static int frames, frame, amp, fade;
/* (its glide and fade a frame, worked out as it starts: a frame's own
 * were library multiplies and divides, a few hundred cycles each) */
static u32 st_now;			/* the pitch this frame (16.16 a sample) */
static s32 st_step;			/* and its change a frame */
static unsigned int fade_step;		/* the loudness lost a frame (8.8) */

static u32 step_of(unsigned int hz)
{
	if (hz > 20000)			/* (in 32 bits: no 64-bit divide here) */
		hz = 20000;
	return ((u32)hz << 16) / SND_RATE;
}

/* (16 bits by 16: one mulu) */
static inline u32 mul16(unsigned int a, unsigned int b)
{
	return (u32)(u16)a * (u16)b;
}

/* a / b, the quotient under 65536 (one divu): the quotient in the low
 * word, the remainder in the high */
static inline u32 divu16(u32 a, u16 b)
{
	asm ("divu.w %1,%0" : "+d" (a) : "dm" (b));
	return a;
}

/* a / b, any quotient (two divu) */
static u32 div32by16(u32 a, u16 b)
{
	u32 q = divu16(a >> 16, b);

	return q << 16 | (u16)divu16((q & 0xffff0000) | (a & 0xffff), b);
}

/* sndfill.S */
void snd_runs(volatile u8 *p, unsigned int n, u32 y, u32 hp, unsigned int v, unsigned int tog);
void snd_samples(volatile u8 *p, unsigned int n, unsigned int ph, unsigned int st, unsigned int hi);

/*
 * n words from p of the square wave from phase *ph on, st a word: hi its
 * first half, ~hi its second (0x80 either side, give or take one); *ph
 * left where the wave got to. A note's half waves of 7 samples or more
 * (under 1600 Hz) run by run, the higher ones sample by sample.
 */
static void snd_fill(volatile u8 *p, unsigned int n, u32 *ph, u32 st, u8 hi)
{
	static u32 hp_st, hp;		/* (a half wave, in samples (16.16), for st: kept --
					 * the same pitch each fill, mostly) */

	if (!n)
		return;
	if (!st) {
		snd_runs(p, n, 0xffffffff, 0, 0x80, 0);
		return;
	}
	if (st != hp_st) {
		hp = div32by16(0x80000000, st);
		hp_st = st;
	}
	if (hp < 7 << 16)
		snd_samples(p, n, *ph, st, hi);
	else {	/* (the first run: to the phase's next half, rounded up -- the
		 * rest of this half, r of 0x8000, times hp: two mulu, not
		 * two divu) */
		unsigned int r = 0x8000 - (*ph & 0x7fff);

		snd_runs(p, n, (mul16(r, hp >> 16) << 1) + (mul16(r, hp) >> 15) + 0xffff, hp,
			 *ph & 0x8000 ? (u8)~hi : hi, 0xff);
	}
	*ph += mul16(n, st);
}

/*
 * When to fill what. The buffer's first word plays at the vertical blank
 * (MAME's mac128.cpp; Mac OS fills it then too), a word a scan line (35.2
 * VIA ticks), the frame 370 of them: exactly 13024 ticks. Its interrupt
 * comes late now and then (by up to a millisecond and a half when the
 * timer tick's being handled), and a word written for this frame after it
 * has played -- or for the next one before it has -- is a click.
 *
 * So the driver keeps the blank's time on the VIA clock (macplus_via_clock:
 * to 256 ticks), locked to the earliest the interrupts come (t0: this
 * frame's start), and at the blank writes this frame's words from the
 * first surely not yet played; then, at the end of the interrupt, the next
 * frame's from the start up to what surely has been. The words written
 * ahead each frame (SND_AHEAD) cover the next blank coming a little late;
 * the timer tick, if the blank's near, writes more of them first.
 *
 * (It was a fixed wait instead, a millisecond each frame, the samples
 * written one at a time in C: some third of the 68000 while a sound
 * played. Now it's a millisecond or so a frame.)
 */
#define FRAME_T		13024		/* a frame, in VIA ticks */
#define T_SLOP		256		/* the clock's grain (its high byte) */
#define T0_SLOP		96		/* t0 later than the blank, at most */
#define SND_AHEAD	12		/* (words: the clock's grain and t0's, and some) */

static u32 t0;				/* this frame's start, as locked */
static s32 lk_min = 0x7fffffff;		/* the window's earliest, after t0 */
static int lk_n;
static int head_ok;			/* the next frame's start may be written */
static unsigned int head;		/* of it, words 0 to head written */
static u32 head_ph, head_st;		/* the wave there */
static u8 head_hi;

static void snd_silent(void)
{
	snd_runs(SND_BUF, SND_WORDS, 0xffffffff, 0, 0x80, 0);
}

/* (interrupts off) */
static void snd_stop(void)
{
	head_ok = 0;
	head = 0;
	VIA_ORB |= VIA_PB_SNDOFF;
	snd_silent();
	playing = 0;
	frames = frame = 0;
}

static int next_note(void)
{
	struct macplus_note *n;

	if (qh == qt)
		return 0;
	n = &q[qh];
	qh = (qh + 1) & (QLEN - 1);
	frames = (n->ms * 6 + 50) / 100;	/* (60 a second) */
	if (frames < 1)
		frames = 1;
	frame = 0;
	step = step_of(n->hz);
	step_to = n->hz2 ? step_of(n->hz2) : step;
	amp = 2 + (n->vol * 118) / 255;	/* (of 127 either side of the middle) */
	amp = (amp * amp_of[volume]) >> 8;	/* (the lowest volumes: smaller) */
	if (amp < 1)
		amp = 1;
	fade = n->flags & 1;
	st_now = step;
	st_step = frames > 1 ? (s32)(step_to - step) / (frames - 1) : 0;
	fade_step = fade ? ((unsigned int)amp * 3 << 8) / (4 * frames) : 0;	/* (3/4 of it, over the note) */
	return 1;
}

/* the next frame's words, from head up to what's surely been played */
static void snd_head(void)
{
	s32 d = macplus_via_clock() - t0 - T_SLOP;
	unsigned int w;

	if (d <= 0)
		return;
	w = d >= FRAME_T ? SND_WORDS : mul16(d, 1861) >> 16;	/* (/ 35.2, down) */
	if (w > SND_WORDS)
		w = SND_WORDS;
	if (w > head) {
		snd_fill(SND_BUF + 2 * head, w - head, &head_ph, head_st, head_hi);
		head = w;
	}
}

void macplus_sound_vbl(void)
{
	s32 d = macplus_via_clock() - t0;
	unsigned int s, hi;
	u32 st, ph;
	int a, k;

	/* the lock: on to this frame (frames missed while interrupts were
	 * masked, too), back to an interrupt earlier than it, and every 16
	 * frames on to the earliest of them (the clock's drift, its jumps) */
	for (k = 0; d >= FRAME_T - FRAME_T / 4 && k < 32; k++) {
		t0 += FRAME_T;
		d -= FRAME_T;
	}
	if (k == 32 || d < -FRAME_T / 4) {
		t0 += d;			/* (lost: from here) */
		d = 0;
	} else if (d < 0) {
		t0 += d;
		lk_min = 0;			/* (the window's, from here) */
		d = 0;
	}
	if (d < lk_min)
		lk_min = d;
	if (++lk_n == 16) {
		t0 += lk_min;
		d -= lk_min;
		lk_n = 0;
		lk_min = 0x7fffffff;
	}

	if (!playing)
		return;
	head_ok = 0;
	if (frame >= frames && !next_note()) {
		snd_stop();
		return;
	}
	/* the pitch along its glide, the loudness along its fade */
	st = st_now;
	st_now += st_step;
	a = amp - (mul16(frame, fade_step) >> 8);
	frame++;
	hi = 0x80 + a;
	/* this frame's words from the first surely not yet played (and not
	 * written already: up to head, at the last frame's end) */
	s = d + T0_SLOP >= FRAME_T ? SND_WORDS : (mul16(d + T0_SLOP, 1862) >> 16) + 1;
	if (s < head)
		s = head;
	if (s > SND_WORDS)
		s = SND_WORDS;
	ph = head_ph + mul16(s - head, st);
	snd_fill(SND_BUF + 2 * s, SND_WORDS - s, &ph, st, hi);
	/* and the wave on into the next frame's start */
	head_ph = ph, head_st = st, head_hi = hi;
	head = 0;
	head_ok = 1;
}

/* the end of the blank's interrupt: the next frame's first words, at least
 * SND_AHEAD of them (waiting, if need be, till they've been played) */
void macplus_sound_vbl_end(void)
{
	u32 until = t0 + T_SLOP + (SND_AHEAD * 352 + 9) / 10;
	int i;

	if (!head_ok)
		return;
	for (i = 0; i < 200 && (s32)(macplus_via_clock() - until) < 0; i++)
		;
	snd_head();
}

/* the timer tick, before its work: if the blank's near (and its interrupt
 * would wait for the tick's), the next frame's start, so far as it can */
void macplus_sound_tick(void)
{
	if (head_ok && (s32)(macplus_via_clock() - t0) > FRAME_T - 2600)
		snd_head();
}

static void snd_start(void)
{
	unsigned long flags;

	local_irq_save(flags);
	if (!playing && volume) {
		VIA_ORA = (VIA_ORA & ~0x07) | 0x08 | hw_of[volume];	/* main buffer, its volume */
		VIA_DDRA |= 0x0f;
		VIA_DDRB |= VIA_PB_SNDOFF;
		VIA_ORB &= ~VIA_PB_SNDOFF;
		playing = 1;
		frames = frame = 0;
	}
	local_irq_restore(flags);
}

static void snd_queue(const struct macplus_note *n)
{
	unsigned long flags;

	local_irq_save(flags);
	if (n->hz == 0xffff) {		/* stop all */
		qh = qt;
		if (playing)
			snd_stop();
	} else if (((qt + 1) & (QLEN - 1)) != qh && volume) {
		q[qt] = *n;
		qt = (qt + 1) & (QLEN - 1);
	}
	local_irq_restore(flags);
}

static ssize_t snd_write(struct file *f, const char __user *buf, size_t n, loff_t *pos)
{
	struct macplus_note note;
	size_t done = 0;

	while (n - done >= sizeof(note)) {
		if (copy_from_user(&note, buf + done, sizeof(note)))
			return done ? done : -EFAULT;
		snd_queue(&note);
		done += sizeof(note);
	}
	if (qh != qt)
		snd_start();
	return done ? done : n;
}

static const struct file_operations snd_fops = {
	.owner = THIS_MODULE,
	.write = snd_write,
};

static struct miscdevice snd_misc = {
	.minor = MACPLUS_MINOR_SOUND,
	.name = "sound",
	.fops = &snd_fops,
	.mode = 0666,
};

static ssize_t vol_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	char s[4] = { '0' + volume, '\n' };

	return simple_read_from_buffer(buf, n, pos, s, 2);
}

static ssize_t vol_write(struct file *f, const char __user *buf, size_t n, loff_t *pos)
{
	char c;
	unsigned long flags;

	if (!n || get_user(c, buf))
		return -EFAULT;
	if (c < '0' || c > '7')
		return -EINVAL;
	local_irq_save(flags);
	volume = c - '0';
	if (playing && !volume) {
		qh = qt;
		snd_stop();
	} else if (playing)
		VIA_ORA = (VIA_ORA & ~0x07) | hw_of[volume];
	local_irq_restore(flags);
	return n;
}

static const struct proc_ops vol_ops = {
	.proc_read = vol_read,
	.proc_write = vol_write,
};

/* a short beep (NugTerm's bell, before /dev/sound) */
static ssize_t beep_write(struct file *f, const char __user *buf, size_t n, loff_t *pos)
{
	static const struct macplus_note b = { 880, 0, 120, 200, 1 };

	snd_queue(&b);
	snd_start();
	return n;
}

static const struct proc_ops beep_ops = {
	.proc_write = beep_write,
};

static int __init macplus_sound_init(void)
{
	misc_register(&snd_misc);
	proc_create("macplus_volume", 0644, NULL, &vol_ops);
	proc_create("macplus_beep", 0200, NULL, &beep_ops);
	return 0;
}
device_initcall(macplus_sound_init);
