// SPDX-License-Identifier: GPL-2.0
/*
 * Mac Plus floppy driver: 800K and 400K GCR disks in the internal (fd0)
 * and external (fd1) Sony drives, through the IWM.
 *
 * Character devices, not block devices: the block layer doesn't fit on the
 * boot floppy. /dev/fdN is the disk as 1600 512-byte blocks (800 for a
 * 400K disk) in the usual order (track, then side, then sector), the same
 * as a .dsk image, so dd and a shell script are enough to copy a disk.
 *
 * 400K or 800K: what the disk's sector headers say (their format byte),
 * looked at when it's first used after an open; a blank disk is 800K.
 * Opening for writing with O_TRUNC (dd of=..., a shell's >) makes it 800K
 * whatever it was; MACFD_SETSIDES chooses (floppysaver).
 *
 * Reading: with interrupts masked, capture the sectors as they pass under
 * the head, each into its own slot, for up to about two revolutions (one
 * is usually enough), then decode them with interrupts on. Whole track
 * sides are read into a cache, in whatever order the sectors come by.
 *
 * Writing always formats: a whole track side is encoded in memory, written
 * in one revolution (~150 ms, interrupts masked), then read back and
 * compared. That works on blank and differently formatted disks too.
 * Partly written track sides are completed from the disk first.
 *
 * Format, checksums and gaps as Apple's (see MAME's floppy formats); drive
 * control as in Inside Macintosh III and NetBSD's mac68k iwm driver.
 */
#include <linux/kernel.h>
#include <linux/bitops.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <linux/sched.h>
#include <uapi/linux/fd.h>
#include <uapi/linux/cdrom.h>
#include <asm/macplus.h>
#ifdef CONFIG_MACPLUS_RADIUS16
#include <asm/radius.h>
#endif
#include <asm/macplus_scsi.h>
#ifdef CONFIG_MACPLUS_HDROOT
#include <linux/mtd/mtd.h>
#endif

/* IWM lines (IM III-44) */
enum { PH0L, PH0H, PH1L, PH1H, PH2L, PH2H, PH3L, PH3H,
       MTROFF, MTRON, INTDRV, EXTDRV, Q6L, Q6H, Q7L, Q7H };

/* Drive registers: bit 0 CA2, bit 1 SEL, bit 2 CA0, bit 3 CA1 */
enum {
	/* sense (bit 7 of the IWM status; most are active low) */
	S_RDDATA0 = 0x01,	/* selects head 0 */
	S_NODISK = 0x02,	/* 0 = disk in */
	S_RDDATA1 = 0x03,	/* selects head 1 */
	S_STEPPING = 0x04,	/* 0 = still stepping */
	S_WRPROT = 0x06,	/* 0 = write protected */
	S_MOTOROFF = 0x08,	/* 0 = motor on */
	S_SINGLE = 0x09,	/* 0 = single-sided drive */
	S_NOTTK0 = 0x0A,	/* 0 = head at track 0 */
	S_NOTREADY = 0x0B,	/* 0 = ready */
	S_NODRIVE = 0x0D,	/* 0 = drive connected */
	/* commands (strobed with LSTRB) */
	C_DIRIN = 0x00, C_DIROUT = 0x01, C_STEP = 0x04,
	C_MOTORON = 0x08, C_MOTOROFF = 0x09, C_EJECT = 0x0D,
};

#define NDRIVES		2
#define TRACKS		80
#define MAXSECT		12
#define FORMAT_800K	0x22	/* double-sided, 2:1 interleave */
#define FORMAT_400K	0x02	/* single-sided, 2:1 interleave */
#define SECT_LEN	752	/* bytes per sector as written */
#define WBUF_LEN	(MAXSECT * SECT_LEN + 32)
/* > 1 revolution: 8 bytes per 16 us at 394 rpm in zone 0 is 9500 bytes */
#define ERASE_LEN(t)	((MAXSECT - (t) / 16) * SECT_LEN * 112 / 100)
#define BYTE_VIA_TICKS	13	/* one disk byte (~16.3 us) in VIA ticks */
#define MOTOR_IDLE	(2 * HZ)

int macplus_iwm_write_raw(const u8 *buf, int n, int period);
int macplus_gcr_decode(const u8 *p, u8 *out, u8 *tags, u8 *sums, const u8 *dec);
int macplus_iwm_read_track(u8 *slots, u8 *slotof, int count, int headers,
			   int *bytes);
#define SLOT_LEN	714	/* a captured sector: header 7, data field 706 (iwm.S) */

static const u8 gcr_enc[64] = {
	0x96, 0x97, 0x9a, 0x9b, 0x9d, 0x9e, 0x9f, 0xa6,
	0xa7, 0xab, 0xac, 0xad, 0xae, 0xaf, 0xb2, 0xb3,
	0xb4, 0xb5, 0xb6, 0xb7, 0xb9, 0xba, 0xbb, 0xbc,
	0xbd, 0xbe, 0xbf, 0xcb, 0xcd, 0xce, 0xcf, 0xd3,
	0xd6, 0xd7, 0xd9, 0xda, 0xdb, 0xdc, 0xdd, 0xde,
	0xdf, 0xe5, 0xe6, 0xe7, 0xe9, 0xea, 0xeb, 0xec,
	0xed, 0xee, 0xef, 0xf2, 0xf3, 0xf4, 0xf5, 0xf6,
	0xf7, 0xf9, 0xfa, 0xfb, 0xfc, 0xfd, 0xfe, 0xff,
};
static u8 gcr_dec[256];		/* 0xff = not a data byte */

/* Sync group: four 10-bit self-sync bytes as the IWM writes them */
static const u8 sync_group[6] = { 0xff, 0x3f, 0xcf, 0xf3, 0xfc, 0xff };

struct fd_drive {
	bool present;
	int sides;		/* the disk's: 2 (800K) or 1 (400K) */
	bool sides_known;	/* looked at (or chosen) since the open */
	int fmt_seen;		/* the last header's format byte, -1 none */
	int track;		/* where the head is; -1 = unknown */
	int users;
	struct miscdevice misc;
	char name[4];
};

static struct fd_drive drives[NDRIVES];
static DEFINE_MUTEX(fd_mutex);	/* one IWM: one operation at a time */
static int sel_unit = -1;	/* drive the IWM has selected */
static bool motor_on;
static struct delayed_work motor_work;

/* Track-side cache: one, for whichever drive used it last. */
static u8 *cache, *vbuf, *wbuf;
/* sectors as read_sectors captures them: the write buffer (re-encoded for
 * each write attempt), which nothing else uses meanwhile */
#define slots wbuf
static int c_unit = -1, c_track, c_side;
static u16 c_valid, c_dirty;

/*
 * How reads go, in detail (MACFD_RSTATS; floppysaver -c prints them): what
 * capture passes missed and why, and how much time the CPU had to spare in
 * iwm.S's copy loop. A pass is "fresh" if it's the first after the head
 * moved.
 */
static struct macfd_rstats {
	int passes, fresh, fresh_bad, later_bad;
	int missed;		/* wanted sectors a pass didn't capture at all */
	int badhdr;		/* captured, but the header's wrong */
	int gcr, sum, trailer;	/* the data field: a byte not GCR, checksum, DE AA */
	int gcr_at[4];		/* where the bad byte was, by quarter of the field */
	unsigned int waited;	/* polls of the IWM that found no byte yet, and */
	unsigned int copied;	/* the data-field bytes they were for */
	int settle_ms;		/* the wait after a seek (MACFD_SETTLE) */
} rst;
unsigned int macplus_iwm_waited;	/* (iwm.S adds to it) */
static bool fresh;		/* the head moved since the last pass */

static inline void iwm(int line)
{
	(void)IWM_REG(line);
}

static int nsect(int track)
{
	return MAXSECT - track / 16;
}

static unsigned int disk_bytes(int unit)
{
	return drives[unit].sides * 800 * 512;
}

/* Block number -> track, side, sector */
static void geometry(int sides, unsigned int block, int *track, int *side,
		     int *sector)
{
	int zone = 0, spt = MAXSECT;

	while (block >= 16 * sides * spt) {
		block -= 16 * sides * spt;
		zone++;
		spt--;
	}
	*track = zone * 16 + block / (sides * spt);
	*side = (block / spt) % sides;
	*sector = block % spt;
}

/* ---- drive control ---- */

static void sel_reg(int r)
{
	unsigned long flags;

	iwm(PH0H);
	iwm(PH1H);
	iwm(r & 1 ? PH2H : PH2L);
	local_irq_save(flags);
	if (r & 2)
		VIA_ORA |= VIA_PA_HEADSEL;
	else
		VIA_ORA &= ~VIA_PA_HEADSEL;
	local_irq_restore(flags);
	if (!(r & 4))
		iwm(PH0L);
	if (!(r & 8))
		iwm(PH1L);
}

/* Bit 7 of the selected drive register */
static int sense(int r)
{
	u8 v;

	sel_reg(r);
	iwm(Q6H);
	v = IWM_REG(Q7L);
	iwm(Q6L);
	return v & 0x80;
}

static void command(int r)
{
	sel_reg(r);
	iwm(PH3H);
	udelay(2);
	iwm(PH3L);
}

static void select_drive(int unit)
{
	bool was = sel_unit == unit;

	iwm(Q7L);
	iwm(Q6L);
	iwm(unit ? EXTDRV : INTDRV);
	iwm(MTRON);		/* enable the drive's control lines */
	sel_unit = unit;
	/*
	 * (a drive just enabled takes a moment to answer: booted from an
	 * HD20, the internal drive is off till we turn it on, and its "no
	 * drive" read at once said none on the real Plus)
	 */
	if (!was)
		udelay(20);
}

/* Wait for a sense line to read 'want' (0 or non-0), polling every ~0.1 ms */
static bool wait_sense(int r, bool want, unsigned int ms)
{
	unsigned int i;

	for (i = 0; i < ms * 10; i++) {
		if (!!sense(r) == want)
			return true;
		udelay(100);
	}
	return false;
}

static void motor_off_now(void)
{
	if (motor_on && sel_unit >= 0) {
		select_drive(sel_unit);
		command(C_MOTOROFF);
	}
	motor_on = false;
	iwm(MTROFF);
}

static void motor_work_fn(struct work_struct *w)
{
	mutex_lock(&fd_mutex);
	motor_off_now();
	mutex_unlock(&fd_mutex);
}

/* Select the drive, check for a disk, start the motor. */
static int drive_start(int unit)
{
	unsigned int i;

	cancel_delayed_work(&motor_work);
	if (sel_unit != unit && motor_on)
		motor_off_now();
	select_drive(unit);
	if (sense(S_NODISK))
		return -ENOMEDIUM;
	if (!motor_on || sense(S_MOTOROFF)) {
		command(C_MOTORON);
		motor_on = true;
		/* spin-up: the drive says ready when it is at speed */
		for (i = 0; i < 50 && sense(S_NOTREADY); i++)
			msleep(40);
		msleep(100);
	}
	return 0;
}

static void drive_idle(void)
{
	schedule_delayed_work(&motor_work, MOTOR_IDLE);
}

/*
 * One step of the head. Right after the step command the drive may not yet
 * say it's stepping (STEPPING 0), and its "done" then is the last step's:
 * a step issued before that one is over is lost (on a real Plus, from track
 * 79 back to 0 the head fell short of track 0). So: the stepping first, then
 * its end. (A drive that's done before we look costs the 2 ms.)
 */
static int step_once(void)
{
	command(C_STEP);
	wait_sense(S_STEPPING, 0, 2);
	return wait_sense(S_STEPPING, 1, 50) ? 0 : -EIO;
}

static int seek(int unit, int track)
{
	struct fd_drive *d = &drives[unit];
	int steps;

	if (d->track < 0) {
		int i;

		/* (up to twice across the disk: a step lost now and then
		 * mustn't leave the head short of track 0) */
		command(C_DIROUT);
		for (i = 0; i < 2 * TRACKS && sense(S_NOTTK0); i++)
			if (step_once())
				return -EIO;
		if (sense(S_NOTTK0)) {
			pr_err("%s: can't find track 0\n", d->name);
			return -EIO;
		}
		d->track = 0;
	}
	steps = track - d->track;
	if (!steps)
		return 0;
	command(steps > 0 ? C_DIRIN : C_DIROUT);
	for (steps = abs(steps); steps; steps--)
		if (step_once()) {
			d->track = -1;
			return -EIO;
		}
	d->track = track;
	/* settle and, crossing a zone, change speed */
	wait_sense(S_NOTREADY, 0, 1000);
	if (rst.settle_ms)
		msleep(rst.settle_ms);
	fresh = true;
	return 0;
}

static void select_head(int side)
{
	sel_reg(side ? S_RDDATA1 : S_RDDATA0);
}

/* ---- GCR ---- */

/*
 * Why the last data field failed (for the track's warning): 1 a byte that
 * isn't GCR, at 'at' (0 = the first after the sector byte); 2 the checksum,
 * computed sum[] against the recorded rec[]; 3 the trailer (not DE AA).
 */
static struct {
	int why, at, sec, off;
	u8 sum[3], rec[3], bytes[3];
} bad;

/* a byte that isn't GCR among the 4 at q: say where, for the warning */
static int bad_gcr(const u8 *p0, const u8 *q)
{
	int n;

	for (n = 0; n < 4 && !(gcr_dec[q[n]] & 0x80); n++)
		;
	bad.why = 1;
	bad.at = q + n - p0;
	memcpy(bad.bytes, q + n - 1, 3);
	return -1;
}

/*
 * Decode a data field: p is the first byte after D5 AA AD and the sector
 * byte. 175 groups of 4 GCR bytes (the last of 3) make 524 bytes: 12 tags,
 * which nothing uses, then the sector's 512; three running sums check them
 * (iwm.S: in C it took ~18 ms a sector, longer than a sector takes to pass).
 */
static int decode_data(const u8 *p, u8 *out)
{
	u8 tags[12], sums[3];
	unsigned int e0, e1, e2, e3;
	int i;

	if (macplus_gcr_decode(p, out, tags, sums, gcr_dec)) {
		for (i = 0; i < 699 && !(gcr_dec[p[i]] & 0x80); i++)
			;
		return bad_gcr(p, p + (i & ~3));
	}
	p += 699;
	e0 = gcr_dec[p[0]]; e1 = gcr_dec[p[1]];
	e2 = gcr_dec[p[2]]; e3 = gcr_dec[p[3]];
	if ((e0 | e1 | e2 | e3) & 0x80)
		return bad_gcr(p - 699, p);
	memcpy(bad.sum, sums, 3);
	bad.rec[0] = ((e0 << 2) & 0xc0) | e1;
	bad.rec[1] = ((e0 << 4) & 0xc0) | e2;
	bad.rec[2] = ((e0 << 6) & 0xc0) | e3;
	if (memcmp(bad.sum, bad.rec, 3)) {
		bad.why = 2;
		return -1;
	}
	if (p[4] != 0xde || p[5] != 0xaa) {
		bad.why = 3;
		memcpy(bad.bytes, p + 4, 2);
		return -1;
	}
	return 0;
}

static u8 *put_sync(u8 *p, int groups)
{
	while (groups--) {
		memcpy(p, sync_group, sizeof(sync_group));
		p += sizeof(sync_group);
	}
	return p;
}

/* One sector as written: SECT_LEN bytes. */
static u8 *encode_sector(u8 *p, int track, int side, int sector, const u8 *data,
			     u8 format)
{
	u8 sidebyte = (track >> 6 & 1) | (side ? 0x20 : 0);
	u8 ca = 0, cb = 0, cc = 0;
	int i, j = 0;

	p = put_sync(p, 4);
	*p++ = 0xd5; *p++ = 0xaa; *p++ = 0x96;
	*p++ = gcr_enc[track & 0x3f];
	*p++ = gcr_enc[sector];
	*p++ = gcr_enc[sidebyte];
	*p++ = gcr_enc[format & 0x3f];
	*p++ = gcr_enc[(track ^ sector ^ sidebyte ^ format) & 0x3f];
	*p++ = 0xde; *p++ = 0xaa; *p++ = 0xff;
	p = put_sync(p, 1);
	*p++ = 0xd5; *p++ = 0xaa; *p++ = 0xad;
	*p++ = gcr_enc[sector];

#define DATA_BYTE(k) ((k) < 12 ? 0 : data[(k) - 12])
	for (i = 0; i < 175; i++, j += 3) {
		u8 va = DATA_BYTE(j), vb = DATA_BYTE(j + 1);
		u8 vc = i != 174 ? DATA_BYTE(j + 2) : 0;
		unsigned int suma, sumb;

		cc = (cc << 1) | (cc >> 7);
		suma = ca + va + (cc & 1);
		ca = suma;
		va ^= cc;
		sumb = cb + vb + (suma >> 8);
		cb = sumb;
		vb ^= ca;
		if (i != 174)
			cc = cc + vc + (sumb >> 8);
		vc ^= cb;

		*p++ = gcr_enc[((va >> 2) & 0x30) | ((vb >> 4) & 0x0c) | ((vc >> 6) & 0x03)];
		*p++ = gcr_enc[va & 0x3f];
		*p++ = gcr_enc[vb & 0x3f];
		if (i != 174)
			*p++ = gcr_enc[vc & 0x3f];
	}
#undef DATA_BYTE
	*p++ = gcr_enc[((ca >> 2) & 0x30) | ((cb >> 4) & 0x0c) | ((cc >> 6) & 0x03)];
	*p++ = gcr_enc[ca & 0x3f];
	*p++ = gcr_enc[cb & 0x3f];
	*p++ = gcr_enc[cc & 0x3f];
	*p++ = 0xde; *p++ = 0xaa; *p++ = 0xff; *p++ = 0xff;
	return p;
}

/* ---- track sides ---- */

/*
 * Read the sectors in 'want' of the current track side into buf (sector n
 * at buf + n * 512). The head must be on the track already.
 */
/*
 * What the drive has had to do again, since boot (MACFD_STATS: Floppy
 * Saver says, so a slow drive or disk shows): writes the IWM couldn't keep
 * up with, writes that didn't read back right, track sides a read had to
 * capture again, sectors that wouldn't read at all.
 */
static struct macfd_stats {
	int write_errors, verify_fails, read_retries, unreadable;
	/* the last that failed for good: track, side, and how (1 a write the
	 * IWM couldn't keep up with, 2 a write that wouldn't read back, 3 a
	 * read); track -1: none yet */
	int fail_track, fail_side, fail_kind;
} stats = { .fail_track = -1 };

static void note_fail(int track, int side, int kind)
{
	stats.fail_track = track;
	stats.fail_side = side;
	stats.fail_kind = kind;
}


static u16 last_got;	/* the sectors read_sectors got before it failed */
static bool last_data_bad;	/* ...and it failed on the data (on the right
				 * track), not on the drive or the head */

/*
 * Read the sectors in 'want' of the current track side into buf (sector n
 * at buf + n * 512). The head must be on the track already.
 *
 * A pass captures sectors as they come by, each into its own slot, with
 * interrupts off (a timer tick would cost one) and nothing decoded between
 * them -- the next sector's header is only a few bytes behind the last
 * one's data. Then the slots are decoded; any that fail are captured again.
 * (Decoding each sector as it came, and capturing past its end, missed the
 * next ones: a track side took 4-5 revolutions, 600-800 ms.)
 */
static int read_sectors(int unit, int track, int side, u16 want, u8 *buf)
{
	int ns = nsect(track), passes = 0, nodata = 0, wrong = 0, k;
	int seen_trk = -1, seen_side = -1, badhdr = 0, baddata = 0, nomark = 0;
	u16 got = 0;
	static u8 slotof[256];

	last_data_bad = false;
	select_head(side);
	while (want & ~got) {
		u16 cap = 0, todo = want & ~got;
		unsigned short sr;
		unsigned int mark;
		int bytes = 0, r = 0;

		if (passes)
			stats.read_retries++;
		if (++passes > 12) {
			stats.unreadable += hweight16(want & ~got);
			note_fail(track, side, 3);
			pr_warn("fd%d: t%d s%d: got %03x of %03x: nodata %d nomark %d badhdr %d baddata %d wrong %d (saw t%d s%d)\n",
				unit, track, side, got, want, nodata, nomark, badhdr,
				baddata, wrong, seen_trk, seen_side);
			if (bad.why == 1)
				pr_warn("fd%d: s%d: not GCR at %d: %02x %02x %02x\n",
					unit, bad.sec, bad.at,
					bad.bytes[0], bad.bytes[1], bad.bytes[2]);
			else if (bad.why == 2)
				pr_warn("fd%d: s%d: checksum %02x %02x %02x, recorded %02x %02x %02x\n",
					unit, bad.sec, bad.sum[0], bad.sum[1], bad.sum[2],
					bad.rec[0], bad.rec[1], bad.rec[2]);
			else if (bad.why == 3)
				pr_warn("fd%d: s%d: trailer %02x %02x\n",
					unit, bad.sec, bad.bytes[0], bad.bytes[1]);
			last_got = got;
			last_data_bad = true;
			return -EIO;
		}
		memset(slotof, 0, sizeof(slotof));
		for (k = 0; k < ns; k++)
			if (todo & (1 << k))
				slotof[gcr_enc[k]] = k + 1;

		/* capture: up to ~2 revolutions' worth of headers, all in
		 * iwm.S (there's no time to come back here between sectors) */
		iwm(Q6L);
		sr = macplus_hard_irq_save();
		mark = macplus_tick_mark();
#ifdef CONFIG_MACPLUS_RADIUS16
		{
			unsigned long cstate = radius_cache_suspend();
			r = macplus_iwm_read_track(slots, slotof, hweight16(todo),
						   2 * ns + 4, &bytes);
			radius_cache_resume(cstate);
		}
#else
		r = macplus_iwm_read_track(slots, slotof, hweight16(todo),
					   2 * ns + 4, &bytes);
#endif
		macplus_tick_catchup(mark, (unsigned long)bytes * BYTE_VIA_TICKS);
		macplus_hard_irq_restore(sr);
		if (r == 2)
			nomark++;
		rst.passes++;
		if (fresh)
			rst.fresh++;
		for (k = 0; k < ns; k++)
			if (!(todo & (1 << k)))
				;
			else if (slotof[gcr_enc[k]])
				rst.missed++;
			else
				rst.copied += 706;	/* (iwm.S: the data field) */
		for (k = 0; k < ns; k++) {
			u8 *sl = slots + k * SLOT_LEN, h0, h1, h2, h3, h4;

			if (!(todo & (1 << k)) || slotof[gcr_enc[k]])
				continue;	/* not wanted, or not stored */
			h0 = gcr_dec[sl[0]]; h1 = gcr_dec[sl[1]];
			h2 = gcr_dec[sl[2]]; h3 = gcr_dec[sl[3]];
			h4 = gcr_dec[sl[4]];
			if ((h0 | h1 | h2 | h3 | h4) & 0x80 || sl[5] != 0xde ||
			    ((h0 ^ h1 ^ h2 ^ h3) & 0x3f) != h4) {
				badhdr++;
				rst.badhdr++;
				continue;
			}
			seen_trk = h0 | (h2 & 1) << 6;
			seen_side = !!(h2 & 0x20);
			drives[unit].fmt_seen = h3;
			if (seen_trk != track || seen_side != side) {
				r = -1;		/* the head is elsewhere */
				break;
			}
			if (h1 != k || gcr_dec[sl[7]] != k)
				continue;
			cap |= 1 << k;
		}

		if (r == 1 && !cap) {
			/* nothing at all, three passes running: no disk, or blank */
			if (++nodata >= 3) {
				pr_warn("fd%d: t%d s%d: no data\n", unit, track, side);
				last_got = got;
				last_data_bad = true;
				return -EIO;
			}
			continue;
		}
		nodata = 0;
		if (r == -1) {
			/* lost track of the head: recalibrate and try again */
			if (++wrong > 2) {
				pr_warn("fd%d: t%d s%d: the head reads t%d s%d\n",
					unit, track, side, seen_trk, seen_side);
				return -EIO;
			}
			drives[unit].track = -1;
			if (seek(unit, track))
				return -EIO;
			select_head(side);
			continue;
		}
		/* decode what was captured */
		for (k = 0; k < ns; k++) {
			if (!(cap & (1 << k)))
				continue;
			bad.why = 0;
			if (decode_data(slots + k * SLOT_LEN + 8, buf + k * 512) == 0)
				got |= 1 << k;
			else {
				bad.sec = k;
				baddata++;
				if (bad.why == 1) {
					rst.gcr++;
					rst.gcr_at[clamp(bad.at, 0, 699) * 4 / 700]++;
				} else if (bad.why == 2)
					rst.sum++;
				else
					rst.trailer++;
			}
		}
		if (todo & ~got) {
			if (fresh)
				rst.fresh_bad++;
			else
				rst.later_bad++;
		}
		fresh = false;
		cond_resched();
	}
	return 0;
}

/*
 * Format and write the whole cached track side, then verify it: all its
 * sectors but those in 'lost' (unreadable before: see flush_cache).
 */
static int write_trackside(int unit, u16 lost)
{
	int ns = nsect(c_track), slot, sector, tries, r = -EIO, kind = 2;
	u8 order[MAXSECT];
	u8 *p;

	/* 2:1 interleave: 0, 6, 1, 7, ... for 12 sectors */
	memset(order, 0xff, sizeof(order));
	for (sector = 0, slot = 0; sector < ns; sector++) {
		order[slot] = sector;
		slot += 2;
		if (slot >= ns)
			slot = 1;
	}
	/* (on a real Plus a write that won't read back is mostly one sector,
	 * a different one each time -- a bit read late in a long run of the
	 * same byte -- so it's worth a few more tries) */
	for (tries = 0; tries < 8; tries++) {
		unsigned short sr;
		unsigned int mark;
		int w;

		/* (each time: the verify's read_sectors uses wbuf too) */
		p = put_sync(wbuf, 1);
		for (slot = 0; slot < ns; slot++)
			p = encode_sector(p, c_track, c_side, order[slot],
					  cache + order[slot] * 512,
					  drives[unit].sides == 2 ? FORMAT_800K : FORMAT_400K);
		p = put_sync(p, 2);
		*p++ = 0xff;
		*p++ = 0xff;

		if (seek(unit, c_track))
			return -EIO;
		select_head(c_side);
		if (!sense(S_WRPROT))
			return -EROFS;
		select_head(c_side);
		/*
		 * Erase first: sync for more than a revolution, whatever the drive
		 * speed. The sectors then cover ~97% of the track and leave only
		 * sync behind, not stale sectors from an earlier format.
		 */
		/* in two halves: MAME mangles a single write longer than a turn */
		sr = macplus_hard_irq_save();
		mark = macplus_tick_mark();
#ifdef CONFIG_MACPLUS_RADIUS16
		{
			unsigned long cstate = radius_cache_suspend();
			w = macplus_iwm_write_raw(sync_group, ERASE_LEN(c_track) / 2,
						  sizeof(sync_group)) ||
			    macplus_iwm_write_raw(sync_group, ERASE_LEN(c_track) / 2,
						  sizeof(sync_group));
			radius_cache_resume(cstate);
		}
#else
		w = macplus_iwm_write_raw(sync_group, ERASE_LEN(c_track) / 2,
					  sizeof(sync_group)) ||
		    macplus_iwm_write_raw(sync_group, ERASE_LEN(c_track) / 2,
					  sizeof(sync_group));
#endif
		macplus_tick_catchup(mark, ERASE_LEN(c_track) * BYTE_VIA_TICKS);
		macplus_hard_irq_restore(sr);
		if (!w) {
			sr = macplus_hard_irq_save();
			mark = macplus_tick_mark();
#ifdef CONFIG_MACPLUS_RADIUS16
			{
				unsigned long cstate = radius_cache_suspend();
				w = macplus_iwm_write_raw(wbuf, p - wbuf, p - wbuf);
				radius_cache_resume(cstate);
			}
#else
			w = macplus_iwm_write_raw(wbuf, p - wbuf, p - wbuf);
#endif
			macplus_tick_catchup(mark, (p - wbuf) * BYTE_VIA_TICKS);
			macplus_hard_irq_restore(sr);
		}
		if (w) {
			stats.write_errors++;
			kind = 1;
			pr_warn("%s: write error %d on track %d side %d\n",
				drives[unit].name, w, c_track, c_side);
			continue;
		}
		r = read_sectors(unit, c_track, c_side, ((1 << ns) - 1) & ~lost, vbuf);
		if (!r) {
			for (sector = 0; sector < ns; sector++)
				if (!(lost & 1 << sector) &&
				    memcmp(vbuf + sector * 512, cache + sector * 512, 512))
					break;
			if (sector == ns)
				return 0;
		}
		stats.verify_fails++;
		kind = 2;
		pr_warn("%s: verify failed on track %d side %d\n",
			drives[unit].name, c_track, c_side);
		r = -EIO;
	}
	note_fail(c_track, c_side, kind);
	return r;
}

static int flush_cache(void)
{
	int ns, r, k;
	u16 lost = 0;

	if (!c_dirty)
		return 0;
	ns = nsect(c_track);
	r = drive_start(c_unit);
	if (!r)
		r = seek(c_unit, c_track);
	/*
	 * Sectors nobody wrote come from the disk. One that won't read has
	 * lost its data already: it's written as zeros, and not checked, so
	 * that a bad sector (one Floppy Saver set aside, say) doesn't make the
	 * good ones on its track unwritable.
	 */
	if (!r && c_valid != (1 << ns) - 1) {
		u16 want = ((1 << ns) - 1) & ~c_valid;

		last_got = 0;
		r = read_sectors(c_unit, c_track, c_side, want, cache);
		if (r == -EIO && last_data_bad) {
			lost = want & ~last_got;
			for (k = 0; k < ns; k++)
				if (lost & 1 << k)
					memset(cache + k * 512, 0, 512);
			pr_warn("%s: track %d side %d: unreadable sectors %03x written as zeros\n",
				drives[c_unit].name, c_track, c_side, lost);
			r = 0;
		}
	}
	if (!r)
		r = write_trackside(c_unit, lost);
	c_dirty = 0;
	if (r)
		c_unit = -1;	/* what's on the disk is unknown now */
	else
		c_valid = (1 << ns) - 1;
	return r;
}

/*
 * The track buffers (32 KB, one piece of 16): only while a drive is open,
 * and first needed -- not for the file manager's look for a disk every 2 s.
 */
static int need_bufs(void)
{
	if (cache)
		return 0;
	cache = kmalloc(MAXSECT * 512, GFP_KERNEL);
	vbuf = kmalloc(MAXSECT * 512, GFP_KERNEL);
	wbuf = kmalloc(WBUF_LEN, GFP_KERNEL);
	if (cache && vbuf && wbuf)
		return 0;
	kfree(cache); kfree(vbuf); kfree(wbuf);
	cache = vbuf = wbuf = NULL;
	return -ENOMEM;
}

static void free_bufs(void)
{
	kfree(cache); kfree(vbuf); kfree(wbuf);
	cache = vbuf = wbuf = NULL;
	c_unit = -1;
	c_dirty = 0;
}

/* Make the cache hold (unit, track, side); read sectors in 'need'. */
static int load(int unit, int track, int side, u16 need)
{
	int r;

	if (need_bufs())
		return -ENOMEM;

	if (c_unit != unit || c_track != track || c_side != side) {
		r = flush_cache();
		if (r)
			return r;
		c_unit = unit;
		c_track = track;
		c_side = side;
		c_valid = c_dirty = 0;
	}
	need &= ~c_valid;
	if (!need)
		return 0;
	r = drive_start(unit);
	if (!r)
		r = seek(unit, track);
	if (!r) {
		last_got = 0;
		r = read_sectors(unit, track, side, ((1 << nsect(track)) - 1) & ~c_valid,
				 cache);
		/* a sector that won't read fails only reads of it, not the
		 * whole track's: keep what was read */
		if (r == -EIO) {
			c_valid |= last_got;
			if (!(need & ~c_valid))
				return 0;
		}
	}
	if (r)
		return r;
	c_valid = (1 << nsect(track)) - 1;
	return 0;
}

/*
 * 400K or 800K? A sector header's format byte says (bit 5: two sides):
 * track 0 side 0 read, which the cache keeps. A disk that won't read
 * (blank, or not a Mac disk) counts as 800K.
 */
static void find_sides(int unit)
{
	struct fd_drive *d = &drives[unit];

	if (d->sides_known)
		return;
	d->sides_known = true;
	d->sides = 2;
	if (c_unit == unit) {
		if (flush_cache())
			return;
		c_unit = -1;
	}
	d->fmt_seen = -1;
	load(unit, 0, 0, 1);
	if (d->fmt_seen >= 0 && !(d->fmt_seen & 0x20))
		d->sides = 1;
	drive_idle();
}

/* ---- file operations ---- */

static int unit_of(struct file *f)
{
	struct miscdevice *m = f->private_data;

	return m == &drives[0].misc ? 0 : 1;
}

static int fd_open(struct inode *inode, struct file *f)
{
	int unit = unit_of(f);
	int r = 0;

	mutex_lock(&fd_mutex);
	/*
	 * A plain open needs a disk in the drive (so a script can wait for
	 * one with "until : </dev/fd0; do sleep 1; done"); O_NONBLOCK opens,
	 * as eject's, always succeed.
	 */
	if (!r && !(f->f_flags & O_NONBLOCK)) {
		cancel_delayed_work(&motor_work);
		if (motor_on && sel_unit != unit)
			motor_off_now();
		select_drive(unit);
		if (sense(S_NODISK))
			r = -ENOMEDIUM;
		if (!motor_on)
			iwm(MTROFF);
		else
			drive_idle();
	}
	if (!r) {
		drives[unit].users++;
		/* the disk may have been changed since the last open */
		if (c_unit == unit && !c_dirty)
			c_unit = -1;
		if (!(f->f_flags & O_NONBLOCK) && !c_dirty)
			drives[unit].sides_known = false;
		/* a whole new disk being written: 800K */
		if ((f->f_flags & O_TRUNC) && (f->f_mode & FMODE_WRITE) &&
		    !(c_unit == unit && c_dirty)) {
			drives[unit].sides = 2;
			drives[unit].sides_known = true;
		}
	}
	mutex_unlock(&fd_mutex);
	return r;
}

static int fd_release(struct inode *inode, struct file *f)
{
	int unit = unit_of(f), r;

	mutex_lock(&fd_mutex);
	r = c_unit == unit ? flush_cache() : 0;
	if (r)
		pr_err("%s: data lost writing track %d side %d (%d)\n",
		       drives[unit].name, c_track, c_side, r);
	drives[unit].users--;
	if (!drives[0].users && !drives[1].users)
		free_bufs();
	drive_idle();
	mutex_unlock(&fd_mutex);
	return 0;
}

static ssize_t fd_rw(struct file *f, char __user *ubuf, size_t count,
		     loff_t *ppos, bool write)
{
	int unit = unit_of(f);
	ssize_t done = 0;
	int r = 0;
	unsigned int size;

	mutex_lock(&fd_mutex);
	find_sides(unit);
	size = disk_bytes(unit);
	if (*ppos >= size) {
		mutex_unlock(&fd_mutex);
		return write && count ? -ENOSPC : 0;
	}
	count = min_t(size_t, count, size - *ppos);
	while (count) {
		unsigned int block = *ppos >> 9, off = *ppos & 511;
		size_t n = min_t(size_t, count, 512 - off);
		int track, side, sector, ns;
		u8 *s;

		geometry(drives[unit].sides, block, &track, &side, &sector);
		ns = nsect(track);
		/* a write of a whole sector needn't read it first */
		r = load(unit, track, side, write && n == 512 ? 0 : 1 << sector);
		if (r)
			break;
		s = cache + sector * 512 + off;
		if (write) {
			if (copy_from_user(s, ubuf, n)) {
				r = -EFAULT;
				break;
			}
			c_valid |= 1 << sector;
			c_dirty |= 1 << sector;
			/* a complete track side goes out now, so errors reach write() */
			if (c_dirty == (1 << ns) - 1 && c_valid == c_dirty) {
				r = flush_cache();
				if (r)
					break;
			}
		} else if (copy_to_user(ubuf, s, n)) {
			r = -EFAULT;
			break;
		}
		ubuf += n;
		*ppos += n;
		count -= n;
		done += n;
	}
	drive_idle();
	mutex_unlock(&fd_mutex);
	return done ? done : r;
}

static ssize_t fd_read(struct file *f, char __user *buf, size_t count, loff_t *ppos)
{
	return fd_rw(f, buf, count, ppos, false);
}

static ssize_t fd_write(struct file *f, const char __user *buf, size_t count,
			loff_t *ppos)
{
	return fd_rw(f, (char __user *)buf, count, ppos, true);
}

static loff_t fd_llseek(struct file *f, loff_t off, int whence)
{
	int unit = unit_of(f);
	unsigned int size;

	mutex_lock(&fd_mutex);
	if (whence == SEEK_END)
		find_sides(unit);
	size = disk_bytes(unit);
	mutex_unlock(&fd_mutex);
	return fixed_size_llseek(f, off, whence, size);
}

static int fd_eject(int unit)
{
	int r = c_unit == unit ? flush_cache() : 0;

	if (c_unit == unit)
		c_unit = -1;
	cancel_delayed_work(&motor_work);
	select_drive(unit);
	if (!sense(S_NODISK)) {
		command(C_MOTOROFF);
		motor_on = false;
		sel_reg(C_EJECT);
		iwm(PH3H);
		msleep(750);
		iwm(PH3L);
		msleep(250);
	}
	iwm(MTROFF);
	drives[unit].track = -1;
	return r;
}

/*
 * FDEJECT / CDROMEJECT: flush and eject (BusyBox eject uses CDROMEJECT).
 * FDGETDRVSTAT-like status as an int: bit 0 disk in, bit 1 write protected.
 */
#define MACFD_STATUS	_IOR(2, 0x60, int)
/* MACFD_SIDES: the disk's sides (1 400K, 2 800K); MACFD_SETSIDES: write as */
#define MACFD_SIDES	_IOR(2, 0x61, int)
#define MACFD_SETSIDES	_IOW(2, 0x62, int)
#define MACFD_STATS	_IOR(2, 0x63, struct macfd_stats)
/* MACFD_RSTATS: how reads went, in detail; MACFD_SETTLE: ms to wait after a seek */
#define MACFD_RSTATS	_IOR(2, 0x64, struct macfd_rstats)
#define MACFD_SETTLE	_IOW(2, 0x65, int)

static long fd_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	int unit = unit_of(f), r = 0, st = 0;

	mutex_lock(&fd_mutex);
	switch (cmd) {
	case FDEJECT:
	case CDROMEJECT:
		r = fd_eject(unit);
		break;
	case FDFLUSH:
	case BLKFLSBUF:
		r = c_unit == unit ? flush_cache() : 0;
		break;
	case MACFD_STATS:
		r = copy_to_user((void __user *)arg, &stats, sizeof(stats)) ? -EFAULT : 0;
		break;
	case MACFD_RSTATS:
		rst.waited = macplus_iwm_waited;
		r = copy_to_user((void __user *)arg, &rst, sizeof(rst)) ? -EFAULT : 0;
		break;
	case MACFD_SETTLE:
		if (arg > 500)
			r = -EINVAL;
		else
			rst.settle_ms = arg;
		break;
	case MACFD_SIDES:
		find_sides(unit);
		r = put_user(drives[unit].sides, (int __user *)arg);
		break;
	case MACFD_SETSIDES:
		if (arg != 1 && arg != 2) {
			r = -EINVAL;
			break;
		}
		if (c_unit == unit) {
			r = flush_cache();
			c_unit = -1;
		}
		drives[unit].sides = arg;
		drives[unit].sides_known = true;
		break;
	case MACFD_STATUS:
		cancel_delayed_work(&motor_work);
		if (motor_on && sel_unit != unit)
			motor_off_now();
		select_drive(unit);
		if (!sense(S_NODISK))
			st |= 1;
		if (!sense(S_WRPROT))
			st |= 2;
		if (!motor_on)
			iwm(MTROFF);
		else
			drive_idle();
		r = put_user(st, (int __user *)arg);
		break;
	default:
		r = -ENOTTY;
	}
	mutex_unlock(&fd_mutex);
	return r;
}

static int fd_fsync(struct file *f, loff_t a, loff_t b, int datasync)
{
	int unit = unit_of(f), r;

	mutex_lock(&fd_mutex);
	r = c_unit == unit ? flush_cache() : 0;
	mutex_unlock(&fd_mutex);
	return r;
}

static const struct file_operations fd_fops = {
	.owner		= THIS_MODULE,
	.open		= fd_open,
	.release	= fd_release,
	.read		= fd_read,
	.write		= fd_write,
	.llseek		= fd_llseek,
	.unlocked_ioctl	= fd_ioctl,
	.fsync		= fd_fsync,
};

/*
 * ---- The HD20: /dev/hd0 ----
 *
 * Apple's HD20 (and the Floppy Emu in its HD20 mode) is a "directly
 * connected disk" on the external drive port, which talks over the same
 * IWM, at the floppy's bit rate, with its own protocol (Apple's DCD;
 * written up in lampmerchant's tashnotes, macintosh/floppy/dcd/). The
 * Plus ROM's .Sony driver speaks it (the code from $419400), and this
 * does as it does:
 *
 * - The phase lines CA2 CA1 CA0 make a state, changed one line at a time:
 *   2 (CA1) is idle, where the sense line is the drive's handshake (0:
 *   asserted); 3 (CA1 CA0) asks to send (the handshake, again); 1 (CA0)
 *   is the transfer; 4 (CA2) resets it; in 5 the sense line is 0, in 6
 *   and 7 1 (a floppy drive's "no drive", in 7, is 0): how it's found.
 * - Mac to drive: in 2 the drive's not busy (1); 3, and wait for its
 *   handshake (0); 1, and write 0xAA, 0x80 + the groups sent, 0x80 + the
 *   groups wanted back, the groups, two 0s; 3, read mode, wait for the
 *   handshake to go (1); 2.
 * - Drive to Mac: in 2 its handshake (0) says it has the answer; 3, 1,
 *   0xAA, the groups; 3, the handshake gone (1); 2.
 * - The bytes go in groups: seven, each shifted right with the top bit
 *   set, and an eighth of their low bits (the first's in bit 0), its top
 *   bit set -- from the drive after the seven, from the Mac BEFORE them
 *   (the ROM's send). The last byte of a payload makes them all sum to 0.
 * - Read: 00, count, the block (3 bytes), 00, sum; per block back: 80,
 *   left, status (4: all 0 is fine), tags (20), data (512), sum. Write:
 *   01, 1, the block, 00, tags, data, sum; back: 81, 1, status, sum.
 *   Controller status: 03 00 00 00 00 00 sum; back 83 ... (343 bytes):
 *   byte 10 its characteristics (bit 3: write-protected), 11-13 its size
 *   in blocks.
 *
 * Tried with a real Plus and a Floppy Emu (no emulator here has an HD20):
 * it works. Each step that can fail times out, and says which (hd_fail).
 */
int macplus_dcd_send(const u8 *wire, int n);
int macplus_dcd_recv(u8 *buf, int n);

#define HD_SECT_GROUPS	77		/* 539 bytes: a block's payload */
#define HD_STAT_GROUPS	49		/* 343: the controller status */
#define HD_WIRE_LEN	(3 + HD_SECT_GROUPS * 8 + 2)
#define HD_MAXREAD	16		/* blocks in one read command */
/*
 * HD_PATIENCE: a drive's answer waited for up to 10 s, not 2. The Floppy
 * Emu reads its SD card, now and then slowly (a part of the image far from
 * the last); given up on, it answered anyway, out of step with us from then
 * on: every command after failed, and after a restart the ROM's own was a
 * "BAD CMD" to it.
 */

static struct {
	bool present, ro;
	bool vmac;			/* Mini vMac's disk, not an HD20 (below) */
	int scsi;			/* a SCSI disk's ID (below), or -1 */
	u32 base;			/* (SCSI: its HFS partition's first block) */
	u32 blocks;
	u32 total_blocks;		/* full disk capacity in 512-byte blocks */
	int users;
	int last_err;			/* what went wrong last (see hd_fail) */
	struct miscdevice misc;
	u8 *wire;			/* HD_WIRE_LEN */
	u8 *pay;			/* HD_SECT_GROUPS * 7 */
	u8 *buf;			/* HD_MAXREAD * 512 */
} hd = { .scsi = -1 };

/* talking DCD (an HD20), not Mini vMac or SCSI */
static inline bool hd_dcd(void)
{
	return !hd.vmac && hd.scsi < 0;
}

static int hd_sense(void)
{
	u8 v;

	iwm(Q6H);
	v = IWM_REG(Q7L);
	iwm(Q6L);
	return !!(v & 0x80);
}

/*
 * The sense line to read 'want', polled (interrupts on) for up to ms,
 * never asleep. Asleep between looks, this process could be off the CPU a
 * whole time slice (the kernel doesn't preempt; and a sleep's a tick at
 * least, 80 ms in game mode): the drive's answer came and went unseen,
 * "step 6", and the Floppy Emu was mute after. A read from its SD card can
 * take seconds now and then (an image's far part): it was looked for
 * without sleeping for 3 s, then asleep -- and on a real Plus, after
 * closing a game and opening another, a read failed so (2026-12-08). The
 * machine's only busy while a slow read is waited for.
 */
static bool hd_wait(int want, unsigned int ms)
{
	unsigned long end = jiffies + msecs_to_jiffies(ms) + 1;

	for (;;) {
		if (hd_sense() == want)
			return true;
		if (time_after(jiffies, end))
			return false;
		udelay(20);
	}
}

/*
 * The drive selected, then in state 2 (idle); the floppies' motor off
 * first. As the ROM (its $418934, then $4194EA): enabled with the lines in
 * state 7 (CA2 CA1 CA0 high, SEL low), then 7 -> 6 -> 2.
 */
static void hd_select(void)
{
	unsigned long flags;

	cancel_delayed_work(&motor_work);
	if (motor_on)
		motor_off_now();
	iwm(MTROFF);
	iwm(Q7L);
	iwm(Q6L);
	iwm(PH3L);
	iwm(PH2H);
	iwm(PH1H);
	iwm(PH0H);
	local_irq_save(flags);
	VIA_ORA &= ~VIA_PA_HEADSEL;
	local_irq_restore(flags);
	iwm(EXTDRV);
	iwm(MTRON);
	udelay(20);
	iwm(PH0L);			/* 7 -> 6 */
	iwm(PH2L);			/* 6 -> 2 */
	sel_unit = -1;			/* (a floppy's selected afresh) */
}

static void hd_deselect(void)
{
	iwm(MTROFF);			/* (as the ROM, after each command) */
}

/*
 * Reset it (state 4 a while), as the ROM does: from 2 by 6, and back --
 * after letting go of it a moment first (its enable line off), which a
 * drive confused mid-transfer may need to start over.
 */
static void hd_reset(void)
{
	hd_deselect();
	msleep(200);
	hd_select();
	iwm(PH2H);			/* 2 -> 6 */
	iwm(PH1L);			/* 6 -> 4 */
	msleep(50);
	iwm(PH1H);			/* 4 -> 6 */
	iwm(PH2L);			/* 6 -> 2 */
	msleep(300);
	hd_wait(1, 2000);
}

static int hd_fail(int step)
{
	hd.last_err = step;
	pr_info("hd0: step %d failed (sense now %d)\n", step, hd_sense());
	return -EIO;
}

static int hd_send(const u8 *pay, int groups, int back)
{
	u8 *w = hd.wire;
	unsigned short sr;
	int g, i, r;
	bool done;

	*w++ = 0xaa;
	*w++ = 0x80 + groups;
	*w++ = 0x80 + back;
	/*
	 * Each group: from the Mac, its byte of low bits FIRST, then the
	 * seven (the ROM's send, $419AFC: d4 written before d1); from the
	 * drive, the seven then the low bits (hd_recv). (Sent the drive's way
	 * round, the Floppy Emu took the command and never answered.)
	 */
	for (g = 0; g < groups; g++, pay += 7) {
		u8 low = 0x80;

		for (i = 0; i < 7; i++)
			low |= (pay[i] & 1) << i;
		*w++ = low;
		for (i = 0; i < 7; i++)
			*w++ = 0x80 | pay[i] >> 1;
	}
	*w++ = 0;
	*w++ = 0;
	if (!hd_wait(1, 1000))
		return hd_fail(1);	/* busy */
	iwm(PH0H);			/* 2 -> 3 */
	if (!hd_wait(0, 5000)) {
		iwm(PH0L);
		return hd_fail(2);	/* no handshake */
	}
	sr = macplus_hard_irq_save();
	r = macplus_dcd_send(hd.wire, w - hd.wire);
	macplus_hard_irq_restore(sr);
	done = hd_wait(1, 100);
	if (r || !done)
		pr_info("hd0: sent %d bytes (%d groups, %d wanted back): %d, handshake %s\n",
			(int)(w - hd.wire), groups, back, r, done ? "gone" : "still there");
	iwm(PH0L);			/* 3 -> 2 */
	if (r)
		return hd_fail(2 + r);	/* 3 the IWM stuck, 4 underrun */
	return done ? 0 : hd_fail(5);
}

/* An answer of 'groups' into hd.pay: 0, or -EIO (checksum, timeout...) */
static int hd_recv(int groups, unsigned int ms)
{
	unsigned short sr;
	u8 *w = hd.wire, *p = hd.pay, sum = 0;
	int g, i, r;
	bool done;

	if (!hd_wait(0, ms))
		return hd_fail(6);	/* no answer */
	sr = macplus_hard_irq_save();
	r = macplus_dcd_recv(hd.wire, groups * 8);
	macplus_hard_irq_restore(sr);
	done = hd_wait(1, 100);
	iwm(PH0L);			/* 3 -> 2 */
	if (r)
		return hd_fail(6 + r);	/* 7 no sync, 8 a byte missing */
	if (!done)
		return hd_fail(9);
	for (g = 0; g < groups; g++, w += 8)
		for (i = 0; i < 7; i++) {
			*p = w[i] << 1 | ((w[7] >> i) & 1);
			sum += *p++;
		}
	return sum ? hd_fail(10) : 0;
}

static void hd_sum(u8 *pay, int n)
{
	u8 sum = 0;
	int i;

	for (i = 0; i < n - 1; i++)
		sum += pay[i];
	pay[n - 1] = -sum;
}

static void hd_cmd(u8 *pay, u8 id, u8 count, u32 block)
{
	pay[0] = id;
	pay[1] = count;
	pay[2] = block >> 16;
	pay[3] = block >> 8;
	pay[4] = block;
	pay[5] = 0;
}

static int hd_status(void)
{
	u8 *p = hd.pay;
	int r;

	hd_cmd(p, 0x03, 0, 0);
	p[2] = p[3] = p[4] = 0;
	hd_sum(p, 7);
	r = hd_send(p, 1, HD_STAT_GROUPS);
	if (!r)
		r = hd_recv(HD_STAT_GROUPS, 5000);
	if (r)
		return r;
	if (p[0] != 0x83)
		return hd_fail(11);
	hd.ro = p[10] & 0x08;
	hd.blocks = p[11] << 16 | p[12] << 8 | p[13];
	return 0;
}

/* n (<= HD_MAXREAD) blocks from 'block' to hd.buf */
static int hd_read(u32 block, int n)
{
	u8 *p = hd.pay;
	int i, r;

	hd_cmd(p, 0x00, n, block);
	hd_sum(p, 7);
	r = hd_send(p, 1, HD_SECT_GROUPS);
	for (i = 0; !r && i < n; i++) {
		r = hd_recv(HD_SECT_GROUPS, 10000);	/* (see HD_PATIENCE) */
		if (r)
			break;
		if (p[0] != 0x80 || p[1] != n - i)
			r = hd_fail(12);
		else if (p[2] | p[3] | p[4] | p[5])
			r = hd_fail(13);	/* the drive's error */
		else
			memcpy(hd.buf + i * 512, p + 26, 512);
	}
	return r;
}

/* One block from hd.buf + off */
static int hd_write(u32 block, unsigned int off)
{
	u8 *p = hd.pay;
	int r;

	hd_cmd(p, 0x01, 1, block);
	memset(p + 6, 0, 20);		/* the tags */
	memcpy(p + 26, hd.buf + off, 512);
	hd_sum(p, HD_SECT_GROUPS * 7);
	r = hd_send(p, HD_SECT_GROUPS, 1);
	if (!r)
		r = hd_recv(1, 10000);
	if (r)
		return r;
	if (p[0] != 0x81)
		return hd_fail(14);
	return (p[2] | p[3] | p[4] | p[5]) ? hd_fail(15) : 0;
}

/*
 * Again after a reset, if it went wrong (a lost byte, a glitch, an answer
 * missed): up to three times, each after a longer rest, and its status
 * asked for first -- a command and answer to get back in step with it (a
 * drive that answered late, or not at all, may need a while to be ready
 * for the next).
 */
static int hd_retry(int (*op)(u32, int), u32 block, int n)
{
	int r = op(block, n), k;

	for (k = 1; r && k <= 3; k++) {
		pr_warn("hd0: block %u: error %d, retrying (%d)\n", block, hd.last_err, k);
		hd_reset();
		msleep(500 * k);
		if (hd_status())
			continue;
		r = op(block, n);
	}
	if (r)
		pr_err("hd0: block %u: error %d\n", block, hd.last_err);
	return r;
}

static int hd_write1(u32 block, int off)
{
	return hd_write(block, off);
}

/*
 * ---- Mini vMac: /dev/hd0 its boot disk ----
 *
 * Mini vMac has no HD20, and no floppy hardware a driver can talk to: Mac
 * OS reaches its disks through Mini vMac's own .Sony driver, patched into
 * the ROM, which calls the emulator by writing a parameter block's address
 * (two words) to its extension block: 0xF40000 on a Plus (minivmac's
 * GLOBGLUE.c, Extn_Access; setup/SPOTHRCF.i, kExtn_Block_Base). Its "disk"
 * extension (SONYEMDV.c, ExtnDisk_Access) reads and writes a disk image,
 * bytes at an offset, for any disk Mac OS has mounted -- the one we booted
 * from. So in Mini vMac, /dev/hd0 is that disk, as an HD20 would be on a
 * real Plus, and the floppy drives (which can't work) are left out.
 *
 * Mini vMac's found by what it patched into the ROM (ROMEMDEV.c,
 * Sony_Install): right after its driver, the check word 0x5B17, its Sony
 * extension (2) and the address to write to (0x00Fxxxxx). Only reads, before that: on
 * a real Plus, nothing's written there.
 */
#define VMAC_CHECK	0x5B17
#define VMAC_DISK	1		/* kExtnDisk */
#define VMAC_SONY	2		/* kExtnSony */
#define VMAC_READ	2		/* kCmndDiskRead */
#define VMAC_WRITE	3
#define VMAC_SIZE	5		/* kCmndDiskGetSize */

static volatile u16 *vmac_poke;

static bool __init vmac_find(void)
{
	const u16 *p = (const u16 *)(0x400000 + 0x17D30);
	int i;

	for (i = 0; i < 0x2000 / 2; i++)
		if (p[i] == VMAC_CHECK && p[i + 1] == VMAC_SONY &&
		    (p[i + 2] & 0xFFF0) == 0x00F0) {
			vmac_poke = (volatile u16 *)(p[i + 2] << 16 | p[i + 3]);
			return true;
		}
	return false;
}

/* A disk extension command on drive 0: 0, or Mini vMac's error (< 0) */
static int vmac_call(u16 cmd, u32 start, u32 *count, void *buf)
{
	static struct {
		u16 check, extn, cmd;
		s16 result;
		u32 start, count, buf;
		u16 drive;
	} __aligned(2) pb;

	pb.check = VMAC_CHECK;
	pb.extn = VMAC_DISK;
	pb.cmd = cmd;
	pb.result = -1;
	pb.start = start;
	pb.count = count ? *count : 0;
	pb.buf = (u32)buf;
	pb.drive = 0;
	barrier();
	vmac_poke[0] = (u32)&pb >> 16;
	vmac_poke[1] = (u32)&pb;	/* (it's done when this write is) */
	barrier();
	if (count)
		*count = pb.count;
	return pb.result;
}

static int vmac_rw(bool write, u32 block, int n)
{
	u32 count = n * 512;
	int r = vmac_call(write ? VMAC_WRITE : VMAC_READ, block * 512, &count, hd.buf);

	if (r || count != n * 512) {
		pr_err("hd0: Mini vMac %s of block %u: error %d\n",
		       write ? "write" : "read", block, r);
		return -EIO;
	}
	return 0;
}

/*
 * ---- A SCSI disk: /dev/hd0 its HFS partition ----
 *
 * Booted from a SCSI disk (the image mkhda.py makes, its driver
 * floppy/scsidrvr.S), /dev/hd0 is the disk's Apple_HFS partition, as it is
 * an HD20's whole disk: the same volume either way. Through scsi.c.
 */
#ifdef CONFIG_MACPLUS_HDROOT
static void hdroot_invalidate(void);
#endif

static int scsi_cmd10_raw(bool write, u32 block, int n, u8 *buf)
{
#if IS_ENABLED(CONFIG_MACPLUS_SCSI)
	u8 cdb[10] = { write ? 0x2A : 0x28, 0, block >> 24, block >> 16,
		       block >> 8, block, 0, n >> 8, n, 0 };
	int r;

	/* the data by pseudo-DMA (as dayna.c): mac_scsi_cmd's byte at a
	 * time was some 6 KB/s */
	mac_scsi_lock();
	r = mac_scsi_select(hd.scsi);
	if (r)
		goto out;
	r = mac_scsi_pio(cdb, 10, PH_COMMAND);
	if (!r) {
		r = mac_scsi_req(2000000);
		if (r == (write ? PH_DATA_OUT : PH_DATA_IN))
			r = mac_scsi_pdma(buf, n * 512, write);
		else if (r >= 0)
			r = -EIO;	/* (straight to its status: an error) */
	}
	if (r) {
		mac_scsi_reset();
		goto out;
	}
	r = mac_scsi_finish();
out:
	mac_scsi_unlock();
	return r;
#else
	return -ENODEV;
#endif
}

static void scsi_request_sense_hd0(void)
{
#if IS_ENABLED(CONFIG_MACPLUS_SCSI)
	u8 cdb[6] = { 0x03, 0, 0, 0, 18, 0 };
	u8 sense[18];
	int got = 0;

	mac_scsi_lock();
	mac_scsi_cmd(hd.scsi, cdb, 6, sense, sizeof(sense), false, &got);
	mac_scsi_unlock();
#endif
}

static int scsi_read_capacity_hd0(u32 *sectors)
{
#if IS_ENABLED(CONFIG_MACPLUS_SCSI)
	u8 cdb[10] = { 0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
	u8 buf[8];
	int r, got = 0;
	u32 last_lba, blklen;

	mac_scsi_lock();
	r = mac_scsi_cmd(hd.scsi, cdb, 10, buf, sizeof(buf), false, &got);
	mac_scsi_unlock();
	if (r == 0x02) {
		scsi_request_sense_hd0();
		mac_scsi_lock();
		r = mac_scsi_cmd(hd.scsi, cdb, 10, buf, sizeof(buf), false, &got);
		mac_scsi_unlock();
	}
	if (r != 0 || got < 8)
		return -EIO;
	last_lba = be32_to_cpup((__be32 *)buf);
	blklen = be32_to_cpup((__be32 *)(buf + 4));
	if (blklen != 512 || last_lba == 0 || last_lba == 0xffffffffU)
		return -EINVAL;
	*sectors = last_lba + 1;
	return 0;
#else
	return -ENODEV;
#endif
}

static int scsi_cmd10(bool write, u32 block, int n, u8 *buf)
{
	int r = scsi_cmd10_raw(write, block, n, buf);

	if (r == 0x02) {	/* SAM_CHECK (e.g. Unit Attention): clear sense and retry */
		scsi_request_sense_hd0();
		r = scsi_cmd10_raw(write, block, n, buf);
	}
	return r ? -EIO : 0;
}

static int scsi_rw_buf_abs(bool write, u32 abs_block, int n, u8 *buf)
{
	int r = scsi_cmd10(write, abs_block, n, buf);

	if (r)
		r = scsi_cmd10(write, abs_block, n, buf);
	if (r)
		pr_err("hd0: SCSI %s of LBA %u: error\n",
		       write ? "write" : "read", abs_block);
	return r;
}

static int scsi_rw_buf(bool write, u32 block, int n, u8 *buf)
{
	return scsi_rw_buf_abs(write, hd.base + block, n, buf);
}

static int scsi_rw(bool write, u32 block, int n)
{
	return scsi_rw_buf(write, block, n, hd.buf);
}

static inline bool hd_is_raw(struct file *f)
{
	return hd.scsi >= 0 && (unsigned long)f->private_data != 0;
}

static ssize_t hd_rw(struct file *f, char __user *ubuf, size_t count,
		     loff_t *ppos, bool write)
{
	bool raw = hd_is_raw(f);
	loff_t size = (loff_t)(raw ? hd.total_blocks : hd.blocks) * 512;
	ssize_t done = 0;
	int r = 0;

	if (*ppos >= size)
		return write && count ? -ENOSPC : 0;
	if (write && hd.ro)
		return -EROFS;
	count = min_t(loff_t, count, size - *ppos);
	mutex_lock(&fd_mutex);
	if (hd_dcd())
		hd_select();
	while (count) {
		u32 block = *ppos >> 9;
		unsigned int off = *ppos & 511;
		int n = min_t(size_t, (off + count + 511) / 512, HD_MAXREAD);
		size_t len = min_t(size_t, count, n * 512 - off);
		int i;

		/* (partial blocks: read first) */
		if (!write || off || len < n * 512) {
			r = hd.scsi >= 0 ? (raw ? scsi_rw_buf_abs(false, block, n, hd.buf)
						: scsi_rw(false, block, n)) :
			    hd.vmac ? vmac_rw(false, block, n) : hd_retry(hd_read, block, n);
			if (r)
				break;
		}
		if (write) {
			if (copy_from_user(hd.buf + off, ubuf, len)) {
				r = -EFAULT;
				break;
			}
			if (hd.scsi >= 0)
				r = raw ? scsi_rw_buf_abs(true, block, n, hd.buf)
					: scsi_rw(true, block, n);
			else if (hd.vmac)
				r = vmac_rw(true, block, n);
			for (i = 0; i < n && !r && hd_dcd(); i++)
				r = hd_retry(hd_write1, block + i, i * 512);
			if (r)
				break;
#ifdef CONFIG_MACPLUS_HDROOT
			hdroot_invalidate();
#endif
		} else if (copy_to_user(ubuf, hd.buf + off, len)) {
			r = -EFAULT;
			break;
		}
		ubuf += len;
		*ppos += len;
		count -= len;
		done += len;
	}
	if (hd_dcd())
		hd_deselect();
	mutex_unlock(&fd_mutex);
	return done ? done : r;
}

static ssize_t hd_fread(struct file *f, char __user *buf, size_t count, loff_t *ppos)
{
	return hd_rw(f, buf, count, ppos, false);
}

static ssize_t hd_fwrite(struct file *f, const char __user *buf, size_t count,
			 loff_t *ppos)
{
	return hd_rw(f, (char __user *)buf, count, ppos, true);
}

static loff_t hd_llseek(struct file *f, loff_t off, int whence)
{
	u32 blks = hd_is_raw(f) ? hd.total_blocks : hd.blocks;

	return fixed_size_llseek(f, off, whence, (loff_t)blks * 512);
}

static int hd_open(struct inode *inode, struct file *f)
{
	if ((f->f_mode & FMODE_WRITE) && hd.ro)
		return -EROFS;
	f->private_data = NULL;		/* default: HFS partition mode */
	return 0;
}

/* MACFD_STATUS as the floppies' (always in; bit 1 write-protected) */
static long hd_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	switch (cmd) {
	case MACFD_STATUS:
		return put_user(1 | (hd.ro ? 2 : 0), (int __user *)arg);
	case MACHD_GET_INFO: {
		struct machd_info info = {
			.base_block = hd.base,
			.hfs_blocks = hd.blocks,
			.total_blocks = hd.total_blocks,
			.scsi_id = hd.scsi,
			.ro = hd.ro ? 1 : 0,
		};

		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			return -EFAULT;
		return 0;
	}
	case MACHD_SET_RAW: {
		int raw = 0;

		if (get_user(raw, (int __user *)arg))
			return -EFAULT;
		if (raw && hd.scsi < 0)
			return -EINVAL;
		f->private_data = (void *)(unsigned long)(raw ? 1 : 0);
		f->f_pos = 0;
		return 0;
	}
	case FDFLUSH:
	case BLKFLSBUF:
		return 0;		/* (written through) */
	}
	return -ENOTTY;
}

static int hd_fsync(struct file *f, loff_t a, loff_t b, int datasync)
{
	return 0;
}

static const struct file_operations hd_fops = {
	.owner		= THIS_MODULE,
	.open		= hd_open,
	.read		= hd_fread,
	.write		= hd_fwrite,
	.llseek		= hd_llseek,
	.unlocked_ioctl	= hd_ioctl,
	.fsync		= hd_fsync,
};

/*
 * Is there one? The sense line in states 5, 6, 7 (from 2: 6, 7, 5; and
 * back by 7, 6), never through 4 (reset) or 3 and 1 (a transfer).
 */
static bool hd_probe(void)
{
	int s5, s6, s7;

	hd_select();
	iwm(PH2H);			/* 2 -> 6 */
	s6 = hd_sense();
	iwm(PH0H);			/* 6 -> 7 */
	s7 = hd_sense();
	iwm(PH1L);			/* 7 -> 5 */
	s5 = hd_sense();
	iwm(PH1H);			/* 5 -> 7 */
	iwm(PH0L);			/* 7 -> 6 */
	iwm(PH2L);			/* 6 -> 2 */
	pr_info("hd0: states 5 6 7 sense %d %d %d, idle %d\n", s5, s6, s7,
		hd_sense());
	hd_deselect();
	return !s5 && s6 && s7;
}

#ifdef CONFIG_MACPLUS_HDROOT
static void __init hdroot_init(void);
#endif

static void __init hd_init(void)
{
	int r;

	if (hd.scsi >= 0) {
		u32 b, n = 1;

		hd.buf = kmalloc(HD_MAXREAD * 512, GFP_KERNEL);
		for (b = 1; hd.buf && b <= n && b < 64; b++) {
			u8 *e = hd.buf;

			if (scsi_cmd10(false, b, 1, e) || e[0] != 'P' || e[1] != 'M')
				break;
			n = be32_to_cpup((__be32 *)(e + 4));
			if (!strncmp((char *)e + 48, "Apple_HFS", 32)) {
				hd.base = be32_to_cpup((__be32 *)(e + 8));
				hd.blocks = be32_to_cpup((__be32 *)(e + 12));
				if (scsi_read_capacity_hd0(&hd.total_blocks) != 0 ||
				    hd.total_blocks < hd.base + hd.blocks)
					hd.total_blocks = hd.base + hd.blocks;
				goto found;
			}
		}
		pr_err("hd0: SCSI ID %d: no HFS partition\n", hd.scsi);
		goto out;
	}
	if (hd.vmac) {
		u32 size = 0;

		hd.buf = kmalloc(HD_MAXREAD * 512, GFP_KERNEL);
		if (!hd.buf || vmac_call(VMAC_SIZE, 0, &size, NULL) || size < 16 * 512) {
			pr_err("hd0: Mini vMac's disk: no size\n");
			kfree(hd.buf);
			return;
		}
		hd.blocks = size / 512;
		/*
		 * Can it be written? (Mini vMac opens a locked or read-only
		 * image so, and refuses writes: -46.) Block 2, written back as
		 * it is; refused, the disk's write-protected here too, so
		 * nothing half-writes it.
		 */
		size = 512;
		if (vmac_call(VMAC_READ, 2 * 512, &size, hd.buf) == 0) {
			int r;

			size = 512;
			r = vmac_call(VMAC_WRITE, 2 * 512, &size, hd.buf);
			hd.ro = r != 0;
			if (r)
				pr_info("hd0: Mini vMac won't write its disk (%d)\n", r);
		}
		goto found;
	}
	if (!hd_probe())
		return;
	hd.wire = kmalloc(HD_WIRE_LEN, GFP_KERNEL);
	hd.pay = kmalloc(HD_SECT_GROUPS * 7, GFP_KERNEL);
	hd.buf = kmalloc(HD_MAXREAD * 512, GFP_KERNEL);
	if (!hd.wire || !hd.pay || !hd.buf)
		goto out;
	hd_select();
	r = hd_status();
	if (r) {
		pr_info("hd0: its status, first try: error %d\n", hd.last_err);
		hd_reset();
		r = hd_status();
	}
	hd_deselect();
	if (r || hd.blocks < 16) {
		pr_err("hd0: an HD20, but its status didn't come (error %d)\n",
		       hd.last_err);
		goto out;
	}
found:
	if (!hd.total_blocks)
		hd.total_blocks = hd.blocks;
	hd.misc.minor = MACPLUS_MINOR_HD0;
	hd.misc.name = "hd0";
	hd.misc.fops = &hd_fops;
	if (misc_register(&hd.misc))
		goto out;
	hd.present = true;
	pr_info("hd0: %s, %u blocks (%u KB)%s\n", hd.scsi >= 0 ? "SCSI disk" :
		hd.vmac ? "Mini vMac's disk" : "HD20",
		hd.blocks, hd.blocks / 2, hd.ro ? ", write-protected" : "");
#ifdef CONFIG_MACPLUS_HDROOT
	if (macplus_root_off)
		hdroot_init();
#endif
	return;
out:
	kfree(hd.wire);
	kfree(hd.pay);
	kfree(hd.buf);
}

#ifdef CONFIG_MACPLUS_HDROOT
/*
 * ---- The root on /dev/hd0: hd0root ----
 *
 * The hard disk's system keeps its root's ROMfs on the disk it booted from
 * (an HD20, a SCSI disk -- unpacked there, after the kernel: stage 2's
 * S2_ROOT_OFF), not in RAM: an MTD device reading it through hd0, as the
 * kernel's root (root=mtd0: the only one). Programs run from it are read
 * in (each once, shared), not run in place: the root no longer all in
 * RAM, only what's running.
 */
static u32 hdroot_off;

static int hd_rd(u32 block, int n)	/* (n blocks into hd.buf) */
{
	return hd.scsi >= 0 ? scsi_rw(false, block, n) :
	       hd.vmac ? vmac_rw(false, block, n) : hd_retry(hd_read, block, n);
}

/*
 * A few chunks of the root kept (each HD_MAXREAD blocks, one read command,
 * the least lately used going first): romfs looks a name up, an inode, a
 * directory, in many small reads close together, and each read was a
 * command of its own -- a small program took 5 s to start, where the
 * root in RAM took 1. The root never changes on the disk: nothing to
 * invalidate.
 */
#define HDC_N		1		/* idle desktop: one 8 KB root chunk, not four */
#define HDC_BLOCKS	HD_MAXREAD
static struct { u32 block; u32 used; u8 *data; } hdc[HDC_N];
static u32 hdc_clock;

static void hdroot_invalidate(void)
{
	int i;

	for (i = 0; i < HDC_N; i++)
		hdc[i].block = ~0U;
}

static const u8 *hdroot_chunk(u32 block)	/* (its first block: HDC_BLOCKS-aligned) */
{
	int i, old = 0;

	for (i = 0; i < HDC_N; i++) {
		if (hdc[i].data && hdc[i].block == block) {
			hdc[i].used = ++hdc_clock;
			return hdc[i].data;
		}
		if (hdc[i].used < hdc[old].used)
			old = i;
	}
	hdc[old].block = ~0U;		/* (its contents about to go) */
	if (hd.scsi >= 0 && hdc[old].data) {
		if (scsi_rw_buf(false, block, HDC_BLOCKS, hdc[old].data))
			return NULL;
		hdc[old].block = block;
		hdc[old].used = ++hdc_clock;
		return hdc[old].data;
	}
	if (hd_rd(block, HDC_BLOCKS))
		return NULL;
	if (!hdc[old].data)		/* (no room for the cache: hd.buf itself) */
		return hd.buf;
	memcpy(hdc[old].data, hd.buf, HDC_BLOCKS * 512);
	hdc[old].block = block;
	hdc[old].used = ++hdc_clock;
	return hdc[old].data;
}

static int hdroot_read(struct mtd_info *mtd, loff_t from, size_t len, size_t *retlen,
		       u_char *buf)
{
	int r = 0;

	*retlen = 0;
	mutex_lock(&fd_mutex);
	if (hd_dcd())
		hd_select();
	while (len) {
		u32 pos = hdroot_off + (u32)from;

		/*
		 * Large sequential SCSI reads (e.g. binfmt_flat loading
		 * nugdesk/busybox): bypass the 8 KB metadata cache and read
		 * up to 64 KB straight into buf with zero memcpy.
		 */
		if (hd.scsi >= 0 && !(pos & 511) && len >= HDC_BLOCKS * 512) {
			int n = min_t(size_t, len >> 9, 128);
			size_t l = (size_t)n << 9;

			if (scsi_rw_buf(false, pos >> 9, n, buf)) {
				r = -EIO;
				break;
			}
			buf += l;
			from += l;
			len -= l;
			*retlen += l;
			continue;
		}
		{
			u32 block = (pos >> 9) & ~(HDC_BLOCKS - 1);
			unsigned int off = pos - block * 512;
			size_t l = min_t(size_t, len, HDC_BLOCKS * 512 - off);
			const u8 *d;

			/* Align pos to 512 bytes if a large SCSI read follows */
			if (hd.scsi >= 0 && (pos & 511) && len >= HDC_BLOCKS * 512)
				l = min_t(size_t, l, 512 - (pos & 511));
			d = hdroot_chunk(block);
			if (!d) {
				r = -EIO;
				break;
			}
			memcpy(buf, d + off, l);
			buf += l;
			from += l;
			len -= l;
			*retlen += l;
		}
	}
	if (hd_dcd())
		hd_deselect();
	mutex_unlock(&fd_mutex);
	return r ? -EIO : 0;
}

static struct mtd_info hdroot_mtd = {
	.name		= "hd0root",
	.type		= MTD_ROM,
	.flags		= MTD_CAP_ROM | MTD_NO_ERASE,	/* (no _erase: so said) */
	.erasesize	= 512,
	.writesize	= 1,
	.writebufsize	= 1,
	._read		= hdroot_read,
};

static void __init hdroot_init(void)
{
	size_t got;
	u8 h[16];
	int r;

	for (r = 0; r < HDC_N; r++) {	/* (the cache: one may be missing) */
		hdc[r].data = kmalloc(HDC_BLOCKS * 512, GFP_KERNEL);
		hdc[r].block = ~0U;
	}
	hdroot_off = macplus_root_off;
	hdroot_mtd.size = 16;
	if (hdroot_read(&hdroot_mtd, 0, 16, &got, h) || memcmp(h, "-rom1fs-", 8)) {
		pr_err("hd0root: no ROMfs at byte %u of hd0\n", hdroot_off);
		return;
	}
	hdroot_mtd.size = (be32_to_cpup((__be32 *)(h + 8)) + 511) & ~511;
	r = mtd_device_register(&hdroot_mtd, NULL, 0);
	if (r)
		pr_err("hd0root: not registered (%d)\n", r);
	else
		pr_info("hd0root: the root, %llu KB at byte %u of hd0\n",
			hdroot_mtd.size >> 10, hdroot_off);
}
#endif

static int __init macplus_floppy_init(void)
{
	int unit, i;
	u8 mode;

	memset(gcr_dec, 0xff, sizeof(gcr_dec));
	for (i = 0; i < 64; i++)
		gcr_dec[gcr_enc[i]] = i;
	INIT_DELAYED_WORK(&motor_work, motor_work_fn);

	/* Mini vMac: its boot disk as hd0, and no floppies (see vmac_find) */
	if (vmac_find()) {
		hd.vmac = true;
		hd_init();
		pr_info("macplus-floppy: Mini vMac, no floppy drives\n");
		return 0;
	}

	/* The IWM mode the ROM set up (it booted from this drive): keep it. */
	iwm(MTROFF);
	iwm(PH3L);		/* (LSTRB low: lines changed with it high strobe commands) */
	iwm(Q6H);
	mode = IWM_REG(Q7L) & 0x1f;
	iwm(Q6L);

	for (unit = 0; unit < NDRIVES; unit++) {
		struct fd_drive *d = &drives[unit];

		select_drive(unit);
		d->present = !sense(S_NODRIVE);
		if (!d->present && unit == 0) {	/* (the real Plus, booted from an HD20) */
			int a, b;

			udelay(1000);
			a = !sense(S_NODRIVE);
			msleep(10);
			b = !sense(S_NODRIVE);
			pr_info("macplus-floppy: fd0 there after 1 ms %d, 10 ms %d\n", a, b);
			d->present = a || b;
		}
		/* the ROM leaves the motor running after booting */
		command(C_MOTOROFF);
		iwm(MTROFF);
		d->track = -1;
		d->sides = 2;
		if (!d->present)
			continue;
		snprintf(d->name, sizeof(d->name), "fd%d", unit);
		d->misc.minor = MACPLUS_MINOR_FD0 + unit;
		d->misc.name = d->name;
		d->misc.fops = &fd_fops;
		if (misc_register(&d->misc))
			d->present = false;
	}
	sel_unit = -1;
	/* booted from a SCSI disk: that; else an HD20, which is "no drive"
	 * to a floppy's register 7 (none there) */
	hd.scsi = macplus_boot_scsi;
	if (hd.scsi >= 0 || !drives[1].present)
		hd_init();
	pr_info("macplus-floppy: %s%s, IWM mode %02x\n",
		drives[0].present ? "fd0 (internal)" : "no internal drive",
		drives[1].present ? ", fd1 (external)" : "", mode);
	return 0;
}
device_initcall(macplus_floppy_init);
