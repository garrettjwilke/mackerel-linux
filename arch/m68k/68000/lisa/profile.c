// SPDX-License-Identifier: GPL-2.0
/*
 * The ProFile (or a Widget, or an ESProFile) on the Lisa's built-in
 * parallel port: /dev/profile.
 *
 * A character device, as the Plus's floppies are (no block layer: it
 * doesn't fit in the RAM). /dev/profile is the disk after the boot area
 * (PF_FIRST blocks: the boot block, the loader and the kernel, see
 * lisa/mklisa.py), as 512-byte blocks; the 20 tag bytes each ProFile block
 * also has are written as zeros and not shown. Writes go to the disk at
 * once (no cache to lose).
 *
 * The protocol is the boot ROM's (rev H, $FE1F70; lisa/pf.h has it for the
 * loaders). The port is VIA 2: port A the data, port B PB0 the cable (1:
 * no drive), PB1 BSY, PB2 the bus enable, PB3 the direction (0: we drive
 * the bus), PB4 CMD; CA2 pulses (the strobe) on each access through ORA,
 * not through ORA_NH. Each phase starts with a handshake: CMD asserted, the
 * drive drops BSY and puts a byte on the bus ($01 command, $02 read, $03
 * write data, $06 write it), we answer $55 and release CMD, and the drive
 * raises BSY when it's done with that phase.
 *   read:  $01, the command (0, the block (3 bytes), retries, spare
 *          threshold), $02, then 4 status bytes and the 532 of the block
 *          (20 tag bytes, then 512 of data)
 *   write: $01, the command (1, ...), $03, the 532 bytes, $06, then the 4
 *          status bytes
 * The last 1 MB of the disk is the swap area (swap.c), not /dev/profile's.
 * Block $FFFFFF is the drive's spare table: its name, and at 18-20 its
 * size in blocks. The byte transfers wait for the strobe, not the clock,
 * so interrupts can stay on; the drive is polled (BSY) while it works.
 */
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/jiffies.h>
#include <linux/delay.h>
#include <linux/uaccess.h>
#include <linux/slab.h>
#include <asm/lisa.h>

void lisa_swap_init(unsigned int slots);	/* swap.c */

#define PF_OCD		0x01
#define PF_BSY		0x02
#define PF_DEN		0x04
#define PF_RRW		0x08
#define PF_CMD		0x10

#define PF_FIRST	4096		/* the boot area: mklisa.py's BOOT_AREA */
#define PF_SPARE	0xffffff
#define PF_TAGS		20
#define PF_SWAP		2048		/* the swap area (swap.c): the disk's last 1 MB */

static DEFINE_MUTEX(pf_mutex);
static unsigned int pf_blocks;		/* /dev/profile's */
static unsigned int pf_swap_first;	/* the swap area's first block */
static u8 pf_buf[PF_TAGS + 512];	/* (the data; the spare table's tags first) */

#define PB		VIA1_REG(VIA_ORB)

/* BSY to read 'want' within t jiffies (or a count of tries, in case the
 * clock isn't running) */
static bool pf_bsy(u8 want, unsigned long t)
{
	unsigned long end = jiffies + t;
	unsigned long tries = t * 20000;

	while ((PB & PF_BSY) != want) {
		if (time_after(jiffies, end) || !--tries)
			return false;
		cpu_relax();
	}
	return true;
}

static int pf_handshake(u8 want)
{
	int err = -ETIMEDOUT;
	u8 got;

	PB &= ~PF_CMD;
	VIA1_REG(VIA_DDRA) = 0;
	if (pf_bsy(0, HZ / 2)) {
		got = VIA1_REG(VIA_ORA_NH);
		PB &= ~(PF_RRW | PF_CMD);
		VIA1_REG(VIA_DDRA) = 0xff;
		VIA1_REG(VIA_ORA_NH) = got == want ? 0x55 : 0;
		PB |= PF_CMD;
		if (got != want)
			err = -EPROTO;
		else
			err = pf_bsy(PF_BSY, 10 * HZ) ? 0 : -ETIMEDOUT;
	}
	VIA1_REG(VIA_DDRA) = 0;
	PB |= PF_RRW | PF_CMD;
	return err;
}

/*
 * The bytes, through ORA (each access strobes): the boot loader's loop
 * (lisa/pfboot.S, move.b / dbra), ~22 cycles a byte and the VIA's wait.
 * C's was ~54 (an indexed move, a 32-bit compare): 4 ms of a block.
 */
static void pf_in(u8 *p, int n)
{
	volatile u8 *ora = &VIA1_REG(VIA_ORA);
	short k = n - 1;

	if (n > 0)
		asm volatile ("1:\tmove.b %2@,%0@+\n\tdbra %1,1b"
			      : "+a" (p), "+d" (k) : "a" (ora) : "memory");
}

/* ...read and dropped (the tags) */
static void pf_skip(int n)
{
	volatile u8 *ora = &VIA1_REG(VIA_ORA);
	short k = n - 1;
	u8 x;

	if (n > 0)
		asm volatile ("1:\tmove.b %2@,%0\n\tdbra %1,1b"
			      : "=d" (x), "+d" (k) : "a" (ora) : "memory");
}

static void pf_put(const u8 *p, int n)
{
	volatile u8 *ora = &VIA1_REG(VIA_ORA);
	short k = n - 1;

	if (n > 0)
		asm volatile ("1:\tmove.b %0@+,%2@\n\tdbra %1,1b"
			      : "+a" (p), "+d" (k) : "a" (ora) : "memory");
}

/* ...or n zeros (moveq, not clr: clr.b reads its target first) */
static void pf_zeros(int n)
{
	volatile u8 *ora = &VIA1_REG(VIA_ORA);
	short k = n - 1;

	if (n > 0)
		asm volatile ("moveq #0,%%d0\n1:\tmove.b %%d0,%1@\n\tdbra %0,1b"
			      : "+d" (k) : "a" (ora) : "d0", "memory");
}

static void pf_out_begin(void)
{
	PB &= ~PF_RRW;
	VIA1_REG(VIA_DDRA) = 0xff;
}

static void pf_out_end(void)
{
	VIA1_REG(VIA_DDRA) = 0;
	PB |= PF_RRW;
}

static void pf_out(const u8 *p, int n)
{
	pf_out_begin();
	pf_put(p, n);
	pf_out_end();
}

static int pf_command(u8 cmd, u32 block)
{
	u8 c[6] = { cmd, block >> 16, block >> 8, block, 10, 3 };
	int err;

	if (!pf_bsy(PF_BSY, 5 * HZ))
		return -EBUSY;
	err = pf_handshake(1);
	if (!err)
		pf_out(c, 6);
	return err;
}

/* the 4 status bytes: an error the drive's retries didn't fix (the ROM's
 * test) as -EIO */
static int pf_status(u32 *st)
{
	int i;

	*st = 0;
	for (i = 0; i < 4; i++)
		*st = *st << 8 | VIA1_REG(VIA_ORA);
	return *st & 0xc140c000 ? -EIO : 0;
}

/* tags: where its 20 tag bytes go (NULL: dropped); data: its 512 */
static int pf_read_once(u32 block, u8 *tags, u8 *data, u32 *st)
{
	int err = pf_command(0, block);

	if (!err)
		err = pf_handshake(2);
	if (err)
		return err;
	err = pf_status(st);
	if (tags)
		pf_in(tags, PF_TAGS);
	else
		pf_skip(PF_TAGS);
	pf_in(data, 512);
	return err;
}

/* (the tags written as zeros) */
static int pf_write_once(u32 block, const u8 *data, u32 *st)
{
	int err = pf_command(1, block);

	if (!err)
		err = pf_handshake(3);
	if (!err) {
		pf_out_begin();
		pf_zeros(PF_TAGS);
		pf_put(data, 512);
		pf_out_end();
		err = pf_handshake(6);
	}
	return err ? err : pf_status(st);
}

/* a block's 512 bytes of data (its tags: tags, if wanted), with up to three tries */
static int pf_xfer_tags(u32 block, u8 *tags, u8 *data, bool write)
{
	int err = 0, i;
	u32 st = 0;

	/*
	 * Nothing writes the boot area (the boot block, the loader, the
	 * kernel and its root): a bad block number (memory gone wrong, on the
	 * real Lisa once) left the disk unbootable.
	 */
	if (write && block < PF_FIRST) {
		pr_err("profile: a write to block %u, in the boot area: refused\n", block);
		WARN_ON_ONCE(1);
		return -EIO;
	}
	for (i = 0; i < 3; i++) {
		err = write ? pf_write_once(block, data, &st) : pf_read_once(block, tags, data, &st);
		if (!err)
			return 0;
		msleep(20);
	}
	pr_err("profile: %s block %u failed: %d, status %08x\n",
	       write ? "writing" : "reading", block, err, st);
	return err;
}

static int pf_xfer(u32 block, u8 *data, bool write)
{
	return pf_xfer_tags(block, NULL, data, write);
}

/*
 * The user's buffer is copied to and from outside pf_mutex (through b):
 * a copy may wait for its process to come back from swap (swap.c), which
 * reads the ProFile.
 */
static ssize_t pf_rw(struct file *f, char __user *ubuf, size_t count,
		     loff_t *ppos, bool write)
{
	u32 size = pf_blocks * 512;
	ssize_t done = 0;
	int err = 0;
	u8 *b;

	if (*ppos >= size)
		return write && count ? -ENOSPC : 0;
	count = min_t(size_t, count, size - *ppos);
	b = kmalloc(512, GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	while (count) {
		u32 block = PF_FIRST + (*ppos >> 9), off = *ppos & 511;
		size_t n = min_t(size_t, count, 512 - off);

		if (write && copy_from_user(b, ubuf, n)) {
			err = -EFAULT;
			break;
		}
		mutex_lock(&pf_mutex);
		if (n == 512)		/* (a whole block: straight to or from b) */
			err = pf_xfer(block, b, write);
		else if (write) {	/* part of one: the rest from the disk first */
			err = pf_xfer(block, pf_buf, false);
			if (!err) {
				memcpy(pf_buf + off, b, n);
				err = pf_xfer(block, pf_buf, true);
			}
		} else {
			err = pf_xfer(block, pf_buf, false);
			if (!err)
				memcpy(b, pf_buf + off, n);
		}
		mutex_unlock(&pf_mutex);
		if (!err && !write && copy_to_user(ubuf, b, n))
			err = -EFAULT;
		if (err)
			break;
		ubuf += n;
		*ppos += n;
		count -= n;
		done += n;
	}
	kfree(b);
	return done ? done : err;
}

/* swap.c: a 4 KB slot of the swap area, read or written whole */
int lisa_pf_swap_io(unsigned int slot, void *page, bool write)
{
	int i, err = 0;

	if (!pf_swap_first || slot >= PF_SWAP / 8) {
		pr_err("profile: swap slot %u, past the swap area: refused\n", slot);
		return -EIO;
	}
	mutex_lock(&pf_mutex);
	for (i = 0; i < 8 && !err; i++) {
		u32 block = pf_swap_first + slot * 8 + i;

		err = pf_xfer(block, page + i * 512, write);
	}
	mutex_unlock(&pf_mutex);
	return err;
}

/* ...or len bytes of it from off (within the slot) */
int lisa_pf_swap_read(unsigned int slot, unsigned int off, void *buf, unsigned int len)
{
	int err = 0;

	if (!pf_swap_first || slot >= PF_SWAP / 8 || off + len > 4096)
		return -EIO;
	mutex_lock(&pf_mutex);
	while (len && !err) {
		unsigned int n = min(len, 512 - (off & 511));

		err = pf_xfer(pf_swap_first + slot * 8 + off / 512, pf_buf, false);
		if (!err)
			memcpy(buf, pf_buf + (off & 511), n);
		buf += n;
		off += n;
		len -= n;
	}
	mutex_unlock(&pf_mutex);
	return err;
}

static ssize_t pf_read(struct file *f, char __user *buf, size_t count, loff_t *ppos)
{
	return pf_rw(f, buf, count, ppos, false);
}

static ssize_t pf_write(struct file *f, const char __user *buf, size_t count,
			loff_t *ppos)
{
	return pf_rw(f, (char __user *)buf, count, ppos, true);
}

static loff_t pf_llseek(struct file *f, loff_t off, int whence)
{
	return fixed_size_llseek(f, off, whence, (loff_t)pf_blocks * 512);
}

static const struct file_operations pf_fops = {
	.owner		= THIS_MODULE,
	.read		= pf_read,
	.write		= pf_write,
	.llseek		= pf_llseek,
};

/* a fixed number: /dev/profile is a node in the root (lisa/mkrootfs.sh) */
#define PROFILE_MINOR	245

static struct miscdevice pf_misc = {
	.minor	= PROFILE_MINOR,
	.name	= "profile",
	.fops	= &pf_fops,
};

static int __init lisa_profile_init(void)
{
	u32 total;
	int err;

	/* the port as the boot ROM sets it ($FE1FF0): CA2 pulsing, port A in,
	 * PB2-PB4 out (bus enabled, we read, no command) */
	VIA1_REG(VIA_PCR) = (VIA1_REG(VIA_PCR) & 0x7b) | 0x6b;
	VIA1_REG(VIA_DDRA) = 0;
	PB = (PB | PF_RRW | PF_CMD) & ~PF_DEN;
	VIA1_REG(VIA_DDRB) = (VIA1_REG(VIA_DDRB) & 0xfc) | PF_DEN | PF_RRW | PF_CMD;
	if (PB & PF_OCD) {
		pr_info("profile: none connected\n");
		return 0;
	}
	err = pf_xfer_tags(PF_SPARE, pf_buf, pf_buf + PF_TAGS, false);
	if (err)
		return 0;
	total = pf_buf[18] << 16 | pf_buf[19] << 8 | pf_buf[20];
	if (total <= PF_FIRST) {
		pr_info("profile: %.13s, %u blocks: no room after the boot area\n",
			pf_buf, total);
		return 0;
	}
	pf_blocks = total - PF_FIRST;
	if (pf_blocks >= 2 * PF_SWAP) {
		pf_blocks -= PF_SWAP;
		pf_swap_first = PF_FIRST + pf_blocks;
	}
	err = misc_register(&pf_misc);
	if (err)
		return err;
	pr_info("profile: %.13s, %u blocks; /dev/profile is %u KB (from block %u)\n",
		pf_buf, total, pf_blocks / 2, PF_FIRST);
	if (pf_swap_first)
		lisa_swap_init(PF_SWAP / 8);
	return 0;
}
device_initcall(lisa_profile_init);
