// SPDX-License-Identifier: GPL-2.0
/*
 * Lean SCSI /dev/hd0 + hd0root MTD driver for Mac Plus/SE HD-boot builds
 * without the IWM floppy driver (CONFIG_MACPLUS_FLOPPY=n).
 */
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/mtd/mtd.h>
#include <uapi/linux/fd.h>
#include <asm/macplus.h>
#include <asm/macplus_scsi.h>

#define MACFD_STATUS	_IOR(2, 0x60, int)
#define HD_MAXREAD	16
#define HDC_N		1		/* idle desktop: one 8 KB root chunk, not four */
#define HDC_BLOCKS	HD_MAXREAD

static DEFINE_MUTEX(hd_mutex);

static struct {
	bool present, ro;
	int scsi;
	u32 base;
	u32 blocks;
	u32 total_blocks;
	struct miscdevice misc;
	u8 *buf;
} hd = { .scsi = -1 };

static u32 hdroot_off;
static struct { u32 block; u32 used; u8 *data; } hdc[HDC_N];
static u32 hdc_clock;

static void hdroot_invalidate(void)
{
	int i;

	for (i = 0; i < HDC_N; i++)
		hdc[i].block = ~0U;
}

static int scsi_cmd10_raw(bool write, u32 block, int n, u8 *buf)
{
	u8 cdb[10] = { write ? 0x2A : 0x28, 0, block >> 24, block >> 16,
		       block >> 8, block, 0, n >> 8, n, 0 };
	int r;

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
			r = -EIO;
	}
	if (r) {
		mac_scsi_reset();
		goto out;
	}
	r = mac_scsi_finish();
out:
	mac_scsi_unlock();
	return r;
}

static void scsi_request_sense_hd0(void)
{
	u8 cdb[6] = { 0x03, 0, 0, 0, 18, 0 };
	u8 sense[18];
	int got = 0;

	mac_scsi_lock();
	mac_scsi_cmd(hd.scsi, cdb, 6, sense, sizeof(sense), false, &got);
	mac_scsi_unlock();
}

static int scsi_read_capacity_hd0(u32 *sectors)
{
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
}

static int scsi_cmd10(bool write, u32 block, int n, u8 *buf)
{
	int r = scsi_cmd10_raw(write, block, n, buf);

	if (r == 0x02) {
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

static inline bool hd_is_raw(struct file *f)
{
	return (unsigned long)f->private_data != 0;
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
	mutex_lock(&hd_mutex);
	while (count) {
		u32 block = *ppos >> 9;
		unsigned int off = *ppos & 511;
		int n = min_t(size_t, (off + count + 511) / 512, HD_MAXREAD);
		size_t len = min_t(size_t, count, n * 512 - off);

		if (!write || off || len < n * 512) {
			r = raw ? scsi_rw_buf_abs(false, block, n, hd.buf)
				: scsi_rw_buf(false, block, n, hd.buf);
			if (r)
				break;
		}
		if (write) {
			if (copy_from_user(hd.buf + off, ubuf, len)) {
				r = -EFAULT;
				break;
			}
			r = raw ? scsi_rw_buf_abs(true, block, n, hd.buf)
				: scsi_rw_buf(true, block, n, hd.buf);
			if (r)
				break;
			hdroot_invalidate();
		} else if (copy_to_user(ubuf, hd.buf + off, len)) {
			r = -EFAULT;
			break;
		}
		ubuf += len;
		*ppos += len;
		count -= len;
		done += len;
	}
	mutex_unlock(&hd_mutex);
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
	f->private_data = NULL;
	return 0;
}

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
		f->private_data = (void *)(unsigned long)(raw ? 1 : 0);
		f->f_pos = 0;
		return 0;
	}
	case FDFLUSH:
	case BLKFLSBUF:
		return 0;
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

static const u8 *hdroot_chunk(u32 block)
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
	hdc[old].block = ~0U;
	if (hdc[old].data) {
		if (scsi_rw_buf(false, block, HDC_BLOCKS, hdc[old].data))
			return NULL;
		hdc[old].block = block;
		hdc[old].used = ++hdc_clock;
		return hdc[old].data;
	}
	if (scsi_rw_buf(false, block, HDC_BLOCKS, hd.buf))
		return NULL;
	return hd.buf;
}

static int hdroot_read(struct mtd_info *mtd, loff_t from, size_t len,
		       size_t *retlen, u_char *buf)
{
	int r = 0;

	*retlen = 0;
	mutex_lock(&hd_mutex);
	while (len) {
		u32 pos = hdroot_off + (u32)from;

		if (!(pos & 511) && len >= HDC_BLOCKS * 512) {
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

			if ((pos & 511) && len >= HDC_BLOCKS * 512)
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
	mutex_unlock(&hd_mutex);
	return r ? -EIO : 0;
}

static struct mtd_info hdroot_mtd = {
	.name		= "hd0root",
	.type		= MTD_ROM,
	.flags		= MTD_CAP_ROM | MTD_NO_ERASE,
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

	for (r = 0; r < HDC_N; r++) {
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

static int __init macplus_hdroot_init(void)
{
	u32 b, n = 1;

	hd.scsi = macplus_boot_scsi;
	if (hd.scsi < 0)
		return 0;

	hd.buf = kmalloc(HD_MAXREAD * 512, GFP_KERNEL);
	if (!hd.buf)
		return -ENOMEM;

	for (b = 1; b <= n && b < 64; b++) {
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
	kfree(hd.buf);
	return 0;

found:
	if (!hd.total_blocks)
		hd.total_blocks = hd.blocks;
	hd.misc.minor = MACPLUS_MINOR_HD0;
	hd.misc.name = "hd0";
	hd.misc.fops = &hd_fops;
	if (misc_register(&hd.misc)) {
		kfree(hd.buf);
		return 0;
	}
	hd.present = true;
	pr_info("hd0: SCSI disk, %u blocks (%u KB)\n", hd.blocks, hd.blocks / 2);
	if (macplus_root_off)
		hdroot_init();
	return 0;
}
device_initcall(macplus_hdroot_init);
