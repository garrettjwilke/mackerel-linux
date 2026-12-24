// SPDX-License-Identifier: GPL-2.0
/*
 * macfat: lightweight FAT16/FAT32 VFS filesystem for Nugget Linux on the
 * Macintosh Plus / SE / Classic (68000, 4 MB RAM, no MMU, no CONFIG_BLOCK).
 *
 * Wraps ChaN's FatFs directly over the polled NCR 5380 SCSI layer
 * (diskio_scsi.c -> arch/m68k/68000/macplus/scsi.c), giving normal POSIX
 * mount/read/write access to a BlueSCSI FAT32 disk image in ~30 KB of RAM.
 *
 * Usage:
 *   mount -t macfat scsi1 /root         # Home (SCSI ID 1)
 *   mount -t macfat -o ro scsi2 /root/nugwiki  # NugWiki corpus (SCSI ID 2)
 *   mount -t macfat auto /mnt           # auto-probe next free non-boot FAT disk
 *   mount -t macfat -o id=1,part=1 scsi1 /mnt
 *
 * Up to FF_VOLUMES concurrent mounts. FatFs is not reentrant, so all FatFs
 * calls are serialized on macfat_ops_lock (fine: one SCSI bus anyway).
 */
#include <linux/fs.h>
#include <linux/fs_context.h>
#include <linux/fs_parser.h>
#include <linux/dcache.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/statfs.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>
#include <linux/uio.h>
#include <linux/time.h>
#include <linux/timekeeping.h>
#include <linux/mutex.h>
#include <linux/sched.h>
#include <linux/string.h>
#include <linux/ctype.h>
#include <linux/magic.h>

#include "ff.h"
#include "macfat_scsi.h"

#ifdef CONFIG_MACPLUS_RADIUS16
#define MACFAT_IO_CHUNK		8192
#else
#define MACFAT_IO_CHUNK		1024	/* idle Home/Apps mounts: 1 KB scratch, not 4 KB */
#endif
#define MACFAT_PATH_MAX		300
/* Build CLMT for files at least this large (titles.idx / article shards). */
#define MACFAT_FASTSEEK_MIN	(64 * 1024)
/* Cap CLMT RAM: 256 dwords (~1 KiB) covers highly fragmented mid-size files. */
#define MACFAT_CLMT_MAX		256

struct macfat_mount_opts {
	int scsi_id;		/* -1 = auto */
	int part;		/* -1 = auto, 0 = superfloppy, 1..4 = MBR */
};

struct macfat_sb_info {
	FATFS fs;
	struct macfat_scsi_dev dev;
	struct macfat_mount_opts opts;
	u8 pdrv;		/* FatFs physical drive 0 .. FF_VOLUMES-1 */
	char vol_prefix[4];	/* "0:" / "1:" */
	/* Scratch buffers kept off the small 68000 kernel stack */
	FIL tmp_fil;
	FILINFO fno_buf;
	char path_buf[MACFAT_PATH_MAX];
	char path_buf2[MACFAT_PATH_MAX];
	u8 io_buf[MACFAT_IO_CHUNK];
};

struct macfat_file {
	FIL fp;
	DWORD *cltbl;		/* optional fast-seek cluster map */
};

struct macfat_dir_handle {
	DIR dp;
	loff_t next_pos;	/* -1 = needs rewind; >= 2 = 2 + physical dptr */
	bool opened;
	bool has_pending;
	loff_t pending_pos;
	loff_t pending_next_pos;
	unsigned char pending_dtype;
	char pending_name[FF_LFN_BUF + 1];
};

/* FatFs is not reentrant across volumes; one lock for all mounts. */
static DEFINE_MUTEX(macfat_ops_lock);
static DEFINE_MUTEX(macfat_mount_lock);

/* ---- FatFs OS hooks ---- */

void *ff_memalloc(UINT msize)
{
	return kmalloc(msize, GFP_KERNEL);
}

void ff_memfree(void *mblock)
{
	kfree(mblock);
}

DWORD get_fattime(void)
{
	struct tm tm;
	int year;

	time64_to_tm(ktime_get_real_seconds(), 0, &tm);
	year = (int)tm.tm_year + 1900;
	if (year < 1980)
		return ((DWORD)(2026 - 1980) << 25) | (1U << 21) | (1U << 16);
	if (year > 2107)
		year = 2107;
	return ((DWORD)(year - 1980) << 25) |
	       ((DWORD)(tm.tm_mon + 1) << 21) |
	       ((DWORD)tm.tm_mday << 16) |
	       ((DWORD)tm.tm_hour << 11) |
	       ((DWORD)tm.tm_min << 5) |
	       ((DWORD)(tm.tm_sec >> 1));
}

/* ---- Helpers ---- */

static int fr_to_errno(FRESULT fr)
{
	switch (fr) {
	case FR_OK:
		return 0;
	case FR_NO_FILE:
	case FR_NO_PATH:
		return -ENOENT;
	case FR_EXIST:
		return -EEXIST;
	case FR_DENIED:
		return -EACCES;
	case FR_WRITE_PROTECTED:
		return -EROFS;
	case FR_INVALID_NAME:
	case FR_INVALID_PARAMETER:
	case FR_NO_FILESYSTEM:
		return -EINVAL;
	case FR_NOT_ENOUGH_CORE:
		return -ENOMEM;
	case FR_LOCKED:
		return -EBUSY;
	default:
		return -EIO;
	}
}

static struct timespec64 fat_ts_to_ts64(WORD fdate, WORD ftime)
{
	struct timespec64 ts = { .tv_sec = 0, .tv_nsec = 0 };
	int year = ((fdate >> 9) & 0x7f) + 1980;
	int mon = (fdate >> 5) & 0x0f;
	int day = fdate & 0x1f;
	int hour = (ftime >> 11) & 0x1f;
	int min = (ftime >> 5) & 0x3f;
	int sec = (ftime & 0x1f) * 2;

	if (mon >= 1 && mon <= 12 && day >= 1 && day <= 31)
		ts.tv_sec = mktime64(year, mon, day, hour, min, sec);
	return ts;
}

/*
 * Build a FatFs path with volume prefix ("0:/foo"). dentry_path_raw writes
 * near the end of buf; we leave 2 bytes at the front for "N:".
 */
static char *macfat_build_path(struct macfat_sb_info *sbi, struct dentry *dentry,
			       char *buf, int buflen)
{
	char *p;

	if (buflen < 4)
		return ERR_PTR(-ENAMETOOLONG);
	p = dentry_path_raw(dentry, buf + 2, buflen - 2);
	if (IS_ERR(p))
		return p;
	p -= 2;
	p[0] = sbi->vol_prefix[0];
	p[1] = ':';
	return p;
}

static void macfat_vol_root(struct macfat_sb_info *sbi, char *buf, int buflen)
{
	if (buflen < 4) {
		buf[0] = '\0';
		return;
	}
	buf[0] = sbi->vol_prefix[0];
	buf[1] = ':';
	buf[2] = '\0';
}

static const struct inode_operations macfat_dir_iops;
static const struct inode_operations macfat_file_iops;
static const struct file_operations macfat_dir_fops;
static const struct file_operations macfat_file_fops;

static struct inode *macfat_make_inode(struct super_block *sb, bool is_dir,
				       loff_t size, struct timespec64 mtime,
				       unsigned long ino)
{
	struct inode *inode = new_inode(sb);

	if (!inode)
		return NULL;

	inode->i_ino = ino ? ino : iunique(sb, 1);
	inode->i_uid = GLOBAL_ROOT_UID;
	inode->i_gid = GLOBAL_ROOT_GID;
	inode->i_size = size;
	inode->i_blocks = (size + 511) >> 9;
	inode_set_atime_to_ts(inode, mtime);
	inode_set_mtime_to_ts(inode, mtime);
	inode_set_ctime_to_ts(inode, mtime);

	if (is_dir) {
		inode->i_mode = S_IFDIR | 0755;
		set_nlink(inode, 2);
		inode->i_op = &macfat_dir_iops;
		inode->i_fop = &macfat_dir_fops;
	} else {
		inode->i_mode = S_IFREG | 0755;
		set_nlink(inode, 1);
		inode->i_op = &macfat_file_iops;
		inode->i_fop = &macfat_file_fops;
	}
	return inode;
}

/* ---- Regular file operations ---- */

static void macfat_try_fastseek(struct macfat_file *mf)
{
	DWORD *tbl;
	FRESULT fr;
	FSIZE_t sz;

	sz = f_size(&mf->fp);
	if (sz < MACFAT_FASTSEEK_MIN)
		return;

	tbl = kmalloc(MACFAT_CLMT_MAX * sizeof(DWORD), GFP_KERNEL);
	if (!tbl)
		return;
	tbl[0] = MACFAT_CLMT_MAX;
	mf->fp.cltbl = tbl;
	fr = f_lseek(&mf->fp, CREATE_LINKMAP);
	if (fr == FR_OK) {
		mf->cltbl = tbl;
		return;
	}
	/* Table too small or other error — fall back to slow seek */
	mf->fp.cltbl = NULL;
	kfree(tbl);
}

static int macfat_file_open(struct inode *inode, struct file *file)
{
	struct macfat_sb_info *sbi = inode->i_sb->s_fs_info;
	struct macfat_file *mf;
	char *path;
	BYTE mode = FA_READ;
	FRESULT fr;
	int ret = 0;

	if ((file->f_flags & O_ACCMODE) != O_RDONLY) {
		if (sb_rdonly(inode->i_sb))
			return -EROFS;
		mode |= FA_WRITE;
	}

	mf = kzalloc(sizeof(*mf), GFP_KERNEL);
	if (!mf)
		return -ENOMEM;

	mutex_lock(&macfat_ops_lock);
	path = macfat_build_path(sbi, file->f_path.dentry,
				 sbi->path_buf, sizeof(sbi->path_buf));
	if (IS_ERR(path)) {
		ret = PTR_ERR(path);
		goto out_unlock;
	}

	fr = f_open(&mf->fp, path, mode);
	if (fr != FR_OK) {
		ret = fr_to_errno(fr);
		goto out_unlock;
	}

	macfat_try_fastseek(mf);

	i_size_write(inode, f_size(&mf->fp));
	inode->i_blocks = (f_size(&mf->fp) + 511) >> 9;
	file->private_data = mf;

out_unlock:
	mutex_unlock(&macfat_ops_lock);
	if (ret)
		kfree(mf);
	return ret;
}

static int macfat_file_release(struct inode *inode, struct file *file)
{
	struct macfat_file *mf = file->private_data;

	if (!mf)
		return 0;

	mutex_lock(&macfat_ops_lock);
	i_size_write(inode, f_size(&mf->fp));
	inode->i_blocks = (f_size(&mf->fp) + 511) >> 9;
	f_close(&mf->fp);
	mutex_unlock(&macfat_ops_lock);

	kfree(mf->cltbl);
	kfree(mf);
	file->private_data = NULL;
	return 0;
}

static ssize_t macfat_file_read_iter(struct kiocb *iocb, struct iov_iter *to)
{
	struct file *file = iocb->ki_filp;
	struct inode *inode = file_inode(file);
	struct macfat_sb_info *sbi = inode->i_sb->s_fs_info;
	struct macfat_file *mf = file->private_data;
	FIL *fp;
	ssize_t total = 0;
	int ret = 0;

	if (!mf)
		return -EBADF;
	fp = &mf->fp;
	if (iocb->ki_pos < 0)
		return -EINVAL;

	while (iov_iter_count(to) > 0) {
		size_t chunk = min_t(size_t, iov_iter_count(to), MACFAT_IO_CHUNK);
		size_t copied;
		UINT br = 0;
		FRESULT fr;

		mutex_lock(&macfat_ops_lock);
		if (iocb->ki_pos >= (loff_t)f_size(fp)) {
			mutex_unlock(&macfat_ops_lock);
			break;
		}
		if (f_tell(fp) != (FSIZE_t)iocb->ki_pos) {
			fr = f_lseek(fp, (FSIZE_t)iocb->ki_pos);
			if (fr != FR_OK) {
				ret = fr_to_errno(fr);
				mutex_unlock(&macfat_ops_lock);
				break;
			}
		}
		fr = f_read(fp, sbi->io_buf, (UINT)chunk, &br);
		if (fr != FR_OK) {
			ret = fr_to_errno(fr);
			mutex_unlock(&macfat_ops_lock);
			break;
		}
		if (br == 0) {
			mutex_unlock(&macfat_ops_lock);
			break;
		}
		copied = copy_to_iter(sbi->io_buf, br, to);
		mutex_unlock(&macfat_ops_lock);

		iocb->ki_pos += copied;
		total += copied;
		if (copied < br) {
			ret = -EFAULT;
			break;
		}
		if (br < chunk)
			break;
		cond_resched();
	}

	return total > 0 ? total : ret;
}

static ssize_t macfat_file_write_iter(struct kiocb *iocb, struct iov_iter *from)
{
	struct file *file = iocb->ki_filp;
	struct inode *inode = file_inode(file);
	struct macfat_sb_info *sbi = inode->i_sb->s_fs_info;
	struct macfat_file *mf = file->private_data;
	FIL *fp;
	ssize_t total = 0;
	int ret = 0;

	if (!mf)
		return -EBADF;
	fp = &mf->fp;
	if (sb_rdonly(inode->i_sb))
		return -EROFS;
	if (iocb->ki_pos < 0)
		return -EINVAL;

	while (iov_iter_count(from) > 0) {
		size_t chunk = min_t(size_t, iov_iter_count(from), MACFAT_IO_CHUNK);
		size_t copied;
		UINT bw = 0;
		FRESULT fr;

		mutex_lock(&macfat_ops_lock);
		if ((iocb->ki_flags & IOCB_APPEND) ||
		    (file->f_flags & O_APPEND))
			iocb->ki_pos = (loff_t)f_size(fp);
		copied = copy_from_iter(sbi->io_buf, chunk, from);
		if (copied == 0) {
			ret = -EFAULT;
			mutex_unlock(&macfat_ops_lock);
			break;
		}
		if (f_tell(fp) != (FSIZE_t)iocb->ki_pos) {
			fr = f_lseek(fp, (FSIZE_t)iocb->ki_pos);
			if (fr != FR_OK) {
				ret = fr_to_errno(fr);
				mutex_unlock(&macfat_ops_lock);
				break;
			}
		}
		fr = f_write(fp, sbi->io_buf, (UINT)copied, &bw);
		i_size_write(inode, f_size(fp));
		inode->i_blocks = (f_size(fp) + 511) >> 9;
		if (fr != FR_OK) {
			ret = fr_to_errno(fr);
			mutex_unlock(&macfat_ops_lock);
			break;
		}
		mutex_unlock(&macfat_ops_lock);

		iocb->ki_pos += bw;
		total += bw;
		if (bw < copied) {
			ret = -ENOSPC;
			break;
		}
		cond_resched();
	}

	if (total > 0)
		inode_set_mtime_to_ts(inode, inode_set_ctime_current(inode));

	return total > 0 ? total : ret;
}

static int macfat_file_fsync(struct file *file, loff_t start, loff_t end,
			     int datasync)
{
	struct macfat_file *mf = file->private_data;
	FRESULT fr;

	(void)start;
	(void)end;
	(void)datasync;
	if (!mf)
		return 0;
	mutex_lock(&macfat_ops_lock);
	fr = f_sync(&mf->fp);
	mutex_unlock(&macfat_ops_lock);
	return fr_to_errno(fr);
}

static const struct file_operations macfat_file_fops = {
	.llseek		= generic_file_llseek,
	.read_iter	= macfat_file_read_iter,
	.write_iter	= macfat_file_write_iter,
	.mmap		= generic_file_readonly_mmap,
	.open		= macfat_file_open,
	.release	= macfat_file_release,
	.fsync		= macfat_file_fsync,
};

static int macfat_setattr(struct mnt_idmap *idmap, struct dentry *dentry,
			  struct iattr *attr)
{
	struct inode *inode = d_inode(dentry);
	struct macfat_sb_info *sbi = inode->i_sb->s_fs_info;
	int err;

	if (sb_rdonly(inode->i_sb))
		return -EROFS;

	err = setattr_prepare(idmap, dentry, attr);
	if (err)
		return err;

	if (attr->ia_valid & ATTR_SIZE) {
		FRESULT fr;

		if (!S_ISREG(inode->i_mode))
			return -EINVAL;
		if (attr->ia_size > (loff_t)0xffffffffU)
			return -EFBIG;

		mutex_lock(&macfat_ops_lock);
		if ((attr->ia_valid & ATTR_FILE) && attr->ia_file &&
		    attr->ia_file->private_data) {
			struct macfat_file *mf = attr->ia_file->private_data;
			FIL *fp = &mf->fp;

			if ((FSIZE_t)attr->ia_size != f_size(fp)) {
				fr = f_lseek(fp, (FSIZE_t)attr->ia_size);
				if (fr == FR_OK)
					fr = f_truncate(fp);
				if (fr == FR_OK)
					fr = f_sync(fp);
				err = fr_to_errno(fr);
			}
		} else {
			char *path = macfat_build_path(sbi, dentry, sbi->path_buf,
						       sizeof(sbi->path_buf));
			if (IS_ERR(path)) {
				err = PTR_ERR(path);
			} else {
				fr = f_open(&sbi->tmp_fil, path,
					    FA_READ | FA_WRITE);
				if (fr == FR_OK) {
					fr = f_lseek(&sbi->tmp_fil,
						     (FSIZE_t)attr->ia_size);
					if (fr == FR_OK)
						fr = f_truncate(&sbi->tmp_fil);
					f_close(&sbi->tmp_fil);
				}
				err = fr_to_errno(fr);
			}
		}
		if (!err) {
			i_size_write(inode, attr->ia_size);
			inode->i_blocks = (attr->ia_size + 511) >> 9;
		}
		mutex_unlock(&macfat_ops_lock);
		if (err)
			return err;
	}

	/* Allow mtime/atime/ctime updates; ignore chmod/chown silently on FAT */
	attr->ia_valid &= ~(ATTR_MODE | ATTR_UID | ATTR_GID);
	setattr_copy(idmap, inode, attr);
	return 0;
}

static const struct inode_operations macfat_file_iops = {
	.setattr	= macfat_setattr,
};

/* ---- Directory operations ---- */

static int macfat_dir_open(struct inode *inode, struct file *file)
{
	struct macfat_dir_handle *dh;

	dh = kzalloc(sizeof(*dh), GFP_KERNEL);
	if (!dh)
		return -ENOMEM;
	dh->next_pos = -1;
	file->private_data = dh;
	return 0;
}

static int macfat_dir_release(struct inode *inode, struct file *file)
{
	struct macfat_dir_handle *dh = file->private_data;

	(void)inode;
	if (!dh)
		return 0;
	if (dh->opened) {
		mutex_lock(&macfat_ops_lock);
		f_closedir(&dh->dp);
		mutex_unlock(&macfat_ops_lock);
	}
	kfree(dh);
	file->private_data = NULL;
	return 0;
}

static loff_t macfat_dir_llseek(struct file *file, loff_t offset, int whence)
{
	struct macfat_dir_handle *dh = file->private_data;
	loff_t ret = generic_file_llseek(file, offset, whence);

	if (ret >= 0 && dh) {
		dh->next_pos = -1;
		dh->has_pending = false;
	}
	return ret;
}

static inline loff_t macfat_dir_pos(const DIR *dp)
{
	/*
	 * Map FatFs's physical directory byte offset (dptr) into VFS dir_context
	 * positions >= 2 (0 = ".", 1 = ".."). Because dptr is a physical slot
	 * offset, unlinking earlier entries (0xE5) never shifts later entries.
	 * When dir_next() hits EOT it zeroes dp->sect without advancing dp->dptr.
	 */
	if (dp->sect == 0)
		return 2 + (loff_t)dp->dptr + 32;
	return 2 + (loff_t)dp->dptr;
}

static int macfat_iterate_shared(struct file *file, struct dir_context *ctx)
{
	struct inode *inode = file_inode(file);
	struct macfat_sb_info *sbi = inode->i_sb->s_fs_info;
	struct macfat_dir_handle *dh = file->private_data;
	char *path;
	FRESULT fr;
	int ret = 0;

	if (!dh)
		return -EBADF;

	if (ctx->pos == 0) {
		if (!dir_emit_dot(file, ctx))
			return 0;
		ctx->pos = 1;
	}
	if (ctx->pos == 1) {
		if (!dir_emit_dotdot(file, ctx))
			return 0;
		ctx->pos = 2;
	}

	mutex_lock(&macfat_ops_lock);

	/* Fast path: emit an entry buffered when the previous dir_emit() filled */
	if (dh->opened && dh->has_pending && ctx->pos == dh->pending_pos) {
		if (!dir_emit(ctx, dh->pending_name, strlen(dh->pending_name),
			      (unsigned long)(ctx->pos + 100),
			      dh->pending_dtype))
			goto out_unlock;
		dh->has_pending = false;
		ctx->pos = dh->pending_next_pos;
		dh->next_pos = ctx->pos;
	}

	if (!dh->opened || dh->next_pos < 0 || ctx->pos != dh->next_pos) {
		if (dh->opened) {
			f_closedir(&dh->dp);
			dh->opened = false;
		}
		dh->has_pending = false;
		path = macfat_build_path(sbi, file->f_path.dentry,
					 sbi->path_buf, sizeof(sbi->path_buf));
		if (IS_ERR(path)) {
			ret = PTR_ERR(path);
			goto out_unlock;
		}
		fr = f_opendir(&dh->dp, path);
		if (fr != FR_OK) {
			ret = fr_to_errno(fr);
			goto out_unlock;
		}
		dh->opened = true;
		dh->next_pos = 2;
	}

	for (;;) {
		unsigned char dtype;
		size_t namelen;
		loff_t next_pos;

		fr = f_readdir(&dh->dp, &sbi->fno_buf);
		if (fr != FR_OK) {
			ret = fr_to_errno(fr);
			break;
		}
		if (sbi->fno_buf.fname[0] == '\0')
			break;

		next_pos = macfat_dir_pos(&dh->dp);
		if (next_pos <= ctx->pos) {
			dh->next_pos = next_pos;
			continue;
		}

		dtype = (sbi->fno_buf.fattrib & AM_DIR) ? DT_DIR : DT_REG;
		namelen = strlen(sbi->fno_buf.fname);
		if (!dir_emit(ctx, sbi->fno_buf.fname, namelen,
			      (unsigned long)(ctx->pos + 100), dtype)) {
			/* Buffer this entry so the next getdents resumes here */
			if (namelen >= sizeof(dh->pending_name))
				namelen = sizeof(dh->pending_name) - 1;
			memcpy(dh->pending_name, sbi->fno_buf.fname, namelen);
			dh->pending_name[namelen] = '\0';
			dh->pending_dtype = dtype;
			dh->pending_pos = ctx->pos;
			dh->pending_next_pos = next_pos;
			dh->has_pending = true;
			dh->next_pos = next_pos;
			break;
		}
		ctx->pos = next_pos;
		dh->next_pos = next_pos;
	}

out_unlock:
	mutex_unlock(&macfat_ops_lock);
	return ret;
}

static const struct file_operations macfat_dir_fops = {
	.llseek		= macfat_dir_llseek,
	.read		= generic_read_dir,
	.iterate_shared	= macfat_iterate_shared,
	.open		= macfat_dir_open,
	.release	= macfat_dir_release,
};

static struct dentry *macfat_lookup(struct inode *dir, struct dentry *dentry,
				    unsigned int flags)
{
	struct macfat_sb_info *sbi = dir->i_sb->s_fs_info;
	struct inode *inode = NULL;
	char *path;
	FRESULT fr;

	mutex_lock(&macfat_ops_lock);
	path = macfat_build_path(sbi, dentry, sbi->path_buf, sizeof(sbi->path_buf));
	if (IS_ERR(path)) {
		mutex_unlock(&macfat_ops_lock);
		return ERR_CAST(path);
	}

	fr = f_stat(path, &sbi->fno_buf);
	if (fr == FR_OK) {
		struct timespec64 ts = fat_ts_to_ts64(sbi->fno_buf.fdate,
						      sbi->fno_buf.ftime);
		bool is_dir = (sbi->fno_buf.fattrib & AM_DIR) != 0;

		inode = macfat_make_inode(dir->i_sb, is_dir,
					  is_dir ? 0 : sbi->fno_buf.fsize,
					  ts, 0);
		mutex_unlock(&macfat_ops_lock);
		if (!inode)
			return ERR_PTR(-ENOMEM);
		return d_splice_alias(inode, dentry);
	}
	mutex_unlock(&macfat_ops_lock);

	if (fr == FR_NO_FILE || fr == FR_NO_PATH) {
		d_add(dentry, NULL);
		return NULL;
	}
	return ERR_PTR(fr_to_errno(fr));
}

static int macfat_create(struct mnt_idmap *idmap, struct inode *dir,
			 struct dentry *dentry, umode_t mode)
{
	struct macfat_sb_info *sbi = dir->i_sb->s_fs_info;
	struct inode *inode;
	struct timespec64 now;
	char *path;
	FRESULT fr;
	int ret = 0;

	if (sb_rdonly(dir->i_sb))
		return -EROFS;

	mutex_lock(&macfat_ops_lock);
	path = macfat_build_path(sbi, dentry, sbi->path_buf, sizeof(sbi->path_buf));
	if (IS_ERR(path)) {
		ret = PTR_ERR(path);
		goto out_unlock;
	}

	fr = f_open(&sbi->tmp_fil, path, FA_CREATE_NEW | FA_WRITE);
	if (fr != FR_OK) {
		ret = fr_to_errno(fr);
		goto out_unlock;
	}
	f_close(&sbi->tmp_fil);

	ktime_get_real_ts64(&now);
	inode = macfat_make_inode(dir->i_sb, false, 0, now, 0);
	if (!inode) {
		ret = -ENOMEM;
		goto out_unlock;
	}
	d_instantiate(dentry, inode);
	inode_set_mtime_to_ts(dir, inode_set_ctime_current(dir));

out_unlock:
	mutex_unlock(&macfat_ops_lock);
	return ret;
}

static struct dentry *macfat_mkdir(struct mnt_idmap *idmap, struct inode *dir,
				   struct dentry *dentry, umode_t mode)
{
	struct macfat_sb_info *sbi = dir->i_sb->s_fs_info;
	struct inode *inode;
	struct timespec64 now;
	char *path;
	FRESULT fr;
	int ret = 0;

	if (sb_rdonly(dir->i_sb))
		return ERR_PTR(-EROFS);

	mutex_lock(&macfat_ops_lock);
	path = macfat_build_path(sbi, dentry, sbi->path_buf, sizeof(sbi->path_buf));
	if (IS_ERR(path)) {
		ret = PTR_ERR(path);
		goto out_unlock;
	}

	fr = f_mkdir(path);
	if (fr != FR_OK) {
		ret = fr_to_errno(fr);
		goto out_unlock;
	}

	ktime_get_real_ts64(&now);
	inode = macfat_make_inode(dir->i_sb, true, 0, now, 0);
	if (!inode) {
		ret = -ENOMEM;
		goto out_unlock;
	}
	inc_nlink(dir);
	d_instantiate(dentry, inode);
	inode_set_mtime_to_ts(dir, inode_set_ctime_current(dir));

out_unlock:
	mutex_unlock(&macfat_ops_lock);
	return ERR_PTR(ret);
}

static int macfat_unlink(struct inode *dir, struct dentry *dentry)
{
	struct macfat_sb_info *sbi = dir->i_sb->s_fs_info;
	struct inode *inode = d_inode(dentry);
	char *path;
	FRESULT fr;
	int ret;

	if (sb_rdonly(dir->i_sb))
		return -EROFS;

	mutex_lock(&macfat_ops_lock);
	path = macfat_build_path(sbi, dentry, sbi->path_buf, sizeof(sbi->path_buf));
	if (IS_ERR(path)) {
		ret = PTR_ERR(path);
		goto out_unlock;
	}
	fr = f_unlink(path);
	ret = fr_to_errno(fr);
	if (!ret) {
		if (inode)
			clear_nlink(inode);
		inode_set_mtime_to_ts(dir, inode_set_ctime_current(dir));
	}

out_unlock:
	mutex_unlock(&macfat_ops_lock);
	return ret;
}

static int macfat_rmdir(struct inode *dir, struct dentry *dentry)
{
	struct macfat_sb_info *sbi = dir->i_sb->s_fs_info;
	struct inode *inode = d_inode(dentry);
	char *path;
	FRESULT fr;
	int ret;

	if (sb_rdonly(dir->i_sb))
		return -EROFS;

	mutex_lock(&macfat_ops_lock);
	path = macfat_build_path(sbi, dentry, sbi->path_buf, sizeof(sbi->path_buf));
	if (IS_ERR(path)) {
		ret = PTR_ERR(path);
		goto out_unlock;
	}
	fr = f_unlink(path);
	if (fr == FR_DENIED)
		ret = -ENOTEMPTY;
	else
		ret = fr_to_errno(fr);
	if (!ret) {
		if (inode)
			clear_nlink(inode);
		drop_nlink(dir);
		inode_set_mtime_to_ts(dir, inode_set_ctime_current(dir));
	}

out_unlock:
	mutex_unlock(&macfat_ops_lock);
	return ret;
}

static int macfat_rename(struct mnt_idmap *idmap,
			 struct inode *old_dir, struct dentry *old_dentry,
			 struct inode *new_dir, struct dentry *new_dentry,
			 unsigned int flags)
{
	struct macfat_sb_info *sbi = old_dir->i_sb->s_fs_info;
	char *old_path, *new_path;
	FRESULT fr;
	int ret;

	if (sb_rdonly(old_dir->i_sb))
		return -EROFS;
	if (flags & ~RENAME_NOREPLACE)
		return -EINVAL;

	mutex_lock(&macfat_ops_lock);
	old_path = macfat_build_path(sbi, old_dentry, sbi->path_buf,
				     sizeof(sbi->path_buf));
	if (IS_ERR(old_path)) {
		ret = PTR_ERR(old_path);
		goto out_unlock;
	}
	new_path = macfat_build_path(sbi, new_dentry, sbi->path_buf2,
				     sizeof(sbi->path_buf2));
	if (IS_ERR(new_path)) {
		ret = PTR_ERR(new_path);
		goto out_unlock;
	}

	/* POSIX rename replaces existing destination (unless NOREPLACE) */
	if (strcasecmp(old_path, new_path) != 0 &&
	    f_stat(new_path, &sbi->fno_buf) == FR_OK) {
		if (flags & RENAME_NOREPLACE) {
			ret = -EEXIST;
			goto out_unlock;
		}
		fr = f_unlink(new_path);
		if (fr != FR_OK) {
			ret = (fr == FR_DENIED) ? -ENOTEMPTY : fr_to_errno(fr);
			goto out_unlock;
		}
	}

	fr = f_rename(old_path, new_path);
	ret = fr_to_errno(fr);
	if (!ret) {
		inode_set_mtime_to_ts(old_dir, inode_set_ctime_current(old_dir));
		inode_set_mtime_to_ts(new_dir, inode_set_ctime_current(new_dir));
	}

out_unlock:
	mutex_unlock(&macfat_ops_lock);
	return ret;
}

static const struct inode_operations macfat_dir_iops = {
	.lookup		= macfat_lookup,
	.create		= macfat_create,
	.unlink		= macfat_unlink,
	.mkdir		= macfat_mkdir,
	.rmdir		= macfat_rmdir,
	.rename		= macfat_rename,
	.setattr	= macfat_setattr,
};

/* ---- Superblock & mount ---- */

static int macfat_statfs(struct dentry *dentry, struct kstatfs *buf)
{
	struct macfat_sb_info *sbi = dentry->d_sb->s_fs_info;
	DWORD fre_clst = 0;
	FATFS *fs = NULL;
	FRESULT fr;

	mutex_lock(&macfat_ops_lock);
	macfat_vol_root(sbi, sbi->path_buf, sizeof(sbi->path_buf));
	fr = f_getfree(sbi->path_buf, &fre_clst, &fs);
	if (fr == FR_OK && fs) {
		buf->f_type = MSDOS_SUPER_MAGIC;
		buf->f_bsize = (long)fs->csize * 512;
		buf->f_blocks = fs->n_fatent - 2;
		buf->f_bfree = fre_clst;
		buf->f_bavail = fre_clst;
		buf->f_namelen = FF_MAX_LFN;
	}
	mutex_unlock(&macfat_ops_lock);
	return fr_to_errno(fr);
}

static int macfat_show_options(struct seq_file *m, struct dentry *root)
{
	struct macfat_sb_info *sbi = root->d_sb->s_fs_info;

	seq_printf(m, ",id=%d,part=%d", sbi->dev.scsi_id, sbi->dev.part_num);
	return 0;
}

static const struct super_operations macfat_sops = {
	.statfs		= macfat_statfs,
	.drop_inode	= inode_just_drop,
	.show_options	= macfat_show_options,
};

enum macfat_param {
	Opt_id,
	Opt_part,
};

static const struct fs_parameter_spec macfat_fs_parameters[] = {
	fsparam_s32("id",	Opt_id),
	fsparam_s32("part",	Opt_part),
	{}
};

static int macfat_parse_source_id(const char *src)
{
	const char *p = src;

	if (!p || !*p || !strcmp(p, "auto") || !strcmp(p, "none") ||
	    !strcmp(p, "macfat"))
		return -1;
	if (!strncmp(p, "/dev/", 5))
		p += 5;
	if (!strncmp(p, "scsi", 4))
		p += 4;
	else if (!strncmp(p, "hd", 2))
		p += 2;
	if (p[0] >= '0' && p[0] <= '6' && p[1] == '\0')
		return p[0] - '0';
	return -EINVAL;
}

static int macfat_parse_param(struct fs_context *fc, struct fs_parameter *param)
{
	struct macfat_mount_opts *opts = fc->fs_private;
	struct fs_parse_result result;
	int opt;

	opt = fs_parse(fc, macfat_fs_parameters, param, &result);
	if (opt == -ENOPARAM) {
		opt = vfs_parse_fs_param_source(fc, param);
		if (opt != -ENOPARAM)
			return opt;
		return 0;
	}
	if (opt < 0)
		return opt;

	switch (opt) {
	case Opt_id:
		if (result.int_32 < 0 || result.int_32 > 6)
			return -EINVAL;
		opts->scsi_id = result.int_32;
		break;
	case Opt_part:
		if (result.int_32 < 0 || result.int_32 > 4)
			return -EINVAL;
		opts->part = result.int_32;
		break;
	}
	return 0;
}

static int macfat_fill_super(struct super_block *sb, struct fs_context *fc)
{
	struct macfat_mount_opts *opts = fc->fs_private;
	struct macfat_sb_info *sbi;
	struct inode *root_inode;
	struct timespec64 now;
	int req_id = opts->scsi_id;
	bool ro = sb_rdonly(sb);
	FRESULT fr;
	int ret;

	if (req_id < 0 && fc->source) {
		int src_id = macfat_parse_source_id(fc->source);

		if (src_id == -EINVAL) {
			pr_err("macfat: bad source '%s' (use scsi1 or auto)\n",
			       fc->source);
			return -EINVAL;
		}
		req_id = src_id;
	}

	sbi = kzalloc(sizeof(*sbi), GFP_KERNEL);
	if (!sbi)
		return -ENOMEM;

	sbi->opts = *opts;

	mutex_lock(&macfat_mount_lock);
	ret = macfat_scsi_attach(req_id, opts->part, ro, &sbi->dev, &sbi->pdrv);
	if (ret) {
		mutex_unlock(&macfat_mount_lock);
		kfree(sbi);
		return ret;
	}
	sbi->vol_prefix[0] = '0' + sbi->pdrv;
	sbi->vol_prefix[1] = ':';
	sbi->vol_prefix[2] = '\0';

	macfat_vol_root(sbi, sbi->path_buf, sizeof(sbi->path_buf));
	fr = f_mount(&sbi->fs, sbi->path_buf, 1);
	if (fr != FR_OK) {
		pr_err("macfat: SCSI ID %d FAT mount failed (FR=%d)\n",
		       sbi->dev.scsi_id, fr);
		macfat_scsi_detach(sbi->pdrv);
		mutex_unlock(&macfat_mount_lock);
		kfree(sbi);
		return fr_to_errno(fr);
	}
	mutex_unlock(&macfat_mount_lock);

	sb->s_fs_info = sbi;
	sb->s_maxbytes = (loff_t)0xffffffffU;
	sb->s_blocksize = 512;
	sb->s_blocksize_bits = 9;
	sb->s_magic = MSDOS_SUPER_MAGIC;
	sb->s_op = &macfat_sops;
	sb->s_d_flags = DCACHE_DONTCACHE;
	sb->s_time_gran = 2000000000U;	/* FAT 2-second timestamp granularity */

	ktime_get_real_ts64(&now);
	root_inode = macfat_make_inode(sb, true, 0, now, 1);
	if (!root_inode) {
		ret = -ENOMEM;
		goto err_unmount;
	}
	sb->s_root = d_make_root(root_inode);
	if (!sb->s_root) {
		ret = -ENOMEM;
		goto err_unmount;
	}

	pr_info("macfat: mounted SCSI ID %d (%s %s) part %d, %s, %u MB%s\n",
		sbi->dev.scsi_id, sbi->dev.vendor, sbi->dev.product,
		sbi->dev.part_num,
		sbi->fs.fs_type == FS_FAT32 ? "FAT32" :
		sbi->fs.fs_type == FS_FAT16 ? "FAT16" : "FAT12",
		sbi->dev.part_sectors / 2048,
		ro ? " (ro)" : "");
	return 0;

err_unmount:
	mutex_lock(&macfat_mount_lock);
	macfat_vol_root(sbi, sbi->path_buf, sizeof(sbi->path_buf));
	f_unmount(sbi->path_buf);
	macfat_scsi_detach(sbi->pdrv);
	mutex_unlock(&macfat_mount_lock);
	sb->s_fs_info = NULL;
	kfree(sbi);
	return ret;
}

static int macfat_get_tree(struct fs_context *fc)
{
	return get_tree_nodev(fc, macfat_fill_super);
}

static void macfat_free_fc(struct fs_context *fc)
{
	kfree(fc->fs_private);
}

static const struct fs_context_operations macfat_context_ops = {
	.free		= macfat_free_fc,
	.parse_param	= macfat_parse_param,
	.get_tree	= macfat_get_tree,
};

static int macfat_init_fs_context(struct fs_context *fc)
{
	struct macfat_mount_opts *opts;

	opts = kzalloc(sizeof(*opts), GFP_KERNEL);
	if (!opts)
		return -ENOMEM;
	opts->scsi_id = -1;
	opts->part = -1;
	fc->fs_private = opts;
	fc->ops = &macfat_context_ops;
	return 0;
}

static void macfat_kill_sb(struct super_block *sb)
{
	struct macfat_sb_info *sbi = sb->s_fs_info;

	kill_anon_super(sb);
	if (sbi) {
		char vol[4];

		mutex_lock(&macfat_mount_lock);
		macfat_vol_root(sbi, vol, sizeof(vol));
		f_unmount(vol);
		macfat_scsi_detach(sbi->pdrv);
		mutex_unlock(&macfat_mount_lock);
		pr_info("macfat: unmounted SCSI ID %d (pdrv %u)\n",
			sbi->dev.scsi_id, sbi->pdrv);
		kfree(sbi);
	}
}

static struct file_system_type macfat_fs_type = {
	.name		= "macfat",
	.init_fs_context = macfat_init_fs_context,
	.parameters	= macfat_fs_parameters,
	.kill_sb	= macfat_kill_sb,
};

static int __init init_macfat_fs(void)
{
	return register_filesystem(&macfat_fs_type);
}
fs_initcall(init_macfat_fs);
