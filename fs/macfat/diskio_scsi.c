// SPDX-License-Identifier: GPL-2.0
/*
 * Low-level SCSI disk I/O for fs/macfat, talking directly to the Mac Plus/SE
 * NCR 5380 SCSI primitives (arch/m68k/68000/macplus/scsi.c) with no Linux
 * block layer. Supports MBR-partitioned and superfloppy FAT12/16/32 disks
 * on BlueSCSI and Snow.
 *
 * Up to FF_VOLUMES concurrent mounts (Home + NugWiki corpus).
 */
#include <linux/kernel.h>
#include <linux/string.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <asm/macplus.h>
#include <asm/macplus_scsi.h>

#include "ff.h"
#include "diskio.h"
#include "macfat_scsi.h"

#ifdef CONFIG_MACPLUS_RADIUS16
#define MACFAT_MAX_SECTORS	32	/* up to 16 KB per READ(10)/WRITE(10) */
#else
#define MACFAT_MAX_SECTORS	16	/* up to 8 KB per READ(10)/WRITE(10) */
#endif

static struct macfat_scsi_dev macfat_devs[FF_VOLUMES];

static void macfat_devs_init(void)
{
	static bool inited;
	int i;

	if (inited)
		return;
	for (i = 0; i < FF_VOLUMES; i++)
		macfat_devs[i].scsi_id = -1;
	inited = true;
}

static bool scsi_id_attached(int id)
{
	int i;

	for (i = 0; i < FF_VOLUMES; i++) {
		if (macfat_devs[i].scsi_id == id)
			return true;
	}
	return false;
}

static int alloc_pdrv(void)
{
	int i;

	macfat_devs_init();
	for (i = 0; i < FF_VOLUMES; i++) {
		if (macfat_devs[i].scsi_id < 0)
			return i;
	}
	return -EBUSY;
}

static int scsi_request_sense(int id, u8 sense[18])
{
	static const u8 cdb[6] = { 0x03, 0, 0, 0, 18, 0 };
	int got = 0, r;

	memset(sense, 0, 18);
	mac_scsi_lock();
	r = mac_scsi_cmd(id, cdb, 6, sense, 18, false, &got);
	mac_scsi_unlock();
	return r;
}

static int scsi_test_unit_ready(int id)
{
	static const u8 cdb[6] = { 0x00, 0, 0, 0, 0, 0 };
	u8 sense[18];
	int tries, r;

	for (tries = 0; tries < 5; tries++) {
		mac_scsi_lock();
		r = mac_scsi_cmd(id, cdb, 6, NULL, 0, false, NULL);
		mac_scsi_unlock();
		if (r == SAM_GOOD)
			return 0;
		if (r == SAM_CHECK) {
			scsi_request_sense(id, sense);
			msleep(20);
			continue;
		}
		if (r < 0)
			return r;
	}
	return -EIO;
}

static int scsi_inquiry_disk(int id, char vendor[9], char product[17])
{
	static const u8 cdb[6] = { 0x12, 0, 0, 0, 36, 0 };
	u8 buf[36];
	int got = 0, r, i;

	memset(buf, 0, sizeof(buf));
	mac_scsi_lock();
	r = mac_scsi_cmd(id, cdb, 6, buf, sizeof(buf), false, &got);
	mac_scsi_unlock();
	if (r == SAM_CHECK) {
		u8 sense[18];

		scsi_request_sense(id, sense);
		mac_scsi_lock();
		r = mac_scsi_cmd(id, cdb, 6, buf, sizeof(buf), false, &got);
		mac_scsi_unlock();
	}
	if (r != SAM_GOOD || got < 36)
		return -ENODEV;

	/* Peripheral device type 0x00 = Direct-Access Block Device */
	if ((buf[0] & 0x1f) != 0x00)
		return -ENODEV;

	/* Never touch SCSI Ethernet adapters that respond to INQUIRY */
	if (!memcmp(buf + 8, "Dayna", 5) || !memcmp(buf + 8, "Asante", 6))
		return -ENODEV;

	memcpy(vendor, buf + 8, 8);
	vendor[8] = '\0';
	for (i = 7; i >= 0 && vendor[i] == ' '; i--)
		vendor[i] = '\0';

	memcpy(product, buf + 16, 16);
	product[16] = '\0';
	for (i = 15; i >= 0 && product[i] == ' '; i--)
		product[i] = '\0';

	return 0;
}

static int scsi_read_capacity(int id, u32 *sectors)
{
	static const u8 cdb[10] = { 0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
	u8 buf[8];
	int got = 0, r;
	u32 last_lba, blklen;

	memset(buf, 0, sizeof(buf));
	mac_scsi_lock();
	r = mac_scsi_cmd(id, cdb, 10, buf, sizeof(buf), false, &got);
	mac_scsi_unlock();
	if (r == SAM_CHECK) {
		u8 sense[18];

		scsi_request_sense(id, sense);
		mac_scsi_lock();
		r = mac_scsi_cmd(id, cdb, 10, buf, sizeof(buf), false, &got);
		mac_scsi_unlock();
	}
	if (r != SAM_GOOD || got < 8)
		return -EIO;

	last_lba = get_unaligned_be32(buf);
	blklen = get_unaligned_be32(buf + 4);
	if (blklen != 512 || last_lba == 0 || last_lba == 0xffffffffU)
		return -EINVAL;

	*sectors = last_lba + 1;
	return 0;
}

static int scsi_cmd10_once(int id, bool write, u32 lba, u16 n, u8 *buf)
{
	u8 cdb[10] = {
		write ? 0x2a : 0x28, 0,
		(lba >> 24) & 0xff, (lba >> 16) & 0xff,
		(lba >> 8) & 0xff, lba & 0xff,
		0, (n >> 8) & 0xff, n & 0xff, 0
	};
	int r;

	mac_scsi_lock();
	r = mac_scsi_select(id);
	if (r)
		goto out;
	r = mac_scsi_pio(cdb, 10, PH_COMMAND);
	if (!r) {
		r = mac_scsi_req(2000000);
		if (r == (write ? PH_DATA_OUT : PH_DATA_IN))
			r = mac_scsi_pdma(buf, (int)n * 512, write);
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

static int scsi_rw_sectors(int id, bool write, u32 lba, u32 count, u8 *buf)
{
	u8 sense[18];

	while (count > 0) {
		u16 n = count > MACFAT_MAX_SECTORS ? MACFAT_MAX_SECTORS : count;
		int r = scsi_cmd10_once(id, write, lba, n, buf);

		if (r == SAM_CHECK) {
			scsi_request_sense(id, sense);
			r = scsi_cmd10_once(id, write, lba, n, buf);
		} else if (r != SAM_GOOD) {
			r = scsi_cmd10_once(id, write, lba, n, buf);
		}
		if (r != SAM_GOOD) {
			pr_err("macfat: SCSI ID %d %s LBA %u (%u sect) failed (%d)\n",
			       id, write ? "write" : "read", lba, n, r);
			return -EIO;
		}
		lba += n;
		count -= n;
		buf += (size_t)n * 512;
	}
	return 0;
}

static bool is_fat_bpb(const u8 *b)
{
	u16 bps, rsvd;
	u8 spc, nfats;

	if (b[510] != 0x55 || b[511] != 0xaa)
		return false;
	if (b[0] != 0xeb && b[0] != 0xe9)
		return false;
	bps = get_unaligned_le16(b + 11);
	spc = b[13];
	rsvd = get_unaligned_le16(b + 14);
	nfats = b[16];
	if (bps != 512 || rsvd == 0 || nfats < 1 || nfats > 2)
		return false;
	if (spc == 0 || (spc & (spc - 1)) != 0)
		return false;
	/* FAT12/16 fs type at +54, FAT32 fs type at +82 */
	if (!memcmp(b + 54, "FAT", 3) || !memcmp(b + 82, "FAT32", 5))
		return true;
	/* Some formatters omit the string; accept valid FAT32 root cluster */
	if (get_unaligned_le16(b + 17) == 0 && get_unaligned_le16(b + 22) == 0 &&
	    get_unaligned_le32(b + 36) > 0 && get_unaligned_le32(b + 44) >= 2)
		return true;
	return false;
}

static bool is_mbr_fat_type(u8 ptype)
{
	switch (ptype) {
	case 0x01:	/* FAT12 */
	case 0x04:	/* FAT16 <32M */
	case 0x06:	/* FAT16 */
	case 0x0b:	/* FAT32 CHS */
	case 0x0c:	/* FAT32 LBA */
	case 0x0e:	/* FAT16 LBA */
		return true;
	default:
		return false;
	}
}

static int probe_target_fat(int id, int req_part, bool ro,
			    struct macfat_scsi_dev *out)
{
	char vendor[9], product[17];
	u32 disk_sectors = 0;
	u8 *sec0, *secp;
	int r, p;

	r = scsi_inquiry_disk(id, vendor, product);
	if (r)
		return r;
	r = scsi_test_unit_ready(id);
	if (r)
		return r;
	r = scsi_read_capacity(id, &disk_sectors);
	if (r)
		return r;

	sec0 = kmalloc(512, GFP_KERNEL);
	secp = kmalloc(512, GFP_KERNEL);
	if (!sec0 || !secp) {
		r = -ENOMEM;
		goto out_free;
	}

	r = scsi_rw_sectors(id, false, 0, 1, sec0);
	if (r)
		goto out_free;

	/* Skip Apple Partition Map disks (Mac HFS drives) */
	if (sec0[0] == 'E' && sec0[1] == 'R') {
		r = -ENODEV;
		goto out_free;
	}

	/* Explicit superfloppy (part=0) */
	if (req_part == 0) {
		if (!is_fat_bpb(sec0)) {
			r = -EINVAL;
			goto out_free;
		}
		out->part_lba = 0;
		out->part_sectors = disk_sectors;
		out->part_num = 0;
		goto found;
	}

	/* Explicit MBR partition (part=1..4) */
	if (req_part >= 1 && req_part <= 4) {
		const u8 *e = sec0 + 446 + 16 * (req_part - 1);
		u32 start = get_unaligned_le32(e + 8);
		u32 len = get_unaligned_le32(e + 12);

		if (sec0[510] != 0x55 || sec0[511] != 0xaa ||
		    e[4] == 0 || start == 0 || len == 0 ||
		    start > disk_sectors || len > disk_sectors - start) {
			r = -EINVAL;
			goto out_free;
		}
		r = scsi_rw_sectors(id, false, start, 1, secp);
		if (r)
			goto out_free;
		if (!is_fat_bpb(secp)) {
			r = -EINVAL;
			goto out_free;
		}
		out->part_lba = start;
		out->part_sectors = len;
		out->part_num = req_part;
		goto found;
	}

	/* Auto: check MBR FAT partitions first */
	if (sec0[510] == 0x55 && sec0[511] == 0xaa) {
		for (p = 0; p < 4; p++) {
			const u8 *e = sec0 + 446 + 16 * p;
			u8 ptype = e[4];
			u32 start = get_unaligned_le32(e + 8);
			u32 len = get_unaligned_le32(e + 12);

			if (!is_mbr_fat_type(ptype))
				continue;
			if (start == 0 || len == 0 ||
			    start > disk_sectors || len > disk_sectors - start)
				continue;
			if (scsi_rw_sectors(id, false, start, 1, secp) == 0 &&
			    is_fat_bpb(secp)) {
				out->part_lba = start;
				out->part_sectors = len;
				out->part_num = p + 1;
				goto found;
			}
		}
	}

	/* Auto fallback: superfloppy FAT at LBA 0 */
	if (is_fat_bpb(sec0)) {
		out->part_lba = 0;
		out->part_sectors = disk_sectors;
		out->part_num = 0;
		goto found;
	}

	r = -ENODEV;
	goto out_free;

found:
	out->scsi_id = id;
	out->disk_sectors = disk_sectors;
	out->ro = ro;
	memcpy(out->vendor, vendor, sizeof(out->vendor));
	memcpy(out->product, product, sizeof(out->product));
	r = 0;

out_free:
	kfree(secp);
	kfree(sec0);
	return r;
}

int macfat_scsi_attach(int req_id, int req_part, bool ro,
		       struct macfat_scsi_dev *out, u8 *pdrv_out)
{
	struct macfat_scsi_dev dev;
	int id, r, pdrv;

	pdrv = alloc_pdrv();
	if (pdrv < 0)
		return pdrv;

	if (req_id >= 0) {
		if (req_id >= MAC_SCSI_HOST_ID)
			return -EINVAL;
		if (req_id == macplus_boot_scsi) {
			pr_warn("macfat: refusing SCSI ID %d (boot disk /dev/hd0)\n",
				req_id);
			return -EBUSY;
		}
		if (scsi_id_attached(req_id))
			return -EBUSY;
		memset(&dev, 0, sizeof(dev));
		r = probe_target_fat(req_id, req_part, ro, &dev);
		if (r)
			return r;
		macfat_devs[pdrv] = dev;
		if (out)
			*out = dev;
		if (pdrv_out)
			*pdrv_out = (u8)pdrv;
		return 0;
	}

	/* Auto-probe SCSI IDs 0..6, skipping boot / already-mounted / empty */
	for (id = 0; id < MAC_SCSI_HOST_ID; id++) {
		if (id == macplus_boot_scsi)
			continue;
		if (scsi_id_attached(id))
			continue;
		if (mac_scsi_empty & (1 << id))
			continue;
		memset(&dev, 0, sizeof(dev));
		if (probe_target_fat(id, req_part, ro, &dev) == 0) {
			macfat_devs[pdrv] = dev;
			if (out)
				*out = dev;
			if (pdrv_out)
				*pdrv_out = (u8)pdrv;
			return 0;
		}
	}
	return -ENODEV;
}

void macfat_scsi_detach(u8 pdrv)
{
	if (pdrv >= FF_VOLUMES)
		return;
	macfat_devs[pdrv].scsi_id = -1;
	macfat_devs[pdrv].disk_sectors = 0;
	macfat_devs[pdrv].part_lba = 0;
	macfat_devs[pdrv].part_sectors = 0;
}

/* ---- ChaN FatFs diskio callbacks ---- */

static struct macfat_scsi_dev *dev_for(BYTE pdrv)
{
	if (pdrv >= FF_VOLUMES)
		return NULL;
	if (macfat_devs[pdrv].scsi_id < 0)
		return NULL;
	return &macfat_devs[pdrv];
}

DSTATUS disk_status(BYTE pdrv)
{
	struct macfat_scsi_dev *d = dev_for(pdrv);

	if (!d)
		return STA_NOINIT;
	return d->ro ? STA_PROTECT : 0;
}

DSTATUS disk_initialize(BYTE pdrv)
{
	return disk_status(pdrv);
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, LBA_t sector, UINT count)
{
	struct macfat_scsi_dev *d = dev_for(pdrv);

	if (!d)
		return RES_NOTRDY;
	if (count == 0)
		return RES_OK;
	if (sector >= d->part_sectors ||
	    count > d->part_sectors - sector)
		return RES_PARERR;
	if (scsi_rw_sectors(d->scsi_id, false,
			    d->part_lba + (u32)sector, count, buff))
		return RES_ERROR;
	return RES_OK;
}

DRESULT disk_write(BYTE pdrv, const BYTE *buff, LBA_t sector, UINT count)
{
	struct macfat_scsi_dev *d = dev_for(pdrv);

	if (!d)
		return RES_NOTRDY;
	if (d->ro)
		return RES_WRPRT;
	if (count == 0)
		return RES_OK;
	if (sector >= d->part_sectors ||
	    count > d->part_sectors - sector)
		return RES_PARERR;
	if (scsi_rw_sectors(d->scsi_id, true,
			    d->part_lba + (u32)sector, count, (u8 *)buff))
		return RES_ERROR;
	return RES_OK;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff)
{
	struct macfat_scsi_dev *d = dev_for(pdrv);

	if (!d)
		return RES_NOTRDY;

	switch (cmd) {
	case CTRL_SYNC:
		return RES_OK;
	case GET_SECTOR_COUNT:
		*(LBA_t *)buff = d->part_sectors;
		return RES_OK;
	case GET_SECTOR_SIZE:
		*(WORD *)buff = 512;
		return RES_OK;
	case GET_BLOCK_SIZE:
		*(DWORD *)buff = 1;
		return RES_OK;
	default:
		return RES_PARERR;
	}
}
