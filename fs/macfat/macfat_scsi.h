/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MACFAT_SCSI_H
#define _MACFAT_SCSI_H

#include <linux/types.h>

struct macfat_scsi_dev {
	int scsi_id;		/* 0..6, or -1 if detached */
	u32 disk_sectors;	/* total 512-byte sectors on SCSI target */
	u32 part_lba;		/* partition starting LBA (0 = superfloppy) */
	u32 part_sectors;	/* partition length in 512-byte sectors */
	int part_num;		/* 0 = superfloppy, 1..4 = MBR partition */
	bool ro;
	char vendor[9];
	char product[17];
};

/*
 * Probe and attach a SCSI target containing a FAT12/16/32 filesystem onto a
 * free FatFs physical drive (0 .. FF_VOLUMES-1).
 * req_id:   0..6 for a specific SCSI target, or -1 to auto-probe (skipping
 *           macplus_boot_scsi, already-attached IDs, and non-disk targets).
 * req_part: 0 for raw superfloppy, 1..4 for explicit MBR partition, or -1
 *           for auto-detect (MBR FAT partition first, then superfloppy).
 * pdrv_out: receives the FatFs physical drive number on success.
 */
int macfat_scsi_attach(int req_id, int req_part, bool ro,
		       struct macfat_scsi_dev *out, u8 *pdrv_out);
void macfat_scsi_detach(u8 pdrv);

#endif /* _MACFAT_SCSI_H */
