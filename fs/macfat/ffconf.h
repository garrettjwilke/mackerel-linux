/* SPDX-License-Identifier: BSD-1-Clause */
/*
 * ChaN FatFs R0.15a configuration for Nugget Linux (68000, 4 MB, no MMU).
 * Tuned for minimal RAM footprint, heap-allocated LFN buffers (small kernel
 * stack), UTF-8 filenames, and single shared sector buffer per volume.
 *
 * Two volumes: Home (scsi1) + optional NugWiki corpus (scsi2).
 * Fast seek (CLMT) avoids rewalking FAT chains on large corpus files.
 */
#define FFCONF_DEF	5380	/* Revision ID */

#define FF_FS_READONLY	0
#define FF_FS_MINIMIZE	0
#define FF_USE_FIND	0
#define FF_USE_MKFS	0
#define FF_USE_FASTSEEK	1
#define FF_USE_EXPAND	0
#define FF_USE_CHMOD	0
#define FF_USE_LABEL	0
#define FF_USE_FORWARD	0
#define FF_USE_STRFUNC	0
#define FF_PRINT_LLI	0
#define FF_PRINT_FLOAT	0
#define FF_STRF_ENCODE	3

#define FF_CODE_PAGE	437
#define FF_USE_LFN	3	/* heap via ff_memalloc/ff_memfree (safe for 68k stack) */
#define FF_MAX_LFN	255
#define FF_LFN_UNICODE	2	/* UTF-8 (char *), native to Linux VFS */
#define FF_LFN_BUF	255
#define FF_SFN_BUF	12
#define FF_FS_RPATH	0

#define FF_VOLUMES	4	/* Home + Apps + NugWiki corpus + spare */
#define FF_STR_VOLUME_ID 0
#define FF_MULTI_PARTITION 0
#define FF_MIN_SS	512
#define FF_MAX_SS	512
#define FF_LBA64	0
#define FF_MIN_GPT	0x10000000
#define FF_USE_TRIM	0

#define FF_FS_TINY	1	/* share FATFS.win[] instead of 512 B per open FIL */
#define FF_FS_EXFAT	0
#define FF_FS_NORTC	0	/* use get_fattime() backed by kernel clock */
#define FF_NORTC_MON	1
#define FF_NORTC_MDAY	1
#define FF_NORTC_YEAR	2026
#define FF_FS_NOFSINFO	0
#define FF_FS_LOCK	0	/* serialized by macfat_ops_lock */
#define FF_FS_REENTRANT	0
#define FF_FS_TIMEOUT	1000
