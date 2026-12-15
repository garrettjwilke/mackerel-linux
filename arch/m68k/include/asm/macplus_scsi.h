/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The Mac Plus's NCR 5380, driven directly (arch/m68k/68000/macplus/scsi.c):
 * the bus primitives the SCSI Ethernet drivers share. There's no SCSI layer
 * (this machine has no memory for one); each driver runs its own
 * transactions with these, holding mac_scsi_lock() around them.
 *
 * (Not asm/macplus.h: its names would clash with the 8390's in ensc.c.)
 */
#ifndef _ASM_MACPLUS_SCSI_H
#define _ASM_MACPLUS_SCSI_H

#include <linux/types.h>

/* ---- the NCR 5380 (reads at 0x580000 + 16n, writes one byte up) ---- */

#define S_RD(r)		(*(volatile u8 *)(0x580000 + ((r) << 4)))
#define S_WR(r)		(*(volatile u8 *)(0x580001 + ((r) << 4)))
#define DACK_RD		(*(volatile u8 *)0x580260)	/* pseudo-DMA (at register 6: the SE and Classic want it there; the Plus takes any) */
#define DACK_WR		(*(volatile u8 *)0x580201)

/* registers: reads */
#define R_CSD	0	/* current SCSI data */
#define R_ICR	1
#define R_MR	2
#define R_TCR	3
#define R_CSB	4	/* current SCSI bus status */
#define R_BSR	5	/* bus and status */
/* writes */
#define W_ODR	0	/* output data */
#define W_ICR	1
#define W_MR	2
#define W_TCR	3
#define W_SER	4	/* select enable */
#define W_SDS	5	/* start DMA send */
#define W_SDIR	7	/* start DMA initiator receive */

#define ICR_DBUS 0x01
#define ICR_SEL	0x04
#define ICR_BSY	0x08
#define ICR_ACK	0x10
#define ICR_LA	0x20	/* (read) lost arbitration */
#define ICR_AIP	0x40	/* (read) arbitration in progress */
#define ICR_RST	0x80
#define MR_ARB	0x01
#define MR_DMA	0x02
#define TCR_IO	0x01
#define TCR_CD	0x02
#define TCR_MSG	0x04
#define CSB_BSY	0x40
#define CSB_REQ	0x20
#define CSB_SEL	0x02
#define CSB_PHASE 0x1c	/* MSG, C/D, I/O */
#define BSR_PM	0x08	/* phase match */
#define BSR_DRQ	0x40

/* information phases, as TCR's MSG C/D I/O bits */
#define PH_DATA_OUT	0
#define PH_DATA_IN	TCR_IO
#define PH_COMMAND	TCR_CD
#define PH_STATUS	(TCR_CD | TCR_IO)
#define PH_MSG_OUT	(TCR_MSG | TCR_CD)
#define PH_MSG_IN	(TCR_MSG | TCR_CD | TCR_IO)

#define MAC_SCSI_HOST_ID 7

/* SCSI status bytes */
#define SAM_GOOD	0x00
#define SAM_CHECK	0x02

/* One driver's transactions at a time. A mutex: process context only
 * (a worker, open/stop, a probe), never from start_xmit, a softirq or an
 * interrupt -- those hand the work to a worker. */
void mac_scsi_lock(void);
void mac_scsi_unlock(void);

/* Spin until (reg & mask) == want, about 'us' microseconds at most */
int mac_scsi_wait(int reg, u8 mask, u8 want, unsigned long us);
void mac_scsi_release(void);
void mac_scsi_reset(void);
/* Arbitrate (host ID 7), then select 'id' without attention: 0, -EBUSY
 * (arbitration lost), -ENODEV (nothing answers), -ETIMEDOUT */
int mac_scsi_select(int id);
/* One byte out / in by REQ/ACK, the target having asserted REQ */
int mac_scsi_byte_out(u8 b);
int mac_scsi_byte_in(u8 *b);
/* REQ: the phase the target asks for (PH_*), -ENODEV if it has let the bus
 * go, -ETIMEDOUT after about 'us' microseconds */
int mac_scsi_req(unsigned long us);
/* n bytes by REQ/ACK, all in 'phase' (else -EIO) */
int mac_scsi_pio(u8 *p, int n, int phase);
/* n bytes by pseudo-DMA in the current data phase, a byte each DRQ.
 * -EIO if the target moves to another phase first. */
int mac_scsi_pdma(u8 *p, int n, bool out);
/*
 * Every phase after selection, until the target lets the bus go: the CDB
 * out, up to len bytes of data in to buf or out from it (beyond len: in,
 * dropped; out, zeros), the status and message. The status, or an error
 * (the bus reset). *got (if not NULL): data bytes moved.
 */
int mac_scsi_phases(const u8 *cdb, int clen, u8 *buf, int len, bool out, int *got);
/* mac_scsi_select, then mac_scsi_phases */
int mac_scsi_cmd(int id, const u8 *cdb, int clen, u8 *buf, int len, bool out, int *got);
/* The rest of a transaction after its data (status and message) */
static inline int mac_scsi_finish(void)
{
	return mac_scsi_phases(NULL, 0, NULL, 0, false, NULL);
}

/* SCSI bus resets so far (a target may forget its state in one) */
extern unsigned int mac_scsi_resets;
/* the longest a target has held the bus after a transaction (us, roughly) */
extern unsigned long mac_scsi_busy_max;
/* IDs that didn't answer selection (bit n: ID n), last time asked: a
 * second driver's probe skips them rather than wait out each timeout */
extern u8 mac_scsi_empty;
/* waits (up to a second, then resets it) for the bus to be free: before
 * turning interrupts off for a transaction, so they aren't off for this */
void mac_scsi_bus_free(void);

#endif
