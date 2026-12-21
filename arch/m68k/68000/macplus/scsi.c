// SPDX-License-Identifier: GPL-2.0
/*
 * The Mac Plus's NCR 5380 SCSI controller, driven directly: arbitration,
 * selection, REQ/ACK and pseudo-DMA transfers, and whole commands, for the
 * drivers of SCSI devices (the Asante EN/SC, ensc.c; the DaynaPORT,
 * dayna.c). See asm/macplus_scsi.h.
 *
 * The Plus has no SCSI interrupt or DMA: everything here polls. The 5380's
 * pseudo-DMA (DACK, at 0x580200) still saves the REQ/ACK handshake per
 * byte: the chip does it, the CPU waits for DRQ and moves the byte.
 */
#include <linux/kernel.h>
#include <linux/delay.h>
#include <linux/mutex.h>
#include <linux/irqflags.h>
#include <linux/printk.h>
#include <asm/macplus_scsi.h>

static DEFINE_MUTEX(mac_scsi_mutex);
unsigned int mac_scsi_resets;
unsigned long mac_scsi_busy_max;
u8 mac_scsi_empty;			/* IDs no one answered selection on */

void mac_scsi_lock(void)
{
	mutex_lock(&mac_scsi_mutex);
}

void mac_scsi_unlock(void)
{
	mutex_unlock(&mac_scsi_mutex);
}

int mac_scsi_wait(int reg, u8 mask, u8 want, unsigned long us)
{
	unsigned long n = us / 2 + 1;	/* (a pass is a couple of us) */

	while (n--) {
		if ((S_RD(reg) & mask) == want)
			return 0;
		udelay(1);
	}
	return -ETIMEDOUT;
}

void mac_scsi_release(void)
{
	S_WR(W_ICR) = 0;
	S_WR(W_MR) = 0;
	S_WR(W_TCR) = 0;
	S_WR(W_ODR) = 0;
}

/* A bus a target (or something) never let go, or left in a muddle: reset it */
void mac_scsi_reset(void)
{
	S_WR(W_MR) = 0;
	S_WR(W_ICR) = ICR_RST;
	udelay(30);
	S_WR(W_ICR) = 0;
	mac_scsi_resets++;
	mdelay(250);		/* targets come back from a reset */
}

/* The bus free: Asante's driver waits up to a second for it (the EN/SC
 * can hold it a while after a transfer), then resets it. (Called with
 * interrupts on, it can be long: mac_scsi_select's own is then short.) */
void mac_scsi_bus_free(void)
{
	unsigned long n;

	for (n = 0; n < 500000; n++) {
		if (!(S_RD(R_CSB) & (CSB_BSY | CSB_SEL))) {
			if (n * 2 > mac_scsi_busy_max)
				mac_scsi_busy_max = n * 2;
			return;
		}
		udelay(1);
	}
	pr_warn("scsi: the bus stays busy: resetting it\n");
	mac_scsi_reset();
}

int mac_scsi_select(int id)
{
	unsigned long flags;
	int tries;

	/* (arbitration and selection have bus timings to keep: no
	 * interrupts from the bus found free until the target is being
	 * selected -- the wait for it, with them on) */
	for (tries = 0; ; tries++) {
		mac_scsi_bus_free();
		local_irq_save(flags);
		if (!(S_RD(R_CSB) & (CSB_BSY | CSB_SEL))) {
			S_WR(W_ODR) = 1 << MAC_SCSI_HOST_ID;
			S_WR(W_MR) = 0;
			S_WR(W_MR) = MR_ARB;
			if (mac_scsi_wait(R_ICR, ICR_AIP, ICR_AIP, 100) == 0) {
				udelay(3);		/* arbitration delay */
				if (!(S_RD(R_ICR) & ICR_LA))
					break;
			}
			S_WR(W_MR) = 0;
		}
		local_irq_restore(flags);
		if (tries > 20)
			return -EBUSY;
		udelay(50);
	}
	/* select (as Asante's Plus code) */
	S_WR(W_TCR) = 0;
	S_WR(W_ICR) = ICR_BSY | ICR_SEL;
	S_WR(W_ODR) = (1 << MAC_SCSI_HOST_ID) | (1 << id);
	S_WR(W_ICR) = ICR_BSY | ICR_SEL | ICR_DBUS;
	S_WR(W_MR) = 0;
	S_WR(W_SER) = 0;
	S_WR(W_ICR) = ICR_SEL | ICR_DBUS;
	local_irq_restore(flags);
	if (mac_scsi_wait(R_CSB, CSB_BSY, CSB_BSY, 25000)) {	/* selection timeout (25 ms) */
		mac_scsi_release();
		mac_scsi_empty |= 1 << id;
		return -ENODEV;
	}
	mac_scsi_empty &= ~(1 << id);
	S_WR(W_ICR) = 0;
	return 0;
}

int mac_scsi_byte_out(u8 b)
{
	S_WR(W_ODR) = b;
	S_WR(W_ICR) = ICR_DBUS;
	S_WR(W_ICR) = ICR_DBUS | ICR_ACK;
	if (mac_scsi_wait(R_CSB, CSB_REQ, 0, 100000))
		return -ETIMEDOUT;
	S_WR(W_ICR) = 0;
	return 0;
}

int mac_scsi_byte_in(u8 *b)
{
	*b = S_RD(R_CSD);
	S_WR(W_ICR) = ICR_ACK;
	if (mac_scsi_wait(R_CSB, CSB_REQ, 0, 100000))
		return -ETIMEDOUT;
	S_WR(W_ICR) = 0;
	return 0;
}

int mac_scsi_req(unsigned long us)
{
	unsigned long n = us / 2 + 1;

	while (n--) {
		u8 csb = S_RD(R_CSB);

		if (!(csb & CSB_BSY))
			return -ENODEV;
		if (csb & CSB_REQ)
			return (csb & CSB_PHASE) >> 2;
		udelay(1);
	}
	return -ETIMEDOUT;
}

int mac_scsi_pio(u8 *p, int n, int phase)
{
	int r;

	while (n--) {
		r = mac_scsi_req(100000);
		if (r < 0)
			return r;
		if (r != phase)
			return -EIO;
		S_WR(W_TCR) = phase;
		r = phase & TCR_IO ? mac_scsi_byte_in(p) : mac_scsi_byte_out(*p);
		if (r)
			return r;
		p++;
	}
	return 0;
}

/* DRQ; or the target in another phase, or gone (-EIO); about 100 ms at most */
static int pdma_wait(void)
{
	unsigned long n = 50000;

#ifdef CONFIG_MACPLUS_RADIUS16
	/* Quick spin before falling back to udelay(1): BlueSCSI asserts DRQ fast */
	for (int k = 0; k < 8; k++) {
		if (S_RD(R_BSR) & BSR_DRQ)
			return 0;
	}
#endif
	while (n--) {
		u8 csb;

		if (S_RD(R_BSR) & BSR_DRQ)
			return 0;
		csb = S_RD(R_CSB);
		if (!(csb & CSB_BSY) ||
		    ((csb & CSB_REQ) && !(S_RD(R_BSR) & (BSR_PM | BSR_DRQ))))
			return -EIO;
		udelay(1);
	}
	return -ETIMEDOUT;
}

int mac_scsi_pdma(u8 *p, int n, bool out)
{
	unsigned long flags;
	int err = 0;

	local_irq_save(flags);
	if (out) {
		S_WR(W_TCR) = PH_DATA_OUT;
		S_WR(W_MR) = MR_DMA;
		S_WR(W_ICR) = ICR_DBUS;
		S_WR(W_SDS) = 0;
	} else {
		S_WR(W_TCR) = PH_DATA_IN;
		S_WR(W_MR) = MR_DMA;
		S_WR(W_SDIR) = 0;
	}
	/* (the bytes with interrupts on: the handshake waits for us) */
	local_irq_restore(flags);
	/* (a loop each way, its addresses in registers: some 40 cycles a
	 * byte, where one loop for both took 130) */
	if (out) {
		volatile u8 *bsr = &S_RD(R_BSR), *dack = &DACK_WR;

#ifdef CONFIG_MACPLUS_RADIUS16
		while (n >= 4) {
			if (unlikely(!(*bsr & BSR_DRQ)) && (err = pdma_wait())) goto stop;
			*dack = *p++;
			if (unlikely(!(*bsr & BSR_DRQ)) && (err = pdma_wait())) goto stop;
			*dack = *p++;
			if (unlikely(!(*bsr & BSR_DRQ)) && (err = pdma_wait())) goto stop;
			*dack = *p++;
			if (unlikely(!(*bsr & BSR_DRQ)) && (err = pdma_wait())) goto stop;
			*dack = *p++;
			n -= 4;
		}
#endif
		while (n) {
			if (!(*bsr & BSR_DRQ)) {
				err = pdma_wait();
				if (err)
					goto stop;
			}
			*dack = *p++;
			n--;
		}
	} else {
		volatile u8 *bsr = &S_RD(R_BSR), *dack = &DACK_RD;

		/*
		 * 512-byte sector disk reads (hd0root, macfat): handshake DRQ
		 * once per sector, then burst all 512 bytes in a tight unrolled
		 * move.b loop (36 bytes: fits in the 68020 I-cache and saves
		 * ~30 cycles/byte on 68000).
		 */
		if (n >= 512 && !(n & 511)) {
			while (n >= 512) {
				u32 cnt = 31;	/* 32 x 16 = 512 bytes */

				if (!(*bsr & BSR_DRQ)) {
					err = pdma_wait();
					if (err)
						goto stop;
				}
				__asm__ __volatile__(
					"1:\n\t"
					"move.b (%2),(%0)+\n\t"
					"move.b (%2),(%0)+\n\t"
					"move.b (%2),(%0)+\n\t"
					"move.b (%2),(%0)+\n\t"
					"move.b (%2),(%0)+\n\t"
					"move.b (%2),(%0)+\n\t"
					"move.b (%2),(%0)+\n\t"
					"move.b (%2),(%0)+\n\t"
					"move.b (%2),(%0)+\n\t"
					"move.b (%2),(%0)+\n\t"
					"move.b (%2),(%0)+\n\t"
					"move.b (%2),(%0)+\n\t"
					"move.b (%2),(%0)+\n\t"
					"move.b (%2),(%0)+\n\t"
					"move.b (%2),(%0)+\n\t"
					"move.b (%2),(%0)+\n\t"
					"dbra %1,1b\n\t"
					: "+a"(p), "+d"(cnt)
					: "a"(dack)
					: "memory", "cc");
				n -= 512;
			}
		} else {
			while (n >= 4) {
				if (unlikely(!(*bsr & BSR_DRQ)) && (err = pdma_wait())) goto stop;
				*p++ = *dack;
				if (unlikely(!(*bsr & BSR_DRQ)) && (err = pdma_wait())) goto stop;
				*p++ = *dack;
				if (unlikely(!(*bsr & BSR_DRQ)) && (err = pdma_wait())) goto stop;
				*p++ = *dack;
				if (unlikely(!(*bsr & BSR_DRQ)) && (err = pdma_wait())) goto stop;
				*p++ = *dack;
				n -= 4;
			}
			while (n) {
				if (!(*bsr & BSR_DRQ)) {
					err = pdma_wait();
					if (err)
						goto stop;
				}
				*p++ = *dack;
				n--;
			}
		}
	}
	/* out: the last byte goes on its handshake after the loop -- DRQ
	 * again (the chip wants another) says it has (or the target's gone,
	 * or moved on to another phase) */
	if (out) {
		unsigned long k = 5000;

		while (k-- && !(S_RD(R_BSR) & BSR_DRQ) && (S_RD(R_CSB) & CSB_BSY) &&
		       (S_RD(R_BSR) & BSR_PM))
			udelay(1);
	}
stop:
	local_irq_save(flags);
	S_WR(W_MR) = 0;
	S_WR(W_ICR) = 0;
	local_irq_restore(flags);
	return err;
}

int mac_scsi_phases(const u8 *cdb, int clen, u8 *buf, int len, bool out, int *got)
{
	int ci = 0, n = 0, status = -EIO, r;
	u8 b;

	for (;;) {
		int ph = mac_scsi_req(2000000);

		if (ph == -ENODEV)		/* bus free: done */
			break;
		if (ph < 0) {
			r = ph;
			goto bad;
		}
		S_WR(W_TCR) = ph;
		switch (ph) {
		case PH_DATA_OUT:
			r = mac_scsi_byte_out(out && n < len ? buf[n] : 0);
			n++;
			break;
		case PH_DATA_IN:
			r = mac_scsi_byte_in(&b);
			if (!out && n < len)
				buf[n++] = b;
			break;
		case PH_COMMAND:
			r = mac_scsi_byte_out(ci < clen ? cdb[ci++] : 0);
			break;
		case PH_STATUS:
			r = mac_scsi_byte_in(&b);
			status = b;
			break;
		case PH_MSG_OUT:		/* a no-op */
			r = mac_scsi_byte_out(0x08);
			break;
		case PH_MSG_IN:			/* (0: command complete) */
			r = mac_scsi_byte_in(&b);
			break;
		default:
			r = -EIO;
		}
		if (r)
			goto bad;
	}
	mac_scsi_release();
	if (got)
		*got = min(n, len);
	return status;
bad:
	mac_scsi_reset();
	return r;
}

int mac_scsi_cmd(int id, const u8 *cdb, int clen, u8 *buf, int len, bool out, int *got)
{
	int r = mac_scsi_select(id);

	if (r)
		return r;
	return mac_scsi_phases(cdb, clen, buf, len, out, got);
}
