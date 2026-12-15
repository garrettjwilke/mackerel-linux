// SPDX-License-Identifier: GPL-2.0
/*
 * Asante EN/SC SCSI Ethernet adapter on the Macintosh Plus.
 *
 * The EN/SC is a National DP8390 (the NE2000's chip) with 32 KB of buffer
 * memory behind a target-only SCSI interface: the host reads and writes
 * the 8390's registers one SCSI transaction each, and streams its
 * remote-DMA data port in another. It never interrupts: it's polled.
 * What's known of it comes from Asante's Mac driver ("MacCon ENSC, Driver
 * v5.2.8"; see asante/NOTES.md in the Nugget Linux tree), whose Plus code
 * this follows:
 *
 *  - A transaction: arbitrate (host ID 7), select the adapter, one opcode
 *    byte in command phase, then data. No status or message phase: the
 *    adapter leaves the bus itself.
 *  - 0xD0 | r: read 8390 register r, one byte in. 0xC0 | r: write it, one
 *    byte out. On the wire r is inverted: 15 - the 8390's register number.
 *  - 0xE8: the data port, in (the 8390's remote read, programmed first);
 *    0xE0: out. The bytes go by the 5380's pseudo-DMA, a byte each DRQ.
 *  - Buffer memory: pages 0x00-0x0b transmit, 0x0c-0x7f the receive ring.
 *
 * The 5380 is driven directly (scsi.c), not through a SCSI layer (which
 * this machine has no memory for). The adapter is found at boot by a standard
 * READ(6) of block 0 on each ID, which it answers with its identity and
 * Ethernet address. All its SCSI work is done in one worker, in process
 * context: the 8390 polled every tick, packets sent from there too.
 */
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/netdevice.h>
#include <linux/etherdevice.h>
#include <linux/skbuff.h>
#include <linux/workqueue.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>

#include <asm/macplus_scsi.h>

/* config.c: called at each vertical blank (asm/macplus.h; not included
 * here, its register names would clash with the 8390's) */
extern void macplus_vbl_add(void (*f)(void));
extern void macplus_vbl_del(void (*f)(void));

/* the 5380 primitives (scsi.c), under the names this driver had for them */
#define wait5380	mac_scsi_wait
#define bus_release	mac_scsi_release
#define bus_reset	mac_scsi_reset
#define arb_select	mac_scsi_select
#define byte_out	mac_scsi_byte_out
#define byte_in		mac_scsi_byte_in

/* ---- what it costs: /proc/ensc (cat it twice, some seconds apart) ---- */

extern unsigned long macplus_via_now(void);	/* config.c: 1.28 us units */

static struct {
	unsigned long runs, vbl, again, xmit, waits, regs, blocks, bytes;
	unsigned long work_t, wait_t, reg_t, block_t;	/* VIA ticks */
} st;

static int ensc_proc_show(struct seq_file *m, void *v)
{
	/* (ms: VIA ticks * 1.2766 us) */
#define MS(t)	((t) / 783)
	seq_printf(m, "worker runs %lu (from the vertical blank %lu, at once again %lu)\n",
		   st.runs, st.vbl, st.again);
	seq_printf(m, "worker time %lu ms, of it waiting after sending %lu ms (%lu waits)\n",
		   MS(st.work_t), MS(st.wait_t), st.waits);
	seq_printf(m, "sent %lu\n", st.xmit);
	seq_printf(m, "register transactions %lu, %lu ms\n", st.regs, MS(st.reg_t));
	seq_printf(m, "block transactions %lu, %lu bytes, %lu ms\n", st.blocks, st.bytes,
		   MS(st.block_t));
	seq_printf(m, "bus resets %u, the bus held up to %lu us\n", mac_scsi_resets,
		   mac_scsi_busy_max);
	seq_printf(m, "uptime %lu ms\n", MS(macplus_via_now()));
	return 0;
#undef MS
}

/* ---- the adapter's transactions ---- */

static int ensc_id = -1;

/* 8390 register r: read (0xD0) or write (0xC0) */
static int ensc_reg_(int r, u8 *v, bool write)
{
	unsigned long flags;
	int err;

	mac_scsi_bus_free();		/* (the wait for it with interrupts on) */
	local_irq_save(flags);
	err = arb_select(ensc_id);
	if (err)
		goto out;
	/* the opcode, in command phase */
	err = -ETIMEDOUT;
	if (wait5380(R_CSB, CSB_REQ, CSB_REQ, 100000))
		goto bad;
	S_WR(W_TCR) = TCR_CD;
	if (byte_out((write ? 0xc0 : 0xd0) | (15 - r)))
		goto bad;
	if (wait5380(R_CSB, CSB_REQ, CSB_REQ, 100000))
		goto bad;
	if (write) {
		S_WR(W_TCR) = 0;
		S_WR(W_ODR) = *v;
		S_WR(W_ICR) = ICR_DBUS;
		S_WR(W_ICR) = ICR_DBUS | ICR_ACK | ICR_BSY;	/* (as Asante's) */
		if (wait5380(R_CSB, CSB_REQ, 0, 100000))
			goto bad;
	} else {
		S_WR(W_TCR) = TCR_IO;
		if (byte_in(v))
			goto bad;
	}
	err = 0;
	bus_release();
	goto out;
bad:
	bus_reset();
out:
	local_irq_restore(flags);
	return err;
}

static int ensc_reg(int r, u8 *v, bool write)
{
	unsigned long t = macplus_via_now();
	int e = ensc_reg_(r, v, write);

	st.regs++;
	st.reg_t += macplus_via_now() - t;
	return e;
}

static u8 rreg(int r)
{
	u8 v = 0xff;

	ensc_reg(r, &v, false);
	return v;
}

static void wreg(int r, u8 v)
{
	ensc_reg(r, &v, true);
}

/*
 * After a block's bytes the real EN/SC keeps the bus (register commands
 * let it go at once): whatever phases it goes on to are taken, by hand,
 * until it does -- and shown, the first time, to learn what they are.
 */
static void ensc_drain(bool out)
{
	static bool told;
	char seen[64];
	unsigned long end = jiffies + HZ / 4;
	int n = 0, len = 0;

	seen[0] = 0;
	while (S_RD(R_CSB) & CSB_BSY) {
		u8 csb = S_RD(R_CSB), ph, b = 0;

		if (!(csb & CSB_REQ)) {
			if (time_after(jiffies, end))
				break;
			cpu_relax();
			continue;
		}
		ph = (csb & CSB_PHASE) >> 2;
		S_WR(W_TCR) = ph;
		if (ph & TCR_IO) {
			if (byte_in(&b))
				break;
		} else if (byte_out(ph == (4 | TCR_CD) ? 0x08 : 0))
			break;
		if (len < (int)sizeof(seen) - 8)
			len += snprintf(seen + len, sizeof(seen) - len, " %d:%02x", ph, b);
		n++;
		end = jiffies + HZ / 4;
	}
	if ((n || (S_RD(R_CSB) & CSB_BSY)) && !told) {
		told = true;
		pr_debug("ensc: after a block %s it went on for %d byte%s (phase:byte)%s%s\n",
			out ? "out" : "in", n, n == 1 ? "" : "s", seen,
			S_RD(R_CSB) & CSB_BSY ? ", still busy" : ", then let go");
	}
}

/* The data port: n bytes in (0xE8) or out (0xE0), a byte each DRQ */
static int ensc_block_(u8 *p, int n, bool out)
{
	unsigned long flags;
	int err;

	mac_scsi_bus_free();		/* (the wait for it with interrupts on) */
	local_irq_save(flags);
	err = arb_select(ensc_id);
	if (err) {
		local_irq_restore(flags);
		return err;
	}
	err = -ETIMEDOUT;
	if (wait5380(R_CSB, CSB_REQ, CSB_REQ, 100000))
		goto bad;
	S_WR(W_TCR) = TCR_CD;
	if (byte_out(out ? 0xe0 : 0xe8))
		goto bad;
	/*
	 * The bytes: its own loop, not mac_scsi_pdma, which gives up when the
	 * target asks in another phase or lets go -- the adapter isn't a
	 * standard target, and each give-up was a bus reset (250 ms, the CPU
	 * held): a connection kept the CPU busy. Here a byte is just waited
	 * for, as Asante's driver does.
	 */
	if (out) {
		S_WR(W_TCR) = 0;
		S_WR(W_MR) = MR_DMA;
		S_WR(W_ICR) = ICR_DBUS;
		S_WR(W_SDS) = 0;
	} else {
		S_WR(W_TCR) = TCR_IO;
		S_WR(W_MR) = MR_DMA;
		S_WR(W_SDIR) = 0;
	}
	/* (the bytes with interrupts on: the handshake waits for us) */
	local_irq_restore(flags);
	if (out) {
		volatile u8 *bsr = &S_RD(R_BSR), *dack = &DACK_WR;

		for (; n; n--) {
			if (!(*bsr & BSR_DRQ) && wait5380(R_BSR, BSR_DRQ, BSR_DRQ, 100000))
				goto bad_irq;
			*dack = *p++;
		}
		/* the last byte goes on its handshake after the loop: DRQ
		 * again (the chip wants another) says it has (or it's gone) */
		for (n = 5000; n-- && !(*bsr & BSR_DRQ) && (S_RD(R_CSB) & CSB_BSY); )
			udelay(1);
	} else {
		volatile u8 *bsr = &S_RD(R_BSR), *dack = &DACK_RD;

		for (; n; n--) {
			if (!(*bsr & BSR_DRQ) && wait5380(R_BSR, BSR_DRQ, BSR_DRQ, 100000))
				goto bad_irq;
			*p++ = *dack;
		}
	}
	local_irq_save(flags);
	S_WR(W_MR) = 0;
	S_WR(W_ICR) = 0;
	local_irq_restore(flags);
	ensc_drain(out);
	bus_release();
	return 0;
bad_irq:
	local_irq_save(flags);
	err = -ETIMEDOUT;
bad:
	pr_warn_ratelimited("ensc: a transfer failed: resetting the bus\n");
	bus_reset();
	local_irq_restore(flags);
	return err;
}

static int ensc_block(u8 *p, int n, bool out)
{
	unsigned long t = macplus_via_now();
	int r = ensc_block_(p, n, out);

	st.blocks++;
	st.bytes += n;
	st.block_t += macplus_via_now() - t;
	return r;
}

/* ---- the 8390 ---- */

#define CR	0x00		/* page 0 */
#define PSTART	0x01
#define PSTOP	0x02
#define BNRY	0x03
#define TPSR	0x04
#define TBCR0	0x05
#define TBCR1	0x06
#define ISR	0x07
#define RSAR0	0x08
#define RSAR1	0x09
#define RBCR0	0x0a
#define RBCR1	0x0b
#define RCR	0x0c
#define TCR	0x0d
#define DCR	0x0e
#define IMR	0x0f
#define PAR0	0x01		/* page 1 */
#define CURR	0x07
#define MAR0	0x08

#define CR_STP	0x01
#define CR_STA	0x02
#define CR_TXP	0x04
#define CR_RD0	0x08		/* remote read */
#define CR_RD1	0x10		/* remote write */
#define CR_RD2	0x20		/* no remote DMA */
#define CR_PS0	0x40		/* page 1 */

#define ISR_PRX	0x01
#define ISR_PTX	0x02
#define ISR_RXE	0x04
#define ISR_TXE	0x08
#define ISR_OVW	0x10
#define ISR_RDC	0x40
#define ISR_RST	0x80

#define TX_PAGE	0x00		/* transmit: pages 0x00-0x0b */
#define RX_START 0x0c		/* the receive ring: 0x0c-0x7f */
#define RX_STOP	0x80

struct ensc {
	struct net_device *dev;
	struct delayed_work work;
	spinlock_t lock;
	struct sk_buff *tx_skb;		/* to send (the worker sends it) */
	bool tx_busy;			/* one on the wire */
	unsigned long tx_start;
	u8 next;			/* the next packet's page */
	bool up;
	unsigned long hot_until;	/* traffic lately: checked each frame */
};

/* Remote read of n bytes at buffer address 'at' */
static int ensc_read_mem(int at, u8 *p, int n)
{
	int err;

	wreg(RBCR0, n & 0xff);
	wreg(RBCR1, n >> 8);
	wreg(RSAR0, at & 0xff);
	wreg(RSAR1, at >> 8);
	wreg(CR, CR_RD0 | CR_STA);
	err = ensc_block(p, n, false);
	wreg(ISR, ISR_RDC);
	return err;
}

static int ensc_write_mem(int at, const u8 *p, int n)
{
	int err, i;

	wreg(RBCR0, n & 0xff);
	wreg(RBCR1, n >> 8);
	wreg(RSAR0, at & 0xff);
	wreg(RSAR1, at >> 8);
	wreg(CR, CR_RD1 | CR_STA);
	err = ensc_block((u8 *)p, n, true);
	for (i = 0; i < 20 && !(rreg(ISR) & ISR_RDC); i++)
		;
	wreg(ISR, ISR_RDC);
	return err;
}

/* The 8390 from reset, as Asante's driver sets it up */
static void ensc_chip_init(struct ensc *e)
{
	const u8 *mac = e->dev->dev_addr;
	int i;

	wreg(RBCR0, 0);
	wreg(RBCR1, 0);
	wreg(ISR, ISR_RDC);
	wreg(CR, CR_STP | CR_RD2);
	for (i = 0; i < 50 && !(rreg(ISR) & ISR_RST); i++)
		mdelay(1);
	wreg(DCR, 0x48);		/* byte-wide, FIFO threshold 8 */
	wreg(RCR, 0x04);		/* broadcast too, no multicast: a home
					 * network's announcements, all read in
					 * over SCSI to be thrown away, kept the
					 * CPU busy */
	wreg(TCR, 0x02);		/* loopback while setting up */
	wreg(PSTART, RX_START);
	wreg(PSTOP, RX_STOP);
	wreg(BNRY, RX_STOP - 1);
	wreg(ISR, 0xff);
	wreg(IMR, 0x40);
	wreg(CR, CR_PS0 | CR_STP | CR_RD2);
	wreg(CURR, RX_START);
	for (i = 0; i < 6; i++)
		wreg(PAR0 + i, mac[i]);
	for (i = 0; i < 8; i++)
		wreg(MAR0 + i, 0);	/* (no multicast) */
	wreg(CR, CR_STA | CR_RD2);
	wreg(TCR, 0x00);
	e->next = RX_START;
	e->tx_busy = false;
}

static void ensc_receive(struct ensc *e)
{
	struct net_device *dev = e->dev;
	int curr, guard = 0;

	for (;;) {
		u8 hdr[4];
		int len, at;
		struct sk_buff *skb;

		wreg(CR, CR_PS0 | CR_STA | CR_RD2);
		curr = rreg(CURR);
		wreg(CR, CR_STA | CR_RD2);
		if (curr == e->next || ++guard > 16)
			break;
		if (ensc_read_mem(e->next << 8, hdr, 4))
			break;
		len = (hdr[2] | hdr[3] << 8) - 4;
		if (hdr[1] < RX_START || hdr[1] >= RX_STOP || len < 14 || len > 1518) {
			netdev_warn(dev, "receive ring garbled (%02x %02x %d): resetting\n",
				    hdr[0], hdr[1], len);
			dev->stats.rx_errors++;
			ensc_chip_init(e);
			return;
		}
		skb = netdev_alloc_skb(dev, len + 2);
		if (skb) {
			u8 *p;
			int first;

			skb_reserve(skb, 2);
			p = skb_put(skb, len);
			at = (e->next << 8) + 4;
			first = min(len, (RX_STOP << 8) - at);
			ensc_read_mem(at, p, first);
			if (first < len)
				ensc_read_mem(RX_START << 8, p + first, len - first);
			skb->protocol = eth_type_trans(skb, dev);
			dev->stats.rx_packets++;
			dev->stats.rx_bytes += len;
			netif_rx(skb);
		} else
			dev->stats.rx_dropped++;
		e->next = hdr[1];
		wreg(BNRY, e->next == RX_START ? RX_STOP - 1 : e->next - 1);
	}
	wreg(ISR, ISR_PRX | ISR_RXE);
}

static void ensc_transmit(struct ensc *e, struct sk_buff *skb)
{
	static const u8 zeros[ETH_ZLEN];
	int len = max_t(int, skb->len, ETH_ZLEN);

	ensc_write_mem(TX_PAGE << 8, skb->data, skb->len);
	if (skb->len < ETH_ZLEN)
		ensc_write_mem((TX_PAGE << 8) + skb->len, zeros, ETH_ZLEN - skb->len);
	wreg(TPSR, TX_PAGE);
	wreg(TBCR0, len & 0xff);
	wreg(TBCR1, len >> 8);
	wreg(CR, CR_STA | CR_TXP | CR_RD2);
	e->tx_busy = true;
	e->tx_start = jiffies;
	e->dev->stats.tx_bytes += len;
	dev_consume_skb_any(skb);
}

static void ensc_work(struct work_struct *w)
{
	struct ensc *e = container_of(w, struct ensc, work.work);
	struct sk_buff *skb = NULL;
	bool busy = false, rx = false;	/* (rx: something came in) */
	u8 isr;
	unsigned long t0;

	if (!e->up)
		return;
	t0 = macplus_via_now();
	st.runs++;
	mac_scsi_lock();
	isr = rreg(ISR);
	if (isr & ISR_OVW) {
		netdev_warn(e->dev, "receive ring overflow: resetting\n");
		e->dev->stats.rx_over_errors++;
		ensc_chip_init(e);
		isr = 0;
	}
	if (isr & (ISR_PTX | ISR_TXE)) {
		wreg(ISR, isr & (ISR_PTX | ISR_TXE));
		if (isr & ISR_TXE)
			e->dev->stats.tx_errors++;
		else
			e->dev->stats.tx_packets++;
		e->tx_busy = false;
	} else if (e->tx_busy && time_after(jiffies, e->tx_start + HZ)) {
		netdev_warn(e->dev, "transmit timed out: resetting\n");
		e->dev->stats.tx_errors++;
		ensc_chip_init(e);
	}
	if (isr & (ISR_PRX | ISR_RXE)) {
		ensc_receive(e);
		busy = rx = true;
	}
	if (!e->tx_busy) {
		spin_lock_bh(&e->lock);
		skb = e->tx_skb;
		e->tx_skb = NULL;
		spin_unlock_bh(&e->lock);
		if (skb) {
			ensc_transmit(e, skb);
			busy = true;
		}
		netif_wake_queue(e->dev);
	}
	/*
	 * Just sent: the answer is usually a millisecond or two behind, and a
	 * tick (40 ms) was most of a ping's time. Wait for it here, ~20 ms at
	 * most. (Polling flat out instead, rescheduled at once, kept the CPU
	 * from the program the answer was for: 240 ms.)
	 */
	if (skb) {
		unsigned long t1 = macplus_via_now();
		int i;

		st.xmit++;
		st.waits++;
		for (i = 0; i < 40; i++) {
			isr = rreg(ISR);
			if (isr & (ISR_PTX | ISR_TXE)) {
				wreg(ISR, isr & (ISR_PTX | ISR_TXE));
				if (isr & ISR_TXE)
					e->dev->stats.tx_errors++;
				else
					e->dev->stats.tx_packets++;
				e->tx_busy = false;
			}
			if (isr & (ISR_PRX | ISR_RXE)) {
				ensc_receive(e);
				rx = true;
				break;
			}
			udelay(300);
		}
		st.wait_t += macplus_via_now() - t1;
	}
	mac_scsi_unlock();
	st.work_t += macplus_via_now() - t0;
	if (busy && !skb)
		st.again++;
	/* (only what came in counts as traffic: a packet sent with no
	 * answer, a connection being tried, kept it looking hard) */
	if (rx)
		e->hot_until = jiffies + HZ / 2;
	/* at once again while packets keep coming; with traffic lately, every
	 * tick (and at each vertical blank: ensc_vbl); quiet for a second,
	 * every 3rd tick -- a wakeup of this worker costs some 15 ms of the
	 * Plus's time in the switches, beside the 2 ms of looking: each tick,
	 * idle, was over half the CPU */
	schedule_delayed_work(&e->work, busy && !skb ? 0 :
			      time_before(jiffies, e->hot_until + HZ) ? 1 : 3);
}

/*
 * The vertical blank (60 a second, while the desktop's up): with traffic
 * in the last half second, look now rather than at the next tick (25 a
 * second). A TCP download waits for each next segment, so a tick's wait
 * was paid again and again; idle, the 5380 isn't bothered more.
 */
static struct ensc *ensc_vbl_dev;

static void ensc_vbl(void)
{
	struct ensc *e = ensc_vbl_dev;

	if (e && e->up && time_before(jiffies, e->hot_until)) {
		st.vbl++;
		mod_delayed_work(system_percpu_wq, &e->work, 0);
	}
}

static netdev_tx_t ensc_start_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct ensc *e = netdev_priv(dev);

	spin_lock(&e->lock);
	if (e->tx_skb) {		/* (the queue is stopped: shouldn't be) */
		spin_unlock(&e->lock);
		return NETDEV_TX_BUSY;
	}
	e->tx_skb = skb;
	spin_unlock(&e->lock);
	netif_stop_queue(dev);
	mod_delayed_work(system_percpu_wq, &e->work, 0);
	return NETDEV_TX_OK;
}

static int ensc_open(struct net_device *dev)
{
	struct ensc *e = netdev_priv(dev);

	mac_scsi_lock();
	ensc_chip_init(e);
	mac_scsi_unlock();
	e->hot_until = jiffies;	/* (not 0: jiffies start just short of
					 * wrapping, and 0 was "lately" for the
					 * first 5 minutes) */
	e->up = true;
	netif_start_queue(dev);
	ensc_vbl_dev = e;
	macplus_vbl_add(ensc_vbl);
	schedule_delayed_work(&e->work, 0);
	return 0;
}

static int ensc_stop(struct net_device *dev)
{
	struct ensc *e = netdev_priv(dev);

	netif_stop_queue(dev);
	e->up = false;
	macplus_vbl_del(ensc_vbl);
	ensc_vbl_dev = NULL;
	cancel_delayed_work_sync(&e->work);
	mac_scsi_lock();
	wreg(CR, CR_STP | CR_RD2);
	mac_scsi_unlock();
	if (e->tx_skb) {
		dev_kfree_skb(e->tx_skb);
		e->tx_skb = NULL;
	}
	return 0;
}

static const struct net_device_ops ensc_ops = {
	.ndo_open		= ensc_open,
	.ndo_stop		= ensc_stop,
	.ndo_start_xmit		= ensc_start_xmit,
	.ndo_validate_addr	= eth_validate_addr,
	.ndo_set_mac_address	= eth_mac_addr,
};

/* ---- finding it ---- */

/*
 * An 8390 at ensc_id? Stopped, its ISR says reset (0x80) and its CR reads
 * back. Its station address: the page 1 registers (loaded at power-up?),
 * else the first bytes of its memory (an NE2000's address PROM is there).
 * What's read is shown, to learn the adapter from.
 */
static bool __init ensc_is_8390(u8 *mac)
{
	u8 cr, isr, par[6], mem[32];
	int i;

	wreg(CR, CR_STP | CR_RD2);
	mdelay(5);
	cr = rreg(CR);
	isr = rreg(ISR);
	pr_debug("ensc: ID %d, 8390 stopped: CR %02x ISR %02x\n", ensc_id, cr, isr);
	if ((cr & 0x3f) != (CR_STP | CR_RD2) || !(isr & ISR_RST))
		return false;
	wreg(CR, CR_PS0 | CR_STP | CR_RD2);
	for (i = 0; i < 6; i++)
		par[i] = rreg(PAR0 + i);
	wreg(CR, CR_STP | CR_RD2);
	pr_debug("ensc: station address registers: %pM\n", par);
	/* (remote DMA needs the chip started, in loopback, byte-wide) */
	wreg(DCR, 0x48);
	wreg(TCR, 0x02);
	wreg(CR, CR_STA | CR_RD2);
	memset(mem, 0, sizeof(mem));
	ensc_read_mem(0, mem, sizeof(mem));
	wreg(CR, CR_STP | CR_RD2);
	print_hex_dump_debug("ensc: memory 0: ", DUMP_PREFIX_NONE, 16, 1,
		       mem, sizeof(mem), false);
	if (is_valid_ether_addr(par))
		memcpy(mac, par, 6);
	else if (is_valid_ether_addr(mem))
		memcpy(mac, mem, 6);
	else {
		/* an NE2000's PROM, byte-wide: each byte twice */
		for (i = 0; i < 6; i++)
			mac[i] = mem[2 * i];
		if (!is_valid_ether_addr(mac) || mem[0] != mem[1])
			memset(mac, 0, 6);
	}
	return true;
}

static const char asante[] = "Asante Technologies, Inc.";

static int __init ensc_probe(void)
{
	static const u8 read0[6] = { 0x08, 0, 0, 0, 1, 0 };	/* READ(6) block 0 */
	struct net_device *dev;
	struct ensc *e;
	u8 *blk, mac[6];
	int id, got, st, model = 0, shift = 0, r;
	bool have_mac = false, inq_ok = true;

	blk = kmalloc(512, GFP_KERNEL);
	if (!blk)
		return -ENOMEM;
	mac_scsi_lock();
	bus_release();
	/* a SCSI bus reset first, as Asante's driver and INIT do (SCSIReset):
	 * the EN/SC may answer block 0 with its identity only after one */
	bus_reset();
	for (id = 6; id >= 0; id--) {
		int k;

		inq_ok = true;
		memset(blk, 0, 512);
		st = mac_scsi_cmd(id, read0, 6, blk, 512, false, &got);
		if (st == -ENODEV)
			continue;
		pr_debug("ensc: SCSI ID %d answers (status %d, %d bytes)\n", id, st, got);
		if (st != 0 || got < 0x190)
			continue;
		/* "Asante Technologies, Inc." where Asante's driver looks (a
		 * Pascal string at 0x150), or anywhere: the block as found,
		 * shifted, everything else read as far from it */
		for (k = 0; k + sizeof(asante) - 1 <= 512; k++)
			if (!memcmp(blk + k, asante, sizeof(asante) - 1))
				break;
		if (k != 0x151) {
			static const u8 inq[6] = { 0x12, 0, 0, 0, 36, 0 };	/* INQUIRY */
			u8 iq[36];
			int j, i, shown = 0, ff = 0, gi;

			/* (block 0's lines that aren't all 0xff, and the
			 * device's own name) */
			for (j = 0; j < 512; j++)
				ff += blk[j] == 0xff;
			pr_debug("ensc: block 0: %d of 512 bytes 0xff\n", ff);
			for (j = 0; j < 512 && shown < 20; j += 16) {
				for (i = 0; i < 16 && blk[j + i] == 0xff; i++)
					;
				if (i < 16) {
					print_hex_dump_debug("ensc: ", DUMP_PREFIX_NONE, 16, 1,
						       blk + j, 16, true);
					pr_debug("ensc:   (that was at 0x%03x)\n", j);
					shown++;
				}
			}
			memset(iq, 0, sizeof(iq));
			r = mac_scsi_cmd(id, inq, 6, iq, 36, false, &gi);
			inq_ok = r >= 0;
			if (r >= 0)
				pr_debug("ensc: INQUIRY: type %02x, \"%.8s\" \"%.16s\" \"%.4s\" (%d bytes)\n",
					iq[0], iq + 8, iq + 16, iq + 32, gi);
			else
				pr_debug("ensc: INQUIRY failed (%d)\n", r);
		}
		if (k + sizeof(asante) - 1 > 512) {
			/* no identity: is it an 8390, spoken to Asante's way?
			 * (only something that doesn't even answer INQUIRY,
			 * as the EN/SC doesn't: a disk would, and 0xc0-0xdf are
			 * vendor commands, who knows what to a disk) */
			if (inq_ok)
				continue;
			ensc_id = id;
			if (ensc_is_8390(mac)) {
				model = 1;
				have_mac = true;
				break;
			}
			ensc_id = -1;
			continue;
		}
		shift = k - 0x151;
		if (shift)
			pr_debug("ensc: its identity is at 0x%x, not 0x151: shifted %d\n", k, shift);
		if (0x100 + shift < 0 || 0x187 + shift > 511)
			continue;
		model = blk[0x17f + shift] == 7 &&
			!memcmp(blk + 0x180 + shift, "ENSC-02", 7) ? 2 : 1;
		break;
	}
	mac_scsi_unlock();
	if (id < 0) {
		kfree(blk);
		pr_info("ensc: no Asante EN/SC on the SCSI bus\n");
		return -ENODEV;
	}
	ensc_id = id;
	if (!have_mac) {
		memcpy(mac, blk + 0x100 + shift, 6);
		if (mac[3] == 0x40 && mac[4] > 0xdf)	/* (as Asante's driver) */
			mac[3] = 0x43;
	}
	kfree(blk);

	dev = alloc_etherdev(sizeof(struct ensc));
	if (!dev)
		return -ENOMEM;
	e = netdev_priv(dev);
	e->dev = dev;
	spin_lock_init(&e->lock);
	INIT_DELAYED_WORK(&e->work, ensc_work);
	if (is_valid_ether_addr(mac))
		eth_hw_addr_set(dev, mac);
	else {
		eth_hw_addr_random(dev);
		pr_debug("ensc: no Ethernet address found: a random local one\n");
	}
	dev->netdev_ops = &ensc_ops;
	dev->watchdog_timeo = 2 * HZ;
	if (register_netdev(dev)) {
		free_netdev(dev);
		return -EIO;
	}
	proc_create_single("ensc", 0444, NULL, ensc_proc_show);
	netdev_info(dev, "Asante EN/SC%s at SCSI ID %d, %pM\n",
		    model == 2 ? " (ENSC-02)" : "", id, dev->dev_addr);
	pr_debug("ensc: it held the bus up to %lu us after a transaction\n", mac_scsi_busy_max);
	return 0;
}
late_initcall(ensc_probe);
