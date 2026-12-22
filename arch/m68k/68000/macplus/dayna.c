// SPDX-License-Identifier: GPL-2.0
/*
 * DaynaPORT SCSI/Link Ethernet adapter on the Macintosh Plus (and what
 * emulates one: BlueSCSI v2's network mode, the Snow emulator).
 *
 * Unlike the Asante EN/SC (ensc.c) it speaks ordinary SCSI commands, with
 * whole frames: see daynaport/PROTOCOL.md in the Nugget Linux tree.
 *
 *  - Found by INQUIRY: vendor "Dayna", product "SCSI/Link". Its Ethernet
 *    address: the first 6 of the 18 bytes of command 0x09.
 *  - 0x0E enables it (CDB byte 5 bit 7) and disables it.
 *  - READ(6) 08 00 00 05 F4 C0: what it has received, as [6-byte header:
 *    length (with the 4-byte CRC) and flags][frame + CRC], one or more,
 *    or a header of length 0 with nothing.
 *  - WRITE(6) 0A 00 00 LL LL 80: a frame, as [4-byte header: its length]
 *    [the frame][4-byte header of length 0].
 *
 * It never interrupts and never disconnects: it's polled, as the EN/SC is,
 * from one worker. The 5380 is driven directly (scsi.c), headers by
 * REQ/ACK, frames by pseudo-DMA. All SCSI work is in process context (the
 * worker, open and stop, the probe), under mac_scsi_lock(), a mutex:
 * start_xmit (softirq) only hands the frame to the worker.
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
#include <linux/uaccess.h>
#include <linux/sockios.h>
#include <asm/macplus_scsi.h>

extern void macplus_vbl_add(void (*f)(void));	/* config.c */
extern void macplus_vbl_del(void (*f)(void));

#define DAYNA_OP_READ	0x08
#define DAYNA_OP_STATS	0x09	/* Ethernet address, then 3 counters */
#define DAYNA_OP_WRITE	0x0a
#define DAYNA_OP_ENABLE	0x0e
#define DAYNA_OP_WIFI	0x1c	/* BlueSCSI v2 vendor Wi-Fi commands */
#define DAYNA_WIFI_SCAN		0x01
#define DAYNA_WIFI_COMPLETE	0x02
#define DAYNA_WIFI_RESULTS	0x03
#define DAYNA_WIFI_INFO		0x04
#define DAYNA_WIFI_JOIN		0x05

#define DAYNA_IOCTL_WIFI_INFO	(SIOCDEVPRIVATE + 0)
#define DAYNA_IOCTL_WIFI_SCAN	(SIOCDEVPRIVATE + 1)
#define DAYNA_IOCTL_WIFI_JOIN	(SIOCDEVPRIVATE + 2)
#define DAYNA_WIFI_MAX_NETS	10

struct dayna_wifi_entry {
	char ssid[64];
	u8 bssid[6];
	s8 rssi;
	u8 channel;
	u8 flags;
	u8 _pad;
} __packed;

struct dayna_wifi_scan {
	u16 count;
	struct dayna_wifi_entry entries[DAYNA_WIFI_MAX_NETS];
} __packed;

struct dayna_wifi_join {
	char ssid[64];
	char key[64];
	u8 channel;
	u8 _pad;
} __packed;

/* READ's allocation length, as Dayna's own driver: the largest frame with
 * its CRC and header (more may come: Snow sends up to 8 packets a READ) */
#define DAYNA_READ_LEN	1524
#define DAYNA_RX_MAX	(ETH_FRAME_LEN + ETH_FCS_LEN)	/* 1518 */

struct dayna {
	struct net_device *dev;
	struct delayed_work work;
	spinlock_t lock;
	struct sk_buff *tx_skb;		/* to send (the worker sends it) */
	bool up;
	bool enabled;			/* true only when DAYNA_OP_ENABLE(on) succeeded */
	unsigned int resets;		/* mac_scsi_resets when last enabled */
	unsigned int errs;		/* consecutive SCSI errors */
	unsigned long hot_until;	/* traffic lately: checked each frame */
};

static int dayna_id = -1;

/* After CHECK CONDITION: its sense, read (and dropped), so that the next
 * command goes clean */
static void dayna_sense(void)
{
	static const u8 rs[6] = { 0x03, 0, 0, 0, 18, 0 };	/* REQUEST SENSE */
	u8 sense[18];

	mac_scsi_cmd(dayna_id, rs, 6, sense, sizeof(sense), false, NULL);
}

/* A command with up to len bytes of data in or out: its status, or an error */
static int dayna_cmd(const u8 *cdb, u8 *buf, int len, bool out)
{
	int st = mac_scsi_cmd(dayna_id, cdb, 6, buf, len, out, NULL);

	if (st == SAM_CHECK)
		dayna_sense();
	return st;
}

static int dayna_enable(struct dayna *d, bool on)
{
	const u8 cdb[6] = { DAYNA_OP_ENABLE, 0, 0, 0, 0, on ? 0x80 : 0 };
	int st;

	st = dayna_cmd(cdb, NULL, 0, false);
	if (st == SAM_CHECK)		/* (once more, after its sense) */
		st = dayna_cmd(cdb, NULL, 0, false);
	if (on) {
		if (st == SAM_GOOD) {
			d->enabled = true;
			d->resets = mac_scsi_resets;
			d->errs = 0;
		} else {
			d->enabled = false;
		}
	} else {
		d->enabled = false;
	}
	return st;
}

/*
 * One READ: every packet it brings, to the network stack. The number of
 * frames, or an error (the bus reset).
 */
static int dayna_receive(struct dayna *d)
{
	static const u8 cdb[6] = { DAYNA_OP_READ, 0, 0,
		DAYNA_READ_LEN >> 8, DAYNA_READ_LEN & 0xff, 0xc0 };
	struct net_device *dev = d->dev;
	int err, ph, frames = 0;

	err = mac_scsi_select(dayna_id);
	if (err)
		return err;
	err = mac_scsi_pio((u8 *)cdb, 6, PH_COMMAND);
	if (err)
		goto bad;
	/* packets while it stays in DATA IN (rather than trust the "more"
	 * flag: see PROTOCOL.md), then the status */
	for (;;) {
		struct sk_buff *skb;
		u8 hdr[6];
		int len;

		ph = mac_scsi_req(1000000);
		if (ph < 0) {
			err = ph;
			goto bad;
		}
		if (ph != PH_DATA_IN)
			break;
		err = mac_scsi_pio(hdr, 6, PH_DATA_IN);
		if (err)
			goto bad;
		len = hdr[0] << 8 | hdr[1];
		if (!len)
			continue;		/* nothing (the status comes next) */
		if (len < ETH_HLEN + ETH_FCS_LEN || len > DAYNA_RX_MAX) {
			netdev_warn(dev, "a packet of %d bytes?\n", len);
			dev->stats.rx_errors++;
			err = -EIO;
			goto bad;
		}
		skb = netdev_alloc_skb(dev, len + NET_IP_ALIGN);
		if (!skb) {
			/* (the rest of this READ dropped: mac_scsi_finish
			 * takes its bytes) */
			dev->stats.rx_dropped++;
			break;
		}
		skb_reserve(skb, NET_IP_ALIGN);
		err = mac_scsi_pdma(skb_put(skb, len), len, false);
		if (err) {
			dev_kfree_skb(skb);
			goto bad;
		}
		skb_trim(skb, len - ETH_FCS_LEN);
		skb->protocol = eth_type_trans(skb, dev);
		dev->stats.rx_packets++;
		dev->stats.rx_bytes += skb->len;
		netif_rx(skb);
		frames++;
	}
	err = mac_scsi_finish();
	if (err < 0)
		return err;
	if (err == SAM_CHECK) {
		dayna_sense();
		d->enabled = false;	/* re-enable on next tick after Unit Attention */
	}
	return frames;
bad:
	mac_scsi_reset();
	return err;
}

static int dayna_transmit(struct dayna *d, struct sk_buff *skb)
{
	static const u8 zeros[ETH_ZLEN];
	int len = max_t(int, skb->len, ETH_ZLEN), err;
	u8 cdb[6] = { DAYNA_OP_WRITE, 0, 0, len >> 8, len & 0xff, 0x80 };
	u8 hdr[4] = { len >> 8, len & 0xff, 0, 0 };

	err = mac_scsi_select(dayna_id);
	if (err)
		return err;
	err = mac_scsi_pio(cdb, 6, PH_COMMAND);
	if (!err)
		err = mac_scsi_pio(hdr, 4, PH_DATA_OUT);
	if (!err)
		err = mac_scsi_pdma(skb->data, skb->len, true);
	if (!err && skb->len < ETH_ZLEN)
		err = mac_scsi_pdma((u8 *)zeros, ETH_ZLEN - skb->len, true);
	if (!err)			/* the end: a header of length 0 */
		err = mac_scsi_pio((u8 *)zeros, 4, PH_DATA_OUT);
	if (err) {
		mac_scsi_reset();
		return err;
	}
	err = mac_scsi_finish();
	if (err == SAM_GOOD)
		d->dev->stats.tx_bytes += len;
	else if (err == SAM_CHECK) {
		dayna_sense();
		d->enabled = false;
	}
	return err;
}

static void dayna_tx_done(struct dayna *d, int st)
{
	if (st == SAM_GOOD)
		d->dev->stats.tx_packets++;
	else
		d->dev->stats.tx_errors++;
}

static void dayna_work(struct work_struct *w)
{
	struct dayna *d = container_of(w, struct dayna, work.work);
	struct sk_buff *skb;
	int got, i;
	bool busy = false, rx = false;	/* (rx: something came in) */

	if (!d->up)
		return;
	mac_scsi_lock();
	/* (a bus reset, anyone's, or a failed enable/Unit Attention: re-enable it) */
	if (!d->enabled || d->resets != mac_scsi_resets) {
		if (dayna_enable(d, true) != SAM_GOOD) {
			d->errs++;
			if (d->errs >= 4) {
				mac_scsi_reset();
				d->errs = 0;
			}
			mac_scsi_unlock();
			schedule_delayed_work(&d->work, HZ / 4);
			return;
		}
	}

	spin_lock_bh(&d->lock);
	skb = d->tx_skb;
	d->tx_skb = NULL;
	spin_unlock_bh(&d->lock);
	if (skb) {
		int txst = dayna_transmit(d, skb);

		dayna_tx_done(d, txst);
		if (txst < 0)
			d->enabled = false;
		dev_consume_skb_any(skb);
		netif_wake_queue(d->dev);
		busy = true;
	}

	/* what's come in: again at once while frames keep coming (a few
	 * READs: the queue's other work gets its turn) */
	for (i = 0; i < 4; i++) {
		got = dayna_receive(d);
		if (got < 0) {
			d->errs++;
			if (d->errs >= 4) {
				d->enabled = false;
				d->errs = 0;
			}
			break;
		}
		d->errs = 0;
		if (got == 0)
			break;
		busy = rx = true;
	}
	/*
	 * Just sent and nothing back yet: the answer is usually a millisecond
	 * or two behind, and a tick (40 ms) was most of a ping's time. Ask
	 * again for ~20 ms at most (as the EN/SC driver does).
	 */
	if (skb && got == 0) {
		/* (each a whole READ command, not a register as the EN/SC's:
		 * fewer, further apart -- 40 of them had been 50 ms or more) */
		for (i = 0; i < 8; i++) {
			udelay(2000);
			if (dayna_receive(d) != 0) {
				rx = true;
				break;
			}
		}
	}
	mac_scsi_unlock();
	/* (only what came in counts as traffic: see ensc.c) */
	if (rx)
		d->hot_until = jiffies + HZ / 2;
	/* at once again while frames keep coming; with traffic lately, every
	 * tick (and at each vertical blank: dayna_vbl); quiet for a second,
	 * every 3rd tick -- a wakeup of this worker costs some 15 ms of the
	 * Plus's time in the switches, beside the 2 ms of looking: each tick,
	 * idle, was over half the CPU */
	schedule_delayed_work(&d->work, busy && !skb ? 0 :
			      time_before(jiffies, d->hot_until + HZ) ? 1 : 3);
}

/* the vertical blank: with traffic in the last half second, look now
 * rather than at the next tick (see ensc_vbl) */
static struct dayna *dayna_vbl_dev;

static void dayna_vbl(void)
{
	struct dayna *d = dayna_vbl_dev;

	if (d && d->up && time_before(jiffies, d->hot_until))
		mod_delayed_work(system_percpu_wq, &d->work, 0);
}

static netdev_tx_t dayna_start_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct dayna *d = netdev_priv(dev);

	spin_lock(&d->lock);
	if (d->tx_skb) {		/* (the queue is stopped: shouldn't be) */
		spin_unlock(&d->lock);
		return NETDEV_TX_BUSY;
	}
	d->tx_skb = skb;
	spin_unlock(&d->lock);
	netif_stop_queue(dev);
	mod_delayed_work(system_percpu_wq, &d->work, 0);
	return NETDEV_TX_OK;
}

static void dayna_tx_timeout(struct net_device *dev, unsigned int txqueue)
{
	struct dayna *d = netdev_priv(dev);
	struct sk_buff *skb;

	spin_lock_bh(&d->lock);
	skb = d->tx_skb;
	d->tx_skb = NULL;
	spin_unlock_bh(&d->lock);
	if (skb)
		dev_kfree_skb_any(skb);
	d->enabled = false;
	dev->stats.tx_errors++;
	netif_wake_queue(dev);
	mod_delayed_work(system_percpu_wq, &d->work, 0);
}

static int dayna_open(struct net_device *dev)
{
	struct dayna *d = netdev_priv(dev);
	int st;

	mac_scsi_lock();
	st = dayna_enable(d, true);
	mac_scsi_unlock();
	if (st)
		netdev_warn(dev, "enabling it: %d (will retry)\n", st);
	d->hot_until = jiffies;	/* (not 0: jiffies start just short of
					 * wrapping, and 0 was "lately" for the
					 * first 5 minutes) */
	d->up = true;
	netif_start_queue(dev);
	dayna_vbl_dev = d;
	macplus_vbl_add(dayna_vbl);
	schedule_delayed_work(&d->work, 0);
	return 0;
}

static int dayna_stop(struct net_device *dev)
{
	struct dayna *d = netdev_priv(dev);

	netif_stop_queue(dev);
	d->up = false;
	macplus_vbl_del(dayna_vbl);
	dayna_vbl_dev = NULL;
	cancel_delayed_work_sync(&d->work);
	mac_scsi_lock();
	dayna_enable(d, false);
	mac_scsi_unlock();
	if (d->tx_skb) {
		dev_kfree_skb(d->tx_skb);
		d->tx_skb = NULL;
	}
	return 0;
}

static int dayna_wifi_info(struct dayna_wifi_entry *out)
{
	const u8 cdb[6] = { DAYNA_OP_WIFI, DAYNA_WIFI_INFO, 0, 0,
			    sizeof(*out) + 2, 0 };
	u8 buf[sizeof(*out) + 2];
	int st, got = 0;

	memset(buf, 0, sizeof(buf));
	mac_scsi_lock();
	st = mac_scsi_cmd(dayna_id, cdb, 6, buf, sizeof(buf), false, &got);
	if (st == SAM_CHECK)
		dayna_sense();
	mac_scsi_unlock();
	if (st != SAM_GOOD || got < (int)sizeof(*out) + 2)
		return -EIO;
	memcpy(out, buf + 2, sizeof(*out));
	out->ssid[sizeof(out->ssid) - 1] = 0;
	return 0;
}

static int dayna_wifi_scan(struct dayna_wifi_scan *out)
{
	const u8 cdb_scan[6] = { DAYNA_OP_WIFI, DAYNA_WIFI_SCAN, 0, 0, 1, 0 };
	const u8 cdb_done[6] = { DAYNA_OP_WIFI, DAYNA_WIFI_COMPLETE, 0, 0, 1, 0 };
	u16 rsz = 2 + sizeof(struct dayna_wifi_entry) * DAYNA_WIFI_MAX_NETS;
	const u8 cdb_res[6] = { DAYNA_OP_WIFI, DAYNA_WIFI_RESULTS, 0,
				rsz >> 8, rsz & 0xff, 0 };
	u8 status_byte = 0;
	u8 *buf;
	int st, got = 0, tries;
	u16 netsize, count;

	mac_scsi_lock();
	st = mac_scsi_cmd(dayna_id, cdb_scan, 6, &status_byte, 1, false, &got);
	if (st == SAM_CHECK)
		dayna_sense();
	mac_scsi_unlock();
	if (st != SAM_GOOD || got < 1 || status_byte == 0)
		return -EIO;

	for (tries = 0; tries < 40; tries++) {
		msleep(200);
		status_byte = 0;
		got = 0;
		mac_scsi_lock();
		st = mac_scsi_cmd(dayna_id, cdb_done, 6, &status_byte, 1, false, &got);
		if (st == SAM_CHECK)
			dayna_sense();
		mac_scsi_unlock();
		if (st == SAM_GOOD && got >= 1 && status_byte == 1)
			break;
	}
	if (tries >= 40)
		return -ETIMEDOUT;

	buf = kzalloc(rsz, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	got = 0;
	mac_scsi_lock();
	st = mac_scsi_cmd(dayna_id, cdb_res, 6, buf, rsz, false, &got);
	if (st == SAM_CHECK)
		dayna_sense();
	mac_scsi_unlock();
	if (st != SAM_GOOD || got < 2) {
		kfree(buf);
		return -EIO;
	}
	netsize = ((u16)buf[0] << 8) | buf[1];
	if (netsize > got - 2)
		netsize = got - 2;
	count = netsize / sizeof(struct dayna_wifi_entry);
	if (count > DAYNA_WIFI_MAX_NETS)
		count = DAYNA_WIFI_MAX_NETS;
	memset(out, 0, sizeof(*out));
	out->count = count;
	if (count > 0)
		memcpy(out->entries, buf + 2, count * sizeof(struct dayna_wifi_entry));
	kfree(buf);
	return 0;
}

static int dayna_wifi_join(const struct dayna_wifi_join *req)
{
	const u8 cdb[6] = { DAYNA_OP_WIFI, DAYNA_WIFI_JOIN, 0, 0,
			    sizeof(*req), 0 };
	struct dayna_wifi_join tmp = *req;
	int st;

	mac_scsi_lock();
	st = mac_scsi_cmd(dayna_id, cdb, 6, (u8 *)&tmp, sizeof(tmp), true, NULL);
	if (st == SAM_CHECK)
		dayna_sense();
	mac_scsi_unlock();
	return st == SAM_GOOD ? 0 : -EIO;
}

static int dayna_siocdevprivate(struct net_device *dev, struct ifreq *ifr,
				void __user *data, int cmd)
{
	if (dayna_id < 0)
		return -ENODEV;
	switch (cmd) {
	case DAYNA_IOCTL_WIFI_INFO: {
		struct dayna_wifi_entry ent;
		int err = dayna_wifi_info(&ent);

		if (err)
			return err;
		return copy_to_user(data, &ent, sizeof(ent)) ? -EFAULT : 0;
	}
	case DAYNA_IOCTL_WIFI_SCAN: {
		struct dayna_wifi_scan *scan;
		int err;

		scan = kzalloc(sizeof(*scan), GFP_KERNEL);
		if (!scan)
			return -ENOMEM;
		err = dayna_wifi_scan(scan);
		if (!err && copy_to_user(data, scan, sizeof(*scan)))
			err = -EFAULT;
		kfree(scan);
		return err;
	}
	case DAYNA_IOCTL_WIFI_JOIN: {
		struct dayna_wifi_join req;

		if (copy_from_user(&req, data, sizeof(req)))
			return -EFAULT;
		req.ssid[sizeof(req.ssid) - 1] = 0;
		req.key[sizeof(req.key) - 1] = 0;
		return dayna_wifi_join(&req);
	}
	default:
		return -EOPNOTSUPP;
	}
}

static const struct net_device_ops dayna_ops = {
	.ndo_open		= dayna_open,
	.ndo_stop		= dayna_stop,
	.ndo_start_xmit		= dayna_start_xmit,
	.ndo_tx_timeout		= dayna_tx_timeout,
	.ndo_siocdevprivate	= dayna_siocdevprivate,
	.ndo_validate_addr	= eth_validate_addr,
};

/* ---- finding it ---- */

static int __init dayna_probe(void)
{
	static const u8 inq[6] = { 0x12, 0, 0, 0, 36, 0 };	/* INQUIRY */
	static const u8 stats[6] = { DAYNA_OP_STATS, 0, 0, 0, 18, 0 };
	struct net_device *dev;
	struct dayna *d;
	u8 buf[36];
	int id, got, st;

	mac_scsi_lock();
	for (id = 6; id >= 0; id--) {
		if (mac_scsi_empty & (1 << id))	/* (the EN/SC's probe found nothing there) */
			continue;
		memset(buf, 0, sizeof(buf));
		st = mac_scsi_cmd(id, inq, 6, buf, sizeof(buf), false, &got);
		if (st < 0 || got < 32)
			continue;
		pr_debug("dayna: SCSI ID %d: type %02x, \"%.8s\" \"%.16s\"\n",
			 id, buf[0], buf + 8, buf + 16);
		if (!memcmp(buf + 8, "Dayna", 5) && !memcmp(buf + 16, "SCSI/Link", 9))
			break;
	}
	if (id < 0) {
		mac_scsi_unlock();
		pr_info("dayna: no DaynaPORT on the SCSI bus\n");
		return -ENODEV;
	}
	dayna_id = id;
	memset(buf, 0, sizeof(buf));
	st = dayna_cmd(stats, buf, 18, false);
	mac_scsi_unlock();

	dev = alloc_etherdev(sizeof(struct dayna));
	if (!dev)
		return -ENOMEM;
	d = netdev_priv(dev);
	d->dev = dev;
	spin_lock_init(&d->lock);
	INIT_DELAYED_WORK(&d->work, dayna_work);
	if (st == SAM_GOOD && is_valid_ether_addr(buf))
		eth_hw_addr_set(dev, buf);
	else {
		eth_hw_addr_random(dev);
		pr_warn("dayna: no Ethernet address from it (%d): a random local one\n", st);
	}
	dev->netdev_ops = &dayna_ops;
	dev->watchdog_timeo = 2 * HZ;
	if (register_netdev(dev)) {
		free_netdev(dev);
		return -EIO;
	}
	netdev_info(dev, "DaynaPORT SCSI/Link at SCSI ID %d, %pM\n", id, dev->dev_addr);
	return 0;
}
late_initcall(dayna_probe);
