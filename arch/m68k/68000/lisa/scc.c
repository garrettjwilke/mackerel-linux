// SPDX-License-Identifier: GPL-2.0
/*
 * The Lisa's serial ports, its Z8530 SCC: ttyS0 is Serial A (channel A),
 * ttyS1 Serial B. 8N1, no flow control; the baud rate from termios.
 *
 * A plain tty driver rather than serial_core's (the Plus's macplus_scc.c):
 * that layer is 16 KB more of the kernel, and on a 2 MB Lisa the kernel is
 * RAM for good (the desktop swapped with it).
 *
 * The clocks (Lisa Hardware Manual 6.4): PCLK is 4 MHz, and channel B's
 * RTxC a 3.6864 MHz oscillator; nothing drives channel A's RTxC. So A's
 * baud rate generator runs from PCLK, which divides well only up to 9600;
 * B's from its RTxC: up to 57600 exactly (19200 is what keeps up).
 * x16 clock mode: baud = clk / (32 * (tc + 2)).
 *
 * The interrupt (level 6) works like an FIQ, as the Plus's: Linux's "off"
 * is IPL 5 (irqflags.h), so the SCC gets in anywhere. Received bytes go
 * into a ring, most of them by the vector's fast path (lisa_scc_entry in
 * ints.c); the rest of the interrupts come to lisa_scc_fast_irq() here,
 * at IPL 7, which must not call into the kernel. scc_kick() hands the
 * ring to the tty layer, and wakes writers, from a context where it may:
 * the tick, or the interrupt when the interrupted code had interrupts on
 * and SCC_RX_BATCH bytes wait (not a timer: on a 68000 softirqs often go
 * to ksoftirqd, an ordinary thread, which can wait a second).
 *
 * Everything else that touches the SCC masks it (lisa_hard_irq_save) for
 * the few instructions a register takes: a register is a pointer write
 * and an access, which the handler mustn't split.
 */
#include <linux/kernel.h>
#include <linux/console.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/kfifo.h>
#include <linux/serial.h>
#include <linux/seq_file.h>
#include <linux/tty.h>
#include <linux/tty_driver.h>
#include <linux/tty_flip.h>
#include <asm/lisa.h>

#define SCC_NR		2
#define SCC_RX_RING	LISA_SCC_RXQ_RING	/* power of 2 */
#define SCC_RX_BATCH	LISA_SCC_RXQ_BATCH
#define SCC_BAUD_MIN	300
#define WAKEUP_CHARS	256		/* (serial_core.h's) */

struct scc_chan {
	struct tty_port port;
	volatile u8 *ctl, *data;
	u8 ip_rx, ip_tx, ip_ext;	/* this channel's RR3 bits */
	u8 wr14;			/* the BRG's clock: PCLK or RTxC */
	unsigned long clk;
	bool on;			/* open */
	bool tx_wake;			/* set by the handler */
	u8 wr5;				/* DTR, RTS */
	unsigned int rx_head, rx_tail;	/* head: the handlers, tail: scc_kick */
	unsigned long rx_jiffies;	/* the last hand-on */
	u32 rx_count, rx_lost, tx_count;
	u8 rx_buf[SCC_RX_RING];
	u8 rx_flag[SCC_RX_RING];
};

static struct scc_chan scc_chans[SCC_NR] = {
	{ .ctl = &LISA_SCC_A_CTL, .data = &LISA_SCC_A_DATA,
	  .ip_rx = 0x20, .ip_tx = 0x10, .ip_ext = 0x08,
	  .wr14 = 0x03, .clk = 4000000 },
	{ .ctl = &LISA_SCC_B_CTL, .data = &LISA_SCC_B_DATA,
	  .ip_rx = 0x04, .ip_tx = 0x02, .ip_ext = 0x01,
	  .wr14 = 0x01, .clk = 3686400 },
};
static unsigned int scc_users;		/* ports open; MIE is on while > 0 */
static struct tty_driver *scc_driver;

static inline void scc_nop(void)
{
	__asm__ __volatile__("nop");
}

static void scc_wr(struct scc_chan *c, u8 reg, u8 val)
{
	unsigned short sr = lisa_hard_irq_save();

	if (reg) {
		*c->ctl = reg;
		scc_nop();
	}
	*c->ctl = val;
	scc_nop();
	lisa_hard_irq_restore(sr);
}

static u8 scc_rr(struct scc_chan *c, u8 reg)
{
	unsigned short sr = lisa_hard_irq_save();
	u8 v;

	if (reg) {
		*c->ctl = reg;
		scc_nop();
	}
	v = *c->ctl;
	scc_nop();
	lisa_hard_irq_restore(sr);
	return v;
}

/* the handler: what's come in, into the ring (with its errors) */
static void scc_rx_chars(struct scc_chan *c)
{
	unsigned int head = c->rx_head;

	while (scc_rr(c, 0) & 0x01) {
		u8 err = scc_rr(c, 1);
		u8 ch = *c->data;
		u8 flag = TTY_NORMAL;

		if (err & 0x70) {		/* framing, overrun, parity */
			scc_wr(c, 0, 0x30);	/* error reset */
			flag = err & 0x40 ? TTY_FRAME : err & 0x20 ? TTY_OVERRUN : TTY_PARITY;
		}
		if (!c->on)
			continue;
		c->rx_count++;
		if (head - READ_ONCE(c->rx_tail) >= SCC_RX_RING) {
			c->rx_lost++;
			continue;
		}
		c->rx_buf[head % SCC_RX_RING] = ch;
		c->rx_flag[head % SCC_RX_RING] = flag;
		head++;
	}
	smp_store_release(&c->rx_head, head);
}

/* the handler, or with the SCC masked: the xmit FIFO to the chip */
static void scc_tx_chars(struct scc_chan *c)
{
	unsigned int before = kfifo_len(&c->port.xmit_fifo), after;
	u8 ch;

	while ((scc_rr(c, 0) & 0x04) && kfifo_get(&c->port.xmit_fifo, &ch)) {
		*c->data = ch;
		scc_nop();
		c->tx_count++;
	}
	after = kfifo_len(&c->port.xmit_fifo);
	if (after != before &&
	    (after == 0 || (after < WAKEUP_CHARS && before >= WAKEUP_CHARS)))
		c->tx_wake = true;
}

static void scc_tx_int(struct scc_chan *c)
{
	if (c->on && c->port.xmit_buf && !kfifo_is_empty(&c->port.xmit_fifo))
		scc_tx_chars(c);
	else
		scc_wr(c, 0, 0x28);		/* reset Tx int pending */
}

/* ints.c's level 6, at IPL 7: true when scc_kick() has work */
static bool scc_fast_irq(void)
{
	struct scc_chan *a = &scc_chans[0];
	int i;
	u8 ip;

	while ((ip = scc_rr(a, 3)) & 0x3f) {	/* RR3 only reads on channel A */
		for (i = 0; i < SCC_NR; i++) {
			struct scc_chan *c = &scc_chans[i];

			if (ip & c->ip_rx)
				scc_rx_chars(c);
			if (ip & c->ip_tx)
				scc_tx_int(c);
			if (ip & c->ip_ext)
				scc_wr(c, 0, 0x10);	/* reset ext/status */
		}
		scc_wr(a, 0, 0x38);		/* reset highest IUS */
	}
	for (i = 0; i < SCC_NR; i++) {
		struct scc_chan *c = &scc_chans[i];

		if (c->tx_wake || c->rx_head - c->rx_tail >= SCC_RX_BATCH)
			return true;
	}
	return false;
}

/* irq context (the tick, or the interrupt at IPL 5): what the handler left */
static void scc_kick(void)
{
	int i;

	for (i = 0; i < SCC_NR; i++) {
		struct scc_chan *c = &scc_chans[i];
		unsigned int head = smp_load_acquire(&c->rx_head);
		unsigned int tail = c->rx_tail;

		if (head != tail && c->on &&
		    (head - tail >= SCC_RX_BATCH || jiffies != c->rx_jiffies)) {
			c->rx_jiffies = jiffies;
			while (tail != head) {
				tty_insert_flip_char(&c->port, c->rx_buf[tail % SCC_RX_RING],
						     c->rx_flag[tail % SCC_RX_RING]);
				tail++;
			}
			smp_store_release(&c->rx_tail, tail);
			tty_flip_buffer_push(&c->port);
		}
		if (READ_ONCE(c->tx_wake)) {
			WRITE_ONCE(c->tx_wake, false);
			tty_port_tty_wakeup(&c->port);
		}
	}
}

static void scc_set_baud(struct scc_chan *c, unsigned int baud)
{
	unsigned int tc = (c->clk + 16 * baud) / (32 * baud) - 2;

	scc_wr(c, 14, 0x00);			/* BRG off */
	scc_wr(c, 12, tc & 0xff);
	scc_wr(c, 13, (tc >> 8) & 0xff);
	scc_wr(c, 14, c->wr14);			/* BRG on */
}

static void scc_dtr_rts(struct tty_port *port, bool active)
{
	struct scc_chan *c = container_of(port, struct scc_chan, port);

	c->wr5 = active ? 0xEA : 0x68;		/* Tx 8 bits and on; DTR, RTS */
	scc_wr(c, 5, c->wr5);
}

static bool scc_carrier_raised(struct tty_port *port)
{
	return true;				/* (DCD isn't watched) */
}

static int scc_activate(struct tty_port *port, struct tty_struct *tty)
{
	struct scc_chan *c = container_of(port, struct scc_chan, port);
	unsigned int baud = tty_get_baud_rate(tty);
	unsigned long *q = lisa_scc_rxq[c - scc_chans];

	if (tty_port_alloc_xmit_buf(port) < 0)
		return -ENOMEM;
	scc_wr(c, 4, 0x44);			/* x16 clock, 1 stop bit, no parity */
	scc_wr(c, 3, 0xC0);			/* Rx 8 bits, off */
	scc_wr(c, 5, 0x68);			/* Tx 8 bits and on */
	scc_wr(c, 10, 0x00);			/* NRZ */
	scc_wr(c, 11, 0x50);			/* Rx and Tx clocks from the BRG */
	scc_set_baud(c, clamp(baud, SCC_BAUD_MIN, (unsigned int)(c->clk / 64)));
	scc_wr(c, 3, 0xC1);			/* Rx on */
	scc_wr(c, 15, 0x00);			/* no status interrupts */
	scc_wr(c, 0, 0x10);
	scc_wr(c, 0, 0x10);
	while (scc_rr(c, 0) & 0x01)		/* stale input */
		(void)*c->data;
	c->rx_tail = c->rx_head;
	c->tx_wake = false;
	c->on = true;
	q[5] = 1;				/* the fast path's on */
	scc_wr(c, 1, 0x12);			/* Rx int on all chars, Tx int */
	if (scc_users++ == 0)
		scc_wr(c, 9, 0x0A);		/* master interrupt enable, no vector */
	return 0;
}

static void scc_shutdown(struct tty_port *port)
{
	struct scc_chan *c = container_of(port, struct scc_chan, port);

	lisa_scc_rxq[c - scc_chans][5] = 0;
	c->on = false;
	scc_wr(c, 1, 0x00);
	if (--scc_users == 0)
		scc_wr(c, 9, 0x00);
	tty_port_free_xmit_buf(port);
}

static const struct tty_port_operations scc_port_ops = {
	.carrier_raised	= scc_carrier_raised,
	.dtr_rts	= scc_dtr_rts,
	.activate	= scc_activate,
	.shutdown	= scc_shutdown,
};

static int scc_open(struct tty_struct *tty, struct file *filp)
{
	return tty_port_open(&scc_chans[tty->index].port, tty, filp);
}

static void scc_close(struct tty_struct *tty, struct file *filp)
{
	tty_port_close(&scc_chans[tty->index].port, tty, filp);
}

static void scc_hangup(struct tty_struct *tty)
{
	tty_port_hangup(&scc_chans[tty->index].port);
}

static void scc_start_tx(struct scc_chan *c)
{
	unsigned short sr = lisa_hard_irq_save();

	if (scc_rr(c, 0) & 0x04)
		scc_tx_chars(c);
	c->tx_wake = false;			/* (we're the writer) */
	lisa_hard_irq_restore(sr);
}

static ssize_t scc_write(struct tty_struct *tty, const u8 *buf, size_t count)
{
	struct scc_chan *c = &scc_chans[tty->index];
	unsigned int n;

	if (!c->port.xmit_buf)
		return 0;
	n = kfifo_in(&c->port.xmit_fifo, buf, count);
	if (!tty->flow.stopped)
		scc_start_tx(c);
	return n;
}

static unsigned int scc_write_room(struct tty_struct *tty)
{
	struct scc_chan *c = &scc_chans[tty->index];

	return c->port.xmit_buf ? kfifo_avail(&c->port.xmit_fifo) : 0;
}

static unsigned int scc_chars_in_buffer(struct tty_struct *tty)
{
	struct scc_chan *c = &scc_chans[tty->index];

	return c->port.xmit_buf ? kfifo_len(&c->port.xmit_fifo) : 0;
}

static void scc_flush_buffer(struct tty_struct *tty)
{
	struct scc_chan *c = &scc_chans[tty->index];
	unsigned short sr = lisa_hard_irq_save();	/* (the handler takes from it) */

	if (c->port.xmit_buf)
		kfifo_reset(&c->port.xmit_fifo);
	lisa_hard_irq_restore(sr);
	tty_wakeup(tty);
}

static void scc_start(struct tty_struct *tty)
{
	scc_start_tx(&scc_chans[tty->index]);
}

static void scc_set_termios(struct tty_struct *tty, const struct ktermios *old)
{
	struct scc_chan *c = &scc_chans[tty->index];
	unsigned int baud = tty_get_baud_rate(tty);

	tty->termios.c_cflag &= ~(CSIZE | CSTOPB | PARENB | CRTSCTS | CMSPAR);
	tty->termios.c_cflag |= CS8;
	baud = clamp(baud ? baud : 9600, SCC_BAUD_MIN, (unsigned int)(c->clk / 64));
	tty_encode_baud_rate(tty, baud, baud);
	if (c->on)
		scc_set_baud(c, baud);
}

/*
 * /proc/tty/driver/lisa-scc: each port's counts, what's waiting to go, and
 * RR0 (the lines the chip sees: CTS, DCD; whether it's sending)
 */
static int scc_proc_show(struct seq_file *m, void *v)
{
	int i;

	for (i = 0; i < SCC_NR; i++) {
		struct scc_chan *c = &scc_chans[i];
		u8 rr0 = scc_rr(c, 0);

		seq_printf(m, "%d: %s tx:%u rx:%u lost:%u waiting:%u rr0:%02x%s%s%s\n", i,
			   c->on ? "open" : "closed", c->tx_count, c->rx_count, c->rx_lost,
			   c->port.xmit_buf ? kfifo_len(&c->port.xmit_fifo) : 0, rr0,
			   rr0 & 0x04 ? " tx-empty" : " tx-busy",
			   rr0 & 0x20 ? " CTS" : "", rr0 & 0x08 ? " DCD" : "");
	}
	return 0;
}

static const struct tty_operations scc_ops = {
	.open		= scc_open,
	.close		= scc_close,
	.hangup		= scc_hangup,
	.write		= scc_write,
	.write_room	= scc_write_room,
	.chars_in_buffer = scc_chars_in_buffer,
	.flush_buffer	= scc_flush_buffer,
	.start		= scc_start,
	.set_termios	= scc_set_termios,
	.proc_show	= scc_proc_show,
};

/*
 * A console on Serial B (console=ttyS1 on the command line: for testing,
 * in MAME with lisa/mame-serial.patch -- the desktop covers the screen's),
 * 9600 8N1, polled; it sets the channel up itself.
 */
static void scc_console_putc(struct scc_chan *c, char ch)
{
	unsigned short sr;

	for (;;) {
		sr = lisa_hard_irq_save();
		if (scc_rr(c, 0) & 0x04)
			break;
		lisa_hard_irq_restore(sr);
	}
	*c->data = ch;
	scc_nop();
	lisa_hard_irq_restore(sr);
}

static void scc_console_write(struct console *co, const char *s, unsigned int n)
{
	struct scc_chan *c = &scc_chans[co->index];

	while (n--) {
		if (*s == '\n')
			scc_console_putc(c, '\r');
		scc_console_putc(c, *s++);
	}
}

static int __init scc_console_setup(struct console *co, char *options)
{
	struct scc_chan *c;

	if (co->index < 0 || co->index >= SCC_NR)
		co->index = 1;
	c = &scc_chans[co->index];
	scc_wr(c, 4, 0x44);
	scc_wr(c, 3, 0xC0);
	scc_wr(c, 10, 0x00);
	scc_wr(c, 11, 0x50);
	scc_set_baud(c, 9600);
	scc_wr(c, 3, 0xC1);
	scc_wr(c, 5, 0xEA);
	return 0;
}

static struct tty_driver *scc_console_device(struct console *co, int *index)
{
	*index = co->index;
	return scc_driver;
}

static struct console scc_console = {
	.name	= "ttyS",
	.write	= scc_console_write,
	.device	= scc_console_device,
	.setup	= scc_console_setup,
	.flags	= CON_PRINTBUFFER,
	.index	= -1,
};

static int __init scc_init(void)
{
	struct tty_driver *d;
	int i, ret;

	d = tty_alloc_driver(SCC_NR, TTY_DRIVER_REAL_RAW);
	if (IS_ERR(d))
		return PTR_ERR(d);
	d->driver_name = "lisa-scc";
	d->name = "ttyS";
	d->major = TTY_MAJOR;
	d->minor_start = 64;
	d->type = TTY_DRIVER_TYPE_SERIAL;
	d->subtype = SERIAL_TYPE_NORMAL;
	d->init_termios = tty_std_termios;
	d->init_termios.c_cflag = B9600 | CS8 | CREAD | HUPCL | CLOCAL;
	d->init_termios.c_ispeed = d->init_termios.c_ospeed = 9600;
	tty_set_operations(d, &scc_ops);

	for (i = 0; i < SCC_NR; i++) {
		struct scc_chan *c = &scc_chans[i];
		unsigned long *q = lisa_scc_rxq[i];

		tty_port_init(&c->port);
		c->port.ops = &scc_port_ops;
		/* (closing waits for what's unsent at most half a second, not
		 * 30: with nothing on the port, or its transmitter stuck, a
		 * program closing it hung there) */
		c->port.closing_wait = HZ / 2;
		tty_port_link_device(&c->port, d, i);
		q[0] = (unsigned long)&c->rx_head;
		q[1] = (unsigned long)&c->rx_tail;
		q[2] = (unsigned long)c->rx_buf;
		q[3] = (unsigned long)c->rx_flag;
		q[4] = (unsigned long)&c->rx_count;
		q[5] = 0;
	}
	ret = tty_register_driver(d);
	if (ret) {
		tty_driver_kref_put(d);
		return ret;
	}
	scc_driver = d;
	lisa_scc_kick = scc_kick;
	lisa_scc_fast_irq = scc_fast_irq;	/* bypasses genirq: ints.c */
	pr_info("ttyS0, ttyS1: the Lisa's Serial A and B (Z8530)\n");
	register_console(&scc_console);		/* (only if console=ttyS asks) */
	return 0;
}
device_initcall(scc_init);
