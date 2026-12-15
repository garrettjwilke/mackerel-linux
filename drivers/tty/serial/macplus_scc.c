// SPDX-License-Identifier: GPL-2.0
/*
 * Serial driver for the Macintosh Plus Z8530 SCC: ttyS0 is the modem port
 * (channel A), ttyS1 the printer port (channel B). (The Lisa's is its own:
 * arch/m68k/68000/lisa/scc.c, without serial_core.)
 *
 * The Plus maps the SCC at separate read (0x9FFFF8) and write (0xBFFFF9)
 * addresses, which is why pmac_zilog cannot drive it. 8N1 only, no hardware
 * flow control; the baud rate comes from termios (300 to 57600).
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/console.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/serial.h>
#include <linux/serial_core.h>
#include <linux/tty.h>
#include <linux/tty_flip.h>
#include <asm/macplus.h>

#define DRV_NAME	"macplus-scc"
#define SCC_NR		2

/*
 * macplus_scc_tc is the time constant that gives 9600 baud (early.c), which
 * pins down the effective BRG clock (MAME's differs from a real Plus).
 * x16 clock mode: baud = clk / (32 * (tc + 2)).
 */
#define SCC_BRG_CLK	(9600UL * 32 * (macplus_scc_tc + 2))
#define SCC_BAUD_MAX	(SCC_BRG_CLK / 64)	/* tc = 0 */
#define SCC_BAUD_MIN	300
#define scc_hard_save		macplus_hard_irq_save
#define scc_hard_restore	macplus_hard_irq_restore

/*
 * A 68000 has about a millisecond per byte at 9600 baud, and the SCC only
 * buffers 3 received bytes, while the scheduler alone keeps interrupts off
 * for several milliseconds at a time. So the interrupt handler works like an
 * FIQ (see macplus_scc_fast_irq in arch/m68k/68000/macplus/ints.c): Linux's
 * local_irq_disable() doesn't mask it, and in return it never calls into the
 * kernel. Received bytes go into a ring, and transmit wakeups set a flag.
 * scc_kick() hands both on from a context where the kernel may be called:
 * the ring to the tty layer once a tick, or when SCC_RX_BATCH bytes are
 * waiting. (It used to arm a timer for that, but on a 68000 softirqs often
 * overrun their 2 ms and go to ksoftirqd, an ordinary thread, which can
 * wait a second behind a busy shell: the Lisa (with this driver, then)
 * lost half of 3000 bytes at 9600. The tty layer's own buffer is big, so its later delays lose
 * nothing.)
 *
 * Everything else that touches the SCC masks it (scc_hard_save) for
 * the few instructions it takes, since the handler can now interrupt code
 * holding the port lock.
 */
#define SCC_RX_RING	512		/* power of 2 */
#define SCC_RX_BATCH	64

struct scc_chan {
	struct uart_port port;
	u8 ctl, data;			/* offsets from SCC_RD_BASE/SCC_WR_BASE */
	u8 ip_rx, ip_tx, ip_ext;	/* this channel's RR3 bits */
	bool running;
	unsigned int rx_head, rx_tail;	/* head: irq handler, tail: scc_kick */
	unsigned long rx_jiffies;	/* the last hand-on */
	u8 rx_buf[SCC_RX_RING];
	u8 rx_flag[SCC_RX_RING];
	struct tasklet_struct tx_tasklet;	/* write wakeups */
	bool tx_wake;				/* set by the handler */
};

static struct scc_chan scc_chans[SCC_NR] = {
	{ .ctl = SCC_A_CTL, .data = SCC_A_DATA,
	  .ip_rx = 0x20, .ip_tx = 0x10, .ip_ext = 0x08 },
	{ .ctl = SCC_B_CTL, .data = SCC_B_DATA,
	  .ip_rx = 0x04, .ip_tx = 0x02, .ip_ext = 0x01 },
};
static unsigned int scc_users;		/* ports open + mouse; MIE is on while > 0 */
bool macplus_scc_mouse_on;		/* DCD (mouse) interrupts on both channels
					 * (and ints.c's fast path for them) */
#define scc_mouse_on macplus_scc_mouse_on

/* WR1: Rx int on all chars and Tx int while the port runs; ext/status (DCD) for the mouse */
static u8 scc_wr1(struct scc_chan *c)
{
	return (c->running ? 0x12 : 0) | (scc_mouse_on ? 0x01 : 0);
}

static inline struct scc_chan *to_chan(struct uart_port *port)
{
	return container_of(port, struct scc_chan, port);
}

static inline void scc_nop(void)
{
	__asm__ __volatile__("nop");
}

/* Register pointer write + access must not be split by the handler. */
static void scc_wr(struct scc_chan *c, u8 reg, u8 val)
{
	unsigned short sr = scc_hard_save();

	if (reg) {
		SCC_WR(c->ctl) = reg;
		scc_nop();
	}
	SCC_WR(c->ctl) = val;
	scc_nop();
	scc_hard_restore(sr);
}

static u8 scc_rr(struct scc_chan *c, u8 reg)
{
	unsigned short sr = scc_hard_save();
	u8 v;

	if (reg) {
		SCC_WR(c->ctl) = reg;
		scc_nop();
	}
	v = SCC_RD(c->ctl);
	scc_nop();
	scc_hard_restore(sr);
	return v;
}

static inline void scc_put(struct scc_chan *c, u8 ch)
{
	SCC_WR(c->data) = ch;
	scc_nop();
}

/* Interrupt handler: move everything the SCC has into the ring. */
static void scc_rx_chars(struct scc_chan *c)
{
	struct uart_port *port = &c->port;
	unsigned int head = c->rx_head;
	bool got = false;

	while (scc_rr(c, 0) & 0x01) {
		u8 err = scc_rr(c, 1);
		u8 ch = SCC_RD(c->data);
		u8 flag = TTY_NORMAL;

		port->icount.rx++;
		if (err & 0x70) {		/* framing, overrun, parity */
			scc_wr(c, 0, 0x30);	/* error reset */
			if (err & 0x40) {
				port->icount.frame++;
				flag = TTY_FRAME;
			} else if (err & 0x20) {
				port->icount.overrun++;
				flag = TTY_OVERRUN;
			}
		}
		if (head - READ_ONCE(c->rx_tail) >= SCC_RX_RING) {
			port->icount.buf_overrun++;
			continue;
		}
		c->rx_buf[head % SCC_RX_RING] = ch;
		c->rx_flag[head % SCC_RX_RING] = flag;
		head++;
		got = true;
	}
	if (got)
		smp_store_release(&c->rx_head, head);
}

/* From scc_kick (irq context): hand the ring's contents to the tty layer. */
static void scc_rx_drain(struct scc_chan *c)
{
	struct uart_port *port = &c->port;
	unsigned int head = smp_load_acquire(&c->rx_head);
	unsigned int tail = c->rx_tail;

	if (!port->state || head == tail)
		return;
	while (tail != head) {
		u8 ch = c->rx_buf[tail % SCC_RX_RING];
		u8 flag = c->rx_flag[tail % SCC_RX_RING];

		tail++;
		if (uart_handle_sysrq_char(port, ch))
			continue;
		tty_insert_flip_char(&port->state->port, ch, flag);
	}
	smp_store_release(&c->rx_tail, tail);
	tty_flip_buffer_push(&port->state->port);
}

/*
 * Like uart_port_tx(), but the write wakeup is deferred. Called by the
 * handler, or with the SCC masked; the two are the xmit FIFO's consumers.
 */
static void scc_tx_chars(struct scc_chan *c)
{
	struct uart_port *port = &c->port;
	struct tty_port *tport = &port->state->port;
	unsigned int before = kfifo_len(&tport->xmit_fifo), after;
	u8 ch;

	while (!uart_tx_stopped(port) && (scc_rr(c, 0) & 0x04)) {
		if (!kfifo_get(&tport->xmit_fifo, &ch))
			break;
		scc_put(c, ch);
		port->icount.tx++;
	}
	/* Wake writers when the buffer drains or drops below the mark. */
	after = kfifo_len(&tport->xmit_fifo);
	if (after != before &&
	    (after == 0 || (after < WAKEUP_CHARS && before >= WAKEUP_CHARS)))
		c->tx_wake = true;
}

static void scc_tx_tasklet(struct tasklet_struct *t)
{
	struct scc_chan *c = from_tasklet(c, t, tx_tasklet);

	/*
	 * What uart_write_wakeup() does, minus the port lock: holding it
	 * (interrupts off) across the wakeup is exactly what we avoid.
	 */
	if (c->port.state)
		tty_port_tty_wakeup(&c->port.state->port);
}

static void scc_tx_int(struct scc_chan *c)
{
	struct uart_port *port = &c->port;

	if (c->running && port->state && !uart_tx_stopped(port) &&
	    !kfifo_is_empty(&port->state->port.xmit_fifo))
		scc_tx_chars(c);
	else
		scc_wr(c, 0, 0x28);		/* reset Tx int pending */
}

/*
 * Mouse movement: DCD changed on channel i. Read the DCD that RR0
 * latched, release the latch, and read DCD as it is now (it may have
 * changed again since); macplus_mouse_step() counts the changes. The
 * release turns the DCD interrupt off around "reset ext/status": harmless
 * on a real SCC (the live read sees any change made meanwhile), and MAME
 * needs it. There a change before the reset leaves the latch set, showing
 * a stale RR0 and never interrupting again.
 */
static void scc_mouse_chan(int i)
{
	struct scc_chan *c = &scc_chans[i];
	u8 latched = scc_rr(c, 0);

	scc_wr(c, 15, 0x00);
	scc_wr(c, 0, 0x10);			/* reset ext/status */
	scc_wr(c, 15, 0x08);			/* DCD interrupt enable */
	macplus_mouse_step(i, latched, scc_rr(c, 0));
}

/*
 * From the mouse's VBL, in case a change slipped past (MAME clears the
 * pending bit on "reset highest IUS" while leaving the latch set).
 */
void macplus_scc_mouse_poll(void)
{
	unsigned short sr = scc_hard_save();
	int i;

	if (scc_mouse_on)
		for (i = 0; i < SCC_NR; i++)
			scc_mouse_chan(i);
	scc_hard_restore(sr);
}

static irqreturn_t scc_interrupt(int irq, void *dev_id)
{
	struct scc_chan *a = &scc_chans[0];
	irqreturn_t ret = IRQ_NONE;
	int i;
	u8 ip;

	while ((ip = scc_rr(a, 3)) & 0x3f) {	/* RR3 only reads on channel A */
		u8 stale = 0;

		/*
		 * A receive bit with no character waiting: stale. On a real SCC
		 * it can't be (it clears as the buffer empties), but Snow's
		 * stays set once a byte has come (only "interrupt on next
		 * character" clears it): looped on, the machine froze at the
		 * first byte received (GitHub issue #10, SLIP in Snow).
		 */
		for (i = 0; i < SCC_NR; i++) {
			struct scc_chan *c = &scc_chans[i];

			if ((ip & c->ip_rx) && !(scc_rr(c, 0) & 0x01))
				stale |= c->ip_rx;
		}
		ip &= ~stale;
		if (!(ip & 0x3f))
			break;
		ret = IRQ_HANDLED;
		for (i = 0; i < SCC_NR; i++) {
			struct scc_chan *c = &scc_chans[i];

			if (!(ip & (c->ip_rx | c->ip_tx | c->ip_ext)))
				continue;
			if (ip & c->ip_rx) {
				if (c->running)
					scc_rx_chars(c);
				else
					while (scc_rr(c, 0) & 0x01)
						(void)SCC_RD(c->data);
			}
			if (ip & c->ip_tx)
				scc_tx_int(c);
			if (ip & c->ip_ext) {
				if (IS_ENABLED(CONFIG_MACPLUS_MOUSE) && scc_mouse_on) {
					scc_mouse_chan(i);
				} else {
					scc_wr(c, 0, 0x10);	/* reset ext/status */
				}
			}
		}
		scc_wr(a, 0, 0x38);		/* reset highest IUS */
	}
	if (ret == IRQ_NONE) {
		/*
		 * RR3 said nothing is pending, yet the SCC is the only source
		 * on this level. Emulators without RR3 (Mini vMac) end up
		 * here: work from RR0 instead, and acknowledge the Tx
		 * interrupt so it doesn't fire forever.
		 */
		ret = IRQ_HANDLED;
		for (i = 0; i < SCC_NR; i++) {
			struct scc_chan *c = &scc_chans[i];

			if (!c->running)
				continue;
			if (scc_rr(c, 0) & 0x01)
				scc_rx_chars(c);
			if (scc_rr(c, 0) & 0x04)
				scc_tx_int(c);
		}
		scc_wr(a, 0, 0x38);
	}
	return ret;
}

/* true: scc_kick() has work (SCC_RX_BATCH bytes waiting, a writer to wake) */
static bool scc_fast_irq(void)
{
	int i;

	scc_interrupt(IRQ_MACPLUS_SCC, NULL);
	for (i = 0; i < SCC_NR; i++) {
		struct scc_chan *c = &scc_chans[i];

		if (c->tx_wake || c->rx_head - c->rx_tail >= SCC_RX_BATCH)
			return true;
	}
	return false;
}

/* Interrupt context: start what the handler couldn't. */
static void scc_kick(void)
{
	int i;

	for (i = 0; i < SCC_NR; i++) {
		struct scc_chan *c = &scc_chans[i];
		unsigned int n = READ_ONCE(c->rx_head) - c->rx_tail;

		if (n && c->running && (n >= SCC_RX_BATCH || jiffies != c->rx_jiffies)) {
			c->rx_jiffies = jiffies;
			scc_rx_drain(c);
		}
		/* (straight away: a tasklet can wait in ksoftirqd too) */
		if (READ_ONCE(c->tx_wake)) {
			WRITE_ONCE(c->tx_wake, false);
			if (c->port.state)
				tty_port_tty_wakeup(&c->port.state->port);
		}
	}
}

static unsigned int scc_tx_empty(struct uart_port *port)
{
	return (scc_rr(to_chan(port), 1) & 0x01) ? TIOCSER_TEMT : 0;
}

static void scc_set_mctrl(struct uart_port *port, unsigned int mctrl) { }

static unsigned int scc_get_mctrl(struct uart_port *port)
{
	return TIOCM_CAR | TIOCM_CTS | TIOCM_DSR;
}

static void scc_stop_tx(struct uart_port *port)
{
	scc_wr(to_chan(port), 0, 0x28);
}

static void scc_start_tx(struct uart_port *port)
{
	struct scc_chan *c = to_chan(port);
	unsigned short sr = scc_hard_save();

	if (scc_rr(c, 0) & 0x04)
		scc_tx_chars(c);
	scc_hard_restore(sr);
	if (c->tx_wake) {
		c->tx_wake = false;
		tasklet_schedule(&c->tx_tasklet);
	}
}

static void scc_stop_rx(struct uart_port *port)
{
	scc_wr(to_chan(port), 1, 0x02);		/* Tx interrupts only */
}

static void scc_set_brg(struct scc_chan *c, unsigned int baud)
{
	unsigned int tc = (SCC_BRG_CLK + 16 * baud) / (32 * baud) - 2;

	scc_wr(c, 14, 0x00);			/* BRG off */
	scc_wr(c, 12, tc & 0xff);
	scc_wr(c, 13, (tc >> 8) & 0xff);
	scc_wr(c, 14, 0x01);			/* BRG on, clocked from RTxC */
}

/* Channel A is set up at boot for the early console; B is set up here. */
static void scc_chan_init(struct scc_chan *c)
{
	scc_wr(c, 4, 0x44);			/* x16 clock, 1 stop bit, no parity */
	scc_wr(c, 3, 0xC0);			/* Rx 8 bits, disabled */
	scc_wr(c, 5, 0xE2);			/* DTR, Tx 8 bits, RTS, Tx disabled */
	scc_wr(c, 10, 0x00);			/* NRZ */
	scc_wr(c, 11, 0x50);			/* Rx and Tx clock from the BRG */
	scc_set_brg(c, 9600);
	scc_wr(c, 3, 0xC1);			/* Rx enable */
	scc_wr(c, 5, 0xEA);			/* Tx enable */
	scc_wr(c, 15, scc_mouse_on ? 0x08 : 0x00);	/* DCD: the mouse */
	scc_wr(c, 0, 0x10);
	scc_wr(c, 0, 0x10);
}

/*
 * The mouse (arch/m68k/68000/macplus/mouse.c): X1 and Y1 are the DCD
 * inputs of channels A and B. Each change interrupts; the handler passes
 * both channels' RR0 to macplus_mouse_step(). Turning it on also says
 * where DCD is now.
 */
void macplus_scc_mouse(bool on, bool *dcd_a, bool *dcd_b)
{
	unsigned short sr = scc_hard_save();
	int i;

	if (on == scc_mouse_on)
		goto out;
	scc_mouse_on = on;
	for (i = 0; i < SCC_NR; i++) {
		struct scc_chan *c = &scc_chans[i];

		scc_wr(c, 15, on ? 0x08 : 0x00);	/* DCD interrupt enable */
		scc_wr(c, 0, 0x10);			/* reset ext/status, twice */
		scc_wr(c, 0, 0x10);
		scc_wr(c, 1, scc_wr1(c));
	}
	if (on) {
		*dcd_a = scc_rr(&scc_chans[0], 0) & 0x08;
		*dcd_b = scc_rr(&scc_chans[1], 0) & 0x08;
	}
	if (on ? scc_users++ == 0 : --scc_users == 0)
		scc_wr(&scc_chans[0], 9, on ? 0x0A : 0x00);	/* MIE */
out:
	scc_hard_restore(sr);
}

static int scc_startup(struct uart_port *port)
{
	struct scc_chan *c = to_chan(port);
	unsigned long flags;

	uart_port_lock_irqsave(port, &flags);
	if (c->ctl != SCC_A_CTL)
		scc_chan_init(c);
	while (scc_rr(c, 0) & 0x01)		/* drop stale input */
		(void)SCC_RD(c->data);
	c->rx_tail = c->rx_head;
	c->running = true;
	scc_wr(c, 1, scc_wr1(c));
	if (scc_users++ == 0)
		scc_wr(c, 9, 0x0A);		/* master interrupt enable, no vector */
	uart_port_unlock_irqrestore(port, flags);
	return 0;
}

static void scc_shutdown(struct uart_port *port)
{
	struct scc_chan *c = to_chan(port);
	unsigned long flags;

	uart_port_lock_irqsave(port, &flags);
	c->running = false;
	scc_wr(c, 1, scc_wr1(c));
	if (--scc_users == 0)
		scc_wr(c, 9, 0x00);
	uart_port_unlock_irqrestore(port, flags);
	tasklet_kill(&c->tx_tasklet);
}

static void scc_set_termios(struct uart_port *port, struct ktermios *termios,
			    const struct ktermios *old)
{
	struct scc_chan *c = to_chan(port);
	unsigned long flags;
	unsigned int baud;

	termios->c_cflag &= ~(CSIZE | CSTOPB | PARENB | CRTSCTS);
	termios->c_cflag |= CS8;
	baud = uart_get_baud_rate(port, termios, old, SCC_BAUD_MIN, SCC_BAUD_MAX);

	uart_port_lock_irqsave(port, &flags);
	scc_set_brg(c, baud);
	uart_update_timeout(port, termios->c_cflag, baud);
	uart_port_unlock_irqrestore(port, flags);
}

static const char *scc_type(struct uart_port *port)
{
	return "Z8530";
}

static void scc_release_port(struct uart_port *port) { }
static int scc_request_port(struct uart_port *port) { return 0; }

static void scc_config_port(struct uart_port *port, int flags)
{
	port->type = PORT_ZS;
}

static int scc_verify_port(struct uart_port *port, struct serial_struct *ser)
{
	return -EINVAL;
}

static const struct uart_ops scc_ops = {
	.tx_empty	= scc_tx_empty,
	.set_mctrl	= scc_set_mctrl,
	.get_mctrl	= scc_get_mctrl,
	.stop_tx	= scc_stop_tx,
	.start_tx	= scc_start_tx,
	.stop_rx	= scc_stop_rx,
	.startup	= scc_startup,
	.shutdown	= scc_shutdown,
	.set_termios	= scc_set_termios,
	.type		= scc_type,
	.release_port	= scc_release_port,
	.request_port	= scc_request_port,
	.config_port	= scc_config_port,
	.verify_port	= scc_verify_port,
};

#ifdef CONFIG_SERIAL_MACPLUS_SCC_CONSOLE
/* Console on the modem port only. */
static void scc_console_putchar(struct uart_port *port, unsigned char ch)
{
	struct scc_chan *c = to_chan(port);
	unsigned short sr;

	for (;;) {
		sr = scc_hard_save();	/* the handler may send too */
		if (scc_rr(c, 0) & 0x04)
			break;
		scc_hard_restore(sr);
	}
	scc_put(c, ch);
	scc_hard_restore(sr);
}

static void scc_console_write(struct console *co, const char *s,
			      unsigned int count)
{
	struct uart_port *port = &scc_chans[0].port;
	unsigned long flags;
	int locked = 1;

	if (oops_in_progress)
		locked = uart_port_trylock_irqsave(port, &flags);
	else
		uart_port_lock_irqsave(port, &flags);

	uart_console_write(port, s, count, scc_console_putchar);

	if (locked)
		uart_port_unlock_irqrestore(port, flags);
}

static int __init scc_console_setup(struct console *co, char *options)
{
	return co->index == 0 ? 0 : -ENODEV;
}

static struct uart_driver scc_uart_driver;

static struct console scc_console = {
	.name	= "ttyS",
	.write	= scc_console_write,
	.device	= uart_console_device,
	.setup	= scc_console_setup,
	.flags	= CON_PRINTBUFFER,
	.index	= -1,
	.data	= &scc_uart_driver,
};
#define SCC_CONSOLE	(&scc_console)
#else
#define SCC_CONSOLE	NULL
#endif

static struct uart_driver scc_uart_driver = {
	.owner		= THIS_MODULE,
	.driver_name	= DRV_NAME,
	.dev_name	= "ttyS",
	.major		= TTY_MAJOR,
	.minor		= 64,
	.nr		= SCC_NR,
	.cons		= SCC_CONSOLE,
};

static int scc_probe(struct platform_device *pdev)
{
	struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	int irq = platform_get_irq(pdev, 0);
	int i, ret;

	if (!res || irq < 0)
		return -ENODEV;

	macplus_scc_kick = scc_kick;
	macplus_scc_fast_irq = scc_fast_irq;	/* bypasses genirq, see ints.c */

	for (i = 0; i < SCC_NR; i++) {
		struct uart_port *port = &scc_chans[i].port;

		port->dev	= &pdev->dev;
		port->mapbase	= res->start + scc_chans[i].ctl;
		port->membase	= (void __iomem *)port->mapbase;
		port->irq	= irq;
		port->iotype	= UPIO_MEM;
		port->uartclk	= SCC_BRG_CLK * 2;
		port->fifosize	= 1;
		port->ops	= &scc_ops;
		port->flags	= UPF_BOOT_AUTOCONF;
		port->type	= PORT_ZS;
		port->line	= i;
		port->has_sysrq	= i == 0 && IS_ENABLED(CONFIG_SERIAL_MACPLUS_SCC_CONSOLE);
		tasklet_setup(&scc_chans[i].tx_tasklet, scc_tx_tasklet);
		ret = uart_add_one_port(&scc_uart_driver, port);
		if (ret)
			return ret;
	}
	return 0;
}

static struct platform_driver scc_platform_driver = {
	.probe	= scc_probe,
	.driver	= {
		.name = DRV_NAME,
	},
};

static int __init scc_init(void)
{
	int ret = uart_register_driver(&scc_uart_driver);

	if (ret)
		return ret;
	ret = platform_driver_register(&scc_platform_driver);
	if (ret)
		uart_unregister_driver(&scc_uart_driver);
	return ret;
}
module_init(scc_init);

MODULE_DESCRIPTION("Macintosh Plus SCC serial driver");
MODULE_LICENSE("GPL");
