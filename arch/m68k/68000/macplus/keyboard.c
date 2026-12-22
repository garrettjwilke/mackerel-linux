// SPDX-License-Identifier: GPL-2.0
/*
 * Apple Macintosh Plus keyboard (M0110 / M0110A), on the VIA shift register.
 *
 * Protocol (Inside Macintosh III, Guide to the Macintosh Family Hardware):
 * the host shifts a command byte out under the keyboard's clock (VIA ACR
 * shift mode 111), then shifts the reply in (mode 011). Inquiry (0x10)
 * returns the next key transition, or 0x7B after 1/4 s with nothing to
 * report. A transition is (Mac keycode << 1) | 1, bit 7 set on key up.
 * Keypad keys (and the M0110A arrows) arrive as 0x79, then (after an
 * Instant command) the keypad byte, whose keycode is offset by 0x40.
 *
 * The Plus keyboard has no Control or Escape: Command acts as Ctrl and
 * Option as Alt, so Command-C is ^C. Escape is Command-` (or Command-[).
 */
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/timer.h>
#include <linux/jiffies.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/delay.h>
#include <asm/macplus.h>

#define KBD_INQUIRY	0x10
#define KBD_INSTANT	0x14
#define KBD_MODEL	0x16
#define KBD_NULL	0x7B
#define KBD_KEYPAD	0x79

#define ACR_SR_MASK	0x1C
#define ACR_SR_OUT_EXT	0x1C	/* shift out under external clock (CB1) */
#define ACR_SR_IN_EXT	0x0C	/* shift in under external clock */
#define ACR_SR_OUT_PHI2	0x18	/* shift out under the system clock */

/* Mac keycodes, shared with ADB: from drivers/macintosh/adbhid.c */
static const u16 mac_to_linux_keycodes[128] = {
	/* 0x00 */ KEY_A, 		/*  30 */
	/* 0x01 */ KEY_S, 		/*  31 */
	/* 0x02 */ KEY_D,		/*  32 */
	/* 0x03 */ KEY_F,		/*  33 */
	/* 0x04 */ KEY_H,		/*  35 */
	/* 0x05 */ KEY_G,		/*  34 */
	/* 0x06 */ KEY_Z,		/*  44 */
	/* 0x07 */ KEY_X,		/*  45 */
	/* 0x08 */ KEY_C,		/*  46 */
	/* 0x09 */ KEY_V,		/*  47 */
	/* 0x0a */ KEY_102ND,		/*  86 */
	/* 0x0b */ KEY_B,		/*  48 */
	/* 0x0c */ KEY_Q,		/*  16 */
	/* 0x0d */ KEY_W,		/*  17 */
	/* 0x0e */ KEY_E,		/*  18 */
	/* 0x0f */ KEY_R,		/*  19 */
	/* 0x10 */ KEY_Y,		/*  21 */
	/* 0x11 */ KEY_T,		/*  20 */
	/* 0x12 */ KEY_1,		/*   2 */
	/* 0x13 */ KEY_2,		/*   3 */
	/* 0x14 */ KEY_3,		/*   4 */
	/* 0x15 */ KEY_4,		/*   5 */
	/* 0x16 */ KEY_6,		/*   7 */
	/* 0x17 */ KEY_5,		/*   6 */
	/* 0x18 */ KEY_EQUAL,		/*  13 */
	/* 0x19 */ KEY_9,		/*  10 */
	/* 0x1a */ KEY_7,		/*   8 */
	/* 0x1b */ KEY_MINUS,		/*  12 */
	/* 0x1c */ KEY_8,		/*   9 */
	/* 0x1d */ KEY_0,		/*  11 */
	/* 0x1e */ KEY_RIGHTBRACE,	/*  27 */
	/* 0x1f */ KEY_O,		/*  24 */
	/* 0x20 */ KEY_U,		/*  22 */
	/* 0x21 */ KEY_LEFTBRACE,	/*  26 */
	/* 0x22 */ KEY_I,		/*  23 */
	/* 0x23 */ KEY_P,		/*  25 */
	/* 0x24 */ KEY_ENTER,		/*  28 */
	/* 0x25 */ KEY_L,		/*  38 */
	/* 0x26 */ KEY_J,		/*  36 */
	/* 0x27 */ KEY_APOSTROPHE,	/*  40 */
	/* 0x28 */ KEY_K,		/*  37 */
	/* 0x29 */ KEY_SEMICOLON,	/*  39 */
	/* 0x2a */ KEY_BACKSLASH,	/*  43 */
	/* 0x2b */ KEY_COMMA,		/*  51 */
	/* 0x2c */ KEY_SLASH,		/*  53 */
	/* 0x2d */ KEY_N,		/*  49 */
	/* 0x2e */ KEY_M,		/*  50 */
	/* 0x2f */ KEY_DOT,		/*  52 */
	/* 0x30 */ KEY_TAB,		/*  15 */
	/* 0x31 */ KEY_SPACE,		/*  57 */
	/* 0x32 */ KEY_GRAVE,		/*  41 */
	/* 0x33 */ KEY_BACKSPACE,	/*  14 */
	/* 0x34 */ KEY_KPENTER,		/*  96 */
	/* 0x35 */ KEY_ESC,		/*   1 */
	/* 0x36 */ KEY_LEFTCTRL,	/*  29 */
	/* 0x37 */ KEY_LEFTMETA,	/* 125 */
	/* 0x38 */ KEY_LEFTSHIFT,	/*  42 */
	/* 0x39 */ KEY_CAPSLOCK,	/*  58 */
	/* 0x3a */ KEY_LEFTALT,		/*  56 */
	/* 0x3b */ KEY_LEFT,		/* 105 */
	/* 0x3c */ KEY_RIGHT,		/* 106 */
	/* 0x3d */ KEY_DOWN,		/* 108 */
	/* 0x3e */ KEY_UP,		/* 103 */
	/* 0x3f */ KEY_FN,		/* 0x1d0 */
	/* 0x40 */ 0,
	/* 0x41 */ KEY_KPDOT,		/*  83 */
	/* 0x42 */ 0,
	/* 0x43 */ KEY_KPASTERISK,	/*  55 */
	/* 0x44 */ 0,
	/* 0x45 */ KEY_KPPLUS,		/*  78 */
	/* 0x46 */ 0,
	/* 0x47 */ KEY_NUMLOCK,		/*  69 */
	/* 0x48 */ 0,
	/* 0x49 */ 0,
	/* 0x4a */ 0,
	/* 0x4b */ KEY_KPSLASH,		/*  98 */
	/* 0x4c */ KEY_KPENTER,		/*  96 */
	/* 0x4d */ 0,
	/* 0x4e */ KEY_KPMINUS,		/*  74 */
	/* 0x4f */ 0,
	/* 0x50 */ 0,
	/* 0x51 */ KEY_KPEQUAL,		/* 117 */
	/* 0x52 */ KEY_KP0,		/*  82 */
	/* 0x53 */ KEY_KP1,		/*  79 */
	/* 0x54 */ KEY_KP2,		/*  80 */
	/* 0x55 */ KEY_KP3,		/*  81 */
	/* 0x56 */ KEY_KP4,		/*  75 */
	/* 0x57 */ KEY_KP5,		/*  76 */
	/* 0x58 */ KEY_KP6,		/*  77 */
	/* 0x59 */ KEY_KP7,		/*  71 */
	/* 0x5a */ 0,
	/* 0x5b */ KEY_KP8,		/*  72 */
	/* 0x5c */ KEY_KP9,		/*  73 */
	/* 0x5d */ KEY_YEN,		/* 124 */
	/* 0x5e */ KEY_RO,		/*  89 */
	/* 0x5f */ KEY_KPCOMMA,		/* 121 */
	/* 0x60 */ KEY_F5,		/*  63 */
	/* 0x61 */ KEY_F6,		/*  64 */
	/* 0x62 */ KEY_F7,		/*  65 */
	/* 0x63 */ KEY_F3,		/*  61 */
	/* 0x64 */ KEY_F8,		/*  66 */
	/* 0x65 */ KEY_F9,		/*  67 */
	/* 0x66 */ KEY_HANJA,		/* 123 */
	/* 0x67 */ KEY_F11,		/*  87 */
	/* 0x68 */ KEY_HANGEUL,		/* 122 */
	/* 0x69 */ KEY_SYSRQ,		/*  99 */
	/* 0x6a */ 0,
	/* 0x6b */ KEY_SCROLLLOCK,	/*  70 */
	/* 0x6c */ 0,
	/* 0x6d */ KEY_F10,		/*  68 */
	/* 0x6e */ KEY_COMPOSE,		/* 127 */
	/* 0x6f */ KEY_F12,		/*  88 */
	/* 0x70 */ 0,
	/* 0x71 */ KEY_PAUSE,		/* 119 */
	/* 0x72 */ KEY_INSERT,		/* 110 */
	/* 0x73 */ KEY_HOME,		/* 102 */
	/* 0x74 */ KEY_PAGEUP,		/* 104 */
	/* 0x75 */ KEY_DELETE,		/* 111 */
	/* 0x76 */ KEY_F4,		/*  62 */
	/* 0x77 */ KEY_END,		/* 107 */
	/* 0x78 */ KEY_F2,		/*  60 */
	/* 0x79 */ KEY_PAGEDOWN,	/* 109 */
	/* 0x7a */ KEY_F1,		/*  59 */
	/* 0x7b */ KEY_RIGHTSHIFT,	/*  54 */
	/* 0x7c */ KEY_RIGHTALT,	/* 100 */
	/* 0x7d */ KEY_RIGHTCTRL,	/*  97 */
	/* 0x7e */ KEY_RIGHTMETA,	/* 126 */
	/* 0x7f */ KEY_POWER,		/* 116 */
};

enum kbd_state { KBD_IDLE, KBD_SENDING, KBD_TURNAROUND, KBD_RECEIVING, KBD_PAUSE };

/* the ROM's ~250 us between a command and its reply, in VIA ticks */
#define KBD_TURN_TICKS	196
/*
 * After "nothing" (0x7B), a pause before the next Inquiry: the keyboard
 * holds that answer 1/4 s, but an emulator's (Snow's) gives it at once,
 * and asked again at once it was hundreds of interrupts a second, a third
 * of the machine -- a game drew a few frames a second. 40 ms, timer 2 (a
 * key pressed meanwhile is answered at the next Inquiry, as it would be).
 */
#define KBD_PAUSE_TICKS	31250

static struct input_dev *kbd_dev;
static enum kbd_state state = KBD_IDLE;
static bool keypad_next;
static bool cmd_down, esc_from_grave;	/* for Command-` = Escape */
static u8 last_cmd;
static unsigned long last_activity;
static struct timer_list kbd_watchdog;

static unsigned int mac_to_linux(unsigned int mac)
{
	switch (mac) {
	case 0x37: return KEY_LEFTCTRL;	/* Command */
	case 0x3A: return KEY_LEFTALT;	/* Option */
	}
	if (!macplus_adb)
		switch (mac) {	/* M0110A arrow keys report keypad codes */
		case 0x4D: return KEY_UP;
		case 0x48: return KEY_DOWN;
		case 0x46: return KEY_LEFT;
		case 0x42: return KEY_RIGHT;
		}
	return mac < 128 ? mac_to_linux_keycodes[mac] : 0;
}

/*
 * Same sequence as the Plus ROM: a moment of shift-out under the system
 * clock with SR = 0 pulls the data line low (request to send), then the
 * command goes out under the keyboard's clock.
 */
static void kbd_send(u8 cmd)
{
	u8 acr = VIA_ACR & ~ACR_SR_MASK;

	VIA_ACR = acr;
	VIA_SR = 0;
	VIA_ACR = acr | ACR_SR_OUT_PHI2;
	VIA_SR = 0;
	__asm__ __volatile__("nop");
	VIA_ACR = acr;
	VIA_ACR = acr | ACR_SR_OUT_EXT;
	VIA_SR = cmd;
	last_cmd = cmd;
	state = KBD_SENDING;
	last_activity = jiffies;
}

static void report_mac(unsigned int mac, bool up);

static void kbd_report(u8 b)
{
	unsigned int mac = (b >> 1) & 0x3F;

	if (keypad_next) {
		keypad_next = false;
		mac |= 0x40;
	}
	report_mac(mac, b & 0x80);
}

/* a key (its Mac keycode) down or up, to the input layer */
static void report_mac(unsigned int mac, bool up)
{
	unsigned int key;

	key = mac_to_linux(mac);
	if (!key || !kbd_dev)
		return;

	if (mac == 0x37)
		cmd_down = !up;
	/*
	 * Command-` is Escape. Command is Ctrl, so let Ctrl go while the
	 * Escape is down and take it back afterwards if Command is still held.
	 */
	if (key == KEY_GRAVE && (cmd_down || esc_from_grave)) {
		if (!up && !esc_from_grave) {
			esc_from_grave = true;
			input_report_key(kbd_dev, KEY_LEFTCTRL, 0);
			input_report_key(kbd_dev, KEY_ESC, 1);
		} else if (up && esc_from_grave) {
			esc_from_grave = false;
			input_report_key(kbd_dev, KEY_ESC, 0);
			if (cmd_down)
				input_report_key(kbd_dev, KEY_LEFTCTRL, 1);
		}
		input_sync(kbd_dev);
		return;
	}

	if (key == KEY_CAPSLOCK) {
		/* A locking key: each change of position toggles Caps Lock. */
		input_report_key(kbd_dev, key, 1);
		input_sync(kbd_dev);
		input_report_key(kbd_dev, key, 0);
	} else {
		input_report_key(kbd_dev, key, !up);
	}
	input_sync(kbd_dev);
}

/* Called from the VIA interrupt handler when the shift register flag is set. */
void macplus_kbd_interrupt(void)
{
	u8 b;

	switch (state) {
	case KBD_SENDING:
		/*
		 * Command is out; give the keyboard a moment (the ROM waits
		 * ~250 us), then switch to input (macplus_kbd_t2). Timed by VIA
		 * timer 2, not waited for here: an emulator's keyboard answers
		 * "nothing" at once, not after 1/4 s, and the busy wait, with
		 * everything else held off, was then several % of the machine.
		 */
		VIA_IFR = VIA_INT_SR;
		/*
		 * (T2 one-shot already: early.c's, never changed. No ACR
		 * write here: with the shift register still in shift-out, an
		 * emulator's (Snow's) takes any ACR write as the start of
		 * another shift-out, and late to the turnaround, the command
		 * ran twice -- a key transition taken, never seen: a key
		 * stuck down)
		 */
		VIA_T2CL = KBD_TURN_TICKS & 0xff;
		VIA_T2CH = KBD_TURN_TICKS >> 8;	/* starts it, its flag cleared */
		VIA_IER = VIA_IER_SET | VIA_INT_T2;
		state = KBD_TURNAROUND;
		last_activity = jiffies;
		break;
	case KBD_RECEIVING:
		b = VIA_SR;
		/* (the shift register off: read in its shift-in mode, it starts
		 * another, and an emulator's keyboard (Snow's) fills it at once --
		 * an interrupt, read, another: hundreds a second) */
		VIA_ACR &= ~ACR_SR_MASK;
		state = KBD_IDLE;
		if (last_cmd == KBD_MODEL) {
			pr_info("Mac Plus keyboard: model byte 0x%02x\n", b);
			kbd_send(KBD_INQUIRY);
			break;
		}
		if (b == KBD_KEYPAD) {
			keypad_next = true;
			kbd_send(KBD_INSTANT);
			break;
		}
		/* Bit 0 is 1 from a real keyboard, but the ROM ignores it. */
		if (b == KBD_NULL) {
			VIA_T2CL = KBD_PAUSE_TICKS & 0xff;
			VIA_T2CH = KBD_PAUSE_TICKS >> 8;
			VIA_IER = VIA_IER_SET | VIA_INT_T2;
			state = KBD_PAUSE;
			last_activity = jiffies;
			break;
		}
		kbd_report(b);
		kbd_send(KBD_INQUIRY);
		break;
	default:
		(void)VIA_SR;
		VIA_ACR &= ~ACR_SR_MASK;	/* (as above: not another) */
		break;
	}
}

/* Called from the VIA interrupt handler: timer 2, the turnaround's done */
void macplus_kbd_t2(void)
{
	VIA_IER = VIA_INT_T2;		/* (off till the next command) */
	(void)VIA_T2CL;			/* clears its flag */
	if (state == KBD_PAUSE) {	/* (after "nothing": ask again) */
		state = KBD_IDLE;
		kbd_send(KBD_INQUIRY);
		return;
	}
	if (state != KBD_TURNAROUND)
		return;
	VIA_ACR = (VIA_ACR & ~ACR_SR_MASK) | ACR_SR_IN_EXT;
	(void)VIA_SR;			/* reading starts the shift-in */
	state = KBD_RECEIVING;
	last_activity = jiffies;
}

/* If the keyboard stops answering (unplugged, lost a byte), start over. */
static void kbd_watchdog_fn(struct timer_list *t)
{
	unsigned long flags;

	local_irq_save(flags);
	if (time_after(jiffies, last_activity + HZ)) {
		keypad_next = false;
		kbd_send(state == KBD_IDLE ? KBD_MODEL : KBD_INQUIRY);
	}
	local_irq_restore(flags);
	mod_timer(&kbd_watchdog, jiffies + HZ / 2);
}

/*
 * ---- The Apple Desktop Bus: the SE's and the Classic's keyboard and mouse ----
 *
 * The same VIA, another protocol: an ADB transceiver behind its shift
 * register, driven by port B's state lines ST0/ST1 (bits 4 and 5: command,
 * even byte, odd byte, idle), its /INT on bit 3 (as drivers/macintosh/
 * via-macii.c, whose state machine this is, cut down: no request queue,
 * only Talk Register 0 to the keyboard (address 2) and the mouse (3) --
 * where the ROM leaves them). Left idle after a Talk, the transceiver
 * repeats it on its own and interrupts with the reply when there's one;
 * a device with something to say asserts a service request (SRQ), and the
 * other one's then asked.
 */
int macplus_adb;			/* (config.c: an ADB machine -- not the Plus) */

#define ADB_CTLR_IRQ	0x08		/* port B: the transceiver's /INT (input) */
#define ADB_ST_MASK	0x30		/* port B: ST0, ST1 (outputs) */
#define ADB_ST_CMD	0x00
#define ADB_ST_EVEN	0x10
#define ADB_ST_ODD	0x20
#define ADB_ST_IDLE	0x30
#define ACR_SR_OUT	0x10		/* (with ACR_SR_IN_EXT: shift out, external clock) */
#define ADB_BUSRESET	0x00
#define ADB_TALK0(a)	(((a) << 4) | 0x0C)
#define ADB_DEVS	((1 << 2) | (1 << 3))	/* the keyboard, the mouse */

static enum { ADB_IDLE, ADB_SENDING, ADB_READING } adb_state;
static u8 adb_reply[8];			/* (the command byte, then the data) */
static int adb_len;
static bool adb_timeout, adb_srq;
static u8 adb_sent;			/* the command being sent */
static u8 adb_last_cmd;			/* the last one the transceiver took */
static u8 adb_last_talk;		/* ... of them, the last Talk */
static u8 adb_poll_cmd = ADB_TALK0(2);	/* ... and Talk Register 0 */
static unsigned long adb_last_irq_jiffies;
static unsigned long adb_stat_irqs, adb_stat_mouse, adb_stat_kbd;
static unsigned long adb_stat_coll, adb_stat_tmo, adb_stat_srq;
static unsigned long adb_stat_polls, adb_stat_stucks, adb_stat_resets;
static int adb_stat_max_d;

static void adb_start(u8 cmd)
{
	VIA_ACR |= ACR_SR_OUT;
	VIA_SR = cmd;
	VIA_ORB = (VIA_ORB & ~ADB_ST_MASK) | ADB_ST_CMD;
	adb_sent = cmd;
	adb_state = ADB_SENDING;
	adb_timeout = adb_srq = false;
}

/* (the device to ask next: the same, unless another wants asking) */
static u8 adb_next_poll(void)
{
	unsigned int a = adb_poll_cmd >> 4;

	if ((adb_srq && adb_last_cmd == adb_poll_cmd) || !(ADB_DEVS & (1 << a))) {
		unsigned int higher = ADB_DEVS & -(1 << (a + 1));

		a = ffs(higher ? higher : ADB_DEVS) - 1;
	}
	return ADB_TALK0(a);
}

/* a device's Register 0: the keyboard's two keys, the mouse's move */
static void adb_deliver(void)
{
	unsigned int a = adb_reply[0] >> 4;
	int i;

	if (a == 2 && kbd_dev) {
		adb_stat_kbd++;
		for (i = 1; i < adb_len && i < 3; i++) {
			u8 b = adb_reply[i];

			if (b == 0xFF || (b & 0x7F) == 0x7F)
				continue;	/* (none; the power key) */
			report_mac(b & 0x7F, b & 0x80);
		}
	} else if (a == 3 && adb_len >= 3) {
		int dy = (s8)(adb_reply[1] << 1) >> 1, dx = (s8)(adb_reply[2] << 1) >> 1;
		int adx = dx < 0 ? -dx : dx, ady = dy < 0 ? -dy : dy;

		adb_stat_mouse++;
		if (adx > adb_stat_max_d) adb_stat_max_d = adx;
		if (ady > adb_stat_max_d) adb_stat_max_d = ady;
		macplus_mouse_adb(dx, dy, !(adb_reply[1] & 0x80));
	}
}

/* Called from the VIA interrupt handler when the shift register flag is set. */
void macplus_adb_interrupt(void)
{
	u8 status = VIA_ORB & (ADB_ST_MASK | ADB_CTLR_IRQ), x;

	adb_stat_irqs++;
	adb_last_irq_jiffies = jiffies;

	switch (adb_state) {
	case ADB_IDLE:
		x = VIA_SR;
		adb_timeout = adb_srq = false;
		if (status & ADB_CTLR_IRQ) {	/* (nothing: a timeout) */
			adb_len = 0;
			break;
		}
		/* (/INT asserted while idle: an autopoll reply, buffered) */
		adb_state = ADB_READING;
		adb_reply[0] = x;
		adb_len = 1;
		VIA_ORB = (VIA_ORB & ~ADB_ST_MASK) | ADB_ST_EVEN;
		break;
	case ADB_SENDING:
		if (status == (ADB_ST_CMD | ADB_CTLR_IRQ)) {	/* (taken) */
			adb_last_cmd = adb_sent;
			if (adb_sent != ADB_BUSRESET) {
				adb_last_talk = adb_sent;
				adb_poll_cmd = adb_sent;
			}
			adb_reply[0] = adb_sent;
		} else {	/* (/INT asserted: autopoll collision -- discard mouse only; never drop keys) */
			adb_stat_coll++;
			adb_reply[0] = adb_last_talk;
			if ((adb_last_talk >> 4) != 2)
				adb_timeout = true;
		}
		adb_state = ADB_READING;
		adb_len = 1;
		VIA_ACR &= ~ACR_SR_OUT;
		(void)VIA_SR;
		if ((VIA_ORB & ADB_ST_MASK) == ADB_ST_CMD)
			VIA_ORB = (VIA_ORB & ~ADB_ST_MASK) | ADB_ST_EVEN;
		else
			VIA_ORB ^= ADB_ST_MASK;
		break;
	case ADB_READING:
		x = VIA_SR;
		if (!(status & ADB_CTLR_IRQ)) {
			if (status == ADB_ST_EVEN && adb_len == 1) {
				adb_stat_tmo++;
				adb_timeout = true;
			} else if (status == ADB_ST_ODD && adb_len == 2) {
				adb_stat_srq++;
				adb_srq = true;
			} else {		/* (the end of the reply) */
				adb_state = ADB_IDLE;
				if (adb_timeout)
					adb_len = 0;
				if (adb_len > 1)
					adb_deliver();
				break;
			}
		}
		if (adb_len < (int)sizeof(adb_reply))
			adb_reply[adb_len++] = x;
		VIA_ORB ^= ADB_ST_MASK;
		break;
	}
	if (adb_state == ADB_IDLE) {
		u8 cmd = adb_next_poll();

		if (cmd != adb_last_cmd) {
			adb_start(cmd);
		} else {	/* (the transceiver goes on asking it) */
			VIA_ACR &= ~ACR_SR_OUT;
			(void)VIA_SR;
			VIA_ORB = (VIA_ORB & ~ADB_ST_MASK) | ADB_ST_IDLE;
		}
	}
}

/*
 * Asked by us, too: the transceiver's own polling (idle after a Talk)
 * stopped after a few dozen turns (MAME's, the real chip's program), so
 * from the VIA interrupt -- the timer's tick, and each blank while the
 * mouse is open -- the keyboard and the mouse in turn, if the bus is free.
 * (They keep their keys and moves till asked: nothing's lost between.)
 */
/*
 * Recover from a wedged ADB transceiver or hot-replugged device (e.g. Wombat
 * ADB-to-USB adapter): clear VIA shift register / state lines, and issue an
 * ADB Bus Reset (0x00) so both transceiver MCU and devices resync cleanly.
 */
static void adb_recover(bool send_reset)
{
	adb_stat_stucks++;
	adb_state = ADB_IDLE;
	adb_len = 0;
	adb_timeout = adb_srq = false;
	VIA_ACR = (VIA_ACR & ~ACR_SR_MASK) | ACR_SR_IN_EXT;
	(void)VIA_SR;
	VIA_ORB = (VIA_ORB & ~ADB_ST_MASK) | ADB_ST_IDLE;
	VIA_IFR = VIA_INT_SR;
	VIA_IER = VIA_IER_SET | VIA_INT_SR;
	adb_last_irq_jiffies = jiffies;
	if (send_reset) {
		adb_stat_resets++;
		adb_last_cmd = 0;
		adb_poll_cmd = ADB_TALK0(2);
		adb_start(ADB_BUSRESET);
	}
}

void macplus_adb_poll(void)
{
	static u8 turn;
	unsigned long idle_ticks = jiffies - adb_last_irq_jiffies;

	if (!macplus_adb)
		return;
	/* Watchdog: recover if an ADB transfer ever stalls for >500ms */
	if (adb_state != ADB_IDLE) {
		if (idle_ticks >= HZ / 2)
			adb_recover(true);
		return;
	}
	/*
	 * Watchdog for wedged /INT or SR flag while IDLE (e.g. missed autopoll
	 * byte or Wombat hot-replug leaving /INT asserted): previously this
	 * returned forever and deadlocked the ADB bus.
	 */
	if ((VIA_IFR & VIA_INT_SR) || !(VIA_ORB & ADB_CTLR_IRQ)) {
		if (idle_ticks >= HZ / 4)
			adb_recover(true);
		return;
	}
	/* Do not interrupt active hardware autopoll; only kick if bus is quiet */
	if (idle_ticks < 3)
		return;
	adb_stat_polls++;
	adb_last_irq_jiffies = jiffies;
	turn ^= 1;
	adb_start(ADB_TALK0(turn ? 3 : 2));
}

#ifdef CONFIG_PROC_FS
static int adb_proc_show(struct seq_file *m, void *v)
{
	seq_printf(m, "irqs:       %lu\n"
		      "mouse_pkts: %lu\n"
		      "kbd_pkts:   %lu\n"
		      "collisions: %lu\n"
		      "timeouts:   %lu\n"
		      "srqs:       %lu\n"
		      "polls:      %lu\n"
		      "stucks:     %lu\n"
		      "resets:     %lu\n"
		      "max_delta:  %d\n"
		      "state:      %d (last_talk=0x%02x)\n",
		      adb_stat_irqs, adb_stat_mouse, adb_stat_kbd,
		      adb_stat_coll, adb_stat_tmo, adb_stat_srq,
		      adb_stat_polls, adb_stat_stucks, adb_stat_resets,
		      adb_stat_max_d, (int)adb_state, adb_last_talk);
	return 0;
}

static int __init adb_proc_init(void)
{
	if (macplus_adb)
		proc_create_single("adb", 0444, NULL, adb_proc_show);
	return 0;
}
late_initcall(adb_proc_init);
#endif

static void __init adb_init(void)
{
	unsigned long flags;

	local_irq_save(flags);
	VIA_DDRB = (VIA_DDRB | ADB_ST_MASK) & ~ADB_CTLR_IRQ;
	VIA_ORB |= ADB_ST_IDLE;
	VIA_ACR = (VIA_ACR & ~ACR_SR_MASK) | ACR_SR_IN_EXT;
	(void)VIA_SR;
	VIA_IFR = VIA_INT_SR;
	VIA_IER = VIA_IER_SET | VIA_INT_SR;
	adb_state = ADB_IDLE;
	adb_start(ADB_TALK0(2));
	local_irq_restore(flags);
	pr_info("Apple Desktop Bus: keyboard and mouse on the VIA\n");
}

static int __init macplus_kbd_init(void)
{
	unsigned long flags;
	int i, err;

	kbd_dev = input_allocate_device();
	if (!kbd_dev)
		return -ENOMEM;
	kbd_dev->name = macplus_adb ? "ADB keyboard" : "Macintosh Plus keyboard";
	kbd_dev->phys = macplus_adb ? "via/adb" : "via/kbd";
	kbd_dev->id.bustype = BUS_HOST;
	__set_bit(EV_KEY, kbd_dev->evbit);
	__set_bit(EV_REP, kbd_dev->evbit);
	for (i = 0; i < 128; i++)
		if (mac_to_linux(i))
			__set_bit(mac_to_linux(i), kbd_dev->keybit);
	err = input_register_device(kbd_dev);
	if (err) {
		input_free_device(kbd_dev);
		kbd_dev = NULL;
		return err;
	}

	if (macplus_adb) {		/* (the SE, the Classic) */
		adb_init();
		return 0;
	}
	timer_setup(&kbd_watchdog, kbd_watchdog_fn, 0);
	local_irq_save(flags);
	VIA_IFR = VIA_INT_SR;
	VIA_IER = VIA_IER_SET | VIA_INT_SR;
	kbd_send(KBD_MODEL);	/* resets the keyboard; the reply starts the loop */
	local_irq_restore(flags);
	mod_timer(&kbd_watchdog, jiffies + HZ / 2);
	pr_info("Mac Plus keyboard on VIA shift register\n");
	return 0;
}
device_initcall(macplus_kbd_init);
