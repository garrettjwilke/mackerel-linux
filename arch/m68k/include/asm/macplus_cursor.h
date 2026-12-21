/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The Mac Plus mouse cursor, drawn by the kernel at each vertical blank (as
 * the Mac's ROM does) and shared with the Nano-X server, which finds it by
 * reading its address from /dev/kcursor (there's no MMU: the server writes
 * it directly, with no system call).
 *
 * The kernel moves x, y as the mouse moves and redraws the cursor there at
 * the next vertical blank, unless busy is set: the server sets busy while
 * it draws on the screen (hiding the cursor itself, with the same code,
 * where it draws over it), and clears it when it's done. So the cursor
 * keeps moving between the server's drawing operations, however busy it is.
 *
 * The same file is in Nano-X (src/include/macplus_cursor.h): keep the two
 * the same.
 */
#ifndef _MACPLUS_CURSOR_H
#define _MACPLUS_CURSOR_H

#define MPC_ROWS	16

struct macplus_cursor {
	volatile short busy;	/* the server is drawing: hands off the screen */
	volatile short on;	/* the cursor is to be shown */
	volatile short x, y;	/* the hot spot: the kernel moves it */
	short minx, miny, maxx, maxy;	/* where x, y may go */
	short thresh, scale;	/* acceleration (Nano-X's) */
	short speed;		/* pointer speed: percent of normal (100) */
	short hotx, hoty, h;	/* the image: its hot spot and rows */
	unsigned short mask[MPC_ROWS];	/* the pixels drawn, MSB leftmost */
	unsigned short ink[MPC_ROWS];	/* of those, the ones set to 1 (black) */
	short drawn, dx, dy;	/* on the screen, its top left at dx, dy */
	short cur;		/* the save[] that holds what's under it */
	unsigned char save[2][MPC_ROWS][3];
	/* the image shifted right 0-7 bits, 3 bytes a row (mpc_preshift):
	 * moves away from the screen's edges are byte work only */
	unsigned char pm[8][MPC_ROWS][3];	/* mask */
	unsigned char pi[8][MPC_ROWS][3];	/* ink (within the mask) */
	unsigned char *screen;	/* 1 bit per pixel, MSB leftmost */
	short pitch, rows;	/* bytes per screen row; screen rows */
	unsigned long kmoves;	/* moves the kernel made (for testing) */
	/* a window whose app draws on the screen itself and wants no pointer
	 * over it (a game's lease, NPF_NOPTR): the cursor's pixels there are
	 * left out -- the rest drawn as ever (x1 <= x0: none) */
	volatile short lx0, ly0, lx1, ly1;
};

/* the cursor, its top left at x0, y0, touching the leased rectangle? */
static inline int mpc_by_lease(struct macplus_cursor *c, int x0, int y0)
{
	return c->lx1 > c->lx0 && x0 < c->lx1 && x0 + 24 > c->lx0 &&
	       y0 < c->ly1 && y0 + c->h > c->ly0;
}

/* of screen row yy's bytes b..b+2 (24 bits, MSB leftmost), the pixels in the
 * leased rectangle: its app's, never drawn over, saved or put back here */
static inline unsigned long mpc_lbits(struct macplus_cursor *c, int yy, int b)
{
	int a, e;

	if (c->lx1 <= c->lx0 || yy < c->ly0 || yy >= c->ly1)
		return 0;
	a = c->lx0 - 8 * b;
	e = c->lx1 - 8 * b;
	if (a < 0)
		a = 0;
	if (e > 24)
		e = 24;
	if (a >= e)
		return 0;
	return (0xffffffUL >> a) & ~(0xffffffUL >> e);
}

/*
 * The server marks itself busy, or done, with these: the compiler may not
 * move its screen and cursor writes across them (the kernel reads them).
 */
/*
 * busy is a count: the desktop and an app drawing on the screen itself (a
 * game's lease) may each hold it, once. One instruction each way (addq,
 * subq to memory), so an interrupt can't come between the read and the
 * write.
 */
static inline void mpc_busy(struct macplus_cursor *c)
{
	__asm__ __volatile__("addqw #1,%0" : "+m"(c->busy) : : "memory");
}

static inline void mpc_done(struct macplus_cursor *c)
{
	__asm__ __volatile__("subqw #1,%0" : "+m"(c->busy) : : "memory");
}

/* the shifted copies, after the image changes */
static inline void mpc_preshift(struct macplus_cursor *c)
{
	int sh, r;

	for (sh = 0; sh < 8; sh++)
		for (r = 0; r < MPC_ROWS; r++) {
			unsigned long m = ((unsigned long)c->mask[r] << 8) >> sh;
			unsigned long v = ((unsigned long)(c->ink[r] & c->mask[r]) << 8) >> sh;

			c->pm[sh][r][0] = m >> 16;
			c->pm[sh][r][1] = m >> 8;
			c->pm[sh][r][2] = m;
			c->pi[sh][r][0] = v >> 16;
			c->pi[sh][r][1] = v >> 8;
			c->pi[sh][r][2] = v;
		}
}

/* top left x, y: all of it on the screen, 3 bytes a row (the fast way)? */
static inline int mpc_inside(struct macplus_cursor *c, int x, int y)
{
	return x >= 0 && (x >> 3) + 2 < c->pitch && y >= 0 && y + c->h <= c->rows;
}

/* the address of screen row y (16-bit multiply: the 68000's is quick) */
static inline unsigned char *mpc_line(struct macplus_cursor *c, int y)
{
	return c->screen + (short)y * (short)c->pitch;
}

/*
 * Row r of the image on screen row 'line' (in range), from byte b, shifted
 * right sh: drawn (what's under it saved in sv) or put back. Away from the
 * screen's sides (nearly always), all three bytes without checks.
 */
static inline void mpc_put(struct macplus_cursor *c, unsigned char *line,
			   unsigned char *sv, int r, int b, int sh, int show, int yy)
{
	unsigned long m = (((unsigned long)c->mask[r] << 8) >> sh) & ~mpc_lbits(c, yy, b);
	unsigned long v = show ? ((unsigned long)c->ink[r] << 8) >> sh : 0;
	unsigned char *p = line + b;
	int k;

	if (!m)
		return;
	if (b >= 0 && b + 2 < c->pitch) {
		unsigned char m0 = m >> 16, m1 = m >> 8, m2 = m;

		if (show) {
			sv[0] = p[0];
			sv[1] = p[1];
			sv[2] = p[2];
			p[0] = (p[0] & ~m0) | ((unsigned char)(v >> 16) & m0);
			p[1] = (p[1] & ~m1) | ((unsigned char)(v >> 8) & m1);
			p[2] = (p[2] & ~m2) | ((unsigned char)v & m2);
		} else {
			p[0] = (p[0] & ~m0) | (sv[0] & m0);
			p[1] = (p[1] & ~m1) | (sv[1] & m1);
			p[2] = (p[2] & ~m2) | (sv[2] & m2);
		}
		return;
	}
	for (k = 0; k < 3; k++, b++, p++) {
		unsigned char mb = m >> (16 - 8 * k), vb = v >> (16 - 8 * k);

		if (b < 0 || b >= c->pitch || !mb)
			continue;
		if (show) {
			sv[k] = *p;
			*p = (*p & ~mb) | (vb & mb);
		} else
			*p = (*p & ~mb) | (sv[k] & mb);
	}
}

#ifdef MPC_DEBUG
/* DEBUG: is the cursor still on the screen as drawn? the row that isn't, or -1 */
static inline int mpc_check(struct macplus_cursor *c)
{
	int r, k;

	for (r = 0; r < c->h; r++) {
		int yy = c->dy + r, b = c->dx >> 3, sh = c->dx & 7;
		unsigned long m = ((unsigned long)c->mask[r] << 8) >> sh;
		unsigned long v = ((unsigned long)c->ink[r] << 8) >> sh;

		if (yy < 0 || yy >= c->rows)
			continue;
		for (k = 0; k < 3; k++, b++) {
			unsigned char mb = m >> (16 - 8 * k), vb = v >> (16 - 8 * k);

			if (b >= 0 && b < c->pitch &&
			    (c->screen[yy * c->pitch + b] & mb) != (vb & mb))
				return r;
		}
	}
	return -1;
}
#define MPC_CHECK(c, what) do { int _r = mpc_check(c); \
	if (_r >= 0) MPC_DEBUG("kcursor: " what ": not on screen at %d,%d row %d cur %d\n", \
			       (c)->dx, (c)->dy, _r, (c)->cur); } while (0)
#else
#define MPC_CHECK(c, what) do { } while (0)
#endif

static inline void mpc_erase(struct macplus_cursor *c)
{
	int r, b = c->dx >> 3, sh = c->dx & 7, yy = c->dy;
	unsigned char *line = mpc_line(c, yy);

	if (!c->drawn)
		return;
	MPC_CHECK(c, "erase");
	for (r = 0; r < c->h; r++, yy++, line += c->pitch)
		if (yy >= 0 && yy < c->rows)
			mpc_put(c, line, c->save[c->cur][r], r, b, sh, 0, yy);
	c->drawn = 0;
}

/*
 * Draw it where x, y say. If it's on the screen, move it in one pass down
 * the screen: on each row the old one's pixels put back, then the new one
 * drawn, so it never leaves the screen (that flickers). The new saves go
 * in the other save[]: moving up, the old ones are wanted further down.
 */
static inline void mpc_place(struct macplus_cursor *c)
{
	int x = c->x - c->hotx, y = c->y - c->hoty, h = c->h, row, top, bot;
	int nc = c->cur ^ 1, ox = c->dx, oy = c->dy;
	int nb = x >> 3, nsh = x & 7, ob = ox >> 3, osh = ox & 7;
	int old = c->drawn;
	unsigned char *line;

	if (old && x == ox && y == oy)
		return;
	/* away from the edges (nearly always): byte work, no checks -- and
	 * away from a leased window (else its pixels left out: mpc_put) */
	if (mpc_inside(c, x, y) && (!old || mpc_inside(c, ox, oy)) &&
	    !mpc_by_lease(c, x, y) && (!old || !mpc_by_lease(c, ox, oy))) {
		const unsigned char (*om)[3] = c->pm[osh], (*nm)[3] = c->pm[nsh];
		const unsigned char (*ni)[3] = c->pi[nsh];
		unsigned char (*os)[3] = c->save[c->cur], (*ns)[3] = c->save[nc];
		int pitch = c->pitch;

		if (!old)
			oy = y;
		top = oy < y ? oy : y;
		bot = (oy > y ? oy : y) + h;
		line = mpc_line(c, top);
		for (row = top; row < bot; row++, line += pitch) {
			unsigned int r = row - oy;

			if (old && r < (unsigned int)h) {
				unsigned char *p = line + ob;
				const unsigned char *m = om[r], *sv = os[r];

				p[0] = (p[0] & ~m[0]) | (sv[0] & m[0]);
				p[1] = (p[1] & ~m[1]) | (sv[1] & m[1]);
				p[2] = (p[2] & ~m[2]) | (sv[2] & m[2]);
			}
			r = row - y;
			if (r < (unsigned int)h) {
				unsigned char *p = line + nb, *sv = ns[r];
				const unsigned char *m = nm[r], *v = ni[r];

				sv[0] = p[0];
				sv[1] = p[1];
				sv[2] = p[2];
				p[0] = (p[0] & ~m[0]) | v[0];
				p[1] = (p[1] & ~m[1]) | v[1];
				p[2] = (p[2] & ~m[2]) | v[2];
			}
		}
		c->cur = nc;
		c->dx = x;
		c->dy = y;
		c->drawn = 1;
		return;
	}
	if (!old)
		ox = x, oy = y;
	top = oy < y ? oy : y;
	bot = (oy > y ? oy : y) + h - 1;
	if (top < 0)
		top = 0;
	if (bot >= c->rows)
		bot = c->rows - 1;
	MPC_CHECK(c, "move");
	line = mpc_line(c, top);
	for (row = top; row <= bot; row++, line += c->pitch) {
		if (old && row >= oy && row < oy + h)
			mpc_put(c, line, c->save[c->cur][row - oy], row - oy, ob, osh, 0, row);
		if (row >= y && row < y + h)
			mpc_put(c, line, c->save[nc][row - y], row - y, nb, nsh, 1, row);
	}
	c->cur = nc;
	c->dx = x;
	c->dy = y;
	c->drawn = 1;
}

/* bring the screen up to date: shown where x, y say, or not at all */
static inline void mpc_update(struct macplus_cursor *c)
{
	if (!c->screen)
		return;
	if (c->on)
		mpc_place(c);
	else
		mpc_erase(c);
}

#endif
