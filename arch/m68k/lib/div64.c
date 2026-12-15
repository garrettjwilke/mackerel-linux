// SPDX-License-Identifier: GPL-2.0
/*
 * 64 by 32 bit division (do_div) for the 68000, which has no 64-bit
 * divide: a divisor that fits in 16 bits -- the scheduler's load weights,
 * divided by on every wakeup -- takes four divu.w (32 by 16), long
 * division a 16-bit digit at a time. The generic version subtracts a bit
 * at a time, up to 64 times, each a 64-bit compare and subtract: several
 * milliseconds a wakeup on a 7.8 MHz 68000. Larger divisors still go that
 * way.
 */
#include <linux/export.h>
#include <linux/types.h>
#include <asm/div64.h>

/* x / d, with the quotient known to fit in 16 bits: it, and the remainder */
static inline u32 divu16(u32 x, u16 d, u32 *rem)
{
	asm("divu.w %2,%0" : "=d" (x) : "0" (x), "d" (d));
	*rem = x >> 16;
	return x & 0xffff;
}

uint32_t notrace __div64_32(uint64_t *n, uint32_t base)
{
	uint64_t rem = *n;

	if (base <= 0xffff) {
		u32 hi = rem >> 32, lo = rem, r, q3, q2, q1, q0;

		/* each step's remainder is under base: its quotient fits */
		q3 = divu16(hi >> 16, base, &r);
		q2 = divu16(r << 16 | (hi & 0xffff), base, &r);
		q1 = divu16(r << 16 | lo >> 16, base, &r);
		q0 = divu16(r << 16 | (lo & 0xffff), base, &r);
		*n = (uint64_t)(q3 << 16 | q2) << 32 | (q1 << 16 | q0);
		return r;
	}

	/* the generic way (lib/math/div64.c) */
	{
		uint64_t b = base, res = 0, d = 1;
		uint32_t high = rem >> 32;

		if (high >= base) {
			high /= base;
			res = (uint64_t)high << 32;
			rem -= (uint64_t)(high * base) << 32;
		}
		while ((int64_t)b > 0 && b < rem) {
			b = b + b;
			d = d + d;
		}
		do {
			if (rem >= b) {
				rem -= b;
				res += d;
			}
			b >>= 1;
			d >>= 1;
		} while (d);
		*n = res;
		return rem;
	}
}
EXPORT_SYMBOL(__div64_32);
