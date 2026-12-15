// SPDX-License-Identifier: GPL-2.0
/*
 * 64x64->64 multiply for CPUs without 32-bit multiply (68000). Replaces
 * lib/muldi3.c, whose portable umul_ppmm costs about six __mulsi3 calls.
 * The cross terms are skipped when a high half is zero, the common case
 * (most 64-bit multiplies in the kernel have one operand under 2^32).
 */
#include <linux/export.h>
#include <linux/math64.h>

long long notrace __muldi3(long long u, long long v);

long long notrace __muldi3(long long u, long long v)
{
	u64 a = u, b = v;
	u32 al = a, ah = a >> 32, bl = b, bh = b >> 32;
	u64 r = mul_u32_u32(al, bl);
	u32 hi = r >> 32;

	if (bh)
		hi += al * bh;
	if (ah)
		hi += ah * bl;
	return (long long)(((u64)hi << 32) | (u32)r);
}
EXPORT_SYMBOL(__muldi3);
