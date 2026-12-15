// SPDX-License-Identifier: GPL-2.0
/*
 * The Lisa's MMU: its segment registers from Linux, and a map of its own
 * for user programs (context 1), where each process sees only its own
 * memory (through windows, below) and the romfs.
 *
 * Four contexts, each 128 segments of 128 KB (the 68000's 16 MB).
 * Supervisor mode always uses context 0; user mode the one the SEG1/SEG2
 * latches select. Each segment has an origin (SOR: the physical address
 * >> 9, 12 bits) and a limit and mode (SLR: bits 11-8 the mode, 7-0 the
 * length in 512-byte pages: for an ordinary segment 0x100 - pages, for a
 * stack segment, which grows down from the top, 0xFF - (its lowest page)).
 * Modes: 4 read-only stack, 5 read-only, 6 read-write stack, 7
 * read-write, 9 I/O, 0xC invalid, 0xF special I/O (the ROM). An access
 * outside a segment, or of the wrong kind, is a bus error (which the 68000
 * can't resume from: everything has to be mapped beforehand).
 *
 * The registers are reached in setup mode (its latch: $FCE010 on, $FCE012
 * off): then an address whose offset within its segment has bit 14 clear
 * is the ROM or the MMU's registers -- SLR at +$8000 and SOR at +$8008 of
 * segment (address >> 17), of the context the SEG latches select -- and
 * only one with bit 14 set is RAM (context 0's map). So the code doing it
 * runs from where bit 14 is set -- .text.hot, the kernel's first
 * page-aligned text, if it's there ($4000), else a copy of it in RAM that
 * is (lisa_mmu_place: with printk gone, .text.hot moved to $2000 and the
 * windows went off) -- with interrupts masked, and touches no stack in
 * setup mode.
 */
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/gfp.h>
#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/sizes.h>
#include <linux/sched/signal.h>
#include <asm/lisa_mmu.h>
#include <asm/sections.h>
#include <asm/lisa.h>

#define SLR_MODE(slr)	(((slr) >> 8) & 0xf)
#define MODE_RO_STACK	0x4
#define MODE_RO		0x5
#define MODE_RW_STACK	0x6
#define MODE_RW		0x7
#define MODE_INVALID	0xc
#define SEG_PAGES	256		/* 512-byte pages a segment */
#define RAM_SEGS	16		/* the 2 MB */

/*
 * u32 lisa_mmu_get(int ctx, int seg): SLR << 16 | SOR (12 bits each)
 * void lisa_mmu_set(int ctx, int seg, u32 slr_sor): the same, written
 * void lisa_mmu_use(int ctx): the context user mode is to run in
 * (The SEG latches go back to lisa_mmu_uctx, the context user mode runs in.)
 */
unsigned long lisa_mmu_uctx;

__asm__(
	"	.section .text.hot.lisa_mmu,\"ax\"\n"
	"	.globl	lisa_mmu_code_start, lisa_mmu_code_end\n"
	"lisa_mmu_code_start:\n"
	/* d0 = ctx: the SEG latches (accesses outside setup mode) */
	"lisa_mmu_ctx:\n"
	"	btst	#0, %d0\n"
	"	beq.s	1f\n"
	"	tst.b	0xfce00a\n"		/* SEG1 = 1 */
	"	bra.s	2f\n"
	"1:	tst.b	0xfce008\n"		/* SEG1 = 0 */
	"2:	btst	#1, %d0\n"
	"	beq.s	3f\n"
	"	tst.b	0xfce00e\n"		/* SEG2 = 1 */
	"	rts\n"
	"3:	tst.b	0xfce00c\n"		/* SEG2 = 0 */
	"	rts\n"
	/* d1 = seg -> a0 = its SLR in setup mode: (seg << 17) | 0x8000 */
	"lisa_mmu_reg:\n"
	"	swap	%d1\n"
	"	clr.w	%d1\n"
	"	add.l	%d1, %d1\n"
	"	or.w	#0x8000, %d1\n"
	"	move.l	%d1, %a0\n"
	"	rts\n"

	"	.globl	lisa_mmu_get_code\n"
	"lisa_mmu_get_code:\n"
	"	move.l	4(%sp), %d0\n"
	"	move.l	8(%sp), %d1\n"
	"	move.w	%sr, -(%sp)\n"
	"	ori.w	#0x0700, %sr\n"
	"	bsr.w	lisa_mmu_ctx\n"
	"	bsr.w	lisa_mmu_reg\n"
	"	tst.b	0xfce010\n"		/* setup on: no stack from here */
	"	move.w	(%a0), %d0\n"		/* SLR */
	"	swap	%d0\n"
	"	move.w	8(%a0), %d0\n"		/* SOR */
	"	tst.b	0xfce012\n"		/* setup off */
	"	and.l	#0x0fff0fff, %d0\n"
	"	move.l	%d0, %a1\n"
	"	move.l	lisa_mmu_uctx, %d0\n"
	"	bsr.w	lisa_mmu_ctx\n"
	"	move.l	%a1, %d0\n"
	"	move.w	(%sp)+, %sr\n"
	"	rts\n"

	"	.globl	lisa_mmu_set_code\n"
	"lisa_mmu_set_code:\n"
	"	move.l	4(%sp), %d0\n"
	"	move.l	8(%sp), %d1\n"
	"	move.l	12(%sp), %a1\n"
	"	move.w	%sr, -(%sp)\n"
	"	ori.w	#0x0700, %sr\n"
	"	bsr.w	lisa_mmu_ctx\n"
	"	bsr.w	lisa_mmu_reg\n"
	"	move.l	%a1, %d0\n"
	"	tst.b	0xfce010\n"		/* setup on: no stack from here */
	"	move.w	%d0, 8(%a0)\n"		/* SOR */
	"	swap	%d0\n"
	"	move.w	%d0, (%a0)\n"		/* SLR */
	"	tst.b	0xfce012\n"		/* setup off */
	"	move.l	lisa_mmu_uctx, %d0\n"
	"	bsr.w	lisa_mmu_ctx\n"
	"	move.w	(%sp)+, %sr\n"
	"	rts\n"

	/* void lisa_mmu_load(int ctx, int seg, const u32 *v, int n): n
	 * segments from seg, from v (SLR << 16 | SOR; 0, or v NULL: invalid) */
	"	.globl	lisa_mmu_load_code\n"
	"lisa_mmu_load_code:\n"
	"	movem.l	%d2-%d3, -(%sp)\n"
	"	move.w	%sr, -(%sp)\n"		/* the arguments from 14(%sp) */
	"	ori.w	#0x0700, %sr\n"
	"	move.l	14(%sp), %d0\n"
	"	bsr.w	lisa_mmu_ctx\n"
	"	move.l	18(%sp), %d1\n"
	"	bsr.w	lisa_mmu_reg\n"
	"	move.l	22(%sp), %a1\n"
	"	move.l	26(%sp), %d2\n"
	"	move.l	#0x20000, %d3\n"
	"	bra.s	4f\n"
	"1:	move.l	%a1, %d0\n"
	"	beq.s	2f\n"
	"	move.l	(%a1)+, %d0\n"		/* (outside setup mode) */
	"	bne.s	3f\n"
	"2:	move.l	#0x0c000000, %d0\n"	/* invalid */
	"3:	tst.b	0xfce010\n"		/* setup on: no stack */
	"	move.w	%d0, 8(%a0)\n"
	"	swap	%d0\n"
	"	move.w	%d0, (%a0)\n"
	"	tst.b	0xfce012\n"		/* setup off */
	"	add.l	%d3, %a0\n"
	"4:	dbra	%d2, 1b\n"
	"	move.l	lisa_mmu_uctx, %d0\n"
	"	bsr.w	lisa_mmu_ctx\n"
	"	move.w	(%sp)+, %sr\n"
	"	movem.l	(%sp)+, %d2-%d3\n"
	"	rts\n"

	"	.globl	lisa_mmu_use_code\n"
	"lisa_mmu_use_code:\n"
	"	move.l	4(%sp), %d0\n"
	"	move.l	%d0, lisa_mmu_uctx\n"
	"	bra.w	lisa_mmu_ctx\n"
	/* void lisa_mmu_rom(unsigned long entry): setup mode on, to the ROM
	 * (config.c's lisa_reset) */
	"	.globl	lisa_mmu_rom_code\n"
	"lisa_mmu_rom_code:\n"
	"	move.l	4(%sp), %a0\n"
	"	tst.b	0xfce010\n"
	"	jmp	(%a0)\n"
	"lisa_mmu_code_end:\n"
	"	.text\n");

extern const char lisa_mmu_code_start[], lisa_mmu_code_end[];
extern const char lisa_mmu_get_code[], lisa_mmu_set_code[], lisa_mmu_use_code[],
		  lisa_mmu_load_code[], lisa_mmu_rom_code[];

/* where the code runs from: its own place, or a copy (lisa_mmu_place) */
static const char *lisa_mmu_at = lisa_mmu_code_start;
#define MMU_FN(name, type)	((type)(lisa_mmu_at + (name##_code - lisa_mmu_code_start)))

u32 lisa_mmu_get(int ctx, int seg)
{
	return MMU_FN(lisa_mmu_get, u32 (*)(int, int))(ctx, seg);
}

void lisa_mmu_set(int ctx, int seg, u32 slr_sor)
{
	MMU_FN(lisa_mmu_set, void (*)(int, int, u32))(ctx, seg, slr_sor);
}

void lisa_mmu_use(int ctx)
{
	MMU_FN(lisa_mmu_use, void (*)(int))(ctx);
}

void lisa_mmu_load(int ctx, int seg, const u32 *v, int n)
{
	MMU_FN(lisa_mmu_load, void (*)(int, int, const u32 *, int))(ctx, seg, v, n);
}

void lisa_mmu_rom(unsigned long entry)	/* (config.c's lisa_reset) */
{
	MMU_FN(lisa_mmu_rom, void (*)(unsigned long))(entry);
}

#define SEG(slr, sor)	((u32)(slr) << 16 | (sor))

/* the code above where setup mode leaves RAM in reach: bit 14 set */
static bool __init mmu_code_ok_at(unsigned long a, unsigned long len)
{
	unsigned long b = a + len - 1;

	return (a & 0x4000) && (b & 0x4000) && (a >> 14) == (b >> 14);
}

/*
 * The code where setup mode reaches RAM: where it is, if that's such a
 * place; else copied to one -- a small kmalloc whose address has bit 14
 * set (half of them; those that don't, given back), kept for good. (Its
 * branches are relative, its other addresses absolute: it runs anywhere.)
 */
static bool __init lisa_mmu_code_ok(void)
{
	unsigned long len = lisa_mmu_code_end - lisa_mmu_code_start;
	void *tried[64], *p = NULL;
	int n = 0;

	if (mmu_code_ok_at((unsigned long)lisa_mmu_code_start, len))
		return true;
	while (n < ARRAY_SIZE(tried)) {
		void *q = kmalloc(len, GFP_KERNEL);

		if (!q)
			break;
		if (mmu_code_ok_at((unsigned long)q, len)) {
			p = q;
			break;
		}
		tried[n++] = q;
	}
	while (n--)
		kfree(tried[n]);
	if (!p)
		return false;
	memcpy(p, lisa_mmu_code_start, len);
	lisa_mmu_at = p;
	return true;
}

/*
 * Whether an access to a gets through the MMU (in context 0: the kernel's),
 * or is a bus error: lisa_exc_common (ints.c) then goes on at
 * lisa_probe_fixup. A write writes back what's there.
 */
extern unsigned long lisa_probe_fixup;

static bool __init lisa_mmu_probe(volatile u16 *a, bool write)
{
	unsigned long flags;
	int ok;

	local_irq_save(flags);
	__asm__ __volatile__(
		"	move.l	#1f, lisa_probe_fixup\n"
		"	moveq	#0, %0\n"
		"	tst.b	%2\n"
		"	beq.s	2f\n"
		"	move.w	(%1), (%1)\n"
		"	bra.s	3f\n"
		"2:	tst.w	(%1)\n"
		"3:	moveq	#1, %0\n"
		"1:	clr.l	lisa_probe_fixup\n"
		: "=&d"(ok) : "a"(a), "d"(write) : "memory", "cc");
	local_irq_restore(flags);
	return ok;
}

/*
 * A stack segment's length: MAME has a segment whose length is l reach
 * from page 0xff - l up; the real one may count from one later. Measured
 * (lisa_mmu_limits): 0 for MAME's way, 1 for the other.
 */
static int stack_adj = -1;

static u16 __init slr_stack(int mode, int low)	/* pages low..255 */
{
	return mode << 8 | (0xff + stack_adj - low);
}

static u16 __init slr_ordinary(int mode, int pages)	/* pages 0..pages-1 */
{
	return mode << 8 | ((0x100 - pages) & 0xff);
}

#define TEST_SEG	0x20		/* logical 0x400000: past the RAM */

/*
 * The limits, tried on a page of RAM at TEST_SEG: which pages an ordinary
 * segment 4 pages long, and a stack segment meant to start at page 8,
 * reach; and that a read-only one can't be written.
 */
static bool __init lisa_mmu_limits(void)
{
	struct page *pg = alloc_page(GFP_KERNEL);
	unsigned long phys, base = TEST_SEG << 17;
	u32 old = lisa_mmu_get(0, TEST_SEG);
	bool o3, o4, s7, s8, s9, ro_r, ro_w;

#define AT(page)	((volatile u16 *)(base + (page) * 512))
	if (!pg)
		return false;
	phys = (unsigned long)page_address(pg);

	lisa_mmu_set(0, TEST_SEG, SEG(MODE_RW << 8 | (0x100 - 4), phys >> 9));
	o3 = lisa_mmu_probe(AT(3), false);
	o4 = lisa_mmu_probe(AT(4), false);

	/* page 8 of the segment the page's first (7 is the RAM below it) */
	lisa_mmu_set(0, TEST_SEG, SEG(MODE_RW_STACK << 8 | (0xff - 8), (phys - 8 * 512) >> 9));
	s7 = lisa_mmu_probe(AT(7), false);
	s8 = lisa_mmu_probe(AT(8), false);
	s9 = lisa_mmu_probe(AT(9), false);

	lisa_mmu_set(0, TEST_SEG, SEG(MODE_RO << 8, phys >> 9));
	ro_r = lisa_mmu_probe(AT(1), false);
	ro_w = lisa_mmu_probe(AT(1), true);
#undef AT

	lisa_mmu_set(0, TEST_SEG, old);
	__free_page(pg);

	pr_info("Lisa MMU: 4 pages reach 3 %s 4 %s; a stack from 8 (l 0xf7) reaches 7 %s 8 %s 9 %s; read-only: read %s, written %s\n",
		o3 ? "yes" : "no", o4 ? "yes" : "no", s7 ? "yes" : "no",
		s8 ? "yes" : "no", s9 ? "yes" : "no", ro_r ? "yes" : "no",
		ro_w ? "yes" : "no");
	if (!o3 || o4 || !ro_r || ro_w || !s9)
		return false;
	if (!s7 && s8)
		stack_adj = 0;
	else if (!s7 && !s8)
		stack_adj = 1;
	return stack_adj >= 0;
}

/*
 * The origin added to the offset: the windows have origins anywhere (a
 * page of RAM), not on 128 KB as the boot ROM's map. A buffer of 8 pages,
 * each long its own address, is seen through TEST_SEG at every page offset
 * of the segment (the origin so chosen that it's always the buffer): each
 * read should give the address it's of. What came instead says where the
 * MMU went.
 */
#define ADD_ORDER	3
static bool __init lisa_mmu_adder(void)
{
	unsigned long buf, base = TEST_SEG << 17, size = PAGE_SIZE << ADD_ORDER;
	u32 old = lisa_mmu_get(0, TEST_SEG), *p;
	int off, j, bad = 0, tried = 0;

	buf = __get_free_pages(GFP_KERNEL, ADD_ORDER);
	if (!buf)
		return true;		/* (not tried) */
	for (p = (u32 *)buf; p < (u32 *)(buf + size); p++)
		*p = (unsigned long)p;
	for (off = 0; off < SZ_128K; off += 512) {
		for (j = 0; j < size / 512; j++) {
			unsigned long want = buf + j * 512 + 0x1fc;
			long origin = (long)(buf + j * 512) - off;
			u32 got;

			if (origin < 0)
				continue;
			lisa_mmu_set(0, TEST_SEG, SEG(MODE_RW << 8, origin >> 9));
			got = *(volatile u32 *)(base + off + 0x1fc);
			tried++;
			if (got != want && bad++ < 6)
				pr_err("Lisa MMU: origin %06lx + %05x: read %08x's, not %08lx's\n",
				       origin, off + 0x1fc, got, want);
		}
	}
	lisa_mmu_set(0, TEST_SEG, old);
	free_pages(buf, ADD_ORDER);
	pr_info("Lisa MMU: origins: %d of %d reads through a window right\n",
		tried - bad, tried);
	return !bad;
}

/*
 * Context 1, where user programs run: only what's theirs to touch -- the
 * romfs, read-only (BusyBox runs in place there), where it is, and the
 * current process's windows (below). Not the vectors, the kernel, the rest
 * of RAM, the screen, the I/O space or the ROM.
 * A segment can only reach its start (an ordinary segment) or its end (a
 * stack segment): the romfs's first and last fit, as it's one run.
 */
static int __init page_level(unsigned long a)	/* 0 none, 1 RO */
{
	return a < _ramstart && a + 512 > (unsigned long)__bss_stop;
}

static u32 __init user_seg(int seg)
{
	int pg, lo = -1, hi = 0, level = 0;

	for (pg = 0; seg < RAM_SEGS && pg < SEG_PAGES; pg++) {
		int l = page_level((seg << 17) + pg * 512);	/* (no RW yet) */

		if (l) {
			if (lo < 0)
				lo = pg;
			hi = pg + 1;
			level = max(level, l);
		}
	}
	if (lo < 0)
		return SEG(MODE_INVALID << 8, 0);
	if (lo == 0)
		return SEG(slr_ordinary(level == 2 ? MODE_RW : MODE_RO, hi), seg << 8);
	return SEG(slr_stack(level == 2 ? MODE_RW_STACK : MODE_RO_STACK, lo), seg << 8);
}

/*
 * The windows: each private mapping of a process (do_mmap_private in
 * mm/nommu.c: its data and stack, its heap, a copy of a file) is shown to
 * it at a logical address of its own, from segment WIN_FIRST: one segment
 * per 128 KB of it, onto where it is in RAM. Only the current process's
 * are there, in context 1 (its own) and 0 (the kernel's: copy_to_user and
 * the rest use the same addresses). So a process reaches its memory, the
 * romfs, and nothing else; and its memory could be moved (its windows
 * moved with it) without it knowing.
 */
#include "windows.h"

static bool windows_on;
static unsigned long romfs_lo, romfs_hi;	/* (user programs reach it as it is) */
static struct mm_struct *installed;	/* whose windows are in the MMU */
static int hw_hi;			/* what may be valid there is below */

/* segments i.. of the windows, in both contexts (v NULL: invalid) */
static void hw_load(int i, const u32 *v, int n)
{
	lisa_mmu_load(0, WIN_FIRST + i, v, n);
	lisa_mmu_load(1, WIN_FIRST + i, v, n);
	if (v && i + n > hw_hi)
		hw_hi = i + n;
}

static void win_set(struct lisa_windows *w, int i, unsigned long phys,
		    unsigned long len, bool write)
{
	int k;

	for (k = 0; len; k++) {
		unsigned long part = min_t(unsigned long, len, SZ_128K);

		w->seg[i + k] = SEG((write ? MODE_RW : MODE_RO) << 8 |
				    ((0x100 - part / 512) & 0xff),
				    (phys + k * SZ_128K) >> 9);
		len -= part;
	}
	w->hi = max(w->hi, i + k);
}

/*
 * A window at addr, len long, onto phys (and, split, onto phys2 after its
 * first split bytes). It may start partway into a segment (a mapping in
 * two runs, or one that was and came back in one): that first segment is
 * a stack segment, reaching from addr to its end -- the window's start is
 * chosen so its first piece fills it exactly -- and the rest are ordinary,
 * from their starts.
 */
static void win_place(struct lisa_windows *w, unsigned long addr, unsigned long phys,
		      unsigned long split, unsigned long phys2, unsigned long len,
		      bool write)
{
	int i = (addr >> 17) - WIN_FIRST;
	unsigned long off = addr & (SZ_128K - 1), done = 0;

	if (!split)
		split = len;
	while (done < len) {
		unsigned long here = min(len - done, SZ_128K - off);
		unsigned long p = done < split ? phys + done : phys2 + (done - split);

		if (off)
			w->seg[i] = SEG((write ? MODE_RW_STACK : MODE_RO_STACK) << 8 |
					((0xff + stack_adj - off / 512) & 0xff), (p - off) >> 9);
		else
			w->seg[i] = SEG((write ? MODE_RW : MODE_RO) << 8 |
					((0x100 - here / 512) & 0xff), p >> 9);
		done += here;
		off = 0;
		i++;
	}
	w->hi = max(w->hi, i);
}

/* how many segments a window at addr, len long, is in */
static int win_nsegs(unsigned long addr, unsigned long len)
{
	return ((addr + len - 1) >> 17) - (addr >> 17) + 1;
}

static void win_clear(struct lisa_windows *w, int i, int n)
{
	memset(&w->seg[i], 0, n * sizeof(u32));
	while (w->hi && !w->seg[w->hi - 1])
		w->hi--;
}

static bool win_free(struct lisa_windows *w, int i, int n)
{
	if (i < 0 || i + n > WIN_SEGS)
		return false;
	while (n--)
		if (w->seg[i++])
			return false;
	return true;
}

bool lisa_windows_on(void)
{
	return windows_on;
}

unsigned long lisa_window_map(struct mm_struct *mm, unsigned long phys,
			      unsigned long len, bool write)
{
	return lisa_window_map2(mm, phys, 0, 0, len, write);
}

unsigned long lisa_window_map2(struct mm_struct *mm, unsigned long phys,
			       unsigned long split, unsigned long phys2,
			       unsigned long len, bool write)
{
	struct lisa_windows *w = mm->context.lisa;
	/* (in two runs: its first fills the top of a segment) */
	unsigned long off = split ? (SZ_128K - split) & (SZ_128K - 1) : 0;
	int n = DIV_ROUND_UP(off + len, SZ_128K), i;
	unsigned long flags;

	if (!windows_on)
		return phys;
	if (!w) {
		w = kzalloc(sizeof(*w), GFP_KERNEL);
		if (!w)
			return 0;
		mutex_init(&w->swap_lock);
		mm->context.lisa = w;
	}
	for (i = 0; i + n <= WIN_SEGS && !win_free(w, i, n); i++)
		;
	if (i + n > WIN_SEGS) {
		pr_warn_ratelimited("Lisa MMU: %s[%d]: no window free for %lu bytes\n",
				    current->comm, task_pid_nr(current), len);
		return 0;
	}
	local_irq_save(flags);
	win_place(w, ((WIN_FIRST + i) << 17) + off, phys, split, phys2, len, write);
	if (mm == installed && !w->swapped)
		hw_load(i, &w->seg[i], n);
	local_irq_restore(flags);
	return ((WIN_FIRST + i) << 17) + off;
}

/*
 * A direct mapping (a device's memory: the screen, /dev/fb0) at phys: a
 * window, unless it's in the romfs, which user programs reach where it is
 * (XIP code).
 */
unsigned long lisa_window_direct(struct mm_struct *mm, unsigned long phys,
				 unsigned long len, bool write)
{
	if (!windows_on || (phys >= romfs_lo && phys < romfs_hi))
		return phys;
	return lisa_window_map(mm, phys, len, write);
}

void lisa_window_set(struct mm_struct *mm, unsigned long addr, unsigned long phys,
		     unsigned long split, unsigned long phys2, unsigned long len, bool write)
{
	struct lisa_windows *w = mm->context.lisa;
	int i = (addr >> 17) - WIN_FIRST, n = win_nsegs(addr, len);
	unsigned long flags;

	if (!w || i < 0 || i + n > WIN_SEGS)
		return;
	local_irq_save(flags);
	win_place(w, addr, phys, split, phys2, len, write);
	if (mm == installed && !w->swapped)
		hw_load(i, &w->seg[i], n);
	local_irq_restore(flags);
}

void lisa_windows_hide(struct mm_struct *mm)
{
	unsigned long flags;

	local_irq_save(flags);
	if (mm == installed && hw_hi) {
		hw_load(0, NULL, hw_hi);
		hw_hi = 0;
	}
	local_irq_restore(flags);
}

void lisa_windows_show(struct mm_struct *mm)
{
	struct lisa_windows *w = mm->context.lisa;
	unsigned long flags;

	local_irq_save(flags);
	if (mm == installed && w && !w->swapped && w->hi)
		hw_load(0, w->seg, w->hi);
	local_irq_restore(flags);
}

void lisa_window_unmap(struct mm_struct *mm, unsigned long addr, unsigned long len)
{
	struct lisa_windows *w = mm->context.lisa;
	int i = (addr >> 17) - WIN_FIRST, n = win_nsegs(addr, len);
	unsigned long flags;

	if (!w || i < 0 || i + n > WIN_SEGS)
		return;
	local_irq_save(flags);
	win_clear(w, i, n);
	if (mm == installed)
		hw_load(i, NULL, n);
	local_irq_restore(flags);
}

int lisa_window_resize(struct mm_struct *mm, unsigned long addr,
		       unsigned long old_len, unsigned long len)
{
	struct lisa_windows *w = mm->context.lisa;
	int i = (addr >> 17) - WIN_FIRST;
	int n_old = DIV_ROUND_UP(old_len, SZ_128K), n = DIV_ROUND_UP(len, SZ_128K);
	unsigned long flags, phys;
	bool write;

	if (!w || i < 0 || i + n_old > WIN_SEGS || !w->seg[i] || (addr & (SZ_128K - 1)))
		return -EINVAL;		/* (one that starts partway into a segment: no) */
	if (n > n_old && !win_free(w, i + n_old, n - n_old))
		return -ENOMEM;
	phys = (w->seg[i] & 0xfff) << 9;
	write = SLR_MODE(w->seg[i] >> 16) == MODE_RW;
	local_irq_save(flags);
	win_clear(w, i, n_old);
	win_set(w, i, phys, len, write);
	if (mm == installed) {
		hw_load(i, &w->seg[i], n);
		if (n_old > n)
			hw_load(i + n, NULL, n_old - n);
	}
	local_irq_restore(flags);
	return 0;
}

/*
 * How much of the current process's memory there is from a on (access_ok
 * and the string copies, asm/uaccess.h): a pointer a program gives a system
 * call is followed only there -- its windows, and the romfs (its code, and
 * with elf2flt -move-rodata its constants), which only its windows are for
 * writing (lisa_user_wbase, asm-generic/uaccess.h). Nowhere else in RAM.
 * Everything for a kernel thread, or with the MMU off.
 */
unsigned long lisa_user_wbase;

static unsigned long user_room(unsigned long a, unsigned long need)
{
	struct mm_struct *mm = current->mm;
	struct lisa_windows *w;
	unsigned long room = 0, off = a & (SZ_128K - 1);
	int i = (int)(a >> 17) - WIN_FIRST;

	if (!windows_on || !mm)
		return ULONG_MAX - a;
	if (a >= romfs_lo && a < romfs_hi)
		return romfs_hi - a;
	w = mm->context.lisa;
	if (!w || a >= (WIN_FIRST + WIN_SEGS) << 17 || i < 0)
		return 0;
	/* on the ProFile: back first (swap.c), or not now */
	if (w->swapped && !lisa_swap_in_here())
		return 0;
	for (; i < WIN_SEGS && w->seg[i]; i++) {
		unsigned int slr = w->seg[i] >> 16, mode = SLR_MODE(slr);
		unsigned long lo = 0, len;

		if (mode == MODE_RW_STACK || mode == MODE_RO_STACK) {
			/* (a stack segment: from its page lo to its end) */
			lo = ((0xff + stack_adj - (slr & 0xff)) & 0xff) * 512;
			len = SZ_128K;
		} else {
			len = ((0x100 - (slr & 0xff)) & 0xff) * 512;
			if (!len)
				len = SZ_128K;
		}
		if (off < lo || off >= len)
			break;
		room += len - off;
		if (len < SZ_128K || room >= need)
			break;
		off = 0;
	}
	return room;
}

unsigned long lisa_user_room(unsigned long a)
{
	return user_room(a, ULONG_MAX);
}

/*
 * access_ok's question: size bytes there, from a? The segments looked at
 * only till they make size (not all the way to its memory's end: every
 * system call with a pointer asks, and a program's windows are several
 * 128 KB segments).
 */
bool lisa_user_ok(unsigned long a, unsigned long size)
{
	return user_room(a, size) >= size;
}

/* (the scheduler's switch_mm, and exec's activate_mm) */
void lisa_switch_mm(struct mm_struct *next)
{
	struct lisa_windows *w;
	unsigned long flags;
	int hi, old_hi;

	if (!windows_on || next == installed)
		return;
	local_irq_save(flags);
	w = next ? next->context.lisa : NULL;
	hi = w && !w->swapped ? w->hi : 0;	/* (swapped: none, swap.c) */
	if (w)
		w->last_run = jiffies;
	old_hi = hw_hi;
	if (hi)
		hw_load(0, w->seg, hi);
	if (old_hi > hi)
		hw_load(hi, NULL, old_hi - hi);
	hw_hi = hi;
	installed = next;
	local_irq_restore(flags);
}

/* an mm freed (its mappings, and their windows, went first) */
void lisa_destroy_context(struct mm_struct *mm)
{
	if (mm == installed)
		installed = NULL;	/* (hw_hi still says what's there) */
	kfree(mm->context.lisa);
	mm->context.lisa = NULL;
}

static void __init lisa_mmu_print(int ctx)
{
	char line[80];
	int seg, len = 0;

	for (seg = 0; seg < 128; seg++) {
		u32 r = lisa_mmu_get(ctx, seg), slr = r >> 16, sor = r & 0xfff;

		if (SLR_MODE(slr) == MODE_INVALID)
			continue;
		len += scnprintf(line + len, sizeof(line) - len, " %02x:%03x %03x", seg, slr, sor);
		if (len > 60) {
			pr_info("%s\n", line);
			len = 0;
		}
	}
	if (len)
		pr_info("%s\n", line);
}

/*
 * The kernel's own code, and the romfs, read-only to the kernel too: its
 * context 0 has every segment of RAM read-write as the boot ROM left it, so
 * a stray write from the kernel lands anywhere (the real Lisa's panics:
 * memory corrupted, nowhere in particular). Now one into its code, its
 * read-only data, or the romfs is a bus error at the write, which says so
 * (lisa_exception_c). A segment has one mode, so only the segments wholly
 * inside them: from 0 (the vectors, set at boot; then the code) to the end
 * of the read-only data, and the romfs's middle (its ends share segments
 * with the kernel's data and free RAM). Nothing writes there after boot:
 * no jump labels, no ftrace, no modules. lisa_kro=off: not.
 */
static bool kro_off __initdata;
static unsigned long kro_lo[2], kro_hi[2];	/* (the read-only ranges) */

static int __init lisa_kro_param(char *s)
{
	kro_off = !strcmp(s, "off");
	return 1;
}
__setup("lisa_kro=", lisa_kro_param);

bool lisa_mmu_kernel_ro(unsigned long a)
{
	return (a >= kro_lo[0] && a < kro_hi[0]) || (a >= kro_lo[1] && a < kro_hi[1]);
}

static void __init lisa_kro(void)
{
	unsigned long lo[2] = { 0, (unsigned long)__bss_stop }, hi[2] = { (unsigned long)__end_rodata, _ramstart };
	unsigned long kb = 0;
	int r, seg;

	if (kro_off)
		return;
	for (r = 0; r < 2; r++) {
		int first = DIV_ROUND_UP(lo[r], SZ_128K), end = hi[r] / SZ_128K;

		for (seg = first; seg < end && seg < RAM_SEGS; seg++) {
			u32 v = lisa_mmu_get(0, seg), slr = v >> 16;

			if (SLR_MODE(slr) != MODE_RW)
				break;
			lisa_mmu_set(0, seg, SEG(MODE_RO << 8 | (slr & 0xff), v & 0xfff));
		}
		if (seg > first) {
			kro_lo[r] = first * SZ_128K;
			kro_hi[r] = seg * SZ_128K;
			kb += (seg - first) * 128;
		}
	}
	/* (a word of the code written back as it is: refused, and read) */
	if (kro_hi[0] && (lisa_mmu_probe((volatile u16 *)(kro_hi[0] - 0x100), true) ||
			  !lisa_mmu_probe((volatile u16 *)(kro_hi[0] - 0x100), false))) {
		pr_err("Lisa MMU: the kernel's code could still be written; left read-write\n");
		for (r = 0; r < 2; r++)
			for (seg = kro_lo[r] / SZ_128K; seg < kro_hi[r] / SZ_128K; seg++) {
				u32 v = lisa_mmu_get(0, seg);

				lisa_mmu_set(0, seg, SEG(MODE_RW << 8 | ((v >> 16) & 0xff), v & 0xfff));
			}
		kro_lo[0] = kro_hi[0] = kro_lo[1] = kro_hi[1] = 0;
		return;
	}
	pr_info("Lisa MMU: read-only to the kernel too: %08lx-%08lx (its code), %08lx-%08lx (the romfs), %lu KB\n",
		kro_lo[0], kro_hi[0], kro_lo[1], kro_hi[1], kb);
}

/* lisa_mmu=off: user programs as without an MMU (context 0, everything) */
static bool lisa_mmu_off __initdata;

static int __init lisa_mmu_param(char *s)
{
	lisa_mmu_off = !strcmp(s, "off");
	return 1;
}
__setup("lisa_mmu=", lisa_mmu_param);

static int __init lisa_mmu_init(void)
{
	int seg;

	if (!lisa_mmu_code_ok()) {
		pr_err("Lisa MMU: its code at %px-%px isn't where setup mode reaches RAM\n",
		       lisa_mmu_code_start, lisa_mmu_code_end);
		return 0;
	}
	pr_info("Lisa MMU: context 0, the kernel's (segment: SLR SOR):\n");
	lisa_mmu_print(0);
	if (lisa_mmu_off) {
		pr_info("Lisa MMU: off (lisa_mmu=off): user programs in context 0\n");
		return 0;
	}
	if (!lisa_mmu_limits()) {
		pr_err("Lisa MMU: its limits aren't as expected; user programs stay in context 0\n");
		return 0;
	}
	lisa_kro();
	if (!lisa_mmu_adder()) {
		pr_err("Lisa MMU: windows don't land where they should; user programs stay in context 0\n");
		return 0;
	}

	for (seg = 0; seg < 128; seg++)
		lisa_mmu_set(1, seg, user_seg(seg));
	for (seg = 0; seg < 128; seg++) {
		if (lisa_mmu_get(1, seg) != user_seg(seg)) {
			pr_err("Lisa MMU: context 1 segment %02x reads %08x, not %08x; user programs stay in context 0\n",
			       seg, lisa_mmu_get(1, seg), user_seg(seg));
			return 0;
		}
	}
	pr_info("Lisa MMU: context 1, user programs':\n");
	lisa_mmu_print(1);
	romfs_lo = (unsigned long)__bss_stop;
	romfs_hi = _ramstart;
	lisa_user_wbase = WIN_FIRST << 17;
	lisa_mmu_use(1);
	windows_on = true;
	pr_info("Lisa MMU: user programs run in context 1: their memory through windows from %08x, the romfs %px-%08lx read-only, nothing else\n",
		WIN_FIRST << 17, __bss_stop, _ramstart);
	return 0;
}
late_initcall(lisa_mmu_init);

/* a bus error in the kernel at a window's address: what's there (ints.c) */
void lisa_mmu_explain(unsigned long addr)
{
	struct mm_struct *mm = current->mm;
	struct lisa_windows *w = mm ? mm->context.lisa : NULL;
	int seg = addr >> 17, i = seg - WIN_FIRST;

	pr_emerg("MMU: %s[%d] flags %x in_execve %d sig %d: mm %p active %p installed %p, on %d hw_hi %d\n",
		 current->comm, task_pid_nr(current), current->flags, current->in_execve,
		 fatal_signal_pending(current), mm, current->active_mm, installed,
		 windows_on, hw_hi);
	if (w && i >= 0 && i < WIN_SEGS)
		pr_emerg("MMU: its window %d: %08x, hi %d, swapped %d\n", i, w->seg[i], w->hi, w->swapped);
	if (seg < 0x80)
		pr_emerg("MMU: segment %x: ctx0 %08lx ctx1 %08lx\n", seg,
			 (unsigned long)lisa_mmu_get(0, seg), (unsigned long)lisa_mmu_get(1, seg));
}

/* asm-generic/uaccess.h's: current's memory in RAM (back from the ProFile
 * now if it was swapped out and can wait for it), or false */
bool lisa_user_back(void)
{
	struct mm_struct *mm = current->mm;
	struct lisa_windows *w = mm ? mm->context.lisa : NULL;

	if (!w || !w->swapped)
		return true;
	return lisa_swap_in_here();
}
