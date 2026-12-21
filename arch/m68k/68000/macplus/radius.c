// SPDX-License-Identifier: GPL-2.0
/*
 * Open-source driver for the Radius Accelerator 16 (Macintosh SE).
 *
 * Hardware interface reverse-engineered from the Radius SE Accelerator v1.8
 * ROM (1987):
 *   - 64 KB ROM at 0xC80000 (header 0x55AAAA55, board ID 0x52410400)
 *   - 32 KB external SRAM cache at 0x800000:
 *       write (st 0x800000)   -> enable SRAM cache
 *       read  (move.b 0x800000) -> disable SRAM cache
 *   - Hardware 68000 fallback reset at 0x880000:
 *       read  (move.b 0x880000) -> switch back to motherboard 68000 & reset
 *   - MC68020 256-byte on-chip instruction cache via CACR (movec 0x002)
 *   - Optional MC68881 FPU detected via Line-F fmove.l probe
 */
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/string.h>
#include <linux/irqflags.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>
#include <linux/delay.h>
#include <asm/radius.h>
#include <asm/traps.h>

extern e_vector *_ramvec;

bool radius_present;
bool radius_has_fpu;

static bool radius_sram_enabled;
static char radius_rom_date[16];
static char radius_rom_name[36];

static inline u32 cacr_read(void)
{
	u32 v;

	asm volatile("movec %%cacr, %0" : "=d"(v));
	return v;
}

static inline void cacr_write(u32 v)
{
	asm volatile("movec %0, %%cacr" : : "d"(v) : "memory");
}

void radius_icache_flush(void)
{
	u32 v;

	asm volatile(
		"movec %%cacr, %0\n\t"
		"ori.l #0x0008, %0\n\t"
		"movec %0, %%cacr\n\t"
		: "=&d"(v) : : "memory");
}

static void radius_sram_disable_raw(void)
{
	if (radius_present) {
		(void)*(volatile u8 *)RADIUS_CACHE_REG;
		radius_sram_enabled = false;
	}
}

/*
 * Enable the 32 KB external SRAM cache and prime every tag/data entry by
 * reading 256 KB of contiguous RAM from 0x000000 (matching Radius ROM 0x0a62).
 */
static void radius_sram_enable_prime(void)
{
	unsigned long flags;
	volatile u32 *p = (volatile u32 *)0x000000;
	int i;

	if (!radius_present)
		return;
	local_irq_save(flags);
	*(volatile u8 *)RADIUS_CACHE_REG = 0xFF;
	for (i = 0; i < 65536; i++)
		(void)p[i];
	radius_sram_enabled = true;
	local_irq_restore(flags);
}

/*
 * Suspend both 68020 I-cache and Radius 32 KB SRAM cache around timing-critical
 * IWM floppy operations (mirroring Radius ROM 0x0b8c-0x0bbe).
 */
unsigned long radius_cache_suspend(void)
{
	u32 cacr = cacr_read();
	unsigned long state = (cacr & 0xFFUL) | (radius_sram_enabled ? 0x100UL : 0);

	cacr_write(cacr & ~M68020_CACR_E);
	radius_sram_disable_raw();
	return state;
}

void radius_cache_resume(unsigned long state)
{
	if ((state & 0x100UL) && radius_present) {
		*(volatile u8 *)RADIUS_CACHE_REG = 0xFF;
		radius_sram_enabled = true;
	}
	cacr_write((u32)(state & 0xFFUL) | M68020_CACR_C);
}

void radius_prepare_reset(void)
{
	radius_sram_disable_raw();
	cacr_write(M68020_CACR_C);
}

/* Safe 32-bit read that catches a 68020 Bus Error on Vector 2. */
static noinline bool __init radius_safe_read32(unsigned long addr, u32 *out)
{
	e_vector old_berr = _ramvec[2];
	u32 val = 0;
	int ok = 0;

	asm volatile(
		"	move.l	%%sp, %%a1\n"
		"	lea	1f(%%pc), %%a0\n"
		"	move.l	%%a0, (%3)\n"
		"	move.l	(%2), %0\n"
		"	moveq	#1, %1\n"
		"	bra.s	2f\n"
		"1:	move.l	%%a1, %%sp\n"
		"	moveq	#0, %1\n"
		"2:\n"
		: "=d"(val), "=d"(ok)
		: "a"(addr), "a"(&_ramvec[2])
		: "a0", "a1", "memory", "cc");

	_ramvec[2] = old_berr;
	if (ok)
		*out = val;
	return ok != 0;
}

/* Safe MC68881 FPU probe (matching Radius ROM 0x0a90-0x0ad6). */
static noinline bool __init radius_probe_fpu(void)
{
	e_vector old_fline = _ramvec[11];
	e_vector old_proto = _ramvec[13];
	int found = 0;

	asm volatile(
		"	move.l	%%sp, %%a1\n"
		"	lea	1f(%%pc), %%a0\n"
		"	move.l	%%a0, (%1)\n"
		"	move.l	%%a0, (%2)\n"
		"	moveq	#-1, %%d0\n"
		"	.short	0xf200, 0x4000\n"	/* fmove.l %d0, %fp0 */
		"	.short	0xf201, 0x6000\n"	/* fmove.l %fp0, %d1 */
		"	addq.l	#1, %%d1\n"
		"	bne.s	1f\n"
		"	moveq	#0, %%d0\n"
		"	.short	0xf200, 0x4000\n"	/* fmove.l %d0, %fp0 */
		"	.short	0xf201, 0x6000\n"	/* fmove.l %fp0, %d1 */
		"	tst.l	%%d1\n"
		"	bne.s	1f\n"
		"	moveq	#1, %0\n"
		"	bra.s	2f\n"
		"1:	move.l	%%a1, %%sp\n"
		"	moveq	#0, %0\n"
		"2:\n"
		: "=&d"(found)
		: "a"(&_ramvec[11]), "a"(&_ramvec[13])
		: "d0", "d1", "a0", "a1", "memory", "cc");

	_ramvec[11] = old_fline;
	_ramvec[13] = old_proto;
	return found != 0;
}

static void __init copy_pstr(char *dst, size_t max, unsigned long addr)
{
	const volatile u8 *p = (const volatile u8 *)addr;
	size_t len = p[0];
	size_t i;

	if (len >= max)
		len = max - 1;
	for (i = 0; i < len; i++) {
		u8 c = p[1 + i];

		dst[i] = (c >= 0x20 && c <= 0x7e) ? (char)c : ' ';
	}
	while (len > 0 && dst[len - 1] == ' ')
		len--;
	dst[len] = '\0';
}

void __init radius_init(void)
{
	u32 magic = 0, id = 0;

	/* Probe Radius Accelerator ROM at 0xC80000 */
	if (radius_safe_read32(RADIUS_ROM_BASE, &magic) &&
	    magic == RADIUS_ROM_MAGIC &&
	    radius_safe_read32(RADIUS_ROM_BASE + 8, &id) &&
	    (id & RADIUS_ROM_ID_MASK) == RADIUS_ROM_ID_RA) {
		radius_present = true;
		{
			const volatile u8 *dp = (const volatile u8 *)(RADIUS_ROM_BASE + 0x0E);
			int i;
			for (i = 0; i < 8; i++)
				radius_rom_date[i] = (dp[i] >= 0x20 && dp[i] <= 0x7e) ? (char)dp[i] : ' ';
			radius_rom_date[8] = '\0';
		}
		copy_pstr(radius_rom_name, sizeof(radius_rom_name), RADIUS_ROM_BASE + 0x36);
		{
			char *typo = strstr(radius_rom_name, "Accellerator");
			if (typo)
				memmove(typo + 5, typo + 6, strlen(typo + 6) + 1);
		}
	}

	/* Probe optional MC68881 FPU */
	radius_has_fpu = radius_probe_fpu();
	if (radius_has_fpu)
		radius_fpu_reset();

	/* Enable 32 KB external SRAM cache (if present) and 68020 I-cache */
	if (radius_present)
		radius_sram_enable_prime();
	cacr_write(M68020_CACR_E | M68020_CACR_C);

	if (radius_present) {
		pr_info("radius: %s (ROM %s, id %08x), 32 KB SRAM cache enabled, 68020 I-cache enabled, FPU: %s\n",
			radius_rom_name[0] ? radius_rom_name : "Radius Accelerator 16",
			radius_rom_date[0] ? radius_rom_date : "unknown",
			id, radius_has_fpu ? "MC68881" : "none");
	} else {
		pr_info("radius: MC68020 active (Radius ROM not found at 0xC80000), 68020 I-cache enabled, FPU: %s\n",
			radius_has_fpu ? "MC68881" : "none");
	}
}

#ifdef CONFIG_PROC_FS
static int radius_proc_show(struct seq_file *m, void *v)
{
	u32 cacr = cacr_read();

	seq_printf(m, "Board:\t\t%s\n",
		   radius_present ? (radius_rom_name[0] ? radius_rom_name : "Radius Accelerator 16")
				  : "none (generic MC68020)");
	if (radius_present)
		seq_printf(m, "ROM date:\t%s\n", radius_rom_date);
	seq_printf(m, "CPU:\t\tMC68020\n");
	seq_printf(m, "FPU:\t\t%s\n", radius_has_fpu ? "MC68881" : "none");
	seq_printf(m, "SRAM cache:\t%s\n",
		   radius_present ? (radius_sram_enabled ? "on (32 KB)" : "off") : "n/a");
	seq_printf(m, "68020 I-cache:\t%s (CACR=0x%08x)\n",
		   (cacr & M68020_CACR_E) ? "on (256 B)" : "off", cacr);
	seq_printf(m, "BogoMIPS:\t%lu.%02lu\n",
		   (loops_per_jiffy * HZ) / 500000,
		   ((loops_per_jiffy * HZ) / 5000) % 100);
	return 0;
}

static int radius_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, radius_proc_show, NULL);
}

static ssize_t radius_proc_write(struct file *file, const char __user *ubuf,
				 size_t count, loff_t *ppos)
{
	char buf[32];
	size_t n = min(count, sizeof(buf) - 1);

	if (copy_from_user(buf, ubuf, n))
		return -EFAULT;
	buf[n] = '\0';

	if (!strncmp(buf, "sram=1", 6)) {
		if (!radius_present)
			return -ENODEV;
		radius_sram_enable_prime();
	} else if (!strncmp(buf, "sram=0", 6)) {
		if (!radius_present)
			return -ENODEV;
		radius_sram_disable_raw();
	} else if (!strncmp(buf, "icache=1", 8)) {
		cacr_write(M68020_CACR_E | M68020_CACR_C);
	} else if (!strncmp(buf, "icache=0", 8)) {
		cacr_write(M68020_CACR_C);
	} else if (!strncmp(buf, "flush", 5)) {
		radius_icache_flush();
		if (radius_present && radius_sram_enabled)
			radius_sram_enable_prime();
	} else if (!strncmp(buf, "fallback68000", 13)) {
		if (!radius_present)
			return -ENODEV;
		local_irq_disable();
		radius_prepare_reset();
		(void)*(volatile u8 *)RADIUS_FALLBACK_REG;
		for (;;)
			;
	} else {
		return -EINVAL;
	}
	return count;
}

static const struct proc_ops radius_proc_ops = {
	.proc_open	= radius_proc_open,
	.proc_read	= seq_read,
	.proc_write	= radius_proc_write,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

static int __init radius_proc_init(void)
{
	proc_create("radius", 0644, NULL, &radius_proc_ops);
	return 0;
}
late_initcall(radius_proc_init);
#endif /* CONFIG_PROC_FS */
