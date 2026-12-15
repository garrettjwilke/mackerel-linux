// SPDX-License-Identifier: GPL-2.0
/*
 * Timer tick function for architectures that lack generic clockevents,
 * consolidated here from m68k/ia64/parisc/arm.
 */

#include <linux/irq.h>
#include <linux/profile.h>
#include <linux/timekeeper_internal.h>

#include "tick-internal.h"

/**
 * legacy_timer_tick() - advances the timekeeping infrastructure
 * @ticks:	number of ticks, that have elapsed since the last call.
 *
 * This is used by platforms that have not been converted to
 * generic clockevents.
 *
 * If 'ticks' is zero, the CPU is not handling timekeeping, so
 * only perform process accounting and profiling.
 *
 * Must be called with interrupts disabled.
 */
/*
 * The Mac Plus: the wall time brought up to date every 4th tick, not each
 * -- on a 68000 (no 32-bit multiply or divide) its 64-bit arithmetic was
 * 4% of the machine at 25 a second; it costs much the same for 4 ticks as
 * for 1. Reading the clock adds what's passed since (from jiffies), so it
 * keeps its time; only the coarse clocks (file times) lag, by 160 ms.
 */
#ifdef CONFIG_MACPLUS
#define WALL_EVERY	4
#else
#define WALL_EVERY	1
#endif

void legacy_timer_tick(unsigned long ticks)
{
	static unsigned long wall_due;

	if (ticks) {
		raw_spin_lock(&jiffies_lock);
		write_seqcount_begin(&jiffies_seq);
		do_timer(ticks);
		write_seqcount_end(&jiffies_seq);
		raw_spin_unlock(&jiffies_lock);
		wall_due += ticks;
		if (wall_due >= WALL_EVERY) {
			wall_due = 0;
			update_wall_time();
		}
	}
	update_process_times(user_mode(get_irq_regs()));
	profile_tick(CPU_PROFILING);
}
