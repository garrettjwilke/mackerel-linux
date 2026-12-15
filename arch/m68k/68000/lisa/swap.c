// SPDX-License-Identifier: GPL-2.0
/*
 * Swap on the Lisa: whole processes to the ProFile, as Unix did before
 * paging (the 68000 can't restart an instruction after a bus error, so
 * there's no faulting a page in: a process is all in, or waits).
 *
 * The MMU's windows (mmu.c) make it possible: a process sees its memory only
 * at its windows' addresses, so its memory can go, and come back somewhere
 * else in RAM, without its knowing.
 *
 *  - out (lisa_swap_out_one), when do_mmap_private finds no memory (an exec,
 *    a malloc): the process least recently run whose tasks all sleep (not
 *    init, not one in exec), its private copies written to slots of the
 *    swap area (profile.c: the end of the ProFile, 4 KB slots) and their
 *    pages freed; its windows taken out of the MMU, and its tasks told
 *    (TIF_NOTIFY_RESUME) to come back before they return to user mode.
 *  - in (swap_in), in the process itself: before it returns to user mode
 *    (lisa_swap_in_return, from do_notify_resume), or when the kernel first
 *    reaches for its memory (access_ok: lisa_user_room in mmu.c): new pages
 *    (another process out for them, if need be), the slots read back, the
 *    windows set where they were.
 *
 * Every access to a process's memory by the kernel goes through access_ok,
 * which waits for the process to be back -- except code that reaches it
 * without (binfmt_flat's GOT loop: no process in exec goes out) or with the
 * __get_user/__put_user that follow an access_ok (a process doesn't sleep
 * in between, so it doesn't go out in between). ps reads a swapped
 * process's command line from the ProFile (lisa_swap_read).
 *
 * Locking: nommu_region_sem (for writing) around the regions' going and
 * coming; each process's swap_lock around its own, taken only with
 * trylock by another process (out), so no two wait on each other.
 */
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/mm.h>
#include <linux/sched.h>
#include <linux/sched/signal.h>
#include <linux/sched/mm.h>
#include <linux/sched/task.h>
#include <linux/delay.h>
#include <linux/uaccess.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/ctype.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <asm/lisa_mmu.h>
#include "windows.h"

int lisa_pf_swap_io(unsigned int slot, void *page, bool write);
int lisa_pf_swap_read(unsigned int slot, unsigned int off, void *buf, unsigned int len);
extern struct rw_semaphore nommu_region_sem;

#define SWAP_MAX	256		/* 1 MB */
static DECLARE_BITMAP(slot_map, SWAP_MAX);
static unsigned int nslots;
static unsigned long outs, ins, compactions, moved_kb;
/* (pages written out, pages that went out with their copy kept from before,
 * pages read back; ms spent going out, coming back) */
static unsigned long pg_written, pg_kept, pg_read, ms_out, ms_in;

/*
 * A read-only region (an app's code, taken from its copy: mm/nommu.c)
 * keeps its slots when it comes back, its copy there still good: the next
 * time it goes out, nothing's written -- its pages just freed. Code is the
 * bulk of an app (Calculator's 25 KB of 37), and going out happens far more
 * than coming back. lisa_keep=0 on the command line: not (to compare).
 */
static bool keep_code = true;

static int __init lisa_keep_setup(char *s)
{
	keep_code = *s != '0';
	return 1;
}
__setup("lisa_keep=", lisa_keep_setup);

/*
 * /proc/lisaswap: KB out on the ProFile, KB there, processes out, in; runs
 * made by compaction, KB it moved; mappings put in two runs (mm/nommu.c);
 * KB written out, KB that went out with their copy kept (none written), KB
 * read back; ms going out, coming back
 */
extern unsigned long lisa_splits;

static int lisaswap_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%u %u %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu\n",
		   bitmap_weight(slot_map, nslots) * 4, nslots * 4, outs, ins, compactions,
		   moved_kb, lisa_splits, pg_written * 4, pg_kept * 4, pg_read * 4, ms_out, ms_in);
	return 0;
}

/* profile.c, once it knows the disk */
void lisa_swap_init(unsigned int slots)
{
	nslots = min(slots, (unsigned int)SWAP_MAX);
	pr_info("swap: %u KB on the ProFile\n", nslots * 4);
}

static int lisamap_show(struct seq_file *m, void *v);

/* the last few allocations that failed, for /proc/lisamap: what, how
 * much, whose, and the free pages then */
static struct { const char *what; unsigned long len, free; char comm[16]; } fails[16];
static unsigned int nfails;

void lisa_note(const char *what, unsigned long len)
{
	int i = nfails++ % ARRAY_SIZE(fails);

	fails[i].what = what;
	fails[i].len = len;
	fails[i].free = global_zone_page_state(NR_FREE_PAGES);
	get_task_comm(fails[i].comm, current);
}

/* (with no swap area too: compaction needs none) */
static int __init lisaswap_proc(void)
{
	proc_create_single("lisaswap", 0444, NULL, lisaswap_show);
	proc_create_single("lisamap", 0444, NULL, lisamap_show);
	return 0;
}

static int slots_get(int n)
{
	unsigned long first = bitmap_find_next_zero_area(slot_map, nslots, 0, n, 0);

	if (first >= nslots)
		return -1;
	bitmap_set(slot_map, first, n);
	return first;
}

static void slots_put(int first, int n)
{
	bitmap_clear(slot_map, first, n);
}

static int region_pages(struct vm_region *r)
{
	return (r->vm_top - r->vm_start) >> PAGE_SHIFT;
}

/* a resident region's kept slots freed: it's gone, or written to
 * (nommu_region_sem held for writing if locked) */
void lisa_swap_forget(struct vm_region *r, bool locked)
{
	if (!locked)
		down_write(&nommu_region_sem);
	if (r->lisa_kept) {
		slots_put(r->lisa_kept - 1, r->lisa_kept_n);
		r->lisa_kept = r->lisa_kept_n = 0;
	}
	if (!locked)
		up_write(&nommu_region_sem);
}

void lisa_swap_drop(struct vm_region *r)
{
	slots_put(r->lisa_slot - 1, r->vm_top >> PAGE_SHIFT);	/* (from 0) */
	r->lisa_slot = 0;
}

int lisa_swap_read(struct vm_region *r, unsigned long off, void *buf, int len)
{
	while (len > 0) {
		unsigned int n = min_t(unsigned int, len, PAGE_SIZE - (off & ~PAGE_MASK));
		int err = lisa_pf_swap_read(r->lisa_slot - 1 + (off >> PAGE_SHIFT),
					    off & ~PAGE_MASK, buf, n);

		if (err)
			return err;
		buf += n;
		off += n;
		len -= n;
	}
	return 0;
}

static bool is_windowed(struct vm_area_struct *vma)
{
	return vma->vm_flags & VM_MAPPED_COPY && vma->vm_region;
}

/* where the region's memory is now, as the vma's window shows it */
static unsigned long vma_phys(struct vm_area_struct *vma)
{
	struct vm_region *r = vma->vm_region;

	return r->vm_start + ((vma->vm_pgoff - r->vm_pgoff) << PAGE_SHIFT);
}

/* no task of mm running or about to (nor in exec, nor exiting) */
static bool all_asleep(struct mm_struct *mm)
{
	struct task_struct *g, *t;

	for_each_process_thread(g, t) {
		if (t->mm != mm)
			continue;
		if (task_is_running(t) || t->on_rq || t->in_execve ||
		    (t->flags & PF_EXITING) || t->pid == 1)
			return false;
	}
	return true;
}

/*
 * For compaction: the same, but current may be one of them -- the process
 * asking, its memory moved too (it's in the kernel, in mmap or ftruncate,
 * with no copy to or from its memory under way, and it sees its memory
 * only through its windows, which are set again at once). Not in exec
 * (binfmt_flat reaches the new program's memory directly) nor exiting.
 */
static bool quiet_but_current(struct mm_struct *mm)
{
	struct task_struct *g, *t;

	for_each_process_thread(g, t) {
		if (t->mm != mm)
			continue;
		if (t == current) {
			if (t->in_execve || (t->flags & PF_EXITING) || t->pid == 1)
				return false;
			continue;
		}
		if (task_is_running(t) || t->on_rq || t->in_execve ||
		    (t->flags & PF_EXITING) || t->pid == 1)
			return false;
	}
	return true;
}

static void tell_tasks(struct mm_struct *mm)
{
	struct task_struct *g, *t;

	rcu_read_lock();
	for_each_process_thread(g, t)
		if (t->mm == mm)
			set_tsk_thread_flag(t, TIF_NOTIFY_RESUME);
	rcu_read_unlock();
}

/* mm's private copies to the ProFile; nommu_region_sem held for writing */
static unsigned long swap_out_mm(struct mm_struct *mm)
{
	struct lisa_windows *w = mm->context.lisa;
	struct vm_area_struct *vma;
	unsigned long freed = 0;
	u64 t0;
	VMA_ITERATOR(vmi, mm, 0);

	if (!mutex_trylock(&w->swap_lock))
		return 0;
	if (!down_write_trylock(&mm->mmap_lock)) {	/* (no one in mmap) */
		mutex_unlock(&w->swap_lock);
		return 0;
	}
	for_each_vma(vmi, vma)
		if (is_windowed(vma) && vma->vm_region->vm_usage != 1)
			goto out;	/* (shared with another: not this one) */

	/* from now its memory isn't to be touched: its windows out of the MMU,
	 * its accesses wait for swap_lock */
	w->swapped = true;
	lisa_windows_hide(mm);
	tell_tasks(mm);

	t0 = ktime_get_ns();
	vma_iter_set(&vmi, 0);
	for_each_vma(vmi, vma) {
		struct vm_region *r = vma->vm_region;
		int n, first, i;

		if (!is_windowed(vma) || r->lisa_slot)
			continue;
		n = region_pages(r);
		if (r->lisa_kept && (r->lisa_kept_n != n || (vma->vm_flags & VM_WRITE)))
			lisa_swap_forget(r, true);	/* (not as it was: written again) */
		if (r->lisa_kept) {		/* (its copy there still: nothing to write) */
			first = r->lisa_kept - 1;
			r->lisa_kept = r->lisa_kept_n = 0;
			pg_kept += n;
		} else {
			first = slots_get(n);
			if (first < 0)
				break;		/* the swap area is full: the rest stays */
			for (i = 0; i < n; i++)	/* (its pages: maybe two runs) */
				if (lisa_pf_swap_io(first + i,
						    (void *)lisa_region_phys(r, i * PAGE_SIZE), true))
					break;
			if (i < n) {
				slots_put(first, n);
				break;
			}
			pg_written += n;
		}
		nommu_region_release(r);
		r->lisa_slot = first + 1;
		freed += n;
	}
	ms_out += div_u64(ktime_get_ns() - t0, NSEC_PER_MSEC);
	if (freed) {
		outs++;
		pr_info("swap: out %lu KB of a process (%lu out, %lu in so far)\n",
			freed * 4, outs, ins);
	} else {
		w->swapped = false;	/* nothing went: as it was */
		lisa_windows_show(mm);
	}
out:
	up_write(&mm->mmap_lock);
	mutex_unlock(&w->swap_lock);
	return freed;
}

bool lisa_swap_out_one(struct mm_struct *except)
{
	struct mm_struct *tried[8];
	int ntried = 0, i;

	if (!nslots)
		return false;
	/*
	 * The least recently run that can go; if it can't (a lock taken, a
	 * region shared), the next. A process that asked to stay in (its
	 * oom_score_adj below 0: the desktop, which every app draws through)
	 * never goes: out, it was wanted back at once by the app that pushed
	 * it out, and with no room for it then, killed (the real Lisa's
	 * desktop, as a paint program opened). The allocation fails instead.
	 */
	int keep = 1;

	while (ntried < (int)ARRAY_SIZE(tried)) {
		struct task_struct *p;
		struct mm_struct *best = NULL;
		unsigned long freed;

		rcu_read_lock();
		for_each_process(p) {
			struct mm_struct *mm = p->mm;
			struct lisa_windows *w = mm ? mm->context.lisa : NULL;

			if (!w || w->swapped || mm == except || mm == current->mm ||
			    (p->flags & PF_KTHREAD))
				continue;
			for (i = 0; i < ntried && tried[i] != mm; i++)
				;
			if (i < ntried || !all_asleep(mm) ||
			    (keep && p->signal->oom_score_adj < 0))
				continue;
			if (!best || time_before(w->last_run, best->context.lisa->last_run))
				best = mm;
		}
		if (best)
			mmgrab(best);
		rcu_read_unlock();

		if (!best)
			break;
		freed = swap_out_mm(best);
		mmdrop(best);
		if (freed)
			return true;
		tried[ntried++] = best;	/* (compared, not used: no reference) */
	}
	lisa_note("swap", ntried);
	pr_warn_ratelimited("swap: nothing could go out (%d tried)\n", ntried);
	return false;
}

/*
 * The kernel's own allocations (the page cache, slab, a stack), short of
 * memory, come here before the out-of-memory killer (mm/page_alloc.c): a
 * sleeping process out, as for a program's memory -- not killed, as
 * Calculator was while the RAM disk took a copy of NugEdit. Only where the
 * caller may wait for the ProFile (GFP_KERNEL), isn't reclaiming already,
 * and nommu_region_sem is free (the caller may hold it: then no).
 */
bool lisa_swap_for_kernel(gfp_t gfp)
{
	const gfp_t want = __GFP_DIRECT_RECLAIM | __GFP_IO | __GFP_FS;
	unsigned int flags;
	bool ok;

	if ((gfp & want) != want || (current->flags & PF_MEMALLOC) || !nslots ||
	    !down_write_trylock(&nommu_region_sem))
		return false;
	flags = memalloc_noreclaim_save();	/* (no coming back here meanwhile) */
	ok = lisa_swap_out_one(current->mm);
	memalloc_noreclaim_restore(flags);
	up_write(&nommu_region_sem);
	return ok;
}

/*
 * Compaction: a run of n free pages made by moving other processes' memory
 * out of the way, into free pages elsewhere -- what the windows allow (a
 * process sees its memory only through them, so it can be anywhere), in
 * RAM, much quicker than swapping. Memory is often free enough but in
 * pieces: the kernel's own pages (slab, the page cache, the RAM disk's
 * files) among the processes'.
 *
 * What can move: the private copies (is_windowed) of the processes that
 * could go to the ProFile (asleep, not init, not in exec), and the asking
 * process's own (quiet_but_current: its copy of an app, made by pfs, found
 * no room with pfs's own pages in the middle of what was free), each used
 * by one process, none of their pages held by anyone else. (Not the asking
 * process's when it holds its mmap_lock: in mmap, the trylock fails.) Of the ranges of n pages with nothing else in them (free, or
 * memory that can move), the one with the least to move; its free pages
 * taken first (so nothing moves into it), then what's in it moved out and
 * its pages kept.
 *
 * With nommu_region_sem held for writing (as for swapping out), each
 * process's swap_lock and mmap_lock taken with trylock; and no sleeping
 * from the check that its tasks all sleep to its windows being set again,
 * so none of them runs while its memory moves (the kernel isn't
 * preemptive; preempt_disable says so).
 */
enum { CM_FIXED, CM_FREE, CM_MOVE, CM_OURS };
#define CM_PAGES	1024		/* 4 MB */
#define CM_MMS		16
static u8 cmap[CM_PAGES];

static bool region_movable(struct vm_region *r)
{
	unsigned long a;

	if (r->vm_usage != 1 || r->lisa_slot || r->vm_top <= r->vm_start ||
	    r->lisa_split)	/* (in two runs: stays; it can go out) */
		return false;
	for (a = r->vm_start; a < r->vm_top; a += PAGE_SIZE)
		if (page_count(virt_to_page((void *)a)) != 1)
			return false;
	return true;
}

static void cm_mark(unsigned long start, struct vm_region *r, u8 mark)
{
	unsigned long pfn = page_to_pfn(virt_to_page((void *)r->vm_start)) - start;
	int i;

	for (i = 0; i < region_pages(r); i++)
		cmap[pfn + i] = mark;
}

static void *compact_run(unsigned long n, struct mm_struct *except)
{
	struct mm_struct *mms[CM_MMS];
	int nmm = 0, i;
	unsigned long start, npages, pfn, first, best = ULONG_MAX, best_move = ULONG_MAX;
	unsigned long fixed = 0, move = 0, nfree = 0, need = 0, kb = 0;
	struct task_struct *p;
	struct vm_area_struct *vma;
	void *got = NULL;

	npages = lisa_pages(&start);
	/* (short of free pages, not of a run of them: only swap helps) */
	if (!npages || npages > CM_PAGES || n > npages || !lisa_room_for(n)) {
		lisa_note("compact: no room", n);
		return NULL;
	}

	rcu_read_lock();
	for_each_process(p) {
		struct mm_struct *mm = p->mm;
		struct lisa_windows *w = mm ? mm->context.lisa : NULL;

		if (!w || w->swapped || (mm == except && mm != current->mm) ||
		    (p->flags & PF_KTHREAD) || nmm == CM_MMS)
			continue;
		for (i = 0; i < nmm && mms[i] != mm; i++)
			;
		if (i == nmm) {
			mmgrab(mm);
			mms[nmm++] = mm;
		}
	}
	rcu_read_unlock();
	for (i = 0; i < nmm; i++) {
		struct lisa_windows *w = mms[i]->context.lisa;

		if (mutex_trylock(&w->swap_lock)) {
			if (down_write_trylock(&mms[i]->mmap_lock))
				continue;
			mutex_unlock(&w->swap_lock);
		}
		mmdrop(mms[i]);
		mms[i--] = mms[--nmm];
	}

	preempt_disable();
	/* from here on, until the windows are set, none of them can run */
	memset(cmap, CM_FIXED, npages);
	rcu_read_lock();
	for (i = 0; i < nmm; i++) {
		VMA_ITERATOR(vmi, mms[i], 0);

		if (mms[i]->context.lisa->swapped || !quiet_but_current(mms[i]))
			continue;
		for_each_vma(vmi, vma)
			if (is_windowed(vma) && region_movable(vma->vm_region))
				cm_mark(start, vma->vm_region, CM_MOVE);
	}
	rcu_read_unlock();
	lisa_free_map(cmap, CM_FREE);

	/* the range of n with nothing fixed in it, and the least to move */
	for (pfn = 0; pfn < npages; pfn++) {
		nfree += cmap[pfn] == CM_FREE;
		fixed += cmap[pfn] == CM_FIXED;
		move += cmap[pfn] == CM_MOVE;
		if (pfn >= n) {
			fixed -= cmap[pfn - n] == CM_FIXED;
			move -= cmap[pfn - n] == CM_MOVE;
		}
		if (pfn + 1 >= n && !fixed && move < best_move) {
			best = pfn + 1 - n;
			best_move = move;
		}
	}
	if (best == ULONG_MAX || !best_move) {
		lisa_note(best == ULONG_MAX ? "compact: no range" : "compact: nothing to move", n);
		goto out;
	}
	first = best;

	/* what must move (whole regions, some reaching outside the range)
	 * must fit in what's free outside it */
	for (i = 0; i < nmm; i++) {
		VMA_ITERATOR(vmi, mms[i], 0);

		for_each_vma(vmi, vma) {
			struct vm_region *r = vma->vm_region;
			unsigned long rp;

			if (!is_windowed(vma))
				continue;
			rp = page_to_pfn(virt_to_page((void *)r->vm_start)) - start;
			if (cmap[rp] == CM_MOVE && rp < first + n && rp + region_pages(r) > first)
				need += region_pages(r);
		}
	}
	for (pfn = first; pfn < first + n; pfn++)
		nfree -= cmap[pfn] == CM_FREE;
	if (need > nfree || !lisa_take_free(start + first, n, cmap, CM_OURS)) {
		lisa_note(need > nfree ? "compact: no room to move to" : "compact: take", need);
		goto out;
	}

	for (i = 0; i < nmm; i++) {
		struct mm_struct *mm = mms[i];
		VMA_ITERATOR(vmi, mm, 0);

		for_each_vma(vmi, vma) {
			struct vm_region *r = vma->vm_region;
			unsigned long rp, old, k;
			int np;
			void *to;

			if (!is_windowed(vma))
				continue;
			rp = page_to_pfn(virt_to_page((void *)r->vm_start)) - start;
			np = region_pages(r);
			if (cmap[rp] != CM_MOVE || rp >= first + n || rp + np <= first)
				continue;
			to = alloc_pages_run(np);
			if (!to)
				goto check;
			old = r->vm_start;
			memcpy(to, (void *)old, np << PAGE_SHIFT);
			nommu_region_move(r, (unsigned long)to);
			lisa_window_set(mm, vma->vm_start, vma_phys(vma), 0, 0,
					vma->vm_end - vma->vm_start, vma->vm_flags & VM_WRITE);
			for (k = 0; k < np; k++, rp++) {
				if (rp >= first && rp < first + n)
					cmap[rp] = CM_OURS;
				else {
					cmap[rp] = CM_FREE;
					__free_page(virt_to_page((void *)(old + k * PAGE_SIZE)));
				}
			}
			kb += np * (PAGE_SIZE >> 10);
		}
	}
check:
	for (pfn = first; pfn < first + n && cmap[pfn] == CM_OURS; pfn++)
		;
	if (pfn == first + n) {
		got = page_address(pfn_to_page(start + first));
		compactions++;
		moved_kb += kb;
	} else {
		lisa_note("compact: a move", n);
		/* (something didn't move: what we have of the range back) */
		for (pfn = first; pfn < first + n; pfn++)
			if (cmap[pfn] == CM_OURS)
				__free_page(pfn_to_page(start + pfn));
	}
out:
	preempt_enable();
	for (i = 0; i < nmm; i++) {
		up_write(&mms[i]->mmap_lock);
		mutex_unlock(&mms[i]->context.lisa->swap_lock);
		mmdrop(mms[i]);
	}
	if (got)
		pr_info("compact: %lu KB in a row, %lu KB moved for it\n", n * (PAGE_SIZE >> 10), kb);
	return got;
}

/*
 * /proc/lisamap: each page of RAM, 64 a line after its address: '.' free,
 * '#' slab, '=' a file's (the RAM disk's, the page cache), '+' the kernel's
 * otherwise (stacks, ...); a process's memory the first letter of its
 * name, lower case if compaction could move it now, upper case if not.
 * What keeps memory in pieces, at a glance.
 */
static int lisamap_show(struct seq_file *m, void *v)
{
	unsigned long start, npages = lisa_pages(&start), pfn, off;
	struct task_struct *p;
	struct vm_area_struct *vma;
	u8 *map;

	if (!npages)
		return 0;
	map = kmalloc(npages, GFP_KERNEL);
	if (!map)
		return -ENOMEM;
	for (pfn = 0; pfn < npages; pfn++) {
		struct page *pg = pfn_to_page(start + pfn);

		map[pfn] = PageSlab(pg) ? '#' : pg->mapping && !PageAnon(pg) ? '=' : '+';
	}
	lisa_free_map(map, '.');
	rcu_read_lock();
	for_each_process(p) {
		struct mm_struct *mm = p->mm;
		bool asleep;
		char c;

		if (!mm || (p->flags & PF_KTHREAD) || !mmap_read_trylock(mm))
			continue;
		asleep = mm->context.lisa && !mm->context.lisa->swapped && all_asleep(mm);
		c = p->comm[0] == '.' && p->comm[1] ? p->comm[1] : p->comm[0];
		{
			VMA_ITERATOR(vmi, mm, 0);

			for_each_vma(vmi, vma) {
				struct vm_region *r = vma->vm_region;
				bool mv;

				if (!is_windowed(vma) || r->lisa_slot)
					continue;
				mv = asleep && region_movable(r) && mm != current->mm;
				for (off = 0; off < r->vm_top - r->vm_start; off += PAGE_SIZE) {
					pfn = (lisa_region_phys(r, off) >> PAGE_SHIFT) - start;
					if (pfn < npages)
						map[pfn] = mv ? tolower(c) : toupper(c);
				}
			}
		}
		mmap_read_unlock(mm);
	}
	rcu_read_unlock();
	for (pfn = nfails > ARRAY_SIZE(fails) ? nfails - ARRAY_SIZE(fails) : 0; pfn < nfails; pfn++) {
		int i = pfn % ARRAY_SIZE(fails);

		seq_printf(m, "note: %s %lu by %s, %lu pages free\n", fails[i].what,
			   fails[i].len, fails[i].comm, fails[i].free);
	}
	for (pfn = 0; pfn < npages; pfn += 64) {
		seq_printf(m, "%06lx ", (start + pfn) << PAGE_SHIFT);
		seq_write(m, map + pfn, min(64UL, npages - pfn));
		seq_putc(m, '\n');
	}
	kfree(map);
	return 0;
}

void *lisa_get_run(unsigned long n, struct mm_struct *except)
{
	void *p = alloc_pages_run(n);

	while (!p) {
		p = compact_run(n, except);
		if (p || !lisa_swap_out_one(except))
			break;
		p = alloc_pages_run(n);
	}
	return p;
}

/* current's memory back: from its own context, which may sleep */
static bool swap_in(void)
{
	struct mm_struct *mm = current->mm;
	struct lisa_windows *w = mm->context.lisa;
	struct vm_area_struct *vma;
	int tries = 0;
	u64 t0 = ktime_get_ns();
	VMA_ITERATOR(vmi, mm, 0);

	mutex_lock(&w->swap_lock);
again:
	if (!w->swapped) {
		mutex_unlock(&w->swap_lock);
		return true;
	}
	down_write(&nommu_region_sem);
	vma_iter_set(&vmi, 0);
	for_each_vma(vmi, vma) {
		struct vm_region *r = vma->vm_region;
		unsigned long size, base;
		int n, i;

		if (!is_windowed(vma) || !r->lisa_slot)
			continue;
		size = r->vm_top;		/* (from 0, while out) */
		n = size >> PAGE_SHIFT;
		/*
		 * One run; or, where its window starts partway into a segment
		 * (it was in two), two again, the first filling that segment's
		 * top as before; else one made by moving or swapping others.
		 */
		{
			unsigned long off = vma->vm_start & (SZ_128K - 1);

			base = (unsigned long)lisa_take_runs(n, off ? (SZ_128K - off) >> PAGE_SHIFT : 0,
							     off != 0, r);
		}
		if (!base) {
			r->lisa_split = r->lisa_phys2 = 0;
			base = (unsigned long)lisa_get_run(n, mm);
		}
		if (!base)
			goto wait;
		for (i = 0; i < n; i++) {
			unsigned long o = i * PAGE_SIZE;
			void *pg = (void *)(r->lisa_split && o >= r->lisa_split ?
					    r->lisa_phys2 + o - r->lisa_split : base + o);

			if (lisa_pf_swap_io(r->lisa_slot - 1 + i, pg, false))
				break;
		}
		if (i < n) {
			for (i = 0; i < n; i++) {
				unsigned long o = i * PAGE_SIZE;

				__free_page(virt_to_page((void *)(r->lisa_split && o >= r->lisa_split ?
						r->lisa_phys2 + o - r->lisa_split : base + o)));
			}
			r->lisa_split = r->lisa_phys2 = 0;
			goto wait;
		}
		pg_read += n;
		if (keep_code && !(vma->vm_flags & VM_WRITE)) {
			r->lisa_kept = r->lisa_slot;	/* (read-only: the copy kept) */
			r->lisa_kept_n = n;
		} else
			slots_put(r->lisa_slot - 1, n);
		r->lisa_slot = 0;
		nommu_region_place(r, base);
	}
	up_write(&nommu_region_sem);

	/* the windows where they were, onto where it is now */
	vma_iter_set(&vmi, 0);
	for_each_vma(vmi, vma)
		if (is_windowed(vma))
			lisa_window_set(mm, vma->vm_start, vma_phys(vma),
					vma->vm_region->lisa_split, vma->vm_region->lisa_phys2,
					vma->vm_end - vma->vm_start,
					vma->vm_flags & VM_WRITE);
	w->swapped = false;
	lisa_windows_show(mm);
	ins++;
	ms_in += div_u64(ktime_get_ns() - t0, NSEC_PER_MSEC);
	mutex_unlock(&w->swap_lock);
	return true;

wait:
	/* no room, nor anyone to make it: wait a little, then (some 20 s
	 * later) give up -- the process can't run without its memory */
	up_write(&nommu_region_sem);
	if (++tries < 40 && !fatal_signal_pending(current)) {
		mutex_unlock(&w->swap_lock);
		msleep(500);
		mutex_lock(&w->swap_lock);
		goto again;
	}
	mutex_unlock(&w->swap_lock);
	pr_err("swap: no room to bring %s[%d] back: killed\n",
	       current->comm, task_pid_nr(current));
	force_sig(SIGKILL);
	return false;
}

/* access_ok's: can the caller wait for the ProFile? */
bool lisa_swap_in_here(void)
{
	if (irqs_disabled() || pagefault_disabled() || fatal_signal_pending(current))
		return false;
	return swap_in();
}

void lisa_swap_in_return(void)
{
	struct mm_struct *mm = current->mm;
	struct lisa_windows *w = mm ? mm->context.lisa : NULL;

	if (w && w->swapped && !fatal_signal_pending(current))
		swap_in();
}

late_initcall(lisaswap_proc);
