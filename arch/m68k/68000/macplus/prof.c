// SPDX-License-Identifier: GPL-2.0
/*
 * Sampling profiler for the Mac Plus (CONFIG_MACPLUS_PROF, a debugging aid):
 * the VIA timer tick and the VBL record the interrupted PC, the process and
 * its code start. "echo 1 > /proc/pcprof" clears and starts, "echo 0" stops,
 * "echo 2" starts again without clearing (to profile only chosen moments),
 * reading it lists the samples: "pid comm u|k pc offset sysno" (offset = pc
 * minus the process's code start, for user samples; sysno = the system call
 * under way, for kernel samples, -1 if none).
 */
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/sched.h>
#include <linux/mm_types.h>
#include <linux/uaccess.h>
#include <asm/irq_regs.h>
#include <asm/processor.h>
#include <asm/macplus.h>

#define NPROF	3072

static struct {
	unsigned long pc, base;
	long sysno;		/* the system call under way, or -1 */
	pid_t pid;
	char comm[8];
	bool user;
} prof[NPROF];
static unsigned int prof_n;
static bool prof_on;

void macplus_prof_sample(void)
{
	struct pt_regs *r = get_irq_regs();
	unsigned int n = prof_n;

	if (!prof_on || !r || n >= NPROF)
		return;
	prof[n].pc = r->pc;
	prof[n].user = !(r->sr & 0x2000);
	prof[n].pid = task_pid_nr(current);
	prof[n].base = current->mm ? current->mm->start_code : 0;
	prof[n].sysno = current->mm ? task_pt_regs(current)->orig_d0 : -1;
	memcpy(prof[n].comm, current->comm, sizeof(prof[n].comm));
	prof_n = n + 1;
}

static void *prof_start(struct seq_file *m, loff_t *pos)
{
	return *pos < prof_n ? (void *)(unsigned long)(*pos + 1) : NULL;
}

static void *prof_next(struct seq_file *m, void *v, loff_t *pos)
{
	++*pos;
	return prof_start(m, pos);
}

static void prof_stop(struct seq_file *m, void *v)
{
}

static int prof_show(struct seq_file *m, void *v)
{
	unsigned int i = (unsigned long)v - 1;

	seq_printf(m, "%d %.8s %c %08lx %lx %ld\n", prof[i].pid, prof[i].comm,
		   prof[i].user ? 'u' : 'k', prof[i].pc,
		   prof[i].user ? prof[i].pc - prof[i].base : 0,
		   prof[i].user ? -1 : prof[i].sysno);
	return 0;
}

static const struct seq_operations prof_seq_ops = {
	.start	= prof_start,
	.next	= prof_next,
	.stop	= prof_stop,
	.show	= prof_show,
};

static int prof_open(struct inode *inode, struct file *file)
{
	return seq_open(file, &prof_seq_ops);
}

static ssize_t prof_write(struct file *file, const char __user *buf,
			  size_t len, loff_t *pos)
{
	char c;

	if (len && !get_user(c, buf)) {
		prof_on = false;
		if (c == '1')
			prof_n = 0;
		if (c == '1' || c == '2')
			prof_on = true;
	}
	return len;
}

static const struct proc_ops prof_ops = {
	.proc_open	= prof_open,
	.proc_read	= seq_read,
	.proc_lseek	= seq_lseek,
	.proc_release	= seq_release,
	.proc_write	= prof_write,
};

static int __init macplus_prof_init(void)
{
	proc_create("pcprof", 0644, NULL, &prof_ops);
	return 0;
}
device_initcall(macplus_prof_init);
