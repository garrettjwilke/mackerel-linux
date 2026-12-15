/* SPDX-License-Identifier: GPL-2.0 */
/*
 * flat.h -- uClinux flat-format executables
 */

#ifndef __M68KNOMMU_FLAT_H__
#define __M68KNOMMU_FLAT_H__

#include <linux/uaccess.h>
#include <linux/unaligned.h>

/*
 * Relocated pointers, read and written in place: bFLT is only used without
 * an MMU, where user memory is plain memory. (The generic versions call
 * copy_from_user/copy_to_user, two memcpy calls per relocation, on CPUs
 * without efficient unaligned access such as the 68000; get_unaligned
 * reads an even address directly there: vdso/unaligned.h.)
 */
static inline int flat_get_addr_from_rp(u32 __user *rp, u32 relval, u32 flags,
		u32 *addr)
{
	*addr = get_unaligned((__force u32 *)rp);
	return 0;
}

static inline int flat_put_addr_at_rp(u32 __user *rp, u32 addr, u32 rel)
{
	put_unaligned(addr, (__force u32 *)rp);
	return 0;
}

#define FLAT_PLAT_INIT(regs) \
	do { \
		if (current->mm) \
			(regs)->d5 = current->mm->start_data; \
	} while (0)

#endif /* __M68KNOMMU_FLAT_H__ */
