/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __VDSO_UNALIGNED_H
#define __VDSO_UNALIGNED_H

#include <linux/compiler_types.h>

#ifdef CONFIG_VDSO_UNALIGNED_PACKED

#define __get_unaligned_t(type, ptr) ({							\
	const struct { type x; } __packed * __get_pptr = (typeof(__get_pptr))(ptr);	\
	__get_pptr->x;									\
})

#define __put_unaligned_t(type, val, ptr) do {						\
	struct { type x; } __packed * __put_pptr = (typeof(__put_pptr))(ptr);		\
	__put_pptr->x = (val);								\
} while (0)

#else /* !CONFIG_VDSO_UNALIGNED_PACKED */

/**
 * __get_unaligned_t - read an unaligned value from memory.
 * @type:	the type to load from the pointer.
 * @ptr:	the pointer to load from.
 *
 * Use memcpy to affect an unaligned type sized load avoiding undefined behavior
 * from approaches like type punning that require -fno-strict-aliasing in order
 * to be correct. As type may be const, use __unqual_scalar_typeof to map to a
 * non-const type - you can't memcpy into a const type. The
 * __get_unaligned_ctrl_type gives __unqual_scalar_typeof its required
 * expression rather than type, a pointer is used to avoid warnings about mixing
 * the use of 0 and NULL. The void* cast silences ubsan warnings.
 */
#ifdef CONFIG_M68000
/*
 * The 68000 reads and writes words and longs at any even address, and gcc
 * makes these memcpys into calls (it can't know the pointer is even): a
 * get_user() or put_user() was a memcpy call. So even addresses directly.
 */
#define __get_unaligned_t(type, ptr) ({					\
	type *__get_unaligned_ctrl_type __always_unused = NULL;		\
	__unqual_scalar_typeof(*__get_unaligned_ctrl_type) __get_unaligned_val; \
	if (sizeof(__get_unaligned_val) == 1 || !((unsigned long)(ptr) & 1)) \
		__get_unaligned_val =					\
			*(const typeof(__get_unaligned_val) *)(const void *)(ptr); \
	else								\
		__builtin_memcpy(&__get_unaligned_val, (void *)(ptr),	\
				 sizeof(__get_unaligned_val));		\
	__get_unaligned_val;						\
})
#else
#define __get_unaligned_t(type, ptr) ({					\
	type *__get_unaligned_ctrl_type __always_unused = NULL;		\
	__unqual_scalar_typeof(*__get_unaligned_ctrl_type) __get_unaligned_val; \
	__builtin_memcpy(&__get_unaligned_val, (void *)(ptr),		\
			 sizeof(__get_unaligned_val));			\
	__get_unaligned_val;						\
})
#endif

/**
 * __put_unaligned_t - write an unaligned value to memory.
 * @type:	the type of the value to store.
 * @val:	the value to store.
 * @ptr:	the pointer to store to.
 *
 * Use memcpy to affect an unaligned type sized store avoiding undefined
 * behavior from approaches like type punning that require -fno-strict-aliasing
 * in order to be correct. The void* cast silences ubsan warnings.
 */
#ifdef CONFIG_M68000
#define __put_unaligned_t(type, val, ptr) do {				\
	type __put_unaligned_val = (val);				\
	if (sizeof(__put_unaligned_val) == 1 || !((unsigned long)(ptr) & 1)) \
		*(type *)(void *)(ptr) = __put_unaligned_val;		\
	else								\
		__builtin_memcpy((void *)(ptr), &__put_unaligned_val,	\
				 sizeof(__put_unaligned_val));		\
} while (0)
#else
#define __put_unaligned_t(type, val, ptr) do {				\
	type __put_unaligned_val = (val);				\
	__builtin_memcpy((void *)(ptr), &__put_unaligned_val,		\
			 sizeof(__put_unaligned_val));			\
} while (0)
#endif

#endif /* CONFIG_VDSO_UNALIGNED_PACKED */

#endif /* __VDSO_UNALIGNED_H */
