/* SPDX-License-Identifier: GPL-2.0 */
/*
 * A user program took an exception (bus/address error, illegal instruction,
 * divide by zero, ...): lisa_exc_common (ints.c) has left the plain
 * SR + PC frame. Save the registers like an interrupt, let the C side post
 * the signal, and leave through ret_from_exception, which delivers it.
 */
#include <linux/linkage.h>
#include <asm/asm-offsets.h>
#include <asm/entry.h>

.text
ENTRY(lisa_user_fault)
	SAVE_ALL_INT
	movel	%sp,%sp@-
	jbsr	lisa_user_fault_c
	addql	#4,%sp
	jra	ret_from_exception
