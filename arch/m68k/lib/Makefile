# SPDX-License-Identifier: GPL-2.0

#
# Makefile for m68k-specific library files..
#

lib-y	:= memmove.o
# (the 68000's own memcpy and memset, with its 64-bit helpers, in lib68000.S)
ifndef CONFIG_M68000
lib-y	+= memcpy.o memset.o
endif

lib-$(CONFIG_MMU) += uaccess.o
lib-$(CONFIG_CPU_HAS_NO_MULDIV64) += mulsi3.o divsi3.o udivsi3.o
lib-$(CONFIG_CPU_HAS_NO_MULDIV64) += modsi3.o umodsi3.o
obj-$(CONFIG_CPU_HAS_NO_MULDIV64) += div64.o
ifdef CONFIG_M68000
obj-y	+= lib68000.o
else
obj-$(CONFIG_CPU_HAS_NO_MULDIV64) += muldi3.o
endif

ifndef CONFIG_GENERIC_CSUM
lib-y	+= checksum.o
endif

