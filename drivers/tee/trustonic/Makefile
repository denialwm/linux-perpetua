# SPDX-License-Identifier: GPL-2.0-only
obj-$(CONFIG_TRUSTONIC_TEE) += trustonic-tee.o

trustonic-tee-y := \
	admin.o \
	client.o \
	clock.o \
	fastcall.o \
	iwp.o \
	logging.o \
	main.o \
	mcp.o \
	mmu.o \
	nq.o \
	session.o \
	user.o

ccflags-y += -DNDEBUG
