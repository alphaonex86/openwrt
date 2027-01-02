/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* What a core does on its bus; a host test supplies its own memory. */
#ifndef RFW_BUS_H
#define RFW_BUS_H
#include <linux/types.h>

#ifdef RFW_HOST_TEST
void mmio_write(u32 addr, u32 val);
void mmio_write16(u32 addr, u16 val);
u32 mmio_read(u32 addr);
void wmb(void);
#else
static inline void mmio_write(u32 addr, u32 val)
{
	*(volatile u32 *)(uintptr_t)addr = val;
}

static inline void mmio_write16(u32 addr, u16 val)
{
	*(volatile u16 *)(uintptr_t)addr = val;
}

static inline u32 mmio_read(u32 addr)
{
	return *(volatile u32 *)(uintptr_t)addr;
}

/* what this core wrote to memory is visible before what it writes next (a doorbell, a ring pointer) */
static inline void wmb(void)
{
	__asm__ volatile("fence rw, rw" ::: "memory");
}
#endif
#endif
