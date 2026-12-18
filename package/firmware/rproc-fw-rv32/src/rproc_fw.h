/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
#ifndef RPROC_FW_H
#define RPROC_FW_H
#include <rproc-fw-rv32.h>

extern volatile struct rfw_status fw_status;
void log_puts(const char *s);
void log_hex(u32 v);
void trap_fatal(u32 mcause, u32 mepc, u32 mtval);

/* Each image's own work: once before RUNNING, then every main-loop pass. It also declares the resource table. */
void app_init(void);
void app_poll(void);
extern char fw_log[];

static inline void mmio_write(u32 addr, u32 val)
{
	*(volatile u32 *)(uintptr_t)addr = val;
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

static inline u32 csr_hartid(void)
{
	u32 v;

	__asm__ volatile("csrr %0, mhartid" : "=r"(v));
	return v;
}
#endif
