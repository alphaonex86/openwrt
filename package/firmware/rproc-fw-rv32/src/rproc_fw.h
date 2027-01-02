/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
#ifndef RPROC_FW_H
#define RPROC_FW_H
#include <rproc-fw-rv32.h>
#include "bus.h"

extern volatile struct rfw_status fw_status;
void log_puts(const char *s);
void log_hex(u32 v);
void trap_fatal(u32 mcause, u32 mepc, u32 mtval);

/* Each image's own work: once before RUNNING, then every main-loop pass. It also declares the resource table. */
void app_init(void);
void app_poll(void);
extern char fw_log[];

static inline u32 csr_hartid(void)
{
	u32 v;

	__asm__ volatile("csrr %0, mhartid" : "=r"(v));
	return v;
}
#endif
