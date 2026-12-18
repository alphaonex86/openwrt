/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* TIER: CORE */
/*
 * Host <-> firmware ABI of a bare-metal RV32 core run by remoteproc (package rproc-fw-rv32).
 * Plain C for both sides: the firmware is freestanding, the kernel uses its own types.
 */
#ifndef RPROC_FW_RV32_H
#define RPROC_FW_RV32_H

#ifdef __KERNEL__
#include <linux/types.h>
#else
#include <stdint.h>
typedef uint32_t u32;
#endif

#define RFW_RSC_VERSION		1	/* remoteproc resource table version */
#define RFW_RSC_TRACE		2	/* RSC_TRACE */
#define RFW_RSC_STATUS		128	/* RSC_VENDOR_START: the status block below */

#define RFW_STATUS_MAGIC	0x52465730	/* "RFW0" */
#define RFW_STATE_BOOTING	1
#define RFW_STATE_RUNNING	2
#define RFW_STATE_FAULT		3

/* The firmware's status block: the host reads it, only the firmware writes it. */
struct rfw_status {
	u32 magic;
	u32 state;
	u32 heartbeat;		/* +1 every main-loop pass; unchanged = core stuck */
	u32 hartid;
	u32 mcause;		/* valid when state == RFW_STATE_FAULT */
	u32 mepc;
	u32 mtval;
};

struct rfw_rsc_trace {		/* = struct fw_rsc_trace */
	u32 type;
	u32 da;
	u32 len;
	u32 reserved;
	char name[32];
};

struct rfw_rsc_status {		/* vendor resource: where the status block is */
	u32 type;
	u32 da;
	u32 len;
};

struct rfw_resource_table {	/* = struct resource_table with two entries */
	u32 ver;
	u32 num;
	u32 reserved[2];
	u32 offset[2];
	struct rfw_rsc_trace trace;
	struct rfw_rsc_status status;
};

#endif
