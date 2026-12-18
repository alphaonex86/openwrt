// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CORE */
#include "rproc_fw.h"

void trap_fatal(u32 mcause, u32 mepc, u32 mtval)
{
	fw_status.mcause = mcause;
	fw_status.mepc = mepc;
	fw_status.mtval = mtval;
	fw_status.state = RFW_STATE_FAULT;
	log_puts("fault mcause=");
	log_hex(mcause);
	log_puts(" mepc=");
	log_hex(mepc);
	log_puts(" mtval=");
	log_hex(mtval);
	log_puts("\n");
}
