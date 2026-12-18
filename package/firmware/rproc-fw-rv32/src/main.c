// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CORE */
#include <stddef.h>
#include "rproc_fw.h"

extern char fw_log[];
volatile struct rfw_status fw_status;

__attribute__((section(".resource_table"), used))
const struct rfw_resource_table fw_rsc = {
	.ver = RFW_RSC_VERSION,
	.num = 2,
	.offset = { offsetof(struct rfw_resource_table, trace),
		    offsetof(struct rfw_resource_table, status) },
	.trace = { .type = RFW_RSC_TRACE, .da = (u32)(size_t)fw_log, .len = 4096, .name = "fw-log" },
	.status = { .type = RFW_RSC_STATUS, .da = (u32)(size_t)&fw_status,
		    .len = sizeof(struct rfw_status) },
};

int main(void)
{
	fw_status.hartid = csr_hartid();
	fw_status.state = RFW_STATE_BOOTING;
	fw_status.magic = RFW_STATUS_MAGIC;
	log_puts(FW_NAME " up, hart ");
	log_hex(fw_status.hartid);
	log_puts("\n");
	fw_status.state = RFW_STATE_RUNNING;
	for (;;) {
		fw_status.heartbeat++;
		for (volatile u32 i = 0; i < 100000; i++)
			;
	}
}
