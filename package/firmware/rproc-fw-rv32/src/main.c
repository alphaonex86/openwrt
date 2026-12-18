// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CORE */
#include "rproc_fw.h"

volatile struct rfw_status fw_status;

int main(void)
{
	fw_status.hartid = csr_hartid();
	fw_status.state = RFW_STATE_BOOTING;
	fw_status.magic = RFW_STATUS_MAGIC;
	log_puts(FW_NAME " up, hart ");
	log_hex(fw_status.hartid);
	log_puts("\n");
	app_init();
	fw_status.state = RFW_STATE_RUNNING;	/* the host injects only from here: crt0 has zeroed .bss */
	for (;;) {
		fw_status.heartbeat++;
		app_poll();
	}
}
