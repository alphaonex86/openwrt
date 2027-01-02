// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CHIP */
/*
 * RTL9607F PE1: the 5 GHz downlink without the host CPU. The L3FE queues WiFi-bound flows on QM CPU port 3, VOQ 0..3;
 * rtw89 lends this core one 8852C TX ring and describes each station over rpmsg (rtl9607f-pe-wifi.h).
 * firmware-cfg = <VP, DMA-LSO window (both unused here), PER block, NE window, LDMA channel, FBM pool block,
 *                 the pool's buffers, their number>.
 */
#include <stddef.h>
#include "rproc_fw.h"
#include "rpmsg.h"
#include "rtl9607f_per.h"
#include "rtl9607f_wifi_ring.h"

enum { CFG_VP, CFG_DMA_LSO, CFG_IPC, CFG_NE, CFG_LDMA, CFG_FBM, CFG_POOL, CFG_POOL_BUFS,
       CFG_WORDS };
#define CTL_PERIOD	32		/* passes between two looks at the control rings, which are in slow RAM */

_Static_assert(RFW_WTX_COUNTS >= WTX_COUNTS, "a counter without its status word");
_Static_assert(offsetof(struct pew_msg, start) == 12, "exc_notify's words");
_Static_assert(sizeof(struct pew_msg) <= RPMSG_PAYLOAD, "a request larger than a message");

static struct wtx wtx;
static u32 ipc, host_addr, exc_sent, exc_told, pass;
static int announced, have_ne;

__attribute__((section(".resource_table"), used))
volatile struct rfw_resource_table fw_rsc = {
	.ver = RFW_RSC_VERSION,
	.num = 5,
	.offset = { offsetof(struct rfw_resource_table, trace), offsetof(struct rfw_resource_table, status),
		    offsetof(struct rfw_resource_table, host), offsetof(struct rfw_resource_table, rpmsg_buf),
		    offsetof(struct rfw_resource_table, rpmsg) },
	.trace = { .type = RFW_RSC_TRACE, .da = (u32)(uintptr_t)fw_log, .len = 4096, .name = "fw-log" },
	.status = { .type = RFW_RSC_STATUS, .da = (u32)(uintptr_t)&fw_status, .len = sizeof(struct rfw_status) },
	.host = { .type = RFW_RSC_HOST },
	.rpmsg_buf = RPMSG_RSC_BUF,
	.rpmsg = RPMSG_RSC_VDEV,
};

void rpmsg_notify_host(void)
{
	per_ring_host(ipc);
}

static void ctl_rx(u32 src, u32 dst, const u8 *data, u32 len)
{
	static struct pew_msg m;
	u32 *to = (u32 *)&m;

	if (dst != PEW_ADDR || len != sizeof(m)) {
		fw_status.count[RFW_WFO_CTL_DROP]++;
		return;
	}
	for (u32 i = 0; i < sizeof(m); i += 4)
		*to++ = data[i] | data[i + 1] << 8 | data[i + 2] << 16 | (u32)data[i + 3] << 24;
	m.status = wtx_request(&wtx, &m, len);
	m.type |= PEW_ACK;
	host_addr = src;
	if (m.type == (PEW_START | PEW_ACK) && !m.status) {
		exc_told = wtx.exc_wp;
		exc_sent = mmio_read(wtx.shared + offsetof(struct pew_shared, exc_seen));
	}
	if (rpmsg_send(&fw_rsc.rpmsg, PEW_ADDR, src, &m, offsetof(struct pew_msg, start)))
		fw_status.count[RFW_WFO_CTL_DROP]++;
}

/* The host is told once per batch it has begun to serve: @exc_seen is the last number it read. */
static void exc_notify(void)
{
	u32 m[] = { PEW_EXC, exc_sent + 1, 0 };	/* struct pew_msg up to its payload */

	if (!wtx.run || wtx.exc_wp == exc_told ||
	    mmio_read(wtx.shared + offsetof(struct pew_shared, exc_seen)) != exc_sent)
		return;
	if (rpmsg_send(&fw_rsc.rpmsg, PEW_ADDR, host_addr, m, sizeof(m)))
		return;				/* no buffer free: next time */
	exc_sent++;
	exc_told = wtx.exc_wp;
}

void app_init(void)
{
	const volatile struct rfw_rsc_host *h = &fw_rsc.host;
	struct wtx_res r = { .qm = h->cfg[CFG_NE], .ldma = h->cfg[CFG_LDMA], .fbm = h->cfg[CFG_FBM],
			     .pool = h->cfg[CFG_POOL], .pool_bufs = h->cfg[CFG_POOL_BUFS],
			     .count = &fw_status.count[RFW_WTX] };

	rpmsg_host_pa = h->pa_lo;
	if (h->ncfg < CFG_WORDS || !h->cfg[CFG_IPC] || !r.qm || !r.ldma || !r.fbm || !r.pool || !r.pool_bufs) {
		log_puts("firmware-cfg too short: no WiFi downlink\n");
		return;
	}
	ipc = h->cfg[CFG_IPC];
	wtx_init(&wtx, &r);
	have_ne = 1;
	log_puts("WiFi downlink: drain ring at ");
	log_hex(wtx.voq[0].ring);
	log_puts("\n");
}

void app_poll(void)
{
	if (!have_ne)
		return;
	wtx_poll(&wtx);
	if (pass++ % CTL_PERIOD)
		return;
	if (!announced)
		announced = !rpmsg_announce(&fw_rsc.rpmsg, PEW_CHANNEL, PEW_ADDR);
	else
		rpmsg_poll(&fw_rsc.rpmsg, ctl_rx);
	exc_notify();
	fw_status.count[RFW_WFO_CTL_BAD] = rpmsg_bad;
}
