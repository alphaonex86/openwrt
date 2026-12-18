// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CHIP */
/*
 * RTL9607F PE WiFi offload, slice 1a: frames the host injects (an AX RX descriptor + the 802.11 frame) leave as
 * 802.3 on a LAN port by DMA-LSO direct TX (stock PE0 transmits on VP9 the same way). firmware-cfg = <vp window>:
 * the DMA-LSO VP and the DMA-LSO window as the core sees it; without it frames are converted and counted only.
 */
#include <stddef.h>
#include "rproc_fw.h"
#include "wfo_rx.h"
#include "cortina-ni-regs.h"
#include "cortina_ni_tx_logic.h"
#include "rpmsg.h"

#define INJ_COUNT	32
#define INJ_BUF		2048
#define TX_DEPTH	4			/* log2 of the VP ring: smaller than the injection ring */
#define TX_COUNT	(1u << TX_DEPTH)
#define TX_TXQ		0
#define TX_COS		0
#define GO_POLLS	100000

enum { CFG_VP, CFG_DMA_LSO, CFG_WORDS, CFG_IPC = CFG_WORDS };	/* CFG_IPC (optional): the PER block, 0xf4329000 */
#define CTL_ADDR	0x400		/* the control channel's endpoint */
#define PER_TIMER	0xc0		/* the PER timer stock fires as its PE -> host interrupt: LD, CTRL, IE0, INT0 */
enum { INJ_FREE, INJ_SENDING, INJ_DONE };

_Static_assert(RFW_WFO_DROP + WFO_RX_NVERDICT <= RFW_COUNTS, "a verdict without its counter");
_Static_assert(INJ_BUF - 16 <= 0x7ff, "a converted frame longer than the descriptor's length field");
_Static_assert(INJ_COUNT <= 256, "tx_owner holds an entry index in a byte");

static u32 inj_mem[2 + INJ_COUNT] __attribute__((aligned(8)));
#define inj ((volatile struct rfw_ring *)inj_mem)
static u8 inj_buf[INJ_COUNT][INJ_BUF] __attribute__((aligned(64)));
static u8 inj_state[INJ_COUNT];
static u32 cons;			/* next entry to take */

static u32 tx_ring[TX_COUNT][2] __attribute__((aligned(16)));
static u8 tx_owner[TX_COUNT];		/* the entry each descriptor sends */
static u32 tx_wp, tx_done;
static u32 dma_lso, vp, pa;		/* dma_lso 0: no NI */

__attribute__((section(".resource_table"), used))
volatile struct rfw_resource_table fw_rsc = {
	.ver = RFW_RSC_VERSION,
	.num = 6,
	.offset = { offsetof(struct rfw_resource_table, trace), offsetof(struct rfw_resource_table, status),
		    offsetof(struct rfw_resource_table, host), offsetof(struct rfw_resource_table, ring),
		    offsetof(struct rfw_resource_table, rpmsg_buf), offsetof(struct rfw_resource_table, rpmsg) },
	.trace = { .type = RFW_RSC_TRACE, .da = (u32)(uintptr_t)fw_log, .len = 4096, .name = "fw-log" },
	.status = { .type = RFW_RSC_STATUS, .da = (u32)(uintptr_t)&fw_status, .len = sizeof(struct rfw_status) },
	.host = { .type = RFW_RSC_HOST },
	.ring = { .type = RFW_RSC_RING, .da = (u32)(uintptr_t)inj_mem, .count = INJ_COUNT,
		  .buf_da = (u32)(uintptr_t)inj_buf, .buf_size = INJ_BUF },
	.rpmsg_buf = RPMSG_RSC_BUF,
	.rpmsg = RPMSG_RSC_VDEV,
};
static u32 ipc;				/* the PER block, 0: the host polls the used rings */
static int announced;

/* one vendor CSR into the trace; csrr takes its number as an immediate, hence a macro */
#define LOG_CSR(n) do { \
	u32 v; \
	__asm__ volatile("csrr %0, " #n : "=r"(v)); \
	log_puts(" " #n "="); \
	log_hex(v); \
} while (0)

/* The CSRs stock's reset code reads (0xfd1) or sets (the rest), as this core holds them when our image runs: the
 * meanings are inferred (core id, local memory control, window base/limit pairs), the boot record confirms them. */
static void log_vendor_csrs(void)
{
	log_puts("csr");
	LOG_CSR(0xfd1); LOG_CSR(0x7c0); LOG_CSR(0x7c1); LOG_CSR(0x7c5); LOG_CSR(0x7c8);
	LOG_CSR(0x7d0); LOG_CSR(0x7d1); LOG_CSR(0x7d2); LOG_CSR(0x7d3);
	LOG_CSR(0x7d4); LOG_CSR(0x7d5); LOG_CSR(0x7d6); LOG_CSR(0x7d7);
	log_puts("\n");
}

static void count(unsigned int i)
{
	fw_status.count[i]++;
}


/* The VP's TXQ ring base + depth through the BD access window (as the host's cortina_ni_tx_ring_program). */
static int tx_ring_program(void)
{
	u32 base = pa + (u32)(uintptr_t)tx_ring;

	mmio_write(dma_lso + CA_DMA_LSO_VP_BD_DATA0(vp), (base & ~0xfu) | TX_DEPTH);
	mmio_write(dma_lso + CA_DMA_LSO_VP_BD_DATA1(vp), 0);
	mmio_write(dma_lso + CA_DMA_LSO_VP_BD_ACCESS(vp),
		   CA_DMA_LSO_BD_ACCESS_GO | CA_DMA_LSO_BD_ACCESS_WRITE | TX_TXQ);
	for (u32 i = 0; i < GO_POLLS; i++)
		if (!(mmio_read(dma_lso + CA_DMA_LSO_VP_BD_ACCESS(vp)) & CA_DMA_LSO_BD_ACCESS_GO))
			return 0;
	return -1;
}

/* -> why the NI cannot be driven, NULL when its ring is ours */
static const char *ni_setup(void)
{
	const volatile struct rfw_rsc_host *h = &fw_rsc.host;
	u32 w, r;

	if (h->ncfg < CFG_WORDS || !h->cfg[CFG_DMA_LSO])
		return "no DMA-LSO VP in firmware-cfg";
	vp = h->cfg[CFG_VP];
	dma_lso = h->cfg[CFG_DMA_LSO];
	pa = h->pa_lo;
	if (vp >= CA_DMA_LSO_VP_COUNT)
		return "firmware-cfg VP out of range";
	if (h->pa_hi || pa > ~0u - RAM_SIZE)
		return "RAM above 4 GiB: the DMA-LSO takes 32-bit addresses";
	if (tx_ring_program()) {
		count(RFW_WFO_NI_ERR);
		return "DMA-LSO ring program timed out";
	}
	w = mmio_read(dma_lso + CA_DMA_LSO_VP_TXQ_WPTR(vp, TX_TXQ)) & CA_DMA_LSO_PTR_MASK;
	r = mmio_read(dma_lso + CA_DMA_LSO_VP_TXQ_RPTR(vp, TX_TXQ)) & CA_DMA_LSO_PTR_MASK;
	if (w != r || w >= TX_COUNT) {
		log_puts("VP TXQ pointers not idle: w ");
		log_hex(w);
		log_puts(" r ");
		log_hex(r);
		log_puts("\n");
	}
	tx_wp = w % TX_COUNT;
	tx_done = r % TX_COUNT;
	return NULL;
}

void rpmsg_notify_host(void)
{
	if (!ipc)
		return;
	mmio_write(ipc + PER_TIMER + 0x00, 1);		/* stock's sequence: load 1, enable its interrupt, start */
	mmio_write(ipc + PER_TIMER + 0x20, 0x10);
	mmio_write(ipc + PER_TIMER + 0x0c, 1);
	mmio_write(ipc + PER_TIMER + 0x04, 0x80);
}

/* the control channel: every message is answered with its own bytes (the host's sync/ack) */
static void ctl_rx(u32 src, u32 dst, const u8 *data, u32 len)
{
	if (dst != CTL_ADDR || rpmsg_send(&fw_rsc.rpmsg, CTL_ADDR, src, data, len))
		count(RFW_WFO_CTL_DROP);
}

void app_init(void)
{
	const char *why;

	log_vendor_csrs();
	ipc = fw_rsc.host.ncfg > CFG_IPC ? fw_rsc.host.cfg[CFG_IPC] : 0;
	rpmsg_host_pa = fw_rsc.host.pa_lo;	/* RAM above 4 GiB: every descriptor is refused, counted CTL_BAD */
	why = ni_setup();

	if (why) {
		dma_lso = 0;
		log_puts(why);
		log_puts(": frames are converted and counted, not sent\n");
		return;
	}
	log_puts("DMA-LSO VP ");
	log_hex(vp);
	log_puts(" ring at ");
	log_hex(pa + (u32)(uintptr_t)tx_ring);
	log_puts("\n");
}

static void tx_reclaim(void)
{
	u32 r;

	if (!dma_lso)
		return;
	r = (mmio_read(dma_lso + CA_DMA_LSO_VP_TXQ_RPTR(vp, TX_TXQ)) & CA_DMA_LSO_PTR_MASK) % TX_COUNT;
	while (tx_done != r) {
		inj_state[tx_owner[tx_done]] = INJ_DONE;
		count(RFW_WFO_OUT);
		tx_done = (tx_done + 1) % TX_COUNT;
	}
}

/* -> 0 when the NI ring is full: the entry stays, taken again next pass (before the in-place conversion) */
static int take(u32 i)
{
	u32 ent = inj->ent[i], len = ent & RFW_RING_LEN;
	u32 port = (ent >> RFW_RING_PORT_SHIFT) & RFW_RING_PORT_MASK;
	struct wfo_rx_frame f;
	enum wfo_rx_verdict v;

	if (dma_lso && !cortina_ni_ring_free_desc(tx_wp, tx_done, TX_COUNT)) {
		count(RFW_WFO_TX_FULL);
		return 0;
	}
	count(RFW_WFO_IN);
	if (len > INJ_BUF) {
		count(RFW_WFO_BAD_ENTRY);
	} else if ((v = wfo_rx_to_8023(inj_buf[i], len, &f)) != WFO_RX_OK) {
		count(RFW_WFO_DROP + v);
	} else if (!dma_lso) {
		count(RFW_WFO_NO_TX);
	} else {
		tx_ring[tx_wp][0] = pa + (u32)(uintptr_t)&inj_buf[i][f.eth_off];
		tx_ring[tx_wp][1] = cortina_ni_tx_desc1_direct(f.eth_len, TX_COS) | cortina_ni_tx_desc1_dest(port);
		tx_owner[tx_wp] = i;
		tx_wp = (tx_wp + 1) % TX_COUNT;
		inj_state[i] = INJ_SENDING;
		return 1;
	}
	inj_state[i] = INJ_DONE;
	return 1;
}

/* rp moves only past finished entries, in order: a buffer the NI still reads stays the firmware's */
static void release(void)
{
	u32 rp = inj->rp;

	while (rp != cons && inj_state[rp] == INJ_DONE) {
		inj_state[rp] = INJ_FREE;
		rp = (rp + 1) % INJ_COUNT;
	}
	wmb();
	inj->rp = rp;
}

void app_poll(void)
{
	u32 wp = inj->wp % INJ_COUNT, sent = tx_wp;

	tx_reclaim();
	wmb();				/* the host's buffer and entry are read after its wp */
	while (cons != wp && take(cons))
		cons = (cons + 1) % INJ_COUNT;
	if (tx_wp != sent) {
		wmb();			/* descriptors before the doorbell */
		mmio_write(dma_lso + CA_DMA_LSO_VP_TXQ_WPTR(vp, TX_TXQ), tx_wp);
	}
	release();
	if (!announced)
		announced = !rpmsg_announce(&fw_rsc.rpmsg, "rpmsg-raw", CTL_ADDR);
	else
		rpmsg_poll(&fw_rsc.rpmsg, ctl_rx);
	fw_status.count[RFW_WFO_CTL_BAD] = rpmsg_bad;
}
