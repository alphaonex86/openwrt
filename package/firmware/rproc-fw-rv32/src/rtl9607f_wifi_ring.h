/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CHIP */
/* The WiFi downlink one PE sends by itself: QM drain ring -> LDMA copy -> 802.11 header + WD -> 8852C TX ring. */
#ifndef RTL9607F_WIFI_RING_H
#define RTL9607F_WIFI_RING_H
#include <linux/types.h>
#include <rtl9607f-pe-wifi.h>

#define WTX_VOQS	4
#define WTX_BATCH	14		/* the LDMA channel queues 15 copies */

enum wtx_count {
	WTX_IN,			/* frames taken from the QM */
	WTX_SENT,		/* frames given to the radio */
	WTX_EXC,		/* frames handed to the host: station asleep, or not ours */
	WTX_RELEASED,		/* buffers the radio gave back */
	WTX_DROP_STOPPED,	/* no host behind the ring */
	WTX_DROP_BAD,		/* a descriptor that is no single Ethernet frame */
	WTX_DROP_FULL,		/* no TX buffer left and a backlog in the QM */
	WTX_DROP_EXC_FULL,	/* the host does not empty the exception ring */
	WTX_DROP_LDMA,		/* copies that never ended */
	WTX_BAD_RELEASE,	/* a release of a buffer not in flight */
	WTX_COUNTS
};

struct wtx_voq {
	u32 ring, bytes, rd;		/* drain ring address, size, and our read offset */
};

struct wtx_slot {
	u32 on, gen;			/* gen: changes with every template, never 0 while on */
	u32 seq, pn_lo, pn_hi, inflight;
	u32 hdr[PEW_TMPL_HDR / 4];
	u32 wd[PEW_WD_WORDS];
};

struct wtx {
	u32 qm, ldma, fbm;		/* register windows, as in struct wtx_res */
	u32 run, gen;
	u32 doorbell, txbd, txbd_num, shared;
	u32 chunk[PEW_CHUNKS];
	u32 bd_wp, bd_rp;
	u32 rel_rp, exc_wp, nfree, nslots;
	struct wtx_voq voq[WTX_VOQS];
	struct wtx_slot slot[PEW_SLOTS];
	u16 free[PEW_BUFS];
	u16 buf_gen[PEW_BUFS];		/* the template a buffer already carries */
	u8 buf_slot[PEW_BUFS];		/* PEW_SLOTS = not in flight */
	volatile u32 *count;		/* WTX_COUNTS words */
};

struct wtx_res {
	u32 qm, ldma;			/* NE window (port 3's VOQ 0..3 are ours) and our LDMA channel */
	u32 fbm;			/* block of the FBM pool the QM refills port 3's buffers from */
	u32 pool, pool_bufs;		/* those buffers, 4 KiB each */
	volatile u32 *count;		/* WTX_COUNTS words */
};

/* Adopt the QM rings where the hardware is, and fill the FBM pool unless an earlier start did. */
void wtx_init(struct wtx *w, const struct wtx_res *r);
/* A host request -> its answer's status (0 done, 1 refused) */
u32 wtx_request(struct wtx *w, const struct pew_msg *m, u32 len);
/* One pass over the rings -> frames taken */
u32 wtx_poll(struct wtx *w);
#endif
