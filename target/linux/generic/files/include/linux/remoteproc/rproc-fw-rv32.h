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
typedef uint8_t u8;
typedef uint32_t u32;
#endif

#define RFW_RSC_VERSION		1	/* remoteproc resource table version */
#define RFW_RSC_TRACE		2	/* RSC_TRACE */
#define RFW_RSC_STATUS		128	/* RSC_VENDOR_START: the status block below */
#define RFW_RSC_HOST		129	/* the host fills it before the start: where the RAM is, the DT's firmware-cfg */
#define RFW_RSC_RING		130	/* a ring the host produces into: diagnostic frame injection */
#define RFW_HOST_CFG_WORDS	8
#define RFW_COUNTS		32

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
	u32 count[RFW_COUNTS];	/* the firmware's counters, by the indices below */
};

/* count[] of the RTL9607F PE WiFi-offload firmware */
enum rfw_wfo_count {
	RFW_WFO_IN,		/* injected entries taken */
	RFW_WFO_OUT,		/* 802.3 frames the NI sent */
	RFW_WFO_TX_FULL,	/* polls that found the NI ring full */
	RFW_WFO_NO_TX,		/* converted, no NI to send on (no firmware-cfg) */
	RFW_WFO_BAD_ENTRY,	/* an entry longer than its buffer */
	RFW_WFO_NI_ERR,		/* the NI refused a ring program */
	RFW_WFO_CTL_DROP,	/* control messages not answered (no host buffer, or not addressed to it) */
	RFW_WFO_CTL_BAD,	/* rpmsg descriptors outside the declared buffers */
	RFW_WFO_DROP,		/* + the converter's verdict: frames it did not convert */
	RFW_WTX = 20,		/* + enum wtx_count (rtl9607f_wifi_ring.h): PE1's WiFi downlink */
};
#define RFW_WTX_COUNTS		(RFW_COUNTS - RFW_WTX)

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

struct rfw_rsc_host {		/* vendor resource the host writes: firmware address 0 = bus address pa */
	u32 type;
	u32 pa_lo;
	u32 pa_hi;
	u32 ncfg;		/* words of cfg the DT gave (firmware-cfg), 0 = none */
	u32 cfg[RFW_HOST_CFG_WORDS];
};

struct rfw_rsc_ring {		/* vendor resource: an injection ring and its buffers, all firmware addresses */
	u32 type;
	u32 da;			/* struct rfw_ring */
	u32 count;		/* entries, and buffers of buf_size bytes at buf_da, one per entry */
	u32 buf_da;
	u32 buf_size;
};

/* Entry i describes buffer i. The host writes the buffer, then ent[i], then wp; the firmware moves rp past what it
 * has finished with. wp == rp: empty; wp + 1 == rp (mod count): full. */
#define RFW_RING_LEN		0x3fff		/* ent bits 13:0: bytes in the buffer */
#define RFW_RING_PORT_SHIFT	16		/* ent bits 19:16: the egress port */
#define RFW_RING_PORT_MASK	0xf
struct rfw_ring {
	u32 wp;
	u32 rp;
	u32 ent[];
};

#define RFW_RSC_CARVEOUT	0	/* RSC_CARVEOUT */
#define RFW_RSC_VDEV		3	/* RSC_VDEV */
#define RFW_VIRTIO_ID_RPMSG	7
#define RFW_RPMSG_F_NS		0	/* VIRTIO_RPMSG_F_NS: the firmware announces its channels */
#define RFW_VIRTIO_DRIVER_OK	4	/* the host has set the vdev up: its vrings and buffers are valid */

struct rfw_rsc_carveout {	/* = struct fw_rsc_carveout */
	u32 type;
	u32 da;
	u32 pa;
	u32 len;
	u32 flags;
	u32 reserved;
	char name[32];
};

struct rfw_rsc_vring {		/* = struct fw_rsc_vdev_vring */
	u32 da;
	u32 align;
	u32 num;
	u32 notifyid;
	u32 pa;
};

struct rfw_rsc_vdev {		/* = struct fw_rsc_vdev with the two rpmsg vrings: [0] to the host, [1] from it */
	u32 type;
	u32 id;
	u32 notifyid;
	u32 dfeatures;
	u32 gfeatures;
	u32 config_len;
	u8 status;
	u8 num_of_vrings;
	u8 reserved[2];
	struct rfw_rsc_vring vring[2];
};

struct rfw_resource_table {	/* = struct resource_table with six entries; the buffer carve-out before the vdev */
	u32 ver;
	u32 num;
	u32 reserved[2];
	u32 offset[6];
	struct rfw_rsc_trace trace;
	struct rfw_rsc_status status;
	struct rfw_rsc_host host;
	struct rfw_rsc_ring ring;
	struct rfw_rsc_carveout rpmsg_buf;
	struct rfw_rsc_vdev rpmsg;
};

#endif
