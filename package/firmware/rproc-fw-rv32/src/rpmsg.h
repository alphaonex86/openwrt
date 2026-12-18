/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/*
 * rpmsg over virtio, the remote (device) side, polled: the host drives both vrings, this core only consumes what it
 * posts. vring[1] brings the host's messages, vring[0] holds the empty buffers this core answers in.
 */
#ifndef RPMSG_H
#define RPMSG_H
#include <linux/types.h>
#include "rproc_fw.h"

#define RPMSG_NUM	8		/* descriptors per vring */
#define RPMSG_BUF	512		/* bytes per buffer, header included (the host's fixed size) */
#define RPMSG_ALIGN	16
#define RPMSG_VRING	256		/* bytes of one vring of RPMSG_NUM at RPMSG_ALIGN */
#define RPMSG_HDR	16
#define RPMSG_PAYLOAD	(RPMSG_BUF - RPMSG_HDR)

/* a message to endpoint @dst arrived from @src; data points into the host's buffer, valid during the call only */
typedef void rpmsg_rx_fn(u32 src, u32 dst, const u8 *data, u32 len);

extern u8 rpmsg_vrings[2][RPMSG_VRING];
extern u32 rpmsg_bad;			/* descriptors outside the declared buffers, handed back unused */
extern u32 rpmsg_host_pa;		/* the host physical address of this core's address 0: descriptors carry those */
extern u8 rpmsg_bufs[2 * RPMSG_NUM][RPMSG_BUF];

/* RFW_RSC_VDEV / RFW_RSC_CARVEOUT entries of a resource table over the memory above */
#define RPMSG_RSC_VDEV { .type = RFW_RSC_VDEV, .id = RFW_VIRTIO_ID_RPMSG, .dfeatures = 1u << RFW_RPMSG_F_NS, \
	.num_of_vrings = 2, .vring = { { .da = (u32)(uintptr_t)rpmsg_vrings[0], .align = RPMSG_ALIGN, .num = RPMSG_NUM }, \
				       { .da = (u32)(uintptr_t)rpmsg_vrings[1], .align = RPMSG_ALIGN, .num = RPMSG_NUM } } }
#define RPMSG_RSC_BUF { .type = RFW_RSC_CARVEOUT, .da = (u32)(uintptr_t)rpmsg_bufs, .pa = ~0u, \
	.len = sizeof(rpmsg_bufs), .name = "vdev0buffer" }

/* -> 0 once the name service announcement of channel @name at @addr is posted; -1: no buffer or no host yet */
int rpmsg_announce(volatile struct rfw_rsc_vdev *vdev, const char *name, u32 addr);
/* -> 0 sent, -1: no host buffer free (the caller retries) or @len too long */
int rpmsg_send(volatile struct rfw_rsc_vdev *vdev, u32 src, u32 dst, const void *data, u32 len);
/* every message the host posted, to @rx, its buffer handed back; -> messages taken */
u32 rpmsg_poll(volatile struct rfw_rsc_vdev *vdev, rpmsg_rx_fn *rx);
/* the host is told about used buffers: the image's own doorbell (an interrupt line, or nothing when the host polls) */
void rpmsg_notify_host(void);
#endif
