// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CORE */
#include <stddef.h>
#include "rpmsg.h"

/* legacy split virtqueue, little-endian as the cores and the host are: byte offsets of RPMSG_NUM entries */
#define DESC(i)		(16 * (i))			/* u64 addr, u32 len, u16 flags, u16 next */
#define AVAIL		(16 * RPMSG_NUM)		/* u16 flags, u16 idx, u16 ring[] */
#define USED		((AVAIL + 4 + 2 * RPMSG_NUM + 2 + RPMSG_ALIGN - 1) & ~(RPMSG_ALIGN - 1))	/* u16 flags, idx, {u32 id, len}[] */
#define NS_ADDR		53

_Static_assert(USED + 4 + 8 * RPMSG_NUM + 2 <= RPMSG_VRING, "a vring larger than its memory");

u8 rpmsg_vrings[2][RPMSG_VRING] __attribute__((aligned(RPMSG_ALIGN), section(".host_shared")));
u8 rpmsg_bufs[2 * RPMSG_NUM][RPMSG_BUF] __attribute__((aligned(8), section(".host_shared")));
static u16 last_avail[2];
u32 rpmsg_bad;
u32 rpmsg_host_pa;

static volatile u16 *v16(int q, u32 off)
{
	return (volatile u16 *)(void *)&rpmsg_vrings[q][off];
}

static volatile u32 *v32(int q, u32 off)
{
	return (volatile u32 *)(void *)&rpmsg_vrings[q][off];
}

static void give(int q, u16 head, u32 len)
{
	u16 i = *v16(q, USED + 2);

	*v32(q, USED + 4 + 8 * (i % RPMSG_NUM)) = head;
	*v32(q, USED + 8 + 8 * (i % RPMSG_NUM)) = len;
	wmb();						/* the element before the index */
	*v16(q, USED + 2) = i + 1;
}

/* -> the buffer of the next descriptor the host posted on @q, NULL when none; *head its index, *len its length.
 * A descriptor outside the declared buffers is handed back unused and counted in rpmsg_bad. */
static u8 *take(int q, u16 *head, u32 *len)
{
	u32 addr;

	while (*v16(q, AVAIL + 2) != last_avail[q]) {
		wmb();					/* the descriptor after the index that published it */
		*head = *v16(q, AVAIL + 4 + 2 * (last_avail[q] % RPMSG_NUM)) % RPMSG_NUM;
		last_avail[q]++;
		addr = *v32(q, DESC(*head)) - rpmsg_host_pa;	/* the host posts its physical addresses */
		*len = *v32(q, DESC(*head) + 8);
		if (!*v32(q, DESC(*head) + 4) && addr >= (u32)(uintptr_t)rpmsg_bufs && *len <= RPMSG_BUF &&
		    addr <= (u32)(uintptr_t)rpmsg_bufs + sizeof(rpmsg_bufs) - RPMSG_BUF)
			return (u8 *)(uintptr_t)addr;
		rpmsg_bad++;
		give(q, *head, 0);
		rpmsg_notify_host();
	}
	return NULL;
}

static int ready(volatile struct rfw_rsc_vdev *vdev)
{
	return (vdev->status & RFW_VIRTIO_DRIVER_OK) && vdev->vring[0].da == (u32)(uintptr_t)rpmsg_vrings[0] &&
	       vdev->vring[1].da == (u32)(uintptr_t)rpmsg_vrings[1];
}

static void put32(u8 *p, u32 v)
{
	p[0] = v;
	p[1] = v >> 8;
	p[2] = v >> 16;
	p[3] = v >> 24;
}

static u32 get32(const u8 *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (u32)p[3] << 24;
}

int rpmsg_send(volatile struct rfw_rsc_vdev *vdev, u32 src, u32 dst, const void *data, u32 len)
{
	const u8 *d = data;
	u16 head;
	u32 room;
	u8 *b;

	if (len > RPMSG_PAYLOAD || !ready(vdev) || !(b = take(0, &head, &room)) || room < RPMSG_HDR + len)
		return -1;
	put32(b, src);
	put32(b + 4, dst);
	put32(b + 8, 0);
	b[12] = len;
	b[13] = len >> 8;
	b[14] = b[15] = 0;
	for (u32 i = 0; i < len; i++)
		b[RPMSG_HDR + i] = d[i];
	give(0, head, RPMSG_HDR + len);
	rpmsg_notify_host();
	return 0;
}

int rpmsg_announce(volatile struct rfw_rsc_vdev *vdev, const char *name, u32 addr)
{
	u8 ns[40];
	u32 i;

	for (i = 0; i < 31 && name[i]; i++)
		ns[i] = name[i];
	for (; i < 32; i++)
		ns[i] = 0;
	put32(ns + 36, 0);				/* flags: create */
	put32(ns + 32, addr);
	return rpmsg_send(vdev, addr, NS_ADDR, ns, sizeof(ns));
}

u32 rpmsg_poll(volatile struct rfw_rsc_vdev *vdev, rpmsg_rx_fn *rx)
{
	u32 n = 0, len;
	u16 head;
	u8 *b;

	if (!ready(vdev))
		return 0;
	while ((b = take(1, &head, &len))) {
		u32 plen = b[12] | b[13] << 8;

		if (len >= RPMSG_HDR && plen <= len - RPMSG_HDR)
			rx(get32(b), get32(b + 4), b + RPMSG_HDR, plen);
		give(1, head, 0);
		n++;
	}
	if (n)
		rpmsg_notify_host();
	return n;
}
