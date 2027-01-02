/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CHIP */
/* The peripheral block's timer the packet engines interrupt the host with (rproc-rv32.c acknowledges it). */
#ifndef RTL9607F_PER_H
#define RTL9607F_PER_H

#include "bus.h"

#define PER_TIMER	0xc0		/* LD, CTRL, INT0, IE0 */

static inline void per_ring_host(u32 per)
{
	mmio_write(per + PER_TIMER + 0x00, 1);		/* stock's sequence: load 1, enable its interrupt, start */
	mmio_write(per + PER_TIMER + 0x20, 0x10);
	mmio_write(per + PER_TIMER + 0x0c, 1);
	mmio_write(per + PER_TIMER + 0x04, 0x80);
}
#endif
