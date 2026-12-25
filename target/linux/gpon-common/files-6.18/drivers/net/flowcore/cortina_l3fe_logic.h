/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: FAMILY */
/* cortina_l3fe_logic.h -- logic hoisted out of cortina-l3fe.c */
#ifndef _CORTINA_L3FE_LOGIC_H
#define _CORTINA_L3FE_LOGIC_H

#include <linux/types.h>

/* The MACs the L3FE routes for and rewrites egress frames to. All zero = none, no table entry. */
struct l3fe_router_macs {
	u8 lan[6];
	u8 wan[6];
};

/* LAN = the bridge above eth0, eth0 itself without one (@bridge NULL); WAN = gpon0, none before it exists (@pon NULL) */
void l3fe_router_macs_pick(struct l3fe_router_macs *macs, const u8 *eth, const u8 *bridge, const u8 *pon);

#endif /* _CORTINA_L3FE_LOGIC_H */
