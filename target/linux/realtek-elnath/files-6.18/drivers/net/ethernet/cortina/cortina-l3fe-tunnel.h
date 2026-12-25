/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: FAMILY */
/* cortina-l3fe-tunnel.h - 4in6 (DS-Lite) tunnel WAN in the L3FE/L3PE */
#ifndef _CORTINA_L3FE_TUNNEL_H
#define _CORTINA_L3FE_TUNNEL_H

#include "flow_tunnel.h"

#define CN_TUN_SLOTS		4	/* the silicon has 16; one per 4in6 WAN */
/* Tunnel n is L3-IF entry 16 + n; a flow names it 32 + n. */
#define CN_TUN_FLOW_IF(slot)	(0x20 + (slot))
#define CN_TUN_AN_SEL		2	/* the outer frame leaves with the WAN MAC */
/* Its decap rule: an even/odd pair of WAN-half classifier rows, 4..11 in all. Rows 0..2 are cortina-ni-rx.c's,
 * 3 and L3FE_CLS_KEY_ROW_WAN_CTL cortina-l3fe.c's. */
#define CN_TUN_CLS_ROW(slot)	(4 + 2 * (slot))

extern const struct flow_tunnel_table cn_tunnels;	/* its @hw is the NE window */

#endif /* _CORTINA_L3FE_TUNNEL_H */
