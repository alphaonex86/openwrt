// SPDX-License-Identifier: GPL-2.0-only
/* TIER: FAMILY */
/* See cortina_l3fe_logic.h. */
#include <linux/string.h>
#include <linux/types.h>

#include "cortina_l3fe_logic.h"

void l3fe_router_macs_pick(struct l3fe_router_macs *macs, const u8 *eth, const u8 *bridge, const u8 *pon)
{
	memset(macs, 0, sizeof(*macs));
	memcpy(macs->lan, bridge ? bridge : eth, sizeof(macs->lan));
	if (pon)
		memcpy(macs->wan, pon, sizeof(macs->wan));
}
