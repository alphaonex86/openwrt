/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: FAMILY */
/* LAN loop detection (flowcore lan_loop.h) with the Luna switch's RLDP engine where the die has it. */
#ifndef _LUNA_LOOP_H
#define _LUNA_LOOP_H

#include "lan_loop.h"

struct luna_sw_map;

struct lan_loop *luna_loop_attach(struct device *dev, struct net_device *ndev,
				  void __iomem *sw, const struct luna_sw_map *map,
				  const struct lan_loop_ops *ops);

#endif /* _LUNA_LOOP_H */
