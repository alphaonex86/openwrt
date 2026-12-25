/* SPDX-License-Identifier: GPL-2.0-or-later */
/* TIER: CHIP */
#ifndef RTL8277C_NODE_H
#define RTL8277C_NODE_H

#include "gpon_olt_node.h"

#define RTL8277C_NODE_LASER_PIN	0x4b	/* the node's pin that lights the PON (stock G01) */

extern const struct gpon_olt_node_step rtl8277c_node_boot[];
extern const unsigned int rtl8277c_node_boot_n;

#endif /* RTL8277C_NODE_H */
