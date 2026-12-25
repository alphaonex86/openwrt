// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CHIP */
/*
 * rtl8277c_node.c -- the RTL8277C host's PON node link: the common session (gpon_olt_node_net.c) on the netdev
 * cabled to the node (module parameter "netdev", its DT label) with the chip's boot table.
 */
#include <linux/init.h>
#include <linux/module.h>

#include "rtl8277c_node.h"

static char *netdev = "node";
module_param(netdev, charp, 0444);
MODULE_PARM_DESC(netdev, "the netdev cabled to the PON node (its DT label)");

const u16 gpon_olt_node_laser_pin = RTL8277C_NODE_LASER_PIN;

static int __init rtl8277c_node_init(void)
{
	return gpon_olt_node_net_start(netdev, rtl8277c_node_boot, rtl8277c_node_boot_n);
}
device_initcall(rtl8277c_node_init);
MODULE_DESCRIPTION("RTL8277C host <-> PON node link");
MODULE_LICENSE("GPL");
