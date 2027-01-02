// SPDX-License-Identifier: GPL-2.0-only
/* TIER: FAMILY */
/*
 * luna_loop.c -- the Luna half of LAN loop detection (flowcore lan_loop.c).
 *
 * A die with the switch's RLDP engine (sw_map->rldp_ports: RTL9602C, RTL9607C)
 * has the switch probe each LAN port and latch the port its probe came back on.
 * A die without one (RTL9603CVD) gets the common CPU probe.
 */
#include <linux/device.h>
#include <linux/etherdevice.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/slab.h>
#include "luna_eth_regs.h"
#include "luna_loop.h"
#include "lan_loop_logic.h"

/* The switch RLDP engine [tier 3, the RTL9602C and RTL9607C register maps]. */
#define RLDP_CTRL	0x1A000	/* bit 0: the engine runs			*/
#define RLDP_CHECK	0x1A004	/* [23:8] probe period (ms), [7:0] count	*/
#define RLDP_HOLD	0x1A008	/* the same pair while a loop stands	*/
#define RLDP_MAGIC_HI	0x1A014	/* magic octets 0..1: tells our probes apart	*/
#define RLDP_MAGIC_LO	0x1A018	/* magic octets 2..5			*/
#define RLDP_TX_EN	0x1A01C	/* bit per port: the engine probes it	*/
#define RLDP_ENTER	0x1A020	/* bit per port, write 1 to clear: a loop began	*/
#define RLDP_LEAVE	0x1A024	/* bit per port, write 1 to clear: it ended	*/
#define RLDP_LOOPING	0x1A028	/* bit per port: looping now		*/
#define RLDP_PNUM	0x1A02C	/* per port: the port its probe came back on	*/
#define RLDP_TIMING	((2000u << 8) | 4)	/* the init value of both pairs	*/
#define RLDP_ETHERTYPE	0x8899	/* the Realtek protocol ethertype the engine's probe carries */

struct luna_loop {
	struct net_device		*ndev;
	void __iomem			*sw;
	const struct luna_sw_map	*map;
	u32				lan;
	u8				addr[ETH_ALEN];	/* the address the engine probes from */
};

/* Read-modify-write @mask of engine register @reg, then read it back. */
static int loop_set(struct luna_loop *l, u32 reg, u32 mask, u32 val)
{
	u32 back;

	iowrite32((ioread32(l->sw + reg) & ~mask) | (val & mask), l->sw + reg);
	back = ioread32(l->sw + reg);
	if ((back & mask) == (val & mask))
		return 0;
	netdev_err(l->ndev, "loop detection FAILED: switch engine register %#x reads %08x, %08x was written under %08x\n",
		   reg, back, val, mask);
	return -EIO;
}

/* The engine sends from the switch's address (all-zero until set) with that
 * address as its magic. The netdev's address may change after the start (the
 * unit's own MAC is set once provisioned): a stale one sends probes no loop
 * test recognises, so every period follows it. */
static int loop_engine_addr(struct luna_loop *l)
{
	u8 mac[ETH_ALEN];
	u32 hi, lo;
	int rc;

	ether_addr_copy(mac, l->ndev->dev_addr);
	if (ether_addr_equal(mac, l->addr))
		return 0;
	hi = mac[0] << 8 | mac[1];
	lo = (u32)mac[2] << 24 | mac[3] << 16 | mac[4] << 8 | mac[5];
	rc = loop_set(l, l->map->switch_mac, 0xffff, hi);
	rc = rc ?: loop_set(l, l->map->switch_mac + 4, ~0u, lo);
	rc = rc ?: loop_set(l, RLDP_MAGIC_HI, 0xffff, hi);
	rc = rc ?: loop_set(l, RLDP_MAGIC_LO, ~0u, lo);
	if (!rc)
		ether_addr_copy(l->addr, mac);
	return rc;
}

static int loop_engine_arm(void *hw, bool on)
{
	struct luna_loop *l = hw;
	u32 ports = GENMASK(l->map->rldp_ports - 1, 0);
	int rc;

	rc = loop_engine_addr(l);
	rc = rc ?: loop_set(l, RLDP_CHECK, GENMASK(23, 0), RLDP_TIMING);
	rc = rc ?: loop_set(l, RLDP_HOLD, GENMASK(23, 0), RLDP_TIMING);
	rc = rc ?: loop_set(l, RLDP_TX_EN, ports, l->lan);
	if (rc)
		return rc;
	iowrite32(ports, l->sw + RLDP_ENTER);
	iowrite32(ports, l->sw + RLDP_LEAVE);
	return loop_set(l, RLDP_CTRL, BIT(0), on);
}

/* -> the ports the engine reports looped since the last read. A release cycles
 * the engine so a loop still standing then is latched again. */
static u32 loop_engine_read(void *hw, bool on, u32 blocked)
{
	struct luna_loop *l = hw;
	u32 looped;

	if (on)
		loop_engine_addr(l);
	if (loop_set(l, RLDP_CTRL, BIT(0), on) || !on)
		return 0;
	looped = (ioread32(l->sw + RLDP_ENTER) | ioread32(l->sw + RLDP_LOOPING)) & l->lan;
	iowrite32(looped, l->sw + RLDP_ENTER);
	return lan_loop_engine_to_block(looped, ioread32(l->sw + RLDP_PNUM),
					l->map->rldp_pnum_bits, l->lan, blocked);
}

static void loop_engine_rearm(void *hw, u32 ports, bool on)
{
	struct luna_loop *l = hw;

	iowrite32(ports, l->sw + RLDP_ENTER);
	iowrite32(ports, l->sw + RLDP_LEAVE);
	if (!loop_set(l, RLDP_CTRL, BIT(0), 0))
		loop_set(l, RLDP_CTRL, BIT(0), on);
}

static const struct lan_loop_engine luna_loop_engine = {
	.ethertype	= RLDP_ETHERTYPE,
	.arm		= loop_engine_arm,
	.read		= loop_engine_read,
	.rearm		= loop_engine_rearm,
};

struct lan_loop *luna_loop_attach(struct device *dev, struct net_device *ndev,
				  void __iomem *sw, const struct luna_sw_map *map,
				  const struct lan_loop_ops *ops)
{
	u32 lan = GENMASK(map->n_copper - 1, 0);
	struct luna_loop *l;

	if (!map->rldp_ports || !map->rldp_pnum_bits || !map->switch_mac)
		return lan_loop_attach(dev, ndev, lan, ops, NULL, NULL);
	l = devm_kzalloc(dev, sizeof(*l), GFP_KERNEL);
	if (!l)
		return NULL;
	l->ndev = ndev;
	l->sw = sw;
	l->map = map;
	l->lan = lan & GENMASK(map->rldp_ports - 1, 0);
	return lan_loop_attach(dev, ndev, l->lan, ops, &luna_loop_engine, l);
}
EXPORT_SYMBOL_GPL(luna_loop_attach);

MODULE_LICENSE("GPL");
