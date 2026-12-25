/* SPDX-License-Identifier: GPL-2.0-or-later */
/* TIER: CORE, not in the STRICT subset */
/*
 * gpon_olt_pon.h -- each PON link of an OLT as a netdev pon<N>, registered through the netdev contract, whatever runs
 * the PON MAC (a chip driver, a node over Ethernet): its carrier is the caller's word on the link (polled), ethtool
 * -S reads the caller's counters, -d its registers, -m its optical module, when it has them. Without a CPU data path
 * (the PON's frames cross the board's switch) a frame sent on it is dropped and counted. A link's laser is the
 * device's tx-disable-gpios line of its index, when the board wires one: lit here, as stock lights a PON only once
 * its sender is on, and off again when the device goes.
 */
#ifndef GPON_OLT_PON_H
#define GPON_OLT_PON_H

#include <linux/types.h>

struct device;
struct eth_stat;
struct net_device;
struct sk_buff;

#define GPON_OLT_PON_MODULE_CHUNK	16	/* the most bytes one module_read() is asked */

/* What the OLT gives its PON netdevs; called in process context, only module_read may sleep long. */
struct gpon_olt_pon_chip {
	/* 1 when the link's downstream sends and its path to the switch is up, 0 when not, -ENODEV once the hardware
	 * is stopped: it is not asked again */
	int (*link_up)(void *chip, unsigned int link);
	const struct eth_stat *stats;	/* the link's counters; read_stats fills their values in this order */
	unsigned int n_stats;
	void (*read_stats)(void *chip, unsigned int link, u64 *data);
	/* optional (NULL: ethtool -d is not supported): the words it dumps, in this order */
	u32 (*rd)(void *chip, u32 off);
	const u32 *regs;
	unsigned int n_regs;
	/* optional (NULL: ethtool -m is not supported): @len bytes at @off of I2C address @addr (0x50, 0x51);
	 * 0 with all of them read, or an error */
	int (*module_read)(void *chip, unsigned int link, u8 addr, u8 off, u8 *buf, unsigned int len);
};

/* The CPU data path of the host's one PON link, complete. xmit sends @skb and consumes it whatever it answers (0, else
 * the frame is counted as dropped); lower gives the netdev whose wire carries the link's frames as they are, so its
 * hardware offloads the link's flows (NULL: not there yet; called under RTNL or RCU); registered gives the link's
 * netdev, which the caller hands the received frames. */
struct gpon_olt_pon_path {
	int (*xmit)(struct sk_buff *skb);
	struct net_device *(*lower)(void);
	void (*registered)(struct net_device *ndev);
};

/* before the PON registers */
void gpon_olt_pon_path_set(const struct gpon_olt_pon_path *path);

/* 0, or -EPROBE_DEFER while the board's laser lines have no driver yet: asked before the chip's bring-up, which a
 * deferral at registration would repeat. */
int gpon_olt_pon_lasers_ready(struct device *dev);
/* Once the ops can be called, with every link's downstream sender on where the host drives it; devm-managed under
 * @dev; @pc and @chip outlive it. */
int gpon_olt_pon_register(struct device *dev, const struct gpon_olt_pon_chip *pc, void *chip, unsigned int n_links);

#endif /* GPON_OLT_PON_H */
