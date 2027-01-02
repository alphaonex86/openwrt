/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* LAN loop detection, common to every Ethernet shell (lan_loop.c). */
#ifndef _LAN_LOOP_H
#define _LAN_LOOP_H

#include <linux/etherdevice.h>
#include <linux/netdevice.h>
#include <linux/types.h>

struct lan_loop;

/* What the shell does for the worker (process context).
 * @gate: take copper @port down (MAC link and PHY power) or let it up again;
 *        the shell keeps an administratively locked port down either way.
 * @xmit: send @skb, which it consumes, out of LAN @port only. Not needed with an engine. */
struct lan_loop_ops {
	int (*gate)(struct net_device *ndev, unsigned int port, bool down);
	int (*xmit)(struct net_device *ndev, struct sk_buff *skb, unsigned int port);
};

/* A switch that probes its ports itself, instead of the CPU probe.
 * @read: -> the ports to take down since the last read, none of them in @blocked. */
struct lan_loop_engine {
	u16 ethertype;
	int (*arm)(void *hw, bool on);
	u32 (*read)(void *hw, bool on, u32 blocked);
	void (*rearm)(void *hw, u32 ports, bool on);
};

struct lan_loop *lan_loop_attach(struct device *dev, struct net_device *ndev, u32 lan_ports,
				 const struct lan_loop_ops *ops,
				 const struct lan_loop_engine *engine, void *hw);
void lan_loop_start(struct lan_loop *l);
void lan_loop_rx(struct lan_loop *l, const u8 *f, unsigned int len, unsigned int rx_port);
bool lan_loop_port_down(struct lan_loop *l, unsigned int port);

/* The address the LAN knows us by: the bridge's over @ndev, else its own. RCU read side. */
static inline const u8 *lan_loop_own_addr(struct net_device *ndev)
{
	struct net_device *br = netdev_master_upper_dev_get_rcu(ndev);

	return br ? br->dev_addr : ndev->dev_addr;
}

/* A received frame whose source @sa is ours: the port's own address (a switch engine probes with it) or the bridge's. */
static inline bool lan_loop_own_frame(struct net_device *ndev, const u8 *sa)
{
	return ether_addr_equal(sa, ndev->dev_addr) || ether_addr_equal(sa, lan_loop_own_addr(ndev));
}

#endif /* _LAN_LOOP_H */
