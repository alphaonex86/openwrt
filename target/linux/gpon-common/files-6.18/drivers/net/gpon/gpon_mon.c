// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CORE, not in the STRICT subset */
/* gpon_mon.c -- gponmon0: every PLOAM and OMCI PDU as an Ethernet frame for packet sockets
 * (tcpdump, Wireshark), never printk. Down by default; while down a PDU costs one flag test.
 * Control plane only: the GEM data path never passes here. */
#include <linux/etherdevice.h>
#include <linux/export.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include "gpon_mon.h"

static struct net_device *gpon_mon;

static netdev_tx_t gpon_mon_xmit(struct sk_buff *skb, struct net_device *dev)
{
	dev_kfree_skb_any(skb);
	return NETDEV_TX_OK;
}

static const struct net_device_ops gpon_mon_ops = {
	.ndo_start_xmit = gpon_mon_xmit,
};

static void gpon_mon_setup(struct net_device *dev)
{
	ether_setup(dev);
	dev->netdev_ops = &gpon_mon_ops;
	/* Receive-only: no ARP, no IPv6 address, no multicast report of its own,
	 * so a capture holds the control plane and nothing else. */
	dev->flags = (dev->flags | IFF_NOARP) & ~IFF_MULTICAST;
	dev->priv_flags |= IFF_NO_QUEUE | IFF_NO_ADDRCONF;
}

void gpon_mon_frame(enum gpon_mon_proto proto, int upstream, const u8 *pdu, int len)
{
	struct net_device *dev = READ_ONCE(gpon_mon);
	struct sk_buff *skb;

	if (!dev || !netif_running(dev) || !pdu || len <= 0)
		return;
	skb = netdev_alloc_skb(dev, GPON_MON_HDR + len);
	if (!skb) {
		dev_core_stats_rx_dropped_inc(dev);
		return;
	}
	gpon_mon_encap(skb_put(skb, GPON_MON_HDR + len), proto, upstream, pdu, len);
	skb->protocol = eth_type_trans(skb, dev);
	netif_rx(skb);
}
EXPORT_SYMBOL_GPL(gpon_mon_frame);

int gpon_mon_register(void)
{
	struct net_device *dev = alloc_netdev(0, "gponmon%d", NET_NAME_ENUM, gpon_mon_setup);
	int ret;

	if (!dev)
		return -ENOMEM;
	eth_hw_addr_random(dev);
	ret = register_netdev(dev);
	if (ret) {
		free_netdev(dev);
		return ret;
	}
	WRITE_ONCE(gpon_mon, dev);
	return 0;
}
EXPORT_SYMBOL_GPL(gpon_mon_register);

/* The caller has stopped every gpon_mon_frame() producer. */
void gpon_mon_unregister(void)
{
	struct net_device *dev = gpon_mon;

	if (!dev)
		return;
	WRITE_ONCE(gpon_mon, NULL);
	unregister_netdev(dev);
	free_netdev(dev);
}
EXPORT_SYMBOL_GPL(gpon_mon_unregister);
