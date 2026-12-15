// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CORE, not in the STRICT subset */
/*
 * gpon_olt_node_net.c -- the PON node link session (gpon_olt_node.c) on the standard packet interface: the node's
 * EtherType frames from its netdev feed it, a 100 ms tick retries and rediscovers, /proc/gpon_olt_node shows it.
 * Until the netdev registers the link waits and says so once. One node per host.
 */
#include <linux/etherdevice.h>
#include <linux/jiffies.h>
#include <linux/netdevice.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/timer.h>

#include "gpon_olt_node.h"

#define TICK_MS	100

static const char *netdev;

static struct {
	spinlock_t lock;
	struct timer_list tick;
	struct net_device *dev;		/* held while attached */
	struct gpon_olt_node link;
	atomic64_t tx_fail;
	const struct gpon_olt_node_step *steps;
	unsigned int n_steps;
} nd;

static void node_send(struct net_device *dev, const u8 *frame, unsigned int len)
{
	struct sk_buff *skb = alloc_skb(LL_RESERVED_SPACE(dev) + len, GFP_ATOMIC);

	if (!skb) {
		atomic64_inc(&nd.tx_fail);
		net_warn_ratelimited("gpon_olt_node: no skb for a node frame\n");
		return;
	}
	skb_reserve(skb, LL_RESERVED_SPACE(dev));
	skb_put_data(skb, frame, len);
	skb_reset_mac_header(skb);
	skb->dev = dev;
	skb->protocol = htons(GPON_OLT_NODE_ETH_P);
	if (dev_queue_xmit(skb) != NET_XMIT_SUCCESS) {
		atomic64_inc(&nd.tx_fail);
		net_warn_ratelimited("gpon_olt_node: %s refused a node frame\n", dev->name);
	}
}

/* One frame from the node or a tick (@rx NULL), under the lock; the answer goes out after it, never under it. */
static void node_step(const u8 *rx, unsigned int rx_len)
{
	u8 tx[GPON_OLT_NODE_TX_LEN];
	struct net_device *dev;
	unsigned int len = 0;

	spin_lock_bh(&nd.lock);
	dev = nd.dev;
	if (dev && netif_running(dev)) {
		len = gpon_olt_node_poll(&nd.link, rx, rx_len, jiffies_to_msecs(jiffies), tx);
		dev_hold(dev);
	} else {
		dev = NULL;
	}
	if (nd.link.note) {
		if (!strcmp(nd.link.note, "node shell"))
			pr_info("gpon_olt_node: node: %s\n", nd.link.text);
		else
			pr_warn("gpon_olt_node: %s (step %u of %u)\n", nd.link.note, nd.link.step, nd.link.n_steps);
		nd.link.note = NULL;
	}
	spin_unlock_bh(&nd.lock);
	if (!dev)
		return;
	if (len)
		node_send(dev, tx, len);
	dev_put(dev);
}

static int node_rcv(struct sk_buff *skb, struct net_device *dev, struct packet_type *pt, struct net_device *orig)
{
	skb = skb_share_check(skb, GFP_ATOMIC);
	if (!skb)
		return NET_RX_DROP;
	if (dev == READ_ONCE(nd.dev) && !skb_linearize(skb)) {
		skb_push(skb, ETH_HLEN);	/* the session reads whole frames, header included */
		node_step(skb->data, skb->len);
	}
	kfree_skb(skb);
	return NET_RX_SUCCESS;
}

static struct packet_type node_pt = {
	.type = cpu_to_be16(GPON_OLT_NODE_ETH_P),
	.func = node_rcv,
};

static void node_tick(struct timer_list *t)
{
	node_step(NULL, 0);
	mod_timer(&nd.tick, jiffies + msecs_to_jiffies(TICK_MS));
}

static int node_event(struct notifier_block *nb, unsigned long event, void *ptr)
{
	struct net_device *dev = netdev_notifier_info_to_dev(ptr);

	if (strcmp(dev->name, netdev))
		return NOTIFY_DONE;
	spin_lock_bh(&nd.lock);
	if (event == NETDEV_REGISTER && !nd.dev) {
		dev_hold(dev);
		WRITE_ONCE(nd.dev, dev);
		gpon_olt_node_init(&nd.link, dev->dev_addr, nd.steps, nd.n_steps);
		pr_info("gpon_olt_node: on %s, seeking the node\n", dev->name);
	} else if (event == NETDEV_UNREGISTER && nd.dev == dev) {
		WRITE_ONCE(nd.dev, NULL);
		dev_put(dev);
		pr_warn("gpon_olt_node: %s gone, the node link is down\n", dev->name);
	}
	spin_unlock_bh(&nd.lock);
	return NOTIFY_DONE;
}

static struct notifier_block node_nb = { .notifier_call = node_event };

static const char *const link_state[] = { "seeking", "configuring", "ready" };

static int node_show(struct seq_file *s, void *v)
{
	struct gpon_olt_node l;
	bool attached;

	spin_lock_bh(&nd.lock);
	l = nd.link;
	attached = nd.dev;
	spin_unlock_bh(&nd.lock);
	if (!attached) {
		seq_printf(s, "netdev %s: not registered, no node link\n", netdev);
		return 0;
	}
	seq_printf(s, "netdev %s state %s step %u/%u node %pM dev_id %u\n", netdev, link_state[l.state], l.step,
		   nd.link.n_steps, l.node, l.dev_id);
	seq_printf(s, "tx %llu tx_fail %llu replies %llu refused %llu timeouts %llu lost %llu stray %llu avc %llu shell_lines %llu\n",
		   l.tx, (u64)atomic64_read(&nd.tx_fail), l.replies, l.refused, l.timeouts, l.lost, l.stray, l.avc, l.shell_lines);
	return 0;
}

int gpon_olt_node_net_start(const char *name, const struct gpon_olt_node_step *steps, unsigned int n_steps)
{
	int err;

	if (netdev) {
		pr_err("gpon_olt_node: one node per host, already on %s\n", netdev);
		return -EBUSY;
	}
	netdev = name;
	nd.steps = steps;
	nd.n_steps = n_steps;

	spin_lock_init(&nd.lock);
	timer_setup(&nd.tick, node_tick, 0);
	err = register_netdevice_notifier(&node_nb);	/* replays NETDEV_REGISTER for a netdev already there */
	if (err) {
		pr_err("gpon_olt_node: netdevice notifier: %d\n", err);
		return err;
	}
	if (!proc_create_single("gpon_olt_node", 0444, NULL, node_show)) {
		unregister_netdevice_notifier(&node_nb);
		pr_err("gpon_olt_node: /proc/gpon_olt_node not created\n");
		return -ENOMEM;
	}
	dev_add_pack(&node_pt);
	if (!nd.dev)
		pr_warn("gpon_olt_node: no netdev %s yet: the node link waits for it\n", netdev);
	mod_timer(&nd.tick, jiffies + msecs_to_jiffies(TICK_MS));
	return 0;
}

