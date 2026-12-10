/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* eth_cpu_host.h -- LAN hosts behind the CPU port (WiFi stations) offloaded like wired ones. While the bridge holds
 * a host on a port of our bridge that is not the engine's, the chip takes the engine's L2 row of its MAC on the CPU
 * port, so the L3 engine routes its downstream flows; the row is given back when the bridge deletes the entry
 * (hostapd does at disassoc; ageing) or moves it onto the engine's port. Such a routed frame reaches the CPU through
 * the WAN port, already rewritten; it is handed to the bridge once conntrack proves it belongs to a flow we offloaded
 * (no descriptor bit tells it from a frame of the fibre), straight to the bridge port holding the host, as the engine
 * would have: the bridge's own forward is not paid per frame. Anything else is left to the WAN netdev.
 */
#ifndef ETH_CPU_HOST_H
#define ETH_CPU_HOST_H

#include <linux/etherdevice.h>
#include <linux/netdevice.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include "eth_arp_rows.h"
#include "eth_rx_routed.h"

/* A flow conntrack proved offloaded, trusted without asking again until @until (jiffies): direct-mapped by the flow's
 * hash, so a frame pays the siphashed conntrack lookup once a second per flow, not once per frame. */
#define ETH_CPU_HOST_PROVEN	64
#define ETH_CPU_HOST_PROVEN_FOR	HZ

struct eth_cpu_host_proven {
	struct eth_l4_tuple	t;
	unsigned long		until;
	int			port;	/* ifindex of the bridge port holding its host, 0: unknown */
	u32			gen;	/* of the port table it was read from */
};

/* host MAC -> the bridge port the FDB put it on; replaced whole by the ordered work, read under RCU */
struct eth_cpu_host_ports {
	struct rcu_head	rcu;
	unsigned int	n;
	struct {
		u8	mac[ETH_ALEN];
		int	ifindex;
	} e[];
};

struct eth_cpu_host_ops {
	int (*take)(void *ctx, struct eth_l2_taken *t, const u8 *mac);	/* the row on the CPU port -> 0 */
	int (*give)(void *ctx, struct eth_l2_taken *t);			/* its ARP rows unbound, the row given back */
};

struct eth_cpu_host {
	const struct eth_cpu_host_ops *ops;
	void			*ctx;
	struct net_device	*lan, *wan;	/* the engine's ports */
	struct notifier_block	nb;
	struct workqueue_struct	*wq;
	struct eth_l2_taken	*row;		/* grown 8 by 8, touched only by the ordered work */
	unsigned int		n;
	int			br;		/* the bridge's ifindex, 0 before the first host */
	struct eth_cpu_host_ports __rcu *ports;
	u32			ports_gen;	/* bumped at each ports change: a proven flow reads its port again */
	u32			hash_seed;	/* of a routed frame's skb->hash */
	u32			fwd, miss, drop, err, proved;	/* proved: conntrack lookups */
	struct eth_cpu_host_proven proven[ETH_CPU_HOST_PROVEN];	/* touched only by the RX poll */
};

#if IS_REACHABLE(CONFIG_NF_CONNTRACK) && IS_ENABLED(CONFIG_NET_SWITCHDEV)
#include <linux/jhash.h>
#include <linux/random.h>
#include <net/switchdev.h>
#include <net/netfilter/nf_conntrack_core.h>

struct eth_cpu_host_ev {
	struct work_struct	work;
	struct eth_cpu_host	*h;
	int			br, port;
	bool			present;
	u8			mac[ETH_ALEN];
};

static inline int eth_cpu_host_set(struct eth_cpu_host *h, const u8 *mac, bool present)
{
	struct eth_l2_taken *t = NULL, *grown;
	unsigned int i;
	int ret;

	for (i = 0; i < h->n; i++) {
		if (h->row[i].taken && ether_addr_equal(h->row[i].mac, mac)) {
			t = &h->row[i];
			break;
		}
		if (!t && !h->row[i].taken)
			t = &h->row[i];
	}
	if (!present)
		return t && t->taken ? h->ops->give(h->ctx, t) : 0;
	if (t && t->taken)
		return 0;
	if (!t) {
		grown = krealloc_array(h->row, h->n + 8, sizeof(*grown), GFP_KERNEL);
		if (!grown)
			return -ENOMEM;
		memset(grown + h->n, 0, 8 * sizeof(*grown));
		h->row = grown;
		t = &grown[h->n];
		h->n += 8;
	}
	ret = h->ops->take(h->ctx, t, mac);
	if (ret && t->taken && h->ops->give(h->ctx, t))
		pr_err("eth-cpu-host: %pM: L2 row neither taken nor given back\n", mac);
	return ret;
}

/* The ordered work only: copy on write, sized to the hosts present. */
static inline int eth_cpu_host_port_set(struct eth_cpu_host *h, const u8 *mac, int ifindex)
{
	struct eth_cpu_host_ports *old = rcu_dereference_protected(h->ports, true), *new;
	unsigned int i, n = 0;

	new = kmalloc(struct_size(new, e, (old ? old->n : 0) + 1), GFP_KERNEL);
	if (!new)
		return -ENOMEM;
	for (i = 0; old && i < old->n; i++)
		if (!ether_addr_equal(old->e[i].mac, mac))
			new->e[n++] = old->e[i];
	if (ifindex) {
		ether_addr_copy(new->e[n].mac, mac);
		new->e[n++].ifindex = ifindex;
	}
	new->n = n;
	rcu_assign_pointer(h->ports, new);
	WRITE_ONCE(h->ports_gen, h->ports_gen + 1);
	if (old)
		kfree_rcu(old, rcu);
	return 0;
}

static inline int eth_cpu_host_port_of(struct eth_cpu_host *h, const u8 *mac)
{
	struct eth_cpu_host_ports *p = rcu_dereference(h->ports);
	unsigned int i;

	for (i = 0; p && i < p->n; i++)
		if (ether_addr_equal(p->e[i].mac, mac))
			return p->e[i].ifindex;
	return 0;
}

static inline void eth_cpu_host_work(struct work_struct *w)
{
	struct eth_cpu_host_ev *ev = container_of(w, struct eth_cpu_host_ev, work);
	struct eth_cpu_host *h = ev->h;
	int ret = eth_cpu_host_set(h, ev->mac, ev->present);

	/* Without its port a host's frames take the bridge: slower, still delivered. */
	if (eth_cpu_host_port_set(h, ev->mac, ret || !ev->present ? 0 : ev->port))
		pr_warn_ratelimited("eth-cpu-host: %pM: port not recorded (-ENOMEM): its frames take the bridge\n",
				    ev->mac);
	if (ret) {
		h->err++;
		pr_warn_ratelimited("eth-cpu-host: %pM %s failed (%d): its downstream stays on the CPU path\n",
				    ev->mac, ev->present ? "take" : "release", ret);
	} else if (ev->present) {
		WRITE_ONCE(h->br, ev->br);
	}
	kfree(ev);
}

static inline bool eth_cpu_host_engine_port(struct eth_cpu_host *h, struct net_device *dev)
{
	return dev == h->lan || netdev_has_upper_dev_all_rcu(h->lan, dev) ||
	       (h->wan && (dev == h->wan || netdev_has_upper_dev_all_rcu(h->wan, dev)));
}

/* Bridge FDB, atomic context: an entry on another port of our bridge -> present; deleted or on ours -> gone. */
static inline int eth_cpu_host_event(struct notifier_block *nb, unsigned long event, void *ptr)
{
	struct eth_cpu_host *h = container_of(nb, struct eth_cpu_host, nb);
	struct switchdev_notifier_fdb_info *fi = ptr;
	struct net_device *dev = switchdev_notifier_info_to_dev(ptr), *br;
	struct eth_cpu_host_ev *ev;

	if ((event != SWITCHDEV_FDB_ADD_TO_DEVICE && event != SWITCHDEV_FDB_DEL_TO_DEVICE) || fi->is_local ||
	    !is_valid_ether_addr(fi->addr))
		return NOTIFY_DONE;
	br = netdev_master_upper_dev_get_rcu(dev);
	if (!br || !netif_is_bridge_master(br) || !netdev_has_upper_dev_all_rcu(h->lan, br))
		return NOTIFY_DONE;
	ev = kzalloc(sizeof(*ev), GFP_ATOMIC);
	if (!ev) {
		h->err++;
		return NOTIFY_DONE;
	}
	INIT_WORK(&ev->work, eth_cpu_host_work);
	ev->h = h;
	ev->br = br->ifindex;
	ev->port = dev->ifindex;
	ev->present = event == SWITCHDEV_FDB_ADD_TO_DEVICE && !eth_cpu_host_engine_port(h, dev);
	ether_addr_copy(ev->mac, fi->addr);
	queue_work(h->wq, &ev->work);
	return NOTIFY_DONE;
}

static inline bool eth_l4_tuple_equal(const struct eth_l4_tuple *a, const struct eth_l4_tuple *b)
{
	return a->saddr == b->saddr && a->daddr == b->daddr && a->sport == b->sport && a->dport == b->dport &&
	       a->proto == b->proto;
}

/* -> true: conntrack holds @l4 as an ORIGINAL-direction flow we offloaded. */
static inline bool eth_cpu_host_offloaded(struct eth_cpu_host *h, struct net_device *br, const struct eth_l4_tuple *l4)
{
	struct nf_conntrack_tuple t = {};
	struct nf_conntrack_tuple_hash *th;
	bool offloaded;

	h->proved++;
	t.src.l3num = AF_INET;
	t.src.u3.ip = htonl(l4->daddr);
	t.src.u.all = htons(l4->dport);
	t.dst.u3.ip = htonl(l4->saddr);
	t.dst.u.all = htons(l4->sport);
	t.dst.protonum = l4->proto;
	t.dst.dir = IP_CT_DIR_ORIGINAL;
	th = nf_conntrack_find_get(dev_net(br), &nf_ct_zone_dflt, &t);
	if (!th)
		return false;
	offloaded = NF_CT_DIRECTION(th) == IP_CT_DIR_ORIGINAL &&
		    test_bit(IPS_OFFLOAD_BIT, &nf_ct_tuplehash_to_ctrack(th)->status);
	nf_ct_put(nf_ct_tuplehash_to_ctrack(th));
	return offloaded;
}

/* Into the port's own transmit, as the stack would after the bridge's forward. -> NET_XMIT_*. */
static inline int eth_cpu_host_port_xmit(struct sk_buff *skb, struct net_device *port)
{
	const struct net_device_ops *ops = port->netdev_ops;
	struct netdev_queue *txq;
	netdev_tx_t rc = NETDEV_TX_BUSY;
	u16 q = ops->ndo_select_queue ? ops->ndo_select_queue(port, skb, NULL) : 0;

	if (q >= port->real_num_tx_queues)
		q = 0;
	skb_set_queue_mapping(skb, q);
	txq = netdev_get_tx_queue(port, q);
	local_bh_disable();	/* the queue lock is taken with softirqs off everywhere else */
	__netif_tx_lock(txq, smp_processor_id());
	if (!netif_xmit_frozen_or_stopped(txq))
		rc = ops->ndo_start_xmit(skb, port);
	__netif_tx_unlock(txq);
	local_bh_enable();
	if (dev_xmit_complete(rc))
		return rc == NETDEV_TX_OK ? NET_XMIT_SUCCESS : NET_XMIT_DROP;
	kfree_skb(skb);		/* a stopped queue: the bridge would have dropped it too */
	return NET_XMIT_DROP;
}

/* -> true: a downstream frame the engine routed to a CPU-port host (skb->data at its Ethernet header), handed to
 * its bridge port, or to the bridge when the port is unknown. */
static inline bool eth_cpu_host_rx(struct eth_cpu_host *h, struct sk_buff *skb)
{
	int ifindex = READ_ONCE(h->br);
	struct eth_cpu_host_proven *p;
	struct eth_l4_tuple l4;
	struct net_device *br, *port;
	u32 hash, gen;
	int rc;

	if (!ifindex)
		return false;
	rcu_read_lock();
	br = dev_get_by_index_rcu(dev_net(h->lan), ifindex);
	if (!br || !(br->flags & IFF_UP) || !eth_rx_routed_tuple(skb->data, skb->len, br->dev_addr, &l4))
		goto pass;
	hash = jhash_3words(l4.saddr, l4.daddr, (u32)l4.sport << 16 | l4.dport, h->hash_seed ^ l4.proto);
	p = &h->proven[hash % ETH_CPU_HOST_PROVEN];
	gen = READ_ONCE(h->ports_gen);
	if (!eth_l4_tuple_equal(&p->t, &l4) || !time_before(jiffies, p->until)) {
		if (!eth_cpu_host_offloaded(h, br, &l4)) {
			h->miss++;
			goto pass;
		}
		p->t = l4;
		p->until = jiffies + ETH_CPU_HOST_PROVEN_FOR;
		p->gen = gen - 1;	/* a new proof reads its port */
	}
	if (p->gen != gen) {
		p->port = eth_cpu_host_port_of(h, skb->data);
		p->gen = gen;
	}
	port = p->port ? dev_get_by_index_rcu(dev_net(h->lan), p->port) : NULL;
	if (port && (!(port->flags & IFF_UP) || netdev_master_upper_dev_get_rcu(port) != br))
		port = NULL;
	skb->dev = port ?: br;
	skb_reset_mac_header(skb);
	skb->protocol = htons(ETH_P_IP);
	/* The tuple is in hand: without it the WiFi queue dissects and siphashes every frame again. */
	skb_set_hash(skb, hash, PKT_HASH_TYPE_L4);
	/* once: net_xmit_eval() evaluates its argument twice */
	rc = port ? eth_cpu_host_port_xmit(skb, port) : dev_queue_xmit(skb);
	if (net_xmit_eval(rc))
		h->drop++;
	else
		h->fwd++;
	rcu_read_unlock();
	return true;
pass:
	rcu_read_unlock();
	return false;
}

/* -> 0, or why the hosts behind the CPU port stay on the CPU path. */
static inline int eth_cpu_host_start(struct eth_cpu_host *h)
{
	int ret;

	h->hash_seed = get_random_u32();
	h->wq = alloc_ordered_workqueue("eth-cpu-host", 0);
	if (!h->wq)
		return -ENOMEM;
	h->nb.notifier_call = eth_cpu_host_event;
	ret = register_switchdev_notifier(&h->nb);
	if (ret) {
		destroy_workqueue(h->wq);
		h->wq = NULL;
	}
	return ret;
}

/* Every row given back -> 0, or the first give's error (those rows stay). */
static inline int eth_cpu_host_stop(struct eth_cpu_host *h)
{
	unsigned int i;
	int ret = 0;

	if (!h->wq)
		return 0;
	unregister_switchdev_notifier(&h->nb);
	destroy_workqueue(h->wq);	/* runs the queued events first */
	h->wq = NULL;
	WRITE_ONCE(h->br, 0);
	memset(h->proven, 0, sizeof(h->proven));
	kfree_rcu(rcu_dereference_protected(h->ports, true), rcu);
	RCU_INIT_POINTER(h->ports, NULL);
	for (i = 0; i < h->n; i++)
		if (h->row[i].taken)
			ret = h->ops->give(h->ctx, &h->row[i]) ?: ret;
	if (!ret) {
		kfree(h->row);
		h->row = NULL;
		h->n = 0;
	}
	return ret;
}
#else
static inline bool eth_cpu_host_rx(struct eth_cpu_host *h, struct sk_buff *skb)
{
	return false;
}

static inline int eth_cpu_host_start(struct eth_cpu_host *h)
{
	return -EOPNOTSUPP;	/* no conntrack or switchdev in this kernel */
}

static inline int eth_cpu_host_stop(struct eth_cpu_host *h)
{
	return 0;
}
#endif
#endif
