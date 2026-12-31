/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* eth_mc_offload.h -- bridged IP multicast streams replicated by a socket accelerator. The bridge decides, this copies:
 * two bridge netfilter hooks see where it sends a stream (snooping, STP, VLAN, isolation applied), and a source, group
 * and TOS that left twice in a row by the same sockets becomes one hardware entry; no socket at all is a drop. A stream
 * the host listens to, tagged at either end, marked (tc or nft judges each of its frames: a policer) or leaving by
 * anything but our sockets stays on the CPU. An entry lives ETH_MC_LIFE and is learned again if the stream still flows,
 * so what no event reports (querier gone, timers, a filter rule) is followed too; an MDB or port change ends the
 * entries it concerns within ETH_MC_SETTLE.
 * LIMIT: the hardware key has no ingress socket. While an entry lives, the same source, group and TOS entering a socket
 * of another bridge is sent to the first bridge's sockets: keep one stream to one bridge. */
#ifndef _ETH_MC_OFFLOAD_H
#define _ETH_MC_OFFLOAD_H

#include <linux/if_vlan.h>
#include <linux/ip.h>
#include <linux/ipv6.h>
#include <linux/jhash.h>
#include <linux/netfilter.h>
#include <linux/netfilter_bridge.h>
#include <linux/rculist.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <net/dsfield.h>
#include <net/ipv6.h>
#include <net/switchdev.h>
#include "eth_flower_l2.h"

#define ETH_MC_BUCKETS		64
#define ETH_MC_FLOWS_MAX	512		/* streams followed at once; the ones above stay on the CPU */
#define ETH_MC_LIFE		(30 * HZ)
#define ETH_MC_SETTLE		(HZ / 10)	/* the bridge applies some port flags only after it announced them */

/* IPv4 addresses in the last 4 bytes */
struct eth_mc_key {
	struct in6_addr	src, dst;
	u8		tos;
	u8		v6;
};

/* What an accelerator implements; every member is mandatory. Called from one work item, may sleep. */
struct eth_mc_hw_ops {
	/* untagged frames of @k entering socket @in leave by the sockets of the bitmap @out, 0 = dropped */
	int	(*add)(void *hw, const struct eth_mc_key *k, unsigned int in, u8 out, u64 *entry);
	void	(*del)(void *hw, u64 entry);
};

enum eth_mc_state { ETH_MC_LEARN, ETH_MC_WANT, ETH_MC_ON, ETH_MC_REFUSED };

struct eth_mc_flow {
	struct hlist_node	node;
	struct eth_mc_key	key;
	u8			mac[ETH_ALEN];
	u8			state, in;
	int			bridge;		/* the ifindex of the bridge it crosses */
	u8			set, last;	/* the sockets this frame left by, and the frame before it */
	bool			seen, veto;	/* @last holds a frame; this one cannot be offloaded */
	unsigned long		until;
	u64			entry;
};

struct eth_mc_offload {
	const struct eth_mc_hw_ops *ops;
	void			*hw;
	struct eth_port_set	*ports;
	spinlock_t		lock;		/* the flows; only the work removes one */
	struct hlist_head	flow[ETH_MC_BUCKETS];
	unsigned int		n;
	struct delayed_work	work;
	struct nf_hook_ops	hook[2];
	struct notifier_block	nb, blocking_nb;
};

/* -> false: not a stream to follow (link-local and IGMP/MLD are the host's) */
static inline bool eth_mc_key_of(const struct sk_buff *skb, struct eth_mc_key *k)
{
	union { struct iphdr v4; struct ipv6hdr v6; } buf;
	const struct ipv6hdr *ip6;
	const struct iphdr *ip;

	memset(k, 0, sizeof(*k));
	if (skb->protocol == htons(ETH_P_IP)) {
		ip = skb_header_pointer(skb, 0, sizeof(*ip), &buf.v4);
		if (!ip || ip->version != 4 || !ipv4_is_multicast(ip->daddr) || ipv4_is_local_multicast(ip->daddr) ||
		    ip->protocol == IPPROTO_IGMP)
			return false;
		k->src.s6_addr32[3] = ip->saddr;
		k->dst.s6_addr32[3] = ip->daddr;
		k->tos = ip->tos;
		return true;
	}
	if (skb->protocol == htons(ETH_P_IPV6)) {
		ip6 = skb_header_pointer(skb, 0, sizeof(*ip6), &buf.v6);
		if (!ip6 || ip6->version != 6 || !ipv6_addr_is_multicast(&ip6->daddr) ||
		    IPV6_ADDR_MC_SCOPE(&ip6->daddr) <= IPV6_ADDR_SCOPE_LINKLOCAL ||
		    ip6->nexthdr == IPPROTO_HOPOPTS || ip6->nexthdr == IPPROTO_ICMPV6)
			return false;
		k->src = ip6->saddr;
		k->dst = ip6->daddr;
		k->tos = ipv6_get_dsfield(ip6);
		k->v6 = 1;
		return true;
	}
	return false;
}

static inline struct hlist_head *eth_mc_bucket(struct eth_mc_offload *o, const struct eth_mc_key *k)
{
	return &o->flow[jhash(k, sizeof(*k), 0) % ETH_MC_BUCKETS];
}

static inline struct eth_mc_flow *eth_mc_find(struct eth_mc_offload *o, const struct eth_mc_key *k)
{
	struct eth_mc_flow *f;

	hlist_for_each_entry(f, eth_mc_bucket(o, k), node)
		if (!memcmp(&f->key, k, sizeof(*k)))
			return f;
	return NULL;
}

/* A frame enters the bridge: the one before it has left by all its sockets. */
static inline unsigned int eth_mc_ingress(void *priv, struct sk_buff *skb, const struct nf_hook_state *st)
{
	struct eth_mc_offload *o = priv;
	struct net_device *br;
	struct eth_mc_flow *f;
	struct eth_mc_key k;
	int in;

	if (!is_multicast_ether_addr(eth_hdr(skb)->h_dest) || skb_vlan_tag_present(skb) || skb->mark ||
	    !eth_mc_key_of(skb, &k))
		return NF_ACCEPT;
	in = eth_l2_port_of(o->ports, st->in);
	br = netdev_master_upper_dev_get_rcu(st->in);
	if (in < 0 || !br)
		return NF_ACCEPT;
	spin_lock_bh(&o->lock);
	f = eth_mc_find(o, &k);
	if (!f) {
		f = o->n < ETH_MC_FLOWS_MAX ? kzalloc(sizeof(*f), GFP_ATOMIC) : NULL;
		if (!f)
			goto out;	/* the stream stays on the CPU, its next frame asks again */
		f->key = k;
		ether_addr_copy(f->mac, eth_hdr(skb)->h_dest);
		f->in = in;
		f->bridge = br->ifindex;
		f->until = jiffies + ETH_MC_LIFE;
		hlist_add_head_rcu(&f->node, eth_mc_bucket(o, &k));
		o->n++;
		queue_delayed_work(system_wq, &o->work, ETH_MC_LIFE);
		goto out;
	}
	if (f->state != ETH_MC_LEARN)
		goto out;
	if (f->veto || f->in != in || f->bridge != br->ifindex) {
		f->seen = false;
		f->in = in;
		f->bridge = br->ifindex;
	} else if (f->seen && f->set == f->last) {
		f->state = ETH_MC_WANT;
		mod_delayed_work(system_wq, &o->work, 0);
		goto out;
	} else {
		f->seen = true;
		f->last = f->set;
	}
	f->set = 0;
	f->veto = false;
out:
	spin_unlock_bh(&o->lock);
	return NF_ACCEPT;
}

/* The bridge sends a copy to one more port. */
static inline unsigned int eth_mc_egress(void *priv, struct sk_buff *skb, const struct nf_hook_state *st)
{
	struct eth_mc_offload *o = priv;
	struct eth_mc_flow *f;
	struct eth_mc_key k;
	int out;

	if (!eth_mc_key_of(skb, &k))
		return NF_ACCEPT;
	out = eth_l2_port_of(o->ports, st->out);
	spin_lock_bh(&o->lock);
	f = eth_mc_find(o, &k);
	if (f && f->state == ETH_MC_LEARN) {
		if (out < 0 || skb_vlan_tag_present(skb) || !is_multicast_ether_addr(eth_hdr(skb)->h_dest))
			f->veto = true;
		else
			f->set |= BIT(out);
	}
	spin_unlock_bh(&o->lock);
	return NF_ACCEPT;
}

/* The bridge device itself listens to @mac, or to everything; a bridge that is gone gets no entry either. */
static inline bool eth_mc_host_wants(int bridge, const u8 *mac)
{
	struct netdev_hw_addr *ha;
	struct net_device *br;
	bool wants = true;

	rcu_read_lock();
	br = dev_get_by_index_rcu(&init_net, bridge);
	if (br) {
		netif_addr_lock_bh(br);
		wants = br->flags & (IFF_PROMISC | IFF_ALLMULTI);
		netdev_for_each_mc_addr(ha, br)
			wants |= ether_addr_equal(ha->addr, mac);
		netif_addr_unlock_bh(br);
	}
	rcu_read_unlock();
	return wants;
}

static inline void eth_mc_flow_del(struct eth_mc_offload *o, struct eth_mc_flow *f)
{
	spin_lock_bh(&o->lock);
	hlist_del(&f->node);
	o->n--;
	spin_unlock_bh(&o->lock);
	if (f->state == ETH_MC_ON)
		o->ops->del(o->hw, f->entry);
	kfree(f);
}

static inline void eth_mc_install(struct eth_mc_offload *o, struct eth_mc_flow *f)
{
	int ret = -EBUSY;

	if (!eth_mc_host_wants(f->bridge, f->mac))
		ret = o->ops->add(o->hw, &f->key, f->in, f->last, &f->entry);
	if (ret && ret != -EBUSY)
		pr_warn_ratelimited("eth-mc: %pM: the hardware refused (%d): the stream stays on the CPU\n", f->mac, ret);
	spin_lock_bh(&o->lock);
	f->state = ret ? ETH_MC_REFUSED : ETH_MC_ON;
	spin_unlock_bh(&o->lock);
}

/* Walks without the lock (add and del may sleep): a new flow is published whole at a bucket's head
 * (hlist_add_head_rcu), and only this work removes one. */
static inline void eth_mc_work(struct work_struct *w)
{
	struct eth_mc_offload *o = container_of(to_delayed_work(w), struct eth_mc_offload, work);
	unsigned long now = jiffies, next = now + ETH_MC_LIFE;
	struct eth_mc_flow *f;
	struct hlist_node *n;
	unsigned int b;

	for (b = 0; b < ETH_MC_BUCKETS; b++) {
		hlist_for_each_entry_safe(f, n, &o->flow[b], node) {
			unsigned long until = READ_ONCE(f->until);

			if (time_after_eq(now, until)) {
				eth_mc_flow_del(o, f);
				continue;
			}
			if (READ_ONCE(f->state) == ETH_MC_WANT)
				eth_mc_install(o, f);
			if (time_before(until, next))
				next = until;
		}
	}
	if (READ_ONCE(o->n))
		queue_delayed_work(system_wq, &o->work, next - now);
}

/* The bridge changed a group's ports or a port: end the flows it concerns (all of them without @mac). */
static inline void eth_mc_changed(struct eth_mc_offload *o, const u8 *mac)
{
	unsigned long soon = jiffies + ETH_MC_SETTLE;
	struct eth_mc_flow *f;
	bool any = false;
	unsigned int b;

	spin_lock_bh(&o->lock);
	for (b = 0; b < ETH_MC_BUCKETS; b++)
		hlist_for_each_entry(f, &o->flow[b], node)
			if ((!mac || ether_addr_equal(f->mac, mac)) && time_after(f->until, soon)) {
				WRITE_ONCE(f->until, soon);
				any = true;
			}
	if (any)
		mod_delayed_work(system_wq, &o->work, ETH_MC_SETTLE);
	spin_unlock_bh(&o->lock);
}

static inline int eth_mc_event(struct eth_mc_offload *o, unsigned long event, void *ptr)
{
	const struct switchdev_notifier_port_obj_info *info = ptr;

	if (event == SWITCHDEV_PORT_ATTR_SET)
		eth_mc_changed(o, NULL);
	else if (event == SWITCHDEV_PORT_OBJ_ADD || event == SWITCHDEV_PORT_OBJ_DEL)
		eth_mc_changed(o, info->obj->id == SWITCHDEV_OBJ_ID_PORT_MDB || info->obj->id == SWITCHDEV_OBJ_ID_HOST_MDB ?
				  SWITCHDEV_OBJ_PORT_MDB(info->obj)->addr : NULL);
	return NOTIFY_DONE;
}

static inline int eth_mc_atomic_event(struct notifier_block *nb, unsigned long event, void *ptr)
{
	return eth_mc_event(container_of(nb, struct eth_mc_offload, nb), event, ptr);
}

static inline int eth_mc_blocking_event(struct notifier_block *nb, unsigned long event, void *ptr)
{
	return eth_mc_event(container_of(nb, struct eth_mc_offload, blocking_nb), event, ptr);
}

static inline int eth_mc_offload_start(struct eth_mc_offload *o, const struct eth_mc_hw_ops *ops, void *hw,
				       struct eth_port_set *ports)
{
	unsigned int i;
	int ret;

	if (!IS_ENABLED(CONFIG_NETFILTER_FAMILY_BRIDGE) || !IS_ENABLED(CONFIG_NET_SWITCHDEV))
		return -EOPNOTSUPP;
	o->ops = ops;
	o->hw = hw;
	o->ports = ports;
	spin_lock_init(&o->lock);
	INIT_DELAYED_WORK(&o->work, eth_mc_work);
	o->hook[0].hook = eth_mc_ingress;
	o->hook[0].hooknum = NF_BR_PRE_ROUTING;
	o->hook[1].hook = eth_mc_egress;
	o->hook[1].hooknum = NF_BR_FORWARD;
	for (i = 0; i < ARRAY_SIZE(o->hook); i++) {
		o->hook[i].pf = NFPROTO_BRIDGE;
		o->hook[i].priority = NF_BR_PRI_LAST;	/* after every filter */
		o->hook[i].priv = o;
	}
	o->nb.notifier_call = eth_mc_atomic_event;
	o->blocking_nb.notifier_call = eth_mc_blocking_event;
	ret = register_switchdev_notifier(&o->nb);
	if (ret)
		return ret;
	ret = register_switchdev_blocking_notifier(&o->blocking_nb);
	if (ret)
		goto no_blocking;
	ret = nf_register_net_hooks(&init_net, o->hook, ARRAY_SIZE(o->hook));
	if (!ret)
		return 0;
	unregister_switchdev_blocking_notifier(&o->blocking_nb);
no_blocking:
	unregister_switchdev_notifier(&o->nb);
	return ret;
}

/* After a successful start only: every flow and its hardware entry gone. */
static inline void eth_mc_offload_stop(struct eth_mc_offload *o)
{
	struct eth_mc_flow *f;
	struct hlist_node *n;
	unsigned int b;

	nf_unregister_net_hooks(&init_net, o->hook, ARRAY_SIZE(o->hook));
	unregister_switchdev_blocking_notifier(&o->blocking_nb);
	unregister_switchdev_notifier(&o->nb);
	cancel_delayed_work_sync(&o->work);
	for (b = 0; b < ETH_MC_BUCKETS; b++)
		hlist_for_each_entry_safe(f, n, &o->flow[b], node)
			eth_mc_flow_del(o, f);
}

#endif
