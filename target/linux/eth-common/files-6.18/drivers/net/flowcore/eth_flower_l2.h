/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* eth_flower_l2.h -- bridged MAC pairs offloaded from tc flower (OpenWrt bridger) to a socket accelerator: a rule
 * matching one exact unicast MAC pair, untagged or in one 802.1Q VLAN (its indev, if any, this socket), with one
 * redirect to another socket becomes one hardware entry per ethertype the hardware keys, kept under the rule's cookie. A netdev stacked on a socket counts as
 * that socket (eth_l2_port_of). A hit since the last stats call counts one packet (a lower bound: no per-flow counter
 * is assumed) and refreshes lastused, so bridger deletes an idle flow. Rule changes only: nothing here runs per
 * packet. */
#ifndef _ETH_FLOWER_L2_H
#define _ETH_FLOWER_L2_H

#include <linux/if_vlan.h>
#include <linux/jiffies.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/rcupdate.h>
#include <linux/slab.h>
#include "eth_port_netdev.h"

#define ETH_L2_MAX_TYPES	2

/* What an accelerator implements; every member is mandatory. */
struct eth_l2_hw_ops {
	/* the ethertypes its key holds: one entry each per flow */
	u16	ethertypes[ETH_L2_MAX_TYPES];
	/* frames of @ethertype from @sa to @da entering socket @in leave by socket @out, as they came: tagged with @vid of
	 * any priority, 0 = untagged ones only; the entry's handle to *entry */
	int	(*add)(void *hw, unsigned int in, unsigned int out, const u8 *da, const u8 *sa, u16 vid, u16 ethertype, u64 *entry);
	void	(*del)(void *hw, u64 entry);
	/* *hit: a frame took @entry since the last call, which re-arms it */
	int	(*hit)(void *hw, u64 entry, bool *hit);
};

struct eth_l2_flow {
	struct list_head	node;
	unsigned long		cookie;
	u64			entry[ETH_L2_MAX_TYPES];
	u64			lastused;
};

struct eth_l2_offload {
	const struct eth_l2_hw_ops *ops;
	void			*hw;
	struct eth_port_set	*ports;
	struct mutex		lock;	/* the flow list and the hardware entries */
	struct list_head	flows;
};

static inline void eth_l2_offload_init(struct eth_l2_offload *o, const struct eth_l2_hw_ops *ops, void *hw,
				       struct eth_port_set *ports)
{
	o->ops = ops;
	o->hw = hw;
	o->ports = ports;
	mutex_init(&o->lock);
	INIT_LIST_HEAD(&o->flows);
}

/* The bookkeeping only: the hardware tables go with their owner. */
static inline void eth_l2_offload_release(struct eth_l2_offload *o)
{
	struct eth_l2_flow *fl, *n;

	list_for_each_entry_safe(fl, n, &o->flows, node)
		kfree(fl);
	INIT_LIST_HEAD(&o->flows);
}

/* The socket whose wire carries @dev's frames as they are: @dev, or the one it is stacked on. A VLAN or a bridge on a
 * socket has another path type: no socket. */
static inline int eth_l2_port_of(const struct eth_port_set *set, const struct net_device *dev)
{
	static const u8 any[ETH_ALEN];	/* only a bridge's path depends on the address */
	struct net_device_path_stack stack;
	unsigned int id;
	int i, ret;

	rcu_read_lock();
	ret = dev_fill_forward_path(dev, any, &stack);
	rcu_read_unlock();
	if (ret < 0)
		return -ENODEV;
	for (i = 0; i < stack.num_paths; i++) {
		if (stack.path[i].type != DEV_PATH_ETHERNET)
			return -ENODEV;
		dev = stack.path[i].dev;
	}
	for (id = 0; id < ETH_PORT_SLOTS; id++)
		if (set->port[id] && set->port[id]->ndev == dev)
			return id;
	return -ENODEV;
}

/* flower's indev (bridger sets it): only this socket or a netdev stacked on it, nothing else of the meta key */
static inline bool eth_l2_indev_ok(const struct eth_port_set *set, unsigned int port, struct flow_rule *rule)
{
	struct flow_match_meta meta;
	struct net_device *dev;
	bool ok;

	flow_rule_match_meta(rule, &meta);
	if (meta.mask->ingress_iftype || meta.mask->l2_miss)
		return false;
	if (!meta.mask->ingress_ifindex)
		return true;
	rcu_read_lock();
	dev = dev_get_by_index_rcu(dev_net(set->port[port]->ndev), meta.key->ingress_ifindex);
	ok = dev && eth_l2_port_of(set, dev) == port;
	rcu_read_unlock();
	return ok;
}

/* -> the VLAN the rule matches, 0 for a rule without one, -EOPNOTSUPP for any match but one VID of any priority */
static inline int eth_l2_vid(struct flow_rule *rule)
{
	struct flow_match_vlan vlan;

	if (!flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_VLAN))
		return 0;
	flow_rule_match_vlan(rule, &vlan);
	if (vlan.key->vlan_tpid != htons(ETH_P_8021Q) || vlan.mask->vlan_tpid != htons(0xffff) || !vlan.key->vlan_id ||
	    vlan.mask->vlan_id != VLAN_VID_MASK || vlan.mask->vlan_priority || vlan.mask->vlan_dei)
		return -EOPNOTSUPP;
	return vlan.key->vlan_id;
}

/* -> the socket the rule redirects to, -EOPNOTSUPP for a rule this offload cannot carry (why in extack) */
static inline int eth_l2_parse(const struct eth_port_set *set, unsigned int port, struct flow_cls_offload *f,
			       u8 *da, u8 *sa, u16 *vid)
{
	struct flow_rule *rule = flow_cls_offload_flow_rule(f);
	struct netlink_ext_ack *extack = f->common.extack;
	const struct flow_action_entry *a;
	struct flow_match_eth_addrs eth;
	struct flow_match_basic basic;
	int out, tag;

	if (rule->match.dissector->used_keys & ~(BIT_ULL(FLOW_DISSECTOR_KEY_CONTROL) | BIT_ULL(FLOW_DISSECTOR_KEY_BASIC) |
						 BIT_ULL(FLOW_DISSECTOR_KEY_META) | BIT_ULL(FLOW_DISSECTOR_KEY_VLAN) |
						 BIT_ULL(FLOW_DISSECTOR_KEY_ETH_ADDRS))) {
		NL_SET_ERR_MSG_MOD(extack, "only a MAC pair and its VLAN are offloaded");
		return -EOPNOTSUPP;
	}
	if (flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_BASIC)) {
		flow_rule_match_basic(rule, &basic);
		if (basic.mask->n_proto || basic.mask->ip_proto) {
			NL_SET_ERR_MSG_MOD(extack, "only a MAC pair is offloaded");
			return -EOPNOTSUPP;
		}
	}
	if (flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_META) && !eth_l2_indev_ok(set, port, rule)) {
		NL_SET_ERR_MSG_MOD(extack, "an indev other than this socket");
		return -EOPNOTSUPP;
	}
	tag = eth_l2_vid(rule);
	if (tag < 0) {
		NL_SET_ERR_MSG_MOD(extack, "one 802.1Q VLAN of any priority only");
		return tag;
	}
	if (!flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_ETH_ADDRS)) {
		NL_SET_ERR_MSG_MOD(extack, "a MAC pair is required");
		return -EOPNOTSUPP;
	}
	flow_rule_match_eth_addrs(rule, &eth);
	if (!is_broadcast_ether_addr(eth.mask->dst) || !is_broadcast_ether_addr(eth.mask->src) ||
	    !is_valid_ether_addr(eth.key->src) || is_multicast_ether_addr(eth.key->dst)) {
		NL_SET_ERR_MSG_MOD(extack, "exact unicast MAC addresses only");
		return -EOPNOTSUPP;
	}
	if (!flow_offload_has_one_action(&rule->action)) {
		NL_SET_ERR_MSG_MOD(extack, "one redirect action only");
		return -EOPNOTSUPP;
	}
	a = &rule->action.entries[0];
	out = a->id == FLOW_ACTION_REDIRECT ? eth_l2_port_of(set, a->dev) : -ENODEV;
	if (out < 0 || out == port) {
		NL_SET_ERR_MSG_MOD(extack, "a redirect to another socket only");
		return -EOPNOTSUPP;
	}
	ether_addr_copy(da, eth.key->dst);
	ether_addr_copy(sa, eth.key->src);
	*vid = tag;
	return out;
}

static inline struct eth_l2_flow *eth_l2_find(struct eth_l2_offload *o, unsigned long cookie)
{
	struct eth_l2_flow *fl;

	list_for_each_entry(fl, &o->flows, node)
		if (fl->cookie == cookie)
			return fl;
	return NULL;
}

static inline void eth_l2_flow_del(struct eth_l2_offload *o, struct eth_l2_flow *fl)
{
	unsigned int i;

	for (i = 0; i < ETH_L2_MAX_TYPES; i++)
		if (o->ops->ethertypes[i])
			o->ops->del(o->hw, fl->entry[i]);
	list_del(&fl->node);
	kfree(fl);
}

static inline int eth_l2_replace(struct eth_l2_offload *o, unsigned int port, struct flow_cls_offload *f)
{
	u8 da[ETH_ALEN], sa[ETH_ALEN];
	struct eth_l2_flow *fl;
	unsigned int i, n;
	int out, ret = 0;
	u16 vid;

	out = eth_l2_parse(o->ports, port, f, da, sa, &vid);
	if (out < 0)
		return out;
	fl = eth_l2_find(o, f->cookie);
	if (fl)
		eth_l2_flow_del(o, fl);
	fl = kzalloc(sizeof(*fl), GFP_KERNEL);
	if (!fl)
		return -ENOMEM;
	for (n = 0; n < ETH_L2_MAX_TYPES && o->ops->ethertypes[n] && !ret; n++)
		ret = o->ops->add(o->hw, port, out, da, sa, vid, o->ops->ethertypes[n], &fl->entry[n]);
	if (ret) {
		for (i = 0; i + 1 < n; i++)
			o->ops->del(o->hw, fl->entry[i]);
		kfree(fl);
		if (ret == -ENOSPC)
			NL_SET_ERR_MSG_MOD(f->common.extack, "hardware bucket full");
		else
			NL_SET_ERR_MSG_MOD(f->common.extack, "the hardware refused");
		return ret == -EEXIST ? -EBUSY : ret;
	}
	fl->cookie = f->cookie;
	fl->lastused = jiffies;
	list_add(&fl->node, &o->flows);
	return 0;
}

static inline int eth_l2_stats(struct eth_l2_offload *o, struct flow_cls_offload *f)
{
	struct eth_l2_flow *fl = eth_l2_find(o, f->cookie);
	bool any = false, hit;
	unsigned int i;
	int ret;

	if (!fl)
		return -ENOENT;
	for (i = 0; i < ETH_L2_MAX_TYPES && o->ops->ethertypes[i]; i++) {
		ret = o->ops->hit(o->hw, fl->entry[i], &hit);
		if (ret)
			return ret;
		any |= hit;
	}
	if (any)
		fl->lastused = jiffies;
	flow_stats_update(&f->stats, 0, any, 0, fl->lastused, FLOW_ACTION_HW_STATS_DELAYED);
	return 0;
}

/* The socket's flower op (struct eth_port_ops.flower) once the owner holds an initialised offload. */
static inline int eth_l2_flower(struct eth_l2_offload *o, unsigned int port, struct flow_cls_offload *f)
{
	struct eth_l2_flow *fl;
	int ret;

	mutex_lock(&o->lock);
	switch (f->command) {
	case FLOW_CLS_REPLACE:
		ret = eth_l2_replace(o, port, f);
		break;
	case FLOW_CLS_DESTROY:
		fl = eth_l2_find(o, f->cookie);
		if (fl)
			eth_l2_flow_del(o, fl);
		ret = fl ? 0 : -ENOENT;
		break;
	case FLOW_CLS_STATS:
		ret = eth_l2_stats(o, f);
		break;
	default:
		ret = -EOPNOTSUPP;
	}
	mutex_unlock(&o->lock);
	return ret;
}

#endif
