/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* eth_port_netdev.h -- one netdev per front-panel socket behind a CPU port, declared in DT: a "ports" child of the
 * MAC node holds port@<hardware port> { label; phy-handle | phy-mode = "10gbase-r"; managed = "in-band-status";
 * [sfp]; | phy-mode; fixed-link; [reset-gpios; reset-assert-us] }: an XFI socket is phylink's, its cage (sff,sfp)
 * choosing 10GBASE-R or 1000BASE-X; a fixed-link port (a SerDes wired to an on-board peer) is phylink's too, in its DT
 * phy-mode. The driver gives how a frame leaves through one port and what a GE link-up writes; its RX hands a frame to
 * eth_port_rx_dev(<source port>). A socket rides the CPU port's rings: opening it opens the CPU port. */
#ifndef _ETH_PORT_NETDEV_H
#define _ETH_PORT_NETDEV_H

#include <linux/etherdevice.h>
#include <linux/delay.h>
#include <linux/ethtool.h>
#include <linux/gpio/consumer.h>
#include <linux/of.h>
#include <linux/of_mdio.h>
#include <linux/of_net.h>
#include <linux/phy.h>
#include <linux/phylink.h>
#include <linux/workqueue.h>
#include <net/flow_offload.h>
#include <net/pkt_cls.h>
#include <linux/eth_netdev_contract.h>

#define ETH_PORT_SLOTS	8

/* What a socket has none of its own: the ring, its watch and timeout belong to the CPU port. */
#define ETH_PORT_ABSENT	(ETH_NO_ndo_tx_timeout | ETH_NO_get_ringparam | ETH_NO_rx_watch)

/* A socket's own MAC counters as `ethtool -S` rows: @read fills @n values in @names' order (under RTNL). */
struct eth_port_stats {
	const char *const	*names;
	unsigned int		n;
	void			(*read)(void *owner, unsigned int port, u64 *data);
};

/* The flooded classes a socket's hardware limits (storm control). */
enum eth_storm { ETH_STORM_BROADCAST, ETH_STORM_UNKNOWN_UNICAST, ETH_STORM_CLASSES };

/* A rate, over it dropped: kbps, or packets/s with its burst when @pps; @overhead bytes added to each frame. */
struct eth_police {
	u32	rate;
	u32	burst_pkt;
	u32	overhead;
	bool	pps;
};

struct eth_port_ops {
	netdev_tx_t	(*xmit)(struct sk_buff *skb, struct net_device *ndev, unsigned int port);
	void		(*link_up)(void *owner, unsigned int port, const struct phy_device *phydev);
	/* XFI: the phy_interface_t modes @np gives the port; SerDes and MAC up in one (link not awaited); PCS link now */
	void		(*xge_interfaces)(void *owner, unsigned int port, struct device_node *np, unsigned long *ifaces);
	int		(*xge_config)(void *owner, unsigned int port, struct device_node *np, phy_interface_t iface);
	bool		(*xge_link)(void *owner, unsigned int port);
	const struct eth_port_stats *ge_stats, *xge_stats;
	/* 802.3x pause at the socket's MAC, forced: the MAC never follows the negotiation */
	void		(*pause_get)(void *owner, unsigned int port, bool xge, bool *tx, bool *rx);
	void		(*pause_set)(void *owner, unsigned int port, bool xge, bool tx, bool rx);
	/* ethtool -d: (offset, value) pairs into @pairs (NULL: count only) -> the pair count */
	unsigned int	(*regs)(void *owner, unsigned int port, bool xge, u32 *pairs);
	/* tc matchall + police offload: the socket's ingress or egress rate in kbps, 0 = unlimited (NULL: none) */
	int		(*rate_limit)(void *owner, unsigned int port, bool egress, u32 kbps);
	/* tc matchall + mirred mirror offload: socket @dest gets a copy of what the socket receives (@egress: is sent),
	 * the frames the CPU never sees included; @on false ends it (NULL: none) */
	int		(*mirror)(void *owner, unsigned int port, bool egress, unsigned int dest, bool on);
	/* tc flower offload on the socket's ingress: @f's command for frames entering @port (NULL: none) */
	int		(*flower)(void *owner, unsigned int port, struct flow_cls_offload *f);
	/* tc flower + police offload: @storm's frames entering @port; NULL @limit: back to the limit it booted with */
	int		(*storm_limit)(void *owner, unsigned int port, enum eth_storm storm,
				       const struct eth_police *limit);
	const char	*driver;
	unsigned int	rx_queues;
};

struct eth_port {
	void			*owner;	/* first: a driver reading netdev_priv() as its context pointer still can */
	const struct eth_port_ops *ops;
	struct net_device	*cpu;
	struct net_device	*ndev;
	struct device_node	*phy_np;	/* GE: its PHY; NULL on a phylink port */
	struct device_node	*np;		/* the port's own node */
	unsigned int		id;		/* hardware port: source port on RX, destination on TX */
	bool			xge;		/* the MAC: XGE (else GE) */
	bool			serdes;		/* phylink's: 10gbase-r or fixed-link (else a PHY's) */
	bool			registered;
	bool			pause_forced, pause_tx, pause_rx;	/* ethtool -A, replayed at an XFI link-up */
	unsigned long		rate_cookie[2];	/* the matchall each direction's rate came from (ingress, egress) */
	unsigned long		mirror_cookie[2];	/* and its mirror */
	unsigned long		storm_cookie[ETH_STORM_CLASSES];	/* the flower rule of each limit */
	struct phylink		*pl;		/* serdes: phylink drives it (CONFIG_PHYLINK) */
	struct phylink_config	pl_cfg;
	struct phylink_pcs	pcs;
};

struct eth_port_set {
	struct eth_port		*port[ETH_PORT_SLOTS];
	struct net_device	*rx_dev[ETH_PORT_SLOTS];	/* the RX view, published once registered */
};

static inline bool eth_ports_any(const struct eth_port_set *set)
{
	unsigned int id;

	for (id = 0; id < ETH_PORT_SLOTS; id++)
		if (set->port[id])
			return true;
	return false;
}

/* The socket netdev an RX frame belongs to, else the CPU port. */
static inline struct net_device *eth_port_rx_dev(struct eth_port_set *set, unsigned int port, struct net_device *cpu)
{
	struct net_device *dev = port < ETH_PORT_SLOTS ? READ_ONCE(set->rx_dev[port]) : NULL;

	return dev ?: cpu;
}

static inline netdev_tx_t eth_port_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct eth_port *p = netdev_priv(ndev);

	return p->ops->xmit(skb, ndev, p->id);
}

static inline void eth_port_adjust_link(struct net_device *ndev)
{
	struct eth_port *p = netdev_priv(ndev);

	if (ndev->phydev->link)
		p->ops->link_up(p->owner, p->id, ndev->phydev);
	phy_print_status(ndev->phydev);
}

/* An XFI socket under phylink: the PCS reports the link (polled), the MAC config brings SerDes and MAC up in the
 * interface phylink chose (the SFP module's), the link-up replays a forced pause. */
/* a "fixed-link" subnode: of_phy_is_fixed_link() also answers true for managed = "in-band-status" (an XFI's SFP) */
static inline bool eth_port_fixed_link(const struct device_node *np)
{
	struct device_node *fl = of_get_child_by_name(np, "fixed-link");

	of_node_put(fl);
	return fl;
}

/* compile-time false without PHYLINK: no SerDes port probes there, and no phylink call is linked */
static inline bool eth_port_phylink(const struct eth_port *p)
{
	return IS_ENABLED(CONFIG_PHYLINK) && p->serdes;
}

static inline struct eth_port *eth_port_of_pl(struct phylink_config *cfg)
{
	return container_of(cfg, struct eth_port, pl_cfg);
}

static inline void eth_port_pcs_get_state(struct phylink_pcs *pcs, unsigned int neg_mode,
					  struct phylink_link_state *state)
{
	struct eth_port *p = container_of(pcs, struct eth_port, pcs);

	state->link = p->ops->xge_link(p->owner, p->id);
	state->an_complete = state->link;
	state->speed = state->interface == PHY_INTERFACE_MODE_1000BASEX ? SPEED_1000 :
		       state->interface == PHY_INTERFACE_MODE_2500BASEX ? SPEED_2500 : SPEED_10000;
	state->duplex = DUPLEX_FULL;
}

/* phylink calls it after mac_config: that one already loaded the mode's whole SerDes profile, nothing is advertised */
static inline int eth_port_pcs_config(struct phylink_pcs *pcs, unsigned int neg_mode, phy_interface_t iface,
				      const unsigned long *advertising, bool permit_pause_to_mac)
{
	return 0;
}

/* phylink's 1000base-x in-band restart: stock's 1G bring-up runs the PCS without a clause 37 restart, so ours neither */
static inline void eth_port_pcs_an_restart(struct phylink_pcs *pcs)
{
}

static inline struct phylink_pcs *eth_port_select_pcs(struct phylink_config *cfg, phy_interface_t iface)
{
	return &eth_port_of_pl(cfg)->pcs;
}

static inline void eth_port_mac_config(struct phylink_config *cfg, unsigned int mode,
				       const struct phylink_link_state *state)
{
	struct eth_port *p = eth_port_of_pl(cfg);
	int ret = p->ops->xge_config(p->owner, p->id, p->np, state->interface);

	if (ret)
		netdev_err(p->ndev, "SerDes bring-up in %s failed (%d)\n", phy_modes(state->interface), ret);
}

/* the MAC stays enabled across a link loss, as stock leaves it */
static inline void eth_port_mac_link_down(struct phylink_config *cfg, unsigned int mode, phy_interface_t iface)
{
}

static inline void eth_port_mac_link_up(struct phylink_config *cfg, struct phy_device *phy, unsigned int mode,
					phy_interface_t iface, int speed, int duplex, bool tx_pause, bool rx_pause)
{
	struct eth_port *p = eth_port_of_pl(cfg);

	if (p->pause_forced)	/* the bring-up wrote the MAC's default back */
		p->ops->pause_set(p->owner, p->id, true, p->pause_tx, p->pause_rx);
}

static inline int eth_port_xge_create(struct device *dev, struct eth_port *p, phy_interface_t mode)
{
	static const struct phylink_pcs_ops pcs_ops = {
		.pcs_get_state	= eth_port_pcs_get_state,
		.pcs_config	= eth_port_pcs_config,
		.pcs_an_restart	= eth_port_pcs_an_restart,
	};
	static const struct phylink_mac_ops mac_ops = {
		.mac_select_pcs	= eth_port_select_pcs,
		.mac_config	= eth_port_mac_config,
		.mac_link_down	= eth_port_mac_link_down,
		.mac_link_up	= eth_port_mac_link_up,
	};
	struct phylink *pl;

	p->pl_cfg.dev = &p->ndev->dev;
	p->pl_cfg.type = PHYLINK_NETDEV;
	p->pl_cfg.mac_capabilities = MAC_10000FD | MAC_2500FD | MAC_1000FD;
	p->ops->xge_interfaces(p->owner, p->id, p->np, p->pl_cfg.supported_interfaces);
	if (!test_bit(mode, p->pl_cfg.supported_interfaces))
		return dev_err_probe(dev, -EINVAL, "%pOF: no SerDes profile for its phy-mode %s\n", p->np,
				     phy_modes(mode));
	phy_interface_copy(p->pcs.supported_interfaces, p->pl_cfg.supported_interfaces);
	p->pcs.ops = &pcs_ops;
	p->pcs.poll = true;
	pl = phylink_create(&p->pl_cfg, of_fwnode_handle(p->np), mode, &mac_ops);
	if (IS_ERR(pl))
		return dev_err_probe(dev, PTR_ERR(pl), "%pOF: phylink refused the port\n", p->np);
	p->pl = pl;
	return 0;
}

static inline int eth_port_open(struct net_device *ndev)
{
	struct eth_port *p = netdev_priv(ndev);
	struct phy_device *phydev;
	int ret;

	if (!(p->cpu->flags & IFF_UP)) {
		ret = dev_open(p->cpu, NULL);
		if (ret) {
			netdev_err(ndev, "CPU port %s does not open (%d)\n", p->cpu->name, ret);
			return ret;
		}
	}
	if (eth_port_phylink(p)) {
		netif_carrier_off(ndev);
		phylink_start(p->pl);
		netif_start_queue(ndev);
		return 0;
	}
	phydev = of_phy_connect(ndev, p->phy_np, eth_port_adjust_link, 0, PHY_INTERFACE_MODE_INTERNAL);
	if (!phydev) {
		netdev_err(ndev, "cannot attach PHY %pOF\n", p->phy_np);
		return -ENODEV;
	}
	phy_set_max_speed(phydev, SPEED_1000);
	phy_disable_eee(phydev);
	phy_start(phydev);
	netif_start_queue(ndev);
	return 0;
}

static inline int eth_port_stop(struct net_device *ndev)
{
	struct eth_port *p = netdev_priv(ndev);

	netif_stop_queue(ndev);
	if (eth_port_phylink(p))
		phylink_stop(p->pl);
	if (ndev->phydev) {
		phy_stop(ndev->phydev);
		phy_disconnect(ndev->phydev);
	}
	netif_carrier_off(ndev);
	return 0;
}

static inline int eth_port_get_ksettings(struct net_device *ndev, struct ethtool_link_ksettings *cmd)
{
	struct eth_port *p = netdev_priv(ndev);

	if (eth_port_phylink(p))
		return phylink_ethtool_ksettings_get(p->pl, cmd);
	if (!ndev->phydev)
		return -ENODEV;
	phy_ethtool_ksettings_get(ndev->phydev, cmd);
	return 0;
}

static inline int eth_port_set_ksettings(struct net_device *ndev, const struct ethtool_link_ksettings *cmd)
{
	struct eth_port *p = netdev_priv(ndev);

	if (eth_port_phylink(p))
		return phylink_ethtool_ksettings_set(p->pl, cmd);
	if (!ndev->phydev)
		return -ENODEV;
	return phy_ethtool_set_link_ksettings(ndev, cmd);
}

static inline const struct eth_port_stats *eth_port_stats(struct net_device *ndev)
{
	struct eth_port *p = netdev_priv(ndev);

	return p->xge ? p->ops->xge_stats : p->ops->ge_stats;
}

static inline int eth_port_sset_count(struct net_device *ndev, int sset)
{
	return sset == ETH_SS_STATS ? eth_port_stats(ndev)->n : -EOPNOTSUPP;
}

static inline void eth_port_strings(struct net_device *ndev, u32 sset, u8 *data)
{
	const struct eth_port_stats *s = eth_port_stats(ndev);
	unsigned int i;

	if (sset == ETH_SS_STATS)
		for (i = 0; i < s->n; i++)
			ethtool_puts(&data, s->names[i]);
}

static inline void eth_port_ethtool_stats(struct net_device *ndev, struct ethtool_stats *stats, u64 *data)
{
	struct eth_port *p = netdev_priv(ndev);

	eth_port_stats(ndev)->read(p->owner, p->id, data);
}

static inline void eth_port_get_pause(struct net_device *ndev, struct ethtool_pauseparam *pp)
{
	struct eth_port *p = netdev_priv(ndev);
	bool tx, rx;

	p->ops->pause_get(p->owner, p->id, p->xge, &tx, &rx);
	pp->autoneg = AUTONEG_DISABLE;
	pp->tx_pause = tx;
	pp->rx_pause = rx;
}

static inline int eth_port_set_pause(struct net_device *ndev, struct ethtool_pauseparam *pp)
{
	struct eth_port *p = netdev_priv(ndev);

	if (pp->autoneg)
		return -EOPNOTSUPP;
	p->ops->pause_set(p->owner, p->id, p->xge, pp->tx_pause, pp->rx_pause);
	p->pause_forced = true;
	p->pause_tx = pp->tx_pause;
	p->pause_rx = pp->rx_pause;
	if (ndev->phydev)	/* the partner learns what this end does */
		phy_set_asym_pause(ndev->phydev, pp->rx_pause, pp->tx_pause);
	return 0;
}

#define ETH_PORT_REGS_VERSION	1	/* (offset, value) pairs */

static inline int eth_port_regs_len(struct net_device *ndev)
{
	struct eth_port *p = netdev_priv(ndev);

	return p->ops->regs(p->owner, p->id, p->xge, NULL) * 2 * sizeof(u32);
}

static inline void eth_port_get_regs(struct net_device *ndev, struct ethtool_regs *regs, void *buf)
{
	struct eth_port *p = netdev_priv(ndev);

	regs->version = ETH_PORT_REGS_VERSION;
	p->ops->regs(p->owner, p->id, p->xge, buf);
}

static inline void eth_port_drvinfo(struct net_device *ndev, struct ethtool_drvinfo *info)
{
	struct eth_port *p = netdev_priv(ndev);

	strscpy(info->driver, p->ops->driver, sizeof(info->driver));
	strscpy(info->bus_info, dev_name(ndev->dev.parent), sizeof(info->bus_info));
}

/* The rule's only action as a police that drops over one rate, else -errno (why in @extack). */
static inline int eth_port_police(const struct flow_action *action, struct netlink_ext_ack *extack,
				  struct eth_police *out)
{
	const struct flow_action_entry *a = &action->entries[0];
	u64 rate;

	if (!flow_offload_has_one_action(action)) {
		NL_SET_ERR_MSG_MOD(extack, "one police action only");
		return -EOPNOTSUPP;
	}
	if (a->id != FLOW_ACTION_POLICE || !a->police.rate_bytes_ps == !a->police.rate_pkt_ps ||
	    a->police.peakrate_bytes_ps || a->police.avrate || a->police.exceed.act_id != FLOW_ACTION_DROP ||
	    (a->police.notexceed.act_id != FLOW_ACTION_PIPE && a->police.notexceed.act_id != FLOW_ACTION_ACCEPT &&
	     a->police.notexceed.act_id != FLOW_ACTION_CONTINUE)) {
		NL_SET_ERR_MSG_MOD(extack, "police with one rate, conform-exceed drop only");
		return -EOPNOTSUPP;
	}
	rate = a->police.rate_pkt_ps ?: div_u64(a->police.rate_bytes_ps * 8, 1000);
	if (!rate || rate > U32_MAX) {
		NL_SET_ERR_MSG_MOD(extack, "rate out of the port's range");
		return -ERANGE;
	}
	*out = (struct eth_police){ .rate = rate, .pps = a->police.rate_pkt_ps, .overhead = a->police.overhead,
				    .burst_pkt = min_t(u64, a->police.burst_pkt, U32_MAX) };
	return 0;
}

/* One matchall per direction whose only action is a police: a byte rate, over it dropped. */
static inline int eth_port_rate(struct eth_port *p, bool egress, struct tc_cls_matchall_offload *f)
{
	struct netlink_ext_ack *extack = f->common.extack;
	struct eth_police police;
	int ret;

	if (f->command == TC_CLSMATCHALL_DESTROY) {
		if (f->cookie != p->rate_cookie[egress])
			return 0;
		p->rate_cookie[egress] = 0;	/* as in eth_port_storm: tc never retries */
		return p->ops->rate_limit(p->owner, p->id, egress, 0);
	}
	if (f->command != TC_CLSMATCHALL_REPLACE)
		return -EOPNOTSUPP;
	if (p->rate_cookie[egress] && p->rate_cookie[egress] != f->cookie) {
		NL_SET_ERR_MSG_MOD(extack, "this direction already has its rate");
		return -EBUSY;
	}
	ret = eth_port_police(&f->rule->action, extack, &police);
	if (ret)
		return ret;
	if (police.pps || police.overhead) {
		NL_SET_ERR_MSG_MOD(extack, "a socket's rate is in bytes/s, no overhead");
		return -EOPNOTSUPP;
	}
	ret = p->ops->rate_limit(p->owner, p->id, egress, police.rate);
	if (ret)
		NL_SET_ERR_MSG_MOD(extack, "the port refused the rate");
	else
		p->rate_cookie[egress] = f->cookie;
	return ret;
}

/* One mirror per direction, to another socket of the same switch; skip_sw only, or the CPU would copy its frames again. */
static inline int eth_port_mirror(struct eth_port *p, bool egress, struct tc_cls_matchall_offload *f)
{
	struct netlink_ext_ack *extack = f->common.extack;
	const struct net_device *dest;
	const struct eth_port *to;
	int ret;

	if (f->command == TC_CLSMATCHALL_DESTROY) {
		ret = p->ops->mirror(p->owner, p->id, egress, 0, false);
		if (!ret)
			p->mirror_cookie[egress] = 0;
		return ret;
	}
	if (p->mirror_cookie[egress]) {
		NL_SET_ERR_MSG_MOD(extack, "this direction already has its mirror");
		return -EBUSY;
	}
	dest = f->rule->action.entries[0].dev;
	to = dest && dest->netdev_ops == p->ndev->netdev_ops ? netdev_priv(dest) : NULL;
	if (!f->common.skip_sw || !flow_offload_has_one_action(&f->rule->action) || !to || to->owner != p->owner ||
	    to == p) {
		NL_SET_ERR_MSG_MOD(extack, "skip_sw and one mirror to another socket only");
		return -EOPNOTSUPP;
	}
	ret = p->ops->mirror(p->owner, p->id, egress, to->id, true);
	if (ret)
		NL_SET_ERR_MSG_MOD(extack, "no mirror session left");
	else
		p->mirror_cookie[egress] = f->cookie;
	return ret;
}

static inline bool eth_port_is_mirror(const struct eth_port *p, bool egress, const struct tc_cls_matchall_offload *f)
{
	if (f->command == TC_CLSMATCHALL_REPLACE)
		return flow_action_has_entries(&f->rule->action) &&
		       f->rule->action.entries[0].id == FLOW_ACTION_MIRRED;
	return f->command == TC_CLSMATCHALL_DESTROY && p->mirror_cookie[egress] == f->cookie;
}

/* The class a storm rule limits: dst_mac ff:ff:ff:ff:ff:ff, or l2_miss 1 and any unicast dst_mac. */
static inline int eth_port_storm_class(struct flow_rule *rule, struct netlink_ext_ack *extack)
{
	static const u8 group_bit[ETH_ALEN] = { 1 };
	struct flow_match_eth_addrs eth;
	struct flow_match_basic basic;
	struct flow_match_meta meta;
	bool miss = false;

	if (rule->match.dissector->used_keys & ~(BIT_ULL(FLOW_DISSECTOR_KEY_CONTROL) | BIT_ULL(FLOW_DISSECTOR_KEY_BASIC) |
						 BIT_ULL(FLOW_DISSECTOR_KEY_META) |
						 BIT_ULL(FLOW_DISSECTOR_KEY_ETH_ADDRS)) ||
	    flow_rule_match_has_control_flags(rule, extack) || !flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_ETH_ADDRS))
		goto refused;
	if (flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_BASIC)) {
		flow_rule_match_basic(rule, &basic);
		if (basic.mask->n_proto || basic.mask->ip_proto)
			goto refused;
	}
	if (flow_rule_match_key(rule, FLOW_DISSECTOR_KEY_META)) {
		flow_rule_match_meta(rule, &meta);
		if (meta.mask->ingress_ifindex || meta.mask->ingress_iftype ||
		    (meta.mask->l2_miss && !meta.key->l2_miss))
			goto refused;
		miss = meta.mask->l2_miss;
	}
	flow_rule_match_eth_addrs(rule, &eth);
	if (!is_zero_ether_addr(eth.mask->src))
		goto refused;
	if (!miss && is_broadcast_ether_addr(eth.mask->dst) && is_broadcast_ether_addr(eth.key->dst))
		return ETH_STORM_BROADCAST;
	if (miss && ether_addr_equal(eth.mask->dst, group_bit) && !is_multicast_ether_addr(eth.key->dst))
		return ETH_STORM_UNKNOWN_UNICAST;
refused:
	NL_SET_ERR_MSG_MOD(extack, "a police limits all broadcast, or all unknown unicast (l2_miss) only");
	return -EOPNOTSUPP;
}

static inline int eth_port_storm_of(const struct eth_port *p, unsigned long cookie)
{
	int storm;

	for (storm = 0; storm < ETH_STORM_CLASSES; storm++)
		if (p->storm_cookie[storm] == cookie)
			return storm;
	return -ENOENT;
}

/* A flower rule whose action is a police is storm control; its later commands carry only the cookie. */
static inline bool eth_port_is_storm(const struct eth_port *p, struct flow_cls_offload *f)
{
	struct flow_rule *rule = flow_cls_offload_flow_rule(f);

	if (!p->ops->storm_limit)
		return false;
	if (f->command != FLOW_CLS_REPLACE)
		return eth_port_storm_of(p, f->cookie) >= 0;
	return flow_action_has_entries(&rule->action) && rule->action.entries[0].id == FLOW_ACTION_POLICE;
}

static inline int eth_port_storm(struct eth_port *p, struct flow_cls_offload *f)
{
	struct flow_rule *rule = flow_cls_offload_flow_rule(f);
	struct netlink_ext_ack *extack = f->common.extack;
	struct eth_police police;
	int storm, ret;

	if (f->command == FLOW_CLS_DESTROY) {
		storm = eth_port_storm_of(p, f->cookie);
		p->storm_cookie[storm] = 0;	/* tc ignores a failure here and never retries: the class is free again */
		return p->ops->storm_limit(p->owner, p->id, storm, NULL);
	}
	if (f->command != FLOW_CLS_REPLACE)
		return -EOPNOTSUPP;
	storm = eth_port_storm_class(rule, extack);
	if (storm < 0)
		return storm;
	if (p->storm_cookie[storm] && p->storm_cookie[storm] != f->cookie) {
		NL_SET_ERR_MSG_MOD(extack, "this class already has its limit");
		return -EBUSY;
	}
	ret = eth_port_police(&rule->action, extack, &police);
	if (ret)
		return ret;
	ret = p->ops->storm_limit(p->owner, p->id, storm, &police);
	if (ret)
		NL_SET_ERR_MSG_MOD(extack, "the port refused the limit");
	else
		p->storm_cookie[storm] = f->cookie;
	return ret;
}

static inline int eth_port_matchall_cb(enum tc_setup_type type, void *data, void *priv, bool egress)
{
	struct tc_cls_matchall_offload *f = data;
	struct eth_port *p = priv;

	if (type != TC_SETUP_CLSMATCHALL || f->common.chain_index)
		return -EOPNOTSUPP;
	if (eth_port_is_mirror(p, egress, f))
		return p->ops->mirror ? eth_port_mirror(p, egress, f) : -EOPNOTSUPP;
	return p->ops->rate_limit ? eth_port_rate(p, egress, f) : -EOPNOTSUPP;
}

static inline int eth_port_in_cb(enum tc_setup_type type, void *data, void *priv)
{
	struct flow_cls_offload *f = data;
	struct eth_port *p = priv;

	if (type == TC_SETUP_CLSFLOWER) {
		if (f->common.chain_index)
			return -EOPNOTSUPP;
		if (eth_port_is_storm(p, f))
			return eth_port_storm(p, f);
		return p->ops->flower ? p->ops->flower(p->owner, p->id, f) : -EOPNOTSUPP;
	}
	return eth_port_matchall_cb(type, data, priv, false);
}

static inline int eth_port_out_cb(enum tc_setup_type type, void *data, void *priv)
{
	return eth_port_matchall_cb(type, data, priv, true);
}

static inline int eth_port_setup_tc(struct net_device *ndev, enum tc_setup_type type, void *type_data)
{
	static LIST_HEAD(block_cbs);
	struct eth_port *p = netdev_priv(ndev);
	struct flow_block_offload *f = type_data;
	bool egress;

	if (type != TC_SETUP_BLOCK || (!p->ops->rate_limit && !p->ops->mirror && !p->ops->flower && !p->ops->storm_limit))
		return -EOPNOTSUPP;
	egress = f->binder_type == FLOW_BLOCK_BINDER_TYPE_CLSACT_EGRESS;
	if (!egress && f->binder_type != FLOW_BLOCK_BINDER_TYPE_CLSACT_INGRESS)
		return -EOPNOTSUPP;
	return flow_block_cb_setup_simple(f, &block_cbs, egress ? eth_port_out_cb : eth_port_in_cb, p, p, false);
}

/* The tables live in the one function that hands them out: only the translation unit calling it holds a copy. */
static inline void eth_port_set_ops(struct net_device *ndev)
{
	static const struct net_device_ops ndo = {
		.ndo_open		= eth_port_open,
		.ndo_stop		= eth_port_stop,
		.ndo_start_xmit		= eth_port_xmit,
		.ndo_validate_addr	= eth_validate_addr,
		.ndo_set_mac_address	= eth_mac_addr,
		.ndo_setup_tc		= eth_port_setup_tc,
	};
	static const struct ethtool_ops eto = {
		.get_drvinfo		= eth_port_drvinfo,
		.get_link		= ethtool_op_get_link,
		.get_link_ksettings	= eth_port_get_ksettings,
		.set_link_ksettings	= eth_port_set_ksettings,
		.get_sset_count		= eth_port_sset_count,
		.get_strings		= eth_port_strings,
		.get_ethtool_stats	= eth_port_ethtool_stats,
		.get_pauseparam		= eth_port_get_pause,
		.set_pauseparam		= eth_port_set_pause,
		.get_regs_len		= eth_port_regs_len,
		.get_regs		= eth_port_get_regs,
	};

	ndev->netdev_ops = &ndo;
	ndev->ethtool_ops = &eto;
}

static inline void eth_ports_withdraw(struct eth_port_set *set);

/* a failed probe of the MAC's later blocks still withdraws the sockets (idempotent with the driver's teardown) */
static inline void eth_ports_release(void *set)
{
	eth_ports_withdraw(set);
}

/* The port's on-board peer through its reset once, at probe (none declared: nothing, 0). The pulse is needed even after a
 * warm restart: the line may stay released across it, and the peer would keep its old session. */
static inline int eth_port_peer_reset(struct device *dev, struct device_node *np)
{
	struct gpio_desc *rst = devm_fwnode_gpiod_get(dev, of_fwnode_handle(np), "reset", GPIOD_OUT_HIGH, "port-peer-reset");
	u32 us;

	if (PTR_ERR_OR_ZERO(rst) == -ENOENT)
		return 0;
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "%pOF: reset-gpios\n", np);
	if (of_property_read_u32(np, "reset-assert-us", &us))
		return dev_err_probe(dev, -EINVAL, "%pOF: reset-gpios without reset-assert-us\n", np);
	fsleep(us);
	gpiod_set_value_cansleep(rst, 0);
	return 0;
}

/* Allocate the sockets the DT declares under @dev's "ports" (none: nothing, 0). Freed with @dev (devm). */
static inline int eth_ports_probe(struct device *dev, struct eth_port_set *set, void *owner, struct net_device *cpu,
				  const struct eth_port_ops *ops)
{
	struct device_node *ports = of_get_child_by_name(dev->of_node, "ports");
	int ret = 0, err;

	if (!ports)
		return 0;
	if (!ops->pause_get || !ops->pause_set || !ops->regs) {
		of_node_put(ports);
		return dev_err_probe(dev, -EOPNOTSUPP, "the driver gives no pause or register dump for its sockets\n");
	}
	for_each_available_child_of_node_scoped(ports, np) {
		struct net_device *ndev;
		struct eth_port *p;
		phy_interface_t mode;
		const char *label;
		u32 id;

		if (of_property_read_u32(np, "reg", &id) || id >= ETH_PORT_SLOTS || set->port[id] ||
		    of_property_read_string(np, "label", &label)) {
			ret = dev_err_probe(dev, -EINVAL, "%pOF: bad reg or label\n", np);
			break;
		}
		ret = eth_port_peer_reset(dev, np);
		if (ret)
			break;
		ndev = devm_alloc_etherdev_mqs(dev, sizeof(*p), 1, ops->rx_queues);
		if (!ndev) {
			ret = -ENOMEM;
			break;
		}
		SET_NETDEV_DEV(ndev, dev);
		strscpy(ndev->name, label, IFNAMSIZ);
		eth_port_set_ops(ndev);
		if (ops->rate_limit) {
			ndev->hw_features |= NETIF_F_HW_TC;
			ndev->features |= NETIF_F_HW_TC;
		}
		p = netdev_priv(ndev);
		*p = (struct eth_port){ .owner = owner, .ops = ops, .cpu = cpu, .ndev = ndev, .id = id };
		p->xge = !of_get_phy_mode(np, &mode) && mode == PHY_INTERFACE_MODE_10GBASER;
		p->serdes = p->xge || eth_port_fixed_link(np);
		p->phy_np = of_parse_phandle(np, "phy-handle", 0);
		p->np = of_node_get(np);
		set->port[id] = p;
		if (p->serdes && !p->xge && of_get_phy_mode(np, &mode)) {
			ret = dev_err_probe(dev, -EINVAL, "%pOF: fixed-link without a phy-mode\n", np);
			break;
		}
		if (p->serdes && (!IS_ENABLED(CONFIG_PHYLINK) || !ops->xge_interfaces || !ops->xge_config ||
				  !ops->xge_link)) {
			ret = dev_err_probe(dev, -EOPNOTSUPP, "%pOF: a SerDes port but no SerDes driver or no PHYLINK\n",
					    np);
			break;
		}
		if (!(p->xge ? ops->xge_stats : ops->ge_stats)) {
			ret = dev_err_probe(dev, -EOPNOTSUPP, "%pOF: the driver gives no counters for this socket\n", np);
			break;
		}
		if (!p->serdes && !p->phy_np) {
			ret = dev_err_probe(dev, -EINVAL, "%pOF: neither phy-handle, 10gbase-r nor fixed-link\n", np);
			break;
		}
		if (eth_port_phylink(p)) {
			ret = eth_port_xge_create(dev, p, mode);
			if (ret)
				break;
		}
	}
	of_node_put(ports);
	err = devm_add_action_or_reset(dev, eth_ports_release, set);	/* after the netdevs: runs before their free */
	return ret ?: err;
}

/* Register every socket (the CPU port registered first: they take its address). */
static inline int eth_ports_publish(struct device *dev, struct eth_port_set *set)
{
	unsigned int id;
	int ret;

	for (id = 0; id < ETH_PORT_SLOTS; id++) {
		struct eth_port *p = set->port[id];

		if (!p)
			continue;
		eth_hw_addr_set(p->ndev, p->cpu->dev_addr);
		netif_carrier_off(p->ndev);
		ret = eth_register_netdev(p->ndev, NULL, ETH_PORT_ABSENT);
		if (ret)
			return dev_err_probe(dev, ret, "port %u: register_netdev failed\n", id);
		p->registered = true;
		WRITE_ONCE(set->rx_dev[id], p->ndev);
		dev_info(dev, "port %u: %s (%s)\n", id, p->ndev->name,
			 p->xge ? "XFI, phylink" : p->serdes ? "fixed-link SerDes, phylink" : "GE PHY");
	}
	return 0;
}

/* Before the CPU port and its rings go: no RX reader left, then every socket unregistered. */
static inline void eth_ports_withdraw(struct eth_port_set *set)
{
	unsigned int id;

	for (id = 0; id < ETH_PORT_SLOTS; id++)
		WRITE_ONCE(set->rx_dev[id], NULL);
	synchronize_net();
	for (id = 0; id < ETH_PORT_SLOTS; id++) {
		struct eth_port *p = set->port[id];

		if (!p)
			continue;
		if (p->registered)
			unregister_netdev(p->ndev);
		p->registered = false;
		if (IS_ENABLED(CONFIG_PHYLINK) && p->pl)	/* RTNL not held here, as phylink_destroy needs */
			phylink_destroy(p->pl);
		p->pl = NULL;
		of_node_put(p->phy_np);
		p->phy_np = NULL;
		of_node_put(p->np);
		p->np = NULL;
	}
}

/* The shared TX ring freed descriptors: wake the sockets it stopped. */
static inline void eth_ports_wake(struct eth_port_set *set)
{
	unsigned int id;

	for (id = 0; id < ETH_PORT_SLOTS; id++) {
		struct net_device *ndev = READ_ONCE(set->rx_dev[id]);

		if (ndev && netif_queue_stopped(ndev))
			netif_wake_queue(ndev);
	}
}

#endif /* _ETH_PORT_NETDEV_H */
