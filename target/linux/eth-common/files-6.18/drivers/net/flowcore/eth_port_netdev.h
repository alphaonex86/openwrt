/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* eth_port_netdev.h -- one netdev per front-panel socket behind a CPU port, declared in DT: a "ports" child of the
 * MAC node holds port@<hardware port> { label; phy-handle | phy-mode = "10gbase-r"; }. The driver gives how a frame
 * leaves through one port and what a GE link-up writes; its RX hands a frame to eth_port_rx_dev(<source port>).
 * A socket rides the CPU port's rings: opening it opens the CPU port. */
#ifndef _ETH_PORT_NETDEV_H
#define _ETH_PORT_NETDEV_H

#include <linux/etherdevice.h>
#include <linux/ethtool.h>
#include <linux/of.h>
#include <linux/of_mdio.h>
#include <linux/of_net.h>
#include <linux/phy.h>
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

struct eth_port_ops {
	netdev_tx_t	(*xmit)(struct sk_buff *skb, struct net_device *ndev, unsigned int port);
	void		(*link_up)(void *owner, unsigned int port, const struct phy_device *phydev);
	int		(*xge_open)(void *owner, unsigned int port, struct device_node *np);	/* XFI: up, link not awaited */
	bool		(*xge_link)(void *owner, unsigned int port);	/* XFI: PCS link now */
	const struct eth_port_stats *ge_stats, *xge_stats;
	/* 802.3x pause at the socket's MAC, forced: the MAC never follows the negotiation */
	void		(*pause_get)(void *owner, unsigned int port, bool xge, bool *tx, bool *rx);
	void		(*pause_set)(void *owner, unsigned int port, bool xge, bool tx, bool rx);
	/* ethtool -d: (offset, value) pairs into @pairs (NULL: count only) -> the pair count */
	unsigned int	(*regs)(void *owner, unsigned int port, bool xge, u32 *pairs);
	/* tc matchall + police offload: the socket's ingress or egress rate in kbps, 0 = unlimited (NULL: none) */
	int		(*rate_limit)(void *owner, unsigned int port, bool egress, u32 kbps);
	/* tc flower offload on the socket's ingress: @f's command for frames entering @port (NULL: none) */
	int		(*flower)(void *owner, unsigned int port, struct flow_cls_offload *f);
	const char	*driver;
	unsigned int	rx_queues;
};

struct eth_port {
	void			*owner;	/* first: a driver reading netdev_priv() as its context pointer still can */
	const struct eth_port_ops *ops;
	struct net_device	*cpu;
	struct net_device	*ndev;
	struct device_node	*phy_np;	/* GE: its PHY; NULL on an XFI port */
	struct device_node	*np;		/* the port's own node */
	unsigned int		id;		/* hardware port: source port on RX, destination on TX */
	bool			xge;
	bool			registered;
	bool			pause_forced, pause_tx, pause_rx;	/* ethtool -A, replayed after an XFI open */
	unsigned long		rate_cookie[2];	/* the matchall each direction's rate came from (ingress, egress) */
	struct delayed_work	xge_poll;	/* XFI: the carrier follows the PCS link */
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

#define ETH_PORT_XGE_POLL	HZ

static inline void eth_port_xge_poll(struct work_struct *work)
{
	struct eth_port *p = container_of(to_delayed_work(work), struct eth_port, xge_poll);
	bool link = p->ops->xge_link(p->owner, p->id);

	if (link != netif_carrier_ok(p->ndev)) {
		if (link)
			netif_carrier_on(p->ndev);
		else
			netif_carrier_off(p->ndev);
		netdev_info(p->ndev, "Link is %s\n", link ? "Up - 10Gbps/Full" : "Down");
	}
	schedule_delayed_work(&p->xge_poll, ETH_PORT_XGE_POLL);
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
	if (p->xge) {
		ret = p->ops->xge_open(p->owner, p->id, p->np);
		if (ret) {
			netdev_err(ndev, "XFI bring-up failed (%d)\n", ret);
			return ret;
		}
		if (p->pause_forced)	/* the bring-up wrote the MAC's default back */
			p->ops->pause_set(p->owner, p->id, true, p->pause_tx, p->pause_rx);
		netif_carrier_off(ndev);
		netif_start_queue(ndev);
		schedule_delayed_work(&p->xge_poll, 0);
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

	if (p->xge)
		cancel_delayed_work_sync(&p->xge_poll);
	netif_stop_queue(ndev);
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
	bool up = netif_carrier_ok(ndev);

	if (!p->xge) {
		if (!ndev->phydev)
			return -ENODEV;
		phy_ethtool_ksettings_get(ndev->phydev, cmd);
		return 0;
	}
	ethtool_link_ksettings_zero_link_mode(cmd, supported);
	ethtool_link_ksettings_add_link_mode(cmd, supported, 10000baseSR_Full);
	ethtool_link_ksettings_add_link_mode(cmd, supported, FIBRE);
	linkmode_copy(cmd->link_modes.advertising, cmd->link_modes.supported);
	cmd->base.port = PORT_FIBRE;
	cmd->base.autoneg = AUTONEG_DISABLE;
	cmd->base.speed = up ? SPEED_10000 : SPEED_UNKNOWN;
	cmd->base.duplex = up ? DUPLEX_FULL : DUPLEX_UNKNOWN;
	return 0;
}

static inline int eth_port_set_ksettings(struct net_device *ndev, const struct ethtool_link_ksettings *cmd)
{
	struct eth_port *p = netdev_priv(ndev);

	if (p->xge)
		return -EOPNOTSUPP;	/* fixed 10G XFI */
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

/* One matchall per direction whose only action is a police: a byte rate, over it dropped. */
static inline int eth_port_rate(struct eth_port *p, bool egress, struct tc_cls_matchall_offload *f)
{
	struct netlink_ext_ack *extack = f->common.extack;
	const struct flow_action_entry *a;
	u64 kbps;
	int ret;

	if (f->command == TC_CLSMATCHALL_DESTROY) {
		if (f->cookie != p->rate_cookie[egress])
			return 0;
		ret = p->ops->rate_limit(p->owner, p->id, egress, 0);
		if (!ret)
			p->rate_cookie[egress] = 0;
		return ret;
	}
	if (f->command != TC_CLSMATCHALL_REPLACE)
		return -EOPNOTSUPP;
	if (p->rate_cookie[egress] && p->rate_cookie[egress] != f->cookie) {
		NL_SET_ERR_MSG_MOD(extack, "this direction already has its rate");
		return -EBUSY;
	}
	if (!flow_offload_has_one_action(&f->rule->action)) {
		NL_SET_ERR_MSG_MOD(extack, "one police action only");
		return -EOPNOTSUPP;
	}
	a = &f->rule->action.entries[0];
	if (a->id != FLOW_ACTION_POLICE || !a->police.rate_bytes_ps || a->police.rate_pkt_ps ||
	    a->police.peakrate_bytes_ps || a->police.avrate || a->police.overhead ||
	    a->police.exceed.act_id != FLOW_ACTION_DROP ||
	    (a->police.notexceed.act_id != FLOW_ACTION_PIPE && a->police.notexceed.act_id != FLOW_ACTION_ACCEPT)) {
		NL_SET_ERR_MSG_MOD(extack, "police rate <bytes/s> conform-exceed drop only");
		return -EOPNOTSUPP;
	}
	kbps = div_u64(a->police.rate_bytes_ps * 8, 1000);
	if (!kbps || kbps > U32_MAX) {
		NL_SET_ERR_MSG_MOD(extack, "rate out of the port's range");
		return -ERANGE;
	}
	ret = p->ops->rate_limit(p->owner, p->id, egress, kbps);
	if (ret)
		NL_SET_ERR_MSG_MOD(extack, "the port refused the rate");
	else
		p->rate_cookie[egress] = f->cookie;
	return ret;
}

static inline int eth_port_rate_cb(enum tc_setup_type type, void *data, void *priv, bool egress)
{
	struct tc_cls_matchall_offload *f = data;
	struct eth_port *p = priv;

	if (type != TC_SETUP_CLSMATCHALL || f->common.chain_index || !p->ops->rate_limit)
		return -EOPNOTSUPP;
	return eth_port_rate(p, egress, f);
}

static inline int eth_port_in_cb(enum tc_setup_type type, void *data, void *priv)
{
	struct flow_cls_offload *f = data;
	struct eth_port *p = priv;

	if (type == TC_SETUP_CLSFLOWER)
		return p->ops->flower && !f->common.chain_index ? p->ops->flower(p->owner, p->id, f) : -EOPNOTSUPP;
	return eth_port_rate_cb(type, data, priv, false);
}

static inline int eth_port_rate_out_cb(enum tc_setup_type type, void *data, void *priv)
{
	return eth_port_rate_cb(type, data, priv, true);
}

static inline int eth_port_setup_tc(struct net_device *ndev, enum tc_setup_type type, void *type_data)
{
	static LIST_HEAD(block_cbs);
	struct eth_port *p = netdev_priv(ndev);
	struct flow_block_offload *f = type_data;
	bool egress;

	if (type != TC_SETUP_BLOCK || (!p->ops->rate_limit && !p->ops->flower))
		return -EOPNOTSUPP;
	egress = f->binder_type == FLOW_BLOCK_BINDER_TYPE_CLSACT_EGRESS;
	if (!egress && f->binder_type != FLOW_BLOCK_BINDER_TYPE_CLSACT_INGRESS)
		return -EOPNOTSUPP;
	return flow_block_cb_setup_simple(f, &block_cbs, egress ? eth_port_rate_out_cb : eth_port_in_cb, p, p,
					  false);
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

/* Allocate the sockets the DT declares under @dev's "ports" (none: nothing, 0). Freed with @dev (devm). */
static inline int eth_ports_probe(struct device *dev, struct eth_port_set *set, void *owner, struct net_device *cpu,
				  const struct eth_port_ops *ops)
{
	struct device_node *ports = of_get_child_by_name(dev->of_node, "ports");
	int ret = 0;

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
		p->phy_np = of_parse_phandle(np, "phy-handle", 0);
		p->np = of_node_get(np);
		INIT_DELAYED_WORK(&p->xge_poll, eth_port_xge_poll);
		set->port[id] = p;
		if (p->xge && (!ops->xge_open || !ops->xge_link)) {
			ret = dev_err_probe(dev, -EOPNOTSUPP, "%pOF: 10gbase-r but the driver has no XFI\n", np);
			break;
		}
		if (!(p->xge ? ops->xge_stats : ops->ge_stats)) {
			ret = dev_err_probe(dev, -EOPNOTSUPP, "%pOF: the driver gives no counters for this socket\n", np);
			break;
		}
		if (!p->xge && !p->phy_np) {
			ret = dev_err_probe(dev, -EINVAL, "%pOF: neither phy-handle nor 10gbase-r\n", np);
			break;
		}
	}
	of_node_put(ports);
	return ret;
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
		dev_info(dev, "port %u: %s (%s)\n", id, p->ndev->name, p->xge ? "XFI 10G" : "GE PHY");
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
