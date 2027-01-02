/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* eth_ipmr_watch.h -- which routed IPv4 multicast a switch may forward by itself, on any chip: ipmr's routes (the fib
 * notifier) say what the router sends from the WAN to the LAN bridge, the bridge MDB says which port joined. A group a
 * port outside the switch (WiFi) joined stays on the CPU, the only path to that port. A chip keeps its table entries.
 */
#ifndef _ETH_IPMR_WATCH_H
#define _ETH_IPMR_WATCH_H

#include <linux/notifier.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#define ETH_IPMR_VIFS	32	/* MAXVIFS */
#define ETH_IPMR_ROUTES	32

enum eth_ipmr_vif { ETH_IPMR_VIF_NONE, ETH_IPMR_VIF_WAN, ETH_IPMR_VIF_LAN, ETH_IPMR_VIF_OTHER };

/* One (S,G) route: its parent VIF, the VIFs it goes to (bit v = TTL threshold below 255), whether its source routes out
 * of the WAN (RPF: igmpproxy also roots LAN sources at the WAN), the switch ports that joined and a joined CPU-only port */
struct eth_ipmr_sg {
	u32	src, grp;
	u8	parent;
	bool	via_wan, cpu;
	u32	oifs;
	u32	ports;
};

/* @ports: the switch ports behind the bridge port that joined, 0 = only the CPU reaches it. The bridge names a group by
 * its MAC, which holds 23 of its bits: a namesake group gets its ports too. */
static inline void eth_ipmr_joined(struct eth_ipmr_sg *sg, unsigned int n, const u8 *mac, u32 ports)
{
	u32 low = (u32)(mac[3] & 0x7f) << 16 | (u32)mac[4] << 8 | mac[5];
	unsigned int i;

	if (mac[0] != 0x01 || mac[1] != 0x00 || mac[2] != 0x5e)
		return;
	for (i = 0; i < n; i++) {
		if ((sg[i].grp & 0x7fffff) != low)
			continue;
		if (ports)
			sg[i].ports |= ports;
		else
			sg[i].cpu = true;
	}
}

static inline bool eth_ipmr_offloadable(const struct eth_ipmr_sg *s, const u8 *vif_kind)
{
	unsigned int v;

	if (s->cpu || !s->via_wan || s->parent >= ETH_IPMR_VIFS || vif_kind[s->parent] != ETH_IPMR_VIF_WAN || !s->oifs)
		return false;
	for (v = 0; v < ETH_IPMR_VIFS; v++)
		if ((s->oifs & (1u << v)) && vif_kind[v] != ETH_IPMR_VIF_LAN)
			return false;
	return true;
}

/* The groups the switch may route WAN -> LAN: every (S,G) of the group comes from the WAN and goes to the LAN bridge
 * alone, no CPU-only listener. out[] = the index of one (S,G) per group. */
static inline unsigned int eth_ipmr_wanted(const struct eth_ipmr_sg *sg, unsigned int n_sg, const u8 *vif_kind,
					   unsigned int *out, unsigned int max)
{
	unsigned int i, j, n = 0;
	bool ok;

	for (i = 0; i < n_sg && n < max; i++) {
		ok = true;
		for (j = 0; j < n_sg && ok; j++)
			if (sg[j].grp == sg[i].grp && (j < i || !eth_ipmr_offloadable(&sg[j], vif_kind)))
				ok = false;	/* seen already, or a sibling is not ours */
		if (ok)
			out[n++] = i;
	}
	return n;
}

/* The routed groups a CPU-only port joined. */
static inline unsigned int eth_ipmr_kept(const struct eth_ipmr_sg *sg, unsigned int n_sg)
{
	unsigned int i, j, n = 0;

	for (i = 0; i < n_sg; i++) {
		for (j = 0; j < i && sg[j].grp != sg[i].grp; j++)
			;
		n += j == i && sg[i].cpu;	/* eth_ipmr_joined() marks every (S,G) of a group */
	}
	return n;
}

struct eth_ipmr {
	struct notifier_block	fib_nb, mdb_nb;
	struct delayed_work	sync;		/* the driver's: eth_ipmr_decide(), then its tables */
	spinlock_t		lock;		/* the notifier copies below */
	int			vif_ifindex[ETH_IPMR_VIFS];
	bool			watching;
	struct eth_ipmr_sg	sg[ETH_IPMR_ROUTES];
	unsigned int		n_sg;
	bool			lost;		/* an (S,G) did not fit: route nothing */
	/* the sync work's own (one work item never runs twice at once) */
	struct eth_ipmr_sg	snap[ETH_IPMR_ROUTES];	/* every (S,G), routed or not */
	unsigned int		n_snap;
	bool			sg_lost;
	u8			vif_kind[ETH_IPMR_VIFS];
	u16			vif_vid[ETH_IPMR_VIFS];
	unsigned int		want[ETH_IPMR_ROUTES];	/* one snap[] index per group to route */
	unsigned int		n_want, n_keep;
	const char		*why;		/* the last reason nothing is routed */
};

#ifdef __KERNEL__
#include <linux/if_vlan.h>
#include <linux/netdevice.h>

/* The joins or routes may have changed. Any context. */
static inline void eth_ipmr_kick(struct eth_ipmr *m)
{
	if (READ_ONCE(m->watching))
		mod_delayed_work(system_wq, &m->sync, 0);
}

static inline bool eth_ipmr_is_wan(const struct net_device *dev, const struct net_device *wan)
{
	return wan && (dev == wan || (is_vlan_dev(dev) && vlan_dev_real_dev(dev) == wan));
}

#if IS_ENABLED(CONFIG_IP_MROUTE) && IS_ENABLED(CONFIG_BRIDGE_IGMP_SNOOPING) && IS_ENABLED(CONFIG_NET_SWITCHDEV)
#define ETH_IPMR_WATCH	1
#endif
#endif

#if defined(ETH_IPMR_WATCH)
#include <linux/if_bridge.h>
#include <linux/mroute.h>
#include <linux/mroute_base.h>
#include <net/fib_notifier.h>
#include <net/route.h>
#include <net/switchdev.h>

static inline void eth_ipmr_sg_note(struct eth_ipmr *m, const struct mfc_cache *c, bool del)
{
	const struct mr_mfc *r = &c->_c;
	struct eth_ipmr_sg s = { .src = ntohl(c->mfc_origin), .grp = ntohl(c->mfc_mcastgrp), .parent = r->mfc_parent };
	unsigned int i, v;

	for (v = r->mfc_un.res.minvif; v < r->mfc_un.res.maxvif && v < ETH_IPMR_VIFS; v++)
		if (r->mfc_un.res.ttls[v] < 255)
			s.oifs |= BIT(v);
	for (i = 0; i < m->n_sg; i++)
		if (m->sg[i].src == s.src && m->sg[i].grp == s.grp)
			break;
	if (del) {
		if (i < m->n_sg)
			m->sg[i] = m->sg[--m->n_sg];
		if (!m->n_sg)
			m->lost = false;
		return;
	}
	if (i == m->n_sg) {
		if (m->n_sg == ETH_IPMR_ROUTES) {
			m->lost = true;	/* an untracked sibling could forbid a group */
			return;
		}
		m->n_sg++;
	}
	m->sg[i] = s;
}

/* Atomic context: copy, then let the work program the switch. */
static inline int eth_ipmr_fib_event(struct notifier_block *nb, unsigned long event, void *ptr)
{
	struct eth_ipmr *m = container_of(nb, struct eth_ipmr, fib_nb);
	struct vif_entry_notifier_info *vif = ptr;
	struct mfc_entry_notifier_info *mfc = ptr;

	if (vif->info.family != RTNL_FAMILY_IPMR)
		return NOTIFY_DONE;
	spin_lock_bh(&m->lock);
	switch (event) {
	case FIB_EVENT_VIF_ADD:
	case FIB_EVENT_VIF_DEL:
		if (vif->tb_id == RT_TABLE_DEFAULT && vif->vif_index < ETH_IPMR_VIFS)
			m->vif_ifindex[vif->vif_index] = event == FIB_EVENT_VIF_ADD ? vif->dev->ifindex : 0;
		break;
	case FIB_EVENT_ENTRY_ADD:
	case FIB_EVENT_ENTRY_REPLACE:
	case FIB_EVENT_ENTRY_DEL:
		if (mfc->tb_id == RT_TABLE_DEFAULT)
			eth_ipmr_sg_note(m, (const struct mfc_cache *)mfc->mfc, event == FIB_EVENT_ENTRY_DEL);
		break;
	default:
		spin_unlock_bh(&m->lock);
		return NOTIFY_DONE;
	}
	spin_unlock_bh(&m->lock);
	mod_delayed_work(system_wq, &m->sync, 0);
	return NOTIFY_DONE;
}

/* A port joined or left a group: eth_ipmr_decide() reads the whole MDB again. */
static inline int eth_ipmr_mdb_event(struct notifier_block *nb, unsigned long event, void *ptr)
{
	struct eth_ipmr *m = container_of(nb, struct eth_ipmr, mdb_nb);
	struct switchdev_notifier_port_obj_info *info = ptr;

	if ((event == SWITCHDEV_PORT_OBJ_ADD || event == SWITCHDEV_PORT_OBJ_DEL) &&
	    info->obj->id == SWITCHDEV_OBJ_ID_PORT_MDB)
		mod_delayed_work(system_wq, &m->sync, 0);
	return NOTIFY_DONE;
}

struct eth_ipmr_replay {
	struct notifier_block	nb;
	struct eth_ipmr		*m;
	u32			ports;
};

static inline int eth_ipmr_replay_one(struct notifier_block *nb, unsigned long event, void *ptr)
{
	struct eth_ipmr_replay *r = container_of(nb, struct eth_ipmr_replay, nb);
	struct switchdev_notifier_port_obj_info *info = ptr;

	if (event == SWITCHDEV_PORT_OBJ_ADD && info->obj->id == SWITCHDEV_OBJ_ID_PORT_MDB)
		eth_ipmr_joined(r->m->snap, r->m->n_snap, SWITCHDEV_OBJ_PORT_MDB(info->obj)->addr, r->ports);
	return NOTIFY_DONE;
}

static inline bool eth_ipmr_via_wan(struct net_device *wan, u32 src)
{
	struct flowi4 fl4 = { .daddr = htonl(src) };
	struct rtable *rt;
	bool via;

	if (!wan)
		return false;
	rt = ip_route_output_key(dev_net(wan), &fl4);
	if (IS_ERR(rt))
		return false;
	via = eth_ipmr_is_wan(rt->dst.dev, wan);
	ip_rt_put(rt);
	return via;
}

/* Under RTNL: snap[], every VIF classified, and in want[] the groups the switch may route from @wan to the ports of the
 * LAN bridge @br; @ports(@ctx, dev) = the switch ports behind a bridge port, 0 when only the CPU reaches it.
 * -> n_want; 0 and m->why when none may. */
static inline unsigned int eth_ipmr_decide(struct eth_ipmr *m, struct net_device *br, struct net_device *wan,
					   u32 (*ports)(void *ctx, const struct net_device *dev), void *ctx)
{
	struct eth_ipmr_replay replay = { .nb.notifier_call = eth_ipmr_replay_one, .m = m };
	int ifindex[ETH_IPMR_VIFS], ret;
	struct net_device *dev;
	struct list_head *iter;
	unsigned int v;

	ASSERT_RTNL();
	m->n_want = m->n_keep = 0;
	spin_lock_bh(&m->lock);
	m->sg_lost = m->lost;
	m->n_snap = m->lost ? 0 : m->n_sg;
	memcpy(m->snap, m->sg, m->n_snap * sizeof(*m->sg));
	memcpy(ifindex, m->vif_ifindex, sizeof(ifindex));
	spin_unlock_bh(&m->lock);

	for (v = 0; v < ETH_IPMR_VIFS; v++) {
		dev = ifindex[v] ? __dev_get_by_index(&init_net, ifindex[v]) : NULL;
		m->vif_vid[v] = 0;
		if (!dev) {
			m->vif_kind[v] = ETH_IPMR_VIF_NONE;
		} else if (dev == br) {
			m->vif_kind[v] = ETH_IPMR_VIF_LAN;
		} else if (eth_ipmr_is_wan(dev, wan)) {
			m->vif_kind[v] = ETH_IPMR_VIF_WAN;
			m->vif_vid[v] = is_vlan_dev(dev) ? vlan_dev_vlan_id(dev) : 0;
		} else {
			m->vif_kind[v] = ETH_IPMR_VIF_OTHER;
		}
	}
	if (m->sg_lost) {
		m->why = "more (S,G) routes than tracked";
		return 0;
	}
	if (!br || !netif_is_bridge_master(br) || !br_multicast_enabled(br)) {
		m->why = "the LAN port is in no bridge running IGMP snooping";
		return 0;
	}
	if (!m->n_snap) {
		m->why = "no multicast route";
		return 0;
	}
	for (v = 0; v < m->n_snap; v++)
		m->snap[v].via_wan = eth_ipmr_via_wan(wan, m->snap[v].src);
	netdev_for_each_lower_dev(br, dev, iter) {
		replay.ports = ports(ctx, dev);
		ret = switchdev_bridge_port_replay(dev, dev, NULL, NULL, &replay.nb, NULL);
		if (ret) {
			pr_warn_ratelimited("eth-ipmr: the groups %s joined are not readable (%d): the CPU forwards\n",
					    netdev_name(dev), ret);
			m->why = "a bridge port's groups are not readable";
			return 0;
		}
	}
	m->n_keep = eth_ipmr_kept(m->snap, m->n_snap);
	m->n_want = eth_ipmr_wanted(m->snap, m->n_snap, m->vif_kind, m->want, ETH_IPMR_ROUTES);
	m->why = m->n_want ? NULL : "no route goes from the WAN to the LAN bridge alone";
	return m->n_want;
}

static inline void eth_ipmr_stop(struct eth_ipmr *m)
{
	if (!m->watching)
		return;		/* never started */
	WRITE_ONCE(m->watching, false);
	unregister_fib_notifier(&init_net, &m->fib_nb);
	unregister_switchdev_blocking_notifier(&m->mdb_nb);
	disable_delayed_work_sync(&m->sync);	/* a kick past its own check queues nothing any more */
}

/* -> 0 with a first @sync queued (the joins made before this moment), or the notifier's error */
static inline int eth_ipmr_start(struct eth_ipmr *m, work_func_t sync)
{
	int ret;

	spin_lock_init(&m->lock);
	INIT_DELAYED_WORK(&m->sync, sync);
	m->why = "no multicast route yet";
	m->mdb_nb.notifier_call = eth_ipmr_mdb_event;
	ret = register_switchdev_blocking_notifier(&m->mdb_nb);
	if (ret)
		return ret;
	m->fib_nb.notifier_call = eth_ipmr_fib_event;
	ret = register_fib_notifier(&init_net, &m->fib_nb, NULL, NULL);
	if (ret) {
		unregister_switchdev_blocking_notifier(&m->mdb_nb);
		cancel_delayed_work_sync(&m->sync);
		return ret;
	}
	WRITE_ONCE(m->watching, true);
	mod_delayed_work(system_wq, &m->sync, 0);
	return 0;
}
#endif

#endif
