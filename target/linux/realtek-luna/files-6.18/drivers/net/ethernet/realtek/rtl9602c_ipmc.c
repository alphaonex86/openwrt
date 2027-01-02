// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CHIP */
/* RTL9602C routed IPv4 multicast in the switch: WAN -> the wired LAN ports; and the WAN's
 * multicast filter: the fibre's multicast nobody joined is dropped in the switch.
 *
 * ipmr's routes (the standard fib notifier) say which groups the router forwards
 * from the WAN to the LAN bridge; the bridge MDB (IGMP snooping) says which of them
 * a port outside the switch -- WiFi -- joined, and those stay on the CPU, the only
 * path to that port. The switch routes the rest: an L3 group entry in the L2 table
 * whose LAN ports rewrite through IPMC_TRAN[L34_NETIF_LAN] (the LAN interface's
 * MAC, untagged). Measured on the X111W 2026-11-01: 1900/1900 pps delivered, CPU
 * 65 % -> 12 %. Every other group or address the host joined on the WAN or a VLAN of it
 * (igmpproxy's upstream joins, ff02::1, a solicited-node address; ndo_set_rx_mode says when),
 * and every routed group the switch does not route, has an entry toward the CPU; the rest of
 * the fibre's multicast is dropped (stock drops it too). Included by luna_eth.c after
 * rtl9602c_l34_tc.c.
 *
 * Copyright (C) 2026 Confiared <contact@confiared.com>
 */
#ifdef ETH_IPMR_WATCH
#include <net/arp.h>

#define IPMC_TRAN(i)		(0x2A0C0 + 4 * (i))
#define LUT_CFG_IPMC_DIP_HASH	BIT(23)	/* IPv4 groups keyed by DIP + FID/VID, not by MAC */
#define SW_TBL_VLAN_RD(vid)	(SW_TBL_VLAN_WR(vid) & ~L2_CMD_WR)

/* Nothing else ARPs for an on-link source (an IPTV server in the WAN subnet): ask, so
 * the retry finds the next hop the interface tables need. */
static void ipmc_kick_next_hop(struct luna_eth *ep, u32 src)
{
	struct flowi4 fl4 = { .daddr = htonl(src) };
	struct neighbour *n;
	struct rtable *rt;
	__be32 nh;

	rt = ip_route_output_key(dev_net(ep->ndev), &fl4);
	if (IS_ERR(rt))
		return;
	nh = rt_nexthop(rt, fl4.daddr);
	n = __neigh_lookup(&arp_tbl, &nh, rt->dst.dev, 1);
	if (!IS_ERR_OR_NULL(n)) {
		neigh_event_send(n, NULL);
		neigh_release(n);
	}
	ip_rt_put(rt);
}

/* Every wired port sits behind the one LAN netdev. */
static u32 ipmc_ports(void *ctx, const struct net_device *dev)
{
	struct luna_eth *ep = ctx;

	return dev == ep->ndev;
}

/* The LAN interface row the TRAN entry rewrites through, programmed as the first
 * NAT flow would program it when no flow did yet. */
static int ipmc_provision(struct luna_eth *ep, u32 src)
{
	struct gpon_edge edge;
	const char *why = NULL;
	int ret = 0;

	mutex_lock(&rtl9602c_l34_tc_mutex);
	if (!ep->cs.l34.provisioned) {
		ret = gpon_edge_read(ep->ndev, ep->wan_ndev, src, &edge, &why);
		if (!ret) {
			ret = rtl9602c_l34_provision(&ep->cs.l34, &edge);
			why = "the interface tables would not program";
		}
	}
	mutex_unlock(&rtl9602c_l34_tc_mutex);
	if (ret)
		ep->cs.l34.ipmc.r.why = why;
	return ret;
}

static int sw_vlan_read(struct rtl9602c_l34 *l, u16 vid, u32 *entry)
{
	int ret = l2_busy_wait(l);

	if (ret)
		return ret;
	l34_wr(l, L2_CMD, SW_TBL_VLAN_RD(vid));
	ret = l2_busy_wait(l);
	if (!ret)
		*entry = l34_rd(l, L2_RDATA);
	return ret;
}

/* The same LUT key: an IPv4 group by its address, an L2 entry by its MAC, both in the same VLAN key. */
static bool mc_same_key(const u32 *a, const u32 *b)
{
	u32 l3 = l34_field_get(a, L3MC_L3LOOKUP_LSP, 1);

	if (l3 != l34_field_get(b, L3MC_L3LOOKUP_LSP, 1) ||
	    l34_field_get(a, L3MC_KEY_LSP, L3MC_KEY_W) != l34_field_get(b, L3MC_KEY_LSP, L3MC_KEY_W))
		return false;
	if (l3)
		return l34_field_get(a, L3MC_GIP_LSP, L3MC_GIP_W) == l34_field_get(b, L3MC_GIP_LSP, L3MC_GIP_W);
	return a[0] == b[0] && l34_field_get(a, 32, 16) == l34_field_get(b, 32, 16);
}

static bool mc_to_cpu(const u32 *w)
{
	return !l34_field_get(w, L3MC_WANSA_LSP, 1);
}

/* Clear VALID only and rewrite by hash, so the write finds this entry's own way;
 * the read by address then proves it gone. */
static int ipmc_lut_del(struct rtl9602c_l34 *l, const struct eth_mc_entry *h)
{
	u32 w[3];
	int ret;

	memcpy(w, h->w, sizeof(w));
	l34_field_set(w, L3MC_VALID_LSP, 1, 0);
	ret = l2uc_access(l, 0, w, false, true);
	if (ret < 0)
		return ret;
	ret = l2uc_access(l, h->idx, w, false, false);
	if (ret == -ENOENT)
		return 0;
	if (ret < 0)
		return ret;
	return l34_field_get(w, L3MC_VALID_LSP, 1) && mc_same_key(w, h->w) ? -EIO : 0;
}

static int ipmc_lut_add(struct rtl9602c_l34 *l, struct eth_mc_entry *h)
{
	u32 rd[3];
	int ret;

	ret = l2uc_access(l, 0, h->w, false, true);
	if (ret < 0)
		return ret == -ENOENT ? -ENOSPC : ret;
	h->idx = ret;
	ret = l2uc_access(l, h->idx, rd, false, false);
	if (ret < 0)
		return ret;
	if (memcmp(rd, h->w, sizeof(rd))) {
		pr_warn("rtl9602c-ipmc: %pI4h at %u reads %08x %08x %08x, written %08x %08x %08x\n",
			&h->grp, h->idx, rd[0], rd[1], rd[2], h->w[0], h->w[1], h->w[2]);
		return -EIO;
	}
	return 0;
}

/* eth_mc_reconcile's table access: the log and counters of one entry. */
static int ipmc_del_cb(void *ctx, const struct eth_mc_entry *e)
{
	struct luna_eth *ep = ctx;
	struct rtl9602c_ipmc *m = &ep->cs.l34.ipmc;
	int ret = ipmc_lut_del(&ep->cs.l34, e);

	if (ret) {
		m->failures++;
		pr_warn_ratelimited("rtl9602c-ipmc: %pI4h at %u would not clear (%d); still in the switch\n",
				    &e->grp, e->idx, ret);
		return ret;
	}
	m->removals++;
	if (!mc_to_cpu(e->w))
		pr_info("rtl9602c-ipmc: %pI4h back to the CPU (LUT %u)\n", &e->grp, e->idx);
	return 0;
}

static int ipmc_add_cb(void *ctx, struct eth_mc_entry *e)
{
	struct luna_eth *ep = ctx;
	struct rtl9602c_ipmc *m = &ep->cs.l34.ipmc;
	int ret = ipmc_lut_add(&ep->cs.l34, e);

	if (ret == -EIO && ipmc_lut_del(&ep->cs.l34, e))
		ret = 0;	/* written and not clearable: track it so a later sync retries */
	if (ret) {
		m->failures++;
		pr_warn_ratelimited("rtl9602c-ipmc: %pI4h %08x %08x not installed (%d): the CPU gets the fibre's multicast\n",
				    &e->grp, e->w[0], e->w[1], ret);
		return ret;
	}
	m->installs++;
	if (!mc_to_cpu(e->w))
		pr_info("rtl9602c-ipmc: %pI4h routed by the switch (LUT %u)\n", &e->grp, e->idx);
	return 0;
}

/* Encode next[*n]: the routed group `s` toward the LAN ports, else the join `k` toward the CPU.
 * -> false when its VLAN cannot be read. */
static bool ipmc_encode(struct luna_eth *ep, struct rtl9602c_ipmc *m, unsigned int n,
			const struct eth_ipmr_sg *s, const struct eth_mc_key *k)
{
	u16 vid = s ? (s->parent < ETH_IPMR_VIFS ? m->r.vif_vid[s->parent] : 0) : k->vid, key;
	struct eth_mc_entry *e = &m->next[n];
	u8 lan = BIT(ep->swm->n_copper) - 1;
	u32 vlan;
	bool ivl;

	vid = vid ?: SW_WAN_PVID;
	if (sw_vlan_read(&ep->cs.l34, vid, &vlan)) {
		m->failures++;
		pr_warn_ratelimited("rtl9602c-ipmc: VLAN %u unreadable: its group has no entry\n", vid);
		return false;
	}
	key = l34_vlan_lut_key(vlan, vid, &ivl);
	memset(e, 0, sizeof(*e));
	e->grp = s ? s->grp : k->grp;
	if (s)
		l34_l3mc_encode(e->w, s->grp, key, ivl, lan, L34_NETIF_LAN);
	else if (k->grp)
		l34_l3mc_cpu_encode(e->w, k->grp, key, ivl, ep->swm->cpu_port, lan);
	else
		l34_l2mc_cpu_encode(e->w, k->mac, key, ivl, ep->swm->cpu_port, lan);
	return true;
}

/* Under l34.lock: the LUT holds exactly the routed groups of m->r.want, and an entry toward
 * the CPU for every other group the host joined on the WAN or ipmr routes from it.
 * -> false when one of them is not in the LUT: the fibre's multicast must then reach the CPU. */
static bool ipmc_apply(struct luna_eth *ep, struct rtl9602c_ipmc *m, unsigned int n_want)
{
	struct rtl9602c_l34 *l = &ep->cs.l34;
	u8 lan = BIT(ep->swm->n_copper) - 1;
	unsigned int i, n = 0;
	bool all = true;

	if (n_want)
		l34_wr(l, IPMC_TRAN(L34_NETIF_LAN), l34_ipmc_tran_encode(lan, L34_NETIF_LAN));
	l34_wr(l, SW_LUT_CFG, l34_rd(l, SW_LUT_CFG) | LUT_CFG_IPMC_DIP_HASH);
	for (i = 0; i < n_want; i++)
		if (ipmc_encode(ep, m, n, &m->r.snap[m->r.want[i]], NULL))
			n++;
	/* a group ipmr routes from the WAN, not by the switch: the CPU needs its frames */
	for (i = 0; i < m->r.n_snap; i++) {
		const struct eth_ipmr_sg *s = &m->r.snap[i];

		if (s->parent < ETH_IPMR_VIFS && m->r.vif_kind[s->parent] == ETH_IPMR_VIF_WAN)
			eth_mc_key_add(&m->cpu, s->grp, NULL, m->r.vif_vid[s->parent]);
	}
	for (i = 0; i < m->cpu.n && n < MC_ENTRIES; i++)
		if (ipmc_encode(ep, m, n, NULL, &m->cpu.k[i]))
			eth_mc_next_keep(m->next, &n, mc_same_key);
		else
			all = false;
	all &= i == m->cpu.n && !m->cpu.lost;
	all &= !eth_mc_reconcile(m->hw, &m->n_hw, MC_ENTRIES, m->next, n, ipmc_del_cb, ipmc_add_cb, ep);
	for (i = m->n_cpu_hw = 0; i < m->n_hw; i++)
		m->n_cpu_hw += mc_to_cpu(m->hw[i].w);
	return all;
}

/* ndo_set_rx_mode of the WAN, atomic: the host joined or left a group there. */
static void rtl9602c_ipmc_kick(struct luna_eth *ep)
{
	eth_ipmr_kick(&ep->cs.l34.ipmc.r);
}

static void rtl9602c_ipmc_sync(struct work_struct *work)
{
	struct rtl9602c_ipmc *m = container_of(to_delayed_work(work), struct rtl9602c_ipmc, r.sync);
	struct luna_eth *ep = container_of(m, struct luna_eth, cs.l34.ipmc);
	bool all;
	int ret;

	if (!READ_ONCE(m->r.watching))
		return;
	rtnl_lock();
	m->cpu.n = 0;
	if (ep->wan_ndev)
		eth_mc_wan_joins(ep->wan_ndev, &m->cpu);
	eth_ipmr_decide(&m->r, netdev_master_upper_dev_get(ep->ndev), ep->wan_ndev, ipmc_ports, ep);
	rtnl_unlock();
	if (m->r.n_want) {
		u32 src = m->r.snap[m->r.want[0]].src;

		ret = ipmc_provision(ep, src);
		if (ret == -EAGAIN) {	/* next hop or WAN address not there yet: the stream must not wait for another event */
			ipmc_kick_next_hop(ep, src);
			mod_delayed_work(system_wq, &m->r.sync, HZ / 10);	/* ARP answers in ms; each 1 s of wait is 1 s of a stream on the CPU */
		}
		if (ret)
			m->r.n_want = 0;
	}
	mutex_lock(&ep->cs.l34.lock);
	all = ipmc_apply(ep, m, m->r.n_want);
	mutex_unlock(&ep->cs.l34.lock);
	if (ep->wan_ndev) {
		WRITE_ONCE(m->promiscuity, READ_ONCE(ep->wan_ndev->promiscuity));
		WRITE_ONCE(m->capturers, eth_mc_capturers(m->promiscuity, READ_ONCE(ep->wan_ndev->uc_promisc)));
	}
	WRITE_ONCE(m->overflow, !all || m->r.sg_lost);
	rtl9602c_pon_mc_policy(ep);
}

static void rtl9602c_ipmc_stop(void *data)
{
	struct luna_eth *ep = data;
	struct rtl9602c_ipmc *m = &ep->cs.l34.ipmc;

	eth_ipmr_stop(&m->r);
	rtl9602c_pon_mc_policy(ep);
	m->r.n_snap = m->cpu.n = 0;
	mutex_lock(&ep->cs.l34.lock);
	ipmc_apply(ep, m, 0);
	mutex_unlock(&ep->cs.l34.lock);
	if (m->n_hw)
		pr_warn("rtl9602c-ipmc: %u group(s) left in the switch at stop\n", m->n_hw);
}

static int rtl9602c_ipmc_start(struct luna_eth *ep)
{
	struct rtl9602c_ipmc *m = &ep->cs.l34.ipmc;

	m->cpu.k = m->cpu_key;
	m->cpu.max = MC_CPU_KEYS;
	return eth_ipmr_start(&m->r, rtl9602c_ipmc_sync);
}
#else
static void rtl9602c_ipmc_kick(struct luna_eth *ep)
{
}

static void rtl9602c_ipmc_stop(void *data)
{
}

static int rtl9602c_ipmc_start(struct luna_eth *ep)
{
	ep->cs.l34.ipmc.r.why = "built without IP_MROUTE, BRIDGE_IGMP_SNOOPING or NET_SWITCHDEV";
	return -EOPNOTSUPP;
}
#endif
