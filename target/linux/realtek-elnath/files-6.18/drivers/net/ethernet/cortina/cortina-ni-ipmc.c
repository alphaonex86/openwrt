// SPDX-License-Identifier: GPL-2.0-only
/* TIER: FAMILY */
/* Routed IPv4 multicast in the L3FE: WAN -> the one LAN socket that has a link. eth_ipmr_watch.h says which (S,G) routes
 * the hardware may take; each is one main-hash entry (profile 2, tuple 1, source + group + PON ingress) that sends the frame to that
 * port, as a unicast flow. More sockets need one copy each: an action naming a replication group (mc = 1) loops the
 * frames inside the chip and takes the LAN down (measured 2026-12-25), so the CPU forwards those. An entry is removed
 * before a changed one is added: between the two the group misses and the CPU forwards it. Included by
 * cortina-ni-flowoffload.c.
 *
 * Copyright (C) 2026 Confiared <contact@confiared.com>
 */
#include "eth_ipmr_watch.h"

#ifdef ETH_IPMR_WATCH
#include "eth_mc_filter.h"

#define CN_MC_PROFILE		2	/* the CLS multicast rows stamp it */
#define CN_MC_MASK_ID		9	/* that profile's tuple 1: l3fe_mask_lo[9] */

struct cn_ipmr {
	struct eth_ipmr		r;
	struct cn_l3e		*l3e;
	struct eth_mc_entry	next[ETH_IPMR_ROUTES];	/* w = source, group, ldpid */
	struct eth_mc_entry	hw[ETH_IPMR_ROUTES];	/* under cn_flow_offload_mutex */
	unsigned int		n_hw;
	u32			installs, removals, failures;
};

static struct cn_ipmr *cn_ipmr;

/* A routed downstream frame to LAN port @ldpid: the LAN source MAC, TTL - 1, no tag and no PPPoE header left. The group's
 * destination MAC is already the right one. */
static void cn_mc_act(struct cn_l3e_act *act, u32 ldpid)
{
	memset(act, 0, sizeof(*act));
	cn_l3e_set_ds_egress(act, ldpid);
	act->chk_msk_ptr = CN_MC_MASK_ID;
	act->ip_ttl_dec = 1;
	act->ip_ttl_zero_drop = 1;
	act->vlan_vld = 1;		/* SET mode: vlan_cnt tags left, none */
	act->pppoe_set = 1;		/* SET mode: pppoe_vld clear, no header left */
}

/* STG0 keeps the PON as ingress port of a frame that is not for the router's MAC: a LAN frame of the group misses. */
static struct cn_l3e_key cn_mc_key(u32 src, u32 grp)
{
	return (struct cn_l3e_key){ .ip_sa_0 = src, .ip_da_0 = grp, .ip_vld = 1, .lspid = CA_NI_LSPID_PON };
}

/* eth_mc_reconcile's table access. As cn_flow_remove(): cn_l3e_flow_del() frees the slot before the engine confirms, so
 * it is never kept for a retry: another flow may own it by then. */
static int cn_ipmr_del(void *ctx, const struct eth_mc_entry *e)
{
	struct cn_ipmr *m = ctx;
	struct cn_l3e *l3e = m->l3e;
	struct cn_flow_priv *f = l3e->entry_by_idx[e->idx];
	int ret;

	l3e->entry_by_idx[e->idx] = NULL;
	l3e->bucket_occ[e->idx / CN_L3E_AGE_SLOTS]--;
	ret = cn_l3e_flow_del(l3e, e->idx, f->crc16);
	if (ret) {
		m->failures++;
		pr_warn_ratelimited("cortina-ipmc: %pI4h entry %u teardown incomplete (%d); its counter stays reserved\n",
				    &e->grp, e->idx, ret);
	} else {
		cn_flow_mib_release(l3e, f);
	}
	kfree(f);
	m->removals++;
	pr_info("cortina-ipmc: %pI4h back to the CPU\n", &e->grp);
	return 0;
}

static int cn_ipmr_add(void *ctx, struct eth_mc_entry *e)
{
	struct cn_l3e_key key = cn_mc_key(e->w[0], e->w[1]);
	struct cn_ipmr *m = ctx;
	struct cn_l3e *l3e = m->l3e;
	struct cn_flow_priv *f = kzalloc(sizeof(*f), GFP_KERNEL);
	struct cn_l3e_act act;
	int ret = -ENOMEM;

	if (!f)
		goto fail;
	cn_mc_act(&act, e->w[2]);
	cn_flow_mib_assign(l3e, f, &act);
	ret = cn_l3e_flow_add(l3e, &key, &act, CN_MC_PROFILE, CN_MC_MASK_ID, &f->hash_idx, &f->crc16);
	if (ret) {
		cn_flow_mib_release(l3e, f);
		goto fail;
	}
	f->ds = true;
	f->last_hit = f->installed_at = jiffies;
	l3e->entry_by_idx[f->hash_idx] = f;
	l3e->bucket_occ[f->hash_idx / CN_L3E_AGE_SLOTS]++;
	e->idx = f->hash_idx;
	m->installs++;
	pr_info("cortina-ipmc: %pI4h from %pI4h routed by the L3FE to port %u\n", &e->grp, &e->w[0], e->w[2]);
	return 0;
fail:
	kfree(f);
	m->failures++;
	pr_warn_ratelimited("cortina-ipmc: %pI4h not installed (%d): the CPU forwards it\n", &e->grp, ret);
	return ret;
}

/* Under cn_flow_offload_mutex: the hash holds exactly the routes of the first @n_want groups of r.want. */
static void cn_ipmr_apply(struct cn_ipmr *m, unsigned int n_want)
{
	const struct eth_ipmr_sg *s;
	unsigned int i, j, n = 0;
	int ret = n_want ? cn_l3e_arm_ds(m->l3e) : 0;

	if (ret) {
		m->failures++;
		m->r.why = "the LAN source MAC would not program";
		pr_warn_ratelimited("cortina-ipmc: downstream egress not armed (%d): the CPU forwards multicast\n", ret);
		n_want = 0;
	}
	for (i = 0; i < m->r.n_snap; i++) {
		s = &m->r.snap[i];
		for (j = 0; j < n_want && m->r.snap[m->r.want[j]].grp != s->grp; j++)
			;
		if (j == n_want)
			continue;
		if (!s->ports) {
			m->r.why = "no LAN socket has a link";
			continue;
		}
		if (!is_power_of_2(s->ports)) {
			m->r.why = "more than one LAN socket has a link";
			continue;
		}
		m->next[n++] = (struct eth_mc_entry){ .w = { s->src, s->grp, __ffs(s->ports) }, .grp = s->grp };
	}
	eth_mc_reconcile(m->hw, &m->n_hw, ETH_IPMR_ROUTES, m->next, n, cn_ipmr_del, cn_ipmr_add, m);
}

/* eth0 is every LAN socket (NI port = ldpid): a group goes to each one with a link, as the CPU sends it. */
static u32 cn_ipmr_ports(void *ctx, const struct net_device *dev)
{
	struct cortina_ni_tx *tx = ctx;

	return dev == tx->netdev ? READ_ONCE(tx->lan_link) & (BIT(CN_L3E_LAN_PORT_LDPID_MAX + 1) - 1) : 0;
}

/* The sockets with a link changed. Any context. */
void cortina_ni_ipmr_kick(void)
{
	struct cn_ipmr *m = READ_ONCE(cn_ipmr);

	if (m)
		eth_ipmr_kick(&m->r);
}

static void cn_ipmr_sync(struct work_struct *work)
{
	struct cn_ipmr *m = container_of(to_delayed_work(work), struct cn_ipmr, r.sync);
	struct cortina_ni_tx *tx = m->l3e->ni->tx;
	struct net_device *br;
	unsigned int n_want;

	rtnl_lock();
	br = netdev_master_upper_dev_get(tx->netdev);
	n_want = eth_ipmr_decide(&m->r, br, cortina_ni_pon_wan_ndev_get(), cn_ipmr_ports, tx);
	rtnl_unlock();
	if (n_want && (!cn_l3e_install_ok || !hw_ds_offload)) {
		m->r.why = "downstream hardware forwarding is off";
		n_want = 0;
	}
	mutex_lock(&cn_flow_offload_mutex);
	cn_ipmr_apply(m, n_want);
	mutex_unlock(&cn_flow_offload_mutex);
}

/* Before the sockets and the engine go away. */
void cortina_ni_ipmr_stop(void)
{
	struct cn_ipmr *m = cn_ipmr;

	if (!m)
		return;
	eth_ipmr_stop(&m->r);
	mutex_lock(&cn_flow_offload_mutex);
	cn_ipmr_apply(m, 0);
	if (m->n_hw)
		pr_warn("cortina-ipmc: %u group(s) left in the L3FE at stop\n", m->n_hw);
	cn_ipmr = NULL;
	mutex_unlock(&cn_flow_offload_mutex);
}

static int cn_ipmr_start(struct cn_l3e *l3e)
{
	struct cn_ipmr *m = devm_kzalloc(l3e->dev, sizeof(*m), GFP_KERNEL);
	int ret;

	if (!m)
		return -ENOMEM;
	m->l3e = l3e;
	ret = eth_ipmr_start(&m->r, cn_ipmr_sync);
	if (!ret)
		cn_ipmr = m;
	return ret;
}

/* Under cn_flow_offload_mutex. */
static void __maybe_unused cn_ipmr_show(struct seq_file *sf)
{
	struct cn_ipmr *m = cn_ipmr;
	struct cn_flow_priv *f;
	unsigned int i;
	u32 packets;
	u64 bytes;

	if (!m) {
		seq_puts(sf, "ipmc: not followed, the CPU forwards multicast\n");
		return;
	}
	seq_printf(sf, "ipmc routes %u wanted %u kept_for_cpu %u in_hw %u installs %u removals %u failures %u why %s\n",
		   m->r.n_sg, m->r.n_want, m->r.n_keep, m->n_hw, m->installs, m->removals, m->failures, m->r.why ?: "-");
	for (i = 0; i < m->n_hw; i++) {
		f = m->l3e->entry_by_idx[m->hw[i].idx];
		seq_printf(sf, "  ipmc %pI4h from %pI4h port %u at %u", &m->hw[i].w[1], &m->hw[i].w[0], m->hw[i].w[2],
			   m->hw[i].idx);
		if (f->mib && !cn_flow_mib_read(m->l3e, CN_FLOW_MIB_FIRST + f->mib - 1, &bytes, &packets))
			seq_printf(sf, " packets %u\n", packets - f->mib_packets);
		else
			seq_puts(sf, " packets not counted\n");
	}
}
#else
void cortina_ni_ipmr_kick(void)
{
}

void cortina_ni_ipmr_stop(void)
{
}

static int cn_ipmr_start(struct cn_l3e *l3e)
{
	return -EOPNOTSUPP;
}

static void __maybe_unused cn_ipmr_show(struct seq_file *sf)
{
	seq_puts(sf, "ipmc: built without IP_MROUTE, BRIDGE_IGMP_SNOOPING or NET_SWITCHDEV\n");
}
#endif
