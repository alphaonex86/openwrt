// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CORE */
/* See flow_tunnel.h. */
#include <linux/etherdevice.h>
#include <linux/if_arp.h>
#include <linux/netdevice.h>
#include <linux/printk.h>
#include <linux/seq_file.h>
#include <net/ip6_tunnel.h>
#include <net/ipv6_stubs.h>
#include <net/neighbour.h>
#include <net/rtnetlink.h>

#include "flow_tunnel.h"
#include "gpon_flow_offload.h"

#define IP6_VERSION_WORD	0x60000000u
#define IP6_IPIP_HOP_LIMIT	0x000004ffu	/* length 0, next header 4 (IPv4), hop limit 255 */

bool flow_tunnel_is_ip6tnl(const struct net_device *dev)
{
	return dev && dev->type == ARPHRD_TUNNEL6 && dev->rtnl_link_ops &&
	       !strcmp(dev->rtnl_link_ops->kind, "ip6tnl");
}

int flow_tunnel_resolve(struct net_device *tun, struct flow_tunnel_path *p)
{
	const struct __ip6_tnl_parm *parm = &((struct ip6_tnl *)netdev_priv(tun))->parms;
	struct flowi6 fl6 = {
		.flowi6_oif = parm->link,
		.flowi6_proto = IPPROTO_IPIP,
		.flowi6_mark = parm->fwmark,
		.saddr = parm->laddr,
		.daddr = parm->raddr,
	};
	struct dst_entry *dst;
	struct neighbour *n;
	int err = 0;

	/* MAP-E port sets, per-packet metadata and IPv6-in-IPv6 are not expressed by one static header */
	if (parm->fmrs || parm->collect_md || (parm->proto && parm->proto != IPPROTO_IPIP) ||
	    ipv6_addr_any(&parm->laddr) || ipv6_addr_any(&parm->raddr))
		return -EOPNOTSUPP;
	dst = ipv6_stub->ipv6_dst_lookup_flow(dev_net(tun), NULL, &fl6, NULL);
	if (IS_ERR(dst))
		return PTR_ERR(dst);
	if (dst->dev->type != ARPHRD_ETHER) {	/* a PPPoE WAN under the tunnel */
		err = -EOPNOTSUPP;
		goto out;
	}
	n = dst_neigh_lookup(dst, &parm->raddr);
	if (!n) {
		err = -ENOENT;
		goto out;
	}
	neigh_ha_snapshot(p->gw_mac, n, dst->dev);
	if (!(READ_ONCE(n->nud_state) & NUD_VALID) || !is_valid_ether_addr(p->gw_mac)) {
		neigh_event_send(n, NULL);
		err = -EAGAIN;
	}
	neigh_release(n);
	if (err)
		goto out;
	p->local = parm->laddr;
	p->remote = parm->raddr;
	p->mtu = READ_ONCE(tun->mtu);
	p->outer = dst->dev;
	dev_hold(p->outer);
out:
	dst_release(dst);
	return err;
}

void flow_tunnel_path_put(struct flow_tunnel_path *p)
{
	dev_put(p->outer);
	p->outer = NULL;
}

void flow_tunnel_to_outer(const struct flow_tunnel_path *p, struct gpon_flow_ctx *ctx, struct gpon_flow_act *act)
{
	if (ctx->ds_leg) {
		ctx->idev = p->outer;
	} else {
		ctx->odev = p->outer;
		ether_addr_copy(act->gw_dmac, p->gw_mac);
	}
}

void flow_tunnel_ip6_header(u32 w[FLOW_TUNNEL_IP6_WORDS], const u32 local[4], const u32 remote[4])
{
	w[0] = IP6_VERSION_WORD;
	w[1] = IP6_IPIP_HOP_LIMIT;
	memcpy(&w[2], local, 4 * sizeof(*w));
	memcpy(&w[6], remote, 4 * sizeof(*w));
}

int flow_tunnel_get(const struct flow_tunnel_table *t, void __iomem *hw, const struct flow_tunnel_path *p)
{
	int slot, free = -1, err;

	if (p->mtu > t->max_mtu)
		return -EOPNOTSUPP;
	for (slot = 0; slot < t->count; slot++) {
		struct flow_tunnel_slot *s = &t->slots[slot];

		if (!s->users) {
			if (free < 0)
				free = slot;
			continue;
		}
		if (!ipv6_addr_equal(&s->path.remote, &p->remote))
			continue;
		/* the decap rule knows the far end only: one configuration at a time */
		if (!ipv6_addr_equal(&s->path.local, &p->local) || s->path.mtu != p->mtu ||
		    s->path.vid != p->vid)
			return -EBUSY;
		s->users++;
		return slot;
	}
	if (free < 0)
		return -ENOSPC;
	err = t->program(hw, free, p);
	if (err)
		return err;
	t->slots[free].path = *p;
	t->slots[free].path.outer = NULL;
	t->slots[free].users = 1;
	return free;
}

void flow_tunnel_put(const struct flow_tunnel_table *t, void __iomem *hw, int slot)
{
	if (--t->slots[slot].users)
		return;
	if (t->clear(hw, slot))
		pr_err("flow_tunnel: slot %d decap rule not removed\n", slot);
}

void flow_tunnel_show(struct seq_file *m, const struct flow_tunnel_table *t)
{
	int slot;

	for (slot = 0; slot < t->count; slot++) {
		const struct flow_tunnel_slot *s = &t->slots[slot];

		if (s->users)
			seq_printf(m, "tunnel[%d]: 4in6 %pI6c -> %pI6c mtu=%u vid=%u flows=%u\n", slot,
				   &s->path.local, &s->path.remote, s->path.mtu, s->path.vid, s->users);
	}
}
