/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* flow_tunnel.h - a 4in6 (DS-Lite) tunnel WAN for a flow engine: its outer path, and the hardware slots its flows
 * share. The engine's row writes come in through struct flow_tunnel_table. */
#ifndef _FLOW_TUNNEL_H
#define _FLOW_TUNNEL_H

#include <linux/if_ether.h>
#include <linux/in6.h>
#include <linux/types.h>

struct gpon_flow_act;
struct gpon_flow_ctx;
struct net_device;
struct seq_file;

#define FLOW_TUNNEL_IP6_WORDS	10	/* an IPv6 header */

struct flow_tunnel_path {
	struct in6_addr		local, remote;
	struct net_device	*outer;		/* the WAN under the tunnel, held until flow_tunnel_path_put() */
	u8			gw_mac[ETH_ALEN];	/* the next hop of the outer packet */
	u16			mtu;		/* of the inner packet */
	u16			vid;		/* the outer WAN's tag, 0 = untagged; the caller fills it */
};

struct flow_tunnel_slot {
	struct flow_tunnel_path	path;		/* .outer unused: a slot holds no device */
	unsigned int		users;		/* flows */
};

/* One engine's slots and how it writes them; @hw is its register window. Both writes return 0 or -errno. */
struct flow_tunnel_table {
	struct flow_tunnel_slot	*slots;
	int			count;
	u16			max_mtu;	/* the largest inner packet a slot can name */
	int (*program)(void __iomem *hw, int slot, const struct flow_tunnel_path *p);
	int (*clear)(void __iomem *hw, int slot);
};

bool flow_tunnel_is_ip6tnl(const struct net_device *dev);
/* @tun's outer path; -EOPNOTSUPP for a tunnel one static header cannot express, -EAGAIN while its next hop is unresolved */
int flow_tunnel_resolve(struct net_device *tun, struct flow_tunnel_path *p);
void flow_tunnel_path_put(struct flow_tunnel_path *p);
/* A flow of the tunnel becomes the same flow of the WAN under it. */
void flow_tunnel_to_outer(const struct flow_tunnel_path *p, struct gpon_flow_ctx *ctx, struct gpon_flow_act *act);
/* The outer header an engine pushes, in host order, its payload length left 0. Addresses in host order, MSW first. */
void flow_tunnel_ip6_header(u32 w[FLOW_TUNNEL_IP6_WORDS], const u32 local[4], const u32 remote[4]);

/* The caller serializes these. -> the slot carrying @p, programmed by its first user, or -errno */
int flow_tunnel_get(const struct flow_tunnel_table *t, void __iomem *hw, const struct flow_tunnel_path *p);
void flow_tunnel_put(const struct flow_tunnel_table *t, void __iomem *hw, int slot);
void flow_tunnel_show(struct seq_file *m, const struct flow_tunnel_table *t);

#endif /* _FLOW_TUNNEL_H */
