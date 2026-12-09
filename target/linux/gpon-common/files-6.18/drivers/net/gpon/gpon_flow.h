/* SPDX-License-Identifier: GPL-2.0-or-later */
/* TIER: CORE. */
#ifndef GPON_FLOW_H
#define GPON_FLOW_H

#include <linux/types.h>

#include "gpon_flow_diag.h"

struct flow_rule;

/* The 5-tuple, in HOST byte order and with no hardware in sight. */
struct gpon_flow_key {
	u32 ip_sa;		/* source address, host order		*/
	u32 ip_da;		/* destination address, host order	*/
	u16 l4_sport;
	u16 l4_dport;
	u8  ip_protocol;	/* IPPROTO_TCP or IPPROTO_UDP		*/
	u8  ip_ver;		/* 0 = IPv4, 6 = IPv6 (ip6_* below)	*/
	u32 ip6_sa[4];		/* IPv6 words, each host order		*/
	u32 ip6_da[4];
};

/* Decode one TC flow rule into a key. */
/* @why (optional) receives the NAMED cause -- the four refusals here all
 * return -EOPNOTSUPP, so the errno alone cannot tell them apart. */
int gpon_flow_key_from_tc(struct flow_rule *rule, struct gpon_flow_key *key,
			  enum gpon_flow_refusal *why);

#endif /* GPON_FLOW_H */
