/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* eth_rx_routed.h -- an L3 engine routes a downstream flow to a LAN host behind the CPU port (eth_cpu_host.h): the
 * frame reaches the CPU already rewritten, sent from the LAN interface's MAC, through the port it entered by. This
 * tells such a candidate and reads its tuple; the caller still proves the flow is one it offloaded. PURE: host-tested.
 */
#ifndef ETH_RX_ROUTED_H
#define ETH_RX_ROUTED_H

#include <linux/types.h>

struct eth_l4_tuple {
	u32	saddr, daddr;	/* host order */
	u16	sport, dport;
	u8	proto;
};

static inline u32 eth_rx_be16(const u8 *p)
{
	return (u32)p[0] << 8 | p[1];
}

/* -> true: untagged unicast IPv4 TCP/UDP, unfragmented, from @lan_mac, lengths within @len; its tuple in *t. */
static inline bool eth_rx_routed_tuple(const u8 *f, unsigned int len, const u8 *lan_mac, struct eth_l4_tuple *t)
{
	unsigned int i, ihl;
	const u8 *ip, *l4;

	if (len < 14 + 20 + 4 || (f[0] & 1) || eth_rx_be16(f + 12) != 0x0800)
		return false;
	for (i = 0; i < 6; i++)
		if (f[6 + i] != lan_mac[i])
			return false;
	ip = f + 14;
	ihl = (ip[0] & 0xf) * 4;
	if ((ip[0] >> 4) != 4 || ihl < 20 || eth_rx_be16(ip + 2) < ihl + 4 || 14 + eth_rx_be16(ip + 2) > len ||
	    (eth_rx_be16(ip + 6) & 0x3fff) || (ip[9] != 6 && ip[9] != 17))
		return false;
	l4 = ip + ihl;
	t->proto = ip[9];
	t->saddr = eth_rx_be16(ip + 12) << 16 | eth_rx_be16(ip + 14);
	t->daddr = eth_rx_be16(ip + 16) << 16 | eth_rx_be16(ip + 18);
	t->sport = eth_rx_be16(l4);
	t->dport = eth_rx_be16(l4 + 2);
	return true;
}
#endif
