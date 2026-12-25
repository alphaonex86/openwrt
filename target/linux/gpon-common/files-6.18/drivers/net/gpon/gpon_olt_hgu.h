/* SPDX-License-Identifier: GPL-2.0-or-later */
/* TIER: CORE */
/*
 * gpon_olt_hgu.h -- what an OLT sets of a routing ONU (HGU) over the vendor OMCI MEs of the HSGQ/Realtek ONUs: its
 * WAN interfaces, WAN ACL, LAN address and DHCP server, web accounts. One text line sets one item, here checked and
 * kept; gpon_olt_omci.c sends it. Grammar and MEs: docs/reference/network/OLT-MANAGEMENT.md.
 */
#ifndef GPON_OLT_HGU_H
#define GPON_OLT_HGU_H

#include <linux/types.h>

/* origin: the HSGQ G01 stock OLT sends them, instance = WAN index; 248, 249 (X400AXF, X111W) and 65350 (X111W) are
 * the ONUs' own plugins too */
#define OMCI_ME_HGU_WAN_PROFILE	248
#define OMCI_ME_HGU_WAN_DATA	249
#define OMCI_ME_HGU_WAN_IPV6	65350
#define OMCI_ME_HGU_WAN_PPPOE	65354	/* characters 25..64 of the PPPoE user and password */
#define OMCI_ME_HGU_LAN_DHCP	64399
#define OMCI_ME_HGU_ACCOUNT	245	/* #7 rights, #8 name, #9 password of instance 1 */

#define GPON_OLT_HGU_LINE	640	/* one item written or shown: the longest is a PPPoE WAN with static IPv6 */
#define GPON_OLT_HGU_WANS	8
#define GPON_OLT_HGU_PPPOE_LEN	64
#define GPON_OLT_HGU_NAME_LEN	20	/* a web account's name or password, a DHCP domain */
#define GPON_OLT_HGU_SERVICE_LEN 24

enum gpon_olt_hgu_item {
	GPON_OLT_HGU_WAN0,
	GPON_OLT_HGU_ACL = GPON_OLT_HGU_WANS,
	GPON_OLT_HGU_LAN,
	GPON_OLT_HGU_USER,	/* the ONU's web account of rights 0 */
	GPON_OLT_HGU_ADMIN,	/* the one of rights 1 */
	GPON_OLT_HGU_ITEMS,
};

/* the values are the wire's */
enum { GPON_OLT_WAN_TR069, GPON_OLT_WAN_INTERNET, GPON_OLT_WAN_OTHER, GPON_OLT_WAN_VOICE, GPON_OLT_WAN_VOICE_TR069 = 6 };
enum { GPON_OLT_WAN_STATIC, GPON_OLT_WAN_DHCP, GPON_OLT_WAN_PPPOE, GPON_OLT_WAN_BRIDGE };
enum { GPON_OLT_WAN_IPV4 = 1, GPON_OLT_WAN_IPV6 = 2 };
enum { GPON_OLT_WAN_IP6_DHCP = 1, GPON_OLT_WAN_IP6_STATIC, GPON_OLT_WAN_IP6_AUTO };
enum { GPON_OLT_LAN_DHCP_OFF, GPON_OLT_LAN_DHCP_RELAY, GPON_OLT_LAN_DHCP_SERVER };

struct gpon_olt_wan {
	u32 ip, mask, gw, dns[2];
	u16 vlan;		/* 0: untagged */
	u16 mtu;
	u16 mvlan;		/* multicast VLAN, 0: none */
	u16 ports;		/* bits 0..3 LAN 1..4, 4..7 and 8..11 the SSIDs of each radio */
	u8 type;
	u8 mode;
	u8 pri;
	u8 igmp;
	u8 proto;		/* a mask: GPON_OLT_WAN_IPV4 | GPON_OLT_WAN_IPV6 */
	u8 auth;		/* PPPoE: 0 auto, 1 CHAP, 2 PAP */
	u8 ip6;
	u8 prefix6;
	u8 addr6[16], gw6[16], dns6[2][16];
	char user[GPON_OLT_HGU_PPPOE_LEN + 1];
	char password[GPON_OLT_HGU_PPPOE_LEN + 1];	/* write-only: never shown or logged */
	char service[GPON_OLT_HGU_SERVICE_LEN + 1];
};

/* which services the ONU answers on its WAN: a TCP port, 0: refused */
struct gpon_olt_hgu_acl {
	u16 telnet, http, https;
	u8 icmp;
};

struct gpon_olt_hgu_lan {
	u32 ip, mask, gw, relay, start, end, lease, dns[2];
	u8 dhcp;
	char domain[GPON_OLT_HGU_NAME_LEN + 1];
};

struct gpon_olt_hgu_account {
	char name[GPON_OLT_HGU_NAME_LEN + 1];
	char password[GPON_OLT_HGU_NAME_LEN + 1];	/* write-only: never shown or logged */
};

struct gpon_olt_hgu_conf {
	u16 set;		/* bit per enum gpon_olt_hgu_item; a clear one is left to the ONU */
	struct gpon_olt_wan wan[GPON_OLT_HGU_WANS];
	struct gpon_olt_hgu_acl acl;
	struct gpon_olt_hgu_lan lan;
	struct gpon_olt_hgu_account account[2];
};

/* "<item> clear" | "<item> <key>=<value> ...", @args split in place; a key absent takes its default -> the item, or
 * -EINVAL and @c unchanged; @changed: the item is not what it was */
int gpon_olt_hgu_parse(struct gpon_olt_hgu_conf *c, char *args, bool *changed);

#endif /* GPON_OLT_HGU_H */
