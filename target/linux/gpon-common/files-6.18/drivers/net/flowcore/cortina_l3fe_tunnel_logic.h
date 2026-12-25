/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: FAMILY */
/* cortina_l3fe_tunnel_logic.h -- the L3PE dual-header and L3-CLS words of a 4in6 (DS-Lite) tunnel. */
#ifndef _CORTINA_L3FE_TUNNEL_LOGIC_H
#define _CORTINA_L3FE_TUNNEL_LOGIC_H

#include <linux/types.h>

#define CN_TUN_DUAL_WORDS	16	/* one dual table row, in register order */
#define CN_TUN_CLS_KEY_WORDS	11	/* one L3-CLS key row, in register order */
#define CN_TUN_CLS_FIB_WORDS	7	/* one L3-CLS action row, in register order */

/* One classifier rule: a key wider than a row takes an even/odd pair. */
struct cn_tun_cls_rule {
	u32 key[2][CN_TUN_CLS_KEY_WORDS];
	u32 fib[2][CN_TUN_CLS_FIB_WORDS];
};

/* How the pushed header is edited and the received one popped; cut A packs the word differently. */
void cn_tun4in6_control(u32 w[CN_TUN_DUAL_WORDS], bool cut_a);
/* WAN frames from @remote (tagged @vid, 0 = untagged) enter as interface @igr_if, keyed on the inner packet. */
void cn_tun4in6_decap_rule(struct cn_tun_cls_rule *r, const u32 remote[4], u8 igr_if, u16 vid);
/* The first of the rule's two action rows: a pair-wide key at even @key_row does not use key_row * 4. */
u32 cn_tun4in6_action_row(u32 key_row);

#endif /* _CORTINA_L3FE_TUNNEL_LOGIC_H */
