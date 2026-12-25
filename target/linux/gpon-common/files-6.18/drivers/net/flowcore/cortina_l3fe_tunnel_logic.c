// SPDX-License-Identifier: GPL-2.0-only
/* TIER: FAMILY */
/* See cortina_l3fe_tunnel_logic.h. */
#include <linux/bits.h>
#include <linux/string.h>
#include <linux/types.h>

#include "cortina_l3fe_tunnel_logic.h"

void cn_tun4in6_control(u32 w[CN_TUN_DUAL_WORDS], bool cut_a)
{
	static const u32 ctl_a[] = { 0x0003f800, 0x02801fff, 0xe03f80ff, 0xfc004000, 0x0005fcc1 };
	static const u32 ctl_b[] = { 0x00fe0000, 0x2800ffff, 0x00fe01ff, 0xf8008000, 0x0005fcc1 };

	memset(w, 0, CN_TUN_DUAL_WORDS * sizeof(*w));
	memcpy(&w[CN_TUN_DUAL_WORDS - 5], cut_a ? ctl_a : ctl_b, sizeof(ctl_b));
}

/* Key bits set to 1 are "do not care". */
#define KEY1_W10_NO_VID		0xffffffffu
#define KEY1_W10_VID		0x7fffffffu
#define KEY1_W9_VID		0xfff5e000u	/* the VID sits in bits 12:1 */
#define FIB0_W1_ANY		0x09000004u
#define FIB0_W0_ANY		0x00000200u

u32 cn_tun4in6_action_row(u32 key_row)
{
	return (key_row >> 1) << 3 | 4;
}

void cn_tun4in6_decap_rule(struct cn_tun_cls_rule *r, const u32 remote[4], u8 igr_if, u16 vid)
{
	static const struct cn_tun_cls_rule any = {
		.key = {
			{ 0x0f380000, 0x0001ffff, 0xffffffff, 0, 0, 0, 0,
			  0x407fffff, 0x9fffffff, 0xffffffff, 0xffffffff },
			{ 0, 0, 0x001fff80, 0x0480007f, 0xfffffff7, 0xffffffff, 0xffffffff,
			  0xdfffffff, 0xffffffff, 0xffffffff, KEY1_W10_NO_VID },
		},
		.fib = {
			{ FIB0_W0_ANY, FIB0_W1_ANY, 0x1c000000, 0, 0, 0x40010000, 0 },
			{ 0x00800000, 0, 0, 0, 0, 0, 0 },
		},
	};

	*r = any;
	memcpy(&r->key[0][3], remote, 4 * sizeof(u32));
	if (vid) {
		r->key[1][9] = KEY1_W9_VID | (u32)(vid & 0xfff) << 1;
		r->key[1][10] = KEY1_W10_VID;
	}
	/* the 6-bit ingress interface straddles the two low words */
	r->fib[0][0] |= igr_if >> 4 & 0x3;
	r->fib[0][1] |= (u32)(igr_if & 0xf) << 28;
}
