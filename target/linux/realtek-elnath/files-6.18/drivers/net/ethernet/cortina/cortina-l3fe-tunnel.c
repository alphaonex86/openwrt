// SPDX-License-Identifier: GPL-2.0-only
/* TIER: FAMILY */
/* cortina-l3fe-tunnel.c - 4in6 (DS-Lite) tunnel WAN in the L3FE/L3PE: the outer IPv6 header is pushed and
 * popped by the engine. Upstream a flow egresses through the tunnel's L3-IF; downstream an L3-CLS rule on
 * the far end's address hands the inner packet to the flow hash. */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/printk.h>

#include "cortina-l3fe.h"
#include "cortina-l3fe-regs.h"
#include "cortina-l3fe-tunnel.h"
#include "cortina_l3fe_tunnel_logic.h"

/* Indirect tables: the data words follow the access register. */
#define L3FE_CLS_KEY		0x3380
#define L3FE_CLS_FIB		0x33b0
#define L3PE_DUAL		0x3548
#define  L3PE_DUAL_CONTENT(n)	(n)
#define  L3PE_DUAL_CONTROL(n)	(0x10 | (n))
#define L3PE_MTU(i)		(0x3520 + ((i) >> 1) * 4)	/* two 14-bit sizes a word */
#define L3PE_MTU_MASK(i)	((i) & 1 ? GENMASK(29, 16) : GENMASK(13, 0))

#define CN_TUN_L3IF(slot)	(16 + (slot))

#define CA_SIP_CHIP_REV		0x82001106
#define CA_SIP_CHIP_REV_ARG	0x12345678
#define CA_CHIP_REV_A		'A'

/* Write one row and read it back: a lost row would send customer traffic out under a wrong header. */
static int cn_tun_row_write(void __iomem *ne, u32 access, u32 row, const u32 *w, unsigned int words)
{
	unsigned int i;
	int err;

	for (i = 0; i < words; i++)
		writel(w[i], ne + access + 4 + 4 * i);
	writel(L3FE_GO | L3FE_WRITE | row, ne + access);
	err = l3fe_access_wait(ne, access, L3FE_GO);
	if (err)
		return err;
	writel(L3FE_GO | row, ne + access);
	err = l3fe_access_wait(ne, access, L3FE_GO);
	if (err)
		return err;
	for (i = 0; i < words; i++) {
		u32 got = readl(ne + access + 4 + 4 * i);

		if (got != w[i]) {
			pr_err("cortina-l3fe: tunnel table 0x%x row %u word %u reads %08x, wrote %08x\n",
			       access, row, i, got, w[i]);
			return -EIO;
		}
	}
	return 0;
}

static int cn_tun_decap_clear(void __iomem *ne, int slot)
{
	static const u32 none[CN_TUN_CLS_KEY_WORDS];
	int even = cn_tun_row_write(ne, L3FE_CLS_KEY, CN_TUN_CLS_ROW(slot), none, ARRAY_SIZE(none));
	int odd = cn_tun_row_write(ne, L3FE_CLS_KEY, CN_TUN_CLS_ROW(slot) + 1, none, ARRAY_SIZE(none));

	return even ? even : odd;
}

static bool cn_chip_is_cut_a(void)
{
	struct arm_smccc_res res;

	arm_smccc_1_1_invoke(CA_SIP_CHIP_REV, CA_SIP_CHIP_REV_ARG, 0, 0, &res);
	/* like stock: an old secure firmware that does not know the call means cut A */
	return (s32)res.a0 <= CA_CHIP_REV_A;
}

static int cn_tun_program(void __iomem *ne, int slot, const struct flow_tunnel_path *p)
{
	u32 local[4], remote[4], w[CN_TUN_DUAL_WORDS] = {};
	struct cn_tun_cls_rule rule;
	unsigned int i;
	u32 action_row;
	int err;

	be32_to_cpu_array(local, p->local.s6_addr32, 4);
	be32_to_cpu_array(remote, p->remote.s6_addr32, 4);
	flow_tunnel_ip6_header(w, local, remote);
	err = cn_tun_row_write(ne, L3PE_DUAL, L3PE_DUAL_CONTENT(slot), w, ARRAY_SIZE(w));
	if (err)
		return err;
	cn_tun4in6_control(w, cn_chip_is_cut_a());
	err = cn_tun_row_write(ne, L3PE_DUAL, L3PE_DUAL_CONTROL(slot), w, ARRAY_SIZE(w));
	if (err)
		return err;
	writel((readl(ne + L3PE_MTU(slot)) & ~L3PE_MTU_MASK(slot)) |
	       (u32)p->mtu << (slot & 1 ? 16 : 0), ne + L3PE_MTU(slot));
	err = cortina_l3fe_ipoe_l3if_set(ne, CN_TUN_L3IF(slot), CN_TUN_AN_SEL);
	if (err)
		return err;

	/* the key goes last: it is what makes the rule match */
	cn_tun4in6_decap_rule(&rule, remote, CN_TUN_FLOW_IF(slot), p->vid);
	action_row = cn_tun4in6_action_row(CN_TUN_CLS_ROW(slot));
	for (i = 0; i < 2 && !err; i++)
		err = cn_tun_row_write(ne, L3FE_CLS_FIB, action_row + i, rule.fib[i],
				       CN_TUN_CLS_FIB_WORDS);
	for (i = 0; i < 2 && !err; i++)
		err = cn_tun_row_write(ne, L3FE_CLS_KEY, CN_TUN_CLS_ROW(slot) + i, rule.key[i],
				       CN_TUN_CLS_KEY_WORDS);
	if (err && cn_tun_decap_clear(ne, slot))
		pr_err("cortina-l3fe: tunnel %d decap rule may stay half written\n", slot);
	return err;
}

static struct flow_tunnel_slot cn_tun_slots[CN_TUN_SLOTS];

const struct flow_tunnel_table cn_tunnels = {
	.slots		= cn_tun_slots,
	.count		= CN_TUN_SLOTS,
	.max_mtu	= L3PE_MTU_MASK(0),
	.program	= cn_tun_program,
	.clear		= cn_tun_decap_clear,
};
