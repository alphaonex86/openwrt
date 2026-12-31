// SPDX-License-Identifier: GPL-2.0-only
/* TIER: FAMILY */
/* See cortina_ni_rx_logic.h. Moved verbatim; no line was rewritten.
 */
#include <linux/types.h>

#include "cortina_ni_rx_logic.h"

/* extract an LSB-first bitfield (width <= 32) from the 32 LE HDR_I words */
u32 rx_hdri_get(const u32 *w, unsigned int bit, unsigned int width)
{
	u64 v = ((u64)w[(bit >> 5) + 1] << 32) | w[bit >> 5];

	v >>= bit & 31;
	return v & (width < 32 ? (1u << width) - 1 : 0xffffffffu);
}

/* Pack a MAC into the FDB key words (aal __aal_mac_2_fdb_data; vid/scind/dot1p
 * = 0) - shared by the append and the lookup-only path in cortina-ni-rx.c so
 * both hash to the same bucket. */
void cortina_ni_l2fe_fdb_key(const u8 *mac, bool scind, u32 *d3, u32 *d2, u32 *d1)
{
	*d3 = (mac[0] >> 5) & 0x7;
	*d2 = ((u32)(mac[0] & 0x1f) << 27) | ((u32)mac[1] << 19) |
	      ((u32)mac[2] << 11) | ((u32)mac[3] << 3) | ((mac[4] >> 5) & 0x7);
	*d1 = (u32)(((mac[4] & 0x1f) << 8) | mac[5]) << 19 |
	      (scind ? CA_NI_L2FE_FDB_KEY_SCIND : 0);
}

/* Declared deviation from moved-verbatim, both functions below: the shell passed its device state
 * (`const struct cortina_ni_rx *rx`) and read rx->bringup_ticks */
unsigned int cortina_ni_rx_bringup_period(u64 ticks)
{
	if (ticks <= CA_NI_RX_BRINGUP_FAST_TICKS)
		return 1u;
	if (ticks <= CA_NI_RX_BRINGUP_MID_TICKS)
		return CA_NI_RX_BRINGUP_MID_PERIOD;
	return CA_NI_RX_BRINGUP_SLOW_PERIOD;
}

bool cortina_ni_rx_bringup_due(u64 ticks)
{
	unsigned int period = cortina_ni_rx_bringup_period(ticks);

	/* `bringup_ticks` has already been incremented for THIS tick, so tick
	 * 1 is due (1 % 1 == 0) and the ladder never leaves a silent gap at a
	 * phase boundary. */
	return (ticks % period) == 0u;
}

/* Round two (2026-09-02). */

enum ca_ni_rx_wan_class cortina_ni_rx_wan_class(u32 lspid)
{
	if (lspid == CA_NI_LSPID_PON)
		return CA_NI_RX_WAN_PON;
	if (lspid == CA_NI_LSPID_L3_WAN)
		return CA_NI_RX_WAN_L3;
	return CA_NI_RX_WAN_NONE;
}

/* The L2FE FDB action word (DATA0 of an APPEND) and CMD_RETURN layout. */
#define CA_NI_L2FE_FDB_LPID_MASK	0x3fu
#define CA_NI_L2FE_FDB_VALID		(1u << 9)
#define CA_NI_L2FE_FDB_AGE		(0xffu << 11)	/* counts down, 0 = the engine drops the entry */
#define CA_NI_L2FE_FDB_STATIC		(1u << 19)
#define CA_NI_L2FE_FDB_DA_PERMIT	(1u << 20)
#define CA_NI_L2FE_FDB_SA_PERMIT	(1u << 21)
#define CA_NI_L2FE_FDB_STATUS_HIT	0x5

u32 cortina_ni_l2fe_fdb_action(u32 ldpid)
{
	return (ldpid & CA_NI_L2FE_FDB_LPID_MASK) |
	       CA_NI_L2FE_FDB_VALID | CA_NI_L2FE_FDB_STATIC |
	       CA_NI_L2FE_FDB_DA_PERMIT | CA_NI_L2FE_FDB_SA_PERMIT;
}

/* A learned entry with its full age back; a static or empty one is returned as it is. */
u32 cortina_ni_l2fe_fdb_action_refresh(u32 action)
{
	if (!(action & CA_NI_L2FE_FDB_VALID) || (action & CA_NI_L2FE_FDB_STATIC))
		return action;
	return action | CA_NI_L2FE_FDB_AGE;
}

/* CMD_RETURN -> the entry index, or -1 when the status nibble is not HIT. */
int cortina_ni_l2fe_fdb_cmd_status_idx(u32 cmd_return)
{
	if ((cmd_return & 0xf) != CA_NI_L2FE_FDB_STATUS_HIT)
		return -1;
	return (int)((cmd_return >> 4) & 0x1fff);	/* ext_status[16:4] */
}

/* Is a stored action forwardable as a DA?  Only with VALID + DA_PERMIT;
 * @ldpid (optional) = the action's forward-to ldpid, written only on yes. */
bool cortina_ni_l2fe_fdb_action_da(u32 action, u32 *ldpid)
{
	if (!(action & CA_NI_L2FE_FDB_VALID) ||
	    !(action & CA_NI_L2FE_FDB_DA_PERMIT))
		return false;
	if (ldpid)
		*ldpid = action & CA_NI_L2FE_FDB_LPID_MASK;
	return true;
}

/* The per-lport L2FE profile. */
#define CA_NI_LPORT_CPU_0		0x10
#define CA_NI_LPORT_CPU_7		0x17
#define CA_NI_LPORT_L3_LAN		0x19
#define CA_NI_LPORT_MC			0x1b
#define CA_NI_LPORT_GEM_FIRST		0x20

/* ILPB/ELPB profile words, read on the stock X400AXF. Left out: stock's classifier
 * window, special-packet and unknown-policer indexes, whose tables are not filled here. */
#define CA_NI_LPORT_9QUEUE_NI0		0x08
#define CA_NI_LPORT_CPU_2		0x12
#define CA_NI_L2FE_ILPB_D4_WAN		0x00000400u
#define CA_NI_L2FE_ILPB_D4_CP_PORT	0x00000800u
#define CA_NI_L2FE_ILPB_D3_INIT		0x00100003u
#define CA_NI_L2FE_ILPB_D2_PORT		0x1800a363u	/* C and S tags */
#define CA_NI_L2FE_ILPB_D2_MC		0x1800a37fu
#define CA_NI_L2FE_ILPB_D2_STAG		0x180222a3u	/* S tags only */
#define CA_NI_L2FE_ILPB_D2_L3		0x180222a2u	/* the same, forward without learning */
#define CA_NI_L2FE_ILPB_D1_INIT		0x000001ebu
#define CA_NI_L2FE_ILPB_D1_STAMOVE	0x80000000u
#define CA_NI_L2FE_ILPB_D1_MOVE_FWD	0x40000000u
#define CA_NI_L2FE_ILPB_D0_INIT		0xc1000000u
#define CA_NI_L2FE_ILPB_D0_COS_DFLT	0x00000b80u	/* the CoS is the port's default 0, not the tag's */
#define CA_NI_L2FE_ELPB_D0_LAN		0x00000003u
#define CA_NI_L2FE_ELPB_D0_WAN		0x0000000bu

/* Stock L2FE VLAN membership check-id map (aal_l2_vlan.c __g_l2_vlan_port_map):
 * lport -> membership check-id, programmed into MMSHP_CHK_ID_MAP so the
 * membership check qualifies LAN<->CPU forwarding. Kept EXACTLY as stock ships
 * it, hole included: CPU_2 reads 0 where its neighbours count on, and no formula
 * reproduces that, so it is written down. Every lport not listed is 0. */
#define CA_NI_CHKID_L3			15	/* L3_WAN and L3_LAN share one id */
#define CA_NI_CHKID_PON			7	/* 0x20..0x3f: LLID/GEM and CPU-MQ alike */
static const u8 ca_ni_vlan_chkid_map[CA_NI_L2FE_LPORT_COUNT] = {
	[0] = 0, [1] = 1, [2] = 2, [3] = 3,		/* NI0..NI7: their own number */
	[4] = 4, [5] = 5, [6] = 6, [7] = 7,
	[CA_NI_LPORT_CPU_0 + 0] = 8,
	[CA_NI_LPORT_CPU_0 + 1] = 9,
	[CA_NI_LPORT_CPU_0 + 2] = 0,			/* CPU_2: stock's exception */
	[CA_NI_LPORT_CPU_0 + 3] = 10,
	[CA_NI_LPORT_CPU_0 + 4] = 11,
	[CA_NI_LPORT_CPU_0 + 5] = 12,
	[CA_NI_LPORT_CPU_0 + 6] = 13,
	[CA_NI_LPORT_CPU_0 + 7] = 14,
	[CA_NI_LSPID_L3_WAN] = CA_NI_CHKID_L3,
	[CA_NI_LPORT_L3_LAN] = CA_NI_CHKID_L3,
	[CA_NI_LPORT_GEM_FIRST ... CA_NI_L2FE_LPORT_COUNT - 1] = CA_NI_CHKID_PON,
};

/* Declared deviation from moved-verbatim: the shell derived these values inline between its
 * writel()s */
void cortina_ni_rx_lport_profile(unsigned int lport,
				 struct ca_ni_lport_profile *p)
{
	bool front = lport <= CA_NI_LSPID_PON;
	bool cpu = lport >= CA_NI_LPORT_CPU_0 && lport <= CA_NI_LPORT_CPU_7;

	p->ilpb_d4 = 0;
	if (lport == CA_NI_LSPID_PON || lport == CA_NI_LSPID_L3_WAN)
		p->ilpb_d4 |= CA_NI_L2FE_ILPB_D4_WAN;
	if (lport == CA_NI_LSPID_PON || lport == CA_NI_LPORT_9QUEUE_NI0)
		p->ilpb_d4 |= CA_NI_L2FE_ILPB_D4_CP_PORT;
	p->ilpb_d3 = CA_NI_L2FE_ILPB_D3_INIT;
	if (lport == CA_NI_LPORT_MC)
		p->ilpb_d2 = CA_NI_L2FE_ILPB_D2_MC;
	else if (lport == CA_NI_LSPID_L3_WAN || lport == CA_NI_LPORT_L3_LAN)
		p->ilpb_d2 = CA_NI_L2FE_ILPB_D2_L3;
	else if (front || cpu || lport == CA_NI_LPORT_9QUEUE_NI0)
		p->ilpb_d2 = CA_NI_L2FE_ILPB_D2_PORT;
	else
		p->ilpb_d2 = CA_NI_L2FE_ILPB_D2_STAG;
	/* Front (PON included) and CPU ports must tolerate source MAC movement. */
	p->ilpb_d1 = CA_NI_L2FE_ILPB_D1_INIT;
	if (front || cpu)
		p->ilpb_d1 |= CA_NI_L2FE_ILPB_D1_STAMOVE | CA_NI_L2FE_ILPB_D1_MOVE_FWD;
	p->ilpb_d0 = CA_NI_L2FE_ILPB_D0_INIT;
	if (front || (cpu && lport >= CA_NI_LPORT_CPU_2))
		p->ilpb_d0 |= CA_NI_L2FE_ILPB_D0_COS_DFLT;

	/* MMSHP: allowed-ldpid bitmap = all-but-self (isolation off) */
	p->mmshp_d1 = lport >= 32 ? ~(1u << (lport - 32)) : ~0u;
	p->mmshp_d0 = lport < 32 ? ~(1u << lport) : ~0u;

	/* ELPB egress profile (+dest_wan on the PON, the PON-side dest ports and the
	 * L3_LAN dest) */
	p->elpb_d0 = (lport >= CA_NI_LPORT_GEM_FIRST || lport == CA_NI_LSPID_PON ||
		      lport == CA_NI_LPORT_L3_LAN) ?
		     CA_NI_L2FE_ELPB_D0_WAN : CA_NI_L2FE_ELPB_D0_LAN;

	p->chkid = ca_ni_vlan_chkid_map[lport];
}
