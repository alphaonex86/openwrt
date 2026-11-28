/* SPDX-License-Identifier: GPL-2.0-or-later */
/* TIER: CHIP */
/*
 * ZX279200 MAC/TM bring-up as the unit's own firmware runs it (2.3.1R, in its VM), block by block. Blocks carry the
 * names of the firmware's own module and register maps (gpptest); a block's tables are filled through its table
 * engine: a command word (table, entry), its ready bit 0, the entry's data words. Values are the firmware's; a field
 * nobody has decoded stays a number.
 */
#ifndef ZX279200_MAC_TM_H
#define ZX279200_MAC_TM_H

#include <linux/bits.h>

#include "gpon_regseq.h"

#define ZX_POLL_TRIES			500	/* x GPON_REGSEQ_POLL_US = 100 ms; the firmware waits 1 + 2 + 4 ms */

/* PON link n's MAC window (gpptest 2.3.1R ZX2763_*): upstream receiver, downstream sender, bandwidth maps. */
#define ZX_W(n)				(0x14000 + ((n) >> 1) * 0x4000 + ((n) & 1) * 0x1800)
#define ZX_URX				0x0800
#define ZX_DTX				0x1000
#define ZX_DBA				0x1800
#define ZX_DS_CTRL			0x1000	/* bit 1 the link's downstream sender on */
#define ZX_DS_ON			BIT(1)
#define ZX_DBA_CBAC			0x1908	/* 0 CBA mode, 8 map switch, 16 ready (read only) */
#define ZX_CBA_ON			BIT(0)	/* no BWmap at all before it: 0 SN requests at the ONU (unit,
	2026-11-18) */
#define ZX_CBA_SWITCH			BIT(8)
#define ZX_CBA_READY			BIT(16)
#define ZX_LDCFG			0x08c0
#define ZX_DBA_TMRCTL			0x1914
#define ZX_DBA_ACCESS			0x1b00
#define ZX_DBA_BACFG1			0x1b04
#define ZX_DBA_BACFG2			0x1b08
#define ZX_DBA_BATOT1			0x1b0c
#define ZX_DBA_BATOT2			0x1b10
#define ZX_DBA_CPU_CTRL			0x1b14
#define ZX_DBA_BR_CFG1			0x1b18
#define ZX_DBA_BR_CFG2			0x1b1c
#define ZX_DBA_BR_CFG3			0x1b20

/* The TM and switch blocks, at the firmware's module map; the SerDes block is outside it. */
#define ZX_GLB				0x00000
#define ZX_SGLOBAL			0x04000
#define ZX_SMAC				0x04400
#define ZX_SIPC				0x04c00
#define ZX_SMSW				0x05400
#define ZX_SQMG				0x05800
#define ZX_SPPV				0x06000
#define ZX_GLOBAL			0x08000
#define ZX_DCLA				0x08c00
#define ZX_QPP				0x09000
#define ZX_DPMG				0x09400
#define ZX_DADM				0x09800
#define ZX_DRED				0x09c00
#define ZX_DSCH				0x0a400
#define ZX_URSM0			0x0b000
#define ZX_URSM1			0x0b200
#define ZX_URSM2			0x0b400
#define ZX_URSM3			0x0b600
#define ZX_UPMG				0x0b800
#define ZX_UPA				0x0c400
#define ZX_UCLA				0x0c800
#define ZX_UADM				0x0cc00
#define ZX_URED				0x0d000
#define ZX_USCH				0x0d800
#define ZX_CLA				0x0e000
#define ZX_MACSW			0x0e400
#define ZX_VMAC				0x0e800
#define ZX_PCIPP			0x0f000
#define ZX_STAT				0x0f800
#define ZX_NCLA				0x0fc00
#define ZX_LINK_CFG(n)			(ZX_URSM0 + 0x024 + 0x100 * (n))
#define ZX_SERDES			0x30000

/* The global indirect bus, and every block's table engine. */
#define ZX_IND_ADDR			0x00040
#define ZX_IND_READY			0x00044
#define ZX_IND_DATA			0x00048
#define ZX_TBL_CMD			0x14
#define ZX_TBL_READY			0x18
#define ZX_TBL_DATA(i)			(0x1c + 4 * (i))

/* A command reads (else writes) entry e of table t; the schedulers have 8 table bits, the indirect bus its own. */
#define ZX_TBL_READ			BIT(27)
#define ZX_TBL(t, e)			(((t) << 22) | (e))
#define ZX_SCH_TBL(t, e)		(((t) << 19) | (e))
#define ZX_IND_READ			BIT(31)
#define ZX_IND(ip, lane, t, a)		(((ip) << 28) | ((lane) << 21) | ((t) << 16) | (a))

/* Table ids. A scheduler port's tables are 16 ids apart, named by the entry width written; others stay numbers. */
#define ZX_T_CLA_BP0			0
#define ZX_T_CLA_UP_HASH		8
#define ZX_T_CLA_DN_HASH		9
#define ZX_T_CLA_INGRESS		10
#define ZX_T_CLA_VLANS			11
#define ZX_T_CLA_DN_TLS0		12
#define ZX_T_CLA_DN_TLS1		13
#define ZX_T_CLA_DN_TLS2		14
#define ZX_T_CLA_DN_TLS3		15
#define ZX_T_CLA_UP_RULE		17
#define ZX_T_CLA_DN_RULE		18
#define ZX_T_CLA_E_RULE0		19
#define ZX_T_CLA_E_DATA0		20
#define ZX_T_CLA_E_DATA1		21
#define ZX_T_CLA_E_DATA2		22
#define ZX_T_CLA_E_DATA3		23
#define ZX_T_DADM_BP			0
#define ZX_T_DADM_PORTID		1
#define ZX_T_DADM_FLOW			2
#define ZX_T_DADM_BRD			8
#define ZX_T_DADM_FLD			10
#define ZX_T_DADM_PTL7			18
#define ZX_T_DBA_MAPA			0
#define ZX_T_DBA_MAPB			1
#define ZX_T_DBA_TCONT_CFG_RAM		2
#define ZX_T_DBA_TCONT_DYNAMIC		4
#define ZX_T_DRED_PON			0
#define ZX_T_DRED_DN_DDR		1
#define ZX_T_DRED_PROFILE		2
#define ZX_T_DTX_AES_EN_ONUID		0
#define ZX_T_MACSW_HASH0		0
#define ZX_T_MACSW_SET_BP		8
#define ZX_T_MACSW_GET_BP		9
#define ZX_T_NCLA_PROTOCOL		10
#define ZX_T_QPP_PROFILE		0
#define ZX_T_QPP_BP0			1
#define ZX_T_QPP_HASH			9
#define ZX_T_QPP_SCB			10
#define ZX_T_QPP_PORTID			11
#define ZX_T_SCH_SER_W			0
#define ZX_T_SCH_SCB_Q_M		2
#define ZX_T_SCH_Q_MAP			7
#define ZX_T_SCH_Q_FIL			8
#define ZX_T_SCH_Q_MAX			9
#define ZX_T_SCH_WRR_W			10
#define ZX_T_SCH_Q_MOD			11
#define ZX_T_SMSW_MAC_HA0		0
#define ZX_T_SMSW_BC_TABLE		13
#define ZX_T_SPPV_PROTOCOL		0
#define ZX_T_STAT_MODE0			0
#define ZX_T_UADM_BP			0
#define ZX_T_UADM_PORTID		1
#define ZX_T_UADM_FLOW			2
#define ZX_T_UADM_BRD			8
#define ZX_T_UADM_PTL0			9
#define ZX_T_UPA_PON			0
#define ZX_T_URED_QUEUE			0
#define ZX_T_URED_MAP			1
#define ZX_T_URED_DN_DDR		2
#define ZX_T_URED_PROFILE		3
#define ZX_T_URED_PON			4
#define ZX_T_URSM_DEST			0
#define ZX_T_URX_TCONT_ENTR		3

/* Entry fields; a field across two data words is split in its _LO and _HI parts. */
#define ZX_F_CLA_DN_RULE_INDEX1(v)	((u32)(v) << 24)
#define ZX_F_CLA_DN_RULE_INDEX2(v)	((u32)(v) << 16)
#define ZX_F_CLA_DN_RULE_INDEX4(v)	(v)
#define ZX_F_CLA_DN_RULE_NO_MATCH_ACTION(v)	(v)
#define ZX_F_CLA_E_RULE_BP_VALID(v)	((u32)(v) << 28)
#define ZX_F_CLA_E_RULE_PON_ENABLE(v)	((u32)(v) << 30)
#define ZX_F_CLA_E_RULE_VALID(v)	((u32)(v) << 2)
#define ZX_F_CLA_E_RULE_WINDOW_MASK1_HI(v)	((u32)(v) >> 4)
#define ZX_F_CLA_E_RULE_WINDOW_MASK1_LO(v)	((u32)(v) << 28)
#define ZX_F_CLA_E_RULE_WINDOW_MASK2(v)	((u32)(v) << 12)
#define ZX_F_CLA_E_RULE_WINDOW_MASK3_HI(v)	((u32)(v) >> 4)
#define ZX_F_CLA_E_RULE_WINDOW_MASK3_LO(v)	((u32)(v) << 28)
#define ZX_F_CLA_E_RULE_WINDOW_MASK4(v)	((u32)(v) << 12)
#define ZX_F_CLA_E_RULE_WINDOW_OFFSET1(v)	(v)
#define ZX_F_CLA_E_RULE_WINDOW_OFFSET2(v)	((u32)(v) << 7)
#define ZX_F_CLA_E_RULE_WINDOW_OFFSET3(v)	((u32)(v) << 14)
#define ZX_F_CLA_E_RULE_WINDOW_OFFSET4(v)	((u32)(v) << 21)
#define ZX_F_CLA_INGRESS_DEFAULT_PRIORITY(v)	((u32)(v) << 16)
#define ZX_F_CLA_INGRESS_DEFAULT_SVID(v)	((u32)(v) << 4)
#define ZX_F_CLA_INGRESS_DN_PROFILE(v)	((u32)(v) << 22)
#define ZX_F_CLA_INGRESS_FILTER(v)	((u32)(v) << 1)
#define ZX_F_CLA_INGRESS_PORT_ENABLE(v)	(v)
#define ZX_F_CLA_INGRESS_UP_PROFILE_HI(v)	((u32)(v) >> 1)
#define ZX_F_CLA_INGRESS_UP_PROFILE_LO(v)	((u32)(v) << 31)
#define ZX_F_CLA_UP_RULE_ADDR0_OFFSET(v)	((u32)(v) << 2)
#define ZX_F_CLA_UP_RULE_ADDR1_OFFSET(v)	((u32)(v) << 6)
#define ZX_F_CLA_UP_RULE_ADDR2_OFFSET(v)	((u32)(v) << 10)
#define ZX_F_CLA_UP_RULE_ADDR3_OFFSET(v)	((u32)(v) << 14)
#define ZX_F_CLA_UP_RULE_INDEX4(v)	(v)
#define ZX_F_CLA_UP_RULE_INDEX5(v)	((u32)(v) << 24)
#define ZX_F_CLA_UP_RULE_INDEX6(v)	((u32)(v) << 16)
#define ZX_F_CLA_UP_RULE_INDEX8(v)	(v)
#define ZX_F_CLA_UP_RULE_NO_MATCH_ACTION(v)	(v)
#define ZX_F_CLA_VLANS_FLOOD(v)		((u32)(v) << 18)
#define ZX_F_CLA_VLANS_FMEP(v)		(v)
#define ZX_F_CLA_VLANS_FMEP_VLAID(v)	((u32)(v) << 13)
#define ZX_F_CLA_VLANS_IPV6_CHECK_EN(v)	((u32)(v) << 20)
#define ZX_F_CLA_VLANS_MVLAN_INDEX(v)	((u32)(v) << 20)
#define ZX_F_CLA_VLANS_UNI_FLOOD(v)	((u32)(v) << 16)
#define ZX_F_DN_DDR_MAX(v)		(v)
#define ZX_F_DRED_DN_DDR_PROFILE_NUMBER(v)	((u32)(v) << 10)
#define ZX_F_DRED_PON_SHARE(v)		((u32)(v) << 12)
#define ZX_F_DRED_PON_THRESHOLD_HI(v)	((u32)(v) >> 2)
#define ZX_F_DRED_PON_THRESHOLD_LO(v)	((u32)(v) << 30)
#define ZX_F_DRED_PON_YELLOW0_T(v)	((u32)(v) << 8)
#define ZX_F_DRED_PON_YELLOW1_T_HI(v)	((u32)(v) >> 6)
#define ZX_F_DRED_PON_YELLOW1_T_LO(v)	((u32)(v) << 26)
#define ZX_F_DRED_PROFILE_GREEN0_T_HI(v)	((u32)(v) >> 10)
#define ZX_F_DRED_PROFILE_GREEN0_T_LO(v)	((u32)(v) << 22)
#define ZX_F_DRED_PROFILE_GREEN1_T(v)	((u32)(v) << 4)
#define ZX_F_DRED_PROFILE_YELLOW1_T(v)	((u32)(v) << 10)
#define ZX_F_PROFILE_GREEN0_P(v)	((u32)(v) << 16)
#define ZX_F_PROFILE_GREEN1_P(v)	((u32)(v) << 24)
#define ZX_F_PROFILE_YELLOW0_P(v)	(v)
#define ZX_F_PROFILE_YELLOW0_T(v)	(v)
#define ZX_F_PROFILE_YELLOW1_P(v)	((u32)(v) << 8)
#define ZX_F_PROTOCOL_ARP(v)		((u32)(v) << 2)
#define ZX_F_PROTOCOL_BPDU(v)		(v)
#define ZX_F_PROTOCOL_DEST_CFG(v)	((u32)(v) << 14)
#define ZX_F_PROTOCOL_DHCPV4(v)		((u32)(v) << 8)
#define ZX_F_PROTOCOL_DHCPV6(v)		((u32)(v) << 12)
#define ZX_F_PROTOCOL_ICMPV6_TYPE0(v)	((u32)(v) << 14)
#define ZX_F_PROTOCOL_ICMPV6_TYPE1(v)	((u32)(v) << 16)
#define ZX_F_PROTOCOL_ICMPV6_TYPE10(v)	((u32)(v) << 2)
#define ZX_F_PROTOCOL_ICMPV6_TYPE11(v)	((u32)(v) << 4)
#define ZX_F_PROTOCOL_ICMPV6_TYPE12(v)	((u32)(v) << 6)
#define ZX_F_PROTOCOL_ICMPV6_TYPE13(v)	((u32)(v) << 8)
#define ZX_F_PROTOCOL_ICMPV6_TYPE14(v)	((u32)(v) << 10)
#define ZX_F_PROTOCOL_ICMPV6_TYPE15(v)	((u32)(v) << 12)
#define ZX_F_PROTOCOL_ICMPV6_TYPE2(v)	((u32)(v) << 18)
#define ZX_F_PROTOCOL_ICMPV6_TYPE3(v)	((u32)(v) << 20)
#define ZX_F_PROTOCOL_ICMPV6_TYPE4(v)	((u32)(v) << 22)
#define ZX_F_PROTOCOL_ICMPV6_TYPE5(v)	((u32)(v) << 24)
#define ZX_F_PROTOCOL_ICMPV6_TYPE6(v)	((u32)(v) << 26)
#define ZX_F_PROTOCOL_ICMPV6_TYPE7(v)	((u32)(v) << 28)
#define ZX_F_PROTOCOL_ICMPV6_TYPE8(v)	((u32)(v) << 30)
#define ZX_F_PROTOCOL_ICMPV6_TYPE9(v)	(v)
#define ZX_F_PROTOCOL_IGMPV4(v)		((u32)(v) << 10)
#define ZX_F_PROTOCOL_P8021X(v)		((u32)(v) << 4)
#define ZX_F_PROTOCOL_PPPOE(v)		((u32)(v) << 6)
#define ZX_F_PTL_PROFILE_ENABLE(v)	((u32)(v) << 12)
#define ZX_F_PTL_PROFILE_NUMBER(v)	(v)
#define ZX_F_QPP_BP_PORTID(v)		(v)
#define ZX_F_QPP_BP_QUEUE(v)		((u32)(v) << 13)
#define ZX_F_QPP_BP_VALID(v)		((u32)(v) << 3)
#define ZX_F_QPP_PORTID_PORTID(v)	(v)
#define ZX_F_QPP_PROFILE_MODE(v)	((u32)(v) << 19)
#define ZX_F_QPP_PROFILE_ONU_NUMBER(v)	((u32)(v) << 3)
#define ZX_F_QPP_PROFILE_PON_NUMBER(v)	((u32)(v) << 13)
#define ZX_F_QPP_PROFILE_PORTID_LOOKUP_DROP(v)	((u32)(v) << 3)
#define ZX_F_QPP_PROFILE_PORTID_SELECT(v)	(v)
#define ZX_F_QPP_SCB_MODE(v)		((u32)(v) << 21)
#define ZX_F_SMSW_BC_TABLE_PORTLIST(v)	(v)
#define ZX_F_SMSW_BC_TABLE_STATUS(v)	((u32)(v) << 8)
#define ZX_F_URED_PON_T0(v)		(v)
#define ZX_F_URED_PON_T1(v)		((u32)(v) << 14)
#define ZX_F_URED_PON_T2_HI(v)		((u32)(v) >> 4)
#define ZX_F_URED_PON_T2_LO(v)		((u32)(v) << 28)
#define ZX_F_URED_PON_T3(v)		((u32)(v) << 10)
#define ZX_F_URED_PON_THRESHOLD_HI(v)	((u32)(v) >> 8)
#define ZX_F_URED_PON_THRESHOLD_LO(v)	((u32)(v) << 24)
#define ZX_F_URED_PROFILE_GREEN0_T_HI(v)	((u32)(v) >> 6)
#define ZX_F_URED_PROFILE_GREEN0_T_LO(v)	((u32)(v) << 26)
#define ZX_F_URED_PROFILE_GREEN1_T(v)	((u32)(v) << 7)
#define ZX_F_URED_PROFILE_THRESHOLD_HI(v)	((u32)(v) >> 12)
#define ZX_F_URED_PROFILE_THRESHOLD_LO(v)	((u32)(v) << 20)
#define ZX_F_URED_PROFILE_YELLOW1_T(v)	((u32)(v) << 13)

/* The plain registers among them: a scheduler port's token buckets, a link's reassembly lengths and switch. */
#define ZX_SCH_FILL(p)			(0x024 + 0x40 * (p))
#define ZX_SCH_MAX(p)			(0x028 + 0x40 * (p))
#define ZX_SCH_E_FILL(p)		(0x030 + 0x40 * (p))
#define ZX_SCH_E_MAX(p)			(0x038 + 0x40 * (p))
#define ZX_LINK_PKT_LEN(n)		(ZX_URSM0 + 0x020 + 0x100 * (n))
#define ZX_LINK_OPK_LEN(n)		(ZX_URSM0 + 0x028 + 0x100 * (n))
#define ZX_LEN_MIN(v)			((v) << 16)
#define ZX_LEN_MAX(v)			(v)
#define ZX_LINK_RSM_EN			BIT(0)

struct zx_seq {
	const struct gpon_regseq_io *io;
	int err;
};

/* The first timeout ends the bring-up: every later access is skipped, as a table run stops there. */
static void zx_put(struct zx_seq *s, u32 off, u32 val)
{
	if (!s->err)
		s->io->wr(off, val);
}

static void zx_ready(struct zx_seq *s, u32 off)
{
	const struct gpon_regseq_op poll = GPON_POLL(off, 0, ZX_POLL_TRIES);

	if (!s->err)
		s->err = gpon_regseq_run(s->io, &poll, 1);
}

/* Entries cmd .. cmd + n - 1 of a block's table: (ready,) the command, the data words from the highest,
	the lowest val. */
static void zx_fill(struct zx_seq *s, u32 blk, u32 cmd, u32 n, unsigned int words, u32 val, bool poll)
{
	unsigned int w;
	u32 j;

	for (j = 0; j < n; j++) {
		if (poll)
			zx_ready(s, blk + ZX_TBL_READY);
		zx_put(s, blk + ZX_TBL_CMD, cmd + j);
		for (w = words - 1; w; w--)
			zx_put(s, blk + ZX_TBL_DATA(w), 0);
		zx_put(s, blk + ZX_TBL_DATA(0), val);
	}
}

/* DBA totals of the 8 links, then the switch side. */
static void zx_tm_dba_switch(struct zx_seq *s)
{
	unsigned int j;

	for (j = 0; j < 4; j++) {
		zx_put(s, ZX_W(2 * j) + ZX_DBA_BATOT1, 0x44012ef4);
		zx_put(s, ZX_W(2 * j) + ZX_DBA_BATOT2, 0x1000959c);
		zx_put(s, ZX_W(1 + 2 * j) + ZX_DBA_BATOT1, 0x44012ef4);
		zx_put(s, ZX_W(1 + 2 * j) + ZX_DBA_BATOT2, 0x1000959c);
	}
	zx_put(s, ZX_W(0) + ZX_DBA + ZX_TBL_CMD, ZX_TBL(ZX_T_DBA_TCONT_DYNAMIC, 0x47e));
	for (j = 0; j < 4; j++) {
		zx_put(s, ZX_W(2 * j) + ZX_URX + 0x084, 0x0000000e);
		zx_put(s, ZX_W(1 + 2 * j) + ZX_URX + 0x084, 0x0000000e);
	}
	for (j = 0; j < 4; j++) {
		zx_put(s, ZX_W(2 * j) + ZX_URX + 0x088, 0x00000345);
		zx_put(s, ZX_W(1 + 2 * j) + ZX_URX + 0x088, 0x00000345);
	}
	zx_put(s, ZX_SMSW + 0x040, 0x000000fe);
	zx_put(s, ZX_SGLOBAL + 0x014, 0x00000101);
	zx_put(s, ZX_SQMG + 0x040, 0x00078000);
	for (j = 0; j < 8; j++)
		zx_put(s, ZX_LINK_CFG(j), 0x00000000);
}

/* Through the chip's indirect bus. */
static void zx_tm_ind_bus(struct zx_seq *s)
{
	zx_ready(s, ZX_IND_READY);
	zx_put(s, ZX_IND_ADDR, ZX_IND(4, 1, 1, 0xc008));
	zx_put(s, ZX_IND_DATA, 0x00000040);
	zx_put(s, ZX_IND_ADDR, ZX_IND(4, 1, 1, 0xc001));
	zx_put(s, ZX_IND_DATA, 0x0000e840);
	zx_put(s, ZX_IND_ADDR, ZX_IND(4, 1, 1, 0xc003));
	zx_put(s, ZX_IND_DATA, 0x000000c0);
	zx_put(s, ZX_IND_ADDR, ZX_IND_READ | ZX_IND(4, 1, 1, 0x8025));
}

/* The PON SerDes and its burst CDR. */
static void zx_tm_serdes(struct zx_seq *s)
{
	unsigned int j;

	for (j = 0; j < 8; j++) {
		zx_put(s, ZX_W(0) + 0x008 + j * 0x4, 0x80000000);
		zx_put(s, ZX_W(0) + 0x008 + j * 0x4, 0x00000000);
	}
	for (j = 0; j < 8; j++)
		zx_put(s, ZX_SERDES + j * 0x100, 0x00000001);
	for (j = 0; j < 8; j++)
		zx_put(s, ZX_SERDES + 0x010 + j * 0x100, 0x00004000);
	zx_put(s, ZX_SERDES + 0x324, 0x00000000);
	zx_put(s, ZX_SERDES + 0x424, 0x00000000);
	zx_put(s, ZX_SERDES + 0x328, 0x04040000);
	zx_put(s, ZX_SERDES + 0x428, 0x04040000);
	zx_put(s, ZX_SERDES + 0x320, 0x0400242c);
	zx_put(s, ZX_SERDES + 0x420, 0x0400242c);
	zx_put(s, ZX_SERDES + 0x320, 0x04002d2c);
	zx_put(s, ZX_SERDES + 0x420, 0x04002d2c);
	zx_put(s, ZX_SERDES + 0x4d4, 0x04000300);
	zx_put(s, ZX_SERDES + 0x4d8, 0x04040600);
	zx_put(s, ZX_SERDES + 0x4dc, 0x00000004);
	zx_put(s, ZX_SERDES + 0x4e0, 0x00003000);
	zx_put(s, ZX_SERDES + 0x464, 0x000f0003);
	zx_put(s, ZX_SERDES + 0x464, 0x0f0f0003);
	zx_put(s, ZX_SERDES + 0x468, 0xff0ffe00);
	zx_put(s, ZX_SERDES + 0x468, 0xff0f3f00);
	zx_put(s, ZX_SERDES + 0x468, 0xff1f3f00);
	zx_put(s, ZX_SERDES + 0x468, 0x401f3f00);
	zx_put(s, ZX_SERDES + 0x46c, 0xf3100b1f);
	zx_put(s, ZX_SERDES + 0x46c, 0xf310441f);
	zx_put(s, ZX_SERDES + 0x46c, 0xf31f441f);
	zx_put(s, ZX_SERDES + 0x46c, 0x3c1f441f);
	zx_put(s, ZX_SERDES + 0x470, 0x000fff1f);
	zx_put(s, ZX_SERDES + 0x470, 0x000f401f);
	zx_put(s, ZX_SERDES + 0x470, 0x001f401f);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + 0x080 + j * 0x100, 0x00000100);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + 0x580 + j * 0x100, 0x00000100);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + 0x08c + j * 0x100, 0x00000001);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + 0x58c + j * 0x100, 0x00000001);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + 0x08c + j * 0x100, 0x00000001);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + 0x58c + j * 0x100, 0x00000001);
	for (j = 0; j < 8; j++)
		zx_put(s, ZX_SERDES + 0x0a4 + j * 0x100, 0x00020400);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + 0x0a8 + j * 0x100, 0x00000000);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + 0x5a8 + j * 0x100, 0x00000000);
	for (j = 0; j < 8; j++)
		zx_put(s, ZX_SERDES + 0x0ac + j * 0x100, 0x10000000);
	for (j = 0; j < 8; j++)
		zx_put(s, ZX_SERDES + 0x0c0 + j * 0x100, 0x08000001);
	zx_put(s, ZX_SERDES + 0x4d0, 0x00010002);
	zx_put(s, ZX_SERDES + 0x4d0, 0x00010202);
	zx_put(s, ZX_SERDES + 0x4d0, 0x00000202);
	zx_put(s, ZX_SERDES + 0x4d0, 0x00000202);
	zx_put(s, ZX_SERDES + 0x4d4, 0x04000300);
	zx_put(s, ZX_SERDES + 0x4d4, 0x02000300);
	zx_put(s, ZX_SERDES + 0xb10, 0x00e7ffff);
	zx_put(s, ZX_SERDES + 0xb10, 0x00e7ffff);
	for (j = 0; j < 8; j++)
		zx_put(s, ZX_SERDES + 0x810 + j * 0x40, 0x05010001);
	for (j = 0; j < 8; j++)
		zx_put(s, ZX_SERDES + 0x814 + j * 0x40, 0x10000000);
	zx_put(s, ZX_SERDES + 0xa20, 0x0d1a0000);
	zx_put(s, ZX_SERDES + 0xa60, 0x00000101);
	zx_put(s, ZX_SERDES + 0xb60, 0x00000101);
	zx_put(s, ZX_SERDES + 0xa00, 0x00000001);
	zx_put(s, ZX_SERDES + 0xa08, 0x00000401);
	zx_put(s, ZX_SERDES + 0xa08, 0x00000701);
	zx_put(s, ZX_SERDES + 0xb08, 0x00000001);
	zx_put(s, ZX_SERDES + 0xa20, 0x0d1a0001);
	zx_put(s, ZX_SERDES + 0x408, 0x001f0000);
	zx_put(s, ZX_SERDES + 0x400, 0x00000005);
	zx_put(s, ZX_SERDES + 0x460, 0x00070001);
	for (j = 0; j < 4; j++)
		zx_put(s, ZX_SERDES + 0x008 + j * 0x100, 0x0000001f);
	zx_put(s, ZX_SERDES + 0x408, 0x001f001f);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + 0x508 + j * 0x100, 0x0000001f);
	for (j = 0; j < 4; j++)
		zx_put(s, ZX_SERDES + 0x008 + j * 0x100, 0x00001f1f);
	zx_put(s, ZX_SERDES + 0x408, 0x001f1f1f);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + 0x508 + j * 0x100, 0x00001f1f);
	zx_put(s, ZX_SERDES + 0x4dc, 0x00000304);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + j * 0x100, 0x00000101);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + 0x500 + j * 0x100, 0x00000101);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + j * 0x100, 0x00010101);
	zx_put(s, ZX_SERDES + 0x300, 0x00010001);
	zx_put(s, ZX_SERDES + 0x400, 0x00010005);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + 0x500 + j * 0x100, 0x00010101);
	zx_put(s, ZX_SERDES + 0xa00, 0x00000007);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + j * 0x100, 0x00010107);
	zx_put(s, ZX_SERDES + 0x300, 0x00010007);
	zx_put(s, ZX_SERDES + 0x400, 0x00010007);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + 0x500 + j * 0x100, 0x00010107);
	zx_put(s, ZX_SERDES + 0xb00, 0x00000001);
	zx_put(s, ZX_SERDES + 0xb00, 0x0000ff01);
	for (j = 0; j < 8; j++) {
		zx_put(s, ZX_W(0) + 0x0c0 + j * 0x4, 0x80000000);
		zx_put(s, ZX_W(0) + 0x0c0 + j * 0x4, 0x00000000);
	}
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + j * 0x100, 0x00010105);
	zx_put(s, ZX_SERDES + 0x300, 0x00010005);
	zx_put(s, ZX_SERDES + 0x400, 0x00010005);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + 0x500 + j * 0x100, 0x00010105);
	for (j = 0; j < 4; j++) {
		zx_put(s, ZX_W(2 * j) + ZX_DBA_BATOT1, 0x44012ef4);
		zx_put(s, ZX_W(2 * j) + ZX_DBA_BATOT2, 0x1000959c);
		zx_put(s, ZX_W(2 * j) + ZX_DBA_BATOT1, 0x44025afd);
		zx_put(s, ZX_W(2 * j) + ZX_DBA_BATOT2, 0x1001c467);
		zx_put(s, ZX_W(2 * j) + ZX_DBA_TMRCTL, 0x00000000);
		zx_put(s, ZX_W(2 * j) + ZX_DBA_TMRCTL, 0x00000000);
		zx_put(s, ZX_W(1 + 2 * j) + ZX_DBA_BATOT1, 0x44012ef4);
		zx_put(s, ZX_W(1 + 2 * j) + ZX_DBA_BATOT2, 0x1000959c);
		zx_put(s, ZX_W(1 + 2 * j) + ZX_DBA_BATOT1, 0x44025afd);
		zx_put(s, ZX_W(1 + 2 * j) + ZX_DBA_BATOT2, 0x1001c467);
		zx_put(s, ZX_W(1 + 2 * j) + ZX_DBA_TMRCTL, 0x00000000);
		zx_put(s, ZX_W(1 + 2 * j) + ZX_DBA_TMRCTL, 0x00000000);
	}
	for (j = 0; j < 4; j++)
		zx_put(s, ZX_W(0) + 0x034, 0x00000000);
	for (j = 0; j < 4; j++)
		zx_put(s, ZX_W(0) + 0x038, 0x00000000);
}

/* Every link's tables cleared, the reassembly blocks. */
static void zx_tm_link_tables(struct zx_seq *s)
{
	unsigned int i, j;

	for (i = 0; i < 8; i++)
		zx_fill(s, ZX_W(i) + ZX_URX, ZX_TBL(ZX_T_URX_TCONT_ENTR, 0), 1152, 1, 0, true);
	for (i = 0; i < 8; i++)
		zx_fill(s, ZX_W(i) + ZX_DTX, ZX_TBL(ZX_T_DTX_AES_EN_ONUID, 0), 4096, 1, 0, true);
	for (i = 0; i < 8; i++) {
		for (j = 0; j < 1152; j++) {
			zx_ready(s, ZX_W(i) + ZX_DBA + ZX_TBL_READY);
			zx_put(s, ZX_W(i) + ZX_DBA + ZX_TBL_CMD, ZX_TBL(ZX_T_DBA_TCONT_CFG_RAM, 8 * j));
			zx_put(s, ZX_W(i) + ZX_DBA + ZX_TBL_DATA(0), 0x00000000);
			zx_ready(s, ZX_W(i) + ZX_DBA + ZX_TBL_READY);
			zx_put(s, ZX_W(i) + ZX_DBA + ZX_TBL_CMD, ZX_TBL(ZX_T_DBA_TCONT_CFG_RAM, 1 + 8 * j));
			zx_put(s, ZX_W(i) + ZX_DBA + ZX_TBL_DATA(0), 0x00000000);
			zx_ready(s, ZX_W(i) + ZX_DBA + ZX_TBL_READY);
			zx_put(s, ZX_W(i) + ZX_DBA + ZX_TBL_CMD, ZX_TBL(ZX_T_DBA_TCONT_CFG_RAM, 2 + 8 * j));
			zx_put(s, ZX_W(i) + ZX_DBA + ZX_TBL_DATA(0), 0x00000000);
			zx_ready(s, ZX_W(i) + ZX_DBA + ZX_TBL_READY);
			zx_put(s, ZX_W(i) + ZX_DBA + ZX_TBL_CMD, ZX_TBL(ZX_T_DBA_TCONT_CFG_RAM, 3 + 8 * j));
			zx_put(s, ZX_W(i) + ZX_DBA + ZX_TBL_DATA(0), 0x00000000);
			zx_ready(s, ZX_W(i) + ZX_DBA + ZX_TBL_READY);
			zx_put(s, ZX_W(i) + ZX_DBA + ZX_TBL_CMD, ZX_TBL(ZX_T_DBA_TCONT_CFG_RAM, 4 + 8 * j));
			zx_put(s, ZX_W(i) + ZX_DBA + ZX_TBL_DATA(0), 0x00000000);
			zx_ready(s, ZX_W(i) + ZX_DBA + ZX_TBL_READY);
			zx_put(s, ZX_W(i) + ZX_DBA + ZX_TBL_CMD, ZX_TBL(ZX_T_DBA_TCONT_CFG_RAM, 5 + 8 * j));
			zx_put(s, ZX_W(i) + ZX_DBA + ZX_TBL_DATA(0), 0x00000000);
		}
	}
	for (i = 0; i < 8; i++)
		zx_fill(s, ZX_W(i) + ZX_DBA, ZX_TBL(ZX_T_DBA_TCONT_DYNAMIC, 0), 1152, 1, 0, true);
	zx_fill(s, ZX_URSM0, ZX_TBL(ZX_T_URSM_DEST, 0), 8192, 1, 0, true);
	zx_fill(s, ZX_URSM1, ZX_TBL(ZX_T_URSM_DEST, 0), 8192, 1, 0, true);
	zx_fill(s, ZX_URSM2, ZX_TBL(ZX_T_URSM_DEST, 0), 8192, 1, 0, true);
	zx_fill(s, ZX_URSM3, ZX_TBL(ZX_T_URSM_DEST, 0), 8192, 1, 0, true);
	for (j = 0; j < 4; j++) {
		zx_put(s, ZX_W(2 * j) + ZX_URX + 0x084, 0x0000000c);
		zx_put(s, ZX_W(1 + 2 * j) + ZX_URX + 0x084, 0x0000000c);
	}
	for (j = 0; j < 4; j++) {
		zx_put(s, ZX_W(2 * j) + ZX_URX + 0x088, 0x00000349);
		zx_put(s, ZX_W(1 + 2 * j) + ZX_URX + 0x088, 0x00000349);
	}
}

/* Classifier, queue mapping, statistics and MAC switch tables. */
static void zx_tm_classifier(struct zx_seq *s)
{
	unsigned int i, j;

	zx_put(s, ZX_GLOBAL + 0x018, 0x88a88100);
	zx_put(s, ZX_GLOBAL + 0x020, 0x88a88100);
	zx_put(s, ZX_GLOBAL + 0x024, 0x88a88100);
	zx_put(s, ZX_GLOBAL + 0x028, 0x00000000);
	zx_put(s, ZX_GLOBAL + 0x03c, 0x00000001);
	zx_ready(s, ZX_UPA + ZX_TBL_READY);
	zx_fill(s, ZX_UPA, ZX_TBL(ZX_T_UPA_PON, 0), 32768, 1, 0, false);
	zx_ready(s, ZX_CLA + ZX_TBL_READY);
	for (i = 0; i < 8; i++)
		zx_fill(s, ZX_CLA, ZX_TBL(ZX_T_CLA_BP0 + i, 0), 4096, 2, 0, false);
	zx_fill(s, ZX_CLA, ZX_TBL(ZX_T_CLA_UP_HASH, 0), 4096, 4, 0, false);
	zx_fill(s, ZX_CLA, ZX_TBL(ZX_T_CLA_DN_HASH, 0), 4096, 4, 0, false);
	zx_fill(s, ZX_CLA, ZX_TBL(ZX_T_CLA_DN_TLS0, 0), 1024, 2, 0, false);
	zx_fill(s, ZX_CLA, ZX_TBL(ZX_T_CLA_DN_TLS1, 0), 1024, 2, 0, false);
	zx_fill(s, ZX_CLA, ZX_TBL(ZX_T_CLA_DN_TLS2, 0), 1024, 2, 0, false);
	zx_fill(s, ZX_CLA, ZX_TBL(ZX_T_CLA_DN_TLS3, 0), 1024, 2, 0, false);
	zx_fill(s, ZX_CLA, ZX_TBL(ZX_T_CLA_UP_RULE, 0), 4096, 3, 0, false);
	zx_fill(s, ZX_CLA, ZX_TBL(ZX_T_CLA_DN_RULE, 0), 4096, 2, 0, false);
	zx_fill(s, ZX_CLA, ZX_TBL(ZX_T_CLA_E_RULE0, 0), 256, 4, 0, false);
	zx_fill(s, ZX_CLA, ZX_TBL(ZX_T_CLA_E_DATA0, 0), 2048, 4, 0, false);
	zx_fill(s, ZX_CLA, ZX_TBL(ZX_T_CLA_E_DATA1, 0), 2048, 4, 0, false);
	zx_fill(s, ZX_CLA, ZX_TBL(ZX_T_CLA_E_DATA2, 0), 2048, 4, 0, false);
	zx_fill(s, ZX_CLA, ZX_TBL(ZX_T_CLA_E_DATA3, 0), 2048, 4, 0, false);
	zx_ready(s, ZX_QPP + ZX_TBL_READY);
	for (i = 0; i < 8; i++)
		zx_fill(s, ZX_QPP, ZX_TBL(ZX_T_QPP_BP0 + i, 0), 4096, 2, 0, false);
	zx_fill(s, ZX_QPP, ZX_TBL(ZX_T_QPP_HASH, 0), 4096, 4, 0, false);
	zx_ready(s, ZX_STAT + ZX_TBL_READY);
	for (i = 0; i < 8; i++)
		zx_fill(s, ZX_STAT, ZX_TBL(ZX_T_STAT_MODE0 + i, 0), 4096, 1, 0, false);
	zx_ready(s, ZX_MACSW + ZX_TBL_READY);
	for (i = 0; i < 8; i++)
		zx_fill(s, ZX_MACSW, ZX_TBL(ZX_T_MACSW_HASH0 + i, 0), 2048, 3, 0, false);
	zx_put(s, ZX_MACSW + 0x008, 0xffffffff);
	zx_put(s, ZX_MACSW + 0x00c, 0x00000005);
	zx_put(s, ZX_MACSW + 0x004, 0x006e00ff);
	zx_fill(s, ZX_MACSW, ZX_TBL(ZX_T_MACSW_SET_BP, 0), 4096, 1, 0x00003fff, false);
	zx_fill(s, ZX_MACSW, ZX_TBL(ZX_T_MACSW_GET_BP, 0), 4096, 1, 0, false);
	zx_put(s, ZX_VMAC + 0x004, 0x00000001);
	zx_ready(s, ZX_CLA + ZX_TBL_READY);
	zx_fill(s, ZX_CLA, ZX_TBL(ZX_T_CLA_VLANS, 0), 4096, 1, ZX_F_CLA_VLANS_MVLAN_INDEX(1) |
		ZX_F_CLA_VLANS_IPV6_CHECK_EN(1) | ZX_F_CLA_VLANS_FLOOD(2) | ZX_F_CLA_VLANS_UNI_FLOOD(1) |
		ZX_F_CLA_VLANS_FMEP_VLAID(1) | ZX_F_CLA_VLANS_FMEP(0x1fff), false);
	zx_put(s, ZX_CLA + 0x074, 0xffff0000);
	zx_put(s, ZX_UCLA + 0x008, 0xaaaa0001);
	zx_put(s, ZX_DCLA + 0x008, 0xaaaa0000);
	zx_put(s, ZX_UCLA + 0x004, 0xaaaaaaa8);
	zx_put(s, ZX_DCLA + 0x004, 0xaaaaaaa8);
	zx_ready(s, ZX_NCLA + ZX_TBL_READY);
	for (j = 0; j < 4096; j++) {
		zx_put(s, ZX_NCLA + ZX_TBL_CMD, ZX_TBL(ZX_T_NCLA_PROTOCOL, j));
		zx_put(s, ZX_NCLA + ZX_TBL_DATA(1), ZX_F_PROTOCOL_DEST_CFG(1) | ZX_F_PROTOCOL_ICMPV6_TYPE15(2) |
			ZX_F_PROTOCOL_ICMPV6_TYPE14(2) | ZX_F_PROTOCOL_ICMPV6_TYPE13(2) |
			ZX_F_PROTOCOL_ICMPV6_TYPE12(2) | ZX_F_PROTOCOL_ICMPV6_TYPE11(2) |
			ZX_F_PROTOCOL_ICMPV6_TYPE10(2) | ZX_F_PROTOCOL_ICMPV6_TYPE9(2));
		zx_put(s, ZX_NCLA + ZX_TBL_DATA(0), ZX_F_PROTOCOL_ICMPV6_TYPE8(2) | ZX_F_PROTOCOL_ICMPV6_TYPE7(2) |
			ZX_F_PROTOCOL_ICMPV6_TYPE6(2) | ZX_F_PROTOCOL_ICMPV6_TYPE5(2) | ZX_F_PROTOCOL_ICMPV6_TYPE4(2) |
			ZX_F_PROTOCOL_ICMPV6_TYPE3(2) | ZX_F_PROTOCOL_ICMPV6_TYPE2(2) | ZX_F_PROTOCOL_ICMPV6_TYPE1(2) |
			ZX_F_PROTOCOL_ICMPV6_TYPE0(2) | ZX_F_PROTOCOL_DHCPV6(2) | ZX_F_PROTOCOL_IGMPV4(2) |
			ZX_F_PROTOCOL_DHCPV4(2) | ZX_F_PROTOCOL_PPPOE(2) | ZX_F_PROTOCOL_P8021X(2) |
			ZX_F_PROTOCOL_ARP(2) | ZX_F_PROTOCOL_BPDU(2));
	}
	zx_ready(s, ZX_CLA + ZX_TBL_READY);
	zx_put(s, ZX_CLA + ZX_TBL_CMD, ZX_TBL(ZX_T_CLA_E_RULE0, 0xfc));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(3), ZX_F_CLA_E_RULE_VALID(1));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(2), ZX_F_CLA_E_RULE_BP_VALID(1) | ZX_F_CLA_E_RULE_WINDOW_MASK4(0xffff) |
		ZX_F_CLA_E_RULE_WINDOW_MASK3_HI(0xffff));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(1), ZX_F_CLA_E_RULE_WINDOW_MASK3_LO(0xffff));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(0), ZX_F_CLA_E_RULE_WINDOW_OFFSET4(0x24) | ZX_F_CLA_E_RULE_WINDOW_OFFSET3(0x22));
	zx_put(s, ZX_CLA + ZX_TBL_CMD, ZX_TBL(ZX_T_CLA_E_RULE0, 0xfd));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(3), ZX_F_CLA_E_RULE_VALID(1));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(2), ZX_F_CLA_E_RULE_BP_VALID(1) | ZX_F_CLA_E_RULE_WINDOW_MASK4(0xffff) |
		ZX_F_CLA_E_RULE_WINDOW_MASK3_HI(0xffff));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(1), ZX_F_CLA_E_RULE_WINDOW_MASK3_LO(0xffff) |
		ZX_F_CLA_E_RULE_WINDOW_MASK1_HI(0xefff));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(0), ZX_F_CLA_E_RULE_WINDOW_MASK1_LO(0xefff) |
		ZX_F_CLA_E_RULE_WINDOW_OFFSET4(0x24) | ZX_F_CLA_E_RULE_WINDOW_OFFSET3(0x22) |
		ZX_F_CLA_E_RULE_WINDOW_OFFSET1(0x12));
	zx_put(s, ZX_CLA + ZX_TBL_CMD, ZX_TBL(ZX_T_CLA_E_RULE0, 0xff));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(3), ZX_F_CLA_E_RULE_VALID(1));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(2), ZX_F_CLA_E_RULE_BP_VALID(1) | ZX_F_CLA_E_RULE_WINDOW_MASK4(0xffff) |
		ZX_F_CLA_E_RULE_WINDOW_MASK3_HI(0xffff));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(1), ZX_F_CLA_E_RULE_WINDOW_MASK3_LO(0xffff) |
		ZX_F_CLA_E_RULE_WINDOW_MASK1_HI(0xfff));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(0), ZX_F_CLA_E_RULE_WINDOW_MASK1_LO(0xfff) |
		ZX_F_CLA_E_RULE_WINDOW_OFFSET4(0x24) | ZX_F_CLA_E_RULE_WINDOW_OFFSET3(0x22) |
		ZX_F_CLA_E_RULE_WINDOW_OFFSET1(0x12));
	zx_put(s, ZX_CLA + ZX_TBL_CMD, ZX_TBL(ZX_T_CLA_E_RULE0, 0xfe));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(3), ZX_F_CLA_E_RULE_VALID(1));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(2), ZX_F_CLA_E_RULE_BP_VALID(1) | ZX_F_CLA_E_RULE_WINDOW_MASK4(0xffff) |
		ZX_F_CLA_E_RULE_WINDOW_MASK3_HI(0xffff));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(1), ZX_F_CLA_E_RULE_WINDOW_MASK3_LO(0xffff) |
		ZX_F_CLA_E_RULE_WINDOW_MASK2(0xffff) | ZX_F_CLA_E_RULE_WINDOW_MASK1_HI(0xfff));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(0), ZX_F_CLA_E_RULE_WINDOW_MASK1_LO(0xfff) |
		ZX_F_CLA_E_RULE_WINDOW_OFFSET4(0x24) | ZX_F_CLA_E_RULE_WINDOW_OFFSET3(0x22) |
		ZX_F_CLA_E_RULE_WINDOW_OFFSET2(0x14) | ZX_F_CLA_E_RULE_WINDOW_OFFSET1(0x12));
	zx_put(s, ZX_CLA + ZX_TBL_CMD, ZX_TBL(ZX_T_CLA_E_RULE0, 0xfb));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(3), ZX_F_CLA_E_RULE_VALID(1));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(2), ZX_F_CLA_E_RULE_BP_VALID(1) | ZX_F_CLA_E_RULE_WINDOW_MASK4(0xfff));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(1), 0x00000000);
	zx_put(s, ZX_CLA + ZX_TBL_DATA(0), ZX_F_CLA_E_RULE_WINDOW_OFFSET4(0xe));
	zx_put(s, ZX_CLA + ZX_TBL_CMD, ZX_TBL(ZX_T_CLA_E_RULE0, 0xf2));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(3), ZX_F_CLA_E_RULE_VALID(1));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(2), ZX_F_CLA_E_RULE_PON_ENABLE(1) | ZX_F_CLA_E_RULE_WINDOW_MASK4(0xffff));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(1), 0x00000000);
	zx_put(s, ZX_CLA + ZX_TBL_DATA(0), ZX_F_CLA_E_RULE_WINDOW_OFFSET4(0x14));
	zx_put(s, ZX_CLA + ZX_TBL_CMD, ZX_TBL(ZX_T_CLA_E_RULE0, 0xf1));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(3), ZX_F_CLA_E_RULE_VALID(1));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(2), ZX_F_CLA_E_RULE_PON_ENABLE(1) | ZX_F_CLA_E_RULE_WINDOW_MASK4(0xffff) |
		ZX_F_CLA_E_RULE_WINDOW_MASK3_HI(0xff80));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(1), ZX_F_CLA_E_RULE_WINDOW_MASK3_LO(0xff80) |
		ZX_F_CLA_E_RULE_WINDOW_MASK2(0xff00));
	zx_put(s, ZX_CLA + ZX_TBL_DATA(0), ZX_F_CLA_E_RULE_WINDOW_OFFSET4(0x14) | ZX_F_CLA_E_RULE_WINDOW_OFFSET3(0x18) |
		ZX_F_CLA_E_RULE_WINDOW_OFFSET2(0x1f));
	zx_put(s, ZX_NCLA + 0x004, 0x00010001);
	zx_put(s, ZX_NCLA + 0x008, 0xf0fe8000);
	zx_put(s, ZX_NCLA + 0x010, 0x3ffff101);
	zx_put(s, ZX_NCLA, 0x00000001);
	zx_ready(s, ZX_UADM + ZX_TBL_READY);
	zx_fill(s, ZX_UADM, ZX_TBL(ZX_T_UADM_BP, 0), 4096, 1, 0, false);
	zx_fill(s, ZX_UADM, ZX_TBL(ZX_T_UADM_PORTID, 0), 32768, 1, 0, false);
}

/* Admission tables, both directions. */
static void zx_tm_admission(struct zx_seq *s)
{
	unsigned int i;

	for (i = 0; i < 6; i++)
		zx_fill(s, ZX_UADM, ZX_TBL(ZX_T_UADM_FLOW + i, 0), (i ? 128 : 4096), 1, 0, false);
	for (i = 0; i < 13; i++)
		zx_fill(s, ZX_UADM, ZX_TBL(ZX_T_UADM_BRD + i, 0), 4096, 1, 0, false);
	zx_ready(s, ZX_DADM + ZX_TBL_READY);
	zx_fill(s, ZX_DADM, ZX_TBL(ZX_T_DADM_BP, 0), 4096, 1, 0, false);
	zx_fill(s, ZX_DADM, ZX_TBL(ZX_T_DADM_PORTID, 0), 32768, 1, 0, false);
	for (i = 0; i < 6; i++)
		zx_fill(s, ZX_DADM, ZX_TBL(ZX_T_DADM_FLOW + i, 0), (i ? 128 : 4096), 1, 0, false);
	for (i = 0; i < 11; i++)
		zx_fill(s, ZX_DADM, ZX_TBL(ZX_T_DADM_BRD + i, 0), 4096, 1, 0, false);
	zx_put(s, ZX_UADM, 0x00000012);
	zx_put(s, ZX_DADM, 0x00000002);
	zx_put(s, ZX_UADM + 0x004, 0x00000014);
	zx_put(s, ZX_DADM + 0x004, 0x00000014);
	zx_put(s, ZX_UADM + 0x03c, 0x000003e8);
	zx_put(s, ZX_DADM + 0x03c, 0x000003e8);
	zx_ready(s, ZX_UADM + ZX_TBL_READY);
	zx_fill(s, ZX_UADM, ZX_TBL(ZX_T_UADM_BP, 0), 4096, 1, 0x00000001, false);
	for (i = 0; i < 8; i++) {
		zx_ready(s, ZX_DADM + ZX_TBL_READY);
		zx_fill(s, ZX_DADM, ZX_TBL((i ? ZX_T_DADM_FLD + i : ZX_T_DADM_BP), 0), 4096, 1,
			(i ? 0x000013e8 : 0x00000001), false);
		zx_ready(s, ZX_UADM + ZX_TBL_READY);
		zx_fill(s, ZX_UADM, ZX_TBL(ZX_T_UADM_PTL0 + i, 0), 4096, 1, ZX_F_PTL_PROFILE_ENABLE(1) |
			ZX_F_PTL_PROFILE_NUMBER(0x3e8), false);
	}
	zx_ready(s, ZX_DADM + ZX_TBL_READY);
	zx_fill(s, ZX_DADM, ZX_TBL(ZX_T_DADM_PTL7, 0), 4096, 1, ZX_F_PTL_PROFILE_ENABLE(1) |
		ZX_F_PTL_PROFILE_NUMBER(0x3e8), false);
	zx_put(s, ZX_PCIPP + 0x07c, 0xbe8003e8);
	zx_put(s, ZX_DSCH + 0x010, 0x00000408);
	zx_put(s, ZX_DSCH + 0x054, 0x00000408);
	zx_put(s, ZX_DSCH + 0x058, 0x00001010);
	zx_ready(s, ZX_DSCH + ZX_TBL_READY);
	zx_fill(s, ZX_DSCH, ZX_SCH_TBL(1, 0), 64, 1, 0, false);
	zx_fill(s, ZX_DSCH, ZX_SCH_TBL(ZX_T_SCH_SCB_Q_M, 0), 64, 1, 0x000003ff, false);
}

/* A scheduler's shaper and per-port queue tables, the same downstream and upstream. */
static void zx_sch_tables(struct zx_seq *s, u32 sch)
{
	unsigned int i;

	zx_fill(s, sch, ZX_SCH_TBL(0x46, 0), 32, 1, 0x0fffffff, false);
	zx_fill(s, sch, ZX_SCH_TBL(0x66, 0), 32, 1, 0x0fffffff, false);
	for (i = 0; i < 8; i++) {
		zx_fill(s, sch, ZX_SCH_TBL(3 + 0x10 * i, 0), 16, 1, 0, false);
		zx_fill(s, sch, ZX_SCH_TBL(4 + 0x10 * i, 0), 512, 1, 0, false);
		zx_fill(s, sch, ZX_SCH_TBL(5 + 0x10 * i, 0), 512, 1, 0, false);
		zx_fill(s, sch, ZX_SCH_TBL(ZX_T_SCH_Q_FIL + 0x10 * i, 0), 64, 1, 0, false);
		zx_fill(s, sch, ZX_SCH_TBL(ZX_T_SCH_Q_MAX + 0x10 * i, 0), 64, 1, 0, false);
		zx_fill(s, sch, ZX_SCH_TBL(ZX_T_SCH_SER_W, 0x10 * i), 16, 1, 0x0007ffff, false);
		zx_put(s, sch + ZX_TBL_CMD, ZX_SCH_TBL(ZX_T_SCH_Q_FIL + 0x10 * i, 0));
		zx_put(s, sch + ZX_TBL_DATA(0), 0x0007ffff);
		zx_put(s, sch + ZX_TBL_CMD, ZX_SCH_TBL(ZX_T_SCH_Q_MAX + 0x10 * i, 0));
		zx_put(s, sch + ZX_TBL_DATA(0), 0x000003ff);
		zx_fill(s, sch, ZX_SCH_TBL(ZX_T_SCH_Q_MAP + 0x10 * i, 0), 2048, 1, 0x0000003f, false);
		zx_fill(s, sch, ZX_SCH_TBL(ZX_T_SCH_WRR_W + 0x10 * i, 0), 2048, 1, 0x00000064, false);
		zx_fill(s, sch, ZX_SCH_TBL(ZX_T_SCH_WRR_W + 0x10 * i, 0x800), 2048, 1, 0x0003ffff, false);
		zx_fill(s, sch, ZX_SCH_TBL(ZX_T_SCH_Q_MOD + 0x10 * i, 0), 256, 1, 0x00000001, false);
	}
}

/* Downstream then upstream scheduler tables. */
static void zx_tm_schedulers(struct zx_seq *s)
{
	unsigned int j;

	zx_sch_tables(s, ZX_DSCH);
	for (j = 0; j < 8; j++) {
		zx_put(s, ZX_DSCH + ZX_SCH_FILL(j), 0x00020206);
		zx_put(s, ZX_DSCH + ZX_SCH_MAX(j), 0x000003ff);
		zx_put(s, ZX_DSCH + ZX_SCH_E_FILL(j), 0x00020206);
		zx_put(s, ZX_DSCH + ZX_SCH_E_MAX(j), 0x000003ff);
	}
	zx_put(s, ZX_DSCH + 0x048, 0x00ffffff);
	zx_put(s, ZX_DSCH + 0x04c, 0x00ffffff);
	zx_put(s, ZX_DSCH + 0x00c, 0x000000ff);
	zx_put(s, ZX_DSCH + 0x22c, 0x00000000);
	zx_put(s, ZX_USCH + 0x010, 0x00000408);
	zx_put(s, ZX_USCH + 0x054, 0x00000408);
	zx_put(s, ZX_USCH + 0x058, 0x00001010);
	zx_ready(s, ZX_USCH + ZX_TBL_READY);
	zx_sch_tables(s, ZX_USCH);
	for (j = 0; j < 8; j++) {
		zx_put(s, ZX_USCH + ZX_SCH_FILL(j), 0x00020206);
		zx_put(s, ZX_USCH + ZX_SCH_MAX(j), 0x000003ff);
	}
	zx_put(s, ZX_USCH + 0x048, 0x00ffffff);
	zx_put(s, ZX_USCH + 0x04c, 0x00ffffff);
	zx_put(s, ZX_USCH + 0x00c, 0x000000ff);
	zx_put(s, ZX_USCH + 0x22c, 0x00000000);
	zx_put(s, ZX_DSCH + 0x004, 0x00000000);
	zx_put(s, ZX_DSCH, 0x00000000);
	zx_put(s, ZX_DSCH + 0x008, 0x00000000);
	zx_put(s, ZX_USCH, 0x00000000);
	zx_put(s, ZX_USCH + 0x008, 0x00000000);
	zx_ready(s, ZX_QPP + ZX_TBL_READY);
}

/* Queue managers and RED profiles. */
static void zx_tm_queues(struct zx_seq *s)
{
	unsigned int i, j;

	for (i = 0; i < 9; i++)
		zx_fill(s, ZX_QPP, ZX_TBL(ZX_T_QPP_PROFILE + i, 0), 4096, 2, 0, false);
	zx_fill(s, ZX_QPP, ZX_TBL(ZX_T_QPP_HASH, 0), 4096, 4, 0, false);
	zx_fill(s, ZX_QPP, ZX_TBL(ZX_T_QPP_SCB, 0), 64, 1, 0, false);
	zx_fill(s, ZX_QPP, ZX_TBL(ZX_T_QPP_PORTID, 0), 32, 1, 0, false);
	for (j = 0; j < 64; j++) {
		zx_put(s, ZX_QPP + ZX_TBL_CMD, ZX_TBL_READ | ZX_TBL(ZX_T_QPP_SCB, j));
		zx_ready(s, ZX_QPP + ZX_TBL_READY);
		zx_put(s, ZX_QPP + ZX_TBL_CMD, ZX_TBL(ZX_T_QPP_SCB, j));
		zx_put(s, ZX_QPP + ZX_TBL_DATA(0), ZX_F_QPP_SCB_MODE(1));
		zx_put(s, ZX_QPP + 0x140 + j * 0x4, 0x00000000);
	}
	for (j = 0; j < 8; j++) {
		zx_put(s, ZX_QPP + ZX_TBL_CMD, ZX_TBL(ZX_T_QPP_PORTID, 4 * j));
		zx_put(s, ZX_QPP + ZX_TBL_DATA(0), ZX_F_QPP_PORTID_PORTID(0xfff));
	}
	zx_fill(s, ZX_QPP, ZX_TBL(ZX_T_QPP_SCB, 0), 64, 1, ZX_F_QPP_SCB_MODE(1), false);
	zx_put(s, ZX_QPP + 0x060, 0x000000ff);
	zx_put(s, ZX_QPP + 0x064, 0x00005555);
	zx_put(s, ZX_QPP + 0x100, 0x00053977);
	zx_put(s, ZX_QPP + 0x280, 0x00053977);
	zx_put(s, ZX_QPP + 0x240, 0x00fac688);
	zx_put(s, ZX_DPMG + 0x040, 0x0000efff);
	zx_put(s, ZX_DPMG + 0x044, 0x000007ff);
	zx_put(s, ZX_DPMG + 0x048, 0x000007ff);
	zx_put(s, ZX_UPMG, 0x00003fff);
	zx_ready(s, ZX_URED + ZX_TBL_READY);
	zx_fill(s, ZX_URED, ZX_TBL(ZX_T_URED_QUEUE, 0), 4096, 1, 0, false);
	zx_fill(s, ZX_URED, ZX_TBL(ZX_T_URED_MAP, 0), 32768, 1, 0, false);
	zx_put(s, ZX_DRED + 0x040, 0x000002ff);
	zx_put(s, ZX_DRED + 0x050, 0x000002ff);
	zx_put(s, ZX_DRED + 0x044, 0x00008080);
	zx_put(s, ZX_DRED + 0x054, 0x00008080);
	zx_put(s, ZX_DRED + 0x048, 0x0012c12c);
	zx_put(s, ZX_DRED + 0x058, 0x0012c12c);
	zx_ready(s, ZX_DRED + ZX_TBL_READY);
	for (j = 0; j < 8; j++) {
		zx_put(s, ZX_DRED + ZX_TBL_CMD, ZX_TBL(ZX_T_DRED_PON, j));
		zx_put(s, ZX_DRED + ZX_TBL_DATA(2), ZX_F_DRED_PON_THRESHOLD_HI(0x580));
		zx_put(s, ZX_DRED + ZX_TBL_DATA(1), ZX_F_DRED_PON_THRESHOLD_LO(0x580) | ZX_F_DRED_PON_SHARE(0x580) |
			ZX_F_DRED_PON_YELLOW1_T_HI(0x580));
		zx_put(s, ZX_DRED + ZX_TBL_DATA(0), ZX_F_DRED_PON_YELLOW1_T_LO(0x580) | ZX_F_DRED_PON_YELLOW0_T(0x580));
	}
	zx_put(s, ZX_DRED + ZX_TBL_CMD, ZX_TBL(ZX_T_DRED_PROFILE, 0));
	zx_put(s, ZX_DRED + ZX_TBL_DATA(2), ZX_F_DRED_PROFILE_GREEN1_T(0x4ff) | ZX_F_DRED_PROFILE_GREEN0_T_HI(0x2ff));
	zx_put(s, ZX_DRED + ZX_TBL_DATA(1), ZX_F_DRED_PROFILE_GREEN0_T_LO(0x2ff) | ZX_F_DRED_PROFILE_YELLOW1_T(0x1ff) |
		ZX_F_PROFILE_YELLOW0_T(0xff));
	zx_put(s, ZX_DRED + ZX_TBL_DATA(0), ZX_F_PROFILE_GREEN1_P(0xff) | ZX_F_PROFILE_GREEN0_P(0x7f) |
		ZX_F_PROFILE_YELLOW1_P(0x7f) | ZX_F_PROFILE_YELLOW0_P(0x7f));
	zx_put(s, ZX_DRED + ZX_TBL_CMD, ZX_TBL(ZX_T_DRED_PROFILE, 1));
	zx_put(s, ZX_DRED + ZX_TBL_DATA(2), ZX_F_DRED_PROFILE_GREEN1_T(0x7f) | ZX_F_DRED_PROFILE_GREEN0_T_HI(0x3f));
	zx_put(s, ZX_DRED + ZX_TBL_DATA(1), ZX_F_DRED_PROFILE_GREEN0_T_LO(0x3f) | ZX_F_DRED_PROFILE_YELLOW1_T(0x1f) |
		ZX_F_PROFILE_YELLOW0_T(0xf));
	zx_put(s, ZX_DRED + ZX_TBL_DATA(0), ZX_F_PROFILE_GREEN1_P(0xff) | ZX_F_PROFILE_GREEN0_P(0x7f) |
		ZX_F_PROFILE_YELLOW1_P(0x7f) | ZX_F_PROFILE_YELLOW0_P(0x7f));
	zx_put(s, ZX_DRED + ZX_TBL_CMD, ZX_TBL(ZX_T_DRED_PROFILE, 2));
	zx_put(s, ZX_DRED + ZX_TBL_DATA(2), 0x00000000);
	zx_put(s, ZX_DRED + ZX_TBL_DATA(1), 0x00000000);
	zx_put(s, ZX_DRED + ZX_TBL_DATA(0), ZX_F_PROFILE_GREEN1_P(0xff) | ZX_F_PROFILE_GREEN0_P(0xff) |
		ZX_F_PROFILE_YELLOW1_P(0xff) | ZX_F_PROFILE_YELLOW0_P(0xff));
	zx_fill(s, ZX_DRED, ZX_TBL(ZX_T_DRED_DN_DDR, 0), 16448, 1, ZX_F_DN_DDR_MAX(0x10), false);
	zx_fill(s, ZX_DRED, ZX_TBL(ZX_T_DRED_DN_DDR, 0x4000), 64, 1, ZX_F_DRED_DN_DDR_PROFILE_NUMBER(2) |
		ZX_F_DN_DDR_MAX(0x20), false);
	zx_ready(s, ZX_URED + ZX_TBL_READY);
	for (j = 0; j < 4; j++) {
		zx_put(s, ZX_URED + ZX_TBL_CMD, ZX_TBL(ZX_T_URED_PON, j));
		zx_put(s, ZX_URED + ZX_TBL_DATA(3), ZX_F_URED_PON_THRESHOLD_HI(0x17ff));
		zx_put(s, ZX_URED + ZX_TBL_DATA(2), ZX_F_URED_PON_THRESHOLD_LO(0x17ff) | ZX_F_URED_PON_T3(0x17ff) |
			ZX_F_URED_PON_T2_HI(0x17ff));
		zx_put(s, ZX_URED + ZX_TBL_DATA(1), ZX_F_URED_PON_T2_LO(0x17ff) | ZX_F_URED_PON_T1(0x17ff) |
			ZX_F_URED_PON_T0(0x17ff));
		zx_put(s, ZX_URED + ZX_TBL_DATA(0), 0x00000000);
	}
	zx_put(s, ZX_URED + ZX_TBL_CMD, ZX_TBL(ZX_T_URED_PROFILE, 0));
	zx_put(s, ZX_URED + ZX_TBL_DATA(3), ZX_F_URED_PROFILE_THRESHOLD_HI(0x17df));
	zx_put(s, ZX_URED + ZX_TBL_DATA(2), ZX_F_URED_PROFILE_THRESHOLD_LO(0x17df) |
		ZX_F_URED_PROFILE_GREEN1_T(0x17df) | ZX_F_URED_PROFILE_GREEN0_T_HI(0xfff));
	zx_put(s, ZX_URED + ZX_TBL_DATA(1), ZX_F_URED_PROFILE_GREEN0_T_LO(0xfff) | ZX_F_URED_PROFILE_YELLOW1_T(0x7ff) |
		ZX_F_PROFILE_YELLOW0_T(0x3ff));
	zx_put(s, ZX_URED + ZX_TBL_DATA(0), ZX_F_PROFILE_GREEN1_P(0xff) | ZX_F_PROFILE_GREEN0_P(0x7f) |
		ZX_F_PROFILE_YELLOW1_P(0x7f) | ZX_F_PROFILE_YELLOW0_P(0x7f));
	zx_put(s, ZX_URED + ZX_TBL_CMD, ZX_TBL(ZX_T_URED_PROFILE, 1));
	zx_put(s, ZX_URED + ZX_TBL_DATA(3), 0x00000000);
	zx_put(s, ZX_URED + ZX_TBL_DATA(2), ZX_F_URED_PROFILE_THRESHOLD_LO(0x7f) | ZX_F_URED_PROFILE_GREEN1_T(0x7f) |
		ZX_F_URED_PROFILE_GREEN0_T_HI(0x3f));
	zx_put(s, ZX_URED + ZX_TBL_DATA(1), ZX_F_URED_PROFILE_GREEN0_T_LO(0x3f) | ZX_F_URED_PROFILE_YELLOW1_T(0x1f) |
		ZX_F_PROFILE_YELLOW0_T(0xf));
	zx_put(s, ZX_URED + ZX_TBL_DATA(0), ZX_F_PROFILE_GREEN1_P(0xff) | ZX_F_PROFILE_GREEN0_P(0x7f) |
		ZX_F_PROFILE_YELLOW1_P(0x7f) | ZX_F_PROFILE_YELLOW0_P(0x7f));
	zx_fill(s, ZX_URED, ZX_TBL(ZX_T_URED_DN_DDR, 0), 16384, 1, ZX_F_DN_DDR_MAX(8), false);
	zx_put(s, ZX_URED + 0x040, 0x000000ff);
	zx_put(s, ZX_URED + 0x100, 0x00053977);
	zx_put(s, ZX_URED + 0x0c0, 0x00000000);
	zx_put(s, ZX_URED + 0x004, 0x00000003);
	zx_put(s, ZX_DRED + 0x004, 0x00000003);
	zx_put(s, ZX_STAT + 0x00c, 0x0000000f);
	zx_ready(s, ZX_IND_READY);
	zx_put(s, ZX_IND_ADDR, ZX_IND_READ | ZX_IND(4, 1, 3, 0xc002));
	zx_put(s, ZX_SMSW, 0x000e0001);
	zx_put(s, ZX_SMSW + 0x004, 0x0015d461);
	zx_put(s, ZX_SMSW, 0x000e0073);
	zx_put(s, ZX_SMSW + 0x040, 0x000000fc);
	zx_put(s, ZX_SMSW + 0x044, 0x000000fc);
	for (j = 0; j < 4096; j++) {
		zx_ready(s, ZX_SMSW + ZX_TBL_READY);
		zx_put(s, ZX_SMSW + ZX_TBL_CMD, ZX_TBL(ZX_T_SMSW_BC_TABLE, j));
		zx_put(s, ZX_SMSW + ZX_TBL_DATA(0), ZX_F_SMSW_BC_TABLE_STATUS(1) | ZX_F_SMSW_BC_TABLE_PORTLIST(0x11));
		zx_put(s, ZX_SMSW + ZX_TBL_CMD, ZX_TBL_READ | ZX_TBL(ZX_T_SMSW_BC_TABLE, j));
	}
	zx_ready(s, ZX_SMSW + ZX_TBL_READY);
}

/* The switch-side blocks. */
static void zx_tm_switch(struct zx_seq *s)
{
	unsigned int i, j;

	for (i = 0; i < 8; i++)
		zx_fill(s, ZX_SMSW, ZX_TBL(ZX_T_SMSW_MAC_HA0 + i, 0), 4096, 3, 0, false);
	zx_put(s, ZX_SGLOBAL + 0x014, 0x00000101);
	zx_put(s, ZX_SGLOBAL + 0x014, 0x00000101);
	zx_put(s, ZX_SGLOBAL + 0x014, 0x00000109);
	zx_put(s, ZX_SIPC, 0x00000003);
	zx_put(s, ZX_SIPC + 0x00c, 0x22222222);
	zx_put(s, ZX_SIPC + 0x010, 0x00000002);
	zx_put(s, ZX_SIPC + 0x014, 0xaaaaaaa8);
	zx_put(s, ZX_SIPC + 0x018, 0xaaaa0000);
	for (j = 0; j < 7; j++) {
		zx_put(s, ZX_SQMG + 0x040 + j * 0x40, 0x00040000);
		zx_put(s, ZX_SQMG + 0x044 + j * 0x40, 0x00040000);
		zx_put(s, ZX_SQMG + 0x048 + j * 0x40, 0x00040000);
		zx_put(s, ZX_SQMG + 0x04c + j * 0x40, 0x00040000);
		zx_put(s, ZX_SQMG + 0x050 + j * 0x40, 0x00040000);
		zx_put(s, ZX_SQMG + 0x054 + j * 0x40, 0x00040000);
		zx_put(s, ZX_SQMG + 0x058 + j * 0x40, 0x00040000);
		zx_put(s, ZX_SQMG + 0x05c + j * 0x40, 0x00040000);
	}
	zx_put(s, ZX_SQMG + 0x200, 0x00040000);
	zx_put(s, ZX_SPPV, 0x00000001);
	zx_ready(s, ZX_SPPV + ZX_TBL_READY);
	for (j = 0; j < 4096; j++) {
		zx_put(s, ZX_SPPV + ZX_TBL_CMD, ZX_TBL(ZX_T_SPPV_PROTOCOL, j));
		zx_put(s, ZX_SPPV + ZX_TBL_DATA(1), ZX_F_PROTOCOL_DEST_CFG(1) | ZX_F_PROTOCOL_ICMPV6_TYPE15(2) |
			ZX_F_PROTOCOL_ICMPV6_TYPE14(2) | ZX_F_PROTOCOL_ICMPV6_TYPE13(2) |
			ZX_F_PROTOCOL_ICMPV6_TYPE12(2) | ZX_F_PROTOCOL_ICMPV6_TYPE11(2) |
			ZX_F_PROTOCOL_ICMPV6_TYPE10(2) | ZX_F_PROTOCOL_ICMPV6_TYPE9(2));
		zx_put(s, ZX_SPPV + ZX_TBL_DATA(0), ZX_F_PROTOCOL_ICMPV6_TYPE8(2) | ZX_F_PROTOCOL_ICMPV6_TYPE7(2) |
			ZX_F_PROTOCOL_ICMPV6_TYPE6(2) | ZX_F_PROTOCOL_ICMPV6_TYPE5(2) | ZX_F_PROTOCOL_ICMPV6_TYPE4(2) |
			ZX_F_PROTOCOL_ICMPV6_TYPE3(2) | ZX_F_PROTOCOL_ICMPV6_TYPE2(2) | ZX_F_PROTOCOL_ICMPV6_TYPE1(2) |
			ZX_F_PROTOCOL_ICMPV6_TYPE0(2) | ZX_F_PROTOCOL_DHCPV6(2) | ZX_F_PROTOCOL_IGMPV4(2) |
			ZX_F_PROTOCOL_DHCPV4(2) | ZX_F_PROTOCOL_PPPOE(2) | ZX_F_PROTOCOL_P8021X(2) |
			ZX_F_PROTOCOL_ARP(2) | ZX_F_PROTOCOL_BPDU(2));
	}
	zx_put(s, ZX_SGLOBAL + 0x03c, 0x00000001);
}

/* Each PON's admission, classifier and switch entries. */
static void zx_tm_pon_flows(struct zx_seq *s)
{
	unsigned int i, j;

	for (i = 0; i < 8; i++) {
		zx_ready(s, ZX_UADM + ZX_TBL_READY);
		zx_put(s, ZX_UADM + ZX_TBL_CMD, ZX_TBL(ZX_T_UADM_BRD, 1 + i));
		for (j = 0; j < 10; j++) {
			zx_put(s, ZX_UADM + ZX_TBL_DATA(0), 0x00000000);
			zx_put(s, ZX_UADM + ZX_TBL_CMD, ZX_TBL(ZX_T_UADM_BRD + j, 1 + i));
		}
		zx_put(s, ZX_UADM + ZX_TBL_DATA(0), 0x00000000);
		zx_put(s, ZX_UADM + ZX_TBL_CMD, ZX_TBL_READ | ZX_TBL(ZX_T_UADM_BP, 1 + i));
		zx_ready(s, ZX_UADM + ZX_TBL_READY);
		zx_put(s, ZX_UADM + ZX_TBL_CMD, ZX_TBL(ZX_T_UADM_BP, 1 + i));
		zx_put(s, ZX_UADM + ZX_TBL_DATA(0), 0x00000001);
		zx_ready(s, ZX_DADM + ZX_TBL_READY);
		zx_put(s, ZX_DADM + ZX_TBL_CMD, ZX_TBL_READ | ZX_TBL(ZX_T_DADM_BP, 1 + i));
		zx_ready(s, ZX_DADM + ZX_TBL_READY);
		zx_put(s, ZX_DADM + ZX_TBL_CMD, ZX_TBL(ZX_T_DADM_BP, 1 + i));
		zx_put(s, ZX_DADM + ZX_TBL_DATA(0), 0x00000001);
		zx_ready(s, ZX_MACSW + ZX_TBL_READY);
		zx_put(s, ZX_MACSW + ZX_TBL_CMD, ZX_TBL_READ | ZX_TBL(ZX_T_MACSW_GET_BP, 1 + i));
		zx_ready(s, ZX_MACSW + ZX_TBL_READY);
		zx_put(s, ZX_MACSW + ZX_TBL_CMD, ZX_TBL(ZX_T_MACSW_GET_BP, 1 + i));
		zx_put(s, ZX_MACSW + ZX_TBL_DATA(0), 0x00000000);
		zx_ready(s, ZX_CLA + ZX_TBL_READY);
		zx_put(s, ZX_CLA + ZX_TBL_CMD, ZX_TBL_READ | ZX_TBL(ZX_T_CLA_INGRESS, 1 + i));
		zx_ready(s, ZX_CLA + ZX_TBL_READY);
		zx_put(s, ZX_CLA + ZX_TBL_CMD, ZX_TBL(ZX_T_CLA_INGRESS, 1 + i));
		zx_put(s, ZX_CLA + ZX_TBL_DATA(1), ZX_F_CLA_INGRESS_UP_PROFILE_HI(i ? 4 : 0));
		zx_put(s, ZX_CLA + ZX_TBL_DATA(0), ZX_F_CLA_INGRESS_UP_PROFILE_LO(i ? 4 : 0) |
			ZX_F_CLA_INGRESS_DN_PROFILE(0xa) | ZX_F_CLA_INGRESS_DEFAULT_PRIORITY(6) |
			ZX_F_CLA_INGRESS_DEFAULT_SVID(1) | ZX_F_CLA_INGRESS_FILTER(6) |
			ZX_F_CLA_INGRESS_PORT_ENABLE(1));
		zx_put(s, ZX_CLA + ZX_TBL_CMD, ZX_TBL_READ | ZX_TBL(ZX_T_CLA_UP_RULE, 1 + i));
		zx_ready(s, ZX_CLA + ZX_TBL_READY);
		zx_put(s, ZX_CLA + ZX_TBL_CMD, ZX_TBL(ZX_T_CLA_UP_RULE, 1 + i));
		zx_put(s, ZX_CLA + ZX_TBL_DATA(2), ZX_F_CLA_UP_RULE_ADDR3_OFFSET(0xf) |
			ZX_F_CLA_UP_RULE_ADDR2_OFFSET(0xf) | ZX_F_CLA_UP_RULE_ADDR1_OFFSET(0xf) |
			ZX_F_CLA_UP_RULE_ADDR0_OFFSET(0xe) | ZX_F_CLA_UP_RULE_NO_MATCH_ACTION(2));
		zx_put(s, ZX_CLA + ZX_TBL_DATA(1), ZX_F_CLA_UP_RULE_INDEX4(i ? 2 : 0));
		zx_put(s, ZX_CLA + ZX_TBL_DATA(0), ZX_F_CLA_UP_RULE_INDEX5(2) | ZX_F_CLA_UP_RULE_INDEX6(0x86) |
			ZX_F_CLA_UP_RULE_INDEX8(0x1d));
		zx_put(s, ZX_CLA + ZX_TBL_CMD, ZX_TBL_READ | ZX_TBL(ZX_T_CLA_DN_RULE, 1 + i));
		zx_ready(s, ZX_CLA + ZX_TBL_READY);
		zx_put(s, ZX_CLA + ZX_TBL_CMD, ZX_TBL(ZX_T_CLA_DN_RULE, 1 + i));
		zx_put(s, ZX_CLA + ZX_TBL_DATA(1), ZX_F_CLA_DN_RULE_NO_MATCH_ACTION(2));
		zx_put(s, ZX_CLA + ZX_TBL_DATA(0), ZX_F_CLA_DN_RULE_INDEX1(2) | ZX_F_CLA_DN_RULE_INDEX2(0x86) |
			ZX_F_CLA_DN_RULE_INDEX4(0x1d));
		zx_ready(s, ZX_MACSW + ZX_TBL_READY);
		zx_put(s, ZX_MACSW + ZX_TBL_CMD, ZX_TBL_READ | ZX_TBL(ZX_T_MACSW_SET_BP, 1 + i));
		zx_ready(s, ZX_MACSW + ZX_TBL_READY);
		zx_put(s, ZX_MACSW + ZX_TBL_CMD, ZX_TBL(ZX_T_MACSW_SET_BP, 1 + i));
		zx_put(s, ZX_MACSW + ZX_TBL_DATA(0), 0x00003fff);
		zx_ready(s, ZX_QPP + ZX_TBL_READY);
		zx_put(s, ZX_QPP + ZX_TBL_CMD, ZX_TBL_READ | ZX_TBL(ZX_T_QPP_PROFILE, 1 + i));
		zx_ready(s, ZX_QPP + ZX_TBL_READY);
		zx_put(s, ZX_QPP + ZX_TBL_CMD, ZX_TBL(ZX_T_QPP_PROFILE, 1 + i));
		zx_put(s, ZX_QPP + ZX_TBL_DATA(1), ZX_F_QPP_PROFILE_PORTID_LOOKUP_DROP(i ? 1 : 0));
		zx_put(s, ZX_QPP + ZX_TBL_DATA(0), ZX_F_QPP_PROFILE_MODE(i ? 0 : 4) | ZX_F_QPP_PROFILE_PON_NUMBER(i) |
			ZX_F_QPP_PROFILE_ONU_NUMBER(0xff) | ZX_F_QPP_PROFILE_PORTID_SELECT(5));
		zx_put(s, ZX_QPP + ZX_TBL_CMD, ZX_TBL_READ | ZX_TBL(ZX_T_QPP_BP0, 1 + i));
		zx_ready(s, ZX_QPP + ZX_TBL_READY);
		zx_put(s, ZX_QPP + ZX_TBL_CMD, ZX_TBL(ZX_T_QPP_BP0, 1 + i));
		zx_put(s, ZX_QPP + ZX_TBL_DATA(1), ZX_F_QPP_BP_VALID(1));
		zx_put(s, ZX_QPP + ZX_TBL_DATA(0), ZX_F_QPP_BP_QUEUE(i) | ZX_F_QPP_BP_PORTID(0xfff));
		zx_ready(s, ZX_UPA + ZX_TBL_READY);
		zx_put(s, ZX_UPA + ZX_TBL_CMD, ZX_TBL(ZX_T_UPA_PON, 0xfff + 0x1000 * i));
		zx_put(s, ZX_UPA + ZX_TBL_DATA(0), 0x00000001 + i);
	}
}

/* Global settings after the tables. */
static void zx_tm_globals(struct zx_seq *s)
{
	unsigned int j;

	zx_ready(s, ZX_QPP + ZX_TBL_READY);
	for (j = 0; j < 8; j++) {
		zx_put(s, ZX_QPP + ZX_TBL_CMD, ZX_TBL_READ | ZX_TBL(ZX_T_QPP_PROFILE, 1 + j));
		zx_ready(s, ZX_QPP + ZX_TBL_READY);
		zx_put(s, ZX_QPP + ZX_TBL_CMD, ZX_TBL(ZX_T_QPP_PROFILE, 1 + j));
		zx_put(s, ZX_QPP + ZX_TBL_DATA(1), ZX_F_QPP_PROFILE_PORTID_LOOKUP_DROP(1));
		zx_put(s, ZX_QPP + ZX_TBL_DATA(0), ZX_F_QPP_PROFILE_PON_NUMBER(7) | ZX_F_QPP_PROFILE_ONU_NUMBER(0x1ff) |
			ZX_F_QPP_PROFILE_PORTID_SELECT(7));
	}
	zx_put(s, ZX_GLB + 0x084, 0x00000003);
	zx_put(s, ZX_GLB + 0x054, 0x00000000);
	zx_put(s, ZX_GLB + 0x060, 0x00000000);
	zx_put(s, ZX_GLB + 0x084, 0x00000000);
	zx_put(s, ZX_GLB + 0x084, 0x0000000c);
	zx_put(s, ZX_GLB + 0x06c, 0x000001f0);
	zx_put(s, ZX_GLB + 0x078, 0x000001f0);
	zx_put(s, ZX_GLB + 0x084, 0x00000000);
	zx_ready(s, ZX_IND_READY);
	for (j = 0; j < 4; j++) {
		zx_put(s, ZX_IND_ADDR, 0x0043800f + j * 0x10000000);
		zx_put(s, ZX_IND_DATA, 0x00008000);
	}
	for (j = 0; j < 4; j++) {
		zx_put(s, ZX_IND_ADDR, 0x0063800f + j * 0x10000000);
		zx_put(s, ZX_IND_DATA, 0x00008000);
	}
	for (j = 0; j < 4; j++) {
		zx_put(s, ZX_IND_ADDR, 0x0003800f + j * 0x10000000);
		zx_put(s, ZX_IND_DATA, 0x00008000);
	}
	for (j = 0; j < 4; j++) {
		zx_put(s, ZX_IND_ADDR, 0x0023800f + j * 0x10000000);
		zx_put(s, ZX_IND_DATA, 0x00008000);
	}
	for (j = 0; j < 4; j++) {
		zx_put(s, ZX_IND_ADDR, 0x01e1c008 + j * 0x10000000);
		zx_put(s, ZX_IND_DATA, 0x00000040);
		zx_put(s, ZX_IND_ADDR, 0x01e1c001 + j * 0x10000000);
		zx_put(s, ZX_IND_DATA, 0x0000e840);
		zx_put(s, ZX_IND_ADDR, 0x01e1c003 + j * 0x10000000);
		zx_put(s, ZX_IND_DATA, 0x000000c0);
		zx_put(s, ZX_IND_ADDR, 0x01e18007 + j * 0x10000000);
		zx_put(s, ZX_IND_DATA, 0x0000c800);
		zx_put(s, ZX_IND_ADDR, 0x01e1800c + j * 0x10000000);
		zx_put(s, ZX_IND_DATA, 0x00000400);
	}
	zx_put(s, ZX_IND_ADDR, ZX_IND_READ | ZX_IND(0, 15, 1, 0x8025));
	for (j = 0; j < 3; j++) {
		zx_put(s, ZX_IND_ADDR, 0x91e18025 + j * 0x10000000);
		zx_ready(s, ZX_IND_READY);
	}
	zx_put(s, ZX_SGLOBAL + 0x014, 0x00000109);
	zx_put(s, ZX_GLB + 0x054, 0x00000200);
	zx_put(s, ZX_GLB + 0x060, 0x00000200);
	zx_put(s, ZX_SGLOBAL + 0x014, 0x00000108);
	zx_put(s, ZX_GLB + 0x054, 0x00000000);
	zx_put(s, ZX_GLB + 0x060, 0x00000000);
	zx_put(s, ZX_SMAC + 0x040, 0x0307d840);
	zx_put(s, ZX_SMAC + 0x080, 0x0307d840);
}

/* The links and SerDes started. */
static void zx_tm_links_start(struct zx_seq *s)
{
	unsigned int j;

	for (j = 0; j < 8; j++) {
		zx_put(s, ZX_W(0) + 0x0c0 + j * 0x4, 0x80000000);
		zx_put(s, ZX_W(0) + 0x0c0 + j * 0x4, 0x00000000);
	}
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + j * 0x100, 0x00010107);
	zx_put(s, ZX_SERDES + 0x300, 0x00010007);
	zx_put(s, ZX_SERDES + 0x400, 0x00010007);
	for (j = 0; j < 3; j++)
		zx_put(s, ZX_SERDES + 0x500 + j * 0x100, 0x00010107);
	for (j = 0; j < 4; j++) {
		zx_put(s, ZX_W(2 * j) + ZX_DS_CTRL, 0x00000002);
		zx_put(s, ZX_W(1 + 2 * j) + ZX_DS_CTRL, 0x00000002);
	}
	zx_put(s, ZX_W(0) + ZX_URX + 0x080, 0x00000002);
	zx_put(s, ZX_W(0) + ZX_URX + 0x08c, 0x07ab5983);
	zx_put(s, ZX_W(0) + ZX_LDCFG, 0x00000000);
	zx_put(s, ZX_W(0) + ZX_URX + 0x088, 0x00000344);
	zx_put(s, ZX_W(0) + ZX_URX + 0x0bc, 0x00000001);
	zx_put(s, ZX_LINK_PKT_LEN(0), ZX_LEN_MAX(0x7d8));
	zx_put(s, ZX_LINK_OPK_LEN(0), ZX_LEN_MIN(0xe) | ZX_LEN_MAX(0x7bc));
	zx_put(s, ZX_W(0) + ZX_DTX + 0x04c, 0x00c00080);
	zx_put(s, ZX_W(0) + ZX_DS_CTRL, 0x00000016);
	zx_put(s, ZX_W(0) + ZX_URX + 0x080, 0x00000002);
	zx_put(s, ZX_W(0) + ZX_URX + 0x08c, 0x07ab5983);
	zx_put(s, ZX_W(0) + ZX_LDCFG, 0x00000000);
	zx_put(s, ZX_W(0) + ZX_URX + 0x088, 0x00000344);
	zx_put(s, ZX_W(0) + ZX_URX + 0x0bc, 0x00000001);
	zx_put(s, ZX_LINK_PKT_LEN(0), ZX_LEN_MAX(0x7d8));
	zx_put(s, ZX_LINK_OPK_LEN(0), ZX_LEN_MIN(0xe) | ZX_LEN_MAX(0x7bc));
	zx_put(s, ZX_W(0) + ZX_DTX + 0x04c, 0x00c00080);
	zx_put(s, ZX_W(0) + ZX_DS_CTRL, 0x00000016);
	zx_put(s, ZX_LINK_CFG(0), ZX_LINK_RSM_EN);
	zx_put(s, ZX_W(0) + ZX_DS_CTRL, 0x00000016);
	zx_put(s, ZX_W(0) + ZX_DBA_ACCESS, 0x1000002c);
	zx_put(s, ZX_W(0) + ZX_DBA + 0x348, 0x21012100);
	zx_put(s, ZX_W(0) + ZX_DBA + 0x328, 0x00000003);
	zx_put(s, ZX_W(0) + ZX_DBA_BATOT1, 0x55125afd);
	zx_put(s, ZX_W(0) + ZX_DBA_BATOT2, 0x1001c467);
	zx_put(s, ZX_W(0) + ZX_DBA_BACFG1, 0x097e0000);
	zx_put(s, ZX_W(0) + ZX_DBA_BACFG2, 0x02000000);
	zx_put(s, ZX_W(0) + ZX_DBA_BR_CFG1, 0x00000001);
	zx_put(s, ZX_W(0) + ZX_DBA_BR_CFG2, 0x000000c0);
	zx_put(s, ZX_W(0) + ZX_DBA_BR_CFG3, 0x00000000);
	zx_put(s, ZX_W(0) + ZX_DBA_CPU_CTRL, 0x00000000);
	zx_put(s, ZX_W(0) + ZX_DBA + 0x34c, 0x00000001);
	zx_put(s, ZX_W(0) + ZX_DBA_CPU_CTRL, 0x00000001);
	zx_ready(s, ZX_W(0) + ZX_DBA + ZX_TBL_READY);
	zx_put(s, ZX_W(0) + ZX_DBA + ZX_TBL_CMD, ZX_TBL(ZX_T_DBA_MAPA, 0));
	zx_put(s, ZX_W(0) + ZX_DBA + ZX_TBL_DATA(1), 0x23000000);
	zx_put(s, ZX_W(0) + ZX_DBA + ZX_TBL_DATA(0), 0x00000000);
	zx_ready(s, ZX_W(0) + ZX_DBA + ZX_TBL_READY);
	zx_put(s, ZX_W(0) + ZX_DBA + ZX_TBL_CMD, ZX_TBL(ZX_T_DBA_MAPB, 0));
	zx_put(s, ZX_W(0) + ZX_DBA + ZX_TBL_DATA(1), 0x23000000);
	zx_put(s, ZX_W(0) + ZX_DBA + ZX_TBL_DATA(0), 0x00000000);
	zx_put(s, ZX_W(0) + ZX_DBA_CPU_CTRL, 0x00000000);
	zx_put(s, ZX_W(0) + ZX_DBA_TMRCTL, 0x00000000);
	zx_put(s, ZX_W(0) + ZX_DBA_TMRCTL, 0x00000001);
	zx_put(s, ZX_W(0) + ZX_DTX + 0x284, 0xff050000);
	zx_put(s, ZX_W(0) + ZX_DTX + 0x288, 0x00000000);
	zx_put(s, ZX_W(0) + ZX_DTX + 0x28c, 0x00000000);
}

/* The stages in the firmware's order. -> 0, or the first timeout. */
static int zx_mac_tm_init(const struct gpon_regseq_io *io)
{
	struct zx_seq s = { .io = io };

	zx_tm_dba_switch(&s);
	zx_tm_ind_bus(&s);
	zx_tm_serdes(&s);
	zx_tm_link_tables(&s);
	zx_tm_classifier(&s);
	zx_tm_admission(&s);
	zx_tm_schedulers(&s);
	zx_tm_queues(&s);
	zx_tm_switch(&s);
	zx_tm_pon_flows(&s);
	zx_tm_globals(&s);
	zx_tm_links_start(&s);
	return s.err;
}

#endif /* ZX279200_MAC_TM_H */
