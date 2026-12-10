// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: FAMILY -- the RTL9602C switch-table bring-up and the PON packet-buffer (PBO) pools, from the board DT. */

#include "luna_gpon_priv.h"

#if IS_ENABLED(CONFIG_RTL9602C_ETH)	/* the RTL9602C Ethernet driver is the only caller */
/* swcore TBL_ACCESS engine (L2/VLAN tables) */
#define TBL_BUSY_BIT	(1u << 13)
/* The bound, named the way LUNA_SMI_TRIES and L3FE_ACCESS_TRIES already are
 * in this tree, because it is now an ARGUMENT to the shared poll and not a
 * number buried in a loop.  Why 2000 and not 0x4000: see tbl_wait(). */
#define TBL_WAIT_TRIES	2000u

static bool tbl_ok = true;

/* The SWCORE table engine's pace for gpon_ind_poll(). */
static void tbl_pause(void)
{
	static unsigned int spins;

	udelay(1);
	if ((++spins & 0xff) == 0)
		cond_resched();
}

static void tbl_wait(void)
{
	/* The budget is 2 ms, not 16 ms, and it cost this board every boot (measured 2026-08-27). */
	if (gpon_ind_poll(&sw_io, reg_make(TBL_STS_OFF), TBL_BUSY_BIT,
			  TBL_WAIT_TRIES, tbl_pause) < 0)
		tbl_ok = false;		/* engine wedged / wrong encoding: stop */
}

static void tbl_write(u32 type, u32 addr)
{
	u32 ctrl;

	if (!tbl_ok)
		return;
	tbl_wait();
	if (!tbl_ok)
		return;
	ctrl = sw_rd(TBL_CTRL_OFF);
	ctrl = (ctrl & ~(0x7u << 0))   | ((type & 0x7u) << 0);	/* TBL_TYPE [2:0]   */
	ctrl = (ctrl & ~(0x1u << 3))   | (1u << 3);		/* CMD_TYPE=write   */
	ctrl = (ctrl & ~(0x7u << 4))   | (1u << 4);		/* ACCESS_METHOD=1  */
	ctrl = (ctrl & ~(0xfffu << 9)) | ((addr & 0xfffu) << 9);/* ADDR [20:9]      */
	sw_wr(TBL_CTRL_OFF, ctrl);
	tbl_wait();
}

void rtl9602c_datapath_tables_init(void)
{
	/* ⚠ THIS POINTER WAS CALLED `ipsel`, WHICH IS ANOTHER REGISTER'S NAME.
	 * SOC_IP_SEL is 0xb8000600; this is 0xb800063c, and the two gate
	 * different things. Renamed the day it was proven wrong. */
	void __iomem *sw_en = SOC_SW_ENABLE;
	int port, idx;

	/* This is EXPORTED and the caller is another driver, so it must not assume this one probed
	 * (measured 2026-08-27). */
	if (!swcore_base) {
		pr_warn_once("luna-gpon: datapath_tables_init called before this driver probed (swcore_base is NULL) -- skipped; the switch fabric is NOT initialised\n");
		return;
	}

	/* 1) switch_init -------------------------------------------------- */
	writel(readl(sw_en) | SW_EN_BIT, sw_en);	/* see the naming note in
							 * luna_eth_regs.h    */
	pi_field(PI_PON_TB_CTRL, 7, 0, 0x6e);			/* PON_TB_CTRL tick      */
	pi_field(PI_PON_TB_CTRL, 15, 8, 0x95);
	/* METER_TB_CTRL and PON_TB_CTRL have MIRRORED layouts, and this site had
	 * copied the line above onto a register where the two fields swap places:
	 * PON_TB_CTRL puts TICK_PERIOD at [7:0] and TKN at [15:8], METER_TB_CTRL
	 * puts TKN at [7:0] and TICK_PERIOD at [15:8] (the register map's own layout,
	 * structurally identical on 9607C/9601B/9603CVD).  So the bucket refilled
	 * 43 tokens every 189 ticks where stock refills 189 every 43 -- 19x
	 * slower, on a meter both firmwares leave ENABLED (METER_OP=1).
	 * MEASURED on the X111W: live stock reads 0x00012bbd and this board read
	 * 0x0001bd2b, the same nibbles transposed.  rtl9602c_eth.c already wrote
	 * stock's word; this site ran later and overwrote it. */
	sw_field(SW_METER_TB_CTRL, 7, 0, 189);			/* TKN         */
	sw_field(SW_METER_TB_CTRL, 15, 8, 43);			/* TICK_PERIOD */
	sw_field(SW_SCH_WFQ_TKN_CTRL, 0, 0, 1);		/* SCH_WFQ_TKN_CTRL      */
	sw_field(SW_LINE_RATE_2500M, 18, 0, 0x3ffff);	/* LINE_RATE_2500M       */
	sw_field(WRAP_GPHY_MISC, 0, 0, 1);			/* PATCH_PHY_DONE        */
	sw_field(CFG_UNHIOL, 0, 0, 1);			/* CFG_UNHIOL IPG_COMP   */
	sw_field(SW_P_MISC_PORT(swc->sw, swc->sw->cpu_port), 2, 2, 1);	/* P_MISC[CPU] RX_SPC */
	/* The ACCEPT_MAX_LEN half is closed, and only on the die that was READ (2026-09-09). */
	for (port = 0; port <= swc->amax_last_port; port++)
		sw_field(ACCEPT_MAX_LEN_CTRL + port * 4, swc->amax_msb, 0,
			 (swc->amax_pon_val && port == swc->sw->pon_port)
			 ? swc->amax_pon_val : swc->amax_val); /* ACCEPT_MAX_LEN */
	/* the PON port when it lies BEYOND this die's covered range -- the
	 * RTL9607C's is port 5 and its loop stops at 3. */
	if (swc->amax_pon_val && swc->sw->pon_port > swc->amax_last_port)
		sw_field(ACCEPT_MAX_LEN_CTRL + swc->sw->pon_port * 4,
			 swc->amax_msb, 0, swc->amax_pon_val);

	/* 2) l2_init: per-port action defaults (FORWARD). */
	sw_field(SW_LUT_CFG, 22, 22, 1);			/* LUT LINKDOWN_AGEOUT   */
	/* THE BINARY CAM, WHICH WE WERE LEAVING DISABLED BY INHERITANCE.
	 * sw_field() is a read-modify-write that names ONE bit, so every bit this
	 * init never mentions keeps whatever reset or U-Boot left -- and BCAM_DIS
	 * arrives SET. Stock clears it: a same-day differential on this board reads
	 * LUT_CFG 14800bb8 on stock against 00600bb8 on ours, and bit 21 is
	 * BCAM_DIS in this die's own register map.
	 * ⚠ IT IS A LOOKUP-STAGE BIT, which is why it is tried now and not sooner:
	 * with the die's log armed at LOG_FIRST_DROP a full transit latched NOTHING,
	 * so the engine is not looking these frames up and discarding them -- it is
	 * not looking them up at all, and a disabled search CAM is a mechanism for
	 * exactly that. */
	sw_field(SW_LUT_CFG, 21, 21, 0);			/* BCAM enabled, as stock */
	for (port = 0; port <= 3; port++) {
		sw_field(LUT_LEARN_OVER_CTRL, port * 2 + 1, port * 2, 0);
		sw_field(SW_LUT_AGEOUT_CTRL, port, port, 1);
		sw_field(SW_LUT_UNKN_SA_CTRL, port * 2 + 1, port * 2, 0);
		sw_field(SW_LUT_UNMATCHED_SA_CTRL, port * 2 + 1, port * 2, 0);
		sw_field(UNKN_IP4_MC, port * 2 + 1, port * 2, 0);
		sw_field(UNKN_L2_MC, port * 2 + 1, port * 2, 0);
		sw_field(LUT_UNKN_UC_DA_CTRL, port * 2 + 1, port * 2, 0);
		sw_field(LUT_SYS_LRN_LIMIT, port, port, 1);
	}
	for (idx = 0; idx < 0x200 && tbl_ok && table_engine_ok; idx++) {
		sw_wr(TBL_WRDATA_OFF + 0x0, 0);
		sw_wr(TBL_WRDATA_OFF + 0x4, 0);
		tbl_write(/*L2_UC*/ 0, idx);
	}

	/* 3) vlan_init: default VLAN-1 (all ports member) — only ENABLE
	 *    filtering if the member entry actually wrote (else keep VLAN off,
	 *    our working baseline). Risky table-engine path: gated by table_engine_ok. */
	for (port = 0; port <= 3; port++) {
		sw_field(SW_VLAN_PORT_ACCEPT_FRAME_TYPE, port * 2 + 1, port * 2, 0);	/* ACCEPT ALL    */
		sw_field(SW_VLAN_EGRESS_TAG + 4 * port, 1, 0, 0);		/* EGRESS ORIG   */
	}
	if (table_engine_ok) {
		tbl_ok = true;				/* retry engine for VLAN  */
		sw_wr(TBL_WRDATA_OFF + 0x0, (0xfu << 4) | 0xfu);  /* untag|mbr=all */
		sw_wr(TBL_WRDATA_OFF + 0x4, 0x7f);
		tbl_write(/*VLAN*/ 1, /*vid*/ 1);
		if (tbl_ok) {
			for (port = 0; port <= 3; port++)
				sw_field(SW_VLAN_INGRESS, port, port, 1);	/* VLAN_INGRESS  */
			/* VLAN_FILTER is never asserted: LAN management stays reachable from boot,
			 * whatever the GPON state (luna_lan_keep_open_poll). */
			sw_field(SW_VLAN_CTRL, 4, 4, 0);
		}
	}

	/* 4) port_init: CPU + PON force link UP (already done in swcore bringup;
	 *    re-assert for stock fidelity/order). Ports 0,1 stay auto. */
	sw_field(FORCE_P_ABLTY + 3 * 4, 1, 0, 2); sw_field(FORCE_P_ABLTY + 3 * 4, 2, 2, 1);
	sw_field(FORCE_P_ABLTY + 3 * 4, 4, 4, 1); sw_wr(ABLTY_FORCE_MODE + 3 * 4, 0xfff);
	sw_field(FORCE_P_ABLTY + 2 * 4, 1, 0, 2); sw_field(FORCE_P_ABLTY + 2 * 4, 2, 2, 1);
	sw_field(FORCE_P_ABLTY + 2 * 4, 4, 4, 1); sw_wr(ABLTY_FORCE_MODE + 2 * 4, 0xfff);

	/* 5) cpu_init: TAG_AWARE AFTER the CPU port is forced link-up. */
	sw_field(SW_MAC_CPU_TAG_CTRL, 8, 8, 1);		/* TRAP_TAGET_INSERT_EN  */
	sw_field(SW_MAC_CPU_TAG_CTRL, 9, 9, 1);		/* TAG_AWARE             */

	/* 6) trap_init: RMA baseline */
	sw_field(RMA_CFG, 2, 0, 0);
	sw_field(UNKN_MC_CFG, 2, 0, 0);
	sw_field(RMA_CTRL01, 5, 4, 2);
	sw_field(RMA_CTRL02, 5, 4, 2);
	sw_field(OAM_CTRL_0, 2, 0, 0);
	sw_field(QOS_UNI_TRAP_PRI_CTRL, 0, 0, 0);

	/* 7) classification setup: CF_CFG = the EXACT live-working-stock value 0x1d009. */
	sw_wr(CF_CFG, 0x0001d009u);
	/* Port isolation + BUM-flood masks to the live-stock values (we had 0x3fffff / 0x0b */
	sw_wr(SW_PISO_PORT + 0 * SW_PISO_PORT_STRIDE, 0x000ff9ffu);
	sw_wr(SW_PISO_PORT + 1 * SW_PISO_PORT_STRIDE, 0x000ff9ffu);
	sw_wr(SW_PISO_PORT + 2 * SW_PISO_PORT_STRIDE, 0x000ff9ffu);
	sw_wr(SW_PISO_PORT + 3 * SW_PISO_PORT_STRIDE, 0x000ff9ffu);
	sw_wr(LUT_BC_FLOOD, 0x00000008u); sw_wr(LUT_UNKN_MC_FLOOD, 0x00000008u); sw_wr(LUT_UNKN_UC_FLOOD, 0x00000008u);

	/* 8) ponmac_init: PON-IP scheduler + OMCI egress steering */
	sw_field(DYNGASP_CTRL, 3, 3, 1);			/* DYNGASP_CMP_INV, bit 3 on all three dies */
	{
		/* Match live-stock post-reset SDS_ANA: REG01 (0x22584)=0x73a4 (BEN_TTL_OUT bit14=1,
		 * BENLA_LDOVREF[0]=0) + REG11 (0x225ac) RX_FILT_CONFIG=0. */
		sw_field(SDS(0x22584), 14, 14, 1);		/* REG01 REG_BEN_TTL_OUT = 1 (stock 0x73a4) */
		sw_field(SDS(0x22584),  0,  0, 0);		/* REG01 BENLA_LDOVREF[0] = 0 (stock) */
		sw_field(SDS(0x225ac),  7,  0, 0);		/* REG11 RX_FILT_CONFIG = 0 (stock)   */
	}
	pi_field(PI_PON_BW_THRES, 29, 16, 5);			/* PON_BW_THRES last     */
	pi_field(PI_PON_BW_THRES, 13, 0, 5);			/* PON_BW_THRES runt     */
	/* Match LIVE STOCK exactly: PIR_DROP(b18)=1 | METER_OP(b17)=1 |
	 * WFQ_BURSTSIZE[15:0]=0x6000. */
	pi_wr(PI_PON_SCH_CTRL, 0x00066000u);
	for (idx = 0; idx < 8; idx++) {
		pi_packed_set(PI_PON_WFQ_TYPE, idx, 1, 0);	/* WFQ_TYPE = STRICT (1b packed) */
		pi_field(PI_PON_QID_CIR_RATE + idx * PI_QID_RATE_STRIDE, 31, 0, 0);	/* QID_CIR_RATE = 0      */
	}
	sw_field(PON_TRAP_CFG, 2, 0, 7);			/* PON_TRAP_CFG OMCI_MPCP_PRIORITY=7 -> steer OMCI egress to PON queue 7 */
	sw_field(SW_P_MISC_PORT(swc->sw, swc->sw->pon_port), 2, 2, 1);	/* P_MISC[PON] RX_SPC */
	sw_field(SW_P_MISC_PORT(swc->sw, swc->sw->cpu_port), 2, 2, 1);	/* P_MISC[CPU] RX_SPC */

	pr_info("luna-gpon: datapath_tables_init done (tbl_ok=%d)\n", tbl_ok);
}
EXPORT_SYMBOL(rtl9602c_datapath_tables_init);
#endif

/* Configure the PON packet datapath (PON-IP) for GPON before the MAC reset. */
/* The US and DS packet pools may be RESERVED by the board (DT memory-region,
 * US then DS) instead of allocated: the 32 MB X100DG's stock keeps both at the
 * two holes of its memory map (MSTBASE_US 0x01eff000, MSTBASE_DS 0x016ff000,
 * read on stock 2026-09-30), and taking 1-2 MB from its 19 MB starved it. */
static u32 pbo_region[2];

void luna_pbo_regions_from_dt(struct device_node *np)
{
	struct resource r;
	int i;

	for (i = 0; i < 2; i++) {
		struct device_node *rn = of_parse_phandle(np, "memory-region", i);

		if (rn && !of_address_to_resource(rn, 0, &r) &&
		    resource_size(&r) >= (PAGE_SIZE << PI_US_DRAM_ORDER))
			pbo_region[i] = (u32)r.start;
		else if (rn)
			pr_err("luna-gpon: memory-region %d is not a %lu-byte pool -- allocating instead\n",
			       i, PAGE_SIZE << PI_US_DRAM_ORDER);
		of_node_put(rn);
	}
	if (pbo_region[0] || pbo_region[1])
		pr_info("luna-gpon: PBO pools from DT: US 0x%08x DS 0x%08x\n",
			pbo_region[0], pbo_region[1]);
}

void gpon_pbo_init(void)
{
	bool keep_pool = READ_ONCE(luna_activation_ready) &&
		luna_ploam.state == GPON_O5_OPERATION;
	bool ds_dram_geometry = false;
	u32 ds_page_size;

	/* Exported like datapath_tables_init, and reached from the NIC's open on a
	 * board whose DT disables the GPON: X100DG 2026-09-30, NULL ponip_base,
	 * Oops at pi_hwio_rd inside rtl9602c_eth_open. */
	if (!ponip_base) {
		pr_warn_once("luna-gpon: gpon_pbo_init called before this driver probed (ponip_base is NULL) -- skipped\n");
		return;
	}
	luna_data_suspend();
	/* O5 GEM requests still consume these pools while the GMAC is reset. */
	if (!keep_pool) {
		/* Stop both GMII directions before changing either pool. */
		pi_field(PI_IO_CMD_0_US, 5, 4, 0);
		pi_field(PI_IO_CMD_0_DS, 5, 4, 0);
		pi_field(PI_PONIP_CTL_US, 0, 0, 0);		/* CFG_PBUF_EN = 0        */
		pi_field(PI_PONIP_CTL_DS, 0, 0, 0);

		/* 2. */
		{
			static unsigned long us_pool;

			if (!us_pool && !pbo_region[0])
				us_pool = __get_free_pages(GFP_KERNEL, PI_US_DRAM_ORDER);
			if (pbo_region[0])
				pi_wr(PI_IP_MSTBASE_US, pbo_region[0]);
			else if (us_pool)
				pi_wr(PI_IP_MSTBASE_US,
				      (u32)virt_to_phys((void *)us_pool));
			else
				pr_warn("luna-gpon: US PBO DRAM pool alloc failed; US-NIC RX may not work\n");
		}
		pi_field(PI_PON_DSC_CFG_US, 12, 0, PI_US_SRAM_NO);
		pi_field(PI_PON_DSC_CFG_US, 28, 16, PI_US_DRAM_PAGES);	/* RAM_NO = SRAM+DRAM (0x1fff) */
		pi_field(PI_DSCRUNOUT_US, 12, 0, PI_US_SRAM_RUNOUT);
		pi_field(PI_DSCRUNOUT_US, 28, 16, PI_US_DRAM_RUNOUT);	/* DRAM runout (0x1f58) */
		/* The DS twin. A chip that declares no DS pool keeps the SRAM-only words
		 * this driver has always written -- same fields, same values, same order. */
		if (!swc->ds_dram_order && !pbo_region[1]) {
			pi_field(PI_PON_DSC_CFG_DS, 12, 0, PI_DS_SRAM_NO);
			pi_field(PI_PON_DSC_CFG_DS, 28, 16, PI_DS_SRAM_NO);
			pi_field(PI_DSCRUNOUT_DS, 12, 0, PI_DS_SRAM_RUNOUT);
			pi_field(PI_DSCRUNOUT_DS, 28, 16, 0);
		} else {
			static unsigned long ds_pool;

			if (!ds_pool && !pbo_region[1])
				ds_pool = __get_free_pages(GFP_KERNEL, swc->ds_dram_order);
			if (pbo_region[1] || ds_pool) {
				pi_wr(PI_IP_MSTBASE_DS, pbo_region[1] ? pbo_region[1] :
				      (u32)virt_to_phys((void *)ds_pool));
				pi_wr(PI_PON_DSC_CFG_DS, swc->ds_dsc_cfg);
				pi_wr(PI_DSCRUNOUT_DS, swc->ds_dscrunout);
				ds_dram_geometry = true;
			} else {
				/* NO POOL ⇒ KEEP THE SMALL SRAM GEOMETRY. Writing the
				 * DRAM-scale page counts with no pool behind them would
				 * point the PBO at physical address 0. */
				pr_warn("luna-gpon: DS PBO DRAM pool alloc failed; DS stays SRAM-only and DS OMCI may be dropped\n");
				pi_field(PI_PON_DSC_CFG_DS, 12, 0, PI_DS_SRAM_NO);
				pi_field(PI_PON_DSC_CFG_DS, 28, 16, PI_DS_SRAM_NO);
				pi_field(PI_DSCRUNOUT_DS, 12, 0, PI_DS_SRAM_RUNOUT);
				pi_field(PI_DSCRUNOUT_DS, 28, 16, 0);
			}
		}
	}

	/* PBO backpressure thresholds (SRAM-only, 128B pages). */
	pi_field(PI_PON_SID_STOP_TH, 12, 0, 0x1f30);
	pi_field(PI_PON_SID_GLB_TH, 28, 16, 0x1ee0);
	pi_field(PI_PON_SID_GLB_TH, 12, 0, 0x1e40);
	/* Per-SID reserved-page thresholds, 150/130 -- the vendor's own values
	 * for this init (tier 3, rtl9603cvd_raw_pbo_memUsage_init).  THE BOUND
	 * IS THE CHIP'S ARRAY, NOT THE CHIP'S SID COUNT: see sid_rpv_entries.
	 * A chip that declares none (no PON-IP block) writes none. */
	{
		unsigned int sid;

		for (sid = 0; sid < swc->sid_rpv_entries; sid++) {
			u32 off = PI_PON_SID_RPV_TH + sid * PI_RPV_TH_STRIDE;

			pi_field(off, 28, 16, 150);
			pi_field(off, 12, 0, 130);
		}
	}
	/* DS flow-control thresholds: on the SRAM-only geometry they are 2/22
	 * pages; a chip running the DRAM pool needs its own stock's scale, or the
	 * PBO sits permanently over-threshold against an 8192-page pool. */
	if ((swc->ds_dram_order || pbo_region[1]) && swc->ds_fc_config)
		pi_wr(PI_PON_FC_CONFIG_DS, swc->ds_fc_config);
	else {
		pi_field(PI_PON_FC_CONFIG_DS, 12, 0, 22);
		pi_field(PI_PON_FC_CONFIG_DS, 28, 16, 2);
	}

	/* 3. GPON mode (not EPON) + upstream RXC stop + US FIFO thresholds. */
	pi_field(PI_PONIP_CTL_US, 2, 2, 0);		/* CFG_EPON_MODE = 0      */
	pi_field(PI_PONIP_CTL_DS, 2, 2, 0);
	pi_field(PI_PONIP_CTL_US, 1, 1, 1);		/* CFG_STOP_RXC_EN = 1    */
	pi_field(PI_PON_US_FIFO_CTL, 5, 4, 1);		/* USFIFO_SPACE = 1       */
	pi_field(PI_PON_US_FIFO_CTL, 3, 0, 3);		/* USFIFO_START = 3       */

	/* 4. Page size: US 128 B; DS as its geometry word set it, and the PONNIC
	 * DS pages always follow the PBO's -- also at O5, where the pool is kept. */
	if (!keep_pool) {
		pi_field(PI_PON_DSC_CFG_US, 14, 13, 0);
		if (!ds_dram_geometry)
			pi_field(PI_PON_DSC_CFG_DS, 14, 13, 0);
	}
	ds_page_size = (pi_rd(PI_PON_DSC_CFG_DS) >> 13) & 3;
	pi_field(PI_IO_CMD_1_US, 5, 4, 0);		/* RPAGE_SIZE = 128B      */
	pi_field(PI_IO_CMD_1_US, 1, 0, 0);		/* TPAGE_SIZE = 128B      */
	pi_field(PI_IO_CMD_1_DS, 5, 4, ds_page_size);
	pi_field(PI_IO_CMD_1_DS, 1, 0, ds_page_size);
	pi_field(PI_IO_CMD_1_DS, 27, 27, 1);		/* PRECISE_DMA_EN — DS precise/aligned DMA transfers; the O5 DS IO_CMD_1 value is 0x08000000. Without it the DS RX DMA never lands a frame, so filled stays 0. */

	/* 5. */
	pi_field(PI_PROBE_SELECT_US, 7, 5, 2);		/* R_DBG_FUNC_SEL=010b => reg 0x40 */
	pi_field(PI_CFG_US, 26, 26, 1);			/* E_EN_RFF_AFULL         */
	pi_field(PI_CFG_US, 17, 17, 1);			/* EN_TX_STOP             */
	pi_field(PI_CFG_US, 16, 16, 1);			/* EN_TXE_EXTRA           */
	/* (0xD400 PROBE_SELECT_DS is set to the stock golden 0x40 at the end of this
	 * function, with 0xD404/0xD42C — the DS-NIC drain config, not a debug probe.) */
	pi_field(PI_CFG_DS, 26, 26, 1);
	pi_field(PI_CFG_DS, 17, 17, 1);
	pi_field(PI_CFG_DS, 16, 16, 1);
	/* CFG_DS[6:0] = RX_SID: the stream-id the DS-NIC STAMPS on every frame it egresses
	 * over the internal MII into GMAC0's GMII-RX. The GMAC's CPUtag1CR SID-64 trap only
	 * fires (and the GMAC only accepts the on-wire cpu-tag) when this SID = 64. Reset
	 * default is 0x40 but the pbo MAC reset can clear it; set it explicitly. */
	pi_field(PI_CFG_DS, 6, 0, GPON_OMCC_FLOW);	/* RX_SID = this chip's OMCC SID */
	/* CFG_US[6:0] = RX_SID for the US-NIC, symmetric to the DS stamp above. */
	pi_field(PI_CFG_US, 6, 0, GPON_OMCC_FLOW);	/* US-NIC RX_SID = this chip's OMCC SID */

	/* 6. PONNIC TX framing (IFG, preamble, padding) + RX accept-CRC-error. */
	pi_field(PI_TX_CFG_US, 12, 10, 3);		/* IFG                    */
	pi_field(PI_TX_CFG_US, 2, 1, 1);		/* preamble length        */
	pi_field(PI_TX_CFG_US, 0, 0, 1);		/* TX padding             */
	pi_field(PI_RX_CFG_US, 5, 5, 1);		/* accept CRC error       */
	pi_field(PI_TX_CFG_DS, 12, 10, 3);
	pi_field(PI_TX_CFG_DS, 2, 1, 1);
	pi_field(PI_TX_CFG_DS, 0, 0, 1);
	pi_field(PI_RX_CFG_DS, 5, 5, 1);

	/* 7. */
	if (!keep_pool) {
		pi_field(PI_PONIP_CTL_US, 0, 0, READ_ONCE(luna_activation_ready));
		pi_field(PI_PONIP_CTL_DS, 0, 0, 1);
	}
	pi_field(PI_PONIP_CTL_DS, 7, 7, 1);		/* CFG_TX_PAUSE low bit -> O5 value 0x81 (DS buffer release; safe now thresholds bound the buffer) */

	/* 8. */
	pi_wr(PI_MEDIA_STS_DS, 0x106e8400u);
	pi_wr(PI_IO_CMD_0_DS, 0x90081070u);

	/* PON-IP DS-NIC drain config. */
	pi_wr(PI_PROBE_SELECT_DS, 0x00000040u);
	pi_wr(PI_DS_NIC_CFG_D404, 0x11100348u);
	pi_wr(PI_CONFIG_CLK_DS, 0x00000040u);

	/* 9. */
	pi_wr(PI_MEDIA_STS_US, 0x106e8400u);	/* stock NEVER writes 0x1bf04058 */

	/* Pre-arm the OMCC classification BEFORE the GMII_RX_EN latch edge below. */
	{
		unsigned int f = GPON_OMCC_FLOW;
		unsigned int q2_lsb = (f % 4u) * 7u;	/* SID2QID: 7 bits, 4/word  */
		unsigned int v_bit  = f % 32u;		/* SIDVALID: 1 bit, 32/word */

		pi_field(PI_PON_SID2QID + (f / 4u) * PI_SID2QID_STRIDE,
			 q2_lsb + 6u, q2_lsb, GPON_OMCC_PHYS_QID & 0x7f);
		pi_field(PI_PON_SIDVALID + (f / 32u) * 4u, v_bit, v_bit, 1);
	}
	/* PON_OMCI_CFG[6:0] = OMCC SID 64 — the THIRD member of the US-NIC ingress classification
	 * triple (SID2QID + SIDVALID + OMCI_CFG). */
	pi_field(PI_PON_OMCI_CFG, 6, 0, GPON_OMCC_FLOW);	/* [6:0] = this chip's OMCC SID */

	/* Data remains inhibited after a global NIC/PBO reset. The accepted OMCI
	 * owner retires any old queue and applies its selected qid on the timer. */
	pi_field(PI_PON_SIDVALID, GPON_DATA_FLOW, GPON_DATA_FLOW, 0);

	/* MOCIR force-mode (stock QoS init): PON-IP 0x2170 MOCIR_FRC_MD=0x1FFFF, 0x2174
	 * MOCIR_FRC_VAL=0x1FFFF. */
	pi_wr(PI_MOCIR_FRC_MD, 0x0001ffffu);	/* MOCIR_FRC_MD  = 0x1FFFF (all flows forced)   */
	pi_wr(PI_MOCIR_FRC_VAL, 0x0001ffffu);	/* MOCIR_FRC_VAL = 0x1FFFF (forced CIR = max)   */

	/* Stock PON-MAC US-NIC datapath credit/threshold cluster, pinned to the EXACT runtime
	 * values read from the live stock ONU at O5. */
	pi_wr(PI_PON_BW_THRES, 0x00050005u);	/* PON US-NIC IP-status/BW threshold (reg924, 5+5)  */
	pi_wr(PI_PON_US_FIFO_CTL, 0x00000013u);	/* US-NIC datapath cfg                              */
	/* PONIP_DBG_CTRL_US MUST be 0x00086000 to match live stock: bit19 DBG_IGNORE_TAG =
	 * 1 -- strip the CPU tag from US frames BEFORE the PBO encapsulates them into GEM. */
	pi_wr(PI_PONIP_DBG_CTRL_US, 0x00086000u);	/* stock value (DBG_IGNORE_TAG=1) */
	pi_wr(PI_GPON_DPRU_RPT_PRD, 0x00003002u);	/* DPRU_RPT_PRD: DBA_BLKSIZE=48 plus report period 2,
								 * the live-stock 0x3002. The HW DBA/DBRu engine uses
								 * this byte->block divisor to ENCODE per-SID queued
								 * occupancy into the report the OLT reads to size
								 * grants; unset, the OLT sees 0 queued while the
								 * queue holds pages, grants once and STOPS. Stock's
								 * only writer is its init; ours had regressed it. */
	/* 0x20f4 = PON_IPSTS_US, a READ-ONLY init-ready status reg (bit0=PONIC_INITRDY);
	 * stock never writes it. The old pi_wr(0x20f4,1) was a no-op write to a reserved
	 * bit -> removed. It is POLLED before the GMII latch edge below (usnic_initrdy_poll). */
	pi_wr(PI_MOCIR_TH_H, 0x00001000u);	/* MOCIR_TH_H (request/grant credit threshold)      */
	pi_wr(PI_MOCIR_TH_L, 0x00001000u);	/* MOCIR_TH_L                                       */
	pi_wr(PI_PON_OLT_BW_MTR_FULL, 0x0003ffffu);	/* PON_OLT_BW_MTR_FULL (maxFlow)                    */
	pi_wr(PI_PON_TB_CTRL, 0x0000956eu);	/* PON_TB_CTRL (token bucket)                       */
	if (!keep_pool) {
		pi_wr(PI_PON_SCH_QMAP, 0x0000000fu);
		pi_wr(PI_PON_TCONT_EN, 0x00010001u);
	}

	/* No ABLTY_FORCE_MODE write here. The RE'd 0xc fits a one-word die where the
	 * register is a port mask (9601B vendor firmware: `|= 1 << port`); on these dies it is
	 * one register per port, so the write forced UNI port 0 to half duplex
	 * under its autonegotiating PHY (field X111W late collisions 2026-10-25;
	 * stock reads 0 there, and the vendor firmware forces only the CPU port). */
	/* RTL9602C only: 0x0f4 is CFG_FE_POLL_WD_1 here and SSC_CTRL_1 on the
	 * RTL9603CVD, which has no front-end poll/watchdog to translate to. */
	if (!is_9603cvd)
		sw_field(0x000f4, 5, 5, 1);	/* CFG_FE_POLL_WD_1[5]=1 — front-end GMII poll/watchdog */
	mdelay(10);			/* settle the forced internal link before PCS enables+edge */
	sw_field(SDS(0x22a70), 11, 11, 0);	/* SDS_EXT_REG28[11]=0 — release non-GPON SerDes-select    */
	/* The two WAN-PCS digital-enable writes below DIVERGE from stock on
	 * purpose: guarded off, the G24W measured optic_los=1 sdet=0 and stayed
	 * at O1 (2026-09-11). A stock-parity sweep must NOT close this gap. */
	sw_field(SDS(0x220e0), 9, 8, 1);	/* WSDS_DIG_2C[9:8]=1 — WAN-PCS digital enable */
	pi_field(PI_RSVD_PONIP_DS, 13, 13, 1);	/* RSVD_PONIP_DS[13]=1 — DS-side datapath enable           */
	pi_field(PI_RSVD_PONIP_DS, 12, 12, 1);	/* RSVD_PONIP_DS[12]=1                                     */
	sw_field(SDS(0x22080), 12, 12, 1);	/* WSDS_DIG_14[12]=1 — WAN-PCS digital enable (see above) */

	/* Wait for the US PON-IP core to report init-ready before the GMII latch edge
	 * below. Stock has no such poll and relies on a fixed mdelay. */
	if (usnic_initrdy_poll) {
		int n;

		for (n = 0; n < SDS_LOCK_POLL_MAX; n++) {
			if (pi_rd(PI_PON_IPSTS_US) & BIT(0))		/* PONIC_INITRDY */
				break;
			udelay(200);
		}
		if (n >= SDS_LOCK_POLL_MAX) {
			pr_warn("luna-gpon: PON_IPSTS_US.PONIC_INITRDY not set after %dus; proceeding\n",
				SDS_LOCK_POLL_MAX * 200);
			if (usnic_initrdy_repulse) {		/* ACTIVE: re-roll the CDR lock */
				u32 cdr = sw_rd(SDS_ANA_COM_REG12);

				sw_wr(SDS_ANA_COM_REG12, cdr ^ BIT(15));
				mdelay(10);
				sw_wr(SDS_ANA_COM_REG12, cdr);
				for (n = 0; n < SDS_LOCK_POLL_MAX; n++) {
					if (pi_rd(PI_PON_IPSTS_US) & BIT(0))
						break;
					udelay(200);
				}
				pr_warn("luna-gpon: PONIC_INITRDY after CDR re-pulse: %s\n",
					(pi_rd(PI_PON_IPSTS_US) & BIT(0)) ? "ready" : "still-not-ready");
			}
		} else {
			pr_info("luna-gpon: PON_IPSTS_US.PONIC_INITRDY ready after %dus\n", n * 200);
		}
	}

	pi_wr(PI_IO_CMD_0_US, 0x90101070u);
}
EXPORT_SYMBOL(gpon_pbo_init);	/* re-run from rtl9602c_eth_open() after the GMAC reset */
