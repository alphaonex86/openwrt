/* SPDX-License-Identifier: GPL-2.0 */
/* TIER: CHIP */
/* The RTL8277C (G01 OLT) NE registers whose offset or presence differs from the RTL9607F
 * map in cortina-ni-regs.h, which includes this file last. Origins: dev/SDK_FACT_MAP.md
 * "RTL8277C NE". CA_SOC_NONE = absent on this SoC. */
#ifndef _CORTINA_NI_REGS_RTL8277C_H
#define _CORTINA_NI_REGS_RTL8277C_H

#undef CA_NI_RX_CPU_POOL_MEMREMAP
#define CA_NI_RX_CPU_POOL_MEMREMAP	MEMREMAP_WC

#undef CA_NI_GLB_BLOCK_RESET
#define CA_NI_GLB_BLOCK_RESET	0x98
#undef CA_NI_GLB_BLOCK_RESET_VAL
#define CA_NI_GLB_BLOCK_RESET_VAL	0x003c0000u	/* stock's word around its NE block pulses (its VM run) */
#undef CA_NI_GLB_OPT_MODULE_STATUS
#define CA_NI_GLB_OPT_MODULE_STATUS	0x90
#undef CA_NI_GLB_PON_CNTL
#define CA_NI_GLB_PON_CNTL	0x94
#undef CA_NI_GLB_EARLY_RELEASE_VAL
#define CA_NI_GLB_EARLY_RELEASE_VAL	CA_SOC_NONE
#undef CA_NI_GLB_BLOCK_RESET_EXT
#define CA_NI_GLB_BLOCK_RESET_EXT	0x9c
#undef CA_NI_HV_CFG_A1B8
#define CA_NI_HV_CFG_A1B8	0xa1f4
#undef CA_NI_NI_INTERNAL_PORT_ID_CFG
#define CA_NI_NI_INTERNAL_PORT_ID_CFG	0xa1bc
#undef CA_NI_NI_NIRX_MISC_CFG
#define CA_NI_NI_NIRX_MISC_CFG	0xa1f8
#undef CA_NI_QM_AXIM2_CONFIG
#define CA_NI_QM_AXIM2_CONFIG	CA_SOC_NONE
#undef CA_NI_NI_L3QMRX_DEMUX_CFG1
#define CA_NI_NI_L3QMRX_DEMUX_CFG1	0xa1c4
#undef CA_NI_NI_L3QMRX_DEMUX_CFG0
#define CA_NI_NI_L3QMRX_DEMUX_CFG0	0xa1c8
#undef CA_NI_NIRX_L3FE_DEMUX_CFG1_REAL
#define CA_NI_NIRX_L3FE_DEMUX_CFG1_REAL	0xa200
#undef CA_NI_NIRX_L3FE_DEMUX_CFG0_REAL
#define CA_NI_NIRX_L3FE_DEMUX_CFG0_REAL	0xa204
#undef CA_NI_NI_PORTORDER_CFG
#define CA_NI_NI_PORTORDER_CFG	0xa1c0
#undef CA_NI_QM_BURST_BUF_SEG_ID_MON
#define CA_NI_QM_BURST_BUF_SEG_ID_MON	0x68ec
#undef CA_NI_QM_DEBUG_CFG
#define CA_NI_QM_DEBUG_CFG	0x68f0
#undef CA_NI_NI_TXFIFO_THR_L3FE_CFG2
#define CA_NI_NI_TXFIFO_THR_L3FE_CFG2	0xa254
#undef CA_NI_GLB_FBM_RESET
#define CA_NI_GLB_FBM_RESET	0x98
#undef CA_NI_QM_L3QM_STS
#define CA_NI_QM_L3QM_STS	0x6850
#undef CA_NI_QM_AXI_ATTR_ACCESS
#define CA_NI_QM_AXI_ATTR_ACCESS	0x66a4
#undef CA_NI_QM_AXI_ATTR_DATA0
#define CA_NI_QM_AXI_ATTR_DATA0	0x66ac
#undef CA_NI_HV_CFG_A420
#define CA_NI_HV_CFG_A420	0xa428
#undef CA_NI_HV_CFG_A420_VAL
#define CA_NI_HV_CFG_A420_VAL	0x80	/* xge7_rxfifo_almost_full_thre */
#undef CA_NI_HV_CFG_AAF0
#define CA_NI_HV_CFG_AAF0	0xaa60
#undef CA_NI_HV_RXMIB_ACCESS
#define CA_NI_HV_RXMIB_ACCESS	0xa1a4
#define CA_NI_HV_TXMIB_ACCESS	0xa1b0
#undef CA_NI_MIB_PORT_COUNT
#define CA_NI_MIB_PORT_COUNT	5	/* the sockets and port 4, the PON node */
#undef CA_NI_NI_L3QM_RX_MISS_SOP_EOP
#define CA_NI_NI_L3QM_RX_MISS_SOP_EOP	0xa964
#undef CA_NI_NI_L3QM_RX_SHORT_ERR
#define CA_NI_NI_L3QM_RX_SHORT_ERR	0xa968
#undef CA_NI_NI_L3QM_RX_PKT_CNT
#define CA_NI_NI_L3QM_RX_PKT_CNT	0xa96c
#undef CA_NI_NI_L3QM_TX_PKT_CNT
#define CA_NI_NI_L3QM_TX_PKT_CNT	0xa980
#undef CA_NI_NI_MCE_RX_PKT_CNT
#define CA_NI_NI_MCE_RX_PKT_CNT	0xa9ac
#undef CA_NI_NI_DMA_RX_PKT_CNT
#define CA_NI_NI_DMA_RX_PKT_CNT	0xa9ec
/* 0x213c = 0xf2 then 0 back to back, 0x2140 = 0x169 then 0 (real unit, 2026-12-24) */
#undef CA_NI_L2TM_BM_PCNT_CLEARS
#define CA_NI_L2TM_BM_PCNT_CLEARS	1
#undef CA_NI_L3TE_CB_PORT_FREECNT_ACCESS
#define CA_NI_L3TE_CB_PORT_FREECNT_ACCESS	0x95a8
#undef CA_NI_L3TE_CB_PORT_FREECNT_DATA
#define CA_NI_L3TE_CB_PORT_FREECNT_DATA	0x95ac
#undef CA_NI_L3TE_CB_VOQ_BUFCNT_ACCESS
#define CA_NI_L3TE_CB_VOQ_BUFCNT_ACCESS	0x95c8
#undef CA_NI_L3TE_CB_VOQ_BUFCNT_DATA
#define CA_NI_L3TE_CB_VOQ_BUFCNT_DATA	0x95cc
#undef CA_NI_L3TE_CB_SP_BP_THRSH0
#define CA_NI_L3TE_CB_SP_BP_THRSH0	0x96b4
#undef CA_NI_L3TE_CB_VOQ_PROF_ACCESS
#define CA_NI_L3TE_CB_VOQ_PROF_ACCESS	0x95b0
#undef CA_NI_L3TE_CB_VOQ_PROF_DATA2
#define CA_NI_L3TE_CB_VOQ_PROF_DATA2	0x95b4
#undef CA_NI_L3TE_CB_VOQ_PROF_DATA1
#define CA_NI_L3TE_CB_VOQ_PROF_DATA1	0x95b8
#undef CA_NI_L3TE_CB_VOQ_PROF_DATA0
#define CA_NI_L3TE_CB_VOQ_PROF_DATA0	0x95bc
#undef CA_NI_L3TE_CB_VOQ_SEL_ACCESS
#define CA_NI_L3TE_CB_VOQ_SEL_ACCESS	0x95c0
#undef CA_NI_L3TE_CB_VOQ_SEL_DATA
#define CA_NI_L3TE_CB_VOQ_SEL_DATA	0x95c4
#undef CA_DMA_LSO_SRAM_TEST_CTRL1
#define CA_DMA_LSO_SRAM_TEST_CTRL1	0xc8
#undef CA_DMA_LSO_MISC_C0
#define CA_DMA_LSO_MISC_C0	0xcc
#undef CA_DMA_LSO_MISC_C4
#define CA_DMA_LSO_MISC_C4	CA_SOC_NONE
#undef CA_DMA_LSO_LSPID_MAP_ENTRIES
#define CA_DMA_LSO_LSPID_MAP_ENTRIES	0
#undef CA_NI_QM_CPU_EPP_CFG
#define CA_NI_QM_CPU_EPP_CFG(p)	(0x6558 + (p) * 4)
#undef CA_NI_QM_CPU_EPP_CT_CFG
#define CA_NI_QM_CPU_EPP_CT_CFG	0x6578
#undef CA_NI_QM_CPU_EPP_FIFO_PROF
#define CA_NI_QM_CPU_EPP_FIFO_PROF(n)	(0x657c + (n) * 4)
#undef CA_NI_QM_CPU_EPP_FIFO_CFG
#define CA_NI_QM_CPU_EPP_FIFO_CFG(p, q)	(0x65a4 + (p) * 0x20 + (q) * 4)
#undef CA_NI_QM_CPU_PUSH_PADDR
#define CA_NI_QM_CPU_PUSH_PADDR(p)	(0x636c + (p) * 8)
#undef CA_NI_QM_CPU_PUSH_READY
#define CA_NI_QM_CPU_PUSH_READY(p)	(0x6368 + (p) * 8)	/* 0x80000000 at all four, 0x6368..0x6380 (real unit, 2026-12-24) */
/* stock writes its push words back to back and never reads a ready word (G01 stock regs.log) */
#undef CA_NI_QM_PUSH_READY_GATED
#define CA_NI_QM_PUSH_READY_GATED	0
#undef CA_NI_QM_EQM_PA_REQ
#define CA_NI_QM_EQM_PA_REQ(eqid)	(0x6328 + (eqid) * 4)
#undef CA_NI_QM_EQM_INACTIVE_BID
#define CA_NI_QM_EQM_INACTIVE_BID(pe)	(0x6328 + (pe) * 4)
#define CA_NI_QM_EQM_INACTIVE_BID_EQ4	0x6338	/* stock get_inactive_bid_cntr(4): the CPU pool0 counter */
#undef CA_NI_QM_PHY_PORT_STS
#define CA_NI_QM_PHY_PORT_STS	0x6850
/* one enable byte per CPU port (stock aal_l3qm_enable_cpu_epp_interrupt); this driver drains port 0 only */
#undef CA_NI_QM_EPP64_INT_EN0_STOCK
#define CA_NI_QM_EPP64_INT_EN0_STOCK	0x000000FFu
#undef CA_NI_QM_ES_CTRL2
#define CA_NI_QM_ES_CTRL2	0x6968
#undef CA_NI_QM_ES_CTRL2_REAL
#define CA_NI_QM_ES_CTRL2_REAL	0x6968
#undef CA_NI_QM_EPP
#define CA_NI_QM_EPP	0x68f4
#undef CA_NI_QM_EPP_TX_EGR_EN
#define CA_NI_QM_EPP_TX_EGR_EN	0x68d8
#undef CA_NI_QM_EPP_CPU_EGR_EN
#define CA_NI_QM_EPP_CPU_EGR_EN	0x68c8
#undef CA_NI_QM_RX_STATUS0
#define CA_NI_QM_RX_STATUS0	0x659c
#undef CA_NI_QM_RX_STATUS1
#define CA_NI_QM_RX_STATUS1	0x65a0
#undef CA_NI_QM_RX_CNTR
#define CA_NI_QM_RX_CNTR	0x67d8
#undef CA_NI_QM_RMU0_RX_HDR_INFO0
#define CA_NI_QM_RMU0_RX_HDR_INFO0	0x67e0
#undef CA_NI_QM_TX_CNTR
#define CA_NI_QM_TX_CNTR	0x67e4
/* both 0x2c then 0 back to back (real unit, 2026-12-24) */
#undef CA_NI_QM_PCNT_CLEARS
#define CA_NI_QM_PCNT_CLEARS	1
#undef CA_NI_QM_RMU_FE_DROP
#define CA_NI_QM_RMU_FE_DROP	0x681c
#undef CA_NI_QM_RMU_NO_BUF_DROP
#define CA_NI_QM_RMU_NO_BUF_DROP	0x6818
#undef CA_NI_QM_RMU0_RX_PKT_CNTR_RE
#define CA_NI_QM_RMU0_RX_PKT_CNTR_RE	0x67d8
#undef CA_NI_QM_EQ13_BUF_USG
#define CA_NI_QM_EQ13_BUF_USG	0x695c
#undef CA_NI_NI_L3FE_RX_PKT_CNT
#define CA_NI_NI_L3FE_RX_PKT_CNT	0xa92c
#undef CA_NI_QM_HDM_WRITE_PROT
#define CA_NI_QM_HDM_WRITE_PROT	0x66d4
#undef CA_NI_QM_EQ_CFG_LOAD
#define CA_NI_QM_EQ_CFG_LOAD	0x63a8
#undef CA_NI_QM_DEST_PORT_EQ_CFG
#define CA_NI_QM_DEST_PORT_EQ_CFG(p)	(0x6148 + (p) * 4)
#undef CA_NI_QM_DEST_PORT_PKT_BUF_CFG
#define CA_NI_QM_DEST_PORT_PKT_BUF_CFG(p)	(0x61c8 + (p) * 4)
#undef CA_NI_QM_CFG0_EQ
#define CA_NI_QM_CFG0_EQ(e)	(0x61e8 + (e) * 0x14)
#undef CA_NI_QM_CFG1_EQ
#define CA_NI_QM_CFG1_EQ(e)	(0x61ec + (e) * 0x14)
#undef CA_NI_QM_CFG2_EQ
#define CA_NI_QM_CFG2_EQ(e)	(0x61f0 + (e) * 0x14)
#undef CA_NI_QM_CFG3_EQ
#define CA_NI_QM_CFG3_EQ(e)	(0x61f4 + (e) * 0x14)
#undef CA_NI_QM_CFG4_EQ
#define CA_NI_QM_CFG4_EQ(e)	(0x61f8 + (e) * 0x14)
#undef CA_NI_QM_VOQ_EN
#define CA_NI_QM_VOQ_EN(p)	(0x63c4 + (p) * 4)
#undef CA_NI_QM_RMU0_NO_BUF_DROP
#define CA_NI_QM_RMU0_NO_BUF_DROP	0x6818
#undef CA_NI_QM_RMU0_FE_DROP
#define CA_NI_QM_RMU0_FE_DROP	0x681c
#undef CA_NI_L2FE_ARB_PDPID_ACCESS
#define CA_NI_L2FE_ARB_PDPID_ACCESS	0x1654
#undef CA_NI_L2FE_ARB_PDPID_DATA
#define CA_NI_L2FE_ARB_PDPID_DATA	0x1658
#undef CA_NI_NIRX_L3FE_DEMUX0
#define CA_NI_NIRX_L3FE_DEMUX0	0xa1cc
#undef CA_NI_NIRX_L3FE_DEMUX1
#define CA_NI_NIRX_L3FE_DEMUX1	0xa1d0
#undef CA_NI_NIRX_L3FE_DEMUX2
#define CA_NI_NIRX_L3FE_DEMUX2	0xa1d4
#undef CA_NI_NIRX_L3FE_DEMUX2_VAL
#define CA_NI_NIRX_L3FE_DEMUX2_VAL	0x55555555u
#undef CA_NI_NIRX_L3FE_DEMUX3
#define CA_NI_NIRX_L3FE_DEMUX3	0xa1d8
#undef CA_NI_NIRX_L3FE_DEMUX4
#define CA_NI_NIRX_L3FE_DEMUX4	0xa1dc
#undef CA_NI_NIRX_L3FE_DEMUX4_VAL
#define CA_NI_NIRX_L3FE_DEMUX4_VAL	0xe2aa0000u
#undef CA_NI_NIRX_L3FE_DEMUX5
#define CA_NI_NIRX_L3FE_DEMUX5	0xa1e0
#undef CA_NI_NIRX_L3FE_DPQ_DEMUX_48_63
#define CA_NI_NIRX_L3FE_DPQ_DEMUX_48_63	0xa1e4
#undef CA_NI_NIRX_L3FE_DPQ_DEMUX_48_63_VAL
#define CA_NI_NIRX_L3FE_DPQ_DEMUX_48_63_VAL	0x55555555u
#undef CA_NI_NIRX_L3FE_DPQ_DEMUX_32_47
#define CA_NI_NIRX_L3FE_DPQ_DEMUX_32_47	0xa1e8
#undef CA_NI_NIRX_L3FE_DPQ_DEMUX_16_31
#define CA_NI_NIRX_L3FE_DPQ_DEMUX_16_31	0xa1ec
#undef CA_NI_NIRX_L3FE_DPQ_DEMUX_16_31_VAL
#define CA_NI_NIRX_L3FE_DPQ_DEMUX_16_31_VAL	0xe2aa0000u
#undef CA_NI_NIRX_L3FE_DPQ_DEMUX_0_15
#define CA_NI_NIRX_L3FE_DPQ_DEMUX_0_15	0xa1f0
#undef CA_NI_NIRX_L3FE_DEMUX_NORM0
#define CA_NI_NIRX_L3FE_DEMUX_NORM0	0xa210
#undef CA_NI_NIRX_L3FE_DEMUX_NORM1
#define CA_NI_NIRX_L3FE_DEMUX_NORM1	0xa214
#undef CA_NI_NIRX_L3FE_DEMUX_NORM2
#define CA_NI_NIRX_L3FE_DEMUX_NORM2	0xa218
#undef CA_NI_NIRX_L3FE_DEMUX_NORM3
#define CA_NI_NIRX_L3FE_DEMUX_NORM3	0xa21c
#undef CA_NI_NIRX_L3FE_DPQ0
#define CA_NI_NIRX_L3FE_DPQ0	0xa240
#undef CA_NI_NIRX_L3FE_DPQ1
#define CA_NI_NIRX_L3FE_DPQ1	0xa244
#undef CA_NI_NIRX_L3FE_DPQ2
#define CA_NI_NIRX_L3FE_DPQ2	0xa248
#undef CA_NI_NIRX_L3FE_DPQ3
#define CA_NI_NIRX_L3FE_DPQ3	0xa24c
#undef CA_NI_NI_L3QMRX_PORT_ORDER
#define CA_NI_NI_L3QMRX_PORT_ORDER	0xa1fc
#undef CA_NI_L2FE_ARB_ALLOW_MASK_COUNT
#define CA_NI_L2FE_ARB_ALLOW_MASK_COUNT	0
#undef CA_NI_L2FE_REDIR_LDPID_ACCESS
#define CA_NI_L2FE_REDIR_LDPID_ACCESS	0x1614
#undef CA_NI_L2FE_REDIR_LDPID_DATA
#define CA_NI_L2FE_REDIR_LDPID_DATA	0x1618
#undef CA_NI_L2FE_PDPID_MAP_ACCESS
#define CA_NI_L2FE_PDPID_MAP_ACCESS	0x1654
#undef CA_NI_L2FE_PDPID_MAP_DATA
#define CA_NI_L2FE_PDPID_MAP_DATA	0x1658
#undef CA_NI_RX_CPU_LDPID_HI
#define CA_NI_RX_CPU_LDPID_HI	CA_SOC_NONE	/* stock rows 0x11..0x17 not captured on this SoC */
#undef CA_NI_L2FE_ARB_PORT_DBUF_ACCESS
#define CA_NI_L2FE_ARB_PORT_DBUF_ACCESS	0x164c
#undef CA_NI_L2FE_ARB_PORT_DBUF_DATA
#define CA_NI_L2FE_ARB_PORT_DBUF_DATA	0x1650
#undef CA_NI_L2FE_ARB_PORT_DBUF_COUNT
#define CA_NI_L2FE_ARB_PORT_DBUF_COUNT	8
#undef CA_NI_L2FE_ARB_FLOW_DBUF_ACCESS
#define CA_NI_L2FE_ARB_FLOW_DBUF_ACCESS	0x1644
#undef CA_NI_L2FE_ARB_FLOW_DBUF_DATA
#define CA_NI_L2FE_ARB_FLOW_DBUF_DATA	0x1648
#undef CA_NI_L2FE_MC_FIB_ACCESS
#define CA_NI_L2FE_MC_FIB_ACCESS	0x1634
#undef CA_NI_L2FE_MC_FIB_DATA4
#define CA_NI_L2FE_MC_FIB_DATA4	CA_SOC_NONE
#undef CA_NI_L2FE_MC_FIB_DATA3
#define CA_NI_L2FE_MC_FIB_DATA3	CA_SOC_NONE
#undef CA_NI_L2FE_MC_FIB_DATA2
#define CA_NI_L2FE_MC_FIB_DATA2	0x1638
#undef CA_NI_L2FE_MC_FIB_DATA1
#define CA_NI_L2FE_MC_FIB_DATA1	0x163c
#undef CA_NI_L2FE_MC_FIB_DATA0
#define CA_NI_L2FE_MC_FIB_DATA0	0x1640
#undef CA_NI_L2FE_NKPOL_MAP_ACCESS
#define CA_NI_L2FE_NKPOL_MAP_ACCESS	0x1624
#undef CA_NI_L2FE_NKPOL_MAP_DATA
#define CA_NI_L2FE_NKPOL_MAP_DATA	0x1628
#undef CA_NI_L2FE_DSCP_TE_ACCESS
#define CA_NI_L2FE_DSCP_TE_ACCESS	0x162c
#undef CA_NI_L2FE_DSCP_TE_DATA
#define CA_NI_L2FE_DSCP_TE_DATA	0x1630
#undef CA_NI_NI_MCE_INDX_ACCESS
#define CA_NI_NI_MCE_INDX_ACCESS	0xaa64
#undef CA_NI_NI_MCE_INDX_DATA1
#define CA_NI_NI_MCE_INDX_DATA1	0xaa68
#undef CA_NI_NI_MCE_INDX_DATA0
#define CA_NI_NI_MCE_INDX_DATA0	0xaa6c
#undef CA_NI_L3FE_GLB_TCP_COS_MOD_2
#define CA_NI_L3FE_GLB_TCP_COS_MOD_2	0x3134
#undef CA_NI_L3FE_GLB_LDPID_REMAP_CTRL
#define CA_NI_L3FE_GLB_LDPID_REMAP_CTRL	0x313c
#undef CA_NI_L3FE_GLB_LDPID_REMAP_SMAC_PRO
#define CA_NI_L3FE_GLB_LDPID_REMAP_SMAC_PRO	0x3140
#undef CA_NI_L3FE_GLB_LDPID_REMAP_DMAC_PRO
#define CA_NI_L3FE_GLB_LDPID_REMAP_DMAC_PRO	0x3144
#undef CA_NI_L3FE_GLB_LDPID_REMAP_SIP_PRO
#define CA_NI_L3FE_GLB_LDPID_REMAP_SIP_PRO	0x3148
#undef CA_NI_L3FE_GLB_LDPID_REMAP_DIP_PRO
#define CA_NI_L3FE_GLB_LDPID_REMAP_DIP_PRO	0x314c
#undef CA_NI_L3FE_GLB_LDPID_REMAP_SPORT_PRO
#define CA_NI_L3FE_GLB_LDPID_REMAP_SPORT_PRO	0x3150
#undef CA_NI_L3FE_GLB_LDPID_REMAP_DPORT_PRO
#define CA_NI_L3FE_GLB_LDPID_REMAP_DPORT_PRO	0x3154
#undef CA_NI_QM_RX_EOP_DROP_CNTR
#define CA_NI_QM_RX_EOP_DROP_CNTR	0x6820
#undef CA_NI_QM_RX_LEN_ERR_CNTR
#define CA_NI_QM_RX_LEN_ERR_CNTR	0x6824
#undef CA_NI_QM_RX_L2TE_DROP_CNTR
#define CA_NI_QM_RX_L2TE_DROP_CNTR	0x6828
#undef CA_NI_QM_VOQ_STATUS
#define CA_NI_QM_VOQ_STATUS(n)	(0x6830 + (n) * 4)
#undef CA_NI_NI_RXMUX_FC_THR
#define CA_NI_NI_RXMUX_FC_THR(idx)	(0xa098 + (idx) * 4)
#undef CA_NI_NI_RXFIFO_THR_B0
#define CA_NI_NI_RXFIFO_THR_B0	0xa1ec
#undef CA_NI_NI_RXFIFO_THR_B0_VAL
#define CA_NI_NI_RXFIFO_THR_B0_VAL	0xe2aa0000u
#undef CA_NI_NI_RXFIFO_THR_B4
#define CA_NI_NI_RXFIFO_THR_B4	0xa1f0
#undef CA_NI_NI_RXFIFO_THR_B8
#define CA_NI_NI_RXFIFO_THR_B8	0xa1f4

/* the RTL8277C QM and L2TM CB blocks are other maps: stock G01 writes nothing above
 * 0x68f8 nor at 0x23b8..0x2750 / 0x25f4..0x260c, and the Elnath tables' writes there
 * end in an SError on the real unit */
/* port 6 has no RX/TX MAC block here: stock writes only its 0xa920 and our 0xa928/
 * 0xa934 writes end in an SError on the real unit */
#undef CA_NI_PORT_MAC_COUNT
#define CA_NI_PORT_MAC_COUNT	6
/* stock aal_ni_set_mac_address per port; the real unit holds the MAC byte on port 4, 0 on port 5 */
#undef CA_NI_MY_MAC_PORTS
#define CA_NI_MY_MAC_PORTS	0x1f

/* 0x2f04/0x2f08 are a performance monitor here (L2TE_PM_EVENT_CFG_0, L2TE_PM_STS), not a port map */
#undef CA_NI_UNDECODED_WORDS
#define CA_NI_UNDECODED_WORDS	CA_NI_L2TM_DQSCH_OUT_PORT_MAP, CA_NI_L2TM_DQSCH_OUT_CFG2
/* its stock deep-queue enable (0x2d0c, its write log) */
#undef CA_NI_L2TM_CB_CTRL_STOCK
#define CA_NI_L2TM_CB_CTRL_STOCK	0x80000000u
/* ..0x6974: each word of 0x6978..0x6ac8 aborts (real unit, 2026-12-24) */
#undef CA_NI_QM_BLOCK_WORDS
#define CA_NI_QM_BLOCK_WORDS	542

#undef CA_NI_STOCK_TABLES_ELNATH
#define CA_NI_STOCK_TABLES_ELNATH	0

/* EQ14, the deep queue's shared overflow: 10589 x 2048B from 0x09240000 to the last BID, the real unit's words */
#undef CA_NI_QM_EQM_TAIL_WORDS
#define CA_NI_QM_EQM_TAIL_WORDS	{ 0x6300, 0x09240001 }, { 0x6304, 0x295d16a3 }, { 0x6308, 0x0000ff05 }, \
	{ 0x630c, 0x00000010 }, { 0x6310, 0x00000000 }

/* the internal quad GE PHY (cortina-ni-gphy.c): ca-ne aal_internal_phy_init / aal_internal_phy_recovery */
#define CA_GPHY_GLB_RESET	BIT(26)		/* in CA_NI_GLB_BLOCK_RESET, pulsed: all four PHYs */
#define CA_GPHY_OCP_MII(reg)	(0xa400 + 2 * (reg))
#define CA_GPHY_OCP_STATE	0xa420		/* CA_NI_GPHY_LOCK_GATE's register */
#define  CA_GPHY_STATE_LAN_ON	0x3
#define CA_GPHY_OCP_A432	0xa432
#define  CA_GPHY_A432_BIT6	BIT(6)		/* cleared once the voltage microcode is in */

/* NI port 6 XFI: the QX window (reg 14), GLB 0x98 bit31, the MAC (ca-ne aal_sds_mode_set: XFI 10G, fiber 1G) */
#define CA_XFI_GLB_RESET_P6	BIT(31)		/* in CA_NI_GLB_BLOCK_RESET, pulsed */
#define CA_XFI_LSPID		6		/* the port's PLE source port */
#define CA_XFI_QX_CTRL		0x000		/* bit0: SerDes held while programmed */
#define CA_XFI_QX_CLK		0x004		/* [4:0]: 0x1f, 1 ms, then the mode's */
#define  CA_XFI_QX_CLK_10G	0x1a
#define  CA_XFI_QX_CLK_1G	0x04
#define CA_XFI_QX_MODE		0x008		/* [16:0]; 1G writes it and the 3 words after */
#define  CA_XFI_QX_MODE_10G	0x5cf4
#define  CA_XFI_QX_MODE_1G	0x4cf6
#define CA_XFI_QX_EN		0x018		/* bit1, 10G only (1G leaves it) */
#define CA_XFI_QX_SDS_CMD	0x04c		/* go | write | SerDes index */
#define CA_XFI_QX_SDS_DATA	0x050		/* the value to write; reads back itself, never the SerDes */
#define CA_XFI_QX_SDS_RDATA	0x054		/* the word a read command fetched */
#define CA_XFI_QX_CLK_STS	0x058
#define  CA_XFI_QX_CLK_READY	BIT(13)		/* SerDes clock: stock polls it 10 ms x 1501, then 400 ms before the MAC */
#define CA_XFI_SDS_WRITE	(BIT(31) | BIT(30))
#define CA_XFI_SDS_PRE		0x405		/* = 0x9f before the profile */
#define CA_XFI_SDS_POL		0x0c2		/* 10G mode: [13] RX invert, [14] TX invert */
#define  CA_XFI_SDS_POL_RX_INV	BIT(13)
#define  CA_XFI_SDS_POL_TX_INV	BIT(14)
#define CA_XFI_SDS_POL_1G	0x000		/* 1G mode: [9] RX invert, [8] TX invert */
#define  CA_XFI_SDS_POL_1G_RX_INV BIT(9)
#define  CA_XFI_SDS_POL_1G_TX_INV BIT(8)
#define CA_XFI_SDS_READ		BIT(31)
#define CA_XFI_QX_STS		0x034		/* IF_STATUS, the word stock reads for the link */
#define  CA_XFI_QX_STS_LINK	BIT(31)		/* link_ok */
#define CA_XFI_L2TM_ES_EN	BIT(6)		/* in CA_NI_L2TM_ES_CTRL */
#define CA_XFI_QM_ES_EN		BIT(14)		/* in CA_NI_QM_ES_CTRL */
#define CA_XFI_HV_HOLD		BIT(20)		/* in CA_NI_HV_CFG_A1B8 */
#define CA_XFI_MAC_CFG		0xb200		/* [15:14] reset pulse, [13] and [6:4] cleared */
#define CA_XFI_MAC_RX_CFG	0xb204
#define  CA_XFI_MAC_RX_PAUSE_TERM BIT(4)	/* a received pause frame stops TX */
#define CA_XFI_MAC_MODE		0xb208		/* [1:0] = 1: 10G; [5:4] = 3 stock's TX config */
#define  CA_XFI_MAC_MODE_TX	(BIT(5) | BIT(4))
#define  CA_XFI_MAC_MODE_PAUSE_REQ BIT(4)	/* the MAC sends pause when the queues ask */
#define CA_XFI_MAC_IPG		0xb20c		/* [12:8], [4:0] */
#define  CA_XFI_MAC_IPG_10G	0xc0e
#define  CA_XFI_MAC_IPG_1G	0xa0a
#define CA_XFI_MAC_FRAME_LEN	0xb230
#define  CA_XFI_MAC_FRAME_LEN_STOCK 0x2ee0
#define CA_XFI_MAC_FC		0xb240		/* flow control */
#define  CA_XFI_MAC_FC_STOCK	0xffff
#define CA_XFI_STATIC_LOW	GENMASK(23, 0)	/* port 6 static cfg below MAC byte 5: stock 0 */
#define CA_XFI_MIB_ACCESS	0xb270		/* GO | counter id, GO self-clears */
#define  CA_XFI_MIB_GO		BIT(31)
#define CA_XFI_MIB_DATA_HI	0xb274
#define CA_XFI_MIB_DATA_LO	0xb278
#define CA_XFI_MAC_PCS		0xb2a8		/* base, base|hold, base, run: 10G 0/0x3/0/0x2, 1G 0x8/0xb/0x8/0x9 (<<28) */
#define  CA_XFI_PCS_MASK	(BIT(31) | BIT(29) | BIT(28))
#define  CA_XFI_PCS_1G		BIT(31)
#define  CA_XFI_PCS_HOLD	(BIT(29) | BIT(28))
#define  CA_XFI_PCS_RUN_10G	BIT(29)
#define  CA_XFI_PCS_RUN_1G	BIT(28)

/* QM pools at stock's EQ ids (init_empty_buffer): CPU port n -> profile 4+n -> EQ4+n, deep queue -> EQ0/EQ1;
 * profiles, dest ports, EQ0 and EQ1 are the DT table cortina,qm-eq-map */
#undef CA_NI_RX_EQ_ID
#define CA_NI_RX_EQ_ID		4
#undef CA_NI_RX_EQ_ID2
#define CA_NI_RX_EQ_ID2		5
/* one push port per pool, as stock: EQ4 -> 0x636c, EQ5 -> 0x6374 (its regs.log) */
#undef CA_NI_RX_PUSH_PORT
#define CA_NI_RX_PUSH_PORT(eqid)	((u32)(eqid) - CA_NI_RX_EQ_ID)
#undef CA_NI_RX_PUSH_PORTS
#define CA_NI_RX_PUSH_PORTS	2
/* stock's EQ4/EQ5: enable-only, 768 pushed buffers each (its L3TE free count per CPU port); BIDs from 0x1100 up
 * belong to EQ0, EQ1 and EQ14; CFG2 0x586d = refill threshold (768 - 64) / 8, FBM id 6, 2048B */
#undef CA_NI_RX_PUSHED_POOL_BASE
#define CA_NI_RX_PUSHED_POOL_BASE(pa)	0
#undef CA_NI_RX_EQ_BID_START
#define CA_NI_RX_EQ_BID_START	0x0
#undef CA_NI_RX_EQ_TOTAL_BUF
#define CA_NI_RX_EQ_TOTAL_BUF	768
#undef CA_NI_RX_EQ2_BID_START
#define CA_NI_RX_EQ2_BID_START	0x300
#undef CA_NI_RX_EQ2_TOTAL_BUF
#define CA_NI_RX_EQ2_TOTAL_BUF	768
#undef CA_NI_QM_EQ13_CFG2
#define CA_NI_QM_EQ13_CFG2	0x5865u
#undef CA_NI_QM_EQ14_CFG2
#define CA_NI_QM_EQ14_CFG2	0x5865u
/* the page after EQ14's last buffer: 0x09400000 lies inside EQ14 on this SoC */
#undef CA_NI_RX_CPU_POOL_PHYS
#define CA_NI_RX_CPU_POOL_PHYS	0x0a6ef000u
static_assert(CA_NI_RX_CPU_POOL_PHYS >= 0x09240000u + 0x295d * 2048u, "the CPU pools lie inside EQ14");
/* stock gives all 8 CPU ports their rings: the whole of ne_cache_buffer */
#undef CA_NI_RX_RING_PORTS
#define CA_NI_RX_RING_PORTS	8
#undef CA_NI_RX_EQ12_ID
#define CA_NI_RX_EQ12_ID	0
/* the deep queue's buffers are in the capsram and in EQ14: none in the CPU's DRAM mapping */
#undef CA_NI_RX_EQ12_TOTAL_BUF
#define CA_NI_RX_EQ12_TOTAL_BUF	0
#undef CA_NI_RX_DQ_DRAM_SIZE
#define CA_NI_RX_DQ_DRAM_SIZE	0u
#undef CA_NI_RX_EQ14_BID_START
#undef CA_NI_RX_EQ14_TOTAL_BUF
#undef CA_NI_QM_CFG2_2K_IDX
#define CA_NI_QM_CFG2_2K_IDX	5	/* get_buffer_size_index: 0x80 -> 1 .. 0x800 -> 5 */

/* the QM no-buffer monitor's counters (stock __l3_te_pm_counter_access, aal_puc_port_voq_map_get) */
#undef CA_NI_L3TE_PM_ACCESS
#define CA_NI_L3TE_PM_ACCESS	0x973c
#undef CA_NI_L3TE_PM_DATA0
#define CA_NI_L3TE_PM_DATA0	0x9760
#undef CA_NI_L3TE_PM_DATA1
#define CA_NI_L3TE_PM_DATA1	0x975c
#undef CA_PON_PUC_VOQ_MAP_ACCESS
#define CA_PON_PUC_VOQ_MAP_ACCESS	0x8000

/* words only cortina,ne-stock writes here: the same values as that table (real stock unit, 2026-12-17) */
#undef CA_NI_L3FE_GLB_CFG_VAL
#define CA_NI_L3FE_GLB_CFG_VAL	0x80020000u
#undef CA_NI_QM_EPP64_INT_EN2_STOCK
#define CA_NI_QM_EPP64_INT_EN2_STOCK	0x000000f0u	/* EQ refill enables, EQ4..EQ7; no handler of ours */

/* The mirror engine (MIRE): CA_MIRE_SESSIONS, each a rule and an action word */
#define CA_MIRE_RULE(s)		(0x1f04 + 4 * (s))
#define  CA_MIRE_LDPID		GENMASK(15, 10)	/* the port it leaves by, CA_MIRE_BY_LDPID */
#define  CA_MIRE_LSPID		GENMASK(21, 16)	/* the port it came by, CA_MIRE_BY_LSPID */
#define  CA_MIRE_MODE		GENMASK(24, 22)	/* 0: the session is off */
#define  CA_MIRE_BY_LSPID	1
#define  CA_MIRE_BY_LDPID	2
#define CA_MIRE_ACT(s)		(0x1f14 + 4 * (s))
#define  CA_MIRE_TO_LDPID	GENMASK(15, 10)
#define CA_MIRE_SESSIONS	4

/* storm control (cortina-ni-te.c), stock's dal l2_flood_set: a port's ILPB group and the frame's class pick, in the
 * NON_KNOWN_POL_MAP row group << 2 | class, one of 16 packet-type policers (15: none) */
#define CA_NI_L2FE_ILPB_D3_POL_GRP	GENMASK(17, 15)
#define CA_NI_L2FE_NKPOL_UNKNOWN_UC	1
#define CA_NI_L2FE_NKPOL_BROADCAST	3
#define CA_NI_L2FE_NKPOL_ID		GENMASK(3, 0)
#define CA_TE_PKT_POLICERS	16
#define CA_TE_PKT_NONE		15
#define CA_TE_PKT_CFG(i)	(0x2500 + 4 * (i))	/* CA_TE_POL_CFG's fields */
#define CA_TE_PKT_ACCESS	0x2540			/* CA_TE_POL_ACCESS's words */

/* the socket rate limits (cortina-ni-te.c): L2TE port policer (ingress) and port shaper (egress), stock's
 * aal_l2_te_policer_port_cfg_set/_profile_set and aal_l2_te_shaper_port_tbc_set */
#define CA_TE_POL_CFG(p)	(0x255c + 4 * (p))
#define  CA_TE_POL_MODE		GENMASK(2, 0)
#define  CA_TE_POL_PPS		BIT(4)	/* the rate is packets/s */
#define  CA_TE_POL_OVERHEAD	GENMASK(10, 6)	/* bytes added to each frame's length */
#define CA_TE_POL_ACCESS	0x259c		/* data w0 0x25a8, w1 0x25a4, w2 0x25a0 */
#define  CA_TE_POL_PBS		GENMASK(11, 0)	/* in w2 */
#define CA_TE_SHP_ACCESS	0x2718		/* data w0 0x2720, w1 0x271c */
#define  CA_TE_SHP_MODE		GENMASK(7, 6)	/* in w1 */
#define  CA_TE_SHP_OWN		GENMASK(8, 0)	/* w1: burst high bits, mode, packet mode (0); the rest kept */
#define CA_TE_FRAC		GENMASK(9, 0)	/* w0: kbps % 1000 */
#define CA_TE_INT		GENMASK(25, 10)	/* w0: Mbps */
#define CA_TE_BURST_LO		GENMASK(31, 26)	/* w0: burst [5:0] */
#define CA_TE_BURST_HI		GENMASK(5, 0)	/* w1: burst [11:6] */
#define CA_TE_PIR_FRAC		GENMASK(15, 6)	/* policer w1 */
#define CA_TE_PIR_INT		GENMASK(31, 16)
#define CA_TE_RATE_OFF		0x1f3ffff	/* kbps: unlimited, stock's removal rate */
#define CA_TE_BURST_OFF		0x40
#define CA_TE_MODE_OFF		0
#define CA_TE_MODE_ON		2

#endif /* _CORTINA_NI_REGS_RTL8277C_H */
