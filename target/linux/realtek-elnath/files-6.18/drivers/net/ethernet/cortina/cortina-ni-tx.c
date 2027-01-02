// SPDX-License-Identifier: GPL-2.0
/* TIER: FAMILY */
/* Cortina-Access NI Ethernet driver for the Realtek RTL9607F ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 1. */

#include <linux/bitfield.h>
#include "cortina_ni_tx_logic.h"	/* hoisted logic */
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/if_arp.h>
#include <linux/if_vlan.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/eth_netdev_contract.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/of_net.h>
#include <linux/phy.h>
#include <linux/seq_file.h>
#include <linux/skbuff.h>
#include <linux/onu_rx_control.h>
#include <net/arp.h>
#include <net/net_namespace.h>

#include "cortina-access.h"	/* the ONE indirect transaction */
#include "cortina-ni.h"
#include "eth_init_table.h"	/* eth_reg_ops_dt(): stock's DMA-LSO state from DT */
#include "gpon_hwaddr.h"	/* the ONE station-address ladder (drivers/net/gpon) */

/* Fallback / revert destination for the eth0 LAN TX path, and ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 2. */
#define CA_NI_TX_PORT		3
#define CA_NI_TX_COS		0
#define CA_NI_TX_TXQ		0

#define CA_NI_RECLAIM_INTERVAL	msecs_to_jiffies(10)

#if IS_ENABLED(CONFIG_CORTINA_DEBUG)
static bool tx_debug;
module_param(tx_debug, bool, 0644);
MODULE_PARM_DESC(tx_debug, "dump the first transmitted frames/descriptors");
#else
static const bool tx_debug;	/* CONFIG_CORTINA_DEBUG off: dead code */
#endif

/* ★ 2026-07-23 host-free HW-forward test knob: when >= 0, ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 3. */
static int force_dest_ldpid = -1;
module_param(force_dest_ldpid, int, 0644);
MODULE_PARM_DESC(force_dest_ldpid, "override direct-TX DEST ldpid for the HW-forward loopback test (-1=off)");

/* CPU -> LAN egress port selection A CPU-originated frame ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 4. */
static int lan_tx_mode = CA_NI_LAN_TX_LEARN;
module_param(lan_tx_mode, int, 0644);
MODULE_PARM_DESC(lan_tx_mode,
	"CPU->LAN egress port: 0=fixed CA_NI_TX_PORT (pre-multi-port behaviour), 1=flood every frame to all linked LAN ports (bring-up/bisect only, 4x TX cost), 2=per-DA learned port with flood fallback (default)");

/* one bucket, published atomically: {mac[47:0], port[50:48], valid[51]} --
 * the entry codec and the bucket hash live in cortina_ni_tx_logic.c; only
 * the table (and hence its size) is the shell's */
#define CA_NI_LAN_FDB_SIZE	ARRAY_SIZE(((struct cortina_ni_tx *)0)->lan_fdb)

/* Bind @sa to the RJ45 it arrived on. @lspid is HEADER_A.lspid
 * dev/MEASURED-cortina-ni-tx.c.md sec 5. */
void cortina_ni_lan_tx_learn(struct cortina_ni *ni, const u8 *sa, u32 lspid)
{
	struct cortina_ni_tx *tx = ni->tx;
	unsigned int b;
	u64 ent;

	if (!tx || lan_tx_mode != CA_NI_LAN_TX_LEARN)
		return;
	if (lspid >= CA_NI_LAN_PORT_COUNT ||
	    !(READ_ONCE(tx->lan_link) & BIT(lspid)))
		return;
	if (is_multicast_ether_addr(sa) || is_zero_ether_addr(sa))
		return;

	ent = ca_ni_lan_fdb_ent(ca_ni_mac_key(sa), lspid);
	b = ca_ni_mac_bucket(sa, CA_NI_LAN_FDB_SIZE - 1);
	if (READ_ONCE(tx->lan_fdb[b]) == ent)
		return;			/* unchanged - the common case */
	WRITE_ONCE(tx->lan_fdb[b], ent);
	tx->lan_learn++;
}

/* Publish the set of RJ45s with a PHY link. A change flushes ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 30. */
bool cortina_ni_lan_tx_link_set(struct cortina_ni *ni, u32 link)
{
	struct cortina_ni_tx *tx = ni->tx;
	unsigned int i;

	if (!tx || READ_ONCE(tx->lan_link) == link)
		return false;
	dev_info(ni->dev, "lan_tx: LAN link set 0x%x -> 0x%x, flushing DA bindings\n",
		 READ_ONCE(tx->lan_link), link);
	WRITE_ONCE(tx->lan_link, link);
	for (i = 0; i < CA_NI_LAN_FDB_SIZE; i++)
		WRITE_ONCE(tx->lan_fdb[i], 0);
	tx->lan_flush++;
	cortina_ni_ipmr_kick();
	return true;
}

/* The egress port set for one frame, as a port bitmap (never empty).  The
 * DECISION is cortina_ni_lan_tx_pick() in cortina_ni_tx_logic.c; this shell
 * wrapper feeds it the live state (module params, link bitmap, the DA's FDB
 * bucket) and turns its outcome flags into the counters and the WARN. */
static u32 ca_ni_lan_tx_ports(struct cortina_ni_tx *tx, const u8 *da)
{
	struct ca_ni_lan_tx_pick pick;
	u64 key = ca_ni_mac_key(da);

	cortina_ni_lan_tx_pick(force_dest_ldpid, lan_tx_mode,
			       READ_ONCE(tx->lan_link), CA_NI_TX_PORT,
			       is_multicast_ether_addr(da),
			       READ_ONCE(tx->lan_fdb[ca_ni_mac_bucket(da,
						CA_NI_LAN_FDB_SIZE - 1)]),
			       key, &pick);
	if (pick.force_oor)
		WARN_ONCE(1, "force_dest_ldpid=%d out of range 0..%d, ignored\n",
			  force_dest_ldpid, CA_NI_TX_DEST_LDPID_COUNT - 1);
	if (pick.hit)
		tx->lan_hit++;
	if (pick.flood)
		tx->lan_flood++;
	return pick.ports;
}

/* The bootarg rung. Spelling for a board declaration is `cortina_ni.mac=<addr>`
 * (KBUILD_MODNAME of the cortina_ni-y composite); a wrong module prefix is
 * ignored in silence. Never spell an address here or in a DTS: it is per-unit.
 */
static char *mac_param;
module_param_named(mac, mac_param, charp, 0444);
MODULE_PARM_DESC(mac,
	"the board's own MAC, handed in at boot (xx:xx:xx:xx:xx:xx). Empty = "
	"fall back to DT/nvmem, then a random locally-administered one");

static inline void __iomem *ni_base(struct cortina_ni *ni)
{
	return ni->win[CA_NI_WIN_NI];
}

static inline void __iomem *dma_base(struct cortina_ni *ni)
{
	return ni->win[CA_NI_WIN_DMA];
}

static inline void ni_rmw(struct cortina_ni *ni, u32 off, u32 clr, u32 set)
{
	writel((readl(ni_base(ni) + off) & ~clr) | set, ni_base(ni) + off);
}

static inline void dma_rmw(struct cortina_ni *ni, u32 off, u32 clr, u32 set)
{
	writel((readl(dma_base(ni) + off) & ~clr) | set, dma_base(ni) + off);
}

/* Mandatory HW init (the stock aal_ni_init/l2_qm/l2_tm subset)
 * dev/MEASURED-cortina-ni-tx.c.md sec 6. */
static void cortina_ni_tx_reset_intf(struct cortina_ni *ni)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout(ni_base(ni) + CA_NI_HV_INIT_DONE, val,
				 val & CA_NI_HV_INIT_DONE_NI,
				 CA_NI_TX_POLL_US, CA_NI_TX_POLL_TIMEOUT_US);
	if (ret)
		dev_warn(ni->dev, "NI init-done not set (0x%08x), continuing\n",
			 val);

	writel(0, ni_base(ni) + CA_NI_HV_INTF_RST);
	val = readl(ni_base(ni) + CA_NI_HV_INTF_RST);	/* stock reads back */
	if (val)
		dev_warn(ni->dev, "INTF_RST readback 0x%08x != 0\n", val);
}

static int cortina_ni_tx_lspid_map_init(struct cortina_ni *ni)
{
	int i, ret;
	u32 val;

	for (i = 0; i < CA_DMA_LSO_LSPID_MAP_ENTRIES; i++) {
		struct ca_ni_lspid_row row = cortina_ni_tx_lspid_row(i);

		writel(row.data1, dma_base(ni) + CA_DMA_LSO_LSPID_MAP_DATA1);
		writel(row.data0, dma_base(ni) + CA_DMA_LSO_LSPID_MAP_DATA0);
		ret = ca_ni_access_go(dma_base(ni) +
				      CA_DMA_LSO_LSPID_MAP_ACCESS,
				      CA_DMA_LSO_BD_ACCESS_GO |
				      CA_DMA_LSO_BD_ACCESS_WRITE |
				      FIELD_PREP(CA_DMA_LSO_LSPID_MAP_IDX, i),
				      &val);
		if (ret) {
			dev_err(ni->dev, "lspid map[%d] write timed out\n", i);
			return ret;
		}
	}
	return 0;
}

/* 07f-only: AXI reorder slots for the DMA-LSO read path */
static void cortina_ni_tx_reo_init(struct cortina_ni *ni)
{
	void __iomem *reo = ni->win[CA_NI_WIN_AXI_REO];
	int i;

	if (!reo) {
		dev_warn(ni->dev, "axi-reo window unmapped, skipping reorder cfg\n");
		return;
	}
	for (i = 0; i < CA_AXI_REO_SLOT_COUNT; i++)
		writel(CA_AXI_REO_SLOT_VAL, reo + CA_AXI_REO_SLOT(i));
}

/* Global TX-engine enable - the "silent stall" block: without ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 31. */
static int cortina_ni_tx_engine_init(struct cortina_ni *ni)
{
	void __iomem *dma = dma_base(ni);
	int i, ret;

	if (ni->dma_stock) {	/* stock's DMA-LSO state came from DT: the REO slots and LSPID map stay ours */
		cortina_ni_tx_reo_init(ni);
		return cortina_ni_tx_lspid_map_init(ni);
	}

	/* non-ACE mode: clear the SRAM-test byte (stock companion of the
	 * DATA1 addr[39:32]=0 ring programming) */
	dma_rmw(ni, CA_DMA_LSO_SRAM_TEST_CTRL1, 0xff, 0);

	/* enable all 8 TX queues of every DMA-LSO VP (stock does all 12) */
	for (i = 0; i < CA_DMA_LSO_VP_COUNT; i++)
		writel(CA_DMA_LSO_VP_TXQ_ALL_EN,
		       dma + CA_DMA_LSO_VP_CONTROL(i));

	/* AXI master: outstanding transactions + cacheline transfers */
	writel(readl(dma + CA_DMA_AXIM2_CONFIG) | CA_DMA_AXIM2_CONFIG_BITS,
	       dma + CA_DMA_AXIM2_CONFIG);

	/* ★ 2026-07-15: NON-coherent read attributes for all VPs. ...
	 * dev/MEASURED-cortina-ni-tx.c.md sec 7. */
	writel(CA_DMA_LSO_AXI_USER_SEL0_VAL, dma + CA_DMA_LSO_AXI_USER_SEL0);
	for (i = 0; i < 4; i++)
		writel(CA_DMA_LSO_AXI_USER_PAT_NOCOH,
		       dma + CA_DMA_LSO_AXI_USER_PAT0 + i * 4);

	/* scheduler/shaper global TX enable */
	writel(readl(dma + CA_DMA_SS_CTRL) | CA_DMA_SS_CTRL_TX_EN,
	       dma + CA_DMA_SS_CTRL);

	/* TX DMA enable, burst 64x64bit, HW pad of short frames */
	writel(CA_DMA_LSO_CTRL_VAL, dma + CA_DMA_LSO_CTRL);
	readl(dma + CA_DMA_LSO_CTRL);		/* stock reads back */

	cortina_ni_tx_reo_init(ni);

	/* 07f-only trio written unconditionally by stock TX init */
	writel(CA_DMA_LSO_MISC_C0_VAL, dma + CA_DMA_LSO_MISC_C0);
	writel(CA_DMA_LSO_VLAN_TAG_TYPE0_VAL, dma + CA_DMA_LSO_VLAN_TAG_TYPE0);
	if (ca_soc_has(CA_DMA_LSO_MISC_C4))
		writel(CA_DMA_LSO_MISC_C4_VAL, dma + CA_DMA_LSO_MISC_C4);

	ret = cortina_ni_tx_lspid_map_init(ni);
	if (ret)
		return ret;

	/* stock's final LSO_CTRL state: keep the source LSPID from the map
	 * table, HW-pad via AFT below instead of lso_padding (0x2d -> 0x1d) */
	dma_rmw(ni, CA_DMA_LSO_CTRL, CA_DMA_LSO_CTRL_PAD_EN,
		CA_DMA_LSO_CTRL_LSPID_KEEP);

	/* HW short-frame pad to 64 bytes */
	dma_rmw(ni, CA_DMA_AFT_CTRL, CA_DMA_AFT_PAD_SIZE,
		CA_DMA_AFT_PAD_EN |
		FIELD_PREP(CA_DMA_AFT_PAD_SIZE, CA_DMA_AFT_PAD_SIZE_VAL));

	/* FE-bypass enable per VP - reset default is 0 = frames routed into
	 * the (uninitialized) forwarding engine and dropped */
	for (i = 0; i < CA_DMA_LSO_VP_COUNT; i++)
		dma_rmw(ni, CA_DMA_LSO_VP_HDRA_CFG(i),
			CA_DMA_LSO_HDRA_LDPID, CA_DMA_LSO_HDRA_FEBYPASS);

	return 0;
}

/* program one VP/TXQ descriptor-ring base+depth via the indirect window
 * (stock aal_ni_set_dma_lso_base_depth_addr) */
static int cortina_ni_tx_ring_program(struct cortina_ni *ni, u8 vp, u8 txq,
				      dma_addr_t base)
{
	void __iomem *dma = dma_base(ni);
	u32 val;
	int ret;

	if (WARN_ON(upper_32_bits(base) || (base & 0xf)))
		return -EINVAL;

	writel((lower_32_bits(base) & ~0xf) |
	       FIELD_PREP(CA_DMA_LSO_BD_DATA0_DEPTH, CA_NI_TX_RING_DEPTH),
	       dma + CA_DMA_LSO_VP_BD_DATA0(vp));
	/* addr[39:32] = 0: ring sits below 4 GB, and stock writes 0 here
	 * (its "2" branch is the disabled dma_lso_ace_test path) */
	writel(0, dma + CA_DMA_LSO_VP_BD_DATA1(vp));
	ret = ca_ni_access_go(dma + CA_DMA_LSO_VP_BD_ACCESS(vp),
			      CA_DMA_LSO_BD_ACCESS_GO |
			      CA_DMA_LSO_BD_ACCESS_WRITE |
			      FIELD_PREP(CA_DMA_LSO_BD_ACCESS_TXQ, txq),
			      &val);
	if (ret)
		dev_err(ni->dev, "VP%u txq%u ring program timed out\n",
			vp, txq);
	return ret;
}

/* program the ring and adopt whatever pointer state the HW is in (0 after reset) */
static int cortina_ni_tx_ring_start(struct cortina_ni *ni, struct cortina_ni_txq *q)
{
	u32 wptr, rptr;
	int ret;

	ret = cortina_ni_tx_ring_program(ni, q->vp, CA_NI_TX_TXQ, q->desc_dma);
	if (ret)
		return ret;
	wptr = readl(dma_base(ni) + CA_DMA_LSO_VP_TXQ_WPTR(q->vp, CA_NI_TX_TXQ)) & CA_DMA_LSO_PTR_MASK;
	rptr = readl(dma_base(ni) + CA_DMA_LSO_VP_TXQ_RPTR(q->vp, CA_NI_TX_TXQ)) & CA_DMA_LSO_PTR_MASK;
	if (wptr >= CA_NI_TX_RING_SIZE || rptr >= CA_NI_TX_RING_SIZE || wptr != rptr)
		dev_warn(ni->dev, "VP%u txq0 pointers not idle (w=%u r=%u)\n", q->vp, wptr, rptr);
	q->wptr = wptr % CA_NI_TX_RING_SIZE;
	q->finished = rptr % CA_NI_TX_RING_SIZE;
	return 0;
}

static int cortina_ni_tx_rings_init(struct cortina_ni *ni)
{
	struct cortina_ni_tx *tx = ni->tx;
	int i, ret;

	for (i = 0; i < CA_NI_TX_NUM_VPS; i++) {
		struct cortina_ni_txq *q = &tx->txq[i];

		q->vp = CA_NI_TX_VP_BASE + i;
		spin_lock_init(&q->lock);

		q->desc = dmam_alloc_coherent(ni->dev,
					      CA_NI_TX_RING_SIZE *
					      CA_NI_TX_DESC_WORDS * 4,
					      &q->desc_dma, GFP_KERNEL);
		if (!q->desc)
			return -ENOMEM;

		ret = cortina_ni_tx_ring_start(ni, q);
		if (ret)
			return ret;

		dev_info(ni->dev, "VP%u txq0 ring @%pad (%u desc)\n",
			 q->vp, &q->desc_dma, CA_NI_TX_RING_SIZE);
	}
	return 0;
}

/* QM buffer manager (stock aal_l2_qm_init values) - without buffers the
 * egress enqueue fails silently */
static void cortina_ni_tx_qm_init(struct cortina_ni *ni)
{
	/* EQ0 disabled/empty; EQ1 enabled, 4K x 64B pool + port private */
	ni_rmw(ni, CA_NI_L2TM_QM_EQ_CFG,
	       CA_NI_L2TM_EQ0_EN | CA_NI_L2TM_EQ0_BUFNUM |
	       CA_NI_L2TM_EQ0_PRVT | CA_NI_L2TM_EQ1_BUFNUM |
	       CA_NI_L2TM_EQ1_PRVT,
	       CA_NI_L2TM_EQ1_EN |
	       FIELD_PREP(CA_NI_L2TM_EQ1_BUFNUM, CA_NI_QM_EQ1_BUFNUM_VAL) |
	       FIELD_PREP(CA_NI_L2TM_EQ1_PRVT, CA_NI_QM_PORT_PRVT_BUFF_NUM));

	/* port-private buffer profile 0 (all ports select it by default) */
	ni_rmw(ni, CA_NI_L2TM_QM_PORT_PRVT_PROF0, 0x7fff,
	       CA_NI_QM_PORT_PRVT_BUFF_NUM);

	/* global buffer thresholds: drop on, no FE back-pressure */
	ni_rmw(ni, CA_NI_L2TM_QM_GLOB_BUF_CFG,
	       CA_NI_L2TM_BUF_NODROP | CA_NI_L2TM_BUF_NONCONG |
	       CA_NI_L2TM_BUF_FE_BP_EN,
	       CA_NI_L2TM_BUF_DROP_EN |
	       FIELD_PREP(CA_NI_L2TM_BUF_NODROP, CA_NI_QM_NODROP_THRESHOLD) |
	       FIELD_PREP(CA_NI_L2TM_BUF_NONCONG,
			  CA_NI_QM_NONCONG_THRESHOLD));
}

/* TM egress scheduler (stock aal_l2_tm_init): global + per-port + per-VOQ
 * enables - the "one-line block enable" whose omission silently stalls TX */
static void cortina_ni_tx_tm_init(struct cortina_ni *ni)
{
	int i;

	ni_rmw(ni, CA_NI_L2TM_ES_CTRL, 0,
	       CA_NI_L2TM_ES_TX_EN | CA_NI_L2TM_ES_PORT_EN_ALL);

	for (i = 0; i < CA_NI_L2TM_ES_SCH_INSTANCES; i++)
		ni_rmw(ni, CA_NI_L2TM_ES_SCH_CFG(i), 0,
		       CA_NI_L2TM_ES_VOQ_EN_ALL);
}

/* LAN port MACs: TX on for EVERY RJ45 (RX is armed by the ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 8. */
static void cortina_ni_tx_port_mac_init(struct cortina_ni *ni)
{
	unsigned int p;

	/* connect the port MAC to the internal quad-GPHY over GMII ...
	 * dev/MEASURED-cortina-ni-tx.c.md sec 32. */
	for (p = 0; p < CA_NI_LAN_PORT_COUNT; p++) {
		ni_rmw(ni, CA_NI_PORT_STATIC_CFG(p),
		       CA_NI_PORT_STATIC_INT_CFG | CA_NI_PORT_STATIC_PHY_MODE |
		       CA_NI_PORT_STATIC_LPBK_MODE, 0);

		ni_rmw(ni, CA_NI_PORT_GLB_CFG(p),
		       CA_NI_PORT_GLB_PWR_DWN_TX, 0);

		ni_rmw(ni, CA_NI_PORT_TXMAC_CFG(p),
		       CA_NI_PORT_TXMAC_TX_DRAIN,
		       CA_NI_PORT_TXMAC_TX_EN | CA_NI_PORT_TXMAC_CRC_CALC_EN);
	}

	/* MAC autosync OFF (=0), matching U-Boot's PROVEN-working ...
	 * dev/MEASURED-cortina-ni-tx.c.md sec 9. */
	ni_rmw(ni, CA_NI_HV_MAC_AUTOSYNC,
	       CA_NI_HV_AUTOSYNC_FC_ALL, CA_NI_HV_AUTOSYNC_STS_ALL);
}

/* L2FE ARB ldpid->pdpid map: route the "9th queue" ldpids ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 10. */
static int cortina_ni_arb_map_one(struct cortina_ni *ni, u32 idx, u32 pdpid)
{
	void __iomem *ni_r = ni_base(ni);
	u32 val;
	int ret;

	writel(pdpid, ni_r + CA_NI_L2FE_ARB_PDPID_DATA);
	ret = ca_ni_access_go(ni_r + CA_NI_L2FE_ARB_PDPID_ACCESS,
			      CA_DMA_LSO_BD_ACCESS_GO |
			      CA_DMA_LSO_BD_ACCESS_WRITE | idx, &val);
	if (ret)
		dev_warn(ni->dev, "ARB map[0x%02x] timed out\n", idx);
	return ret;
}

/* Write ARB entry @idx with the pdpid the vendor map semantics dictate
 * (cortina_ni_arb_pdpid() in cortina_ni_tx_logic.c is the one home for
 * those semantics; the two walkers below keep the write ORDER only). */
static int ca_ni_arb_map_auto(struct cortina_ni *ni, u32 idx)
{
	int pdpid = cortina_ni_arb_pdpid(idx);

	/* every idx the walkers visit is inside the classified map; -1 here
	 * is a walker/classifier disagreement, never a value to write */
	if (WARN_ON_ONCE(pdpid < 0))
		return -EINVAL;
	return cortina_ni_arb_map_one(ni, idx, pdpid);
}

/* ★ Physical LAN NI ports 0-6: identity ldpid->pdpid so an ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 11. */
static void cortina_ni_arb_lan_map_init(struct cortina_ni *ni)
{
	u32 my_mac, ldpid;

	for (my_mac = 0; my_mac <= 1; my_mac++) {
		for (ldpid = 0; ldpid <= 6; ldpid++) {
			if (ca_ni_arb_map_auto(ni,
					cortina_ni_arb_idx(my_mac, 0, ldpid)))
				return;
			if (ca_ni_arb_map_auto(ni,
					cortina_ni_arb_idx(my_mac, 1, ldpid)))
				return;
		}
		if (ca_ni_arb_map_auto(ni, cortina_ni_arb_idx(my_mac, 0, 7)))
			return;
		if (ca_ni_arb_map_auto(ni, cortina_ni_arb_idx(my_mac, 1, 7)))
			return;
	}
	dev_info(ni->dev,
		 "L2FE ARB: LAN ldpids 0x00-0x06 -> identity pdpid (eth0 egress)\n");
}

static void cortina_ni_arb_oam_map_init(struct cortina_ni *ni)
{
	u32 my_mac, dbuf, ldpid;

	for (my_mac = 0; my_mac <= 1; my_mac++) {
		for (dbuf = 0; dbuf <= 1; dbuf++) {
			/* 9th-queue (control-frame inject) -> OAM engine */
			for (ldpid = CA_NI_LDPID_9QUEUE_LO;
			     ldpid <= CA_NI_LDPID_9QUEUE_HI; ldpid++) {
				if (ca_ni_arb_map_auto(ni,
						cortina_ni_arb_idx(my_mac,
								   dbuf,
								   ldpid)))
					return;
			}
			/* CPU_MQ / LLID-GEM-index (US PON DATA inject) -> QM
			 * (vendor aal_port.c global init maps all of
			 * 0x20..0x3f, both dbuf + my_mac, to PPORT_QM) */
			for (ldpid = CA_NI_LDPID_CPU_MQ_LO;
			     ldpid <= CA_NI_LDPID_CPU_MQ_HI; ldpid++) {
				if (ca_ni_arb_map_auto(ni,
						cortina_ni_arb_idx(my_mac,
								   dbuf,
								   ldpid)))
					return;
			}
		}
	}
	dev_info(ni->dev,
		 "L2FE ARB: ldpids 0x08-0x0f -> PON-OAM, 0x20-0x3f -> QM\n");
}

static int cortina_ni_tx_hw_init(struct cortina_ni *ni)
{
	int ret;

	/* ★ DIAGNOSTIC: deassert the internal digital-PHY resets EARLY (before any
	 * GPHY/MAC init) - stock's dphy_rst (GLB+0xa0) = 0x10000000, ours boots
	 * 0x50302340 (sub-blocks held in reset).  Release-late (link_up) didn't
	 * revive it, so try release-then-init order: release here, before init. */
	if (ca_soc_has(CA_NI_GLB_EARLY_RELEASE_VAL)) {
		dev_info(ni->dev, "early block_reset 0x%08x -> 0x%08x (other owners' bits 0x%08x kept)\n",
			 readl(ni->win[CA_NI_WIN_GLB] + CA_NI_GLB_BLOCK_RESET), CA_NI_GLB_EARLY_RELEASE_VAL,
			 ni->glb_rst.others);
		syscon_shared_write_bits(&ni->glb_rst, U32_MAX, CA_NI_GLB_EARLY_RELEASE_VAL);
	}

	/* stock aal_ni_init order: reset -> NI globals -> TX-DMA engine */
	cortina_ni_tx_reset_intf(ni);

	/* unconditional stock globals (unknown names, exact stock values) */
	ni_rmw(ni, CA_NI_HV_CFG_A420, CA_NI_HV_CFG_A420_FIELD,
	       FIELD_PREP(CA_NI_HV_CFG_A420_FIELD, CA_NI_HV_CFG_A420_VAL));
	ni_rmw(ni, CA_NI_HV_CFG_A1B8, CA_NI_HV_CFG_A1B8_FIELD,
	       FIELD_PREP(CA_NI_HV_CFG_A1B8_FIELD, CA_NI_HV_CFG_A1B8_VAL));
	ni_rmw(ni, CA_NI_HV_CFG_AAF0, CA_NI_HV_CFG_AAF0_FIELD,
	       FIELD_PREP(CA_NI_HV_CFG_AAF0_FIELD, CA_NI_HV_CFG_AAF0_VAL));

	/* frame-length limits, stock values */
	ni_rmw(ni, CA_NI_HV_PKT_LEN,
	       CA_NI_HV_PKT_LEN_MIN | CA_NI_HV_PKT_LEN_MAX,
	       FIELD_PREP(CA_NI_HV_PKT_LEN_MIN, CA_NI_HV_PKT_LEN_MIN_VAL) |
	       FIELD_PREP(CA_NI_HV_PKT_LEN_MAX, CA_NI_HV_PKT_LEN_MAX_VAL));
	ni_rmw(ni, CA_NI_HV_PKT_LEN_RX, CA_NI_HV_PKT_LEN_RX_MAX,
	       FIELD_PREP(CA_NI_HV_PKT_LEN_RX_MAX, CA_NI_HV_PKT_LEN_MAX_VAL));

	/* 0xa1bc = INTERNAL_PORT_ID_CFG (the old register map mislabeled it
	 * dev/MEASURED-cortina-ni-tx.c.md sec 12. */
	ni_rmw(ni, CA_NI_NI_INTERNAL_PORT_ID_CFG,
	       CA_NI_NI_INTERNAL_BIT15,
	       CA_NI_NI_MRR_CFG);

	/* deferred stock init (not needed for port-0 direct TX): the 0xa01c
	 * port-to-cpu debug bits, the RX demux cfg (0xa180/88/8c), SCH-cfg
	 * field [23:16]=6 on instances 8/10/13, aal_l2_te/l3_tm/l3_te init,
	 * and the streamid/dmaaft/l2fib table clears (reset defaults 0) */

	/* stock's DMA-LSO window state (dev/virt/taurus/ne_stock_state.py); the rings below are ours */
	ret = eth_reg_ops_dt(ni->dev, dma_base(ni), ni->winsz[CA_NI_WIN_DMA], ni->dev->of_node,
			     "cortina,dma-stock", NULL, NULL);
	if (ret < 0)
		return ret;
	ni->dma_stock = ret > 0;

	ret = cortina_ni_tx_engine_init(ni);
	if (ret)
		return ret;

	ret = cortina_ni_tx_rings_init(ni);
	if (ret)
		return ret;

	cortina_ni_tx_qm_init(ni);
	cortina_ni_tx_tm_init(ni);
	cortina_ni_tx_port_mac_init(ni);
	cortina_ni_arb_oam_map_init(ni);	/* US PON control-frame egress route */
	cortina_ni_arb_lan_map_init(ni);	/* LAN NI ldpid->pport egress route */
	return 0;
}

/* TX completion caller holds q->lock -- dev/MEASURED-cortina-ni-tx.c.md sec 33. */
static unsigned int cortina_ni_tx_reclaim_q(struct cortina_ni *ni,
					    struct cortina_ni_txq *q)
{
	struct net_device *ndev = ni->tx->netdev;
	unsigned int freed = 0;
	u32 rptr;

	if (q->frozen)		/* the DMA-LSO reset owns the ring */
		return 0;
	rptr = readl(dma_base(ni) +
		     CA_DMA_LSO_VP_TXQ_RPTR(q->vp, CA_NI_TX_TXQ)) &
		CA_DMA_LSO_PTR_MASK;
	rptr %= CA_NI_TX_RING_SIZE;

	while (q->finished != rptr) {
		struct sk_buff *skb = q->slot[q->finished].skb;

		if (!skb) {
			u8 pon = q->slot[q->finished].pon;

			if (q->slot[q->finished].dup) {
				/* extra copy of a flooded eth0 frame: it shares the mapping ...
				 * dev/MEASURED-cortina-ni-tx.c.md sec 13. */
				q->slot[q->finished].dup = 0;
				q->finished = (q->finished + 1) %
					      CA_NI_TX_RING_SIZE;
				q->reclaimed++;
				freed++;
				continue;
			}
			if (!pon) {	/* must not happen: HW advanced past us */
				netdev_err(ndev, "VP%u: hole at %u (rptr %u)\n",
					   q->vp, q->finished, rptr);
				break;
			}
			/* PON control-frame descriptor: coherent scratch,
			 * nothing to unmap/free; the frame (EOF) descriptor
			 * releases its scratch slot (under this q->lock) */
			if (pon >= 2)
				ni->tx->pon_busy &= ~BIT(pon - 2);
			q->slot[q->finished].pon = 0;
			q->finished = (q->finished + 1) % CA_NI_TX_RING_SIZE;
			q->reclaimed++;
			freed++;
			continue;
		}
		dma_unmap_single(ni->dev, q->slot[q->finished].addr,
				 q->slot[q->finished].len, DMA_TO_DEVICE);
		if (!q->slot[q->finished].pon) {
			/* the port netdev it left by (ge1..xge1), as ip -s reads it */
			struct net_device *out = skb->dev ?: ndev;

			out->stats.tx_packets++;
			out->stats.tx_bytes += q->slot[q->finished].len;
		} else {
			/* PON data skb (pon=1 + skb): counted on the WAN
			 * netdev at enqueue, not on eth0 */
			q->slot[q->finished].pon = 0;
		}
		dev_consume_skb_any(skb);
		q->slot[q->finished].skb = NULL;
		q->finished = (q->finished + 1) % CA_NI_TX_RING_SIZE;
		q->reclaimed++;
		freed++;
	}
	return freed;
}

static unsigned int cortina_ni_txq_free_desc(struct cortina_ni_txq *q)
{
	if (q->frozen)		/* every sender takes its ring-full branch */
		return 0;
	return cortina_ni_ring_free_desc(q->wptr, q->finished,
					 CA_NI_TX_RING_SIZE);
}

/* DMA-LSO hang (stock dma_lso_stuck_check, ca_ni_dma_lso_reset) on eth_tx_hang.h, from DT cortina,dma-lso-* */
static void cortina_ni_tx_lso_check(struct cortina_ni *ni, struct cortina_ni_txq *q)
{
	if (!q->frozen && eth_tx_hang_check(&ni->tx->lso, CA_NI_TX_RING_SIZE - cortina_ni_txq_free_desc(q),
					    CA_NI_TX_LSO_STUCK_MIN))
		dev_warn(ni->dev, "VP%u: DMA-LSO stuck, resetting the engine\n", q->vp);
}

static void cortina_ni_tx_lso_freeze(void *ctx, bool frozen)
{
	struct cortina_ni_tx *tx = ((struct cortina_ni *)ctx)->tx;
	int i;

	for (i = 0; i < CA_NI_TX_NUM_VPS; i++) {
		spin_lock_bh(&tx->txq[i].lock);
		tx->txq[i].frozen = frozen;
		spin_unlock_bh(&tx->txq[i].lock);
	}
}

static void cortina_ni_tx_lso_quiesce(void *ctx)
{
	timer_delete_sync(&((struct cortina_ni *)ctx)->tx->reclaim_timer);
}

/* the in-flight frames are lost with the engine reset: unmap, free, count */
static void cortina_ni_tx_lso_drop(void *ctx)
{
	struct cortina_ni *ni = ctx;
	struct cortina_ni_tx *tx = ni->tx;
	int i;

	for (i = 0; i < CA_NI_TX_NUM_VPS; i++) {
		struct cortina_ni_txq *q = &tx->txq[i];

		for (; q->finished != q->wptr; q->finished = (q->finished + 1) % CA_NI_TX_RING_SIZE) {
			typeof(&q->slot[0]) s = &q->slot[q->finished];

			s->pon = 0;
			s->dup = 0;
			if (!s->skb)
				continue;
			dma_unmap_single(ni->dev, s->addr, s->len, DMA_TO_DEVICE);
			dev_kfree_skb_any(s->skb);
			s->skb = NULL;
			tx->netdev->stats.tx_dropped++;
		}
	}
	tx->pon_busy = 0;
}

/* stock's DMA state, the engine's init and every ring, as at probe */
static int cortina_ni_tx_lso_restart(void *ctx)
{
	struct cortina_ni *ni = ctx;
	int i, ret = eth_reg_ops_dt(ni->dev, dma_base(ni), ni->winsz[CA_NI_WIN_DMA], ni->dev->of_node,
				    "cortina,dma-stock", NULL, NULL);

	ret = ret < 0 ? ret : cortina_ni_tx_engine_init(ni);
	for (i = 0; !ret && i < CA_NI_TX_NUM_VPS; i++)
		ret = cortina_ni_tx_ring_start(ni, &ni->tx->txq[i]);
	return ret ?: cortina_ni_flowoffload_aft_replay();
}

static void cortina_ni_tx_lso_wake(void *ctx)
{
	struct cortina_ni *ni = ctx;

	netif_wake_queue(ni->tx->netdev);
	eth_ports_wake(&ni->ports);
}

static const struct eth_tx_hang_ops cortina_ni_tx_lso_ops = {
	.freeze = cortina_ni_tx_lso_freeze,
	.quiesce = cortina_ni_tx_lso_quiesce,
	.drop = cortina_ni_tx_lso_drop,
	.restart = cortina_ni_tx_lso_restart,
	.wake = cortina_ni_tx_lso_wake,
};

static void cortina_ni_tx_reclaim_timer(struct timer_list *t)
{
	struct cortina_ni_tx *tx = timer_container_of(tx, t, reclaim_timer);
	struct cortina_ni *ni = *(struct cortina_ni **)netdev_priv(tx->netdev);
	unsigned int freed = 0, n;
	bool pending = false;
	int i;

	for (i = 0; i < CA_NI_TX_NUM_VPS; i++) {
		struct cortina_ni_txq *q = &tx->txq[i];

		spin_lock_bh(&q->lock);
		n = cortina_ni_tx_reclaim_q(ni, q);
		if (i == CA_NI_TX_ETH_RING)	/* a wake restarts eth0's watchdog: PON sends must not hide its stall */
			freed = n;
		if (q->finished != q->wptr) {
			pending = true;
			cortina_ni_tx_lso_check(ni, q);
		}
		spin_unlock_bh(&q->lock);
	}

	if (freed && netif_queue_stopped(tx->netdev))
		netif_wake_queue(tx->netdev);
	if (freed)
		eth_ports_wake(&ni->ports);
	if (pending)
		mod_timer(&tx->reclaim_timer,
			  jiffies + CA_NI_RECLAIM_INTERVAL);
}

/* ★ THE UPSTREAM DATA T-CONT IS A RUNTIME VALUE, NOT A ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 14. */
static u8 ca_ni_pon_data_tcont = CA_NI_PON_DATA_TCONT;

void cortina_ni_pon_data_set_tcont(u8 tcont)
{
	u8 was = READ_ONCE(ca_ni_pon_data_tcont);

	WRITE_ONCE(ca_ni_pon_data_tcont, tcont);
	if (was != tcont)
		pr_info("cortina-ni: upstream data T-CONT %u -> %u (ldpid 0x%02x)\n",
			was, tcont, CA_NI_PON_TCONT_LDPID(tcont));
}
EXPORT_SYMBOL_GPL(cortina_ni_pon_data_set_tcont);

/* ------------------------------------------------------------------ */
/* xmit                                                                */
/* ------------------------------------------------------------------ */

/* TX of one frame to an explicit egress port set (eth0 picks it, a socket forces its own). */
static netdev_tx_t cortina_ni_xmit_ports(struct sk_buff *skb, struct net_device *ndev, u32 ports)
{
	struct cortina_ni *ni = *(struct cortina_ni **)netdev_priv(ndev);
	struct cortina_ni_tx *tx = ni->tx;
	struct cortina_ni_txq *q;
	dma_addr_t daddr;
	__le32 *desc;
	u32 word1, w = 0;
	unsigned int len, first, nports, port;

	/* short frames: pad to the wire minimum (also covers the engine's
	 * 34-byte DMA floor); skb freed by the helper on failure */
	if (skb_padto(skb, ETH_ZLEN))
		return NETDEV_TX_OK;
	len = max_t(unsigned int, skb->len, ETH_ZLEN);

	if (unlikely(len > CA_NI_TX_MAX_FRAME)) {
		tx->drop_oversize++;
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	/* single-descriptor path (stock dirTx is single-descriptor too) */
	if (unlikely(skb_linearize(skb))) {
		tx->drop_linearize++;
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	/* ★ PACKET ORDER (the downstream OOO/TCP-collapse root ...
	 * dev/MEASURED-cortina-ni-tx.c.md sec 15. */
	q = &tx->txq[CA_NI_TX_ETH_RING];

	/* An empty set must be impossible: it would map the skb below and then
	 * attach it to no descriptor, leaking both and dropping the frame with
	 * no counter moving.  Every caller passes a non-empty set; this
	 * keeps a future edit from reintroducing that silently. */
	if (WARN_ONCE(!ports, "lan_tx: empty egress port set\n"))
		ports = BIT(CA_NI_TX_PORT);
	nports = hweight32(ports);

	spin_lock(&q->lock);

	/* opportunistic reclaim, then ring-full check (stock keeps 2 spare) */
	if (cortina_ni_txq_free_desc(q) < CA_NI_TX_RESERVE_DESC + nports) {
		cortina_ni_tx_reclaim_q(ni, q);
		if (cortina_ni_txq_free_desc(q) <
		    CA_NI_TX_RESERVE_DESC + nports) {
			tx->tx_busy++;
			cortina_ni_tx_lso_check(ni, q);
			netif_stop_queue(ndev);
			mod_timer(&tx->reclaim_timer,
				  jiffies + CA_NI_RECLAIM_INTERVAL);
			spin_unlock(&q->lock);
			return NETDEV_TX_BUSY;
		}
	}

	daddr = dma_map_single(ni->dev, skb->data, len, DMA_TO_DEVICE);
	if (unlikely(dma_mapping_error(ni->dev, daddr))) {
		tx->drop_nomap++;
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		spin_unlock(&q->lock);
		return NETDEV_TX_OK;
	}
	/* the engine takes a 32-bit buffer address (+ the CCI selector);
	 * both DDR pools sit below 4 GB and the DMA mask enforces it */
	WARN_ON_ONCE(upper_32_bits(daddr));

	/* One direct-TX-to-LAN descriptor per egress port (plain ...
	 * dev/MEASURED-cortina-ni-tx.c.md sec 16. */
	word1 = cortina_ni_tx_desc1_direct(len, CA_NI_TX_COS);

	first = q->wptr;
	for (port = 0; ports; port++) {
		bool last;

		if (!(ports & BIT(port)))
			continue;
		ports &= ~BIT(port);
		last = !ports;
		w = word1 | cortina_ni_tx_desc1_dest(port);

		desc = q->desc + q->wptr * CA_NI_TX_DESC_WORDS;
		desc[0] = cpu_to_le32(lower_32_bits(daddr));
		desc[1] = cpu_to_le32(w);

		q->slot[q->wptr].skb = last ? skb : NULL;
		q->slot[q->wptr].addr = last ? daddr : 0;
		q->slot[q->wptr].len = last ? len : 0;
		q->slot[q->wptr].dup = last ? 0 : 1;
		q->wptr = (q->wptr + 1) % CA_NI_TX_RING_SIZE;
		if (!last)
			tx->lan_dup++;
	}
	q->enq++;
	tx->last_word1 = w;

	if (unlikely(tx_debug && q->enq <= 4)) {
		netdev_info(ndev,
			    "TX vp%u idx %u len %u ndesc %u last-desc %08x %08x\n",
			    q->vp, first, len, nports,
			    lower_32_bits(daddr), w);
		print_hex_dump(KERN_INFO, "TX frame: ", DUMP_PREFIX_OFFSET,
			       16, 1, skb->data, min(len, 64u), false);
	}

	/* TX timestamp BEFORE the doorbell: once the doorbell rings, HW may complete
	 * the frame and the reclaim path (timer/other CPU) can free this skb, so
	 * touching it after the unlock below is a use-after-free. */
	skb_tx_timestamp(skb);

	/* descriptor visible before the doorbell (stock: dmb oshst) */
	dma_wmb();
	writel(q->wptr,
	       dma_base(ni) + CA_DMA_LSO_VP_TXQ_WPTR(q->vp, CA_NI_TX_TXQ));

	spin_unlock(&q->lock);

	mod_timer(&tx->reclaim_timer, jiffies + CA_NI_RECLAIM_INTERVAL);
	return NETDEV_TX_OK;
}

static netdev_tx_t cortina_ni_start_xmit(struct sk_buff *skb,
					 struct net_device *ndev)
{
	struct cortina_ni *ni = *(struct cortina_ni **)netdev_priv(ndev);

	/* Egress port set for this frame: one learned/fixed port, or ...
	 * dev/MEASURED-cortina-ni-tx.c.md sec 34. */
	return cortina_ni_xmit_ports(skb, ndev, ca_ni_lan_tx_ports(ni->tx, skb->data));
}

/* US PON control-frame (OMCI) TX — see cortina-ni.h / ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 35. */
static struct cortina_ni __rcu *cortina_ni_pon_tx_ni;

/* 16-byte PON control-frame header (stock ca_ni_tx_encap_pon_control_packet,
 * disasm @0xa92ac: fixed DA/SA, link type 0xff 0xf1 = OMCI, byte [14] = 0,
 * byte [15] = (cos > 6) — this board's ko is the G3 build and OMCI goes out
 * at cos 7/8, so [15] = 0x01). */
static const u8 cortina_ni_pon_hdr[CA_NI_PON_HDR_LEN] = {
	0x00, 0x13, 0x25, 0x00, 0x00, 0x00,	/* DA */
	0x00, 0x13, 0x25, 0x00, 0x00, 0x01,	/* SA */
	0xff, 0xf1,				/* link type: OMCI */
	0x00, 0x01,				/* [14] = 0, [15] = cos > 6: the G3 build */
};

/* ⚠ THE POINTER IS ACQUIRED INSIDE AN RCU READ-SIDE SECTION, ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 17. */
static int cortina_ni_pon_tx_rcu(const u8 *pdu, unsigned int len)
{
	struct cortina_ni *ni = rcu_dereference(cortina_ni_pon_tx_ni);
	struct cortina_ni_tx *tx;
	struct cortina_ni_txq *q;
	unsigned int frame_len, slot;
	dma_addr_t blk_dma;
	__le32 *desc;
	u8 *blk;

	if (!ni || !ni->tx || !ni->tx->pon_buf)
		return -ENODEV;
	tx = ni->tx;
	if (!len || len > CA_NI_PON_TX_PDU_MAX)
		return -EINVAL;
	frame_len = CA_NI_PON_HDR_LEN + len;	/* 64 for a 48B OMCI PDU */

	/* always txq[0]: pon_busy and the scratch are guarded by its lock;
	 * _bh so the responder may call from NAPI softirq or process ctx */
	q = &tx->txq[0];
	spin_lock_bh(&q->lock);

	/* Reclaim UNCONDITIONALLY here: the scratch ...
	 * dev/MEASURED-cortina-ni-tx.c.md sec 18. */
	cortina_ni_tx_reclaim_q(ni, q);
	slot = cortina_ni_pon_tx_free_slot(tx->pon_busy);
	if (cortina_ni_txq_free_desc(q) <= CA_NI_TX_RESERVE_DESC + 2 ||
	    slot >= CA_NI_PON_TX_SLOTS) {
		tx->pon_fail++;
		spin_unlock_bh(&q->lock);
		return -EBUSY;		/* caller drops; the OLT retransmits */
	}
	tx->pon_busy |= BIT(slot);

	blk = (u8 *)tx->pon_buf + slot * CA_NI_PON_TX_SLOT_SZ;
	blk_dma = tx->pon_buf_dma + slot * CA_NI_PON_TX_SLOT_SZ;

	/* frame = 16-byte PON header + the OMCI PDU (coherent, no mapping) */
	memcpy(blk + CA_NI_PON_TX_FRAME_OFF, cortina_ni_pon_hdr,
	       CA_NI_PON_HDR_LEN);
	memcpy(blk + CA_NI_PON_TX_FRAME_OFF + CA_NI_PON_HDR_LEN, pdu, len);

	/* Header block {LSO para0 = 0, LSO para1 = pkt_size, ...
	 * dev/MEASURED-cortina-ni-tx.c.md sec 19. */
	cortina_ni_pon_hdr_blk_fill(blk, frame_len, CA_NI_PON_COS,
				    CA_NI_PON_LDPID, CA_NI_PON_POL_ID);

	/* descriptor pair: SOF + HP=01 header block, then the EOF frame */
	desc = q->desc + q->wptr * CA_NI_TX_DESC_WORDS;
	desc[0] = cpu_to_le32(lower_32_bits(blk_dma));
	desc[1] = cpu_to_le32(cortina_ni_tx_desc1_pon_sof());
	q->slot[q->wptr].skb = NULL;
	q->slot[q->wptr].addr = 0;
	q->slot[q->wptr].len = 0;
	q->slot[q->wptr].pon = 1;
	q->wptr = (q->wptr + 1) % CA_NI_TX_RING_SIZE;

	desc = q->desc + q->wptr * CA_NI_TX_DESC_WORDS;
	desc[0] = cpu_to_le32(lower_32_bits(blk_dma + CA_NI_PON_TX_FRAME_OFF));
	desc[1] = cpu_to_le32(cortina_ni_tx_desc1_pon_eof(frame_len));
	q->slot[q->wptr].skb = NULL;
	q->slot[q->wptr].addr = 0;
	q->slot[q->wptr].len = 0;
	q->slot[q->wptr].pon = 2 + slot;
	q->wptr = (q->wptr + 1) % CA_NI_TX_RING_SIZE;

	q->enq++;
	tx->pon_enq++;

	/* header block + frame + descriptors visible before the doorbell */
	dma_wmb();
	writel(q->wptr,
	       dma_base(ni) + CA_DMA_LSO_VP_TXQ_WPTR(q->vp, CA_NI_TX_TXQ));

	spin_unlock_bh(&q->lock);

	mod_timer(&tx->reclaim_timer, jiffies + CA_NI_RECLAIM_INTERVAL);
	return 0;
}

int cortina_ni_pon_tx(const u8 *pdu, unsigned int len)
{
	int ret;

	rcu_read_lock();
	ret = cortina_ni_pon_tx_rcu(pdu, len);
	rcu_read_unlock();
	return ret;
}
EXPORT_SYMBOL_GPL(cortina_ni_pon_tx);

/* US PON DATA (WAN) TX — Stage D. Same 2-descriptor HEADER_A ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 20. */
static netdev_tx_t cortina_ni_pon_data_tx_rcu(struct sk_buff *skb,
					      struct net_device *ndev)
{
	struct cortina_ni *ni = rcu_dereference(cortina_ni_pon_tx_ni);
	struct cortina_ni_tx *tx;
	struct cortina_ni_txq *q;
	unsigned int len, slot;
	dma_addr_t blk_dma, daddr;
	__le32 *desc;
	u8 tcont;
	u8 *blk;

	if (!ni || !ni->tx || !ni->tx->pon_buf) {
		ndev->stats.tx_errors++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}
	tx = ni->tx;

	if (skb_padto(skb, ETH_ZLEN))	/* freed by the helper on failure */
		return NETDEV_TX_OK;
	len = max_t(unsigned int, skb->len, ETH_ZLEN);
	if (unlikely(len > CA_NI_TX_MAX_FRAME || skb_linearize(skb))) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	/* txq[0], shared with the OMCI path: pon_busy + scratch live under
	 * its lock (ndo_start_xmit runs with BH off -> plain spin_lock) */
	q = &tx->txq[0];
	spin_lock(&q->lock);

	cortina_ni_tx_reclaim_q(ni, q);	/* scratch << ring: reclaim every send */
	slot = cortina_ni_pon_tx_free_slot(tx->pon_busy);
	if (cortina_ni_txq_free_desc(q) <= CA_NI_TX_RESERVE_DESC + 2 ||
	    slot >= CA_NI_PON_TX_SLOTS) {
		tx->pon_fail++;
		ndev->stats.tx_dropped++;
		spin_unlock(&q->lock);
		dev_kfree_skb_any(skb);	/* WAN clients retransmit (DHCP/TCP) */
		return NETDEV_TX_OK;
	}

	daddr = dma_map_single(ni->dev, skb->data, len, DMA_TO_DEVICE);
	if (unlikely(dma_mapping_error(ni->dev, daddr))) {
		tx->drop_nomap++;
		ndev->stats.tx_dropped++;
		spin_unlock(&q->lock);
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}
	WARN_ON_ONCE(upper_32_bits(daddr));
	tx->pon_busy |= BIT(slot);

	blk = (u8 *)tx->pon_buf + slot * CA_NI_PON_TX_SLOT_SZ;
	blk_dma = tx->pon_buf_dma + slot * CA_NI_PON_TX_SLOT_SZ;

	/* header block {LSO para0 = 0, LSO para1 = pkt_size, HEADER_A}: the
	 * same encoder as the OMCI path (+8 = pkt_info half, +12 =
	 * cos/ldpid/pkt_size half); pol_id = the data VoQ of the live
	 * T-CONT, no pol_en */
	tcont = READ_ONCE(ca_ni_pon_data_tcont);
	cortina_ni_pon_hdr_blk_fill(blk, len, CA_NI_PON_DATA_COS,
				    CA_NI_PON_TCONT_LDPID(tcont),
				    tcont * 8 + CA_NI_PON_DATA_COS);

	/* SOF + HP=01 header block (releases scratch slot on reclaim) */
	desc = q->desc + q->wptr * CA_NI_TX_DESC_WORDS;
	desc[0] = cpu_to_le32(lower_32_bits(blk_dma));
	desc[1] = cpu_to_le32(cortina_ni_tx_desc1_pon_sof());
	q->slot[q->wptr].skb = NULL;
	q->slot[q->wptr].addr = 0;
	q->slot[q->wptr].len = 0;
	q->slot[q->wptr].pon = 2 + slot;
	q->wptr = (q->wptr + 1) % CA_NI_TX_RING_SIZE;

	/* EOF = the frame itself (skb reclaimed by the normal unmap path;
	 * pon=1 with skb set = "WAN data skb", stats counted here not eth0) */
	desc = q->desc + q->wptr * CA_NI_TX_DESC_WORDS;
	desc[0] = cpu_to_le32(lower_32_bits(daddr));
	desc[1] = cpu_to_le32(cortina_ni_tx_desc1_pon_eof(len));
	q->slot[q->wptr].skb = skb;
	q->slot[q->wptr].addr = daddr;
	q->slot[q->wptr].len = len;
	q->slot[q->wptr].pon = 1;
	q->wptr = (q->wptr + 1) % CA_NI_TX_RING_SIZE;

	q->enq++;
	tx->pon_data_enq++;
	ndev->stats.tx_packets++;
	ndev->stats.tx_bytes += len;

	skb_tx_timestamp(skb);	/* before the doorbell (UAF lesson) */

	dma_wmb();
	writel(q->wptr,
	       dma_base(ni) + CA_DMA_LSO_VP_TXQ_WPTR(q->vp, CA_NI_TX_TXQ));

	spin_unlock(&q->lock);

	mod_timer(&tx->reclaim_timer, jiffies + CA_NI_RECLAIM_INTERVAL);
	return NETDEV_TX_OK;
}

netdev_tx_t cortina_ni_pon_data_tx(struct sk_buff *skb, struct net_device *ndev)
{
	netdev_tx_t ret;

	rcu_read_lock();
	ret = cortina_ni_pon_data_tx_rcu(skb, ndev);
	rcu_read_unlock();
	return ret;
}
EXPORT_SYMBOL_GPL(cortina_ni_pon_data_tx);

/* link handling + the M2b on-air proof frame one gratuitous ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 21. */
static void cortina_ni_tx_announce(struct work_struct *work)
{
	struct cortina_ni_tx *tx =
		container_of(work, struct cortina_ni_tx, announce_work);
	struct net_device *ndev = tx->netdev;
	struct sk_buff *skb;

	skb = arp_create(ARPOP_REQUEST, ETH_P_ARP, 0, ndev, 0,
			 NULL, ndev->dev_addr, NULL);
	if (!skb)
		return;
	netdev_info(ndev, "sending link-up gratuitous ARP\n");
	dev_queue_xmit(skb);
}

/* Mirror a GE PHY's link into its NI port config and re-arm the RX chain. */
static void cortina_ni_link_mirror(struct cortina_ni *ni, unsigned int port, const struct phy_device *phydev)
{
	u32 clr = 0, set = 0;

	/* MAC autosync tracks the PHY in HW; mirror speed/duplex in
	 * the port config bits like stock does (bit0: 1 = 10M) */
	if (phydev->speed == SPEED_10)
		set |= CA_NI_PORT_GLB_SPEED_10M;
	else
		clr |= CA_NI_PORT_GLB_SPEED_10M;
	if (phydev->duplex == DUPLEX_HALF)
		set |= CA_NI_PORT_GLB_HALF_DUPLEX;
	else
		clr |= CA_NI_PORT_GLB_HALF_DUPLEX;
	/* ...but never power TX back up on a UNI the OLT has locked.
	 * ★ THE DECISION AND THE WRITE ARE ONE CRITICAL SECTION: read
	 *   outside it and an administrative lock landing in between is
	 *   undone by this very write. */
	cortina_ni_uni_port_glb_rmw(ni, port, clr, set, CA_NI_PORT_GLB_PWR_DWN_TX);

	/* every link-up (incl. each boot-time bounce): idempotently
	 * re-arm the RX chain + run one GPHY fault-latch check (the
	 * nondeterministic zero-RX wedge latches across a bounce) */
	cortina_ni_rx_link_up(ni);
}

static void cortina_ni_tx_adjust_link(struct net_device *ndev)
{
	struct cortina_ni *ni = *(struct cortina_ni **)netdev_priv(ndev);
	struct phy_device *phydev = ndev->phydev;

	if (phydev->link) {
		cortina_ni_link_mirror(ni, CA_NI_TX_PORT, phydev);
		netif_wake_queue(ndev);
		if (!ni->tx->announced) {
			ni->tx->announced = true;
			schedule_work(&ni->tx->announce_work);
		}
	}
	phy_print_status(phydev);
	/* eth0 CPU-port carrier is forced up in cortina_ni_rx_link_up (reached via
	 * this path on a real link-up AND via the decoupled bring-up), so nothing to
	 * do here for the carrier - the phy_link_change override just prevents phylib
	 * from clearing it on the tracked PHY's link-down. */
}

/* eth0 is the CPU<->switch port, NOT a single physical link. ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 22. */
static void cortina_ni_cpu_link_change(struct phy_device *phydev, bool up)
{
	phydev->adjust_link(phydev->attached_dev);
}

/* ------------------------------------------------------------------ */
/* net_device_ops                                                      */
/* ------------------------------------------------------------------ */

static int cortina_ni_open(struct net_device *ndev)
{
	struct cortina_ni *ni = *(struct cortina_ni **)netdev_priv(ndev);
	struct phy_device *phydev;
	int ret;

	if (eth_ports_any(&ni->ports)) {
		/* each socket netdev owns its PHY (eth_port_netdev.h): eth0 is the CPU port alone */
		cortina_ni_rx_open(ni);
		netif_start_queue(ndev);
		return 0;
	}

	/* PHY @ addr 1 drives port 0; U-Boot left it linked - no reset */
	phydev = phy_find_first(ni->mii);
	if (!phydev) {
		netdev_err(ndev, "no PHY found on the internal bus\n");
		return -ENODEV;
	}

	ret = phy_connect_direct(ndev, phydev, cortina_ni_tx_adjust_link,
				 PHY_INTERFACE_MODE_INTERNAL);
	if (ret) {
		netdev_err(ndev, "cannot attach PHY %d\n", phydev->mdio.addr);
		return ret;
	}
	phy_set_max_speed(phydev, SPEED_1000);
	/* keep the CPU-port carrier from following the tracked PHY's link-down */
	phydev->phy_link_change = cortina_ni_cpu_link_change;
	netdev_info(ndev, "CPU-port carrier override installed (eth0 stays up once datapath armed)\n");
	ni->tx->phydev = phydev;
	ni->tx->announced = false;

	/* Disable EEE before aneg (stock keeps EEE off on the internal GPHY; this
	 * MAC has no LPI handling). */
	phy_disable_eee(phydev);

	phy_start(phydev);
	cortina_ni_rx_open(ni);	/* M2c: NAPI + RX IRQ + port RXMAC on */
	netif_start_queue(ndev);
	return 0;
}

static int cortina_ni_stop(struct net_device *ndev)
{
	struct cortina_ni *ni = *(struct cortina_ni **)netdev_priv(ndev);
	struct cortina_ni_tx *tx = ni->tx;
	int i;

	netif_stop_queue(ndev);
	cortina_ni_rx_stop(ni);	/* M2c: RXMAC off, IRQ masked, NAPI off */
	if (tx->phydev) {
		phy_stop(tx->phydev);
		phy_disconnect(tx->phydev);
		tx->phydev = NULL;
	}
	cancel_work_sync(&tx->announce_work);
	eth_tx_hang_cancel(&tx->lso);
	timer_delete_sync(&tx->reclaim_timer);

	/* reclaim whatever completed; anything still in flight stays mapped
	 * until the engine drains it (rings are not torn down between
	 * open/stop - the HW keeps its pointers) */
	for (i = 0; i < CA_NI_TX_NUM_VPS; i++) {
		struct cortina_ni_txq *q = &tx->txq[i];

		spin_lock_bh(&q->lock);
		cortina_ni_tx_reclaim_q(ni, q);
		if (q->finished != q->wptr)
			netdev_warn(ndev, "VP%u: %u frames still in flight\n",
				    q->vp,
				    (q->wptr + CA_NI_TX_RING_SIZE -
				     q->finished) % CA_NI_TX_RING_SIZE);
		spin_unlock_bh(&q->lock);
	}
	return 0;
}

/* ★ Commit a new MAC, then re-key the MAC-keyed HW tables ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 23. */
static int cortina_ni_set_mac_address(struct net_device *ndev, void *addr)
{
	struct cortina_ni *ni = *(struct cortina_ni **)netdev_priv(ndev);
	int ret = eth_mac_addr(ndev, addr);

	if (ret)
		return ret;
	cortina_ni_rx_mac_rearm(ni);
	return 0;
}

static void cortina_ni_tx_timeout(struct net_device *ndev, unsigned int txqueue)
{
	struct cortina_ni *ni = *(struct cortina_ni **)netdev_priv(ndev);

	eth_ring_watch_tx(&ni->ring_watch, ndev);
	if (!eth_tx_hang_timeout(&ni->tx->lso))
		netdev_err(ndev, "tx timeout: no engine reset asked (%s)\n",
			   ni->tx->lso.on ? "one is running" : "the DT describes none");
}

static const struct net_device_ops cortina_ni_netdev_ops = {
	.ndo_open		= cortina_ni_open,
	.ndo_stop		= cortina_ni_stop,
	.ndo_start_xmit		= cortina_ni_start_xmit,
	.ndo_tx_timeout		= cortina_ni_tx_timeout,
	.ndo_set_mac_address	= cortina_ni_set_mac_address,
	.ndo_validate_addr	= eth_validate_addr,
#if IS_ENABLED(CONFIG_CORTINA_NI_FLOWOFFLOAD)
	/* L3FE flow-engine nf_flow_table offload (cortina-ni-flowoffload.c) */
	.ndo_setup_tc		= cortina_ni_setup_tc,
#endif
};

/* spy/dump hook (project rule: probes stay - only WHERE they ...
 * dev/MEASURED-cortina-ni-tx.c.md sec 24. */

int cortina_ni_tx_debug_show(struct seq_file *m, void *v)
{
	struct cortina_ni *ni = m->private;
	struct cortina_ni_tx *tx = ni->tx;
	int i;

	seq_printf(m, "autosync=0x%08x\n",
		   readl(ni_base(ni) + CA_NI_HV_MAC_AUTOSYNC));
	seq_printf(m, "lan_tx: mode=%d (0=fixed port%d 1=flood 2=learn) link=0x%x hit=%llu flood=%llu dup=%llu learn=%llu flush=%llu\n",
		   lan_tx_mode, CA_NI_TX_PORT, READ_ONCE(tx->lan_link),
		   tx->lan_hit, tx->lan_flood, tx->lan_dup, tx->lan_learn,
		   tx->lan_flush);
	/* ★★ NO per-port TX PACKET counter is printed here, and that ...
	 * dev/MEASURED-cortina-ni-tx.c.md sec 25. */
	for (i = 0; i < CA_NI_LAN_PORT_COUNT; i++)
		seq_printf(m, "port%d glb=0x%08x txmac=0x%08x\n",
			   i,
			   readl(ni_base(ni) + CA_NI_PORT_GLB_CFG(i)),
			   readl(ni_base(ni) + CA_NI_PORT_TXMAC_CFG(i)));
	seq_printf(m, "lso_ctrl=0x%08x ss_ctrl=0x%08x es_ctrl=0x%08x\n",
		   readl(dma_base(ni) + CA_DMA_LSO_CTRL),
		   readl(dma_base(ni) + CA_DMA_SS_CTRL),
		   readl(ni_base(ni) + CA_NI_L2TM_ES_CTRL));
	seq_printf(m, "last_word1=0x%08x busy=%llu nomap=%llu linearize=%llu oversize=%llu\n",
		   tx->last_word1, tx->tx_busy, tx->drop_nomap,
		   tx->drop_linearize, tx->drop_oversize);
	seq_printf(m, "pon_tx enq=%llu data_enq=%llu fail=%llu busy_slots=0x%02x\n",
		   tx->pon_enq, tx->pon_data_enq, tx->pon_fail, tx->pon_busy);
	/* data_enq above is UPSTREAM-ONLY; print the downstream complement right
	 * next to it so it can never be read as a whole-device CPU-forward rate. */
	cortina_ni_cpu_fwd_show(m, ni);
	for (i = 0; i < CA_NI_TX_NUM_VPS; i++) {
		struct cortina_ni_txq *q = &tx->txq[i];

		seq_printf(m, "vp%u hw w=%u r=%u sw w=%u f=%u enq=%llu done=%llu\n",
			   q->vp,
			   (u32)(readl(dma_base(ni) +
				       CA_DMA_LSO_VP_TXQ_WPTR(q->vp, 0)) &
				 CA_DMA_LSO_PTR_MASK),
			   (u32)(readl(dma_base(ni) +
				       CA_DMA_LSO_VP_TXQ_RPTR(q->vp, 0)) &
				 CA_DMA_LSO_PTR_MASK),
			   q->wptr, q->finished, q->enq, q->reclaimed);
	}
	return 0;
}

/* probe Byte sources only; the ladder is ... -- dev/MEASURED-cortina-ni-tx.c.md sec 26. */
static void cortina_ni_tx_set_mac(struct cortina_ni *ni,
				  struct net_device *ndev)
{
	u8 dt[GPON_HWADDR_BYTES], mac[GPON_HWADDR_BYTES];
	struct device_node *child;
	bool have_dt = false;
	enum gpon_hwaddr_src src;

	child = of_get_child_by_name(ni->dev->of_node, "ethernet");
	if (child) {
		have_dt = of_get_mac_address(child, dt) == 0;
		of_node_put(child);
	}
	if (!have_dt)
		have_dt = of_get_mac_address(ni->dev->of_node, dt) == 0;

	/* NULL engine: the NI has no station-address register to read. */
	src = gpon_hwaddr_resolve(mac_param, have_dt ? dt : NULL, NULL, mac);
	eth_hw_addr_set(ndev, mac);

	if (src == GPON_HWADDR_RANDOM)
		dev_warn(ni->dev,
			 "no MAC in a boot parameter or DT -- using %s %pM until 05_factory_mac applies the factory one\n",
			 gpon_hwaddr_src_name(src), ndev->dev_addr);
	else
		dev_info(ni->dev, "MAC %pM from %s\n", ndev->dev_addr,
			 gpon_hwaddr_src_name(src));
}

int cortina_ni_tx_probe(struct cortina_ni *ni)
{
	struct net_device *ndev;
	struct cortina_ni_tx *tx;
	struct cortina_ni **priv;
	int ret;

	if (!ni->win[CA_NI_WIN_DMA])
		return dev_err_probe(ni->dev, -ENODEV,
				     "DMA-LSO window not mapped, no TX\n");

	/* the engine hands 32-bit buffer addresses to the DMA */
	ret = dma_set_mask_and_coherent(ni->dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(ni->dev, ret, "no 32-bit DMA\n");

	ndev = devm_alloc_etherdev_mqs(ni->dev, sizeof(struct cortina_ni *), 1, ONU_RX_QUEUES);
	if (!ndev)
		return -ENOMEM;
	SET_NETDEV_DEV(ndev, ni->dev);
	priv = netdev_priv(ndev);
	*priv = ni;

	tx = devm_kzalloc(ni->dev, sizeof(*tx), GFP_KERNEL);
	if (!tx)
		return -ENOMEM;
	tx->netdev = ndev;
	ni->tx = tx;

	timer_setup(&tx->reclaim_timer, cortina_ni_tx_reclaim_timer, 0);
	INIT_WORK(&tx->announce_work, cortina_ni_tx_announce);
	ret = eth_tx_hang_init(&tx->lso, tx->netdev, ni->dev, dma_base(ni), ni->winsz[CA_NI_WIN_DMA],
			       "cortina,dma-lso-stuck", "cortina,dma-lso-reset", &cortina_ni_tx_lso_ops, ni);
	if (ret < 0)
		return ret;

	/* US PON control-frame (OMCI) TX scratch — non-fatal when absent,
	 * cortina_ni_pon_tx just reports -ENODEV */
	tx->pon_buf = dmam_alloc_coherent(ni->dev,
					  CA_NI_PON_TX_SLOTS *
					  CA_NI_PON_TX_SLOT_SZ,
					  &tx->pon_buf_dma, GFP_KERNEL);
	if (!tx->pon_buf)
		dev_warn(ni->dev, "no PON TX scratch - US OMCI TX disabled\n");

	ret = cortina_ni_tx_hw_init(ni);
	if (ret)
		return ret;

	ndev->netdev_ops = &cortina_ni_netdev_ops;
	ndev->watchdog_timeo = msecs_to_jiffies(ETH_TX_TIMEOUT_MS);
	/* The kernel's offload paths key on the FEATURE BIT, not on the presence
	 * of .ndo_setup_tc: without it `ethtool -k` says "hw-tc-offload: off
	 * [fixed]", nft cannot build a hardware flowtable, fw4 falls back to
	 * software silently, and the hook below is never called - which reads
	 * exactly like a working accelerator. */
	ndev->hw_features |= NETIF_F_HW_TC;
	ndev->features |= NETIF_F_HW_TC;
	/* the STANDARD counter + register-snapshot interface (cortina-ni-ethtool.c):
	 * `ethtool -S` / `ethtool -d`.  It exists so a test can ask the same
	 * question of the vendor firmware and of ours - the /proc nodes cannot,
	 * because stock has no node of those names. */
	ndev->ethtool_ops = &cortina_ni_ethtool_ops;
	ndev->min_mtu = ETH_MIN_MTU;
	ndev->max_mtu = ETH_DATA_LEN;	/* len field allows 2047 - keep std */
	cortina_ni_tx_set_mac(ni, ndev);

	/* ⚠ NOTHING IS REGISTERED OR PUBLISHED HERE. This is the ...
	 * dev/MEASURED-cortina-ni-tx.c.md sec 27. */
	return 0;
}

static netdev_tx_t cortina_ni_port_xmit(struct sk_buff *skb, struct net_device *ndev, unsigned int port)
{
	return cortina_ni_xmit_ports(skb, ndev, BIT(port));
}

#if IS_ENABLED(CONFIG_LAN_LOOP)
/* A loop probe out of one port. A port without a link has no loop, and would only queue it. */
static int cortina_ni_loop_xmit(struct net_device *ndev, struct sk_buff *skb, unsigned int port)
{
	struct cortina_ni *ni = *(struct cortina_ni **)netdev_priv(ndev);
	netdev_tx_t rc;

	if (!(READ_ONCE(ni->tx->lan_link) & BIT(port))) {
		dev_kfree_skb_any(skb);
		return 0;
	}
	local_bh_disable();	/* as the stack calls the xmit */
	rc = cortina_ni_xmit_ports(skb, ndev, BIT(port));
	local_bh_enable();
	if (rc != NETDEV_TX_BUSY)
		return 0;
	dev_kfree_skb_any(skb);
	return -EBUSY;
}

static int cortina_ni_loop_gate(struct net_device *ndev, unsigned int port, bool down)
{
	return cortina_ni_uni_loop_set(port, down);
}

static const struct lan_loop_ops cortina_ni_loop_ops = {
	.gate	= cortina_ni_loop_gate,
	.xmit	= cortina_ni_loop_xmit,
};

int cortina_ni_loop_attach(struct cortina_ni *ni)
{
	ni->loop = lan_loop_attach(ni->dev, ni->tx->netdev, GENMASK(CA_NI_LAN_PORT_COUNT - 1, 0),
				   &cortina_ni_loop_ops, NULL, NULL);
	return ni->loop ? 0 : -ENOMEM;
}
#endif

static void cortina_ni_port_link_up(void *owner, unsigned int port, const struct phy_device *phydev)
{
	cortina_ni_link_mirror(owner, port, phydev);
}

static const char *const cortina_ni_ge_stat_names[] = { "rx_unicast", "rx_multicast", "rx_broadcast" };

/* the NI RX MIB of the socket's port, ids 0..2 in the names' order; ~0 on a stuck access */
static void cortina_ni_ge_stats_read(void *owner, unsigned int port, u64 *data)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cortina_ni_ge_stat_names); i++)
		data[i] = cortina_ni_mib_read(owner, CA_NI_HV_RXMIB_ACCESS, port, CA_NI_MIB_RX_UC_PKT + i);
}

static const struct eth_port_stats cortina_ni_ge_stats = {
	.names = cortina_ni_ge_stat_names,
	.n = ARRAY_SIZE(cortina_ni_ge_stat_names),
	.read = cortina_ni_ge_stats_read,
};

void cortina_ni_port_pause_get(void *owner, unsigned int port, bool xge, bool *tx, bool *rx)
{
	void __iomem *ne = ((struct cortina_ni *)owner)->win[CA_NI_WIN_NI];

	if (IS_ENABLED(CONFIG_CORTINA_NI_XFI) && xge) {
		cortina_ni_xfi_pause_get(owner, tx, rx);
		return;
	}
	*tx = !(readl(ne + CA_NI_PORT_TXMAC_CFG(port)) & CA_NI_PORT_TXMAC_FLOW_DIS);
	*rx = !(readl(ne + CA_NI_PORT_RXMAC_CFG(port)) & CA_NI_PORT_RXMAC_FLOW_DIS);
}

void cortina_ni_port_pause_set(void *owner, unsigned int port, bool xge, bool tx, bool rx)
{
	void __iomem *ne = ((struct cortina_ni *)owner)->win[CA_NI_WIN_NI];
	u32 v;

	if (IS_ENABLED(CONFIG_CORTINA_NI_XFI) && xge) {
		cortina_ni_xfi_pause_set(owner, tx, rx);
		return;
	}
	v = readl(ne + CA_NI_PORT_TXMAC_CFG(port)) & ~CA_NI_PORT_TXMAC_FLOW_DIS;
	writel(v | (tx ? 0 : CA_NI_PORT_TXMAC_FLOW_DIS), ne + CA_NI_PORT_TXMAC_CFG(port));
	v = readl(ne + CA_NI_PORT_RXMAC_CFG(port)) & ~CA_NI_PORT_RXMAC_FLOW_DIS;
	writel(v | (rx ? 0 : CA_NI_PORT_RXMAC_FLOW_DIS), ne + CA_NI_PORT_RXMAC_CFG(port));
}

static u32 cortina_ni_port_reg_rd(void *ctx, u32 at)
{
	return cortina_ni_stat_readl((struct cortina_ni *)ctx, at);
}

/* a GE port's block, the words stock touches; ~0 for a word this SoC does not decode */
static unsigned int cortina_ni_port_regs(void *owner, unsigned int port, bool xge, u32 *pairs)
{
	struct cortina_ni *ni = owner;
	/* a fixed-link port: only the words stock programs (its TXMAC word 5 is untouched by stock, its decode unproven) */
	bool fixed = eth_port_fixed_link(ni->ports.port[port]->np);
	const struct eth_reg_range ge[] = {
		{ CA_NI_PORT_STATIC_CFG(port), 3 }, { CA_NI_PORT_TXMAC_CFG(port), fixed ? 5 : 6 },
		{ CA_NI_PORT_RX_CNTRL_CFG(port), 1 }, { 0, 0 },
	};
	const struct eth_reg_range *r = ge;

	if (IS_ENABLED(CONFIG_CORTINA_NI_XFI) && xge)
		r = cortina_ni_xfi_regs;
	if (pairs)
		eth_regs_pairs(r, U32_MAX, cortina_ni_port_reg_rd, owner, pairs);
	return eth_regs_words(r, U32_MAX);
}

#ifdef CONFIG_CORTINA_NI_XFI
/* A SerDes port: the XFI's (10GBASE-R, or 1000BASE-X by its SFP), or a GMAC port's fixed link to an on-board peer in
 * 2500BASE-X (HSGMII: the G01's PON node on port 4). That one's SerDes and MAC words are stock's, written at probe by
 * the SoC's generated cortina,io-stock / cortina,ne-stock DT state; phylink never polls a fixed link. */
static void cortina_ni_serdes_interfaces(void *owner, unsigned int port, struct device_node *np, unsigned long *ifaces)
{
	if (eth_port_fixed_link(np))
		__set_bit(PHY_INTERFACE_MODE_2500BASEX, ifaces);
	else
		cortina_ni_xfi_interfaces(owner, port, np, ifaces);
}

static int cortina_ni_serdes_config(void *owner, unsigned int port, struct device_node *np, phy_interface_t iface)
{
	struct cortina_ni *ni = owner;

	if (!eth_port_fixed_link(np))
		return cortina_ni_xfi_config(owner, port, np, iface);
	if (iface != PHY_INTERFACE_MODE_2500BASEX) {
		dev_err(ni->dev, "port %u: no GMAC SerDes mode for %s\n", port, phy_modes(iface));
		return -EINVAL;
	}
	/* the MAC resets to interface 3, on which the port receives nothing; stock's HSGMII is 0 */
	ni_rmw(ni, CA_NI_PORT_STATIC_CFG(port),
	       CA_NI_PORT_STATIC_INT_CFG | CA_NI_PORT_STATIC_PHY_MODE | CA_NI_PORT_STATIC_LPBK_MODE, 0);
	dev_info(ni->dev, "port %u: %s fixed link, SerDes and MAC in the SoC's stock state\n", port, phy_modes(iface));
	return 0;
}
#endif

static const struct eth_port_ops cortina_ni_port_ops = {
	.xmit		= cortina_ni_port_xmit,
	.link_up	= cortina_ni_port_link_up,
#ifdef CONFIG_CORTINA_NI_XFI
	.xge_interfaces	= cortina_ni_serdes_interfaces,
	.xge_config	= cortina_ni_serdes_config,
	.xge_link	= cortina_ni_xfi_link,	/* polled on the XFI only: a fixed link is phylink's own */
	.xge_stats	= &cortina_ni_xfi_stats,
#endif
	.ge_stats	= &cortina_ni_ge_stats,
	.pause_get	= cortina_ni_port_pause_get,
	.pause_set	= cortina_ni_port_pause_set,
	.regs		= cortina_ni_port_regs,
#ifdef CONFIG_CORTINA_NI_RTL8277C
	.rate_limit	= cortina_ni_rate_limit,
	.mirror		= cortina_ni_mirror,
	.storm_limit	= cortina_ni_storm_limit,
	.flower		= cortina_ni_l2flow,
#endif
	.driver		= CA_NI_DRV_NAME,
	.rx_queues	= ONU_RX_QUEUES,
};

int cortina_ni_ports_probe(struct cortina_ni *ni)
{
	return eth_ports_probe(ni->dev, &ni->ports, ni, ni->tx->netdev, &cortina_ni_port_ops);
}

int cortina_ni_tx_publish(struct cortina_ni *ni)
{
	struct net_device *ndev = ni->tx->netdev;
	int ret;

	ret = eth_register_netdev(ndev, &ni->ring_watch.w, 0);
	if (ret)
		return dev_err_probe(ni->dev, ret, "register_netdev failed\n");

	ni->tx->netdev_registered = true;
	/* the NI is fully initialised here, and cortina_ni_teardown is already
	 * registered, so the unpublish covers everything this opens */
	cortina_ni_rx_publish(ni);
	rcu_assign_pointer(cortina_ni_pon_tx_ni, ni);	/* open the PON TX entry */
	dev_info(ni->dev, "TX ready: %s -> LAN ports 0..%u (direct-TX, lan_tx_mode=%d)\n",
		 ndev->name, CA_NI_LAN_PORT_COUNT - 1, lan_tx_mode);
	return 0;
}

void cortina_ni_tx_withdraw(struct cortina_ni *ni)
{
	/* The PON TX entry FIRST: it is a bare file-scope pointer ...
	 * dev/MEASURED-cortina-ni-tx.c.md sec 28. */
	rcu_assign_pointer(cortina_ni_pon_tx_ni, NULL);
	synchronize_rcu();

	/* ⚠ ALLOCATED IS NOT REGISTERED. The cleanup action is added ...
	 * dev/MEASURED-cortina-ni-tx.c.md sec 29. */
	if (ni->tx) {
		if (ni->tx->netdev && ni->tx->netdev_registered) {
			unregister_netdev(ni->tx->netdev);
			ni->tx->netdev_registered = false;
		}
		eth_tx_hang_cancel(&ni->tx->lso);
		timer_delete_sync(&ni->tx->reclaim_timer);
	}
	if (ni->rx)
		netif_napi_del(&ni->rx->napi);
}
