// SPDX-License-Identifier: GPL-2.0
/* TIER: FAMILY */
/* The NI's XFI port: SerDes and MAC up in 10GBASE-R or 1000BASE-X, link read (eth_port_ops xge_config / xge_link). */
#include <linux/delay.h>
#include <linux/iopoll.h>

#include "cortina-ni.h"
#include "eth_init_table.h"

static void ca_xfi_rmw(void __iomem *reg, u32 clr, u32 set)
{
	writel((readl(reg) & ~clr) | set, reg);
}

/* What differs between the port's two modes (stock aal_sds_mode_set: XFI 10G, fiber 1G); the rest is shared. */
struct ca_xfi_mode {
	phy_interface_t	iface;
	const char	*profile;	/* the DT SerDes profile */
	u32		clk, qx_mode, qx_en, pcs_base, pcs_hold, pcs_run, ipg;
	unsigned int	qx_mode_words;
	u16		pol_word, pol_rx, pol_tx;
};

static const struct ca_xfi_mode ca_xfi_modes[] = {
	{ PHY_INTERFACE_MODE_10GBASER, "realtek,serdes-init", CA_XFI_QX_CLK_10G, CA_XFI_QX_MODE_10G, BIT(1), 0,
	  CA_XFI_PCS_HOLD, CA_XFI_PCS_RUN_10G, CA_XFI_MAC_IPG_10G, 1, CA_XFI_SDS_POL, CA_XFI_SDS_POL_RX_INV,
	  CA_XFI_SDS_POL_TX_INV },
	{ PHY_INTERFACE_MODE_1000BASEX, "realtek,serdes-init-1000base-x", CA_XFI_QX_CLK_1G, CA_XFI_QX_MODE_1G, 0,
	  CA_XFI_PCS_1G, CA_XFI_PCS_1G | CA_XFI_PCS_HOLD, CA_XFI_PCS_1G | CA_XFI_PCS_RUN_1G, CA_XFI_MAC_IPG_1G, 4,
	  CA_XFI_SDS_POL_1G, CA_XFI_SDS_POL_1G_RX_INV, CA_XFI_SDS_POL_1G_TX_INV },
};

static const struct ca_xfi_mode *ca_xfi_mode_of(phy_interface_t iface)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ca_xfi_modes); i++)
		if (ca_xfi_modes[i].iface == iface)
			return &ca_xfi_modes[i];
	return NULL;
}

static void ca_xfi_mac(void __iomem *ne, const struct ca_xfi_mode *m, u32 rx_cfg)
{
	void __iomem *pcs = ne + CA_XFI_MAC_PCS, *cfg = ne + CA_XFI_MAC_CFG;
	const u32 cfg_clr = BIT(13) | 0x70;

	/* stock's XGE MAC init (aal_ni_xge_rx_config_set, _mac_frame_len_set, __ni_flow_ctrl_init, set_mac_address) */
	writel(rx_cfg, ne + CA_XFI_MAC_RX_CFG);
	writel(CA_XFI_MAC_FRAME_LEN_STOCK, ne + CA_XFI_MAC_FRAME_LEN);
	writel(CA_XFI_MAC_FC_STOCK, ne + CA_XFI_MAC_FC);
	ca_xfi_rmw(ne + CA_NI_PORT_STATIC_CFG(CA_XFI_LSPID), CA_XFI_STATIC_LOW, 0);
	/* stock __p6_mac_10g_config / __p6_mac_1g_config */
	ca_xfi_rmw(ne + CA_NI_L2TM_ES_CTRL, CA_XFI_L2TM_ES_EN, 0);
	ca_xfi_rmw(ne + CA_NI_QM_ES_CTRL, CA_XFI_QM_ES_EN, 0);
	ca_xfi_rmw(ne + CA_NI_HV_CFG_A1B8, 0, CA_XFI_HV_HOLD);
	ca_xfi_rmw(pcs, CA_XFI_PCS_MASK, m->pcs_base);
	ca_xfi_rmw(pcs, CA_XFI_PCS_MASK, m->pcs_hold);
	msleep(10);
	ca_xfi_rmw(ne + CA_XFI_MAC_MODE, 0x3, CA_XFI_MAC_MODE_TX | 0x1);
	ca_xfi_rmw(ne + CA_XFI_MAC_IPG, 0x1f1f, m->ipg);
	ca_xfi_rmw(cfg, cfg_clr, BIT(15) | BIT(14));
	msleep(10);
	ca_xfi_rmw(cfg, BIT(15) | BIT(14) | cfg_clr, 0);
	ca_xfi_rmw(pcs, CA_XFI_PCS_MASK, m->pcs_base);
	ca_xfi_rmw(pcs, CA_XFI_PCS_MASK, m->pcs_run);
	ca_xfi_rmw(ne + CA_NI_HV_CFG_A1B8, CA_XFI_HV_HOLD, 0);
	ca_xfi_rmw(ne + CA_NI_L2TM_ES_CTRL, 0, CA_XFI_L2TM_ES_EN);
	ca_xfi_rmw(ne + CA_NI_QM_ES_CTRL, 0, CA_XFI_QM_ES_EN);
}

/* The modes whose SerDes profile the port's DT node carries. */
void cortina_ni_xfi_interfaces(void *owner, unsigned int port, struct device_node *np, unsigned long *ifaces)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ca_xfi_modes); i++)
		if (of_property_present(np, ca_xfi_modes[i].profile))
			__set_bit(ca_xfi_modes[i].iface, ifaces);
}

/* SerDes and MAC up in @iface; the link is not awaited. TX-disable is the SFP cage's, never touched here. */
int cortina_ni_xfi_config(void *owner, unsigned int port, struct device_node *np, phy_interface_t iface)
{
	struct cortina_ni *ni = owner;
	const struct ca_xfi_mode *m = ca_xfi_mode_of(iface);
	void __iomem *qx = ni->win[CA_NI_WIN_QX];
	struct eth_sds_ind sds = { .data = qx + CA_XFI_QX_SDS_DATA, .rdata = qx + CA_XFI_QX_SDS_RDATA,
				   .cmd = qx + CA_XFI_QX_SDS_CMD, .write = CA_XFI_SDS_WRITE, .read = CA_XFI_SDS_READ };
	unsigned int i;
	u32 rx_cfg, v;
	int ret;

	if (!m) {
		dev_err(ni->dev, "port %u: no XFI mode for %s\n", port, phy_modes(iface));
		return -EINVAL;
	}
	if (!qx) {
		dev_err(ni->dev, "port %u: XFI needs the QX window (reg %u), absent\n", port, CA_NI_WIN_QX);
		return -ENODEV;
	}
	/* the XGE MAC RX config is the board DT's stock word (cortina,ne-stock, applied at probe): kept across the P6 reset */
	rx_cfg = readl(ni->win[CA_NI_WIN_NI] + CA_XFI_MAC_RX_CFG);
	syscon_shared_write_bits(&ni->glb_rst, CA_XFI_GLB_RESET_P6, CA_XFI_GLB_RESET_P6);
	udelay(1);
	syscon_shared_write_bits(&ni->glb_rst, CA_XFI_GLB_RESET_P6, 0);
	ca_xfi_rmw(qx + CA_XFI_QX_CTRL, 0, BIT(0));
	ca_xfi_rmw(qx + CA_XFI_QX_CLK, 0, 0x1f);
	usleep_range(1000, 2000);
	ca_xfi_rmw(qx + CA_XFI_QX_CLK, 0x1f, m->clk);
	for (i = 0; i < m->qx_mode_words; i++)
		ca_xfi_rmw(qx + CA_XFI_QX_MODE + 4 * i, 0x1ffff, m->qx_mode);
	ca_xfi_rmw(qx + CA_XFI_QX_EN, 0, m->qx_en);
	eth_sds_ind_write(&sds, CA_XFI_SDS_PRE, 0x9f);
	ret = eth_sds_ind_profile(ni->dev, &sds, np, m->profile);
	if (ret)
		return ret;
	ca_xfi_rmw(qx + CA_XFI_QX_CTRL, BIT(0), 0);
	ret = readl_poll_timeout(qx + CA_XFI_QX_CLK_STS, v, v & CA_XFI_QX_CLK_READY, 10000, 15000000);
	if (ret) {
		dev_err(ni->dev, "port %u: XFI SerDes clock not ready (0x%08x)\n", port, v);
		return ret;
	}
	msleep(400);
	ca_xfi_mac(ni->win[CA_NI_WIN_NI], m, rx_cfg);
	ret = eth_sds_ind_polarity(ni->dev, &sds, np, m->pol_word, m->pol_rx, m->pol_tx);
	if (ret)
		return ret;
	dev_info(ni->dev, "port %u: XFI %s SerDes and MAC set, link %s\n", port, phy_modes(iface),
		 cortina_ni_xfi_link(owner, port) ? "up" : "down");
	return 0;
}

bool cortina_ni_xfi_link(void *owner, unsigned int port)
{
	struct cortina_ni *ni = owner;

	return readl(ni->win[CA_NI_WIN_QX] + CA_XFI_QX_STS) & CA_XFI_QX_STS_LINK;
}

void cortina_ni_xfi_pause_get(struct cortina_ni *ni, bool *tx, bool *rx)
{
	void __iomem *ne = ni->win[CA_NI_WIN_NI];

	*tx = readl(ne + CA_XFI_MAC_MODE) & CA_XFI_MAC_MODE_PAUSE_REQ;
	*rx = readl(ne + CA_XFI_MAC_RX_CFG) & CA_XFI_MAC_RX_PAUSE_TERM;
}

void cortina_ni_xfi_pause_set(struct cortina_ni *ni, bool tx, bool rx)
{
	void __iomem *ne = ni->win[CA_NI_WIN_NI];

	ca_xfi_rmw(ne + CA_XFI_MAC_MODE, CA_XFI_MAC_MODE_PAUSE_REQ, tx ? CA_XFI_MAC_MODE_PAUSE_REQ : 0);
	ca_xfi_rmw(ne + CA_XFI_MAC_RX_CFG, CA_XFI_MAC_RX_PAUSE_TERM, rx ? CA_XFI_MAC_RX_PAUSE_TERM : 0);
}

/* the 10G MAC words stock touches (an undecoded NE read aborts on the RTL8277C) */
const struct eth_reg_range cortina_ni_xfi_regs[] = {
	{ CA_XFI_MAC_CFG, 5 }, { CA_XFI_MAC_FRAME_LEN, 1 }, { CA_XFI_MAC_FC, 1 }, { CA_XFI_MAC_PCS, 1 }, { 0, 0 },
};

/* The 10G MAC MIB: GO | id to the access word, the counter in DATA_HI:DATA_LO (cumulative). Under RTNL, so one reader. */
static const u8 ca_xfi_mib[] = { 0x00, 0x01, 0x03, 0x04, 0x06, 0x0c, 0x0d, 0x0e, 0x0f, 0x10, 0x11, 0x1e, 0x1f, 0x27, 0x28 };
static const char *const ca_xfi_mib_names[] = {
	"tx_good_frames", "tx_good_octets", "rx_good_frames", "rx_good_octets", "rx_crc_errors", "rx_unicast",
	"rx_multicast", "rx_broadcast", "rx_errors", "rx_octets", "rx_frames", "tx_octets", "tx_frames", "drop_crc",
	"drop_align",
};
static_assert(ARRAY_SIZE(ca_xfi_mib_names) == ARRAY_SIZE(ca_xfi_mib));

/* ~0 on a stuck access: a broken read is visible, never a zero */
static void ca_xfi_stats_read(void *owner, unsigned int port, u64 *data)
{
	void __iomem *ne = ((struct cortina_ni *)owner)->win[CA_NI_WIN_NI];
	unsigned int i;
	u32 v;

	for (i = 0; i < ARRAY_SIZE(ca_xfi_mib); i++) {
		writel(CA_XFI_MIB_GO | ca_xfi_mib[i], ne + CA_XFI_MIB_ACCESS);
		if (readl_poll_timeout_atomic(ne + CA_XFI_MIB_ACCESS, v, !(v & CA_XFI_MIB_GO), 1, 100))
			data[i] = ~0ULL;
		else
			data[i] = (u64)readl(ne + CA_XFI_MIB_DATA_HI) << 32 | readl(ne + CA_XFI_MIB_DATA_LO);
	}
}

const struct eth_port_stats cortina_ni_xfi_stats = {
	.names = ca_xfi_mib_names,
	.n = ARRAY_SIZE(ca_xfi_mib_names),
	.read = ca_xfi_stats_read,
};
