// SPDX-License-Identifier: GPL-2.0
/* TIER: FAMILY */
/* The NI's XFI port: SerDes and 10G MAC up, link read (eth_port_ops xge_open / xge_link). */
#include <linux/delay.h>
#include <linux/iopoll.h>

#include "cortina-ni.h"
#include "eth_init_table.h"

static void ca_xfi_rmw(void __iomem *reg, u32 clr, u32 set)
{
	writel((readl(reg) & ~clr) | set, reg);
}

static void ca_xfi_mac_10g(void __iomem *ne)
{
	void __iomem *pcs = ne + CA_XFI_MAC_PCS, *cfg = ne + CA_XFI_MAC_CFG;
	const u32 pcs_bits = BIT(31) | BIT(29) | BIT(28), cfg_clr = BIT(13) | 0x70;

	/* stock's XGE MAC init (aal_ni_xge_rx_config_set, _mac_frame_len_set, __ni_flow_ctrl_init, set_mac_address) */
	writel(CA_XFI_MAC_RX_CFG_STOCK, ne + CA_XFI_MAC_RX_CFG);
	writel(CA_XFI_MAC_FRAME_LEN_STOCK, ne + CA_XFI_MAC_FRAME_LEN);
	writel(CA_XFI_MAC_FC_STOCK, ne + CA_XFI_MAC_FC);
	ca_xfi_rmw(ne + CA_NI_PORT_STATIC_CFG(CA_XFI_LSPID), CA_XFI_STATIC_LOW, 0);
	ca_xfi_rmw(ne + CA_NI_L2TM_ES_CTRL, CA_XFI_L2TM_ES_EN, 0);
	ca_xfi_rmw(ne + CA_NI_QM_ES_CTRL, CA_XFI_QM_ES_EN, 0);
	ca_xfi_rmw(ne + CA_NI_HV_CFG_A1B8, 0, CA_XFI_HV_HOLD);
	ca_xfi_rmw(pcs, pcs_bits, 0);
	ca_xfi_rmw(pcs, pcs_bits, BIT(29) | BIT(28));
	msleep(10);
	ca_xfi_rmw(ne + CA_XFI_MAC_MODE, 0x3, CA_XFI_MAC_MODE_TX | 0x1);
	ca_xfi_rmw(ne + CA_XFI_MAC_IPG, 0x1f1f, 0xc0e);
	ca_xfi_rmw(cfg, cfg_clr, BIT(15) | BIT(14));
	msleep(10);
	ca_xfi_rmw(cfg, BIT(15) | BIT(14) | cfg_clr, 0);
	ca_xfi_rmw(pcs, pcs_bits, 0);
	ca_xfi_rmw(pcs, pcs_bits, BIT(29));
	ca_xfi_rmw(ne + CA_NI_HV_CFG_A1B8, CA_XFI_HV_HOLD, 0);
	ca_xfi_rmw(ne + CA_NI_L2TM_ES_CTRL, 0, CA_XFI_L2TM_ES_EN);
	ca_xfi_rmw(ne + CA_NI_QM_ES_CTRL, 0, CA_XFI_QM_ES_EN);
}

int cortina_ni_xfi_open(void *owner, unsigned int port, struct device_node *np)
{
	struct cortina_ni *ni = owner;
	void __iomem *qx = ni->win[CA_NI_WIN_QX], *glb = ni->win[CA_NI_WIN_GLB] + CA_NI_GLB_BLOCK_RESET;
	struct eth_sds_ind sds = { .data = qx + CA_XFI_QX_SDS_DATA, .cmd = qx + CA_XFI_QX_SDS_CMD,
				   .write = CA_XFI_SDS_WRITE };
	u32 v;
	int ret;

	if (!qx) {
		dev_err(ni->dev, "port %u: XFI needs the QX window (reg %u), absent\n", port, CA_NI_WIN_QX);
		return -ENODEV;
	}
	ca_xfi_rmw(glb, 0, CA_XFI_GLB_RESET_P6);
	udelay(1);
	ca_xfi_rmw(glb, CA_XFI_GLB_RESET_P6, 0);
	ca_xfi_rmw(qx + CA_XFI_QX_CTRL, 0, BIT(0));
	ca_xfi_rmw(qx + CA_XFI_QX_CLK, 0, 0x1f);
	usleep_range(1000, 2000);
	ca_xfi_rmw(qx + CA_XFI_QX_CLK, 0x1f, 0x1a);
	ca_xfi_rmw(qx + CA_XFI_QX_MODE, 0x1ffff, 0x5cf4);
	ca_xfi_rmw(qx + CA_XFI_QX_EN, 0, BIT(1));
	eth_sds_ind_write(&sds, CA_XFI_SDS_PRE, 0x9f);
	ret = eth_sds_ind_profile(ni->dev, &sds, np, "realtek,serdes-init");
	if (ret)
		return ret;
	ca_xfi_rmw(qx + CA_XFI_QX_CTRL, BIT(0), 0);
	ret = readl_poll_timeout(qx + CA_XFI_QX_CLK_STS, v, v & CA_XFI_QX_CLK_READY, 10000, 15000000);
	if (ret)
		return dev_err_probe(ni->dev, ret, "port %u: XFI SerDes clock not ready (0x%08x)\n", port, v);
	msleep(400);
	ca_xfi_mac_10g(ni->win[CA_NI_WIN_NI]);
	ret = eth_sds_ind_polarity(ni->dev, &sds, np, "rx-polarity", CA_XFI_SDS_POL, CA_XFI_SDS_POL_RX_INV);
	if (ret)
		return ret;
	dev_info(ni->dev, "port %u: XFI 10G SerDes and MAC set, link %s\n", port,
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
