// SPDX-License-Identifier: GPL-2.0
/* TIER: FAMILY */
/* The NI's XFI port: SerDes and 10G MAC up, link read (eth_port_ops xge_open / xge_link). */
#include <linux/delay.h>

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

	ca_xfi_rmw(ne + CA_NI_L2TM_ES_CTRL, CA_XFI_L2TM_ES_EN, 0);
	ca_xfi_rmw(ne + CA_NI_QM_ES_CTRL, CA_XFI_QM_ES_EN, 0);
	ca_xfi_rmw(ne + CA_NI_HV_CFG_A1B8, 0, CA_XFI_HV_HOLD);
	ca_xfi_rmw(pcs, pcs_bits, 0);
	ca_xfi_rmw(pcs, pcs_bits, BIT(29) | BIT(28));
	msleep(10);
	ca_xfi_rmw(ne + CA_XFI_MAC_MODE, 0x3, 0x1);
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
	ret = eth_sds_ind_polarity(ni->dev, &sds, np, "rx-polarity", CA_XFI_SDS_POL, CA_XFI_SDS_POL_RX_INV);
	if (ret)
		return ret;
	ca_xfi_rmw(qx + CA_XFI_QX_CTRL, BIT(0), 0);
	ca_xfi_mac_10g(ni->win[CA_NI_WIN_NI]);
	dev_info(ni->dev, "port %u: XFI 10G SerDes and MAC set, link %s\n", port,
		 cortina_ni_xfi_link(owner, port) ? "up" : "down");
	return 0;
}

bool cortina_ni_xfi_link(void *owner, unsigned int port)
{
	struct cortina_ni *ni = owner;

	return readl(ni->win[CA_NI_WIN_QX] + CA_XFI_QX_STS) & CA_XFI_QX_STS_LINK;
}
