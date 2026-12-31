/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: VENDOR */
/* rtl_gphy_ocp.h -- the OCP registers of a Realtek internal GE PHY, and the grant its microcontroller gives before it
 * takes a patch. The MAC driver supplies the register access and holds its MDIO lock around every call.
 */
#ifndef _RTL_GPHY_OCP_H
#define _RTL_GPHY_OCP_H

#include <linux/bits.h>
#include <linux/device.h>
#include <linux/iopoll.h>
#include <linux/types.h>

#include "eth_gphy_fw.h"

#define RTL_GPHY_PATCH_RDY	0xb800
#define  RTL_GPHY_PATCH_GRANTED	BIT(6)
#define RTL_GPHY_PATCH_REQ	0xb820
#define  RTL_GPHY_PATCH_ASK	BIT(4)
#define  RTL_GPHY_PATCH_LOCK	BIT(7)		/* held while the microcode goes in */

struct rtl_gphy {
	struct device *dev;
	void *priv;		/* the MAC driver's */
	unsigned int port;
	int (*read)(const struct rtl_gphy *g, u16 ocp, u16 *val);
	int (*write)(const struct rtl_gphy *g, u16 ocp, u16 val);
};

static inline int rtl_gphy_modify(const struct rtl_gphy *g, u16 ocp, u16 clear, u16 set)
{
	u16 val;
	int ret = g->read(g, ocp, &val);

	return ret ? ret : g->write(g, ocp, (val & ~clear) | set);
}

static inline int rtl_gphy_write_rows(const struct rtl_gphy *g, const u16 (*row)[2], unsigned int n)
{
	int ret = 0;

	for (; !ret && n; n--, row++)
		ret = g->write(g, (*row)[0], (*row)[1]);
	return ret;
}

static inline int rtl_gphy_write_fw(const struct rtl_gphy *g, const struct eth_gphy_fw *fw)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; !ret && i < fw->n; i++)
		ret = g->write(g, eth_gphy_fw_word(fw, i, 0), eth_gphy_fw_word(fw, i, 1));
	return ret;
}

/* Up to 1 s for @ocp to read @want under @mask; logged when it does not. */
static inline int rtl_gphy_wait(const struct rtl_gphy *g, u16 ocp, u16 mask, u16 want, const char *what)
{
	u16 val = 0;
	int err, ret;

	ret = read_poll_timeout(g->read, err, err || (val & mask) == want, 1000, 1000000, false, g, ocp, &val);
	if (!ret)
		ret = err;
	if (ret)
		dev_err(g->dev, "GPHY port %u: %s not reached (%d, 0x%04x)\n", g->port, what, ret, val);
	return ret;
}

/* On success the caller writes its microcode, then calls rtl_gphy_patch_end; on failure the request is withdrawn. */
static inline int rtl_gphy_patch_begin(const struct rtl_gphy *g)
{
	int ret = rtl_gphy_modify(g, RTL_GPHY_PATCH_REQ, 0, RTL_GPHY_PATCH_ASK);

	if (!ret)
		ret = rtl_gphy_wait(g, RTL_GPHY_PATCH_RDY, RTL_GPHY_PATCH_GRANTED, RTL_GPHY_PATCH_GRANTED, "patch grant");
	if (ret && rtl_gphy_modify(g, RTL_GPHY_PATCH_REQ, RTL_GPHY_PATCH_ASK | RTL_GPHY_PATCH_LOCK, 0))
		dev_err(g->dev, "GPHY port %u: may be left in patch mode\n", g->port);
	return ret;
}

static inline int rtl_gphy_patch_end(const struct rtl_gphy *g)
{
	int ret = rtl_gphy_modify(g, RTL_GPHY_PATCH_REQ, RTL_GPHY_PATCH_ASK | RTL_GPHY_PATCH_LOCK, 0);

	return ret ? ret : rtl_gphy_wait(g, RTL_GPHY_PATCH_RDY, RTL_GPHY_PATCH_GRANTED, 0, "patch release");
}
#endif
