// SPDX-License-Identifier: GPL-2.0
/* TIER: FAMILY -- RTL8277C only for now: the file holds its four PHYs and nothing else uses it */
/* RTL8277C internal quad GE PHY: its two microcode patches and the recovery of a PHY whose fault latch is set.
 * Stock patches at init (aal_internal_phy_init) and, on a fault, resets all four PHYs (aal_internal_phy_recovery),
 * which loses both patches. Here one bring-up serves both: reset, patch, release, restore the port settings. */
#include <linux/delay.h>
#include <linux/ktime.h>

#include "cortina-ni.h"
#include "eth_gphy_fw.h"
#include "rtl_gphy_ocp.h"

#define CA_GPHY_PATCH_FW	"cortina-rtl8277c-gphy-patch.fw"
#define CA_GPHY_VOLT_FW		"cortina-rtl8277c-gphy-volt.fw"
#define CA_GPHY_FW_MAGIC	"CAGPHYOC"	/* pairs of (OCP register, value) */
#define CA_GPHY_CURED_MS	10000		/* no fault for that long after a bring-up: it cured */

MODULE_FIRMWARE(CA_GPHY_PATCH_FW);
MODULE_FIRMWARE(CA_GPHY_VOLT_FW);

/* The advertisement of the real stock unit (MII 9 read on PHY 0 only); a PHY reset loses it, the PHY driver never rewrites it. */
static const u16 ca_gphy_port_cfg[][2] = {
	{ CA_GPHY_OCP_MII(MII_ADVERTISE), 0x0de1 },
	{ CA_GPHY_OCP_MII(MII_CTRL1000), 0x0e00 },
};

/* what stock writes before the voltage microcode: the patch key, then the lock at 0xb820 through the SRAM port */
static const u16 ca_gphy_volt_open[][2] = {
	{ CA_NI_GPHY_SRAM_ADDR, 0x802b }, { CA_NI_GPHY_SRAM_DATA, 0x6701 },
	{ CA_NI_GPHY_SRAM_ADDR, RTL_GPHY_PATCH_REQ },
	{ CA_NI_GPHY_SRAM_DATA, RTL_GPHY_PATCH_LOCK | RTL_GPHY_PATCH_ASK },
};

static int ca_gphy_read(const struct rtl_gphy *g, u16 ocp, u16 *val)
{
	struct cortina_ni *ni = g->priv;

	*val = readl(ni->win[CA_NI_WIN_GPHY] + CA_NI_GPHY_BANK(g->port) + CA_NI_GPHY_OCP(ocp));
	return 0;
}

static int ca_gphy_write(const struct rtl_gphy *g, u16 ocp, u16 val)
{
	struct cortina_ni *ni = g->priv;

	writel(val, ni->win[CA_NI_WIN_GPHY] + CA_NI_GPHY_BANK(g->port) + CA_NI_GPHY_OCP(ocp));
	usleep_range(1000, 1500);	/* stock's delay after every internal-PHY write */
	return 0;
}

/* The voltage microcode goes in between a grant and its release. */
static int ca_gphy_volt_patch(const struct rtl_gphy *g, const struct eth_gphy_fw *volt)
{
	int end, ret = rtl_gphy_patch_begin(g);

	if (ret)
		return ret;
	ret = rtl_gphy_write_rows(g, ca_gphy_volt_open, ARRAY_SIZE(ca_gphy_volt_open));
	if (!ret)
		ret = rtl_gphy_write_fw(g, volt);
	if (!ret)
		ret = rtl_gphy_modify(g, CA_GPHY_OCP_A432, CA_GPHY_A432_BIT6, 0);
	end = rtl_gphy_patch_end(g);
	return ret ? ret : end;
}

/* A port that fails its step is reported and the others go on. */
static int ca_gphy_bring_up__locked(struct cortina_ni *ni, const struct eth_gphy_fw *patch,
				    const struct eth_gphy_fw *volt)
{
	struct rtl_gphy phy = { .dev = ni->dev, .priv = ni, .read = ca_gphy_read, .write = ca_gphy_write };
	void __iomem *wrap = ni->win[CA_NI_WIN_GPHY_WRAP];
	u32 en1 = (readl(wrap + CA_NI_GPHY_WRAP_EN1) | CA_NI_GPHY_WRAP_EN1_MDIO_OCP) & ~CA_NI_GPHY_WRAP_EN1_PATCH_DONE;
	int ret, err = 0;

	ret = syscon_shared_write_bits(&ni->glb_rst, CA_GPHY_GLB_RESET, CA_GPHY_GLB_RESET);
	udelay(1);
	if (!ret)
		ret = syscon_shared_write_bits(&ni->glb_rst, CA_GPHY_GLB_RESET, 0);
	if (ret)
		return ret;
	writel(readl(wrap + CA_NI_GPHY_WRAP_EN0) | CA_NI_GPHY_WRAP_EN0_VAL, wrap + CA_NI_GPHY_WRAP_EN0);
	writel(en1, wrap + CA_NI_GPHY_WRAP_EN1);

	for (phy.port = 0; phy.port < CA_NI_GPHY_COUNT; phy.port++) {
		ret = rtl_gphy_wait(&phy, CA_GPHY_OCP_STATE, CA_NI_GPHY_LOCK_GATE_MASK,
				    CA_NI_GPHY_LOCK_GATE_EXT_INI, "patch state");
		if (!ret)
			ret = rtl_gphy_write_fw(&phy, patch);
		err = err ? err : ret;
	}
	writel(en1 | CA_NI_GPHY_WRAP_EN1_PATCH_DONE, wrap + CA_NI_GPHY_WRAP_EN1);

	for (phy.port = 0; phy.port < CA_NI_GPHY_COUNT; phy.port++) {
		ret = rtl_gphy_modify(&phy, CA_GPHY_OCP_MII(MII_BMCR), BMCR_PDOWN, 0);
		if (!ret)
			ret = rtl_gphy_wait(&phy, CA_GPHY_OCP_STATE, CA_NI_GPHY_LOCK_GATE_MASK,
					    CA_GPHY_STATE_LAN_ON, "running state");
		if (!ret && volt->n)
			ret = ca_gphy_volt_patch(&phy, volt);
		err = err ? err : ret;
		ret = rtl_gphy_write_rows(&phy, ca_gphy_port_cfg, ARRAY_SIZE(ca_gphy_port_cfg));
		if (!ret)
			ret = rtl_gphy_modify(&phy, CA_GPHY_OCP_MII(MII_BMCR), 0,
					      cortina_ni_uni_port_locked(phy.port) ? BMCR_PDOWN : BMCR_ANRESTART);
		err = err ? err : ret;
	}
	return err;
}

/* A patch file that is missing or malformed is logged and left out: the reset still frees a faulted PHY. */
static int ca_gphy_bring_up(struct cortina_ni *ni)
{
	struct eth_gphy_fw patch, volt;
	int ret;

	eth_gphy_fw_get(ni->dev, CA_GPHY_PATCH_FW, CA_GPHY_FW_MAGIC, &patch);
	eth_gphy_fw_get(ni->dev, CA_GPHY_VOLT_FW, CA_GPHY_FW_MAGIC, &volt);
	mutex_lock(&ni->mii->mdio_lock);
	ret = ca_gphy_bring_up__locked(ni, &patch, &volt);
	mutex_unlock(&ni->mii->mdio_lock);
	if (!ret)
		dev_info(ni->dev, "GPHY: %u PHYs reset, patched with %u + %u records\n", CA_NI_GPHY_COUNT, patch.n,
			 volt.n);
	eth_gphy_fw_put(&patch);
	eth_gphy_fw_put(&volt);
	return ret;
}

/* The NI's 1 Hz tick: the first one brings the PHYs up, a later one only when a fault latch is set. The reset takes
 * all four links down, so a fault it does not cure stops being retried (restart_budget.h). */
void cortina_ni_gphy_tick(struct cortina_ni *ni)
{
	struct ca_gphy_state *st = &ni->gphy_state;
	u64 now = ktime_get_boottime_ns() / NSEC_PER_MSEC;
	unsigned int p, faults = 0;
	bool first_spent;

	if (!ni->win[CA_NI_WIN_GPHY] || !ni->win[CA_NI_WIN_GPHY_WRAP] || !ni->mii)
		return;
	for (p = 0; p < CA_NI_GPHY_COUNT; p++) {
		u16 latch = readl(ni->win[CA_NI_WIN_GPHY] + CA_NI_GPHY_BANK(p) + CA_NI_GPHY_FAULT);

		if (latch && latch != st->latch[p])
			dev_warn(ni->dev, "GPHY port %u: fault latch 0x%04x\n", p, latch);
		st->latch[p] = latch;
		faults += !!latch;
		if (latch)
			ni->rx->last_fault = latch;
	}
	if (st->up && !faults) {
		if (now - st->budget.asked_ms >= CA_GPHY_CURED_MS)
			restart_budget_cured(&st->budget);
		return;
	}
	if (!restart_budget_spend(&st->budget, now, &first_spent)) {
		if (first_spent)
			dev_err(ni->dev, "GPHY: %u bring-ups in a row did not cure, the PHYs stay as they are\n",
				RESTART_TRIES);
		return;
	}
	if (st->up)
		ni->rx->recoveries++;
	st->up = !ca_gphy_bring_up(ni) || st->up;
}
