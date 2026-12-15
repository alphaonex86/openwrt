// SPDX-License-Identifier: GPL-2.0
/* TIER: FAMILY */
/* RTL8277C socket rate limits (eth_port_ops rate_limit, a tc matchall police): ingress = the L2TE port
 * policer, egress = the L2TE port shaper, each a token bucket in kbps (whole Mbps + the kbps remainder). */
#include <linux/bitfield.h>
#include <linux/rtnetlink.h>

#include "cortina-ni.h"
#include "cortina-access.h"

struct ca_te_bucket {
	u32 rate;		/* kbps */
	u16 burst, peak_burst;	/* the committed and the peak bucket */
	u8 mode;
};

/* stock's policer bucket choice per rate (dal rate_portIgrBandwidthCtrlRate_set) */
static struct ca_te_bucket ca_te_policer_bucket(u32 kbps)
{
	u32 mbps = kbps / 1000;

	if (!kbps || kbps >= CA_TE_RATE_OFF)
		return (struct ca_te_bucket){ CA_TE_RATE_OFF, 0xfff, CA_TE_BURST_OFF, CA_TE_MODE_OFF };
	if (kbps < 1000)
		return (struct ca_te_bucket){ kbps, 30, 1, CA_TE_MODE_ON };
	if (kbps < 10000)
		return (struct ca_te_bucket){ kbps, 30 * mbps, (mbps + 511) >> 9, CA_TE_MODE_ON };
	return (struct ca_te_bucket){ kbps, kbps < 100000 ? 300 : kbps < 1000000 ? 3000 : 0xfff,
				      (mbps + 511) >> 9, CA_TE_MODE_ON };
}

/* w0 of both tables: rate remainder [9:0], whole Mbps [25:10], the burst's low 6 bits [31:26] */
static u32 ca_te_rate_word(u32 kbps, u16 burst)
{
	return FIELD_PREP(CA_TE_FRAC, kbps % 1000) | FIELD_PREP(CA_TE_INT, kbps / 1000) |
	       FIELD_PREP(CA_TE_BURST_LO, burst);
}

/* one indirect table access: a write stores w first (w0 highest, below the access word), a read fetches it */
static int ca_te_access(void __iomem *ne, u32 access, u32 cmd, u32 *w, unsigned int n)
{
	bool wr = cmd & CA_NI_IND_ACCESS_WR;
	unsigned int i;
	int ret;

	for (i = 0; wr && i < n; i++)
		writel(w[i], ne + access + 4 * (n - i));
	ret = ca_ni_access_go(ne + access, CA_NI_IND_ACCESS_GO | cmd, NULL);
	for (i = 0; !ret && !wr && i < n; i++)
		w[i] = readl(ne + access + 4 * (n - i));
	return ret;
}

static int ca_te_policer_set(void __iomem *ne, unsigned int port, u32 kbps)
{
	struct ca_te_bucket b = ca_te_policer_bucket(kbps);
	u32 w[3];
	int ret;

	/* the port's cfg first, as stock: its mode, field 2 off (stock writes fields 0 and 2 only) */
	writel((readl(ne + CA_TE_POL_CFG(port)) & ~(CA_TE_POL_MODE | CA_TE_POL_F2)) |
	       FIELD_PREP(CA_TE_POL_MODE, b.mode), ne + CA_TE_POL_CFG(port));
	ret = ca_te_access(ne, CA_TE_POL_ACCESS, port, w, 3);
	if (ret)
		return ret;
	w[0] = ca_te_rate_word(b.rate, b.burst);
	w[1] = FIELD_PREP(CA_TE_BURST_HI, b.burst >> 6) | FIELD_PREP(CA_TE_PIR_FRAC, b.rate % 1000) |
	       FIELD_PREP(CA_TE_PIR_INT, b.rate / 1000);
	w[2] = (w[2] & ~CA_TE_POL_PBS) | FIELD_PREP(CA_TE_POL_PBS, b.peak_burst);
	return ca_te_access(ne, CA_TE_POL_ACCESS, CA_NI_IND_ACCESS_WR | port, w, 3);
}

static int ca_te_shaper_set(void __iomem *ne, unsigned int port, u32 kbps)
{
	bool off = !kbps || kbps >= CA_TE_RATE_OFF;	/* stock's shaper bucket: (Mbps + 511) / 512, at least 1 */
	u32 rate = off ? CA_TE_RATE_OFF : kbps, burst = off ? CA_TE_BURST_OFF : max(1u, (kbps / 1000 + 511) >> 9);
	u32 w[2];
	int ret = ca_te_access(ne, CA_TE_SHP_ACCESS, port, w, 2);

	if (ret)
		return ret;
	w[0] = ca_te_rate_word(rate, burst);
	w[1] = (w[1] & ~CA_TE_SHP_OWN) | FIELD_PREP(CA_TE_BURST_HI, burst >> 6) |
	       FIELD_PREP(CA_TE_SHP_MODE, off ? CA_TE_MODE_OFF : CA_TE_MODE_ON);
	return ca_te_access(ne, CA_TE_SHP_ACCESS, CA_NI_IND_ACCESS_WR | port, w, 2);
}

int cortina_ni_rate_limit(void *owner, unsigned int port, bool egress, u32 kbps)
{
	struct cortina_ni *ni = owner;
	void __iomem *ne = ni->win[CA_NI_WIN_NI];
	int ret;

	ASSERT_RTNL();	/* the tc path: rtnl serialises the two indirect tables */
	ret = egress ? ca_te_shaper_set(ne, port, kbps) : ca_te_policer_set(ne, port, kbps);
	if (ret)
		dev_err(ni->dev, "port %u %s rate %u kbps: the TE table did not answer (%d)\n", port,
			egress ? "egress" : "ingress", kbps, ret);
	return ret;
}
