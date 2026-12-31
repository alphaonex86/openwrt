// SPDX-License-Identifier: GPL-2.0
/* TIER: FAMILY */
/* RTL8277C socket rate limits (eth_port_ops rate_limit, a tc matchall police): ingress = the L2TE port
 * policer, egress = the L2TE port shaper, each a token bucket in kbps (whole Mbps + the kbps remainder).
 * Storm control (storm_limit, a tc flower police): the L2TE packet-type policers. */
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

/* policer @idx of the table at @access; as stock its cfg goes first */
static int ca_te_policer_write(void __iomem *ne, u32 cfg_reg, u32 cfg, u32 access, unsigned int idx,
			       const struct ca_te_bucket *b)
{
	u32 w[3];
	int ret;

	writel(cfg | FIELD_PREP(CA_TE_POL_MODE, b->mode), ne + cfg_reg);
	ret = ca_te_access(ne, access, idx, w, 3);
	if (ret)
		return ret;
	w[0] = ca_te_rate_word(b->rate, b->burst);
	w[1] = FIELD_PREP(CA_TE_BURST_HI, b->burst >> 6) | FIELD_PREP(CA_TE_PIR_FRAC, b->rate % 1000) |
	       FIELD_PREP(CA_TE_PIR_INT, b->rate / 1000);
	w[2] = (w[2] & ~CA_TE_POL_PBS) | FIELD_PREP(CA_TE_POL_PBS, b->peak_burst);
	return ca_te_access(ne, access, CA_NI_IND_ACCESS_WR | idx, w, 3);
}

static int ca_te_policer_set(void __iomem *ne, unsigned int port, u32 kbps)
{
	struct ca_te_bucket b = ca_te_policer_bucket(kbps);

	return ca_te_policer_write(ne, CA_TE_POL_CFG(port),
				   readl(ne + CA_TE_POL_CFG(port)) & ~(CA_TE_POL_MODE | CA_TE_POL_PPS),
				   CA_TE_POL_ACCESS, port, &b);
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

/* a packet-type policer: the rule that holds it, and what it booted with (read once, before the first limit) */
struct ca_te_storm {
	bool	used, saved;
	u8	port, storm;
	u32	cfg, w[3];
};

static struct ca_te_storm ca_te_storms[CA_TE_PKT_POLICERS];	/* one NE per SoC, under rtnl */

/* -> the packet-type policer of @storm's frames entering @port, as the ILPB group and the map row name it */
static int ca_te_storm_policer(void __iomem *ne, unsigned int port, enum eth_storm storm)
{
	u32 class = storm == ETH_STORM_BROADCAST ? CA_NI_L2FE_NKPOL_BROADCAST : CA_NI_L2FE_NKPOL_UNKNOWN_UC;
	u32 ilpb[5], id;
	int ret;

	ret = ca_te_access(ne, CA_NI_L2FE_ILPB_ACCESS, port, ilpb, 5);
	if (!ret)
		ret = ca_te_access(ne, CA_NI_L2FE_NKPOL_MAP_ACCESS,
				   FIELD_GET(CA_NI_L2FE_ILPB_D3_POL_GRP, ilpb[3]) << 2 | class, &id, 1);
	if (ret)
		return ret;
	id = FIELD_GET(CA_NI_L2FE_NKPOL_ID, id);
	return id == CA_TE_PKT_NONE ? -EOPNOTSUPP : (int)id;
}

static int ca_te_storm_set(void __iomem *ne, unsigned int id, const struct eth_police *limit)
{
	struct ca_te_bucket b = { limit->rate, 1, 1, CA_TE_MODE_ON };	/* stock's bursts for a kbps limit */

	if (limit->pps) {	/* the policer passes the sum of both buckets */
		b.burst = clamp(limit->burst_pkt, 1u, 0xfffu);
		b.peak_burst = 0;
	}
	if (limit->rate >= CA_TE_RATE_OFF)
		b = ca_te_policer_bucket(0);
	return ca_te_policer_write(ne, CA_TE_PKT_CFG(id),
				   (readl(ne + CA_TE_PKT_CFG(id)) &
				    ~(CA_TE_POL_MODE | CA_TE_POL_PPS | CA_TE_POL_OVERHEAD)) |
				   FIELD_PREP(CA_TE_POL_PPS, limit->pps) |
				   FIELD_PREP(CA_TE_POL_OVERHEAD, limit->overhead), CA_TE_PKT_ACCESS, id, &b);
}

/* policer @id back to its boot words and free, even when the write fails: tc forgets the rule and never retries */
static int ca_te_storm_release(struct cortina_ni *ni, unsigned int id)
{
	void __iomem *ne = ni->win[CA_NI_WIN_NI];
	struct ca_te_storm *s = &ca_te_storms[id];
	int ret;

	s->used = false;
	writel(s->cfg, ne + CA_TE_PKT_CFG(id));
	ret = ca_te_access(ne, CA_TE_PKT_ACCESS, CA_NI_IND_ACCESS_WR | id, s->w, 3);
	if (ret)
		dev_err(ni->dev, "storm policer %u: its boot limit was not written back (%d)\n", id, ret);
	return ret;
}

/* Ports 4 to 6 share one group (stock's ILPB): one of them holds its policers at a time. */
int cortina_ni_storm_limit(void *owner, unsigned int port, enum eth_storm storm, const struct eth_police *limit)
{
	struct cortina_ni *ni = owner;
	void __iomem *ne = ni->win[CA_NI_WIN_NI];
	struct ca_te_storm *s;
	bool first;
	int id, ret;

	ASSERT_RTNL();
	if (!limit) {	/* found without the hardware: a table that does not answer must not keep the policer */
		for (id = 0; id < CA_TE_PKT_POLICERS; id++) {
			s = &ca_te_storms[id];
			if (s->used && s->port == port && s->storm == storm)
				return ca_te_storm_release(ni, id);
		}
		return 0;
	}
	if (limit->overhead > FIELD_MAX(CA_TE_POL_OVERHEAD))
		return -EOPNOTSUPP;
	id = ca_te_storm_policer(ne, port, storm);
	if (id < 0)
		return id;
	s = &ca_te_storms[id];
	if (s->used && s->port != port) {
		dev_info(ni->dev, "port %u: storm policer %d is port %u's\n", port, id, s->port);
		return -EBUSY;
	}
	ret = 0;
	if (!s->saved) {
		s->cfg = readl(ne + CA_TE_PKT_CFG(id));
		ret = ca_te_access(ne, CA_TE_PKT_ACCESS, id, s->w, 3);
		s->saved = !ret;
	}
	if (!ret) {
		first = !s->used;
		s->used = true;
		s->port = port;
		s->storm = storm;
		ret = ca_te_storm_set(ne, id, limit);
		if (ret && first)	/* tc keeps no rule: no removal will come */
			ca_te_storm_release(ni, id);
	}
	if (ret)
		dev_err(ni->dev, "port %u: storm policer %d did not answer (%d)\n", port, id, ret);
	return ret;
}
