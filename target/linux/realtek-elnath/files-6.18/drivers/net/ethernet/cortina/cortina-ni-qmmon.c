// SPDX-License-Identifier: GPL-2.0
/* TIER: FAMILY */
/* The NE's L3QM no-buffer watch (stock aal_l3qm_ne_int_*) on eth_voq_watch.h: the QM interrupt behind the NE
 * sub-controller, the L3TE egress PM counters, the VOQ drain, and the QM ports stock watches. Enabled by the NI
 * node's DT child "qm-monitor". */
#include <linux/bitfield.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>

#include "cortina-access.h"
#include "cortina-ni.h"
#include "eth_row_bits.h"
#include "eth_voq_watch.h"

#define QMMON_FIRST_PORT	8	/* physical ports 0..7 = QM ports 8..15 */
#define QMMON_PHY_PORTS		8
#define QMMON_PUC_PORTS		16	/* PUC ports 1..15 = QM ports 17..31 */

struct cortina_qmmon {
	struct cortina_ni	*ni;
	struct eth_voq_watch	w;
	u32			ictl_bit;	/* the QM line of the NE interrupt sub-controller */
	u32			deepq_ports;	/* physical ports whose egress goes through the deep queue */
};

static void __iomem *qmmon_ne(struct cortina_qmmon *m)
{
	return m->ni->win[CA_NI_WIN_NI];
}

static void qmmon_rmw(void __iomem *reg, u32 clr, u32 set)
{
	writel((readl(reg) & ~clr) | set, reg);
}

/* off: masked and acknowledged, and the watch that follows drops at the tail (stock sets it each pass) */
static void qmmon_arm(void *ctx, bool on)
{
	struct cortina_qmmon *m = ctx;

	writel(on ? CA_NI_QM_INT_NO_BUF : 0, qmmon_ne(m) + CA_NI_QM_INT_SRCE);
	if (on)
		return;
	writel(CA_NI_QM_INT_NO_BUF, qmmon_ne(m) + CA_NI_QM_INT_SRC);
	qmmon_rmw(qmmon_ne(m) + CA_NI_L3TE_GLB_CTRL, 0, CA_NI_L3TE_GLB_TAILDROP_EN);
}

static int qmmon_count(void *ctx, unsigned int port, unsigned int cos, u32 *a, u32 *b)
{
	struct cortina_qmmon *m = ctx;
	void __iomem *ne = qmmon_ne(m);
	int ret;

	ret = ca_ni_access_go(ne + CA_NI_L3TE_PM_ACCESS,
			      CA_NI_IND_ACCESS_GO | (CA_NI_L3TE_PM_EGRESS_VOQ + port * ETH_VOQ_COS + cos), NULL);
	if (ret) {
		dev_warn_ratelimited(m->ni->dev, "QM port %u cos %u: PM read timed out\n", port, cos);
		return ret;
	}
	*a = readl(ne + CA_NI_L3TE_PM_DATA0);
	*b = readl(ne + CA_NI_L3TE_PM_DATA1);
	return 0;
}

static void qmmon_drain(void *ctx, unsigned int port, unsigned int cos)
{
	struct cortina_qmmon *m = ctx;
	void __iomem *ne = qmmon_ne(m);
	u32 busy = BIT((port % 4) * 8 + cos), v;
	int ret;

	qmmon_rmw(ne + CA_NI_QM_RMU0_CTRL, CA_NI_QM_VOQ_DROP_CLR,
		  CA_NI_QM_VOQ_DROP_EN | FIELD_PREP(CA_NI_QM_VOQ_DROP_IDX, port * ETH_VOQ_COS + cos));
	qmmon_rmw(ne + CA_NI_QM_VOQ_EN(port), CA_NI_QM_VOQ_FLUSH_COS,
		  CA_NI_QM_VOQ_FLUSH | FIELD_PREP(CA_NI_QM_VOQ_FLUSH_COS, cos));
	ret = readl_poll_timeout(ne + CA_NI_QM_VOQ_STATUS(port / 4), v, !(v & busy), 10, 40000);
	qmmon_rmw(ne + CA_NI_QM_VOQ_EN(port), CA_NI_QM_VOQ_FLUSH, 0);
	qmmon_rmw(ne + CA_NI_QM_RMU0_CTRL, CA_NI_QM_VOQ_DROP_CLR, 0);
	dev_warn_ratelimited(m->ni->dev, "QM port %u cos %u stuck: flushed%s (%u before)\n",
			     port, cos, ret ? ", still not empty" : "", m->w.drains);
}

/* any VOQ of a deep-queue port at egress weight 0 (stock aal_l2_tm_es_weight_ratio_get) */
static bool qmmon_deepq_strict(struct cortina_qmmon *m, unsigned int port)
{
	unsigned int cos;

	for (cos = 0; cos < ETH_VOQ_COS; cos++) {
		u32 w = readl(qmmon_ne(m) + CA_NI_L2TM_ES_SCH_CFG(port) + 4 + (cos / 4) * 4);

		if (!((w >> ((cos % 4) * 8)) & 0xff))
			return true;
	}
	return false;
}

/* any valid PUC VOQ map entry of @puc whose third field is 0 (stock aal_puc_port_voq_map_get); the row's
 * lowest word is the highest data register */
static bool qmmon_puc_strict(struct cortina_qmmon *m, unsigned int puc)
{
	void __iomem *acc = m->ni->win[CA_NI_WIN_PON] + CA_PON_PUC_VOQ_MAP_ACCESS;
	unsigned int cos, i;
	u32 row[5];

	if (ca_ni_access_go(acc, CA_NI_IND_ACCESS_GO | puc, NULL)) {
		dev_warn_ratelimited(m->ni->dev, "PUC VOQ map %u: access timed out\n", puc);
		return false;
	}
	for (i = 0; i < ARRAY_SIZE(row); i++)
		row[i] = readl(acc + 4 * (ARRAY_SIZE(row) - i));
	for (cos = 0; cos < ETH_VOQ_COS; cos++)
		if (eth_row_get(row, 8 + 9 * cos, 1) && !eth_row_get(row, 80 + 8 * cos, 8))
			return true;
	return false;
}

/* stock's watched set: a physical port through the deep queue, else by its PUC map; PUC ports 1..15 */
static bool qmmon_watched(void *ctx, unsigned int port)
{
	struct cortina_qmmon *m = ctx;
	bool puc = m->ni->win[CA_NI_WIN_PON] && ca_soc_has(CA_PON_PUC_VOQ_MAP_ACCESS);
	unsigned int phy = port - QMMON_FIRST_PORT;

	if (port >= QMMON_FIRST_PORT && phy < QMMON_PHY_PORTS)
		return (m->deepq_ports & BIT(phy)) ? qmmon_deepq_strict(m, phy) :
		       puc && qmmon_puc_strict(m, QMMON_PUC_PORTS + phy);
	return puc && port > QMMON_PUC_PORTS && qmmon_puc_strict(m, port - QMMON_PUC_PORTS);
}

static const struct eth_voq_watch_ops qmmon_ops = {
	.watched = qmmon_watched,
	.count = qmmon_count,
	.drain = qmmon_drain,
	.arm = qmmon_arm,
};

static irqreturn_t qmmon_isr(int irq, void *data)
{
	struct cortina_qmmon *m = data;
	void __iomem *ictl = m->ni->win[CA_NI_WIN_NE_INTR];

	if (!(readl(ictl + CA_NE_ICTL_STATUS) & m->ictl_bit))
		return IRQ_NONE;
	eth_voq_watch_kick(&m->w);
	writel(m->ictl_bit, ictl + CA_NE_ICTL_STATUS);
	return IRQ_HANDLED;
}

static void qmmon_stop(void *data)
{
	struct cortina_qmmon *m = data;

	qmmon_rmw(m->ni->win[CA_NI_WIN_NE_INTR] + CA_NE_ICTL_ENABLE, m->ictl_bit, 0);
	eth_voq_watch_stop(&m->w);
}

int cortina_ni_qmmon_probe(struct cortina_ni *ni)
{
	struct device_node *np = of_get_child_by_name(ni->dev->of_node, "qm-monitor");
	struct cortina_qmmon *m;
	u32 line;
	int irq, ret;

	if (!np)
		return 0;
	if (!ca_soc_has(CA_NI_L3TE_PM_ACCESS) || !ni->win[CA_NI_WIN_NE_INTR]) {
		of_node_put(np);
		return dev_err_probe(ni->dev, -ENODEV, "qm-monitor: no L3TE PM counters or NE interrupt window here\n");
	}
	m = devm_kzalloc(ni->dev, sizeof(*m), GFP_KERNEL);
	if (!m) {
		of_node_put(np);
		return -ENOMEM;
	}
	ret = of_property_read_u32(np, "cortina,ictl-line", &line);
	if (!ret)
		ret = of_property_read_u32(np, "cortina,deep-q-ports", &m->deepq_ports);
	irq = ret ? ret : of_irq_get(np, 0);
	of_node_put(np);
	if (irq <= 0 || line > 31)
		return dev_err_probe(ni->dev, irq < 0 ? irq : -EINVAL, "qm-monitor: bad DT node\n");

	m->ni = ni;
	m->ictl_bit = BIT(line);
	eth_voq_watch_init(&m->w, &qmmon_ops, m);
	ret = devm_add_action_or_reset(ni->dev, qmmon_stop, m);
	if (ret)
		return ret;
	ret = devm_request_irq(ni->dev, irq, qmmon_isr, IRQF_SHARED, "cortina-ni-qm", m);
	if (ret)
		return dev_err_probe(ni->dev, ret, "qm-monitor: irq %d\n", irq);
	qmmon_rmw(ni->win[CA_NI_WIN_NE_INTR] + CA_NE_ICTL_ENABLE, 0, m->ictl_bit);
	dev_info(ni->dev, "qm-monitor: irq %d, NE line %u, deep-queue ports 0x%02x\n", irq, line, m->deepq_ports);
	return 0;
}
