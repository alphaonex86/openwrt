// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CORE, not in the STRICT subset */
/* gpon_olt_pon.c -- see gpon_olt_pon.h. */
#include <linux/device.h>
#include <linux/etherdevice.h>
#include <linux/eth_netdev_contract.h>
#include <linux/ethtool.h>
#include <linux/gpio/consumer.h>
#include <linux/netdevice.h>
#include <linux/sfp.h>
#include <linux/workqueue.h>

#include "eth_stat_table.h"
#include "gpon_olt_pon.h"

#define PON_POLL_MS	1000
#define PON_DS_MBPS	2488		/* G.984.2 downstream line rate, 2488.32 Mbit/s */

struct pon_priv {
	struct net_device *ndev;
	const struct gpon_olt_pon_chip *pc;
	void *chip;
	unsigned int link;
	struct delayed_work poll;
};

static void pon_poll(struct work_struct *w)
{
	struct pon_priv *p = container_of(to_delayed_work(w), struct pon_priv, poll);
	struct net_device *ndev = p->ndev;
	int up = p->pc->link_up(p->chip, p->link);

	if (up < 0)
		return;
	if (up != netif_carrier_ok(ndev)) {
		if (up)
			netif_carrier_on(ndev);
		else
			netif_carrier_off(ndev);
	}
	schedule_delayed_work(&p->poll, msecs_to_jiffies(PON_POLL_MS));
}

static int pon_open(struct net_device *ndev)
{
	struct pon_priv *p = netdev_priv(ndev);

	schedule_delayed_work(&p->poll, 0);
	return 0;
}

static int pon_stop(struct net_device *ndev)
{
	struct pon_priv *p = netdev_priv(ndev);

	cancel_delayed_work_sync(&p->poll);
	netif_carrier_off(ndev);
	return 0;
}

static const struct gpon_olt_pon_path *pon_path;

void gpon_olt_pon_path_set(const struct gpon_olt_pon_path *path)
{
	pon_path = path;
}

static netdev_tx_t pon_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	unsigned int len = skb->len;

	if (!pon_path) {
		dev_core_stats_tx_dropped_inc(ndev);	/* no CPU data path: counted, never silent */
		dev_kfree_skb_any(skb);
	} else if (pon_path->xmit(skb)) {
		dev_core_stats_tx_dropped_inc(ndev);
	} else {
		dev_sw_netstats_tx_add(ndev, 1, len);
	}
	return NETDEV_TX_OK;
}

static int pon_setup_tc(struct net_device *ndev, enum tc_setup_type type, void *type_data)
{
	struct net_device *lower = pon_path->lower();

	if (!lower || !lower->netdev_ops->ndo_setup_tc)
		return -EOPNOTSUPP;
	return lower->netdev_ops->ndo_setup_tc(lower, type, type_data);
}

static int pon_fill_forward_path(struct net_device_path_ctx *ctx, struct net_device_path *path)
{
	struct net_device *lower = pon_path->lower();

	if (!lower)
		return -ENODEV;
	path->type = DEV_PATH_ETHERNET;
	path->dev = ctx->dev;
	ctx->dev = lower;
	return 0;
}

static const struct net_device_ops pon_netdev_ops = {
	.ndo_open = pon_open,
	.ndo_stop = pon_stop,
	.ndo_start_xmit = pon_xmit,
};

/* with a CPU data path: the lower netdev's hardware offloads the link's flows */
static const struct net_device_ops pon_path_netdev_ops = {
	.ndo_open = pon_open,
	.ndo_stop = pon_stop,
	.ndo_start_xmit = pon_xmit,
	.ndo_setup_tc = pon_setup_tc,
	.ndo_fill_forward_path = pon_fill_forward_path,
};

static int pon_get_link_ksettings(struct net_device *ndev, struct ethtool_link_ksettings *ks)
{
	ethtool_link_ksettings_zero_link_mode(ks, supported);
	ethtool_link_ksettings_zero_link_mode(ks, advertising);
	ks->base.speed = netif_carrier_ok(ndev) ? PON_DS_MBPS : SPEED_UNKNOWN;
	ks->base.duplex = netif_carrier_ok(ndev) ? DUPLEX_FULL : DUPLEX_UNKNOWN;
	ks->base.port = PORT_FIBRE;
	ks->base.autoneg = AUTONEG_DISABLE;
	return 0;
}

static int pon_get_sset_count(struct net_device *ndev, int sset)
{
	struct pon_priv *p = netdev_priv(ndev);

	return eth_stat_count(sset, p->pc->n_stats);
}

static void pon_get_strings(struct net_device *ndev, u32 sset, u8 *data)
{
	struct pon_priv *p = netdev_priv(ndev);

	eth_stat_strings(sset, data, p->pc->stats, p->pc->n_stats);
}

static void pon_get_ethtool_stats(struct net_device *ndev, struct ethtool_stats *st, u64 *data)
{
	struct pon_priv *p = netdev_priv(ndev);

	p->pc->read_stats(p->chip, p->link, data);
}

static int pon_get_regs_len(struct net_device *ndev)
{
	struct pon_priv *p = netdev_priv(ndev);

	return p->pc->n_regs ? p->pc->n_regs * sizeof(u32) : -EOPNOTSUPP;
}

static void pon_get_regs(struct net_device *ndev, struct ethtool_regs *regs, void *buf)
{
	struct pon_priv *p = netdev_priv(ndev);
	u32 *out = buf;
	unsigned int i;

	regs->version = 0;
	for (i = 0; i < p->pc->n_regs; i++)
		out[i] = p->pc->rd(p->chip, p->pc->regs[i]);
}

static int pon_module_read(struct pon_priv *p, unsigned int off, u8 *buf, unsigned int len)
{
	while (len) {
		unsigned int in_page = off % ETH_MODULE_SFF_8079_LEN;
		unsigned int n = min3(len, ETH_MODULE_SFF_8079_LEN - in_page, GPON_OLT_PON_MODULE_CHUNK);
		int err = p->pc->module_read(p->chip, p->link, off < ETH_MODULE_SFF_8079_LEN ? 0x50 : 0x51, in_page,
					     buf, n);

		if (err)
			return err;
		off += n;
		buf += n;
		len -= n;
	}
	return 0;
}

/* SFF-8472: the EEPROM page 0x50, then the diagnostics page 0x51 when the module has one at its own address. */
static int pon_get_module_info(struct net_device *ndev, struct ethtool_modinfo *info)
{
	struct pon_priv *p = netdev_priv(ndev);
	u8 id[SFP_SFF8472_COMPLIANCE - SFP_DIAGMON + 1];
	int err;

	if (!p->pc->module_read)
		return -EOPNOTSUPP;
	err = pon_module_read(p, SFP_DIAGMON, id, sizeof(id));
	if (err)
		return err;
	if (id[SFP_SFF8472_COMPLIANCE - SFP_DIAGMON] && !(id[0] & SFP_DIAGMON_ADDRMODE)) {
		info->type = ETH_MODULE_SFF_8472;
		info->eeprom_len = ETH_MODULE_SFF_8472_LEN;
	} else {
		info->type = ETH_MODULE_SFF_8079;
		info->eeprom_len = ETH_MODULE_SFF_8079_LEN;
	}
	return 0;
}

static int pon_get_module_eeprom(struct net_device *ndev, struct ethtool_eeprom *ee, u8 *data)
{
	struct pon_priv *p = netdev_priv(ndev);

	if (!p->pc->module_read)
		return -EOPNOTSUPP;
	return pon_module_read(p, ee->offset, data, ee->len);
}

static const struct ethtool_ops pon_ethtool_ops = {
	.get_regs_len = pon_get_regs_len,
	.get_regs = pon_get_regs,
	.get_link = ethtool_op_get_link,
	.get_link_ksettings = pon_get_link_ksettings,
	.get_sset_count = pon_get_sset_count,
	.get_strings = pon_get_strings,
	.get_ethtool_stats = pon_get_ethtool_stats,
	.get_module_info = pon_get_module_info,
	.get_module_eeprom = pon_get_module_eeprom,
};

int gpon_olt_pon_lasers_ready(struct device *dev)
{
	struct gpio_desc *laser = gpiod_get_index_optional(dev, "tx-disable", 0, GPIOD_ASIS);

	if (IS_ERR(laser))
		return PTR_ERR(laser);
	if (laser)
		gpiod_put(laser);
	return 0;
}

static void pon_laser_off(void *laser)
{
	gpiod_set_value_cansleep(laser, 1);
}

int gpon_olt_pon_register(struct device *dev, const struct gpon_olt_pon_chip *pc, void *chip, unsigned int n_links)
{
	struct gpio_desc *laser;
	struct net_device *ndev;
	struct pon_priv *p;
	unsigned int i;
	int ret;

	if (!pc || !pc->link_up || !pc->stats || !pc->n_stats || !pc->read_stats || (pc->n_regs && (!pc->rd || !pc->regs)))
		return dev_err_probe(dev, -EINVAL, "a PON netdev needs its link state and counters, and a read for its registers\n");
	if (pon_path && (!pon_path->xmit || !pon_path->lower || !pon_path->registered || n_links != 1))
		return dev_err_probe(dev, -EINVAL, "a CPU data path is complete and carries one PON link\n");
	for (i = 0; i < n_links; i++) {
		laser = devm_gpiod_get_index_optional(dev, "tx-disable", i, GPIOD_OUT_LOW);
		if (IS_ERR(laser))
			return dev_err_probe(dev, PTR_ERR(laser), "link %u: laser line\n", i);
		if (laser) {
			ret = devm_add_action_or_reset(dev, pon_laser_off, laser);
			if (ret)
				return ret;
		}
		ndev = devm_alloc_etherdev(dev, sizeof(*p));	/* devm_register_netdev takes only these */
		if (!ndev)
			return -ENOMEM;
		strscpy(ndev->name, "pon%d", IFNAMSIZ);
		p = netdev_priv(ndev);
		p->ndev = ndev;
		p->pc = pc;
		p->chip = chip;
		p->link = i;
		INIT_DELAYED_WORK(&p->poll, pon_poll);
		SET_NETDEV_DEV(ndev, dev);
		ndev->netdev_ops = &pon_netdev_ops;
		ndev->ethtool_ops = &pon_ethtool_ops;
		if (pon_path) {		/* a software port: the queue is the lower netdev's */
			ndev->netdev_ops = &pon_path_netdev_ops;
			ndev->hw_features |= NETIF_F_HW_TC;
			ndev->features |= NETIF_F_HW_TC;
			ndev->lltx = true;
			ndev->priv_flags |= IFF_NO_QUEUE;
			ndev->pcpu_stat_type = NETDEV_PCPU_STAT_TSTATS;
		}
		eth_hw_addr_random(ndev);
		netif_carrier_off(ndev);
		ret = eth_devm_register_netdev(dev, ndev, NULL,
					       ETH_NO_ndo_tx_timeout | ETH_NO_set_link_ksettings | ETH_NO_get_pauseparam |
					       ETH_NO_set_pauseparam | ETH_NO_get_ringparam | ETH_NO_rx_watch);
		if (ret)
			return dev_err_probe(dev, ret, "link %u: PON netdev not registered\n", i);
		if (pon_path)
			pon_path->registered(ndev);
	}
	return 0;
}
