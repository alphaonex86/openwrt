// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CORE, not in the STRICT subset */
/*
 * gpon_olt_node_net.c -- the PON node link session (gpon_olt_node.c) on the standard packet interface: the node's
 * EtherType frames from its netdev feed it, a 100 ms tick retries and rediscovers, /proc/gpon_olt_node shows it.
 * Until the netdev registers the link waits and says so once. One node per host. Each ONU the node lists gets one
 * OMCI engine (gpon_olt_omci.c), allocated when it comes up and freed when it goes (a work item: the node reports
 * under the lock), its messages carried by the node link.
 */
#include <linux/etherdevice.h>
#include <linux/jiffies.h>
#include <linux/leds.h>
#include <linux/moduleparam.h>
#include <linux/netdevice.h>
#include <linux/proc_fs.h>
#include <linux/device/faux.h>
#include <linux/wait.h>
#include <linux/seq_file.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/timer.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include "eth_stat_table.h"
#include "gpon_olt_node.h"
#include "gpon_sn.h"
#include "gpon_olt_omci.h"
#include "gpon_olt_pon.h"

#include "gpon_olt_upgrade.h"

#define TICK_MS	100
#define SERVICE_MAX_KBPS	1024000	/* the stock default line profile's DBA maximum */
#define I2C_WAIT_MS	20000	/* past the two requests of a read, each given up by the link after 9 s */

static const char *netdev;
static struct led_trigger *onu_lamp;

static struct {
	spinlock_t lock;
	struct timer_list tick;
	struct net_device *dev;		/* held while attached */
	struct net_device *pon;		/* pon0, once registered: never unregistered */
	struct gpon_olt_node link;
	atomic64_t tx_fail;
	struct gpon_olt_upgrade upgrade;
	struct {	/* the serial last up at an index and its download, past the engine freed while it reboots */
		u8 sn[8];
		struct gpon_olt_fwdl dl;
	} image[GPON_OLT_NODE_ONUS];
	const struct gpon_olt_node_step *steps;
	unsigned int n_steps;
	bool laser_off;			/* asked by the laser parameter */
	bool lamp;			/* what onu_lamp shows */
	struct work_struct eng_work;
	bool served[GPON_OLT_NODE_ONUS];	/* its T-CONT and GEM port are open on the node */
	wait_queue_head_t i2c_wq;
	struct {
		struct gpon_olt_omci *eng;
		bool up;
	} onu[GPON_OLT_NODE_ONUS];
} nd;

static u32 now_ms(void)
{
	return jiffies_to_msecs(jiffies);
}

/* ---- the OMCI engines, under nd.lock ---- */

static int eng_omci_tx(void *sh, u8 onu_id, const u8 *pdu, unsigned int len)
{
	int err = gpon_olt_node_omci_tx(&nd.link, onu_id, pdu, len);

	if (err)
		net_warn_ratelimited("gpon_olt_node: ONU %u: OMCI not queued (%d), its engine retries\n", onu_id, err);
	return err;
}

static void eng_unsupported(void *sh, const char *kind, int cls, u32 val, const char *want, const u8 *data,
			    unsigned int len)
{
	net_warn_ratelimited("gpon_olt_node: %s: unsupported class %d value 0x%x, expected %s\n", kind, cls, val, want);
}

static const struct gpon_olt_omci_ops eng_ops = { .omci_tx = eng_omci_tx, .unsupported = eng_unsupported };

/* Every serial the node finds is admitted: the stock G01's automatic authorization. */
static bool node_admit(void *sh, const u8 sn[8])
{
	pr_info("gpon_olt_node: ONU %4phN%4phN found, admitted\n", sn, sn + 4);
	return true;
}

/* The routing ONUs' settings (gpon_olt_hgu.h) by serial: they outlive the engine, and the index the node gives. */
struct node_hgu {
	struct node_hgu *next;
	u8 sn[8];
	struct gpon_olt_hgu_conf conf;
};

static struct node_hgu *node_hgus;	/* under nd.lock */

/* -> the link pointing at @sn's settings, or at the list's end */
static struct node_hgu **node_hgu_find(const u8 *sn)
{
	struct node_hgu **p = &node_hgus;

	while (*p && memcmp((*p)->sn, sn, 8))
		p = &(*p)->next;
	return p;
}

/* index @index's engine takes what @sn was set to */
static void node_hgu_load(unsigned int index, const u8 *sn)
{
	const struct node_hgu *h = *node_hgu_find(sn);

	if (nd.onu[index].eng)
		gpon_olt_omci_hgu_load(nd.onu[index].eng, h ? &h->conf : NULL);
}

/* "<item> clear" | "<item> <key>=<value> ...": kept for @sn, and sent when it is up. @fresh, zeroed, is taken when the
 * serial had none; the caller frees what comes back in it -> 0 or -EINVAL */
static int node_hgu_set(const u8 *sn, char *args, struct node_hgu **fresh)
{
	struct node_hgu **at, *h;
	unsigned int i;
	bool changed;
	int item;

	spin_lock_bh(&nd.lock);
	at = node_hgu_find(sn);
	if (!*at) {
		memcpy((*fresh)->sn, sn, 8);
		*at = *fresh;
		*fresh = NULL;
	}
	h = *at;
	item = gpon_olt_hgu_parse(&h->conf, args, &changed);
	for (i = 0; item >= 0 && i < GPON_OLT_NODE_ONUS; i++)
		if (nd.onu[i].up && nd.onu[i].eng && !memcmp(nd.link.sn[i], sn, 8)) {
			gpon_olt_omci_hgu_load(nd.onu[i].eng, &h->conf);
			gpon_olt_omci_hgu_ask(nd.onu[i].eng, (unsigned int)item, changed);
		}
	if (!h->conf.set) {	/* nothing left to keep */
		*at = h->next;
		h->next = *fresh;
		*fresh = h;
	}
	spin_unlock_bh(&nd.lock);
	return item < 0 ? item : 0;
}

static void node_onu_up(void *sh, u16 index, const u8 sn[8])
{
	node_hgu_load(index, sn);	/* an engine kept across a quick down and up */
	nd.onu[index].up = true;
	pr_info("gpon_olt_node: ONU %4phN%4phN up at index %u\n", sn, sn + 4, index);
	if (nd.onu[index].eng)	/* down and up before the work ran: a new ONU-ID or another serial */
		gpon_olt_omci_start(nd.onu[index].eng, now_ms());
	schedule_work(&nd.eng_work);
}

static void node_onu_down(void *sh, u16 index)
{
	nd.onu[index].up = false;
	if (nd.onu[index].eng)
		gpon_olt_omci_stop(nd.onu[index].eng);
	pr_info("gpon_olt_node: ONU index %u down\n", index);
	if (nd.onu[index].eng)
		nd.image[index].dl = nd.onu[index].eng->fwdl;
	schedule_work(&nd.eng_work);
}

static void node_omci_rx(void *sh, u16 index, const u8 *pdu, unsigned int len)
{
	if (nd.onu[index].eng)
		gpon_olt_omci_rx(nd.onu[index].eng, pdu, len, now_ms());
}

static void node_image_up(void *sh, u16 index, const u8 sn[8])
{
	if (memcmp(nd.image[index].sn, sn, 8)) {	/* another ONU: nothing of the old one's download */
		memcpy(nd.image[index].sn, sn, 8);
		memset(&nd.image[index].dl, 0, sizeof(nd.image[index].dl));
		if (nd.onu[index].eng)
			gpon_olt_omci_download_inherit(nd.onu[index].eng, &nd.image[index].dl);
	}
	node_onu_up(sh, index, sn);
}

static const struct gpon_olt_node_ops node_ops = {
	.admit = node_admit, .onu_up = node_image_up, .onu_down = node_onu_down, .omci_rx = node_omci_rx,
};

/* The PON lamp, as stock's gpondev counts it: lit from the first ONU in service until the last one leaves. */
static void node_lamp(bool link)
{
	bool lit = false;
	unsigned int i;

	for (i = 0; link && i < GPON_OLT_NODE_ONUS; i++)
		lit |= nd.onu[i].eng && nd.onu[i].eng->online;
	if (lit == nd.lamp)
		return;
	nd.lamp = lit;
	led_trigger_event(onu_lamp, lit ? LED_FULL : LED_OFF);
}

/* An engine for each index up, none for an index down: RAM follows the ONUs. */
static void node_eng_work(struct work_struct *w)
{
	unsigned int i;

	for (i = 0; i < GPON_OLT_NODE_ONUS; i++) {
		struct gpon_olt_omci *e = NULL;
		struct gpon_olt_profile prof;
		bool want;

		spin_lock_bh(&nd.lock);
		want = nd.onu[i].up && !nd.onu[i].eng;
		if (!nd.onu[i].up && nd.onu[i].eng) {
			e = nd.onu[i].eng;
			nd.onu[i].eng = NULL;
		}
		spin_unlock_bh(&nd.lock);
		vfree(e);
		if (!want)
			continue;
		e = vzalloc(sizeof(*e));
		if (!e) {
			pr_err("gpon_olt_node: no memory for ONU index %u's OMCI engine: it stays unprovisioned\n", i);
			continue;
		}
		gpon_olt_profile_default(&prof);
		gpon_olt_node_profile(&prof, (u16)i);
		spin_lock_bh(&nd.lock);
		if (nd.onu[i].up && !nd.onu[i].eng) {
			gpon_olt_omci_init(e, &eng_ops, NULL, (u8)i, &prof);
			nd.onu[i].eng = e;
			gpon_olt_omci_download_inherit(nd.onu[i].eng, &nd.image[i].dl);
			e = NULL;
			node_hgu_load(i, nd.link.sn[i]);
			gpon_olt_omci_start(nd.onu[i].eng, now_ms());
		}
		spin_unlock_bh(&nd.lock);
		vfree(e);
	}
}

static void node_send(struct net_device *dev, const u8 *frame, unsigned int len)
{
	struct sk_buff *skb = alloc_skb(LL_RESERVED_SPACE(dev) + len, GFP_ATOMIC);

	if (!skb) {
		atomic64_inc(&nd.tx_fail);
		net_warn_ratelimited("gpon_olt_node: no skb for a node frame\n");
		return;
	}
	skb_reserve(skb, LL_RESERVED_SPACE(dev));
	skb_put_data(skb, frame, len);
	skb_reset_mac_header(skb);
	skb->dev = dev;
	skb->protocol = htons(GPON_OLT_NODE_ETH_P);
	if (dev_queue_xmit(skb) != NET_XMIT_SUCCESS) {
		atomic64_inc(&nd.tx_fail);
		net_warn_ratelimited("gpon_olt_node: %s refused a node frame\n", dev->name);
	}
}

/* The service of each ONU whose OMCI is done, opened once and again when it comes back; a full queue: the next tick. */
static void node_serve(void)
{
	unsigned int i;

	for (i = 0; i < GPON_OLT_NODE_ONUS; i++) {
		if (!nd.onu[i].eng || !nd.onu[i].eng->online)
			nd.served[i] = false;
		else if (!nd.served[i])
			nd.served[i] = !gpon_olt_node_service(&nd.link, (u16)i, SERVICE_MAX_KBPS);
	}
}

/* One frame from the node or a tick (@rx NULL), under the lock; the answer goes out after it, never under it. */
static void node_step(const u8 *rx, unsigned int rx_len)
{
	u8 tx[GPON_OLT_NODE_TX_LEN];
	struct net_device *dev;
	unsigned int len = 0;

	spin_lock_bh(&nd.lock);
	dev = nd.dev;
	if (dev && netif_running(dev)) {
		unsigned int i;

		for (i = 0; !rx && i < GPON_OLT_NODE_ONUS; i++)
			if (nd.onu[i].eng)
				gpon_olt_omci_tick(nd.onu[i].eng, now_ms());
		len = gpon_olt_node_poll(&nd.link, rx, rx_len, now_ms(), tx);
		dev_hold(dev);
	} else {
		dev = NULL;
	}
	if (dev && !rx)
		node_serve();
	if (nd.link.note) {
		if (!strcmp(nd.link.note, "node shell"))
			pr_info("gpon_olt_node: node: %s\n", nd.link.text);
		else
			pr_warn("gpon_olt_node: %s (step %u of %u)\n", nd.link.note, nd.link.step, nd.link.n_steps);
		nd.link.note = NULL;
	}
	if (!rx)
		node_lamp(dev);
	spin_unlock_bh(&nd.lock);
	wake_up(&nd.i2c_wq);
	if (!dev)
		return;
	if (len)
		node_send(dev, tx, len);
	dev_put(dev);
}

static int node_rcv(struct sk_buff *skb, struct net_device *dev, struct packet_type *pt, struct net_device *orig)
{
	skb = skb_share_check(skb, GFP_ATOMIC);
	if (!skb)
		return NET_RX_DROP;
	if (dev == READ_ONCE(nd.dev) && !skb_linearize(skb)) {
		skb_push(skb, ETH_HLEN);	/* the session reads whole frames, header included */
		node_step(skb->data, skb->len);
	}
	kfree_skb(skb);
	return NET_RX_SUCCESS;
}

static struct packet_type node_pt = {
	.type = cpu_to_be16(GPON_OLT_NODE_ETH_P),
	.func = node_rcv,
};

/* Every other frame on the node's netdev is the PON's: pon0 is its data port, bridged in its place. */
static rx_handler_result_t node_rx_handler(struct sk_buff **pskb)
{
	struct net_device *pon = READ_ONCE(nd.pon);
	struct sk_buff *skb = *pskb;

	if (skb->protocol == htons(GPON_OLT_NODE_ETH_P) || !pon)
		return RX_HANDLER_PASS;		/* to node_rcv */
	if (!netif_running(pon)) {
		dev_core_stats_rx_dropped_inc(pon);
		kfree_skb(skb);
		return RX_HANDLER_CONSUMED;
	}
	skb = skb_share_check(skb, GFP_ATOMIC);
	*pskb = skb;
	if (!skb) {
		dev_core_stats_rx_dropped_inc(pon);
		return RX_HANDLER_CONSUMED;
	}
	skb->dev = pon;
	if (ether_addr_equal(eth_hdr(skb)->h_dest, pon->dev_addr))
		skb->pkt_type = PACKET_HOST;
	dev_sw_netstats_rx_add(pon, skb->len + ETH_HLEN);
	return RX_HANDLER_ANOTHER;
}

/* under RCU, as every transmit: the node's netdev outlives it. No bridged host talks to the node link. */
static int node_pon_xmit(struct sk_buff *skb)
{
	struct net_device *dev = READ_ONCE(nd.dev);
	int rc;

	if (!dev || eth_hdr(skb)->h_proto == htons(GPON_OLT_NODE_ETH_P)) {
		kfree_skb(skb);
		return -ENXIO;
	}
	skb->dev = dev;
	rc = dev_queue_xmit(skb);	/* net_xmit_eval() evaluates its argument twice */
	return net_xmit_eval(rc);
}

static struct net_device *node_pon_lower(void)
{
	return READ_ONCE(nd.dev);
}

static void node_pon_registered(struct net_device *ndev)
{
	WRITE_ONCE(nd.pon, ndev);
}

static const struct gpon_olt_pon_path node_pon_path = {
	.xmit = node_pon_xmit, .lower = node_pon_lower, .registered = node_pon_registered,
};

static void node_tick(struct timer_list *t)
{
	node_step(NULL, 0);
	mod_timer(&nd.tick, jiffies + msecs_to_jiffies(TICK_MS));
}

/* ---- the PON netdev pon0 (gpon_olt_pon.c): carrier while the node is ready, its optical module read there ---- */

/* under nd.lock */
static bool node_ready(void)
{
	return nd.dev && netif_running(nd.dev) && nd.link.state == GPON_OLT_NODE_READY;
}

static int node_pon_link_up(void *chip, unsigned int link)
{
	bool up;

	spin_lock_bh(&nd.lock);
	up = node_ready();
	spin_unlock_bh(&nd.lock);
	return up;
}

static const struct eth_stat node_pon_stats[] = {
#define S(f) ETH_STAT(struct gpon_olt_node, f)
	S(tx), S(replies), S(refused), S(timeouts), S(lost), S(stray), S(avc), S(queue_full), S(omci_tx), S(omci_rx),
	S(onus_found), S(onus_up), S(onus_down),
#undef S
};

static void node_pon_read_stats(void *chip, unsigned int link, u64 *data)
{
	spin_lock_bh(&nd.lock);
	eth_stat_values(data, &nd.link, node_pon_stats, ARRAY_SIZE(node_pon_stats));
	spin_unlock_bh(&nd.lock);
}

static int node_i2c_result(u8 *buf)
{
	int rc;

	spin_lock_bh(&nd.lock);
	rc = gpon_olt_node_i2c_result(&nd.link, buf);
	spin_unlock_bh(&nd.lock);
	return rc;
}

/* ethtool holds the RTNL: one read at a time */
static int node_pon_module_read(void *chip, unsigned int link, u8 addr, u8 off, u8 *buf, unsigned int len)
{
	int rc;

	BUILD_BUG_ON(GPON_OLT_PON_MODULE_CHUNK > GPON_OLT_NODE_I2C_MAX);
	spin_lock_bh(&nd.lock);
	rc = node_ready() ? gpon_olt_node_i2c_read(&nd.link, addr, off, len) : -ENOLINK;
	spin_unlock_bh(&nd.lock);
	if (rc)
		return rc;
	node_step(NULL, 0);	/* sent now, not at the next tick */
	if (!wait_event_timeout(nd.i2c_wq, (rc = node_i2c_result(buf)) != -EINPROGRESS, msecs_to_jiffies(I2C_WAIT_MS)))
		return -ETIMEDOUT;
	return rc < 0 ? rc : 0;
}

static const struct gpon_olt_pon_chip node_pon = {
	.link_up = node_pon_link_up, .stats = node_pon_stats, .n_stats = ARRAY_SIZE(node_pon_stats),
	.read_stats = node_pon_read_stats, .module_read = node_pon_module_read,
};

static int node_pon_probe(struct faux_device *fdev)
{
	return gpon_olt_pon_register(&fdev->dev, &node_pon, NULL, 1);
}

static const struct faux_device_ops node_pon_ops = { .probe = node_pon_probe };

static int node_event(struct notifier_block *nb, unsigned long event, void *ptr)
{
	struct net_device *dev = netdev_notifier_info_to_dev(ptr);
	int err;

	if (strcmp(dev->name, netdev))
		return NOTIFY_DONE;
	if (event == NETDEV_UNREGISTER && nd.dev == dev)
		netdev_rx_handler_unregister(dev);	/* it sleeps: before the lock */
	spin_lock_bh(&nd.lock);
	if (event == NETDEV_REGISTER && !nd.dev) {
		dev_hold(dev);
		WRITE_ONCE(nd.dev, dev);
		if (gpon_olt_node_init(&nd.link, &node_ops, NULL, dev->dev_addr, nd.steps, nd.n_steps))
			pr_err("gpon_olt_node: node link refused its ops\n");	/* a build defect: node_ops is complete */
		gpon_olt_node_laser(&nd.link, gpon_olt_node_laser_pin, !nd.laser_off);
		pr_info("gpon_olt_node: on %s, seeking the node\n", dev->name);
	} else if (event == NETDEV_UNREGISTER && nd.dev == dev) {
		unsigned int i;

		for (i = 0; i < GPON_OLT_NODE_ONUS; i++)
			if (nd.onu[i].up)
				node_onu_down(NULL, (u16)i);
		WRITE_ONCE(nd.dev, NULL);
		dev_put(dev);
		pr_warn("gpon_olt_node: %s gone, the node link is down\n", dev->name);
	}
	spin_unlock_bh(&nd.lock);
	if (event == NETDEV_REGISTER && nd.dev == dev) {
		err = netdev_rx_handler_register(dev, node_rx_handler, NULL);
		if (err)
			pr_err("gpon_olt_node: %s: no receive handler (%d): pon0 receives nothing\n", dev->name, err);
	}
	return NOTIFY_DONE;
}

static int node_upgrade_start(void *sh, const u8 sn[8], const u8 *image, u32 len)
{
	unsigned int i;
	int rc = -ENOENT;

	spin_lock_bh(&nd.lock);
	for (i = 0; i < GPON_OLT_NODE_ONUS && (rc == -ENOENT || rc == -ENOTCONN); i++)
		if (!memcmp(nd.image[i].sn, sn, 8))
			rc = nd.onu[i].up && nd.onu[i].eng ? gpon_olt_omci_download(nd.onu[i].eng, image, len) : -ENOTCONN;
	spin_unlock_bh(&nd.lock);
	return rc;
}

static int node_upgrade_onu(void *sh, unsigned int slot, struct gpon_olt_upgrade_onu *onu)
{
	const struct gpon_olt_omci *e;

	if (slot >= GPON_OLT_NODE_ONUS)
		return -1;
	spin_lock_bh(&nd.lock);
	e = nd.onu[slot].up ? nd.onu[slot].eng : NULL;
	if (!e)
		gpon_olt_fwdl_expire(&nd.image[slot].dl, now_ms());
	memcpy(onu->sn, nd.image[slot].sn, 8);
	onu->online = e && e->online;
	onu->dl = e ? e->fwdl : nd.image[slot].dl;
	spin_unlock_bh(&nd.lock);
	return gpon_sn_is_set(onu->sn);
}

static const struct gpon_olt_upgrade_ops node_upgrade_ops = { .start = node_upgrade_start, .onu = node_upgrade_onu };

static struct notifier_block node_nb = { .notifier_call = node_event };

static const char *const laser_state[] = { "unknown", "on", "off" };

/* Held here too: the link is reset when its netdev registers. */
static int laser_set(const char *val, const struct kernel_param *kp)
{
	bool on;
	int err = kstrtobool(val, &on);

	if (err)
		return err;
	if (!netdev)
		return -ENODEV;	/* no session yet */
	spin_lock_bh(&nd.lock);
	nd.laser_off = !on;
	if (nd.dev)
		gpon_olt_node_laser(&nd.link, gpon_olt_node_laser_pin, on);
	spin_unlock_bh(&nd.lock);
	return 0;
}

/* what the node accepted, not what was asked */
static int laser_get(char *buf, const struct kernel_param *kp)
{
	u8 laser = GPON_OLT_NODE_LASER_UNKNOWN;

	if (netdev) {
		spin_lock_bh(&nd.lock);
		if (nd.dev)
			laser = nd.link.laser;
		spin_unlock_bh(&nd.lock);
	}
	return sysfs_emit(buf, "%s\n", laser_state[laser]);
}

static const struct kernel_param_ops laser_ops = { .set = laser_set, .get = laser_get };
module_param_cb(laser, &laser_ops, NULL, 0644);
MODULE_PARM_DESC(laser, "the PON laser: write 1 on, 0 off (every ONU loses the light); reads the state the node accepted");

/* /proc/gpon_olt_hgu: each ONU up, then its settings (gpon_olt_omci_hgu_show()) */
static int hgu_show(struct seq_file *s, void *v)
{
	static char line[GPON_OLT_HGU_LINE];	/* under nd.lock */
	char sn[GPON_SN_TEXT_SIZE];
	unsigned int i, k;

	for (i = 0; i < GPON_OLT_NODE_ONUS; i++) {
		spin_lock_bh(&nd.lock);
		gpon_sn_format(nd.link.sn[i], sn);
		if (nd.onu[i].up)
			seq_printf(s, "onu %u sn %s\n", i, sn);
		for (k = 0; nd.onu[i].up && nd.onu[i].eng && k < GPON_OLT_HGU_ITEMS; k++)
			if (gpon_olt_omci_hgu_show(nd.onu[i].eng, i, k, line, sizeof(line)))
				seq_puts(s, line);
		spin_unlock_bh(&nd.lock);
	}
	return 0;
}

/* "hgu <SN> <item> ...", kept for a serial that is not up yet too */
static ssize_t hgu_write(struct file *f, const char __user *ubuf, size_t len, loff_t *off)
{
	struct node_hgu *fresh, *next;
	char *buf, *sn_word, *args;
	u8 sn[8];
	int rc = -EINVAL;

	if (len >= GPON_OLT_HGU_LINE)
		return -EINVAL;
	buf = memdup_user_nul(ubuf, len);
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	fresh = kzalloc(sizeof(*fresh), GFP_KERNEL);
	args = buf;
	args[strcspn(args, "\n")] = 0;
	if (!fresh) {
		rc = -ENOMEM;
	} else if (!strncmp(args, "hgu ", 4)) {
		args += 4;
		sn_word = strsep(&args, " ");
		if (args && !gpon_sn_parse(sn_word, sn))
			rc = node_hgu_set(sn, args, &fresh);
	}
	for (; fresh; fresh = next) {
		next = fresh->next;
		kfree_sensitive(fresh);
	}
	kfree_sensitive(buf);
	if (rc)
		pr_info("gpon_olt_node: ONU setting refused (%d)\n", rc);	/* not the line: it may hold a password */
	return rc ? rc : (ssize_t)len;
}

static int hgu_open(struct inode *inode, struct file *f)
{
	return single_open(f, hgu_show, NULL);
}

static const struct proc_ops hgu_proc_ops = {
	.proc_open = hgu_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = single_release,
	.proc_write = hgu_write,
};

static const char *const module_state[] = { "unknown", "inserted", "removed" };
static const char *const link_state[] = { "seeking", "configuring", "ready" };

static void node_show_copy(struct seq_file *s, struct gpon_olt_node *copy)
{
	const struct gpon_olt_node *l = copy;
	unsigned int i;
	bool attached;

	spin_lock_bh(&nd.lock);
	*copy = nd.link;
	attached = nd.dev;
	spin_unlock_bh(&nd.lock);
	if (!attached) {
		seq_printf(s, "netdev %s: not registered, no node link\n", netdev);
		return;
	}
	seq_printf(s, "netdev %s state %s step %u/%u node %pM dev_id %u\n", netdev, link_state[l->state], l->step,
		   nd.link.n_steps, l->node, l->dev_id);
	seq_printf(s, "tx %llu tx_fail %llu replies %llu refused %llu timeouts %llu lost %llu stray %llu avc %llu shell_lines %llu\n",
		   l->tx, (u64)atomic64_read(&nd.tx_fail), l->replies, l->refused, l->timeouts, l->lost, l->stray, l->avc, l->shell_lines);
	seq_printf(s, "laser %s wanted %s%s module %s\n", laser_state[l->laser], l->laser_off ? "off" : "on",
		   l->laser_refused ? " refused" : "", module_state[l->module]);
	seq_printf(s, "onus_found %llu onus_up %llu onus_down %llu omci_tx %llu omci_rx %llu queue_full %llu\n",
		   l->onus_found, l->onus_up, l->onus_down, l->omci_tx, l->omci_rx, l->queue_full);
	for (i = 0; i < GPON_OLT_NODE_ONUS; i++) {
		u8 phase, why;

		spin_lock_bh(&nd.lock);
		if (!nd.onu[i].up) {
			spin_unlock_bh(&nd.lock);
			continue;
		}
		phase = nd.onu[i].eng ? nd.onu[i].eng->phase : GPON_OLT_PH_IDLE;
		why = nd.onu[i].eng ? nd.onu[i].eng->fail.why : GPON_OLT_WHY_NONE;
		spin_unlock_bh(&nd.lock);
		seq_printf(s, "onu %u sn %4phN%4phN phase %s why %s\n", i, l->sn[i], l->sn[i] + 4, gpon_olt_phase_name(phase),
			   gpon_olt_why_name(why));
	}
}

static int node_show(struct seq_file *s, void *v)
{
	static struct gpon_olt_node copy;	/* too big for the stack: /proc reads serialised by show_mutex */
	static DEFINE_MUTEX(show_mutex);

	mutex_lock(&show_mutex);
	node_show_copy(s, &copy);
	mutex_unlock(&show_mutex);
	return 0;
}

int gpon_olt_node_net_start(const char *name, const struct gpon_olt_node_step *steps, unsigned int n_steps)
{
	int err;

	if (netdev) {
		pr_err("gpon_olt_node: one node per host, already on %s\n", netdev);
		return -EBUSY;
	}
	netdev = name;
	nd.steps = steps;
	nd.n_steps = n_steps;
	gpon_olt_pon_path_set(&node_pon_path);

	spin_lock_init(&nd.lock);
	INIT_WORK(&nd.eng_work, node_eng_work);
	init_waitqueue_head(&nd.i2c_wq);
	timer_setup(&nd.tick, node_tick, 0);
	err = register_netdevice_notifier(&node_nb);	/* replays NETDEV_REGISTER for a netdev already there */
	if (err) {
		pr_err("gpon_olt_node: netdevice notifier: %d\n", err);
		return err;
	}
	if (!proc_create_single("gpon_olt_node", 0444, NULL, node_show)) {
		unregister_netdevice_notifier(&node_nb);
		pr_err("gpon_olt_node: /proc/gpon_olt_node not created\n");
		return -ENOMEM;
	}
	if (!proc_create("gpon_olt_hgu", 0600, NULL, &hgu_proc_ops))
		pr_err("gpon_olt_node: /proc/gpon_olt_hgu not created: no routing ONU can be set\n");
	dev_add_pack(&node_pt);
	if (IS_ENABLED(CONFIG_PON_VIRT_OLT))	/* the olt-vm variant: pon0 is the virtual PON MAC's */
		pr_info("gpon_olt_node: pon0 left to the virtual OLT PON MAC\n");
	else if (!faux_device_create("gpon_olt_node", NULL, &node_pon_ops))	/* its probe said why */
		pr_err("gpon_olt_node: no PON netdev, the node link runs without it\n");
	if (!nd.dev)
		pr_warn("gpon_olt_node: no netdev %s yet: the node link waits for it\n", netdev);
	led_trigger_register_simple("gpon-olt-onu", &onu_lamp);	/* it says so itself when it fails */
	mod_timer(&nd.tick, jiffies + msecs_to_jiffies(TICK_MS));
	gpon_olt_upgrade_add(&nd.upgrade, &node_upgrade_ops, NULL);	/* it says why it failed: the link runs without */
	return 0;
}

