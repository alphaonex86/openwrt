// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CORE */
/*
 * ponvirt_olt.c -- the PON MAC of a virtual OLT (an OLT board's own VM): our OLT port core (gpon_olt_port.c) over
 * an Ethernet wire (owned: no bridge or IP stack on it) whose far end is the host's splitter (dev/virt/vodn
 * --olt-vm), at frame level (ponvirt_wire.h), the twin of ponvirt.c on the ONU side. As on the ONU VMs, the VM's
 * first NIC (eth0) is the management port and the second (eth1) the wire. Every serial heard is authorized (zero
 * touch). The data path is pon0: an ONU's upstream GEM frame is received on it; a frame sent on it goes down the GEM
 * port of the ONU that sent its destination address, or of every ONU in service for a group or unknown one, so a
 * Linux bridge of pon0 and the uplink is the OLT's layer-2 service. No optics, no burst timing, no BWmap.
 */
#include <linux/etherdevice.h>
#include <linux/init.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/proc_fs.h>
#include <linux/rtnetlink.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/timer.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>

#include "gpon_olt_port.h"
#include "ponvirt_wire.h"

static char *wire = "eth1";
module_param(wire, charp, 0444);
MODULE_PARM_DESC(wire, "the NIC whose far end is the virtual ODN's splitter");
static uint onus = 8;
module_param(onus, uint, 0444);
MODULE_PARM_DESC(onus, "ONUs this PON port serves (an OMCI engine each)");
static ushort vlan = 100;
module_param(vlan, ushort, 0444);
MODULE_PARM_DESC(vlan, "the service VLAN every ONU's UNI is provisioned with (0: transparent)");
static uint fibre_m = 1000;
module_param(fibre_m, uint, 0444);
MODULE_PARM_DESC(fibre_m, "the modelled fibre length to ONU-ID 0, in metres (a virtual PON has no timing)");
static uint fibre_step_m = 250;
module_param(fibre_step_m, uint, 0444);
MODULE_PARM_DESC(fibre_step_m, "the modelled fibre added per ONU-ID, in metres");
static int onu_tx_cdbm = 250;
module_param(onu_tx_cdbm, int, 0444);
MODULE_PARM_DESC(onu_tx_cdbm, "the modelled ONU launch power, 0.01 dBm (class B+: 0.5..5 dBm)");
static uint split_loss_cdb = 1050;
module_param(split_loss_cdb, uint, 0444);
MODULE_PARM_DESC(split_loss_cdb, "the modelled splitter and connector loss, 0.01 dB (1:8: 10.5 dB)");

#define PVO_TICK_MS	10
#define PVO_MACS	256

struct pvo {
	struct net_device *wire, *pon;
	spinlock_t lock;		/* the core is single-threaded: every call holds this */
	struct timer_list tick;
	struct sk_buff_head out;	/* wire frames built under the lock, sent after it */
	struct gpon_olt_port port;
	struct gpon_olt_upgrade upgrade;
	struct gpon_olt_omci *eng;
	struct { u8 mac[ETH_ALEN]; u8 slot; bool used; u32 seen_ms; } mac[PVO_MACS];
	u32 lit_ms[GPON_OLT_PON_ONUS];	/* per slot, when its light was last seen; 0 = never (LOSi unarmed) */
	u64 us_frames, ds_frames, wire_drop;
	u32 tick_ms;			/* the last tick: LOSi leaves out the time before a late one */
	u64 tick_late;			/* ticks the host ran too late to observe the wire */
	bool dark;			/* the downstream laser is off: nothing reaches the ODN */
};

static struct pvo *pvo;

static u32 pvo_now(void)
{
	return jiffies_to_msecs(jiffies);
}

static void pvo_put16(u8 *d, u16 v)
{
	d[0] = v >> 8;
	d[1] = v & 0xff;
}

static u16 pvo_get16(const u8 *d)
{
	return ((u16)d[0] << 8) | d[1];
}

/* A wire frame, broadcast as on a fibre: the kind, then @len octets of @a and @blen of @b. Under the lock. */
static void pvo_emit(u8 kind, const u8 *a, unsigned int len, const u8 *b, unsigned int blen)
{
	struct sk_buff *skb;
	u8 *d;

	if (pvo->dark)
		return;
	skb = alloc_skb(LL_RESERVED_SPACE(pvo->wire) + ETH_HLEN + 1 + len + blen, GFP_ATOMIC);
	if (!skb) {
		pvo->wire_drop++;
		return;
	}
	skb_reserve(skb, LL_RESERVED_SPACE(pvo->wire) + ETH_HLEN);
	d = skb_put(skb, 1 + len + blen);
	d[0] = kind;
	memcpy(d + 1, a, len);
	if (blen)
		memcpy(d + 1 + len, b, blen);
	skb->dev = pvo->wire;
	skb->protocol = htons(PONVIRT_ETHERTYPE);
	dev_hard_header(skb, pvo->wire, PONVIRT_ETHERTYPE, pvo->wire->broadcast, pvo->wire->dev_addr, skb->len);
	__skb_queue_tail(&pvo->out, skb);
	pvo->ds_frames++;
}

static void pvo_flush(void)
{
	struct sk_buff_head q;
	struct sk_buff *skb;

	__skb_queue_head_init(&q);
	spin_lock_bh(&pvo->lock);
	skb_queue_splice_init(&pvo->out, &q);
	spin_unlock_bh(&pvo->lock);
	while ((skb = __skb_dequeue(&q)))
		dev_queue_xmit(skb);
}

/* ---- the OLT port's ops ---------------------------------------------------------------- */

static void pvo_ds_ploam(void *sh, const u8 m[GPON_OLT_PLOAM_DS_LEN])
{
	pvo_emit(PV_DS_PLOAM, m, GPON_OLT_PLOAM_DS_LEN, NULL, 0);
}

static void pvo_sn_grant(void *sh)
{
	pvo_emit(PV_SN_GRANT, NULL, 0, NULL, 0);
}

static void pvo_ranging_grant(void *sh, u8 onu_id)
{
	pvo_emit(PV_RANGING_GRANT, &onu_id, 1, NULL, 0);
}

static void pvo_grant(void *sh, u8 onu_id)
{
	pvo_emit(PV_GRANT, &onu_id, 1, NULL, 0);
}

static int pvo_ds_omci(void *sh, u16 gem_port, const u8 *pdu, unsigned int len)
{
	u8 gem[2];

	pvo_put16(gem, gem_port);
	pvo_emit(PV_DS_OMCI, gem, 2, pdu, len);
	return 0;
}

static void pvo_event(void *sh, u8 onu_id, const char *what, const char *detail)
{
	pr_info("ponvirt_olt: onu %u %s%s%s\n", onu_id, what, detail ? " " : "", detail ? detail : "");
}

static void pvo_unsupported(void *sh, const char *kind, int cls, u32 val, const char *want, const u8 *data,
			    unsigned int len)
{
	pr_info_ratelimited("ponvirt_olt: unsupported %s %d 0x%x (want %s)\n", kind, cls, val, want ? want : "-");
}

/* pon0's carrier as a real OLT PON netdev reports it (gpon_olt_pon): its downstream sender on, while the port is up */
static void pvo_carrier(void)
{
	if (!pvo->pon)
		return;
	if (!pvo->dark && netif_running(pvo->pon))
		netif_carrier_on(pvo->pon);
	else
		netif_carrier_off(pvo->pon);
}

static int pvo_laser(void *sh, bool on)
{
	pvo->dark = !on;
	pvo_carrier();
	return 0;
}

/* no .fec_ds: the virtual wire carries frames, not a coded bit stream */
static const struct gpon_olt_port_ops pvo_ops = {
	.ds_ploam = pvo_ds_ploam, .sn_grant = pvo_sn_grant, .ranging_grant = pvo_ranging_grant, .grant = pvo_grant,
	.ds_omci = pvo_ds_omci, .event = pvo_event, .laser = pvo_laser, .unsupported = pvo_unsupported,
};

/* ---- the data path: which ONU sent an address ------------------------------------------- */

static unsigned int pvo_hash(const u8 *mac)
{
	return (mac[4] * 31u + mac[5]) % PVO_MACS;
}

/* an ONU's device not heard for this long is no longer listed and its entry may be taken */
#define PVO_MAC_AGE_MS	300000u

static bool pvo_mac_stale(unsigned int h, u32 now)
{
	return now - pvo->mac[h].seen_ms > PVO_MAC_AGE_MS;
}

static void pvo_learn(const u8 *mac, unsigned int slot, u32 now)
{
	unsigned int i, h = pvo_hash(mac);

	for (i = 0; i < PVO_MACS; i++, h = (h + 1) % PVO_MACS)
		if (!pvo->mac[h].used || ether_addr_equal(pvo->mac[h].mac, mac) || pvo_mac_stale(h, now)) {
			ether_addr_copy(pvo->mac[h].mac, mac);
			pvo->mac[h].slot = (u8)slot;
			pvo->mac[h].used = true;
			pvo->mac[h].seen_ms = now;
			return;
		}
}

static int pvo_owner(const u8 *mac)
{
	unsigned int i, h = pvo_hash(mac);

	for (i = 0; i < PVO_MACS && pvo->mac[h].used; i++, h = (h + 1) % PVO_MACS)
		if (ether_addr_equal(pvo->mac[h].mac, mac))
			return pvo->mac[h].slot;
	return -1;
}

static void pvo_up_gem(const u8 *d, unsigned int n)
{
	int slot = n >= PV_US_GEM_HDR + ETH_HLEN ? gpon_olt_port_slot_of_gem(&pvo->port, pvo_get16(d + 3)) : -1;
	struct sk_buff *skb;

	if (slot < 0) {
		pvo->pon->stats.rx_dropped++;
		return;
	}
	pvo_learn(d + PV_US_GEM_HDR + ETH_ALEN, (unsigned int)slot, pvo_now());
	skb = netdev_alloc_skb_ip_align(pvo->pon, n - PV_US_GEM_HDR);
	if (!skb) {
		pvo->pon->stats.rx_dropped++;
		return;
	}
	skb_put_data(skb, d + PV_US_GEM_HDR, n - PV_US_GEM_HDR);
	skb->protocol = eth_type_trans(skb, pvo->pon);
	pvo->pon->stats.rx_packets++;
	pvo->pon->stats.rx_bytes += skb->len + ETH_HLEN;
	netif_rx(skb);
}

static netdev_tx_t pvo_pon_xmit(struct sk_buff *skb, struct net_device *dev)
{
	unsigned int slot;
	int owner;
	u8 gem[2];

	if (skb_linearize(skb) || skb->len < ETH_HLEN) {
		dev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}
	spin_lock_bh(&pvo->lock);
	owner = is_multicast_ether_addr(skb->data) ? -1 : pvo_owner(skb->data);
	for (slot = 0; slot < pvo->port.n_eng; slot++) {
		if ((owner >= 0 && slot != (unsigned int)owner) || !gpon_olt_port_online(&pvo->port, slot))
			continue;
		pvo_put16(gem, gpon_olt_port_ds_gem(&pvo->port, slot, skb->data, skb->len));
		pvo_emit(PV_DS_GEM, gem, 2, skb->data, skb->len);
	}
	spin_unlock_bh(&pvo->lock);
	dev->stats.tx_packets++;
	dev->stats.tx_bytes += skb->len;
	dev_kfree_skb_any(skb);
	pvo_flush();
	return NETDEV_TX_OK;
}

static int pvo_pon_open(struct net_device *dev)
{
	netif_start_queue(dev);
	pvo_carrier();
	return 0;
}

static int pvo_pon_stop(struct net_device *dev)
{
	netif_stop_queue(dev);
	pvo_carrier();
	return 0;
}

static const struct net_device_ops pvo_pon_ops = {
	.ndo_open = pvo_pon_open,
	.ndo_stop = pvo_pon_stop,
	.ndo_start_xmit = pvo_pon_xmit,
	.ndo_set_mac_address = eth_mac_addr,
	.ndo_validate_addr = eth_validate_addr,
};

/* ---- upstream: one wire frame is one PON event ------------------------------------------- */

static void pvo_us(const u8 *d, unsigned int n, u32 now)
{
	pvo->us_frames++;
	switch (d[0]) {
	case PV_US_PLOAM:
		if (n >= 1 + GPON_OLT_PLOAM_US_LEN)
			gpon_olt_port_us_ploam(&pvo->port, d + 1, GPON_OLT_PLOAM_US_LEN, now);
		break;
	case PV_RANGING_BURST:
		/* a modelled fibre per ONU-ID, constant: fibre_m, then fibre_step_m more per ID */
		if (n >= 2) {
			u32 len_m = fibre_m + fibre_step_m * d[1];

			gpon_olt_port_ranging_burst(&pvo->port, d[1], gpon_olt_rtd_bits(len_m), now);
			/* 1310 nm upstream: 0.35 dB/km */
			gpon_olt_port_olt_rx(&pvo->port, d[1],
					     (s16)(onu_tx_cdbm - (int)split_loss_cdb - (int)(len_m * 35 / 1000)));
		}
		break;
	case PV_US_OMCI:
		if (n >= PV_GEM_HDR + GPON_OLT_OMCI_LEN)
			gpon_olt_port_us_omci(&pvo->port, pvo_get16(d + 1), d + PV_GEM_HDR, GPON_OLT_OMCI_LEN, now);
		break;
	case PV_US_GEM:
		pvo_up_gem(d, n);
		break;
	case PV_US_LIGHT:
		if (n >= 2 && d[1] >= 1 && d[1] <= GPON_OLT_PON_ONUS)
			pvo->lit_ms[d[1] - 1] = now ? now : 1;
		break;
	}
}

/* The wire is the fibre: this PON MAC owns it (rx_handler), so no bridge or IP stack takes its frames. */
static rx_handler_result_t pvo_rx(struct sk_buff **pskb)
{
	struct sk_buff *skb = skb_share_check(*pskb, GFP_ATOMIC);

	if (!skb)
		return RX_HANDLER_CONSUMED;
	spin_lock_bh(&pvo->lock);
	if (skb->protocol == htons(PONVIRT_ETHERTYPE) && !skb_linearize(skb) && skb->len >= 1)
		pvo_us(skb->data, skb->len, pvo_now());
	else
		pvo->wire_drop++;
	spin_unlock_bh(&pvo->lock);
	pvo_flush();
	consume_skb(skb);
	return RX_HANDLER_CONSUMED;
}

/* LOSi, as an OLT's PON MAC raises it: an ONU once lit and now silent past PV_LOSI_MS. Under the lock. */
static void pvo_losi(u32 now)
{
	unsigned int i;

	for (i = 0; i < GPON_OLT_PON_ONUS; i++)
		if (pv_losi(now, pvo->lit_ms[i])) {
			pvo->lit_ms[i] = 0;
			gpon_olt_pon_los(&pvo->port.pon, gpon_olt_onu_id(i), now);
		}
}

static void pvo_tick(struct timer_list *t)
{
	u32 now = pvo_now(), unobserved;
	unsigned int i;

	spin_lock_bh(&pvo->lock);
	unobserved = pv_unobserved_ms(now, &pvo->tick_ms);
	if (unobserved) {
		pvo->tick_late++;
		for (i = 0; i < GPON_OLT_PON_ONUS; i++)
			pv_light_excuse(now, unobserved, &pvo->lit_ms[i]);
	}
	pvo_losi(now);
	gpon_olt_port_tick(&pvo->port, pvo_now());
	spin_unlock_bh(&pvo->lock);
	pvo_flush();
	mod_timer(&pvo->tick, jiffies + msecs_to_jiffies(PVO_TICK_MS));
}

/* /proc/ponvirt_olt: one line per ONU slot heard, read the same way by the host witness and a person. */
static int pvo_show(struct seq_file *m, void *v)
{
	char line[GPON_OLT_SHOW_LEN];
	u32 now = pvo_now();
	unsigned int i;

	spin_lock_bh(&pvo->lock);
	seq_printf(m, "wire %s us %llu ds %llu drop %llu pon0 rx %lu tx %lu tick_late %llu\n", wire, pvo->us_frames,
		   pvo->ds_frames, pvo->wire_drop, pvo->pon->stats.rx_packets, pvo->pon->stats.tx_packets,
		   pvo->tick_late);
	if (gpon_olt_port_settings_show(&pvo->port, line, sizeof(line)))
		seq_puts(m, line);
	for (i = 0; i < pvo->port.n_eng; i++) {
		for (unsigned int next = 0; gpon_olt_port_lines(&pvo->port, i, &next, now, line, sizeof(line));)
			seq_puts(m, line);
	}
	/* the devices behind each ONU, learned from its upstream frames */
	for (i = 0; i < PVO_MACS; i++)
		if (pvo->mac[i].used && !pvo_mac_stale(i, now))
			seq_printf(m, "mac %u %pM age_s %u\n", gpon_olt_onu_id(pvo->mac[i].slot), pvo->mac[i].mac,
				   (now - pvo->mac[i].seen_ms) / 1000);
	spin_unlock_bh(&pvo->lock);
	return 0;
}

/* a write is one "set <key> <value>" line: gpon_olt_port_command */
static ssize_t pvo_write(struct file *f, const char __user *ubuf, size_t len, loff_t *off)
{
	char buf[GPON_OLT_COMMAND_LEN];
	int rc;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	spin_lock_bh(&pvo->lock);
	rc = gpon_olt_port_command(&pvo->port, buf, len, pvo_now());
	spin_unlock_bh(&pvo->lock);
	if (rc)
		pr_info("ponvirt_olt: %.*s refused (%d)\n", (int)strcspn(buf, " \n"), buf, rc);	/* the verb only: a line may hold a key */
	return rc ? rc : (ssize_t)len;
}

static int pvo_open(struct inode *inode, struct file *f)
{
	return single_open(f, pvo_show, NULL);
}

static int pvo_upgrade_start(void *sh, const u8 sn[8], const u8 *image, u32 len)
{
	int rc;

	(void)sh;
	spin_lock_bh(&pvo->lock);
	rc = gpon_olt_port_download(&pvo->port, sn, image, len);
	spin_unlock_bh(&pvo->lock);
	return rc;
}

static int pvo_upgrade_onu(void *sh, unsigned int slot, struct gpon_olt_upgrade_onu *onu)
{
	int got;

	(void)sh;
	spin_lock_bh(&pvo->lock);
	got = gpon_olt_port_download_onu(&pvo->port, slot, onu);
	spin_unlock_bh(&pvo->lock);
	return got;
}

static const struct gpon_olt_upgrade_ops pvo_upgrade_ops = { .start = pvo_upgrade_start, .onu = pvo_upgrade_onu };

static const struct proc_ops pvo_proc_ops = {
	.proc_open = pvo_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = single_release,
	.proc_write = pvo_write,
};

static int pvo_open_wire(void)
{
	int rc;

	pvo->wire = dev_get_by_name(&init_net, wire);
	if (!pvo->wire) {
		pr_err("ponvirt_olt: no NIC %s: the virtual ODN is unreachable\n", wire);
		return -ENODEV;
	}
	rtnl_lock();
	rc = dev_set_mtu(pvo->wire, PONVIRT_MTU);
	if (!rc)
		rc = dev_open(pvo->wire, NULL);
	rtnl_unlock();
	if (rc) {
		pr_err("ponvirt_olt: %s: MTU %u / open refused (%d)\n", wire, PONVIRT_MTU, rc);
		dev_put(pvo->wire);
	}
	return rc;
}

static int __init ponvirt_olt_init(void)
{
	struct gpon_olt_profile tmpl;
	const char *refused;
	int rc;

	if (!onus || onus > GPON_OLT_PON_ONUS) {
		pr_err("ponvirt_olt: onus=%u, 1..%u\n", onus, GPON_OLT_PON_ONUS);
		return -EINVAL;
	}
	pvo = kzalloc(sizeof(*pvo), GFP_KERNEL);
	if (!pvo)
		return -ENOMEM;
	pvo->eng = vzalloc(array_size(onus, sizeof(*pvo->eng)));
	rc = -ENOMEM;
	if (!pvo->eng)
		goto free_pvo;
	spin_lock_init(&pvo->lock);
	skb_queue_head_init(&pvo->out);
	gpon_olt_profile_default(&tmpl);
	tmpl.alloc_id = 256;	/* vodn's numbering: ONU-ID k gets alloc-id 256+k and GEM port 1024+k */
	tmpl.gem_port = 1024;
	tmpl.vlan = vlan;
	refused = gpon_olt_port_init(&pvo->port, &pvo_ops, pvo, pvo->eng, onus, &tmpl, true);
	rc = -EINVAL;
	if (refused) {
		pr_err("ponvirt_olt: the OLT port refused its %s\n", refused);
		goto free_eng;
	}
	pvo->port.optics_modelled = true;	/* olt_rx: fibre_m, split_loss_cdb, onu_tx_cdbm */
	rc = pvo_open_wire();
	if (rc)
		goto free_eng;
	rc = -ENOMEM;
	pvo->pon = alloc_etherdev(0);
	if (!pvo->pon)
		goto put_wire;
	strscpy(pvo->pon->name, "pon0", IFNAMSIZ);
	pvo->pon->netdev_ops = &pvo_pon_ops;
	pvo->pon->max_mtu = PONVIRT_MTU - PV_GEM_HDR - ETH_HLEN;
	eth_hw_addr_random(pvo->pon);
	netif_carrier_off(pvo->pon);
	rc = register_netdev(pvo->pon);
	if (rc) {
		pr_err("ponvirt_olt: pon0 not registered (%d)\n", rc);
		goto free_pon;
	}
	if (!proc_create("ponvirt_olt", 0644, NULL, &pvo_proc_ops)) {
		pr_err("ponvirt_olt: /proc/ponvirt_olt not created\n");
		rc = -ENOMEM;
		goto unregister;
	}
	rtnl_lock();
	rc = netdev_rx_handler_register(pvo->wire, pvo_rx, pvo);
	rtnl_unlock();
	if (rc) {
		pr_err("ponvirt_olt: %s already owned by another driver (%d)\n", wire, rc);
		goto remove_proc;
	}
	timer_setup(&pvo->tick, pvo_tick, 0);
	mod_timer(&pvo->tick, jiffies + msecs_to_jiffies(PVO_TICK_MS));
	gpon_olt_upgrade_add(&pvo->upgrade, &pvo_upgrade_ops, NULL);	/* it says why it failed: the port runs without */
	pr_info("ponvirt_olt: OLT PON port on %s, %u ONUs, service VLAN %u, data path pon0\n", wire, onus, vlan);
	return 0;

remove_proc:
	remove_proc_entry("ponvirt_olt", NULL);
unregister:
	unregister_netdev(pvo->pon);
free_pon:
	free_netdev(pvo->pon);
put_wire:
	dev_put(pvo->wire);
free_eng:
	vfree(pvo->eng);
free_pvo:
	kfree(pvo);
	pvo = NULL;
	return rc;
}
late_initcall(ponvirt_olt_init);

MODULE_DESCRIPTION("Virtual OLT PON MAC: the GPON OLT core over an Ethernet wire");
MODULE_LICENSE("GPL");
