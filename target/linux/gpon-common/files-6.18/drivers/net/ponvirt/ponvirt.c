// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CORE */
/*
 * ponvirt.c -- the PON MAC of a virtual ONU (QEMU): the boards' own gpon_* ONU core over an
 * Ethernet wire to the host's virtual ODN (dev/virt/vodn.c), at frame level (ponvirt_wire.h).
 * The WAN is gpon0 as on the boards; the service VLAN the OLT provisions is pushed upstream and
 * popped downstream here, as the ONU's VLAN row does on silicon. No optics, no burst timing.
 */
#include <linux/etherdevice.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/libfdt.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/proc_fs.h>
#include <linux/random.h>
#include <linux/rtnetlink.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/timer.h>

#include "gpon_ploam.h"
#include "gpon_omci_core.h"
#include "gpon_omci_me.h"
#include "gpon_sn.h"
#include "gpon_soft_wan.h"
#include "ponvirt_wire.h"
#include "ponvirt.h"

static char *wire = "eth1";
module_param(wire, charp, 0444);
MODULE_PARM_DESC(wire, "the NIC whose far end is the virtual ODN");
static char *sn = "";	/* none: silent on the PON until gpon_provision writes the unit's own */
static u8 pv_sn_next[GPON_SN_BYTES];		/* the serial last written, applied with the identity */
static int pv_sn_param_set(const char *val, const struct kernel_param *kp);
static const struct kernel_param_ops pv_sn_ops = {
	.set = pv_sn_param_set,
	.get = param_get_charp,
};
module_param_cb(sn, &pv_sn_ops, &sn, 0644);
MODULE_PARM_DESC(sn, "this virtual unit's G.984.3 serial number, AAAAhhhhhhhh; gpon_provision writes the unit's own");
static unsigned long panel_fdt;
module_param(panel_fdt, ulong, 0444);
MODULE_PARM_DESC(panel_fdt, "physical address of a flattened tree whose /omci-uni is the panel (0: the live tree)");

#define PV_FDT_MAX	SZ_64K
#define PV_ID_SETTLE_MS	1000	/* gpon_provision writes the fields one by one: apply them once quiet */

/* The unit's OMCI identity, as luna_gpon takes it (onu_<name>, gpon_provision from the unit's MIB):
 * an OLT reads it only at a fresh MIB, so a change re-ranges. */
static struct omci_identity pv_id;
static bool pv_id_set, pv_id_dirty;
static unsigned long pv_id_at;
static DEFINE_SPINLOCK(pv_id_lock);
static char *onu_omci_id[OMCI_ID_FIELDS];

/* A unit's own serial (gpon_provision, from its factory partition) replaces the boot one: a re-range, as on silicon. */
static int pv_sn_param_set(const char *val, const struct kernel_param *kp)
{
	u8 parsed[GPON_SN_BYTES];
	char text[GPON_SN_TEXT_LEN + 2];
	int ret;

	strscpy(text, val, sizeof(text));	/* an echo's newline is no part of the serial */
	if (gpon_sn_parse(strim(text), parsed) || !gpon_sn_is_set(parsed))
		return -EINVAL;
	ret = param_set_charp(val, kp);	/* before slab it keeps val itself: never a stack copy */
	if (ret)
		return ret;
	spin_lock_bh(&pv_id_lock);
	if (memcmp(pv_sn_next, parsed, sizeof(parsed))) {
		memcpy(pv_sn_next, parsed, sizeof(parsed));
		pv_id_dirty = true;
		pv_id_at = jiffies;
	}
	spin_unlock_bh(&pv_id_lock);
	return 0;
}

static int pv_id_param_set(const char *val, const struct kernel_param *kp)
{
	enum omci_id_field f = (char **)kp->arg - onu_omci_id;
	struct omci_identity was;
	int ret;

	if (!omci_id_set_str(NULL, f, val))
		return -EINVAL;
	ret = param_set_charp(val, kp);
	if (ret)
		return ret;
	spin_lock_bh(&pv_id_lock);
	if (!pv_id_set)
		omci_id_default(&pv_id);
	was = pv_id;
	pv_id_set = true;
	omci_id_set_str(&pv_id, f, val);
	if (memcmp(&was, &pv_id, sizeof(was))) {
		pv_id_dirty = true;
		pv_id_at = jiffies;
	}
	spin_unlock_bh(&pv_id_lock);
	return 0;
}
static const struct kernel_param_ops pv_id_ops = {
	.set = pv_id_param_set,
	.get = param_get_charp,
};
#define PV_ID_PARAM(id, name, member, numeric)				\
	module_param_cb(onu_##name, &pv_id_ops, &onu_omci_id[OMCI_ID_##id], 0644); \
	MODULE_PARM_DESC(onu_##name, "OMCI identity " #name " (the unit's MIB value; unset = the build default)");
OMCI_ID_LIST(PV_ID_PARAM)

#define PV_TICK_MS	20

struct ponvirt {
	struct net_device *wire;
	struct gpon_soft_wan wan;
	struct packet_type pt;
	spinlock_t lock;		/* the core is single-threaded: every call holds this */
	struct timer_list tick;
	struct sk_buff_head out;	/* wire frames built under the lock, sent after it */
	struct gpon_ploam p;
	struct gpon_ploam_cfg cfg;
	struct omci_onu *onu;
	u8 sn[GPON_SN_BYTES];
	u8 offer[GPON_PLOAM_US_LEN];
	bool has_offer, omcc;
	u16 omcc_gem;
	u8 uni_port[8], uni_port_n;
	u32 heard_ms, tick_ms, light_ms;	/* last downstream frame, last tick, last PV_US_LIGHT */
	u64 omci_rx, omci_tx, wire_drop;
	u8 link_ticks;
};

static struct ponvirt *pv;

/* The board's Ethernet shell may register before this late_initcall: kept apart from pv. */
static DEFINE_SPINLOCK(pv_link_lock);
static int (*pv_link_get)(void *, unsigned int, bool *, unsigned int *, bool *);
static void *pv_link_cookie;

void ponvirt_uni_link_source(void *cookie, int (*get)(void *, unsigned int, bool *, unsigned int *, bool *))
{
	spin_lock_bh(&pv_link_lock);
	pv_link_get = get;
	pv_link_cookie = cookie;
	spin_unlock_bh(&pv_link_lock);
}
EXPORT_SYMBOL(ponvirt_uni_link_source);

static u32 pv_now(void)
{
	return jiffies_to_msecs(jiffies);
}

/* A wire frame: Ethernet header, the kind, then @len octets of @a and @blen of @b. */
static void pv_emit(u8 kind, const u8 *a, unsigned int len, const u8 *b, unsigned int blen)
{
	struct sk_buff *skb = alloc_skb(LL_RESERVED_SPACE(pv->wire) + ETH_HLEN + 1 + len + blen,
					GFP_ATOMIC);
	u8 *d;

	if (!skb) {
		pv->wire_drop++;
		return;
	}
	skb_reserve(skb, LL_RESERVED_SPACE(pv->wire) + ETH_HLEN);
	d = skb_put(skb, 1 + len + blen);
	d[0] = kind;
	memcpy(d + 1, a, len);
	if (blen)
		memcpy(d + 1 + len, b, blen);
	skb->dev = pv->wire;
	skb->protocol = htons(PONVIRT_ETHERTYPE);
	dev_hard_header(skb, pv->wire, PONVIRT_ETHERTYPE, pv->wire->broadcast,
			pv->wire->dev_addr, skb->len);
	__skb_queue_tail(&pv->out, skb);
}

static void pv_flush(void)
{
	struct sk_buff_head q;
	struct sk_buff *skb;

	__skb_queue_head_init(&q);
	spin_lock_bh(&pv->lock);
	skb_queue_splice_init(&pv->out, &q);
	spin_unlock_bh(&pv->lock);
	while ((skb = __skb_dequeue(&q)))
		dev_queue_xmit(skb);
}

static void pv_put16(u8 *d, u16 v)
{
	d[0] = v >> 8;
	d[1] = v & 0xff;
}

static u16 pv_get16(const u8 *d)
{
	return ((u16)d[0] << 8) | d[1];
}

/* ---- the PLOAM core's ops: a frame for each message, nothing for the silicon ---------- */

static void pv_ploam_tx(void *sh, u8 queue, const u8 m[GPON_PLOAM_US_LEN])
{
	if (queue == PLM_US_QUEUE_SN) {
		memcpy(pv->offer, m, GPON_PLOAM_US_LEN);
		pv->has_offer = true;
		return;
	}
	pv_emit(PV_US_PLOAM, m, GPON_PLOAM_US_LEN, NULL, 0);
}

static int pv_install_omcc(void *sh, u16 gem)
{
	pv->omcc = true;
	pv->omcc_gem = gem;
	return 0;
}

static void pv_report_oper_up(void *sh)
{
	u8 msg[OMCI_LEN], gem[2];

	if (pv->omcc && omci_onu_emit_veip_up_avc(pv->onu, msg) == OMCI_LEN) {
		pv_put16(gem, pv->omcc_gem);
		pv_emit(PV_US_OMCI, gem, 2, msg, OMCI_LEN);
		pv->omci_tx++;
	}
}

static void pv_rng(void *sh, u8 *out, unsigned int len)
{
	get_random_bytes(out, len);
}

static void pv_unsupported(void *sh, const char *kind, int cls, u32 val, const char *want,
			   const u8 *data, unsigned int len)
{
	pr_info_ratelimited("ponvirt: unsupported %s %d 0x%x (want %s)\n", kind, cls, val,
			    want ? want : "-");
}

static void pv_boh(void *sh, u32 cfg, const u8 *oh, u8 size) { }
static u32 pv_min_delay(void *sh) { return 0; }
static void pv_eqd(void *sh, u32 multiframe, u32 intraframe) { }
static void pv_void(void *sh) { }
static void pv_state(void *sh, enum gpon_ostate st) { }
static void pv_onu_id(void *sh, u8 onu_id) { }
static void pv_key(void *sh, const u8 key[16]) { }
static void pv_switch(void *sh, u32 superframe) { }
static int pv_tcont(void *sh, u8 tcont, u16 alloc) { return 0; }
static void pv_gem(void *sh, u16 gem) { }

static const struct gpon_ploam_ops pv_ops = {
	.ploam_tx = pv_ploam_tx, .boh_write = pv_boh, .get_min_delay = pv_min_delay,
	.set_eqd = pv_eqd, .us_ploam_flush = pv_void, .set_hw_state = pv_state,
	.set_hw_onu_id = pv_onu_id, .on_below_o5 = pv_void, .o5_rearm_burst = pv_void,
	.analog_relock = pv_void, .o3_feed_reset = pv_void, .cdr_reseat = pv_void,
	.rng = pv_rng, .aes_stage_key = pv_key, .aes_arm_switch = pv_switch,
	.install_omcc = pv_install_omcc, .install_tcont = pv_tcont, .install_data_gem = pv_gem,
	.omci_report_oper_up = pv_report_oper_up, .unsupported = pv_unsupported,
};

/* ---- the WAN data path: gpon_soft_wan.c's, one frame of it upstream --------------------- */

static int pv_wan_tx(void *sh, const struct omci_vlan_service *svc, const u8 *frame, unsigned int len)
{
	u8 hdr[4];

	pv_put16(hdr, svc->alloc_id);
	pv_put16(hdr + 2, svc->gem_port);
	spin_lock_bh(&pv->lock);
	pv_emit(PV_US_GEM, hdr, sizeof(hdr), frame, len);
	spin_unlock_bh(&pv->lock);
	pv_flush();
	return 0;
}

/* ---- downstream: one wire frame is one PON event -------------------------------------- */

static void pv_ds(const u8 *d, unsigned int n, u32 now)
{
	u8 resp[OMCI_LEN], gem[2];

	switch (d[0]) {
	case PV_DS_PLOAM:
		if (n >= 1 + GPON_PLOAM_DS_LEN)
			gpon_ploam_ds(&pv->p, d + 1, GPON_PLOAM_DS_LEN, now);
		break;
	case PV_SN_GRANT:
		if (pv->has_offer && pv->p.state == GPON_O3_SERIAL)
			pv_emit(PV_US_PLOAM, pv->offer, GPON_PLOAM_US_LEN, NULL, 0);
		break;
	case PV_RANGING_GRANT:
		if (n >= 2 && d[1] == pv->p.onu_id && pv->p.state == GPON_O4_RANGING)
			pv_emit(PV_RANGING_BURST, d + 1, 1, NULL, 0);
		break;
	case PV_DS_OMCI:
		if (n < PV_GEM_HDR + OMCI_LEN || !pv->omcc || pv_get16(d + 1) != pv->omcc_gem ||
		    pv->p.state != GPON_O5_OPERATION)
			break;
		pv->omci_rx++;
		pv_put16(gem, pv->omcc_gem);
		if (omci_onu_input(pv->onu, d + PV_GEM_HDR, OMCI_LEN, resp) == OMCI_LEN) {
			pv_emit(PV_US_OMCI, gem, 2, resp, OMCI_LEN);
			pv->omci_tx++;
		}
		if (omci_onu_owed_avc(pv->onu, resp) == OMCI_LEN) {
			omci_onu_owed_avc_sent(pv->onu);
			pv_emit(PV_US_OMCI, gem, 2, resp, OMCI_LEN);
			pv->omci_tx++;
		}
		break;
	case PV_DS_GEM:
		if (n > PV_GEM_HDR)
			gpon_soft_wan_rx(&pv->wan, pv_get16(d + 1), d + PV_GEM_HDR, n - PV_GEM_HDR);
		break;
	}
}

static int pv_rx(struct sk_buff *skb, struct net_device *dev, struct packet_type *pt,
		 struct net_device *orig)
{
	skb = skb_share_check(skb, GFP_ATOMIC);
	if (!skb)
		return NET_RX_DROP;
	if (dev == pv->wire && !skb_linearize(skb) && skb->len >= 1) {
		spin_lock_bh(&pv->lock);
		pv->heard_ms = pv_now();
		pv_ds(skb->data, skb->len, pv->heard_ms);
		spin_unlock_bh(&pv->lock);
		pv_flush();
	}
	consume_skb(skb);
	return NET_RX_SUCCESS;
}

/* A ranged ONU (O4, O5) bursts upstream: the OLT sees its light every PV_LIGHT_MS. */
static void pv_light(u32 now)
{
	if (pv->p.state < GPON_O4_RANGING || pv->p.state > GPON_O5_OPERATION || pv->p.onu_id == 0xff ||
	    now - pv->light_ms < PV_LIGHT_MS)
		return;
	pv->light_ms = now;
	pv_emit(PV_US_LIGHT, &pv->p.onu_id, 1, NULL, 0);
}

/* Under pv->lock: a settled identity change goes into the model, then a fresh MIB at the OLT. */
static void pv_id_apply(u32 now)
{
	bool apply;

	spin_lock(&pv_id_lock);
	apply = pv_id_dirty && time_after(jiffies, pv_id_at + msecs_to_jiffies(PV_ID_SETTLE_MS));
	if (apply) {
		pv_id_dirty = false;
		if (pv_id_set)
			pv->onu->id = pv_id;
		memcpy(pv->sn, pv_sn_next, sizeof(pv->sn));
	}
	spin_unlock(&pv_id_lock);
	if (!apply)
		return;
	gpon_ploam_set_sn(&pv->p, pv->sn);
	omci_onu_reinit(pv->onu, pv->sn, get_random_u8());
	pv->omcc = false;
	if (gpon_ploam_rerange(&pv->p, PV_ID_SETTLE_MS, now))
		pr_info("ponvirt: the unit's serial or OMCI identity changed: re-ranging for a fresh MIB\n");
}

/* ME 11 #6/#7 follow each UNI port's link as the board's shell reads it; an AVC when #6 moves. Under pv->lock. */
static void pv_uni_link(void)
{
	struct omci_uni_link link[OMCI_UNI_MAX] = { };
	u8 msg[OMCI_LEN], gem[2], unread = 0;

	if (++pv->link_ticks < 1000 / PV_TICK_MS)	/* once a second */
		return;
	pv->link_ticks = 0;
	spin_lock(&pv_link_lock);
	if (pv_link_get)
		unread = omci_uni_link_read(link, pv->uni_port, pv->uni_port_n, pv_link_get, pv_link_cookie);
	spin_unlock(&pv_link_lock);
	if (unread)
		pr_warn_ratelimited("ponvirt: UNI slots 0x%02x: link COULD NOT ASK, their report kept\n", unread);
	if (!omci_onu_uni_link_report(pv->onu, link, ARRAY_SIZE(link),
				      pv->omcc && pv->p.state == GPON_O5_OPERATION, msg))
		return;
	pv_put16(gem, pv->omcc_gem);
	pv_emit(PV_US_OMCI, gem, 2, msg, OMCI_LEN);
	omci_onu_uni_link_avc_sent(pv->onu, msg);
	pv->omci_tx++;
}

static void pv_tick(struct timer_list *t)
{
	u32 now = pv_now();
	bool los;

	spin_lock_bh(&pv->lock);
	gpon_ploam_tick(&pv->p);
	pv_id_apply(now);
	los = pv_ds_los(netif_carrier_ok(pv->wire), now, &pv->heard_ms, &pv->tick_ms);
	gpon_ploam_poll_los(&pv->p, los, los, now);
	pv_light(now);
	gpon_ploam_poll_provision(&pv->p, now);
	gpon_ploam_poll_keepalive(&pv->p, now);
	gpon_soft_wan_poll(&pv->wan, pv->onu, pv->p.state == GPON_O5_OPERATION && pv->omcc, pv->omcc_gem);
	pv_uni_link();
	spin_unlock_bh(&pv->lock);
	pv_flush();
	mod_timer(&pv->tick, jiffies + msecs_to_jiffies(PV_TICK_MS));
}

/* /proc/ponvirt: one line the host launcher and a person read the same way. */
static int pv_show(struct seq_file *m, void *v)
{
	spin_lock_bh(&pv->lock);
	const struct gpon_soft_wan *w = &pv->wan;
	const struct net_device_stats *st = &w->dev->stats;

	seq_printf(m, "state O%d onu_id %u omcc %s gem %u service %s vid %u gem %u alloc %u "
		   "omci rx %llu tx %llu gem rx %lu tx %lu drop %llu meter %u/%u/%u pir %u\n",
		   pv->p.state, pv->p.onu_id, pv->omcc ? "up" : "down", pv->omcc_gem,
		   w->up ? "up" : "down", w->svc.vid, w->svc.gem_port, w->svc.alloc_id,
		   pv->omci_rx, pv->omci_tx, st->rx_packets, st->tx_packets,
		   st->rx_dropped + st->tx_dropped + pv->wire_drop,
		   w->meter.applied, w->meter.owed, w->meter.failed, w->us_pir);
	spin_unlock_bh(&pv->lock);
	return 0;
}

static const void *pv_of_prop(void *np, const char *name, int *len)
{
	*len = -1;
	return of_get_property(np, name, len);
}

struct pv_fdt_node {
	const void *blob;
	int node;
};

static const void *pv_fdt_prop(void *ctx, const char *name, int *len)
{
	const struct pv_fdt_node *f = ctx;
	const void *v = fdt_getprop(f->blob, f->node, name, len);

	if (!v)
		*len = -1;
	return v;
}

static void pv_panel_log(const char *from, const struct omci_panel_decl *d)
{
	pr_info("ponvirt: /omci-uni from %s: %d Ethernet UNI(s), %u switch port(s)\n", from, d->unis,
		pv->uni_port_n);
	if (d->unis_why)
		pr_err("ponvirt: /omci-uni REFUSED: %s\n", d->unis_why);
	if (d->part)
		pr_err("ponvirt: /omci-uni %s REFUSED: %s\n", d->part, d->part_why);
}

/* panel_fdt: QEMU placed a tree holding only /omci-uni above the kernel's RAM (a machine whose kernel reads
 * no external tree). Any fault fails the probe: a unit without its board's panel is not that board. */
static int pv_declare_panel_fdt(void)
{
	struct pv_fdt_node f;
	struct omci_panel_decl d;
	void *head;
	u32 size;
	int rc;

	head = memremap(panel_fdt, sizeof(struct fdt_header), MEMREMAP_WB);
	if (!head) {
		pr_err("ponvirt: panel_fdt 0x%lx: not mappable\n", panel_fdt);
		return -ENOMEM;
	}
	rc = fdt_magic(head) == FDT_MAGIC ? 0 : -EINVAL;
	size = fdt_totalsize(head);
	memunmap(head);
	if (rc || size < sizeof(struct fdt_header) || size > PV_FDT_MAX) {
		pr_err("ponvirt: panel_fdt 0x%lx: no FDT (magic %s, total size %u, at most %u)\n", panel_fdt,
		       rc ? "wrong" : "ok", size, PV_FDT_MAX);
		return -EINVAL;
	}
	f.blob = memremap(panel_fdt, size, MEMREMAP_WB);
	if (!f.blob) {
		pr_err("ponvirt: panel_fdt 0x%lx: %u bytes not mappable\n", panel_fdt, size);
		return -ENOMEM;
	}
	rc = fdt_check_header(f.blob);
	f.node = rc ? rc : fdt_path_offset(f.blob, "/omci-uni");
	if (f.node < 0) {
		pr_err("ponvirt: panel_fdt 0x%lx: %s: %s\n", panel_fdt, rc ? "bad header" : "no /omci-uni",
		       fdt_strerror(f.node));
		memunmap((void *)f.blob);
		return -EINVAL;
	}
	omci_onu_declare_panel(pv->onu, pv_fdt_prop, &f, pv->uni_port, ARRAY_SIZE(pv->uni_port),
			       &pv->uni_port_n, &d);
	memunmap((void *)f.blob);
	pv_panel_log("panel_fdt", &d);
	return 0;
}

/* The board's own /omci-uni panel: a virtual X400AXF declares what the X400AXF declares. */
static int pv_declare_panel(void)
{
	struct device_node *np;
	struct omci_panel_decl d;

	if (panel_fdt)
		return pv_declare_panel_fdt();
	np = of_find_node_by_path("/omci-uni");
	if (!np) {
		pr_warn("ponvirt: no /omci-uni in this device tree: the single-UNI default\n");
		return 0;
	}
	omci_onu_declare_panel(pv->onu, pv_of_prop, np, pv->uni_port, ARRAY_SIZE(pv->uni_port),
			       &pv->uni_port_n, &d);
	of_node_put(np);
	pv_panel_log("the device tree", &d);
	return 0;
}

/* A board machine's wire node: created here, after every board NIC took its name, never before. */
static int pv_board_wire(void)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, "virt,ponvirt-wire");
	struct platform_device *pd;
	struct resource res[2] = {};
	int rc;

	if (!np)
		return 0;
	rc = of_address_to_resource(np, 0, &res[0]);
	res[1].start = res[1].end = irq_of_parse_and_map(np, 0);
	res[1].flags = IORESOURCE_IRQ;
	of_node_put(np);
	if (rc || !res[1].start) {
		pr_err("ponvirt: the wire node has no %s\n", rc ? "reg" : "interrupt");
		return rc ?: -EINVAL;
	}
	pd = platform_device_register_simple("virtio-mmio", PLATFORM_DEVID_AUTO, res, ARRAY_SIZE(res));
	if (IS_ERR(pd)) {
		pr_err("ponvirt: the wire's virtio-mmio device not created (%ld)\n", PTR_ERR(pd));
		return PTR_ERR(pd);
	}
	return 0;
}

static u8 pv_wan_mac[ETH_ALEN];

void ponvirt_wan_mac(const u8 *mac)
{
	struct net_device *wan = pv ? pv->wan.dev : NULL;

	ether_addr_copy(pv_wan_mac, mac);
	if (!wan || wan->addr_assign_type == NET_ADDR_SET)
		return;
	eth_hw_addr_set(wan, mac);
	spin_lock_bh(&pv->lock);
	omci_onu_set_wan_mac(pv->onu, mac);
	spin_unlock_bh(&pv->lock);
}
EXPORT_SYMBOL_GPL(ponvirt_wan_mac);

static int pv_open_wire(void)
{
	int rc = pv_board_wire();

	if (rc)
		return rc;
	pv->wire = dev_get_by_name(&init_net, wire);
	if (!pv->wire) {
		pr_err("ponvirt: no NIC %s: the virtual ODN is unreachable\n", wire);
		return -ENODEV;
	}
	rtnl_lock();
	rc = dev_set_mtu(pv->wire, PONVIRT_MTU);
	if (!rc)
		rc = dev_open(pv->wire, NULL);
	rtnl_unlock();
	if (rc)
		pr_err("ponvirt: %s: MTU %u / open refused (%d)\n", wire, PONVIRT_MTU, rc);
	return rc;
}

static int __init ponvirt_init(void)
{
	const char *missing;
	int rc;

	pv = kzalloc(sizeof(*pv), GFP_KERNEL);
	if (!pv)
		return -ENOMEM;
	pv->onu = kzalloc(sizeof(*pv->onu), GFP_KERNEL);
	if (!pv->onu)
		return -ENOMEM;
	spin_lock_init(&pv->lock);
	skb_queue_head_init(&pv->out);
	rc = pv_open_wire();
	if (rc)
		return rc;
	spin_lock_bh(&pv_id_lock);
	memcpy(pv->sn, pv_sn_next, sizeof(pv->sn));	/* the command line's, parsed by its setter; else none */
	omci_onu_init(pv->onu, pv->sn, get_random_u8());
	if (pv_id_set)
		pv->onu->id = pv_id;
	pv_id_dirty = false;
	spin_unlock_bh(&pv_id_lock);
	pv->wan.lock = &pv->lock;
	pv->wan.tx = pv_wan_tx;
	rc = gpon_soft_wan_init(&pv->wan, pv->onu, is_valid_ether_addr(pv_wan_mac) ? pv_wan_mac : NULL);
	if (rc) {
		pr_err("ponvirt: gpon0 not registered (%d)\n", rc);
		return rc;
	}
	rc = pv_declare_panel();
	if (rc)
		return rc;
	pv->cfg.los_rerange_ticks = 1;	/* pv_ds_los already waited PV_LOS_MS */
	missing = gpon_ploam_init(&pv->p, &pv_ops, &pv->cfg, pv, pv->sn);
	if (missing) {
		pr_err("ponvirt: the PLOAM core refused the shell: %s\n", missing);
		return -EINVAL;
	}
	proc_create_single("ponvirt", 0444, NULL, pv_show);
	pv->pt.type = htons(PONVIRT_ETHERTYPE);
	pv->pt.dev = pv->wire;
	pv->pt.func = pv_rx;
	dev_add_pack(&pv->pt);
	timer_setup(&pv->tick, pv_tick, 0);
	mod_timer(&pv->tick, jiffies + msecs_to_jiffies(PV_TICK_MS));
	pr_info("ponvirt: ONU %s on %s, WAN gpon0\n", gpon_sn_is_set(pv->sn) ? sn : "(no serial yet: silent)", wire);
	return 0;
}
late_initcall(ponvirt_init);
MODULE_DESCRIPTION("Virtual PON MAC: the GPON ONU core over an Ethernet wire");
MODULE_LICENSE("GPL");
