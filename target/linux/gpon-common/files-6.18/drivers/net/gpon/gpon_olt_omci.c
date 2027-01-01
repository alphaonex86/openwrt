// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CORE */
/* gpon_olt_omci.c -- the OLT role of G.988 OMCI (see the header). */
#include <linux/kernel.h>
#include <linux/string.h>

#include <linux/crc32.h>
#include <linux/errno.h>

#include "gpon_omci_core.h"
#include "gpon_omci_me.h"
#include "gpon_omci_vlan.h"
#include "gpon_olt_omci.h"

enum { SUB_NONE, SUB_UPLOAD, SUB_ALARMS, SUB_READBACK, SUB_TABLE };
enum { LOCAL_PLAN = 1, LOCAL_GRAPH, LOCAL_ACS_DONE, LOCAL_ONLINE, LOCAL_WIFI_DONE, LOCAL_REBOOT_DONE };

#define F_MDS		0x01	/* a success moves MIB data sync */
#define F_READBACK	0x02	/* a Set is read back by Get */
#define F_ACS		0x04	/* part of the TR-069 push */
#define F_TABLE		0x08	/* a Set of one table row, read back by Get next */
#define F_AUDIT		0x10	/* a mismatch re-provisions instead of failing */
#define F_OPTIONAL	0x20	/* its failure leaves that Get or ME missing, never fails the ONU */
#define F_WIFI		0x40	/* part of the WiFi push, or of the HGU item in flight: a failure fails only it */
#define F_BAD		0x80	/* the builder could not lay the step out */

/* Instances the OLT creates: one service per ONU. */
#define OLT_BRIDGE	1
#define OLT_GAL		1
#define OLT_CTP		1
#define OLT_IWTP	1
#define OLT_STRING	1
#define OLT_AUTH	1
#define OLT_ADDRESS	1
#define OLT_TD		1
#define OLT_MAPPER	1	/* ME 130 instance of the first VLAN group */
#define OLT_BCAST	0x0101	/* ME 268 and 281 of the broadcast GEM, past the service GEMs' */
#define OLT_BCAST_PORT	0xffff	/* its ME 47, as the stock G01's */

#define GET_VALUES	25	/* Get response value octets 11..35 */
#define NEXT_VALUES	29	/* Get next response value octets 11..39 */
#define UPLOAD_VALUES	26	/* MIB upload next value octets 14..39 */
#define AVC_VALUES	30	/* AVC value octets 10..39 */
#define TPID_C		0x8100

/* the software image download's own (apart from the service's above) */
#define SUB_FWDL	16	/* a window of sections is out */
#define SUB_FWDL_BUSY	17	/* the ONU was busy: the window goes again after timeout_ms */
enum { LOCAL_FWDL_ACTIVATED = 32, LOCAL_FWDL_CHECK, LOCAL_FWDL_DONE, LOCAL_FWDL_PICK };
#define RC_DEVICE_BUSY	0x06	/* G.988 11.2.10 */

static u16 be16(const u8 *p)
{
	return ((u16)p[0] << 8) | p[1];
}

static u32 be_n(const u8 *p, unsigned int n)
{
	u32 v = 0;

	while (n--)
		v = (v << 8) | *p++;
	return v;
}

static unsigned int text_len(const char *s, unsigned int max)
{
	unsigned int n = 0;

	while (n < max && s[n])
		n++;
	return n;
}

static bool reached(u32 now, u32 at)
{
	return (s32)(now - at) >= 0;
}

static u8 extra_size(u16 class_id, u8 attr)
{
	switch (class_id) {
	case OMCI_ME_LARGE_STRING:
		return attr == 1 ? 1 : attr <= 16 ? GPON_OLT_PART_LEN : 0;
	case OMCI_ME_AUTH_SECURITY:
		return attr == 1 ? 1 : attr <= 5 ? GPON_OLT_PART_LEN : 0;
	case OMCI_ME_NET_ADDR:
		return attr <= 2 ? 2 : 0;
	case OMCI_ME_HGU_WAN_PROFILE: {
		static const u8 size[] = { 1, 1, 1, 2, 1, 2, 1, 2, 2 };

		return attr && attr <= sizeof(size) ? size[attr - 1] : 0;
	}
	case OMCI_ME_HGU_WAN_DATA: {
		static const u8 size[] = { 1, 1, 1, 4, 4, 4, 1, 4, 4, 1, 24, 24, 1, 24 };

		return attr && attr <= sizeof(size) ? size[attr - 1] : 0;
	}
	case OMCI_ME_HGU_WAN_IPV6: {
		static const u8 size[] = { 1, 1, 16, 1, 16, 1, 16, 16 };

		return attr && attr <= sizeof(size) ? size[attr - 1] : 0;
	}
	case OMCI_ME_HGU_WAN_PPPOE:
		return attr <= 4 ? 24 : 0;
	case OMCI_ME_HGU_LAN_DHCP: {
		static const u8 size[] = { 4, 4, 4, 1, 4, 4, 4, 4, 20, 1, 4, 4 };

		return attr && attr <= sizeof(size) ? size[attr - 1] : 0;
	}
	}
	return 0;
}

static u8 attr_size(u16 class_id, u8 attr)
{
	u8 n = omci_me_attr_size(class_id, attr);

	return n ? n : extra_size(class_id, attr);
}

static void ring(struct gpon_olt_omci *o, enum gpon_unsup_class cls, u32 val,
		 const char *want, const u8 *data, unsigned int len)
{
	o->unknown++;
	gpon_unsup_call(o->ops->unsupported, o->sh, "olt-omci", cls, val, want,
			data, len);
}

/* ---- the OLT's copy of the ONU's MIB ---------------------------------- */

static int mib_index(const struct gpon_olt_omci *o, u16 class_id, u16 inst,
		     u8 attr)
{
	unsigned int i;

	for (i = 0; i < o->nmib; i++)
		if (o->mib[i].class_id == class_id && o->mib[i].inst == inst &&
		    o->mib[i].attr == attr)
			return (int)i;
	return -1;
}

static bool mib_put(struct gpon_olt_omci *o, u16 class_id, u16 inst, u8 attr,
		    const u8 *v, u8 len)
{
	int i = mib_index(o, class_id, inst, attr);
	struct gpon_olt_attr *e;

	if (i >= 0 && o->mib[i].len == len) {
		if (len)
			memcpy(o->pool + o->mib[i].off, v, len);
		return true;
	}
	if (o->pool_used + len > GPON_OLT_MIB_POOL ||
	    (i < 0 && o->nmib >= GPON_OLT_MIB_ATTRS))
		return false;
	e = i >= 0 ? &o->mib[i] : &o->mib[o->nmib++];
	e->class_id = class_id;
	e->inst = inst;
	e->attr = attr;
	e->len = len;
	e->off = (u16)o->pool_used;
	if (len)
		memcpy(o->pool + e->off, v, len);
	o->pool_used += len;
	return true;
}

const u8 *gpon_olt_mib_get(const struct gpon_olt_omci *o, u16 class_id,
			   u16 inst, u8 attr, u8 *len)
{
	int i = mib_index(o, class_id, inst, attr);

	if (i < 0)
		return NULL;
	*len = o->mib[i].len;
	return o->pool + o->mib[i].off;
}

static void mib_clear(struct gpon_olt_omci *o)
{
	o->nmib = 0;
	o->pool_used = 0;
}

/* Split @v by the attribute sizes of @mask; what cannot be sized is kept whole. */
static bool store_attrs(struct gpon_olt_omci *o, u16 class_id, u16 inst,
			u16 mask, const u8 *v, unsigned int vlen)
{
	unsigned int pos = 0;
	u8 attr;

	if (mib_index(o, class_id, inst, 0) < 0 &&
	    !mib_put(o, class_id, inst, 0, NULL, 0))
		return false;
	for (attr = 1; attr <= 16; attr++) {
		u8 sz;

		if (!(mask & OMCI_ATTR_BIT(attr)))
			continue;
		sz = attr_size(class_id, attr);
		if (!sz || pos + sz > vlen) {
			o->upload_opaque++;
			ring(o, GPON_UNSUP_UNKNOWN, ((u32)class_id << 8) | attr,
			     "an attribute size this model knows", v, vlen);
			return mib_put(o, class_id, inst, 0x80 | attr, v + pos,
				       (u8)(vlen - pos));
		}
		if (!mib_put(o, class_id, inst, attr, v + pos, sz))
			return false;
		pos += sz;
	}
	for (; pos < vlen; pos++)
		if (v[pos]) {
			o->upload_suspect++;
			break;
		}
	return true;
}

static bool mib_u32(const struct gpon_olt_omci *o, u16 class_id, u16 inst,
		    u8 attr, u32 *v)
{
	u8 len;
	const u8 *p = gpon_olt_mib_get(o, class_id, inst, attr, &len);

	if (!p || !len)
		return false;
	*v = be_n(p, len > 4 ? 4 : len);
	return true;
}

int gpon_olt_omci_anig(const struct gpon_olt_omci *o)
{
	unsigned int i;

	for (i = 0; i < o->nmib; i++)
		if (o->mib[i].class_id == OMCI_ME_ANI_G)
			return o->mib[i].inst;
	return -1;
}

/* ---- failures ----------------------------------------------------------- */

static void fwdl_fail(struct gpon_olt_omci *o, const struct gpon_olt_fail *f)
{
	o->fwdl.state = GPON_OLT_FWDL_FAIL;
	o->fwdl.fail = *f;
	o->fwdl.image = NULL;
	o->cur = o->nsteps;
}

static void next_step(struct gpon_olt_omci *o)
{
	o->cur++;
	o->sub = SUB_NONE;
}

static void fault(struct gpon_olt_omci *o, u8 why, u8 attr, u32 want, u32 got)
{
	const struct gpon_olt_step *s = &o->step[o->cur];
	struct gpon_olt_fail f = {
		.why = why, .mt = s->mt ? o->req[2] & 0x1f : 0, .attr = attr,
		.class_id = s->class_id, .inst = s->inst, .want = want, .got = got,
	};

	o->pending = false;
	o->sub = SUB_NONE;
	if (s->flags & F_OPTIONAL) {
		o->optional_miss++;
		if (s->mt != OMCI_MT_GET) {
			o->readback_diff++;
			o->readback_last = f;
		}
		o->cur++;
		return;
	}
	if (s->flags & F_ACS) {
		o->acs = GPON_OLT_CHECK_FAIL;
		o->acs_fail = f;
		while (o->cur < o->nsteps && (o->step[o->cur].flags & F_ACS))
			o->cur++;
		return;
	}
	if (s->mt == OMCI_MT_REBOOT) {	/* refused or unanswered: the ONU stays in service */
		o->reboot = GPON_OLT_CHECK_FAIL;
		o->cur = o->nsteps;
		return;
	}
	if (s->class_id == OMCI_ME_SW_IMAGE) {	/* the download fails, the service stays */
		if (s->mt == OMCI_MT_ACTIVATE_SW && why != GPON_OLT_WHY_RESULT)
			o->cur = o->nsteps;	/* it may have restarted before its answer: the image it comes back on tells */
		else
			fwdl_fail(o, &f);
		return;
	}
	if (s->flags & F_WIFI) {
		if (o->hgu.sending) {
			o->hgu.check[o->hgu.sending - 1] = GPON_OLT_CHECK_FAIL;
			o->hgu.fail[o->hgu.sending - 1] = f;
			o->hgu.sending = 0;
		} else {
			o->wifi = GPON_OLT_CHECK_FAIL;
			o->wifi_fail = f;
		}
		while (o->cur < o->nsteps && (o->step[o->cur].flags & F_WIFI))
			o->cur++;
		return;
	}
	o->fail = f;
	o->phase = GPON_OLT_PH_FAILED;
	o->online = false;
}

static void table_verdict(struct gpon_olt_omci *o, u8 check, u32 want, u32 got)
{
	const struct gpon_olt_step *s = &o->step[o->cur];

	if (o->table_check == GPON_OLT_CHECK_FAIL)
		return;
	if (o->table_check == GPON_OLT_CHECK_COULD_NOT_ASK &&
	    check == GPON_OLT_CHECK_PASS)
		return;
	o->table_check = check;
	if (check == GPON_OLT_CHECK_PASS)
		return;
	o->table_fail.why = GPON_OLT_WHY_TABLE;
	o->table_fail.mt = o->req[2] & 0x1f;
	o->table_fail.class_id = s->class_id;
	o->table_fail.inst = s->inst;
	o->table_fail.want = want;
	o->table_fail.got = got;
}

/* ---- the wire ------------------------------------------------------------ */

static void transmit(struct gpon_olt_omci *o, u32 now)
{
	o->pending = true;
	o->sent_ms = now;
	o->tx++;
	o->ops->omci_tx(o->sh, o->onu_id, o->req, GPON_OLT_OMCI_LEN);
}

static void request(struct gpon_olt_omci *o, u8 mt, u16 class_id, u16 inst,
		    const u8 *body, unsigned int blen, u32 now)
{
	u16 tci = o->next_tci;

	o->next_tci = tci >= 0x7fff ? 1 : tci + 1;
	memset(o->req, 0, sizeof(o->req));
	omci_put_be16(o->req, tci);
	o->req[2] = 0x40 | mt;
	o->req[3] = 0x0a;
	omci_put_be16(o->req + 4, class_id);
	omci_put_be16(o->req + 6, inst);
	if (blen)
		memcpy(o->req + 8, body, blen > 32 ? 32 : blen);
	omci_finalize(o->req);
	o->tries = 0;
	transmit(o, now);
}

static void request_seq(struct gpon_olt_omci *o, u8 mt, u16 class_id,
			u16 inst, u16 a, u16 b, unsigned int blen, u32 now)
{
	u8 body[4];

	omci_put_be16(body, a);
	omci_put_be16(body + 2, b);
	request(o, mt, class_id, inst, body, blen, now);
}

/* ---- the plan ------------------------------------------------------------ */

static void init_step(struct gpon_olt_step *s, u8 phase, u8 mt, u16 class_id,
		      u16 inst, u8 flags)
{
	memset(s, 0, sizeof(*s));
	s->phase = phase;
	s->mt = mt;
	s->class_id = class_id;
	s->inst = inst;
	s->flags = flags;
	if (mt == OMCI_MT_SET || mt == OMCI_MT_GET)
		s->blen = 2;
}

static struct gpon_olt_step *add(struct gpon_olt_omci *o, u8 phase, u8 mt,
				 u16 class_id, u16 inst, u8 flags)
{
	struct gpon_olt_step *s;

	if (o->nsteps >= GPON_OLT_STEPS) {
		/* the last slot becomes a step the runner refuses */
		s = &o->step[GPON_OLT_STEPS - 1];
		s->flags |= F_BAD;
		return s;
	}
	s = &o->step[o->nsteps++];
	init_step(s, phase, mt, class_id, inst, flags);
	return s;
}

static struct gpon_olt_step *local(struct gpon_olt_omci *o, u8 phase, u16 what,
				   u8 flags)
{
	return add(o, phase, 0, 0, what, flags);
}

static struct gpon_olt_step *get(struct gpon_olt_omci *o, u8 phase,
				 u16 class_id, u16 inst, u16 mask, u8 flags)
{
	struct gpon_olt_step *s = add(o, phase, OMCI_MT_GET, class_id, inst,
				      flags);

	omci_put_be16(s->body, mask);
	return s;
}

static struct gpon_olt_step *create(struct gpon_olt_omci *o, u16 class_id,
				    u16 inst, u8 flags)
{
	return add(o, GPON_OLT_PH_PROVISION, OMCI_MT_CREATE, class_id, inst,
		   F_MDS | flags);
}

static struct gpon_olt_step *set(struct gpon_olt_omci *o, u16 class_id,
				 u16 inst, u8 flags)
{
	return add(o, GPON_OLT_PH_PROVISION, OMCI_MT_SET, class_id, inst,
		   F_MDS | F_READBACK | flags);
}

/* Reserve attribute @attr of the step's class, in ascending order. */
static u8 *slot(struct gpon_olt_step *s, u8 attr, u8 *size)
{
	u8 sz = attr && attr <= 16 ? attr_size(s->class_id, attr) : 0;
	unsigned int i;
	u8 *p;

	for (i = attr ? attr - 1u : 16u; i < 16 && sz; i++)
		if (s->size[i])
			sz = 0;
	if (!sz || s->blen + sz > sizeof(s->body)) {
		s->flags |= F_BAD;
		return NULL;
	}
	p = s->body + s->blen;
	memset(p, 0, sz);
	s->size[attr - 1] = sz;
	s->blen += sz;
	if (s->mt == OMCI_MT_SET)
		omci_put_be16(s->body, be16(s->body) | OMCI_ATTR_BIT(attr));
	*size = sz;
	return p;
}

static void put_num(struct gpon_olt_step *s, u8 attr, u32 v)
{
	u8 sz, i;
	u8 *p = slot(s, attr, &sz);

	for (i = 0; p && i < sz && i < 4; i++)
		p[sz - 1 - i] = (u8)(v >> (8 * i));
}

static void put_str(struct gpon_olt_step *s, u8 attr, const void *v,
		    unsigned int n)
{
	u8 sz;
	u8 *p = slot(s, attr, &sz);

	if (p)
		memcpy(p, v, n < sz ? n : sz);
}

static void bridge_port(struct gpon_olt_step *s, u16 port, u8 tp_type,
			u16 tp, u8 mac_depth)
{
	put_num(s, 1, OLT_BRIDGE);
	put_num(s, 2, port);
	put_num(s, 3, tp_type);
	put_num(s, 4, tp);
	put_num(s, 5, 0);
	put_num(s, 6, 1);
	put_num(s, 7, 0);
	put_num(s, 8, 1);
	put_num(s, 9, 1);
	put_num(s, 13, mac_depth);
}

static void vlan_row(const struct gpon_olt_profile *p, bool tag, u8 *row)
{
	struct gpon_ext_vlan_row r = {
		.f_out_pri = GPON_VLAN_PRI_NONE, .f_out_vid = GPON_VLAN_VID_ANY,
		.f_in_pri = GPON_VLAN_PRI_NONE, .f_in_vid = GPON_VLAN_VID_ANY,
		.t_out_pri = GPON_VLAN_PRI_NONE, .t_in_pri = GPON_VLAN_PRI_NONE,
	};

	if (tag) {
		r.t_in_pri = p->pbit;
		r.t_in_vid = p->vlan;
		r.t_in_tpid = 4;	/* TPID 0x8100 */
	}
	gpon_ext_vlan_row_encode(&r, row);
}

static bool locked(const struct gpon_olt_omci *o, u16 class_id, u16 inst,
		   u8 attr)
{
	u32 v;

	return !mib_u32(o, class_id, inst, attr, &v) || v != 0;
}

static void uni_port(struct gpon_olt_omci *o, u16 port, u16 class_id,
		     u16 inst, u8 tp_type, u8 assoc, bool tag)
{
	u8 admin = class_id == OMCI_ME_PPTP_ETH_UNI ? 5 : 1;
	struct gpon_olt_step *s;
	u8 row[GPON_EXT_VLAN_ROW_LEN];

	if (locked(o, class_id, inst, admin))
		put_num(set(o, class_id, inst, 0), admin, 0);
	bridge_port(create(o, OMCI_ME_MAC_BRIDGE_PORT, port, 0), port, tp_type,
		    inst, class_id == OMCI_ME_PPTP_ETH_UNI ? o->prof.uni_mac_limit : 0);
	s = create(o, OMCI_ME_EXT_VLAN, port, 0);
	put_num(s, 1, assoc);
	put_num(s, 7, inst);
	s = set(o, OMCI_ME_EXT_VLAN, port, 0);
	put_num(s, 3, TPID_C);
	put_num(s, 4, TPID_C);
	if (class_id == OMCI_ME_VEIP) {	/* no row, as stock: "untagged only" kills a tagged WAN of the ONU's router */
		put_num(s, 5, 0);
		return;
	}
	put_num(s, 5, 0);
	vlan_row(&o->prof, tag, row);
	put_str(set(o, OMCI_ME_EXT_VLAN, port, F_TABLE), 6, row, sizeof(row));
}

static void insert_uni(struct gpon_olt_omci *o, u16 inst)
{
	unsigned int i, j;

	for (i = 0; i < o->nuni; i++)
		if (o->uni[i] == inst)
			return;
	if (o->nuni >= GPON_OLT_UNIS)
		return;
	for (i = 0; i < o->nuni && o->uni[i] < inst; i++)
		;
	for (j = o->nuni; j > i; j--)
		o->uni[j] = o->uni[j - 1];
	o->uni[i] = inst;
	o->nuni++;
}

static void lowest(u16 inst, bool *have, u16 *best)
{
	if (!*have || inst < *best)
		*best = inst;
	*have = true;
}

/* The profile's service as GEMs, the service GEM first, grouped by C-VLAN (a group = one ANI bridge port) and by
 * T-CONT (one per distinct Alloc-ID, the service's first).  PURE. */
struct olt_plan {
	struct olt_gem {
		u16 gem;
		u16 alloc;
		u16 vlan;
		u8 pbits;
		u32 cir, pir, cbs, pbs;	/* its ME 280, none when pir is 0 */
	} g[GPON_OLT_GEMS];
	u8 n;
	u8 group[GPON_OLT_GEMS];	/* GEM i's VLAN group */
	u8 lead[GPON_OLT_GEMS];		/* group k's first GEM */
	u8 ngroup;
	u8 tc[GPON_OLT_GEMS];		/* GEM i's T-CONT index */
	u16 alloc[GPON_OLT_TCONTS];
	u8 ntc;
	bool too_many_tconts;
};

static void plan_of(const struct gpon_olt_profile *p, struct olt_plan *pl)
{
	unsigned int i, j, n = p->ngem < GPON_OLT_GEMS - 1 ? p->ngem : GPON_OLT_GEMS - 1;

	memset(pl, 0, sizeof(*pl));
	pl->g[0].gem = p->gem_port;
	pl->g[0].alloc = p->alloc_id;
	pl->g[0].vlan = p->vlan;
	pl->g[0].pbits = 0xff;
	pl->g[0].cir = p->us_cir;
	pl->g[0].pir = p->us_pir;
	pl->g[0].cbs = p->us_cbs;
	pl->g[0].pbs = p->us_pbs;
	for (i = 0; i < n; i++) {
		struct olt_gem *g = &pl->g[i + 1];

		g->gem = p->gem[i].gem_port;
		g->alloc = p->gem[i].alloc_id;
		g->vlan = p->gem[i].vlan;
		g->pbits = p->gem[i].pbits;
		g->cir = p->gem[i].us_cir;
		g->pir = p->gem[i].us_pir;
		g->cbs = p->gem[i].us_cbs;
		g->pbs = p->gem[i].us_pbs;
		if (g->vlan == p->vlan)
			pl->g[0].pbits &= (u8)~g->pbits;	/* the service GEM keeps what the others leave */
	}
	pl->n = (u8)(n + 1);
	for (i = 0; i < pl->n; i++) {
		for (j = 0; j < i && pl->g[j].vlan != pl->g[i].vlan; j++)
			;
		if (j == i)
			pl->lead[pl->ngroup++] = (u8)i;
		pl->group[i] = j == i ? pl->ngroup - 1 : pl->group[j];
		for (j = 0; j < pl->ntc && pl->alloc[j] != pl->g[i].alloc; j++)
			;
		if (j == pl->ntc) {
			if (pl->ntc == GPON_OLT_TCONTS) {
				pl->too_many_tconts = true;
				j = 0;
			} else {
				pl->alloc[pl->ntc++] = pl->g[i].alloc;
			}
		}
		pl->tc[i] = (u8)j;
	}
}

/* group @k is reached through an 802.1p mapper: several GEMs, or one that takes only some p-bits */
static bool mapped(const struct olt_plan *pl, unsigned int k)
{
	unsigned int i, n = 0;

	for (i = 0; i < pl->n; i++)
		n += pl->group[i] == k;
	return n > 1 || pl->g[pl->lead[k]].pbits != 0xff;
}

/* -> the GEM of group @k that carries p-bit @b, -1 for none */
static int gem_of_pbit(const struct olt_plan *pl, unsigned int k, unsigned int b)
{
	unsigned int i;

	for (i = 0; i < pl->n; i++)
		if (pl->group[i] == k && (pl->g[i].pbits & (1u << b)))
			return (int)i;
	return -1;
}

const char *gpon_olt_gems_check(const struct gpon_olt_profile *p)
{
	struct olt_plan pl;
	unsigned int i, j;

	if (p->ngem > GPON_OLT_GEMS - 1)
		return "too many GEM ports";
	plan_of(p, &pl);
	if (pl.too_many_tconts)
		return "too many T-CONTs";
	for (i = 0; i < pl.n; i++) {
		if (!pl.g[i].gem || pl.g[i].gem >= GPON_MCAST_GEM_PORT || !pl.g[i].alloc || pl.g[i].alloc > 0xfff)
			return "a GEM port out of 1..4094 (4095: broadcast) or an Alloc-ID out of 1..4095";
		if (pl.g[i].vlan > 4094)
			return "a VLAN out of 0..4094";
		if (!pl.g[i].pbits)
			return i ? "a GEM port with no p-bit" : "the service GEM keeps no p-bit";
		if (pl.g[i].cir > pl.g[i].pir || (!pl.g[i].pir && (pl.g[i].cbs || pl.g[i].pbs)))
			return "a committed rate above the peak rate, or a burst with no peak rate";
		if (pl.ngroup > 1 && !pl.g[i].vlan)
			return "VLAN 0 (every VLAN) with other VLANs";
		for (j = 0; j < i; j++) {
			if (pl.g[j].gem == pl.g[i].gem)
				return "a GEM port twice";
			if (pl.group[j] == pl.group[i] && (pl.g[j].pbits & pl.g[i].pbits))
				return "two GEM ports of one VLAN share a p-bit";
		}
	}
	return NULL;
}

/* @inst into the sorted @list of @n (at most @max) */
static void insert_sorted(u16 *list, unsigned int *n, unsigned int max, u16 inst)
{
	unsigned int i, j;

	if (*n >= max)
		return;
	for (i = 0; i < *n && list[i] < inst; i++)
		;
	for (j = *n; j > i; j--)
		list[j] = list[j - 1];
	list[i] = inst;
	(*n)++;
}

static bool pick_resources(struct gpon_olt_omci *o, const struct olt_plan *pl)
{
	u16 free_tcont[GPON_OLT_TCONTS];
	unsigned int i, t, nfree = 0;
	bool pq;
	u32 v;

	o->nuni = 0;
	o->has_veip = false;
	o->has_tr069 = false;
	for (i = 0; i < o->nmib; i++) {
		const struct gpon_olt_attr *e = &o->mib[i];

		/* unassigned: 0xff, or no 12-bit Alloc-ID at all (0xffff, ZTE's 0xff00) */
		if (e->class_id == OMCI_ME_TCONT && e->attr == 1 &&
		    mib_u32(o, e->class_id, e->inst, 1, &v) &&
		    (v == 0xff || v > 0xfff))
			insert_sorted(free_tcont, &nfree, pl->ntc, e->inst);
		else if (e->class_id == OMCI_ME_PPTP_ETH_UNI)
			insert_uni(o, e->inst);
		else if (e->class_id == OMCI_ME_VEIP)
			lowest(e->inst, &o->has_veip, &o->veip);
		else if (e->class_id == OMCI_ME_TR069_SERVER)
			lowest(e->inst, &o->has_tr069, &o->tr069);
	}
	if (nfree < pl->ntc) {
		fault(o, GPON_OLT_WHY_NO_TCONT, 1, pl->ntc, nfree);
		return false;
	}
	if (!o->nuni && !o->has_veip) {
		fault(o, GPON_OLT_WHY_NO_UNI, 0, 1, 0);
		return false;
	}
	o->ntcont = pl->ntc;
	for (t = 0; t < pl->ntc; t++) {
		o->tcont[t] = free_tcont[t];
		o->pq_us[t] = 0;
		pq = false;
		for (i = 0; i < o->nmib; i++) {
			const struct gpon_olt_attr *e = &o->mib[i];

			if (e->class_id == OMCI_ME_PRIORITY_QUEUE && e->attr == 6 &&
			    e->inst >= 0x8000 &&
			    mib_u32(o, e->class_id, e->inst, 6, &v) &&
			    (v >> 16) == o->tcont[t])
				lowest(e->inst, &pq, &o->pq_us[t]);
		}
	}
	return true;
}

static void plan_acs(struct gpon_olt_omci *o)
{
	const struct gpon_olt_profile *p = &o->prof;
	unsigned int len = text_len(p->acs_url, GPON_OLT_URL_LEN);
	unsigned int parts = (len + GPON_OLT_PART_LEN - 1) / GPON_OLT_PART_LEN;
	unsigned int i;
	struct gpon_olt_step *s;

	if (!o->has_tr069) {
		struct gpon_olt_fail f = {
			.why = GPON_OLT_WHY_NO_TR069,
			.class_id = OMCI_ME_TR069_SERVER, .want = 1,
		};

		o->acs = GPON_OLT_CHECK_FAIL;
		o->acs_fail = f;
		return;
	}
	create(o, OMCI_ME_LARGE_STRING, OLT_STRING, F_ACS);
	put_num(set(o, OMCI_ME_LARGE_STRING, OLT_STRING, F_ACS), 1, parts);
	for (i = 0; i < parts; i++)
		put_str(set(o, OMCI_ME_LARGE_STRING, OLT_STRING, F_ACS), (u8)(2 + i),
			p->acs_url + i * GPON_OLT_PART_LEN,
			len - i * GPON_OLT_PART_LEN);
	create(o, OMCI_ME_AUTH_SECURITY, OLT_AUTH, F_ACS);
	put_num(set(o, OMCI_ME_AUTH_SECURITY, OLT_AUTH, F_ACS), 1,
		p->acs_user[0] ? 1 : 0);
	put_str(set(o, OMCI_ME_AUTH_SECURITY, OLT_AUTH, F_ACS), 2, p->acs_user,
		text_len(p->acs_user, GPON_OLT_PART_LEN));
	put_str(set(o, OMCI_ME_AUTH_SECURITY, OLT_AUTH, F_ACS), 3, p->acs_password,
		text_len(p->acs_password, GPON_OLT_PART_LEN));
	s = create(o, OMCI_ME_NET_ADDR, OLT_ADDRESS, F_ACS);
	put_num(s, 1, OLT_AUTH);
	put_num(s, 2, OLT_STRING);
	s = set(o, OMCI_ME_TR069_SERVER, o->tr069, F_ACS);
	put_num(s, 1, 0);
	put_num(s, 2, OLT_ADDRESS);
	if (p->acs_tag != 0xffff)
		put_num(s, 3, p->acs_tag);
	local(o, GPON_OLT_PH_ACS, LOCAL_ACS_DONE, F_ACS);
}

/* The main SSID of each band the profile names, on the HSGQ per-SSID MEs 65385/65386 (G.988 has no
 * WLAN ME); band b's main SSID is instance 4b, as the ONUs number them.  Always WPA2-PSK, never open. */
static void plan_wifi(struct gpon_olt_omci *o)
{
	unsigned int b, planned = 0;
	struct gpon_olt_step *s;

	for (b = 0; b < GPON_OLT_WIFI_BANDS; b++) {
		const struct gpon_olt_wifi *w = &o->prof.wifi[b];
		u16 inst = (u16)(b * OMCI_WIFI_SSIDS);

		if (!w->ssid[0])
			continue;
		if (mib_index(o, OMCI_ME_WLAN_COMMON, inst, 0) < 0 ||
		    mib_index(o, OMCI_ME_WLAN_SECURITY, inst, 0) < 0) {
			struct gpon_olt_fail f = {
				.why = GPON_OLT_WHY_NO_WIFI, .class_id = OMCI_ME_WLAN_COMMON, .inst = inst, .want = 1,
			};

			o->wifi = GPON_OLT_CHECK_FAIL;
			o->wifi_fail = f;
			o->nsteps = 0;
			return;
		}
		s = add(o, GPON_OLT_PH_ONLINE, OMCI_MT_SET, OMCI_ME_WLAN_COMMON, inst, F_MDS | F_READBACK | F_WIFI);
		put_str(s, 3, w->ssid, text_len(w->ssid, GPON_OLT_WIFI_LEN));
		put_num(s, 11, w->enabled);
		s = add(o, GPON_OLT_PH_ONLINE, OMCI_MT_SET, OMCI_ME_WLAN_SECURITY, inst, F_MDS | F_READBACK | F_WIFI);
		put_num(s, 1, 3);	/* WPA2 */
		put_str(s, 2, w->key, text_len(w->key, GPON_OLT_WIFI_LEN));
		planned++;
	}
	if (planned)
		local(o, GPON_OLT_PH_ONLINE, LOCAL_WIFI_DONE, F_WIFI);
}

void gpon_olt_omci_wifi(struct gpon_olt_omci *o, unsigned int band, const struct gpon_olt_wifi *w)
{
	if (band >= GPON_OLT_WIFI_BANDS)
		return;
	o->prof.wifi[band] = *w;
	o->wifi = GPON_OLT_CHECK_NONE;
	o->wifi_due = true;
}

/* ---- the routing ONU's settings (gpon_olt_hgu.h), one item per plan, as the stock G01 lays them out ---- */

enum { LOCAL_HGU_DONE = 0x100 };	/* past the LOCAL_* above */

/* what each routed WAN got from its network (ME 249 #3 status, #4-#6 address, mask, gateway), read with the optics */
static void plan_wan_status(struct gpon_olt_omci *o)
{
	unsigned int i;

	for (i = 0; i < GPON_OLT_HGU_WANS; i++)
		if (o->hgu.on_onu[1] & (1u << i) && (o->hgu.conf.wan[i].mode == GPON_OLT_WAN_DHCP ||
						     o->hgu.conf.wan[i].mode == GPON_OLT_WAN_PPPOE))
			get(o, GPON_OLT_PH_ONLINE, OMCI_ME_HGU_WAN_DATA, (u16)i, OMCI_ATTR_BIT(3) | OMCI_ATTR_BIT(4) |
			    OMCI_ATTR_BIT(5) | OMCI_ATTR_BIT(6), F_OPTIONAL);
}

static struct gpon_olt_step *hgu_step(struct gpon_olt_omci *o, u8 mt, u16 class_id, u16 inst)
{
	return add(o, GPON_OLT_PH_ONLINE, mt, class_id, inst, F_MDS | F_WIFI);
}

/* @s, or a new Set of the same ME when attribute @attr does not fit in it */
static struct gpon_olt_step *room(struct gpon_olt_omci *o, struct gpon_olt_step *s, u8 attr)
{
	return s->blen + attr_size(s->class_id, attr) <= sizeof(s->body) ? s : hgu_step(o, OMCI_MT_SET, s->class_id, s->inst);
}

static void hgu_num(struct gpon_olt_omci *o, struct gpon_olt_step **s, u8 attr, u32 v)
{
	*s = room(o, *s, attr);
	put_num(*s, attr, v);
}

static void hgu_bytes(struct gpon_olt_omci *o, struct gpon_olt_step **s, u8 attr, const void *v, unsigned int n)
{
	*s = room(o, *s, attr);
	put_str(*s, attr, v, n);
}

/* characters @from.. of the text @v, as many as the attribute holds */
static void hgu_text(struct gpon_olt_omci *o, struct gpon_olt_step **s, u8 attr, const char *v, unsigned int from)
{
	unsigned int n = text_len(v, GPON_OLT_HGU_PPPOE_LEN);

	hgu_bytes(o, s, attr, v + (from < n ? from : n), from < n ? n - from : 0);
}

static void plan_wan_ipv6(struct gpon_olt_omci *o, u16 inst, const struct gpon_olt_wan *w)
{
	static const u8 none[16];
	bool dns = memcmp(w->dns6[0], none, sizeof(none)) != 0;
	struct gpon_olt_step *s;

	hgu_step(o, OMCI_MT_CREATE, OMCI_ME_HGU_WAN_IPV6, inst);
	s = hgu_step(o, OMCI_MT_SET, OMCI_ME_HGU_WAN_IPV6, inst);
	hgu_num(o, &s, 1, w->ip6);
	hgu_num(o, &s, 2, 1);	/* request options */
	hgu_bytes(o, &s, 3, w->addr6, 16);
	hgu_num(o, &s, 4, w->prefix6);
	hgu_bytes(o, &s, 5, w->gw6, 16);
	hgu_num(o, &s, 6, !dns);	/* DNS servers: asked, or the two below */
	if (dns) {
		hgu_bytes(o, &s, 7, w->dns6[0], 16);
		hgu_bytes(o, &s, 8, w->dns6[1], 16);
	}
}

/* a changed WAN is deleted and created again; #13 of ME 249, last, makes the ONU apply it */
static void plan_wan(struct gpon_olt_omci *o, u16 inst)
{
	const struct gpon_olt_wan *w = &o->hgu.conf.wan[inst];
	static const u8 none[4];
	u8 attr;
	u16 bit = (u16)(1u << inst);
	bool v6 = w->mode != GPON_OLT_WAN_BRIDGE && (w->proto & GPON_OLT_WAN_IPV6);
	struct gpon_olt_step *s;

	for (attr = 3; attr <= 6; attr++)	/* what the WAN had got */
		mib_put(o, OMCI_ME_HGU_WAN_DATA, inst, attr, none, attr_size(OMCI_ME_HGU_WAN_DATA, attr));
	if (o->hgu.on_onu[1] & bit)
		hgu_step(o, OMCI_MT_DELETE, OMCI_ME_HGU_WAN_DATA, inst);
	if (o->hgu.on_onu[0] & bit)
		hgu_step(o, OMCI_MT_DELETE, OMCI_ME_HGU_WAN_PROFILE, inst);
	if (o->hgu.on_onu[2] & bit)
		hgu_step(o, OMCI_MT_DELETE, OMCI_ME_HGU_WAN_IPV6, inst);
	if (!(o->hgu.conf.set & bit))
		return;
	s = hgu_step(o, OMCI_MT_CREATE, OMCI_ME_HGU_WAN_PROFILE, inst);
	put_num(s, 1, w->mode != GPON_OLT_WAN_BRIDGE);
	put_num(s, 2, w->type);
	put_num(s, 3, w->vlan != 0);
	put_num(s, 4, w->vlan);
	put_num(s, 5, w->pri);
	put_num(s, 6, w->mtu);
	put_num(s, 7, w->igmp);
	put_num(s, 8, (w->ports & 0xff) | (w->ports << 1 & 0x1e00));	/* the second radio's SSIDs start at bit 9 */
	put_num(s, 9, w->mvlan);
	s = hgu_step(o, OMCI_MT_CREATE, OMCI_ME_HGU_WAN_DATA, inst);
	put_num(s, 1, w->mode == GPON_OLT_WAN_BRIDGE ? 0 : w->mode);
	put_num(s, 2, w->proto);
	s = hgu_step(o, OMCI_MT_SET, OMCI_ME_HGU_WAN_DATA, inst);
	switch (w->mode) {
	case GPON_OLT_WAN_STATIC:
		hgu_num(o, &s, 4, w->ip);
		hgu_num(o, &s, 5, w->mask);
		hgu_num(o, &s, 6, w->gw);
		hgu_num(o, &s, 8, w->dns[0]);
		hgu_num(o, &s, 9, w->dns[1]);
		break;
	case GPON_OLT_WAN_DHCP:
		hgu_num(o, &s, 7, w->dns[0] != 0);
		hgu_num(o, &s, 8, w->dns[0]);
		hgu_num(o, &s, 9, w->dns[1]);
		break;
	case GPON_OLT_WAN_PPPOE:
		hgu_num(o, &s, 10, w->auth);
		hgu_text(o, &s, 11, w->user, 0);
		hgu_text(o, &s, 12, w->password, 0);
		if (w->service[0])
			hgu_bytes(o, &s, 14, w->service, text_len(w->service, GPON_OLT_HGU_SERVICE_LEN));
		if (text_len(w->user, 25) > 24 || text_len(w->password, 25) > 24) {
			s = hgu_step(o, OMCI_MT_SET, OMCI_ME_HGU_WAN_PPPOE, inst);
			hgu_text(o, &s, 1, w->user, 24);
			hgu_text(o, &s, 2, w->user, 48);
			hgu_text(o, &s, 3, w->password, 24);
			hgu_text(o, &s, 4, w->password, 48);
		}
		break;
	}
	if (v6)
		plan_wan_ipv6(o, inst, w);
	if (w->mode != GPON_OLT_WAN_BRIDGE)
		s = hgu_step(o, OMCI_MT_SET, OMCI_ME_HGU_WAN_DATA, inst);
	hgu_num(o, &s, 13, 1);
}

static void plan_acl(struct gpon_olt_omci *o)
{
	const struct gpon_olt_hgu_acl *a = &o->hgu.conf.acl;
	const u16 port[] = { a->telnet, a->http, a->https };
	struct gpon_olt_step *s;
	unsigned int i;

	hgu_step(o, OMCI_MT_CREATE, OMCI_ME_HSGQ_WAN_ACL, 0);
	s = hgu_step(o, OMCI_MT_SET, OMCI_ME_HSGQ_WAN_ACL, 0);
	for (i = 0; i < ARRAY_SIZE(port); i++) {
		hgu_num(o, &s, (u8)(2 * i + 1), port[i] != 0);
		if (port[i])
			hgu_num(o, &s, (u8)(2 * i + 2), port[i]);
	}
	hgu_num(o, &s, 7, a->icmp);
}

static void plan_lan(struct gpon_olt_omci *o)
{
	const struct gpon_olt_hgu_lan *l = &o->hgu.conf.lan;
	struct gpon_olt_step *s = hgu_step(o, OMCI_MT_SET, OMCI_ME_HGU_LAN_DHCP, 0);

	hgu_num(o, &s, 1, l->ip);
	hgu_num(o, &s, 2, l->mask);
	if (l->dhcp == GPON_OLT_LAN_DHCP_SERVER)
		hgu_num(o, &s, 3, l->gw ? l->gw : l->ip);
	hgu_num(o, &s, 4, l->dhcp);
	if (l->dhcp == GPON_OLT_LAN_DHCP_RELAY)
		hgu_num(o, &s, 5, l->relay);
	if (l->dhcp != GPON_OLT_LAN_DHCP_SERVER)
		return;
	hgu_num(o, &s, 6, l->start);
	hgu_num(o, &s, 7, l->end);
	hgu_num(o, &s, 8, l->lease);
	hgu_bytes(o, &s, 9, l->domain, text_len(l->domain, GPON_OLT_HGU_NAME_LEN));
	hgu_num(o, &s, 10, l->dns[0] != 0);
	if (l->dns[0]) {
		hgu_num(o, &s, 11, l->dns[0]);
		hgu_num(o, &s, 12, l->dns[1]);
	}
}

static void plan_account(struct gpon_olt_omci *o, u8 rights)
{
	const struct gpon_olt_hgu_account *a = &o->hgu.conf.account[rights];
	struct gpon_olt_step *s;

	hgu_step(o, OMCI_MT_CREATE, OMCI_ME_HGU_ACCOUNT, 1);
	s = hgu_step(o, OMCI_MT_SET, OMCI_ME_HGU_ACCOUNT, 1);
	hgu_num(o, &s, 7, rights);
	hgu_bytes(o, &s, 8, a->name, text_len(a->name, GPON_OLT_HGU_NAME_LEN));
	hgu_bytes(o, &s, 9, a->password, text_len(a->password, GPON_OLT_HGU_NAME_LEN));
}

/* A stock ONU answers result 0 for an ME it does not have: only a Get tells, its mask is then empty. One attribute of
 * each ME the item wrote, its value not compared */
static void plan_hgu_proof(struct gpon_olt_omci *o)
{
	unsigned int i, n = o->nsteps;
	u16 last = 0;

	for (i = 0; i < n; i++) {
		const struct gpon_olt_step *s = &o->step[i];

		if (s->mt == OMCI_MT_DELETE || s->class_id == last)
			continue;
		last = s->class_id;
		get(o, GPON_OLT_PH_ONLINE, last, s->inst, OMCI_ATTR_BIT(last == OMCI_ME_HGU_ACCOUNT ? 7 : 1), F_WIFI);
	}
}

/* the first item due; one cleared leaves nothing to send but a WAN's deletion */
static void plan_hgu(struct gpon_olt_omci *o)
{
	unsigned int item = 0;

	while (!(o->hgu.due & (1u << item)))
		item++;
	o->hgu.due &= (u16)~(1u << item);
	o->hgu.sending = (u8)(item + 1);
	if (item < GPON_OLT_HGU_WANS)
		plan_wan(o, (u16)item);
	else if (!(o->hgu.conf.set & (1u << item)))
		;
	else if (item == GPON_OLT_HGU_ACL)
		plan_acl(o);
	else if (item == GPON_OLT_HGU_LAN)
		plan_lan(o);
	else
		plan_account(o, (u8)(item - GPON_OLT_HGU_USER));
	plan_hgu_proof(o);
	local(o, GPON_OLT_PH_ONLINE, LOCAL_HGU_DONE, F_WIFI);
}

static void hgu_done(struct gpon_olt_omci *o)
{
	unsigned int item = o->hgu.sending - 1u;
	u16 bit = (u16)(1u << item);

	o->hgu.sending = 0;
	o->hgu.check[item] = o->hgu.conf.set & bit ? GPON_OLT_CHECK_PASS : GPON_OLT_CHECK_NONE;
}

/* the ONU accepted @s: a WAN ME created is ours from now, one deleted no longer */
static void hgu_own(struct gpon_olt_omci *o, const struct gpon_olt_step *s)
{
	static const u16 me[] = { OMCI_ME_HGU_WAN_PROFILE, OMCI_ME_HGU_WAN_DATA, OMCI_ME_HGU_WAN_IPV6 };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(me); i++)
		if (s->class_id == me[i] && s->mt == OMCI_MT_CREATE)
			o->hgu.on_onu[i] |= (u16)(1u << s->inst);
		else if (s->class_id == me[i] && s->mt == OMCI_MT_DELETE)
			o->hgu.on_onu[i] &= (u16)~(1u << s->inst);
}

/* what an ONU answers to an HGU step that is already as asked: an ME without create-time values exists, a deleted one is
 * not there; and ME 65350 names the attributes it does not hold (9), which the stock G01 accepts */
static bool hgu_accepts(const struct gpon_olt_omci *o, const struct gpon_olt_step *s, u8 rc)
{
	if (!o->hgu.sending || !(s->flags & F_WIFI))
		return false;
	switch (s->mt) {
	case OMCI_MT_CREATE:
		return rc == OMCI_RC_INST_EXISTS && !s->blen;
	case OMCI_MT_DELETE:
		return rc == OMCI_RC_UNKNOWN_INST || rc == OMCI_RC_UNKNOWN_ME;
	}
	return rc == OMCI_RC_ATTR_FAILED && s->class_id == OMCI_ME_HGU_WAN_IPV6;
}

bool gpon_olt_omci_reboot(struct gpon_olt_omci *o)
{
	if (!o->online)
		return false;
	o->reboot = GPON_OLT_CHECK_NONE;
	o->reboot_due = true;
	return true;
}

/* the TCI an ANI port's VLAN filter admits for group @k: the service VLAN keeps its p-bit (the filter checks the VID) */
static u16 group_tci(const struct gpon_olt_profile *p, const struct olt_plan *pl, unsigned int k)
{
	u16 vlan = pl->g[pl->lead[k]].vlan;

	return (u16)((vlan == p->vlan ? p->pbit << 13 : 0) | vlan);
}

/* Downstream broadcast and multicast: GEM port 4095 into the bridge, the stock G01's four messages.  Created once after
 * the MIB reset: a live ONU answered a delete and re-create with 0 and passed no broadcast until its reboot. */
static void plan_broadcast(struct gpon_olt_omci *o)
{
	static const u8 every_group[12] = { GPON_MCAST_GEM_PORT >> 8, GPON_MCAST_GEM_PORT & 0xff, 0, 0,
					    224, 0, 0, 0, 239, 255, 255, 255 };
	struct gpon_olt_step *s = create(o, OMCI_ME_GEM_CTP, OLT_BCAST, F_OPTIONAL);

	put_num(s, 1, GPON_MCAST_GEM_PORT);
	put_num(s, 2, 0);
	put_num(s, 3, GPON_GEM_DS);
	put_num(create(o, OMCI_ME_MCAST_GEM_IW_TP, OLT_BCAST, F_OPTIONAL), 1, OLT_BCAST);
	s = add(o, GPON_OLT_PH_PROVISION, OMCI_MT_SET, OMCI_ME_MCAST_GEM_IW_TP, OLT_BCAST, F_MDS | F_OPTIONAL);
	put_str(s, 9, every_group, sizeof(every_group));
	bridge_port(create(o, OMCI_ME_MAC_BRIDGE_PORT, OLT_BCAST_PORT, F_OPTIONAL), 0xff, OMCI_BRIDGE_TP_MCAST_GEM_IW,
		    OLT_BCAST, 0);
}

static void plan_service(struct gpon_olt_omci *o)
{
	const struct gpon_olt_profile *p = &o->prof;
	struct gpon_olt_step *s;
	struct olt_plan pl;
	u16 port = 0;
	unsigned int i, k, b;
	const char *bad = gpon_olt_gems_check(p);

	if (bad) {
		fault(o, GPON_OLT_WHY_PLAN, 0, 0, p->ngem);
		return;
	}
	plan_of(p, &pl);
	if (!pick_resources(o, &pl))
		return;
	for (i = 0; i < pl.ntc; i++)
		put_num(set(o, OMCI_ME_TCONT, o->tcont[i], 0), 1, pl.alloc[i]);
	s = create(o, OMCI_ME_MAC_BRIDGE_SVC, OLT_BRIDGE, 0);
	put_num(s, 1, 0);
	put_num(s, 2, 1);
	put_num(s, 3, 0);
	put_num(s, 4, 0x8000);
	put_num(s, 5, 0x1400);
	put_num(s, 6, 0x0200);
	put_num(s, 7, 0x0f00);
	put_num(s, 8, 0);
	put_num(s, 9, p->mac_limit);
	put_num(s, 10, 0);
	for (i = 0; i < o->nuni; i++)
		uni_port(o, ++port, OMCI_ME_PPTP_ETH_UNI, o->uni[i], 1, 2,
			 p->vlan != 0 && !p->uni_transparent);
	if (o->has_veip)
		uni_port(o, ++port, OMCI_ME_VEIP, o->veip, 11, 10, false);
	o->ani_port = ++port;
	put_num(create(o, OMCI_ME_GAL_ETH_PROF, OLT_GAL, 0), 1, p->gem_payload);
	for (i = 0; i < pl.n; i++) {
		const struct olt_gem *g = &pl.g[i];
		bool via_mapper = mapped(&pl, pl.group[i]);

		if (g->pir) {
			s = create(o, OMCI_ME_GEM_TRAFFIC_DESC, (u16)(OLT_TD + i), 0);
			put_num(s, 1, g->cir);
			put_num(s, 2, g->pir);
			put_num(s, 3, g->cbs);
			put_num(s, 4, g->pbs);
		}
		s = create(o, OMCI_ME_GEM_CTP, (u16)(OLT_CTP + i), 0);
		put_num(s, 1, g->gem);
		put_num(s, 2, o->tcont[pl.tc[i]]);
		put_num(s, 3, GPON_GEM_BIDIR);
		put_num(s, 4, o->pq_us[pl.tc[i]]);
		put_num(s, 5, g->pir ? OLT_TD + i : 0);
		put_num(s, 7, 0);
		s = create(o, OMCI_ME_GEM_IW_TP, (u16)(OLT_IWTP + i), 0);
		put_num(s, 1, OLT_CTP + i);
		put_num(s, 2, via_mapper ? 5 : 1);	/* 802.1p mapper, else MAC bridged LAN */
		put_num(s, 3, via_mapper ? OLT_MAPPER + pl.group[i] : OLT_BRIDGE);
		put_num(s, 4, 0);
		put_num(s, 7, OLT_GAL);
	}
	for (k = 0; k < pl.ngroup; k++) {
		u16 ani = (u16)(o->ani_port + k);

		if (mapped(&pl, k)) {
			s = create(o, OMCI_ME_PBIT_MAPPER, (u16)(OLT_MAPPER + k), 0);
			put_num(s, 1, 0xffff);
			for (b = 0; b < 8; b++) {
				int g = gem_of_pbit(&pl, k, b);

				put_num(s, (u8)(2 + b), g < 0 ? 0xffff : OLT_IWTP + (unsigned int)g);
			}
			put_num(s, 10, 1);	/* an untagged frame takes the default p-bit */
			put_num(s, 12, 0);
			put_num(s, 13, 0);	/* bridging mapping */
			bridge_port(create(o, OMCI_ME_MAC_BRIDGE_PORT, ani, 0), ani, OMCI_BRIDGE_TP_PBIT_MAPPER,
				    (u16)(OLT_MAPPER + k), 0);
		} else {
			bridge_port(create(o, OMCI_ME_MAC_BRIDGE_PORT, ani, 0), ani, OMCI_BRIDGE_TP_GEM_IW,
				    (u16)(OLT_IWTP + pl.lead[k]), 0);
		}
		if (pl.g[pl.lead[k]].vlan) {
			u8 list[24] = { 0 };

			omci_put_be16(list, group_tci(p, &pl, k));
			s = create(o, OMCI_ME_VLAN_TAG_FILTER, ani, 0);
			put_str(s, 1, list, sizeof(list));
			put_num(s, 2, 0x10);
			put_num(s, 3, 1);
		}
	}
	plan_broadcast(o);

	get(o, GPON_OLT_PH_VERIFY, OMCI_ME_ONU_DATA, 0, OMCI_ATTR_BIT(1), 0);
	add(o, GPON_OLT_PH_VERIFY, OMCI_MT_MIB_UPLOAD, OMCI_ME_ONU_DATA, 0, 0);
	local(o, GPON_OLT_PH_VERIFY, LOCAL_GRAPH, 0);
	if (p->acs_url[0])
		plan_acs(o);
	get(o, GPON_OLT_PH_VERIFY, OMCI_ME_ONU_DATA, 0, OMCI_ATTR_BIT(1), 0);
	local(o, GPON_OLT_PH_VERIFY, LOCAL_ONLINE, 0);
}

/* The one rule for a value the ONU reads back otherwise than a Create/Set it answered 0 for, by a Get after the Set
 * or in the service graph (an error fails that step by its result): stock OLTs keep such an ONU in service, so ours
 * counts and names it and goes on. */
static void value_kept(struct gpon_olt_omci *o, u8 why, u8 mt, u16 class_id, u16 inst, u8 attr, u32 want, u32 got)
{
	const struct gpon_olt_fail f = { .why = why, .mt = mt, .attr = attr,
					 .class_id = class_id, .inst = inst, .want = want, .got = got };

	o->readback_diff++;
	o->readback_last = f;
}

/* The walk's order is fixed, so a walk's first graph_kept contradictions are the ones already kept. */
static bool graph_known(struct gpon_olt_omci *o)
{
	return ++o->graph_seen <= o->graph_kept;
}

static void readback_kept(struct gpon_olt_omci *o, u16 class_id, u16 inst, u8 attr, u32 want, u32 got)
{
	o->graph_kept++;
	value_kept(o, GPON_OLT_WHY_GRAPH, OMCI_MT_MIB_UPLOAD, class_id, inst, attr, want, got);
}

/* An upload that disagrees is asked once by Get, then the graph is judged again; what the Get confirms is kept. */
static bool expect(struct gpon_olt_omci *o, u16 class_id, u16 inst, u8 attr,
		   u32 want)
{
	struct gpon_olt_step *s = &o->step[o->cur];
	u32 got;

	if (!mib_u32(o, class_id, inst, attr, &got))
		got = 0xffffffff;
	else if (got == want)
		return true;
	if (graph_known(o))
		return true;
	if ((o->confirm_class == class_id && o->confirm_inst == inst &&
	     o->confirm_attr == attr) || o->nsteps + 2 > GPON_OLT_STEPS) {
		readback_kept(o, class_id, inst, attr, want, got);
		return true;
	}
	o->confirm_class = class_id;
	o->confirm_inst = inst;
	o->confirm_attr = attr;
	o->upload_disagree++;
	memmove(s + 3, s + 1, (o->nsteps - o->cur - 1) * sizeof(*s));
	o->nsteps += 2;
	init_step(s + 1, GPON_OLT_PH_VERIFY, OMCI_MT_GET, class_id, inst, 0);
	omci_put_be16(s[1].body, (u16)OMCI_ATTR_BIT(attr));
	init_step(s + 2, GPON_OLT_PH_VERIFY, 0, 0, LOCAL_GRAPH, 0);
	return false;
}

/* The service as the ONU's own upload states it, link by link. */
static void check_graph(struct gpon_olt_omci *o)
{
	const struct gpon_olt_profile *p = &o->prof;
	struct olt_plan pl;
	u16 port = 0;
	unsigned int i, k, b;

	plan_of(p, &pl);
	o->graph_seen = 0;
	for (i = 0; i < pl.ntc; i++)
		if (!expect(o, OMCI_ME_TCONT, o->tcont[i], 1, pl.alloc[i]))
			return;
	for (i = 0; i < pl.n; i++) {
		bool via_mapper = mapped(&pl, pl.group[i]);

		if (!expect(o, OMCI_ME_GEM_CTP, (u16)(OLT_CTP + i), 1, pl.g[i].gem) ||
		    !expect(o, OMCI_ME_GEM_CTP, (u16)(OLT_CTP + i), 2, o->tcont[pl.tc[i]]) ||
		    !expect(o, OMCI_ME_GEM_IW_TP, (u16)(OLT_IWTP + i), 1, OLT_CTP + i) ||
		    !expect(o, OMCI_ME_GEM_IW_TP, (u16)(OLT_IWTP + i), 2, via_mapper ? 5 : 1) ||
		    !expect(o, OMCI_ME_GEM_IW_TP, (u16)(OLT_IWTP + i), 3,
			    via_mapper ? OLT_MAPPER + pl.group[i] : OLT_BRIDGE))
			return;
	}
	for (k = 0; k < pl.ngroup; k++) {
		u16 ani = (u16)(o->ani_port + k);
		bool via_mapper = mapped(&pl, k);

		if (!expect(o, OMCI_ME_MAC_BRIDGE_PORT, ani, 1, OLT_BRIDGE) ||
		    !expect(o, OMCI_ME_MAC_BRIDGE_PORT, ani, 3,
			    via_mapper ? OMCI_BRIDGE_TP_PBIT_MAPPER : OMCI_BRIDGE_TP_GEM_IW) ||
		    !expect(o, OMCI_ME_MAC_BRIDGE_PORT, ani, 4, via_mapper ? OLT_MAPPER + k : OLT_IWTP + (unsigned int)pl.lead[k]))
			return;
		for (b = 0; via_mapper && b < 8; b++) {
			int g = gem_of_pbit(&pl, k, b);

			if (!expect(o, OMCI_ME_PBIT_MAPPER, (u16)(OLT_MAPPER + k), (u8)(2 + b),
				    g < 0 ? 0xffff : OLT_IWTP + (unsigned int)g))
				return;
		}
		if (pl.g[pl.lead[k]].vlan &&
		    (!expect(o, OMCI_ME_VLAN_TAG_FILTER, ani, 1, (u32)group_tci(p, &pl, k) << 16) ||
		     !expect(o, OMCI_ME_VLAN_TAG_FILTER, ani, 3, 1)))
			return;
	}
	if (mib_index(o, OMCI_ME_MAC_BRIDGE_SVC, OLT_BRIDGE, 0) < 0 && !graph_known(o))
		readback_kept(o, OMCI_ME_MAC_BRIDGE_SVC, OLT_BRIDGE, 0, 1, 0);
	for (i = 0; i < o->nuni + (o->has_veip ? 1u : 0u); i++) {
		u16 tp = i < o->nuni ? o->uni[i] : o->veip;

		port++;
		if (!expect(o, OMCI_ME_MAC_BRIDGE_PORT, port, 1, OLT_BRIDGE) ||
		    !expect(o, OMCI_ME_MAC_BRIDGE_PORT, port, 4, tp) ||
		    !expect(o, OMCI_ME_EXT_VLAN, port, 7, tp))
			return;
	}
	o->configured = true;
}

/* ---- answers ------------------------------------------------------------- */

static void mds_step(struct gpon_olt_omci *o)
{
	if (++o->mds == 0)
		o->mds = 1;
}

static unsigned int value_off(const struct gpon_olt_step *s, u8 attr)
{
	u16 mask = be16(s->body);
	unsigned int off = 2;
	u8 a;

	for (a = 1; a < attr; a++)
		if (mask & OMCI_ATTR_BIT(a))
			off += s->size[a - 1];
	return off;
}

static u16 chunk_of(const struct gpon_olt_step *s, u16 left)
{
	unsigned int sum = 0;
	u16 chunk = 0;
	u8 attr;

	for (attr = 1; attr <= 16; attr++) {
		u16 bit = (u16)OMCI_ATTR_BIT(attr);

		if (!(left & bit))
			continue;
		if (chunk && sum + s->size[attr - 1] > GET_VALUES)
			break;
		chunk |= bit;
		sum += s->size[attr - 1];
	}
	return chunk;
}

static void readback_next(struct gpon_olt_omci *o, u32 now)
{
	const struct gpon_olt_step *s = &o->step[o->cur];

	if (!o->rb_left) {
		next_step(o);
		return;
	}
	o->rb_chunk = chunk_of(s, o->rb_left);
	o->rb_left &= (u16)~o->rb_chunk;
	o->sub = SUB_READBACK;
	request_seq(o, OMCI_MT_GET, s->class_id, s->inst, o->rb_chunk, 0, 2, now);
}

static void table_next(struct gpon_olt_omci *o, u32 now)
{
	const struct gpon_olt_step *s = &o->step[o->cur];

	o->sub = SUB_TABLE;
	request_seq(o, OMCI_MT_GET_NEXT, s->class_id, s->inst, o->rb_chunk,
		    o->sub_i, 4, now);
}

static u8 only_attr(u16 mask)
{
	u8 a;

	for (a = 1; a <= 16; a++)
		if (mask & OMCI_ATTR_BIT(a))
			return a;
	return 0;
}

static void on_table_size(struct gpon_olt_omci *o, const u8 *pdu, u32 now)
{
	const struct gpon_olt_step *s = &o->step[o->cur];
	u8 row = s->size[only_attr(o->rb_chunk) - 1];
	u32 size = be_n(pdu + 11, 4);

	if (!size || size % row || size > GPON_OLT_TABLE_MAX) {
		table_verdict(o, GPON_OLT_CHECK_FAIL, row, size);
		readback_next(o, now);
		return;
	}
	o->sub_n = (u16)size;
	o->sub_i = 0;
	o->table_len = 0;
	table_next(o, now);
}

static void on_table_part(struct gpon_olt_omci *o, const u8 *pdu, u32 now)
{
	const struct gpon_olt_step *s = &o->step[o->cur];
	u8 attr = only_attr(o->rb_chunk);
	u8 row = s->size[attr - 1];
	const u8 *want = s->body + value_off(s, attr);
	unsigned int n, i;

	if (pdu[8] != OMCI_RC_OK) {
		table_verdict(o, GPON_OLT_CHECK_COULD_NOT_ASK, OMCI_RC_OK, pdu[8]);
		readback_next(o, now);
		return;
	}
	n = o->sub_n - o->table_len;
	if (n > NEXT_VALUES)
		n = NEXT_VALUES;
	memcpy(o->table + o->table_len, pdu + 11, n);
	o->table_len += n;
	o->sub_i++;
	if (o->table_len < o->sub_n) {
		table_next(o, now);
		return;
	}
	for (i = 0; i + row <= o->table_len; i += row)
		if (!memcmp(o->table + i, want, row))
			break;
	table_verdict(o, i + row <= o->table_len ? GPON_OLT_CHECK_PASS :
		      GPON_OLT_CHECK_FAIL, be_n(want, 4), be_n(o->table, 4));
	readback_next(o, now);
}

static void on_readback(struct gpon_olt_omci *o, const u8 *pdu, u32 now)
{
	const struct gpon_olt_step *s = &o->step[o->cur];
	unsigned int pos = 11;
	u8 attr;

	if (pdu[8] != OMCI_RC_OK) {
		fault(o, GPON_OLT_WHY_RESULT, only_attr(o->rb_chunk), OMCI_RC_OK,
		      pdu[8]);
		return;
	}
	if (be16(pdu + 9) != o->rb_chunk) {
		fault(o, GPON_OLT_WHY_MASK, 0, o->rb_chunk, be16(pdu + 9));
		return;
	}
	if (s->flags & F_TABLE) {
		on_table_size(o, pdu, now);
		return;
	}
	for (attr = 1; attr <= 16; attr++) {
		u8 sz = s->size[attr - 1];
		const u8 *want = s->body + value_off(s, attr);

		if (!(o->rb_chunk & OMCI_ATTR_BIT(attr)))
			continue;
		if (memcmp(pdu + pos, want, sz))
			value_kept(o, GPON_OLT_WHY_READBACK, OMCI_MT_GET, s->class_id, s->inst, attr,
				   be_n(want, sz > 4 ? 4 : sz), be_n(pdu + pos, sz > 4 ? 4 : sz));
		pos += sz;
	}
	readback_next(o, now);
}

static bool padded_equal(const u8 *v, u8 len, const char *text)
{
	u8 i;

	for (i = 0; i < len; i++)
		if (v[i] != (u8)(*text ? *text++ : 0))
			return false;
	return !*text;
}

static void check_identity(struct gpon_olt_omci *o)
{
	const struct gpon_olt_profile *p = &o->prof;
	static const u8 zero[8];
	const u8 *v;
	u8 len;

	v = gpon_olt_mib_get(o, OMCI_ME_ONU_G, 0, 3, &len);
	if (v && len == 8 && memcmp(p->sn, zero, 8) && memcmp(v, p->sn, 8)) {
		fault(o, GPON_OLT_WHY_SERIAL, 3, be_n(p->sn + 4, 4),
		      be_n(v + 4, 4));
		return;
	}
	if (!p->check_loid)
		return;
	v = gpon_olt_mib_get(o, OMCI_ME_ONU_G, 0, 10, &len);
	if (v && !padded_equal(v, len, p->loid)) {
		fault(o, GPON_OLT_WHY_LOID, 10, 0, be_n(v, len > 4 ? 4 : len));
		return;
	}
	v = gpon_olt_mib_get(o, OMCI_ME_ONU_G, 0, 11, &len);
	if (v && !padded_equal(v, len, p->loid_password))
		fault(o, GPON_OLT_WHY_LOID, 11, 0, be_n(v, len > 4 ? 4 : len));
}

static void on_get(struct gpon_olt_omci *o, const u8 *pdu, u32 now)
{
	const struct gpon_olt_step *s = &o->step[o->cur];
	u16 want = be16(s->body);

	if (pdu[8] != OMCI_RC_OK) {
		fault(o, GPON_OLT_WHY_RESULT, only_attr(want), OMCI_RC_OK, pdu[8]);
		return;
	}
	if (be16(pdu + 9) != want) {
		fault(o, GPON_OLT_WHY_MASK, 0, want, be16(pdu + 9));
		return;
	}
	if (!store_attrs(o, s->class_id, s->inst, want, pdu + 11, GET_VALUES)) {
		fault(o, GPON_OLT_WHY_MIB_FULL, 0, GPON_OLT_MIB_ATTRS, o->nmib);
		return;
	}
	if (s->class_id == OMCI_ME_ONU_DATA) {
		if (pdu[11] != o->mds) {
			if (s->flags & F_AUDIT) {
				o->resyncs++;
				gpon_olt_omci_start(o, now);
				return;
			}
			fault(o, GPON_OLT_WHY_MDS, 1, o->mds, pdu[11]);
			return;
		}
		o->mib_synced = true;
	} else if (s->class_id == OMCI_ME_ONU_G) {
		check_identity(o);
		if (o->phase == GPON_OLT_PH_FAILED)
			return;
	}
	next_step(o);
}

static void on_upload(struct gpon_olt_omci *o, const u8 *pdu, u32 now)
{
	u16 class_id = be16(pdu + 8);

	o->upload_rows++;
	if (!class_id)
		o->upload_suspect++;
	else if (!store_attrs(o, class_id, be16(pdu + 10), be16(pdu + 12),
			      pdu + 14, UPLOAD_VALUES)) {
		fault(o, GPON_OLT_WHY_MIB_FULL, 0, GPON_OLT_MIB_ATTRS, o->nmib);
		return;
	}
	if (++o->sub_i < o->sub_n) {
		request_seq(o, OMCI_MT_MIB_UPLOAD_NX, OMCI_ME_ONU_DATA, 0,
			    o->sub_i, 0, 2, now);
		return;
	}
	next_step(o);
}

/* ---- the ONU software image download ------------------------------------- */

static void put_be32(u8 *p, u32 v)
{
	omci_put_be16(p, (u16)(v >> 16));
	omci_put_be16(p + 2, (u16)v);
}

int gpon_olt_omci_download(struct gpon_olt_omci *o, const u8 *image, u32 len)
{
	struct gpon_olt_fwdl *d = &o->fwdl;

	if (!image || !len)
		return -EINVAL;
	if (!o->online)
		return -ENOTCONN;
	if (d->state == GPON_OLT_FWDL_DUE || d->state == GPON_OLT_FWDL_SENDING || d->state == GPON_OLT_FWDL_ACTIVATED)
		return -EBUSY;
	memset(d, 0, sizeof(*d));
	d->image = image;
	d->len = len;
	d->state = GPON_OLT_FWDL_DUE;
	return 0;
}

void gpon_olt_omci_download_inherit(struct gpon_olt_omci *o, const struct gpon_olt_fwdl *from)
{
	o->fwdl = *from;
	o->fwdl.image = NULL;
	o->fwdl.starts = o->starts;	/* its next start is the ONU's return */
}

const char *gpon_olt_fwdl_name(unsigned int state)
{
	static const char *const names[] = { "none", "due", "sending", "activated", "done", "failed" };

	return state < ARRAY_SIZE(names) ? names[state] : "?";
}

/* the link fell with sections still to send: the ONU drops a partial image */
static void fwdl_abort(struct gpon_olt_omci *o)
{
	struct gpon_olt_fail f = {
		.why = GPON_OLT_WHY_TIMEOUT, .mt = OMCI_MT_DOWNLOAD_SEC, .class_id = OMCI_ME_SW_IMAGE,
		.inst = o->fwdl.inst, .want = o->fwdl.len, .got = 0,
	};

	if (o->fwdl.state == GPON_OLT_FWDL_DUE || o->fwdl.state == GPON_OLT_FWDL_SENDING)
		fwdl_fail(o, &f);
}

void gpon_olt_fwdl_expire(struct gpon_olt_fwdl *d, u32 now_ms)
{
	struct gpon_olt_fail f = {
		.why = GPON_OLT_WHY_TIMEOUT, .mt = OMCI_MT_ACTIVATE_SW, .class_id = OMCI_ME_SW_IMAGE, .inst = d->inst,
		.want = GPON_OLT_FWDL_BOOT_MS,
	};

	if (d->state != GPON_OLT_FWDL_ACTIVATED || !reached(now_ms, d->deadline))
		return;
	d->state = GPON_OLT_FWDL_FAIL;
	d->fail = f;
}

/* Start (window, size, one instance), End (filled once every section is acknowledged), Activate */
static void plan_download(struct gpon_olt_omci *o)
{
	struct gpon_olt_fwdl *d = &o->fwdl;
	struct gpon_olt_step *s;

	s = add(o, GPON_OLT_PH_ONLINE, OMCI_MT_START_SW_DL, OMCI_ME_SW_IMAGE, d->inst, 0);
	s->body[0] = GPON_OLT_FWDL_WINDOW - 1;
	put_be32(s->body + 1, d->len);
	s->body[5] = 1;
	omci_put_be16(s->body + 6, d->inst);
	s->blen = 8;
	add(o, GPON_OLT_PH_ONLINE, OMCI_MT_END_SW_DL, OMCI_ME_SW_IMAGE, d->inst, 0);
	local(o, GPON_OLT_PH_ONLINE, LOCAL_FWDL_ACTIVATED, 0);	/* once sent, a restart is the new image's */
	add(o, GPON_OLT_PH_ONLINE, OMCI_MT_ACTIVATE_SW, OMCI_ME_SW_IMAGE, d->inst, 0)->blen = 1;	/* unconditionally */
}

/* which image is spare is asked now: the MIB copy is older than our own Commit */
static void plan_pick(struct gpon_olt_omci *o)
{
	u16 inst;

	for (inst = 0; inst < 2; inst++)
		get(o, GPON_OLT_PH_ONLINE, OMCI_ME_SW_IMAGE, inst, OMCI_ATTR_BIT(2) | OMCI_ATTR_BIT(3), 0);
	local(o, GPON_OLT_PH_ONLINE, LOCAL_FWDL_PICK, 0);
}

/* the committed image is the ONU's way back: only one neither committed nor active is written, as stock does */
static void fwdl_pick(struct gpon_olt_omci *o)
{
	static const struct gpon_olt_fail none = {
		.why = GPON_OLT_WHY_NO_SPARE, .mt = OMCI_MT_GET, .class_id = OMCI_ME_SW_IMAGE,
	};
	u32 committed, active;
	u16 inst;

	for (inst = 0; inst < 2; inst++)
		if (mib_u32(o, OMCI_ME_SW_IMAGE, inst, 2, &committed) && !committed &&
		    mib_u32(o, OMCI_ME_SW_IMAGE, inst, 3, &active) && !active) {
			o->fwdl.inst = inst;
			plan_download(o);
			return;
		}
	fwdl_fail(o, &none);
}

/* the ONU is back: the written image must be the active one, then it is committed */
static void plan_commit(struct gpon_olt_omci *o)
{
	get(o, GPON_OLT_PH_ONLINE, OMCI_ME_SW_IMAGE, o->fwdl.inst, OMCI_ATTR_BIT(3), F_OPTIONAL);
	local(o, GPON_OLT_PH_ONLINE, LOCAL_FWDL_CHECK, 0);
	add(o, GPON_OLT_PH_ONLINE, OMCI_MT_COMMIT_SW, OMCI_ME_SW_IMAGE, o->fwdl.inst, 0);
	local(o, GPON_OLT_PH_ONLINE, LOCAL_FWDL_DONE, 0);
}

/* the idle engine's download work -> true when it planned steps */
static bool fwdl_plan(struct gpon_olt_omci *o, u32 now)
{
	struct gpon_olt_fwdl *d = &o->fwdl;

	if (d->state == GPON_OLT_FWDL_ACTIVATED && (!o->online || o->starts == d->starts)) {
		gpon_olt_fwdl_expire(d, now);
		return false;
	}
	if (!o->online || (d->state != GPON_OLT_FWDL_DUE && d->state != GPON_OLT_FWDL_ACTIVATED))
		return false;
	o->nsteps = 0;
	o->cur = 0;
	if (d->state == GPON_OLT_FWDL_DUE)
		plan_pick(o);
	else
		plan_commit(o);
	return true;
}

/* o->req under a fresh TCI, @ar: an answer asked */
static void retag(struct gpon_olt_omci *o, bool ar)
{
	omci_put_be16(o->req, o->next_tci);
	o->next_tci = o->next_tci >= 0x7fff ? 1 : o->next_tci + 1;
	o->req[2] = (u8)((o->req[2] & ~0x40) | (ar ? 0x40 : 0));
	omci_finalize(o->req);
}

/* One window from fwdl.sent, only its last section answered. One the wire lost, or the shell refused, is told by that
 * answer: the window goes again. */
static void send_window(struct gpon_olt_omci *o, u32 now)
{
	struct gpon_olt_fwdl *d = &o->fwdl;
	u8 body[1 + GPON_OLT_FWDL_SECTION];
	u32 off;

	d->win_len = min_t(u32, d->len - d->sent, (u32)d->window * GPON_OLT_FWDL_SECTION);
	for (off = 0; off < d->win_len; off += GPON_OLT_FWDL_SECTION) {
		memset(body, 0, sizeof(body));
		body[0] = (u8)(off / GPON_OLT_FWDL_SECTION);
		memcpy(body + 1, d->image + d->sent + off, min_t(u32, d->win_len - off, GPON_OLT_FWDL_SECTION));
		if (off + GPON_OLT_FWDL_SECTION >= d->win_len) {
			request(o, OMCI_MT_DOWNLOAD_SEC, OMCI_ME_SW_IMAGE, d->inst, body, sizeof(body), now);
			return;
		}
		/* o->req is the Start or the section before: the same ME */
		o->req[2] = OMCI_MT_DOWNLOAD_SEC;
		memcpy(o->req + 8, body, sizeof(body));
		retag(o, false);
		o->tx++;
		o->ops->omci_tx(o->sh, o->onu_id, o->req, GPON_OLT_OMCI_LEN);
	}
}

/* Busy (the ONU erases or writes its flash): the timeout asks again, a new request. -> true while it may still wait */
static bool fwdl_busy(struct gpon_olt_omci *o, const u8 *pdu, u32 now)
{
	if (pdu[8] != RC_DEVICE_BUSY || o->fwdl.busy >= GPON_OLT_FWDL_BUSY_MAX)
		return false;
	o->fwdl.busy++;
	retag(o, true);
	o->tries = 0;
	o->sent_ms = now;
	o->pending = true;
	return true;
}

/* Start, End, Activate or Commit answered -> true when it was accepted: the next step has its own busy limit */
static bool fwdl_accepted(struct gpon_olt_omci *o, const u8 *pdu, u32 now)
{
	if (fwdl_busy(o, pdu, now))
		return false;
	if (pdu[8] != OMCI_RC_OK) {	/* refused: the download fails, named */
		fault(o, GPON_OLT_WHY_RESULT, 0, OMCI_RC_OK, pdu[8]);
		return false;
	}
	o->fwdl.busy = 0;
	return true;
}

static void on_download_start(struct gpon_olt_omci *o, const u8 *pdu, u32 now)
{
	struct gpon_olt_fwdl *d = &o->fwdl;

	if (!fwdl_accepted(o, pdu, now))
		return;
	d->window = (u8)min_t(unsigned int, pdu[9] + 1u, GPON_OLT_FWDL_WINDOW);
	d->state = GPON_OLT_FWDL_SENDING;
	d->sent = 0;
	d->crc = ~0u;
	d->win_tries = 0;
	o->sub = SUB_FWDL;
	send_window(o, now);
}

static void on_window(struct gpon_olt_omci *o, const u8 *pdu, u32 now)
{
	struct gpon_olt_fwdl *d = &o->fwdl;
	struct gpon_olt_step *end = &o->step[o->cur + 1];

	if (fwdl_busy(o, pdu, now)) {
		o->sub = SUB_FWDL_BUSY;
		return;
	}
	if (pdu[8] != OMCI_RC_OK) {	/* a section missed */
		if (d->win_tries++ < o->prof.retries) {
			o->retries++;
			send_window(o, now);
			return;
		}
		fault(o, GPON_OLT_WHY_RESULT, 0, OMCI_RC_OK, pdu[8]);
		return;
	}
	d->crc = crc32_be(d->crc, d->image + d->sent, d->win_len);
	d->sent += d->win_len;
	d->busy = 0;
	d->win_tries = 0;
	if (d->sent < d->len) {
		send_window(o, now);
		return;
	}
	put_be32(end->body, ~d->crc);
	put_be32(end->body + 4, d->len);
	end->body[8] = 1;
	omci_put_be16(end->body + 9, d->inst);
	end->blen = 11;
	d->image = NULL;
	next_step(o);
}

static void fwdl_check_active(struct gpon_olt_omci *o)
{
	u8 len;
	const u8 *active = gpon_olt_mib_get(o, OMCI_ME_SW_IMAGE, o->fwdl.inst, 3, &len);
	struct gpon_olt_fail f = {
		.why = GPON_OLT_WHY_READBACK, .attr = 3, .class_id = OMCI_ME_SW_IMAGE, .inst = o->fwdl.inst, .want = 1,
		.got = active && len ? active[0] : 0xff,
	};

	if (f.got != 1)	/* it fell back to its old image */
		fwdl_fail(o, &f);
}

static void alarm_store(struct gpon_olt_omci *o, u16 class_id, u16 inst,
			const u8 *bitmap)
{
	static const u8 clear[28];
	unsigned int i;

	for (i = 0; i < o->nalarm; i++)
		if (o->alarm[i].class_id == class_id && o->alarm[i].inst == inst)
			break;
	if (!memcmp(bitmap, clear, sizeof(clear))) {
		if (i < o->nalarm)
			o->alarm[i] = o->alarm[--o->nalarm];
		return;
	}
	if (i == o->nalarm) {
		if (o->nalarm >= GPON_OLT_ALARMS) {
			ring(o, GPON_UNSUP_RANGE, GPON_OLT_ALARMS,
			     "room in the alarm table", bitmap, 28);
			return;
		}
		o->nalarm++;
	}
	o->alarm[i].class_id = class_id;
	o->alarm[i].inst = inst;
	memcpy(o->alarm[i].bitmap, bitmap, 28);
}

static void on_alarm_row(struct gpon_olt_omci *o, const u8 *pdu, u32 now)
{
	alarm_store(o, be16(pdu + 8), be16(pdu + 10), pdu + 12);
	if (++o->sub_i < o->sub_n) {
		request_seq(o, OMCI_MT_GET_ALL_ALRM_NX, OMCI_ME_ONU_DATA, 0,
			    o->sub_i, 0, 2, now);
		return;
	}
	next_step(o);
}

static void on_count(struct gpon_olt_omci *o, const u8 *pdu, u32 now)
{
	const struct gpon_olt_step *s = &o->step[o->cur];
	u16 n = be16(pdu + 8);
	bool upload = s->mt == OMCI_MT_MIB_UPLOAD;

	if ((upload && !n) || n > GPON_OLT_UPLOAD_MAX) {
		fault(o, GPON_OLT_WHY_UPLOAD_SIZE, 0, GPON_OLT_UPLOAD_MAX, n);
		return;
	}
	if (upload)
		mib_clear(o);
	else
		o->nalarm = 0;
	if (!n) {
		next_step(o);
		return;
	}
	o->sub = upload ? SUB_UPLOAD : SUB_ALARMS;
	o->sub_i = 0;
	o->sub_n = n;
	request_seq(o, upload ? OMCI_MT_MIB_UPLOAD_NX : OMCI_MT_GET_ALL_ALRM_NX,
		    OMCI_ME_ONU_DATA, 0, 0, 0, 2, now);
}

static void on_answer(struct gpon_olt_omci *o, const u8 *pdu, u32 now)
{
	const struct gpon_olt_step *s = &o->step[o->cur];

	switch (o->sub) {
	case SUB_FWDL:
		on_window(o, pdu, now);
		return;
	case SUB_UPLOAD:
		on_upload(o, pdu, now);
		return;
	case SUB_ALARMS:
		on_alarm_row(o, pdu, now);
		return;
	case SUB_READBACK:
		on_readback(o, pdu, now);
		return;
	case SUB_TABLE:
		on_table_part(o, pdu, now);
		return;
	}
	switch (s->mt) {
	case OMCI_MT_MIB_UPLOAD:
	case OMCI_MT_GET_ALL_ALARMS:
		on_count(o, pdu, now);
		return;
	case OMCI_MT_GET:
		on_get(o, pdu, now);
		return;
	case OMCI_MT_START_SW_DL:
		on_download_start(o, pdu, now);
		return;
	case OMCI_MT_END_SW_DL:
	case OMCI_MT_ACTIVATE_SW:
	case OMCI_MT_COMMIT_SW:
		if (fwdl_accepted(o, pdu, now))
			next_step(o);
		return;
	}
	if (o->hgu.sending && (pdu[8] == OMCI_RC_OK || hgu_accepts(o, s, pdu[8])))
		hgu_own(o, s);
	if (pdu[8] != OMCI_RC_OK && hgu_accepts(o, s, pdu[8])) {
		if (s->mt == OMCI_MT_SET)
			mds_step(o);
		next_step(o);
		return;
	}
	if (pdu[8] != OMCI_RC_OK) {
		fault(o, GPON_OLT_WHY_RESULT, 0, OMCI_RC_OK, pdu[8]);
		return;
	}
	if (s->mt == OMCI_MT_MIB_RESET) {
		o->mds = 0;
		o->alarm_seq = 0;
	}
	if (s->flags & F_MDS)
		mds_step(o);
	if (s->flags & F_READBACK) {
		o->rb_left = be16(s->body);
		readback_next(o, now);
		return;
	}
	next_step(o);
}

static void on_autonomous(struct gpon_olt_omci *o, const u8 *pdu)
{
	u16 class_id = be16(pdu + 4), inst = be16(pdu + 6);
	u8 seq = pdu[39];

	o->autonomous++;
	switch (pdu[2] & 0x1f) {
	case OMCI_MT_ALARM:
		o->alarm_rx++;
		alarm_store(o, class_id, inst, pdu + 8);
		if (o->alarm_seq && seq != (o->alarm_seq == 255 ? 1 : o->alarm_seq + 1)) {
			o->alarm_gap++;
			o->alarm_resync = true;
		}
		o->alarm_seq = seq;
		break;
	case OMCI_MT_AVC:
		o->avc++;
		if (!store_attrs(o, class_id, inst, be16(pdu + 8), pdu + 10,
				 AVC_VALUES))
			ring(o, GPON_UNSUP_RANGE, GPON_OLT_MIB_ATTRS,
			     "room in the MIB copy", pdu, GPON_OLT_OMCI_LEN);
		break;
	default:
		ring(o, GPON_UNSUP_UNKNOWN, pdu[2] & 0x1f,
		     "an alarm or an attribute value change", pdu,
		     GPON_OLT_OMCI_LEN);
		break;
	}
}

/* ---- the runner ---------------------------------------------------------- */

static void run_local(struct gpon_olt_omci *o, const struct gpon_olt_step *s,
		      u32 now)
{
	switch (s->inst) {
	case LOCAL_PLAN:
		plan_service(o);
		break;
	case LOCAL_GRAPH:
		check_graph(o);
		break;
	case LOCAL_FWDL_ACTIVATED:
		o->fwdl.state = GPON_OLT_FWDL_ACTIVATED;
		o->fwdl.starts = o->starts;
		o->fwdl.deadline = now + GPON_OLT_FWDL_BOOT_MS;
		break;
	case LOCAL_FWDL_PICK:
		fwdl_pick(o);
		if (o->fwdl.state == GPON_OLT_FWDL_FAIL)
			return;
		break;
	case LOCAL_FWDL_CHECK:
		fwdl_check_active(o);
		if (o->fwdl.state == GPON_OLT_FWDL_FAIL)
			return;
		break;
	case LOCAL_FWDL_DONE:
		o->fwdl.state = GPON_OLT_FWDL_DONE;
		break;
	case LOCAL_ACS_DONE:
		o->acs = GPON_OLT_CHECK_PASS;
		break;
	case LOCAL_WIFI_DONE:
		o->wifi = GPON_OLT_CHECK_PASS;
		break;
	case LOCAL_HGU_DONE:
		hgu_done(o);
		break;
	case LOCAL_REBOOT_DONE:
		o->reboot = GPON_OLT_CHECK_PASS;
		break;
	case LOCAL_ONLINE:
		o->online = true;
		o->phase = GPON_OLT_PH_ONLINE;
		o->audit_at = now + o->prof.audit_ms;
		o->optics_at = now;
		break;
	}
	if (o->phase != GPON_OLT_PH_FAILED)
		o->cur++;
}

static void advance(struct gpon_olt_omci *o, u32 now)
{
	while (!o->pending && o->phase != GPON_OLT_PH_FAILED &&
	       o->cur < o->nsteps) {
		const struct gpon_olt_step *s = &o->step[o->cur];

		if (s->flags & F_BAD) {
			fault(o, GPON_OLT_WHY_PLAN, 0, GPON_OLT_STEPS, o->nsteps);
			continue;
		}
		if (s->phase != GPON_OLT_PH_ONLINE || !o->online)
			o->phase = s->phase;
		if (!s->mt) {
			run_local(o, s, now);
			continue;
		}
		request(o, s->mt, s->class_id, s->inst, s->body, s->blen, now);
	}
}

void gpon_olt_profile_default(struct gpon_olt_profile *p)
{
	memset(p, 0, sizeof(*p));
	p->alloc_id = 257;
	p->gem_port = 257;
	p->vlan = 100;
	p->gem_payload = 1600;
	p->acs_tag = 0xffff;
	p->timeout_ms = 1000;
	p->retries = 2;
	p->optics_ms = 60000;
}

void gpon_olt_omci_init(struct gpon_olt_omci *o,
			const struct gpon_olt_omci_ops *ops, void *sh,
			u8 onu_id, const struct gpon_olt_profile *prof)
{
	memset(o, 0, sizeof(*o));
	o->ops = ops;
	o->sh = sh;
	o->onu_id = onu_id;
	o->prof = *prof;
	o->next_tci = 1;
}

void gpon_olt_omci_start(struct gpon_olt_omci *o, u32 now_ms)
{
	static const struct gpon_olt_fail none;

	o->starts++;
	o->pending = false;
	o->sub = SUB_NONE;
	o->nsteps = 0;
	o->cur = 0;
	o->phase = GPON_OLT_PH_RESET;
	o->mib_synced = false;
	o->configured = false;
	o->online = false;
	o->acs = GPON_OLT_CHECK_NONE;
	o->table_check = GPON_OLT_CHECK_NONE;
	o->fail = none;
	o->confirm_class = 0;
	o->confirm_attr = 0;
	o->graph_kept = 0;
	o->acs_fail = none;
	o->table_fail = none;
	o->hgu.due = o->hgu.conf.set;	/* every provisioning: the MIB reset deleted the WANs */
	memset(o->hgu.on_onu, 0, sizeof(o->hgu.on_onu));
	o->hgu.sending = 0;
	memset(o->hgu.check, GPON_OLT_CHECK_NONE, sizeof(o->hgu.check));
	o->wifi = GPON_OLT_CHECK_NONE;
	o->wifi_fail = none;
	o->wifi_due = true;	/* every provisioning sends the profile's WiFi again */
	if (o->reboot_due) {	/* the link fell before it was sent */
		o->reboot_due = false;
		o->reboot = GPON_OLT_CHECK_FAIL;
	}
	o->alarm_resync = false;
	fwdl_abort(o);
	add(o, GPON_OLT_PH_RESET, OMCI_MT_MIB_RESET, OMCI_ME_ONU_DATA, 0, 0);
	get(o, GPON_OLT_PH_IDENTITY, OMCI_ME_ONU_G, 0,
	    OMCI_ATTR_BIT(1) | OMCI_ATTR_BIT(3), 0);
	if (o->prof.check_loid) {
		get(o, GPON_OLT_PH_IDENTITY, OMCI_ME_ONU_G, 0, OMCI_ATTR_BIT(10), 0);
		get(o, GPON_OLT_PH_IDENTITY, OMCI_ME_ONU_G, 0, OMCI_ATTR_BIT(11), 0);
	}
	add(o, GPON_OLT_PH_UPLOAD, OMCI_MT_MIB_UPLOAD, OMCI_ME_ONU_DATA, 0, 0);
	add(o, GPON_OLT_PH_ALARMS, OMCI_MT_GET_ALL_ALARMS, OMCI_ME_ONU_DATA, 0,
	    0)->blen = 1;
	local(o, GPON_OLT_PH_PROVISION, LOCAL_PLAN, 0);
	advance(o, now_ms);
}

void gpon_olt_omci_stop(struct gpon_olt_omci *o)
{
	o->pending = false;
	o->sub = SUB_NONE;
	o->nsteps = 0;
	o->cur = 0;
	o->online = false;
	o->phase = GPON_OLT_PH_IDLE;
	fwdl_abort(o);
}

void gpon_olt_omci_rx(struct gpon_olt_omci *o, const u8 *pdu,
		      unsigned int len, u32 now_ms)
{
	o->rx++;
	if (!pdu || len < GPON_OLT_OMCI_LEN) {
		o->runt++;
		ring(o, GPON_UNSUP_RANGE, len, "a 48-octet baseline frame", pdu,
		     pdu ? len : 0);
		return;
	}
	if (pdu[3] != 0x0a) {
		ring(o, GPON_UNSUP_UNKNOWN, pdu[3], "device identifier 0x0a", pdu,
		     GPON_OLT_OMCI_LEN);
		return;
	}
	if (!omci_mic_ok(pdu, len)) {
		o->bad_mic++;
		if (!o->prof.mic_lenient)
			return;
	}
	if (!(pdu[2] & 0x20)) {
		on_autonomous(o, pdu);
		return;
	}
	if (!o->pending || be16(pdu) != be16(o->req)) {
		o->stale++;
		return;
	}
	if ((pdu[2] & 0x1f) != (o->req[2] & 0x1f) ||
	    memcmp(pdu + 4, o->req + 4, 4)) {
		fault(o, GPON_OLT_WHY_ECHO, 0, be_n(o->req + 4, 4),
		      be_n(pdu + 4, 4));
		advance(o, now_ms);
		return;
	}
	o->pending = false;
	on_answer(o, pdu, now_ms);
	advance(o, now_ms);
}

void gpon_olt_omci_tick(struct gpon_olt_omci *o, u32 now_ms)
{
	if (o->pending && reached(now_ms, o->sent_ms + o->prof.timeout_ms)) {
		if (o->tries < o->prof.retries) {
			o->tries++;
			o->retries++;
			if (o->sub == SUB_FWDL_BUSY) {
				o->sub = SUB_FWDL;
				send_window(o, now_ms);
				return;
			}
			if (o->step[o->cur].mt == OMCI_MT_END_SW_DL && o->fwdl.busy < GPON_OLT_FWDL_BUSY_MAX) {
				o->fwdl.busy++;	/* silent while it checks the whole image: the same limit as busy */
				o->tries = 0;
			}
			transmit(o, now_ms);
			return;
		}
		fault(o, GPON_OLT_WHY_TIMEOUT, 0, o->prof.retries + 1u, 0);
	}
	if (o->online && !o->pending && o->prof.audit_ms &&
	    reached(now_ms, o->audit_at)) {
		o->nsteps = 0;
		o->cur = 0;
		if (o->alarm_resync) {
			o->alarm_resync = false;
			add(o, GPON_OLT_PH_ONLINE, OMCI_MT_GET_ALL_ALARMS,
			    OMCI_ME_ONU_DATA, 0, 0)->blen = 1;
		}
		get(o, GPON_OLT_PH_ONLINE, OMCI_ME_ONU_DATA, 0, OMCI_ATTR_BIT(1),
		    F_AUDIT);
		local(o, GPON_OLT_PH_ONLINE, LOCAL_ONLINE, 0);
	} else if (o->online && !o->pending && o->cur >= o->nsteps && o->reboot_due) {
		o->reboot_due = false;
		o->nsteps = 0;
		o->cur = 0;
		add(o, GPON_OLT_PH_ONLINE, OMCI_MT_REBOOT, OMCI_ME_ONU_G, 0, 0)->blen = 1;	/* type 0: unconditional */
		local(o, GPON_OLT_PH_ONLINE, LOCAL_REBOOT_DONE, 0);
	} else if (o->online && !o->pending && o->cur >= o->nsteps && o->hgu.due) {
		o->nsteps = 0;
		o->cur = 0;
		plan_hgu(o);
	} else if (o->online && !o->pending && o->cur >= o->nsteps && o->wifi_due) {
		o->wifi_due = false;
		o->nsteps = 0;
		o->cur = 0;
		plan_wifi(o);
	} else if (o->online && !o->pending && o->cur >= o->nsteps && reached(now_ms, o->optics_at)) {
		int anig = gpon_olt_omci_anig(o);

		o->optics_at = now_ms + (o->prof.optics_ms ? o->prof.optics_ms : 0xffffffffu / 2);
		o->nsteps = 0;
		o->cur = 0;
		if (anig >= 0)
			get(o, GPON_OLT_PH_ONLINE, OMCI_ME_ANI_G, (u16)anig,
			    OMCI_ATTR_BIT(10) | OMCI_ATTR_BIT(14), F_OPTIONAL);
		plan_wan_status(o);
	} else if (!o->pending && o->cur >= o->nsteps && fwdl_plan(o, now_ms)) {
		;	/* the download's next steps */
	}
	advance(o, now_ms);
}

bool gpon_olt_omci_next_ms(const struct gpon_olt_omci *o, u32 *at)
{
	if (o->pending) {
		*at = o->sent_ms + o->prof.timeout_ms;
		return true;
	}
	if (o->online) {
		*at = o->optics_at;
		if (o->prof.audit_ms && (s32)(o->audit_at - *at) < 0)
			*at = o->audit_at;
		return true;
	}
	return false;
}

const char *gpon_olt_phase_name(unsigned int phase)
{
	static const char *const names[] = {
		"idle", "reset", "identity", "upload", "alarms", "provision",
		"verify", "acs", "online", "failed",
	};

	return phase < ARRAY_SIZE(names) ? names[phase] : "?";
}

const char *gpon_olt_why_name(unsigned int why)
{
	static const char *const names[] = {
		"none", "timeout", "result", "echo", "readback", "mask", "mds",
		"serial", "loid", "upload-size", "mib-full", "no-tcont",
		"no-uni", "graph", "table", "plan", "no-tr069", "no-wifi", "no-spare-image",
	};

	return why < ARRAY_SIZE(names) ? names[why] : "?";
}

const char *gpon_olt_check_name(unsigned int check)
{
	static const char *const names[] = {
		"not-asked", "pass", "fail", "could-not-ask",
	};

	return check < ARRAY_SIZE(names) ? names[check] : "?";
}
