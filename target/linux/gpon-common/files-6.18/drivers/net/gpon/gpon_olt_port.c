// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CORE */
/* gpon_olt_port.c -- one OLT PON port: activation, OMCI engines, authorization (see the header). */
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/string.h>

#include "gpon_omci_me.h"
#include "gpon_olt_platform.h"	/* GPON_OLT_ID_MAX */
#include "gpon_olt_port.h"
#include "gpon_sn.h"

static void port_ds(void *sh, const u8 m[GPON_OLT_PLOAM_DS_LEN])
{
	struct gpon_olt_port *port = sh;

	port->ops->ds_ploam(port->sh, m);
}

static void port_sn_grant(void *sh)
{
	struct gpon_olt_port *port = sh;

	port->ops->sn_grant(port->sh);
}

static void port_ranging_grant(void *sh, u8 onu_id)
{
	struct gpon_olt_port *port = sh;

	port->ops->ranging_grant(port->sh, onu_id);
}

static void port_event(struct gpon_olt_port *port, u8 onu_id, const char *what, const char *detail)
{
	if (port->ops->event)
		port->ops->event(port->sh, onu_id, what, detail);
}

/* @prof's extra GEMs numbered for @onu_id: GEM j and T-CONT t take the service's numbers plus 32 times their index
 * -> 0, -ERANGE past 4095 */
static int number_gems(const struct gpon_olt_port *port, struct gpon_olt_profile *prof, unsigned int onu_id)
{
	unsigned int j;

	for (j = 0; j < prof->ngem; j++) {
		prof->gem[j].alloc_id = (u16)(port->tmpl.alloc_id + onu_id + prof->gem[j].tcont * GPON_OLT_PON_ONUS);
		prof->gem[j].gem_port = (u16)(port->tmpl.gem_port + onu_id + (j + 1) * GPON_OLT_PON_ONUS);
		if (port->tmpl.alloc_id + onu_id + prof->gem[j].tcont * GPON_OLT_PON_ONUS > GPON_OLT_ID_MAX ||
		    port->tmpl.gem_port + onu_id + (j + 1) * GPON_OLT_PON_ONUS > GPON_OLT_ID_MAX)
			return -ERANGE;
	}
	return 0;
}

/* @slot's T-CONTs beyond the service's, assigned by PLOAM at its next activation -> 0, or -EINVAL */
static int push_allocs(struct gpon_olt_port *port, unsigned int slot)
{
	const struct gpon_olt_profile *p = &port->eng[slot].prof;
	u16 alloc[GPON_OLT_TCONTS - 1];
	unsigned int i, j, n = 0;

	for (i = 0; i < p->ngem; i++) {
		if (p->gem[i].alloc_id == p->alloc_id)
			continue;
		for (j = 0; j < n && alloc[j] != p->gem[i].alloc_id; j++)
			;
		if (j == n) {
			if (n == GPON_OLT_TCONTS - 1)
				return -EINVAL;
			alloc[n++] = p->gem[i].alloc_id;
		}
	}
	return gpon_olt_pon_more_allocs(&port->pon, gpon_olt_onu_id(slot), alloc, n);
}

static void port_link(void *sh, u8 onu_id, enum gpon_olt_link link, enum gpon_olt_down why)
{
	struct gpon_olt_port *port = sh;
	struct gpon_olt_link_rec *r = gpon_olt_pon_find(&port->pon, onu_id);
	char sn[GPON_SN_TEXT_SIZE];
	unsigned int slot = onu_id - 1u;

	if (!r)
		return;
	if (slot >= port->n_eng) {
		port_event(port, onu_id, "no OMCI engine for this ONU-ID", gpon_olt_link_name(link));
		return;
	}
	port_event(port, onu_id, gpon_olt_link_name(link), why ? gpon_olt_down_name(why) : NULL);
	if (link == GPON_OLT_LINK_AUTOFIND && port->zero_touch) {
		gpon_sn_format(r->sn, sn);
		port->eng[slot].prof.vlan = port->tmpl.vlan;
		port->eng[slot].prof.pbit = port->tmpl.pbit;
		port->eng[slot].prof.us_pir = port->tmpl.us_pir;
		port->eng[slot].prof.us_cir = port->tmpl.us_cir;
		port->eng[slot].prof.us_cbs = port->tmpl.us_cbs;
		port->eng[slot].prof.us_pbs = port->tmpl.us_pbs;
		port->eng[slot].prof.uni_transparent = port->tmpl.uni_transparent;
		port->eng[slot].prof.mac_limit = port->tmpl.mac_limit;
		port->eng[slot].prof.uni_mac_limit = port->tmpl.uni_mac_limit;
		port->eng[slot].prof.ngem = port->tmpl.ngem;
		memcpy(port->eng[slot].prof.gem, port->tmpl.gem, sizeof(port->tmpl.gem));
		if (number_gems(port, &port->eng[slot].prof, onu_id) ||
		    gpon_olt_pon_authorize(&port->pon, r->sn, NULL,
					   (u16)(port->tmpl.alloc_id + onu_id)) != onu_id || push_allocs(port, slot))
			port_event(port, onu_id, "not authorized", sn);
		else
			port_event(port, onu_id, "authorized", sn);
	}
	if (link == GPON_OLT_LINK_UP)
		gpon_olt_omci_start(&port->eng[slot], port->pon.onu[slot].since_ms);
	else
		gpon_olt_omci_stop(&port->eng[slot]);
}

static int port_omci_tx(void *sh, u8 onu_id, const u8 *pdu, unsigned int len)
{
	struct gpon_olt_port *port = sh;
	struct gpon_olt_link_rec *r = gpon_olt_pon_find(&port->pon, onu_id);

	if (!r || len != GPON_OLT_OMCI_LEN)
		return -EINVAL;
	return port->ops->ds_omci(port->sh, r->omcc_gem, pdu, len);
}

static void port_unsup(void *sh, const char *kind, int cls, u32 val, const char *want, const u8 *data,
		       unsigned int len)
{
	struct gpon_olt_port *port = sh;

	port->ops->unsupported(port->sh, kind, cls, val, want, data, len);
}

static const struct gpon_olt_omci_ops PORT_OMCI = {
	.omci_tx = port_omci_tx, .unsupported = port_unsup,
};

/* the slot's engine as gpon_olt_port_init() leaves it: the template's profile, its own alloc-ID and GEM port */
static void engine_init(struct gpon_olt_port *port, unsigned int slot)
{
	struct gpon_olt_profile prof = port->tmpl;

	prof.alloc_id = (u16)(port->tmpl.alloc_id + gpon_olt_onu_id(slot));
	prof.gem_port = gpon_olt_port_gem(port, slot);
	prof.ngem = 0;	/* the template's GEMs are numbered when an ONU takes it (port_link) */
	gpon_olt_omci_init(&port->eng[slot], &PORT_OMCI, port, gpon_olt_onu_id(slot), &prof);
}

/* a serial the operator named (gpon_olt_port_authorize) keeps its slot while it is away */
static bool port_held(void *sh, u8 onu_id)
{
	struct gpon_olt_port *port = sh;
	unsigned int slot = onu_id - 1u;

	return slot < port->n_eng && !memcmp(port->eng[slot].prof.sn, port->pon.onu[slot].sn, 8);
}

/* an idle slot given to a new serial: nothing of the old ONU (its VLAN, WiFi, MIB copy) reaches the new one */
static void port_released(void *sh, u8 onu_id)
{
	struct gpon_olt_port *port = sh;
	char sn[GPON_SN_TEXT_SIZE];
	unsigned int slot = onu_id - 1u;

	gpon_sn_format(port->pon.onu[slot].sn, sn);
	port_event(port, onu_id, "slot reused, forgets", sn);
	if (slot < port->n_eng)
		engine_init(port, slot);
}

static const struct gpon_olt_ploam_ops PORT_PLOAM = {
	.ds_tx = port_ds, .sn_grant = port_sn_grant, .ranging_grant = port_ranging_grant,
	.link_change = port_link, .held = port_held, .released = port_released, .unsupported = port_unsup,
};

const char *gpon_olt_port_init(struct gpon_olt_port *port, const struct gpon_olt_port_ops *ops, void *sh,
			       struct gpon_olt_omci *eng, unsigned int n_eng,
			       const struct gpon_olt_profile *tmpl, bool zero_touch)
{
	unsigned int i;

	if (!ops || !ops->ds_ploam || !ops->sn_grant || !ops->ranging_grant || !ops->ds_omci || !ops->unsupported)
		return "ops";
	if (!eng || !n_eng || n_eng > GPON_OLT_PON_ONUS)
		return "n_eng";
	if (!tmpl || tmpl->alloc_id + n_eng > GPON_OLT_ID_MAX || tmpl->gem_port + n_eng > GPON_OLT_ID_MAX)
		return "tmpl";
	memset(port, 0, sizeof(*port));
	port->ops = ops;
	port->sh = sh;
	port->eng = eng;
	port->n_eng = n_eng;
	port->tmpl = *tmpl;
	port->zero_touch = zero_touch;
	port->laser = true;
	gpon_olt_pon_init(&port->pon, &PORT_PLOAM, port);
	port->pon.slots = (u8)n_eng;
	gpon_olt_port_set(port, "max_distance_km", 20);
	for (i = 0; i < n_eng; i++)
		engine_init(port, i);
	return NULL;
}

/* a line profile's values on @prof: the C-VLAN's p-bit and the upstream traffic descriptor, peak and committed rates
 * (Mbit/s, peak 0: none) and bursts (bytes) -> 0, or -EINVAL */
static int line_values(struct gpon_olt_profile *prof, unsigned int pbit, unsigned int pir_mbps, unsigned int cir_mbps,
		       unsigned int cbs, unsigned int pbs)
{
	if (pbit > 7 || pir_mbps > GPON_OLT_US_MBPS_MAX || cir_mbps > pir_mbps || cbs > GPON_OLT_BURST_MAX ||
	    pbs > GPON_OLT_BURST_MAX || (!pir_mbps && (cbs || pbs)))
		return -EINVAL;
	prof->pbit = (u8)pbit;
	prof->us_pir = pir_mbps * GPON_OLT_MBPS;
	prof->us_cir = cir_mbps * GPON_OLT_MBPS;
	prof->us_cbs = cbs;
	prof->us_pbs = pbs;
	return 0;
}

static bool is_line_key(const char *key)
{
	return !strcmp(key, "pbit") || !strcmp(key, "us_mbps") || !strcmp(key, "us_cir_mbps") || !strcmp(key, "us_cbs") ||
	       !strcmp(key, "us_pbs");
}

int gpon_olt_port_set(struct gpon_olt_port *port, const char *key, unsigned int value)
{
	unsigned int i;
	int rc;

	if (value > 1 && strcmp(key, "max_distance_km") && strcmp(key, "vlan") && !is_line_key(key) &&
	    strcmp(key, "mac_limit") && strcmp(key, "uni_mac_limit"))
		return -EINVAL;
	if (is_line_key(key))	/* the line profile auth auto gives the next ONU */
		return line_values(&port->tmpl, !strcmp(key, "pbit") ? value : port->tmpl.pbit,
				   !strcmp(key, "us_mbps") ? value : port->tmpl.us_pir / GPON_OLT_MBPS,
				   !strcmp(key, "us_cir_mbps") ? value : port->tmpl.us_cir / GPON_OLT_MBPS,
				   !strcmp(key, "us_cbs") ? value : port->tmpl.us_cbs,
				   !strcmp(key, "us_pbs") ? value : port->tmpl.us_pbs);
	if (!strcmp(key, "vlan")) {
		if (value > 4094)
			return -EINVAL;
		port->tmpl.vlan = (u16)value;	/* what auth auto gives the next ONU it adds */
		return 0;
	}
	if (!strcmp(key, "max_distance_km")) {
		if (value != 20 && value != 40 && value != 60)
			return -EINVAL;
		port->max_distance_km = (u8)value;
		port->pon.eqd_target = gpon_olt_rtd_bits(value * 1000u);
		/* an ONU refused as out of range may fit now: it ranges again on its next serial */
		for (i = 0; i < GPON_OLT_PON_ONUS; i++)
			if (port->pon.onu[i].state == GPON_OLT_LINK_REJECTED &&
			    port->pon.onu[i].down == GPON_OLT_DOWN_OUT_OF_RANGE)
				port->pon.onu[i].state = GPON_OLT_LINK_FREE;
		return 0;
	}
	if (!strcmp(key, "auth")) {
		port->zero_touch = value;
		return 0;
	}
	if (!strcmp(key, "uni_transparent")) {	/* the service profile auth auto gives the next ONU */
		port->tmpl.uni_transparent = value;
		return 0;
	}
	if (!strcmp(key, "mac_limit")) {
		if (value > 255)
			return -EINVAL;
		port->tmpl.mac_limit = (u8)value;
		return 0;
	}
	if (!strcmp(key, "uni_mac_limit")) {
		if (value > 255)
			return -EINVAL;
		port->tmpl.uni_mac_limit = (u8)value;
		return 0;
	}
	if (!strcmp(key, "laser")) {
		if (!port->ops->laser)
			return -EOPNOTSUPP;
		rc = port->ops->laser(port->sh, value);
		if (!rc)
			port->laser = value;
		return rc;
	}
	if (!strcmp(key, "fec_ds")) {
		if (!port->ops->fec_ds)
			return -EOPNOTSUPP;
		rc = port->ops->fec_ds(port->sh, value);
		if (!rc)
			port->fec_ds = value;
		return rc;
	}
	return -EINVAL;
}

static int slot_of_sn(const struct gpon_olt_port *port, const u8 sn[8])
{
	unsigned int i;

	for (i = 0; i < port->n_eng; i++)
		if (port->pon.onu[i].used && !memcmp(port->pon.onu[i].sn, sn, 8))
			return (int)i;
	return -ENOENT;
}

static bool assigned(const struct gpon_olt_link_rec *r)
{
	return r->state >= GPON_OLT_LINK_RANGING && r->state <= GPON_OLT_LINK_UP;
}

int gpon_olt_port_download(struct gpon_olt_port *port, const u8 sn[8], const u8 *image, u32 len)
{
	int slot = slot_of_sn(port, sn);

	return slot < 0 ? slot : gpon_olt_omci_download(&port->eng[slot], image, len);
}

int gpon_olt_port_download_onu(const struct gpon_olt_port *port, unsigned int slot, struct gpon_olt_upgrade_onu *onu)
{
	if (slot >= port->n_eng)
		return -1;
	if (!port->pon.onu[slot].used)
		return 0;
	memcpy(onu->sn, port->pon.onu[slot].sn, sizeof(onu->sn));
	onu->online = port->eng[slot].online;
	onu->dl = port->eng[slot].fwdl;
	return 1;
}

int gpon_olt_port_add(struct gpon_olt_port *port, const u8 sn[8], u16 vlan, u32 now_ms)
{
	int id = gpon_olt_port_authorize(port, sn, NULL);
	struct gpon_olt_profile *prof;

	if (id < 0)
		return id;
	prof = &port->eng[id - 1].prof;
	if (prof->vlan != vlan && assigned(&port->pon.onu[id - 1]))
		gpon_olt_pon_deactivate(&port->pon, (u8)id, now_ms);	/* provisioned again with its new VLAN */
	prof->vlan = vlan;
	return id;
}

int gpon_olt_port_delete(struct gpon_olt_port *port, const u8 sn[8], u32 now_ms)
{
	int slot = slot_of_sn(port, sn);
	struct gpon_olt_link_rec *r;

	if (slot < 0)
		return slot;
	r = &port->pon.onu[slot];
	if (assigned(r))
		gpon_olt_pon_deactivate(&port->pon, gpon_olt_onu_id((unsigned int)slot), now_ms);
	r->authorized = false;	/* its next serial puts it in the autofind table (auth auto adds it again) */
	gpon_olt_omci_hgu_load(&port->eng[slot], NULL);
	memset(port->eng[slot].prof.sn, 0, 8);	/* no longer held: its slot may go to a new serial */
	return 0;
}

/* @s: up to @max decimal digits' worth of value -> 0 and *out, else -EINVAL */
static int number(const char *s, unsigned int max, unsigned int *out)
{
	unsigned int v = 0, n = 0;

	for (; *s >= '0' && *s <= '9' && n < 6; s++, n++)
		v = v * 10 + (unsigned int)(*s - '0');
	if (!n || *s || v > max)
		return -EINVAL;
	*out = v;
	return 0;
}

/* splits @line in place on spaces and newlines -> the word count, @max + 1 when there are more */
static unsigned int words(char *line, char **w, unsigned int max)
{
	unsigned int n = 0;

	for (;;) {
		while (*line == ' ' || *line == '\n')
			*line++ = 0;
		if (!*line)
			return n;
		if (n == max)
			return max + 1;
		w[n++] = line;
		while (*line && *line != ' ' && *line != '\n')
			line++;
	}
}

/* "line <SN> <pbit> <us_mbps> [<us_cir_mbps> <us_cbs> <us_pbs>]" | "service <SN> tag|transparent <mac_limit> [<uni_mac_limit>]": an added
 * ONU's line or service profile (@w, @n words);
 * a change on an ONU in service provisions it again */
static int profile_command(struct gpon_olt_port *port, char **w, unsigned int n, u32 now_ms)
{
	struct gpon_olt_profile *prof, want;
	unsigned int pbit, us_mbps, cir = 0, cbs = 0, pbs = 0, mac_limit, uni_limit = 0;
	u8 sn[8];
	int slot;

	if (gpon_sn_parse(w[1], sn))
		return -EINVAL;
	slot = slot_of_sn(port, sn);
	if (slot < 0)
		return slot;
	prof = &port->eng[slot].prof;
	want = *prof;
	if ((n == 4 || n == 7) && !strcmp(w[0], "line")) {
		if (number(w[2], 7, &pbit) || number(w[3], GPON_OLT_US_MBPS_MAX, &us_mbps) ||
		    (n == 7 && (number(w[4], GPON_OLT_US_MBPS_MAX, &cir) || number(w[5], GPON_OLT_BURST_MAX, &cbs) ||
				number(w[6], GPON_OLT_BURST_MAX, &pbs))) ||
		    line_values(&want, pbit, us_mbps, cir, cbs, pbs))
			return -EINVAL;
	} else if ((n == 4 || n == 5) && !strcmp(w[0], "service") && (!strcmp(w[2], "tag") || !strcmp(w[2], "transparent")) &&
		   !number(w[3], 255, &mac_limit) && (n == 4 || !number(w[4], 255, &uni_limit))) {
		want.uni_transparent = !strcmp(w[2], "transparent");
		want.mac_limit = (u8)mac_limit;
		want.uni_mac_limit = (u8)uni_limit;
	} else {
		return -EINVAL;
	}
	if ((want.pbit != prof->pbit || want.us_pir != prof->us_pir || want.us_cir != prof->us_cir ||
	     want.us_cbs != prof->us_cbs || want.us_pbs != prof->us_pbs || want.uni_transparent != prof->uni_transparent ||
	     want.mac_limit != prof->mac_limit || want.uni_mac_limit != prof->uni_mac_limit) &&
	    assigned(&port->pon.onu[slot]))
		gpon_olt_pon_deactivate(&port->pon, gpon_olt_onu_id((unsigned int)slot), now_ms);
	*prof = want;
	return 0;
}

/* @s: one or two hex digits, 1..0xff -> 0 and *out, else -EINVAL */
static int pbit_mask(const char *s, u8 *out)
{
	unsigned int v = 0, n = 0;

	for (; n < 2 && ((*s >= '0' && *s <= '9') || (*s >= 'a' && *s <= 'f')); s++, n++)
		v = v * 16 + (unsigned int)(*s <= '9' ? *s - '0' : *s - 'a' + 10);
	if (!n || *s || !v)
		return -EINVAL;
	*out = (u8)v;
	return 0;
}

/* "gems <SN|auto> none" | "gems <SN|auto> <tcont>/<vlan>/<pbits hex>/<us_mbps>[/<cir_mbps>/<cbs>/<pbs>][,...]": the
 * line profile's GEM ports
 * beyond the service's (auto: the template auth auto gives the next ONU), numbered by number_gems(); a change on an
 * ONU in service provisions it again */
static int gems_command(struct gpon_olt_port *port, char **w, u32 now_ms)
{
	bool tmpl = !strcmp(w[1], "auto");
	struct gpon_olt_profile want;
	char *g = w[2], *f[7];
	unsigned int t, vlan, us_mbps, cir, cbs, pbs, nf, onu_id = port->n_eng;
	u8 sn[8];
	int slot = 0;

	if (!tmpl) {
		if (gpon_sn_parse(w[1], sn))
			return -EINVAL;
		slot = slot_of_sn(port, sn);
		if (slot < 0)
			return slot;
		onu_id = gpon_olt_onu_id((unsigned int)slot);
	}
	want = tmpl ? port->tmpl : port->eng[slot].prof;
	want.ngem = 0;
	while (strcmp(w[2], "none") && *g) {
		struct gpon_olt_gem *e = &want.gem[want.ngem];

		if (want.ngem == GPON_OLT_GEMS - 1)
			return -EINVAL;
		for (nf = 0; nf < 7; nf++) {
			bool last;

			f[nf] = g;
			g += strcspn(g, "/,");
			last = *g != '/';
			if (*g)
				*g++ = 0;
			if (last)
				break;
		}
		if ((nf != 3 && nf != 6) || number(f[0], GPON_OLT_TCONTS - 1, &t) || number(f[1], 4094, &vlan) ||
		    pbit_mask(f[2], &e->pbits) || number(f[3], GPON_OLT_US_MBPS_MAX, &us_mbps))
			return -EINVAL;
		cir = cbs = pbs = 0;
		if (nf == 6 && (number(f[4], us_mbps, &cir) || number(f[5], GPON_OLT_BURST_MAX, &cbs) ||
				number(f[6], GPON_OLT_BURST_MAX, &pbs) || (!us_mbps && (cbs || pbs))))
			return -EINVAL;
		e->tcont = (u8)t;
		e->vlan = (u16)vlan;
		e->us_pir = us_mbps * GPON_OLT_MBPS;
		e->us_cir = cir * GPON_OLT_MBPS;
		e->us_cbs = cbs;
		e->us_pbs = pbs;
		want.ngem++;
	}
	/* the template is checked as its last ONU will take it */
	if (number_gems(port, &want, onu_id))
		return -ERANGE;
	if (gpon_olt_gems_check(&want))
		return -EINVAL;
	if (tmpl) {
		port->tmpl.ngem = want.ngem;
		memcpy(port->tmpl.gem, want.gem, sizeof(want.gem));
		return 0;
	}
	if (assigned(&port->pon.onu[slot]))
		gpon_olt_pon_deactivate(&port->pon, (u8)onu_id, now_ms);
	port->eng[slot].prof = want;
	return push_allocs(port, (unsigned int)slot);
}

/* -> the next space-separated word of *@p, *@p moved past it and one separator */
static char *next_word(char **p)
{
	char *w;

	while (**p == ' ')
		(*p)++;
	w = *p;
	while (**p && **p != ' ')
		(*p)++;
	if (**p)
		*(*p)++ = 0;
	return w;
}

/* @s: @min..@max characters, each printable ASCII from @lo */
static bool printable(const char *s, size_t min, size_t max, char lo)
{
	size_t n = strlen(s), i;

	for (i = 0; i < n; i++)
		if (s[i] < lo || s[i] > '~')
			return false;
	return n >= min && n <= max;
}

/* "wifi <SN> <band> clear" | "wifi <SN> <band> <0|1> <key> <ssid to the end of the line>" */
static int wifi_command(struct gpon_olt_port *port, char *p, u32 now_ms)
{
	struct gpon_olt_wifi wifi = { 0 };
	unsigned int band, on;
	char *sn_word, *band_word, *on_word, *key;
	u8 sn[8];
	int slot;

	sn_word = next_word(&p);
	band_word = next_word(&p);
	on_word = next_word(&p);
	if (gpon_sn_parse(sn_word, sn) || number(band_word, GPON_OLT_WIFI_BANDS - 1, &band))
		return -EINVAL;
	if (strcmp(on_word, "clear")) {
		key = next_word(&p);
		if (number(on_word, 1, &on) || !printable(key, 8, GPON_OLT_WIFI_LEN, '!') ||
		    !printable(p, 1, GPON_OLT_WIFI_LEN, ' '))
			return -EINVAL;
		memcpy(wifi.ssid, p, strlen(p));	/* both checked to fit, after the zeroed end */
		memcpy(wifi.key, key, strlen(key));
		wifi.enabled = on;
	} else if (*p) {
		return -EINVAL;
	}
	slot = slot_of_sn(port, sn);
	if (slot < 0)
		return slot;
	gpon_olt_omci_wifi(&port->eng[slot], band, &wifi);
	gpon_olt_omci_tick(&port->eng[slot], now_ms);	/* an online ONU gets it now */
	return 0;
}

/* "hgu <SN> <item> clear" | "hgu <SN> <item> <key>=<value> ..." (gpon_olt_hgu.h) */
static int hgu_command(struct gpon_olt_port *port, char *p, u32 now_ms)
{
	char *sn_word = next_word(&p);
	u8 sn[8];
	int slot, rc;

	if (gpon_sn_parse(sn_word, sn))
		return -EINVAL;
	slot = slot_of_sn(port, sn);
	if (slot < 0)
		return slot;
	rc = gpon_olt_omci_hgu(&port->eng[slot], p);
	if (rc < 0)
		return rc;
	gpon_olt_omci_tick(&port->eng[slot], now_ms);	/* an online ONU gets it now */
	return 0;
}

/* "reboot <SN>": an OMCI Reboot to the online ONU; "disable|enable <SN>": Disable_Serial_Number holds it in O7, or
 * lets it range again; a serial already in that state is left as it is */
static int onu_command(struct gpon_olt_port *port, const char *verb, const u8 sn[8], u32 now_ms)
{
	int slot = slot_of_sn(port, sn);
	bool off = !strcmp(verb, "disable");

	if (slot < 0)
		return slot;
	if (!strcmp(verb, "reboot")) {
		if (!gpon_olt_omci_reboot(&port->eng[slot]))
			return -ENOTCONN;
		gpon_olt_omci_tick(&port->eng[slot], now_ms);	/* sent now when the engine is idle */
		return 0;
	}
	if (off == (port->pon.onu[slot].state == GPON_OLT_LINK_DISABLED))
		return 0;
	return gpon_olt_pon_disable_sn(&port->pon, sn, off, now_ms) < 0 ? -ENOSPC : 0;
}

int gpon_olt_port_command(struct gpon_olt_port *port, const char *line, size_t len, u32 now_ms)
{
	char *buf = port->command, *w[7];
	unsigned int n, value;
	u8 sn[8];

	if (len >= sizeof(port->command))
		return -EINVAL;
	memcpy(buf, line, len);
	buf[len] = 0;
	buf[strcspn(buf, "\n")] = 0;
	if (!strncmp(buf, "wifi ", 5))
		return wifi_command(port, buf + 5, now_ms);
	if (!strncmp(buf, "hgu ", 4))
		return hgu_command(port, buf + 4, now_ms);
	n = words(buf, w, 7);
	if (n == 3 && !strcmp(w[0], "set"))
		return number(w[2], !strcmp(w[1], "us_cbs") || !strcmp(w[1], "us_pbs") ? GPON_OLT_BURST_MAX : 0xffff, &value) ?
		       -EINVAL : gpon_olt_port_set(port, w[1], value);
	if (n == 3 && !strcmp(w[0], "add")) {
		if (gpon_sn_parse(w[1], sn) || number(w[2], 4094, &value))
			return -EINVAL;
		value = (unsigned int)gpon_olt_port_add(port, sn, (u16)value, now_ms);
		return (int)value < 0 ? (int)value : 0;
	}
	if (((n == 4 || n == 7) && !strcmp(w[0], "line")) || ((n == 4 || n == 5) && !strcmp(w[0], "service")))
		return profile_command(port, w, n, now_ms);
	if (n == 3 && !strcmp(w[0], "gems"))
		return gems_command(port, w, now_ms);
	if (n == 2 && !strcmp(w[0], "delete"))
		return gpon_sn_parse(w[1], sn) ? -EINVAL : gpon_olt_port_delete(port, sn, now_ms);
	if (n == 2 && (!strcmp(w[0], "reboot") || !strcmp(w[0], "disable") || !strcmp(w[0], "enable")))
		return gpon_sn_parse(w[1], sn) ? -EINVAL : onu_command(port, w[0], sn, now_ms);
	return -EINVAL;
}

int gpon_olt_port_settings_show(const struct gpon_olt_port *port, char *buf, size_t size)
{
	return scnprintf(buf, size, "pon max_distance_km %u auth %s vlan %u laser %s fec_ds %s optics %s pbit %u us_mbps %u uni %s mac_limit %u gems %u"
			 " us_cir_mbps %u us_cbs %u us_pbs %u uni_mac_limit %u\n",
			 port->max_distance_km, port->zero_touch ? "auto" : "manual", port->tmpl.vlan,
			 !port->ops->laser ? "-" : port->laser ? "1" : "0", !port->ops->fec_ds ? "-" : port->fec_ds ? "1" : "0",
			 port->optics_modelled ? "modelled" : "measured", port->tmpl.pbit, port->tmpl.us_pir / GPON_OLT_MBPS,
			 port->tmpl.uni_transparent ? "transparent" : "tag", port->tmpl.mac_limit, port->tmpl.ngem,
			 port->tmpl.us_cir / GPON_OLT_MBPS, port->tmpl.us_cbs, port->tmpl.us_pbs, port->tmpl.uni_mac_limit);
}

int gpon_olt_port_authorize(struct gpon_olt_port *port, const u8 sn[8], const u8 *password)
{
	int i = gpon_olt_pon_slot_for(&port->pon, sn);	/* the slot gpon_olt_pon_authorize() takes */

	if (i < 0 || i >= (int)port->n_eng)
		return -ENOSPC;
	if (gpon_olt_pon_authorize(&port->pon, sn, password, (u16)(port->tmpl.alloc_id + gpon_olt_onu_id(i))) !=
	    gpon_olt_onu_id(i))
		return -EIO;
	memcpy(port->eng[i].prof.sn, sn, 8);	/* a serial named by the operator is checked again by OMCI */
	if (push_allocs(port, (unsigned int)i))
		return -EIO;
	return gpon_olt_onu_id(i);
}

void gpon_olt_port_us_ploam(struct gpon_olt_port *port, const u8 *m, unsigned int len, u32 now_ms)
{
	gpon_olt_pon_us(&port->pon, m, len, now_ms);
}

void gpon_olt_port_ranging_burst(struct gpon_olt_port *port, u8 onu_id, u32 rtd, u32 now_ms)
{
	gpon_olt_pon_ranging_burst(&port->pon, onu_id, rtd, now_ms);
}

void gpon_olt_port_olt_rx(struct gpon_olt_port *port, u8 onu_id, s16 cdbm)
{
	struct gpon_olt_link_rec *r = gpon_olt_pon_find(&port->pon, onu_id);

	if (!r)
		return;
	r->olt_rx_cdbm = cdbm;
	r->olt_rx_valid = true;
}

void gpon_olt_port_us_omci(struct gpon_olt_port *port, u16 gem_port, const u8 *pdu, unsigned int len,
			   u32 now_ms)
{
	unsigned int i;

	for (i = 0; i < port->n_eng; i++) {
		const struct gpon_olt_link_rec *r = &port->pon.onu[i];

		if (r->used && r->state == GPON_OLT_LINK_UP && r->omcc_gem == gem_port) {
			gpon_olt_omci_rx(&port->eng[i], pdu, len, now_ms);
			return;
		}
	}
}

/* The last value @e read back otherwise than provisioned, as "<class>/<instance>#<attribute>:<want>!=<got>", or "-" */
static const char *readback_word(const struct gpon_olt_omci *e, char out[48])
{
	const struct gpon_olt_fail *f = &e->readback_last;

	if (!e->readback_diff)
		return "-";
	snprintf(out, 48, "%u/%u#%u:%x!=%x", f->class_id, f->inst, f->attr, f->want, f->got);
	return out;
}

void gpon_olt_port_tick(struct gpon_olt_port *port, u32 now_ms)
{
	unsigned int i;

	gpon_olt_pon_tick(&port->pon, now_ms);
	if (port->ops->grant && now_ms - port->grant_ms >= GPON_OLT_GRANT_MS) {
		port->grant_ms = now_ms;
		for (i = 0; i < GPON_OLT_PON_ONUS; i++)
			if (port->pon.onu[i].used && port->pon.onu[i].state >= GPON_OLT_LINK_PASSWORD &&
			    port->pon.onu[i].state <= GPON_OLT_LINK_UP)
				port->ops->grant(port->sh, gpon_olt_onu_id(i));
	}
	for (i = 0; i < port->n_eng; i++) {
		const struct gpon_olt_omci *e = &port->eng[i];

		gpon_olt_omci_tick(&port->eng[i], now_ms);
		if (e->readback_diff != port->readback_seen[i]) {
			char word[48];

			port->readback_seen[i] = e->readback_diff;
			if (e->readback_diff)
				port_event(port, gpon_olt_onu_id(i), "readback differs, kept in service", readback_word(e, word));
		}
		if (e->phase == port->phase_seen[i])
			continue;
		port->phase_seen[i] = e->phase;
		port_event(port, gpon_olt_onu_id(i), gpon_olt_phase_name(e->phase),
			   e->fail.why ? gpon_olt_why_name(e->fail.why) : e->online ? "ONLINE" : NULL);
	}
}

bool gpon_olt_port_online(const struct gpon_olt_port *port, unsigned int slot)
{
	return slot < port->n_eng && port->eng[slot].online;
}

/* An ONU's MIB string attribute as one printable token: up to its first NUL, a blank or unprintable octet as '_',
 * "-" when the OLT holds none. */
static const char *mib_word(const struct gpon_olt_omci *e, u16 class_id, u16 inst, u8 attr, char *out,
			    unsigned int size)
{
	unsigned int i, n = 0;
	u8 len;
	const u8 *v = gpon_olt_mib_get(e, class_id, inst, attr, &len);

	for (i = 0; v && i < len && v[i] && n + 1 < size; i++)
		out[n++] = (v[i] > ' ' && v[i] < 0x7f) ? v[i] : '_';
	while (n && out[n - 1] == '_')
		n--;
	if (!n)
		out[n++] = '-';
	out[n] = 0;
	return out;
}

/* 0.01 dBm as "-19.25", "-" when not measured. */
static const char *dbm_word(bool valid, s32 cdbm, char out[12])
{
	u32 a = cdbm < 0 ? (u32)-cdbm : (u32)cdbm;

	if (!valid)
		return "-";
	snprintf(out, 12, "%s%u.%02u", cdbm < 0 ? "-" : "", a / 100, a % 100);
	return out;
}

/* An ANI-G optical level (#10 received, #14 transmitted: signed, 0.002 dB, G.988 9.2.1) as dBm. */
static const char *anig_dbm(const struct gpon_olt_omci *e, u8 attr, char out[12])
{
	int inst = gpon_olt_omci_anig(e);
	u8 len = 0;
	const u8 *v = inst >= 0 ? gpon_olt_mib_get(e, OMCI_ME_ANI_G, (u16)inst, attr, &len) : NULL;

	return dbm_word(v && len == 2, (s16)((v ? v[0] : 0) << 8 | (v ? v[1] : 0)) / 5, out);
}

/* The software image (ME 7) instance whose flag @attr (#2 committed, #3 active) is set, -1 when none says so. */
static int sw_image_with(const struct gpon_olt_omci *e, u8 attr)
{
	u16 inst;
	u8 len = 0;
	const u8 *v;

	for (inst = 0; inst < 2; inst++) {
		v = gpon_olt_mib_get(e, OMCI_ME_SW_IMAGE, inst, attr, &len);
		if (v && len == 1 && v[0] == 1)
			return inst;
	}
	return -1;
}

/* An ONU2-G byte attribute (#2 OMCC version) as "0xa0", "-" when not read. */
static const char *onu2g_hex(const struct gpon_olt_omci *e, u8 attr, char out[8])
{
	u8 len = 0;
	const u8 *v = gpon_olt_mib_get(e, OMCI_ME_ONU2_G, 0, attr, &len);

	if (!v || len != 1)
		return "-";
	snprintf(out, 8, "0x%02x", v[0]);
	return out;
}

int gpon_olt_port_show(const struct gpon_olt_port *port, unsigned int slot, u32 now_ms, char *buf, size_t size)
{
	const struct gpon_olt_link_rec *r;
	const struct gpon_olt_omci *e;
	char sn[GPON_SN_TEXT_SIZE], vendor[8], version[16], eqid[24], onu_rx[12], onu_tx[12], olt_rx[12];
	char sw_active[16], sw_standby[16], omcc[8], readback[48];
	int active, committed;

	if (slot >= port->n_eng || !port->pon.onu[slot].used)
		return 0;
	r = &port->pon.onu[slot];
	e = &port->eng[slot];
	gpon_sn_format(r->sn, sn);
	active = sw_image_with(e, 3);
	committed = sw_image_with(e, 2);
	sw_active[0] = sw_standby[0] = '-';
	sw_active[1] = sw_standby[1] = 0;
	if (active >= 0) {
		mib_word(e, OMCI_ME_SW_IMAGE, active, 1, sw_active, sizeof(sw_active));
		mib_word(e, OMCI_ME_SW_IMAGE, 1 - active, 1, sw_standby, sizeof(sw_standby));
	}
	return scnprintf(buf, size, "onu %u sn %s link %s down %s phase %s online %d gem %u alloc %u omci tx %u rx %u fail %s readback_diff %u readback_last %s"
			 " vlan %u up_s %u last_down %s down_s %d ups %u losses %u rtd %u eqd %u distance_m %u"
			 " vendor %s version %s equipment_id %s onu_rx_dbm %s onu_tx_dbm %s olt_rx_dbm %s"
			 " sw_active %s sw_standby %s sw_committed %s omcc_version %s reboot %s pbit %u us_mbps %u uni %s mac_limit %u"
			 " us_cir_mbps %u us_cbs %u us_pbs %u uni_mac_limit %u\n",
			 gpon_olt_onu_id(slot), sn, gpon_olt_link_name(r->state),
			 r->state != GPON_OLT_LINK_UP && r->down ? gpon_olt_down_name(r->down) : "-", gpon_olt_phase_name(e->phase),
			 e->online, e->prof.gem_port, e->prof.alloc_id, e->tx, e->rx,
			 e->fail.why ? gpon_olt_why_name(e->fail.why) : "-", e->readback_diff, readback_word(e, readback),
			 e->prof.vlan, r->state == GPON_OLT_LINK_UP ? (now_ms - r->since_ms) / 1000 : 0,
			 r->lost_ms ? gpon_olt_down_name(r->last_down) : "-",
			 r->lost_ms ? (int)((now_ms - r->lost_ms) / 1000) : -1, r->ups, r->losses, r->rtd, r->eqd,
			 r->rtd ? gpon_olt_distance_m(r->rtd) : 0,
			 mib_word(e, OMCI_ME_ONU_G, 0, 1, vendor, sizeof(vendor)),
			 mib_word(e, OMCI_ME_ONU_G, 0, 2, version, sizeof(version)),
			 mib_word(e, OMCI_ME_ONU2_G, 0, 1, eqid, sizeof(eqid)), anig_dbm(e, 10, onu_rx), anig_dbm(e, 14, onu_tx),
			 dbm_word(r->olt_rx_valid, r->olt_rx_cdbm, olt_rx), sw_active, sw_standby,
			 committed < 0 || active < 0 ? "-" : committed == active ? "active" : "standby", onu2g_hex(e, 2, omcc),
			 gpon_olt_check_name(e->reboot), e->prof.pbit, e->prof.us_pir / GPON_OLT_MBPS,
			 e->prof.uni_transparent ? "transparent" : "tag", e->prof.mac_limit, e->prof.us_cir / GPON_OLT_MBPS,
			 e->prof.us_cbs, e->prof.us_pbs, e->prof.uni_mac_limit);
}

u16 gpon_olt_port_ds_gem(const struct gpon_olt_port *port, unsigned int slot, const u8 *eth, unsigned int len)
{
	const struct gpon_olt_profile *p = &port->eng[slot].prof;
	unsigned int i, vid, pcp;

	if (len < 16 || eth[12] != 0x81 || eth[13] != 0x00)
		return gpon_olt_port_gem(port, slot);
	vid = ((eth[14] & 0x0f) << 8) | eth[15];
	pcp = eth[14] >> 5;
	for (i = 0; i < p->ngem; i++)
		if ((!p->gem[i].vlan || p->gem[i].vlan == vid) && (p->gem[i].pbits & (1u << pcp)))
			return p->gem[i].gem_port;
	return gpon_olt_port_gem(port, slot);
}

int gpon_olt_port_gem_show(const struct gpon_olt_port *port, unsigned int slot, char *buf, size_t size)
{
	const struct gpon_olt_profile *p;
	unsigned int i;
	int n = 0;

	if (slot >= port->n_eng || !port->pon.onu[slot].used)
		return 0;
	p = &port->eng[slot].prof;
	for (i = 0; i < p->ngem; i++)
		n += scnprintf(buf + n, size - n,
			       "gem %u %u alloc %u tcont %u vlan %u pbits %02x us_mbps %u us_cir_mbps %u us_cbs %u us_pbs %u\n",
			       gpon_olt_onu_id(slot), p->gem[i].gem_port, p->gem[i].alloc_id, p->gem[i].tcont,
			       p->gem[i].vlan, p->gem[i].pbits, p->gem[i].us_pir / GPON_OLT_MBPS,
			       p->gem[i].us_cir / GPON_OLT_MBPS, p->gem[i].us_cbs, p->gem[i].us_pbs);
	return n;
}

static int mib_byte(const struct gpon_olt_omci *e, u16 inst, u8 attr)
{
	u8 len = 0;
	const u8 *v = gpon_olt_mib_get(e, OMCI_ME_PPTP_ETH_UNI, inst, attr, &len);

	return v && len == 1 ? v[0] : -1;
}

int gpon_olt_port_uni_show(const struct gpon_olt_port *port, unsigned int slot, char *buf, size_t size)
{
	const struct gpon_olt_omci *e;
	unsigned int i;
	int n = 0;

	if (slot >= port->n_eng || !port->pon.onu[slot].used)
		return 0;
	e = &port->eng[slot];
	for (i = 0; i < e->nmib && (size_t)n < size; i++)
		if (e->mib[i].class_id == OMCI_ME_PPTP_ETH_UNI && !e->mib[i].attr)
			n += scnprintf(buf + n, size - n, "uni %u %u admin %d oper %d config %d\n", gpon_olt_onu_id(slot),
				       e->mib[i].inst, mib_byte(e, e->mib[i].inst, 5), mib_byte(e, e->mib[i].inst, 6),
				       mib_byte(e, e->mib[i].inst, 7));
	return n;
}

int gpon_olt_port_wifi_show(const struct gpon_olt_port *port, unsigned int slot, char *buf, size_t size)
{
	const struct gpon_olt_omci *e;
	unsigned int b;
	int n = 0;

	if (slot >= port->n_eng || !port->pon.onu[slot].used)
		return 0;
	e = &port->eng[slot];
	for (b = 0; b < GPON_OLT_WIFI_BANDS; b++)
		if (e->prof.wifi[b].ssid[0])
			n += scnprintf(buf + n, size - n, "wifi %u %u enabled %u state %s why %s ssid %s\n",
				       gpon_olt_onu_id(slot), b, e->prof.wifi[b].enabled,
				       e->wifi_due ? "pending" : gpon_olt_check_name(e->wifi),
				       gpon_olt_why_name(e->wifi_fail.why), e->prof.wifi[b].ssid);
	return n;
}

int gpon_olt_port_hgu_show(const struct gpon_olt_port *port, unsigned int slot, unsigned int k, char *buf, size_t size)
{
	if (slot >= port->n_eng || !port->pon.onu[slot].used)
		return 0;
	return gpon_olt_omci_hgu_show(&port->eng[slot], gpon_olt_onu_id(slot), k, buf, size);
}

int gpon_olt_port_lines(const struct gpon_olt_port *port, unsigned int slot, unsigned int *next, u32 now_ms, char *buf,
			size_t size)
{
	int n = 0;

	while (!n && *next < 4 + GPON_OLT_HGU_ITEMS) {
		unsigned int k = (*next)++;

		switch (k) {
		case 0:
			n = gpon_olt_port_show(port, slot, now_ms, buf, size);
			break;
		case 1:
			n = gpon_olt_port_uni_show(port, slot, buf, size);
			break;
		case 2:
			n = gpon_olt_port_wifi_show(port, slot, buf, size);
			break;
		case 3:
			n = gpon_olt_port_gem_show(port, slot, buf, size);
			break;
		default:
			n = gpon_olt_port_hgu_show(port, slot, k - 4, buf, size);
		}
	}
	return n;
}

int gpon_olt_port_slot_of_gem(const struct gpon_olt_port *port, u16 gem_port)
{
	unsigned int i, j;

	for (i = 0; i < port->n_eng; i++) {
		const struct gpon_olt_profile *p = &port->eng[i].prof;
		bool mine = gpon_olt_port_gem(port, i) == gem_port;

		for (j = 0; j < p->ngem && !mine; j++)
			mine = p->gem[j].gem_port == gem_port;
		if (mine)
			return gpon_olt_port_online(port, i) ? (int)i : -1;
	}
	return -1;
}
