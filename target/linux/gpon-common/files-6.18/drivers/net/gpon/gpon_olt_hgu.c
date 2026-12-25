// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CORE */
/* gpon_olt_hgu.c -- the text side of a routing ONU's settings (see the header). */
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/string.h>

#include "gpon_olt_hgu.h"
#include "gpon_olt_omci.h"
#include "gpon_sn.h"

enum kind { K_NUM, K_ENUM, K_IP4, K_IP4_LIST, K_IP6, K_IP6_LIST, K_TEXT, K_SECRET };

struct field {
	const char *key;
	u8 kind;
	u8 size;		/* K_NUM: bytes of the member */
	u16 off;
	u32 max;		/* the highest number, or the longest text */
	const char *const *names;	/* K_ENUM: one per value, NULL: not a value; @max the last */
};

#define NUM(s, m, k, hi)	{ .key = k, .kind = K_NUM, .size = sizeof(((struct s *)0)->m), .off = offsetof(struct s, m), .max = hi }
#define ENUM(s, m, k, list)	{ .key = k, .kind = K_ENUM, .off = offsetof(struct s, m), .max = ARRAY_SIZE(list) - 1, .names = list }
#define ADDR(s, m, k, t)	{ .key = k, .kind = t, .off = offsetof(struct s, m) }
#define TEXT(s, m, k, t)	{ .key = k, .kind = t, .off = offsetof(struct s, m), .max = sizeof(((struct s *)0)->m) - 1 }

static const char *const wan_types[] = { "tr069", "internet", "other", "voice", "voice_internet", "internet_tr069",
					 "voice_tr069", "voice_internet_tr069" };
static const char *const wan_modes[] = { "static", "dhcp", "pppoe", "bridge" };
static const char *const wan_protos[] = { NULL, "ipv4", "ipv6", "both" };
static const char *const wan_auths[] = { "auto", "chap", "pap" };
static const char *const wan_ip6s[] = { NULL, "dhcpv6", "static", "auto" };
static const char *const lan_dhcps[] = { "off", "relay", "server" };

static const struct field wan_fields[] = {
	ENUM(gpon_olt_wan, type, "type", wan_types),
	ENUM(gpon_olt_wan, mode, "mode", wan_modes),
	NUM(gpon_olt_wan, vlan, "vlan", 4094),
	NUM(gpon_olt_wan, pri, "pri", 7),
	NUM(gpon_olt_wan, mtu, "mtu", 2000),
	NUM(gpon_olt_wan, igmp, "igmp", 1),
	NUM(gpon_olt_wan, mvlan, "mvlan", 4094),
	NUM(gpon_olt_wan, ports, "ports", 0xfff),
	ENUM(gpon_olt_wan, proto, "proto", wan_protos),
	ADDR(gpon_olt_wan, ip, "ip", K_IP4),
	ADDR(gpon_olt_wan, mask, "mask", K_IP4),
	ADDR(gpon_olt_wan, gw, "gw", K_IP4),
	ADDR(gpon_olt_wan, dns, "dns", K_IP4_LIST),
	ENUM(gpon_olt_wan, auth, "auth", wan_auths),
	TEXT(gpon_olt_wan, user, "user", K_TEXT),
	TEXT(gpon_olt_wan, password, "password", K_SECRET),
	TEXT(gpon_olt_wan, service, "service", K_TEXT),
	ENUM(gpon_olt_wan, ip6, "ip6", wan_ip6s),
	ADDR(gpon_olt_wan, addr6, "addr6", K_IP6),
	NUM(gpon_olt_wan, prefix6, "prefix6", 128),
	ADDR(gpon_olt_wan, gw6, "gw6", K_IP6),
	ADDR(gpon_olt_wan, dns6, "dns6", K_IP6_LIST),
};

static const struct field acl_fields[] = {
	NUM(gpon_olt_hgu_acl, telnet, "telnet", 65535),
	NUM(gpon_olt_hgu_acl, http, "http", 65535),
	NUM(gpon_olt_hgu_acl, https, "https", 65535),
	NUM(gpon_olt_hgu_acl, icmp, "icmp", 1),
};

static const struct field lan_fields[] = {
	ADDR(gpon_olt_hgu_lan, ip, "ip", K_IP4),
	ADDR(gpon_olt_hgu_lan, mask, "mask", K_IP4),
	ENUM(gpon_olt_hgu_lan, dhcp, "dhcp", lan_dhcps),
	ADDR(gpon_olt_hgu_lan, gw, "gw", K_IP4),
	ADDR(gpon_olt_hgu_lan, relay, "relay", K_IP4),
	ADDR(gpon_olt_hgu_lan, start, "start", K_IP4),
	ADDR(gpon_olt_hgu_lan, end, "end", K_IP4),
	NUM(gpon_olt_hgu_lan, lease, "lease", 0x7fffffff),
	TEXT(gpon_olt_hgu_lan, domain, "domain", K_TEXT),
	ADDR(gpon_olt_hgu_lan, dns, "dns", K_IP4_LIST),
};

static const struct field account_fields[] = {
	TEXT(gpon_olt_hgu_account, name, "name", K_TEXT),
	TEXT(gpon_olt_hgu_account, password, "password", K_SECRET),
};

static const char *const item_names[GPON_OLT_HGU_ITEMS] = {
	"wan0", "wan1", "wan2", "wan3", "wan4", "wan5", "wan6", "wan7", "acl", "lan", "user", "admin",
};

struct item {
	const struct field *fields;
	unsigned int n_fields;
	size_t off;		/* in struct gpon_olt_hgu_conf */
	size_t size;
};

#define ITEM(f, m)	{ .fields = f, .n_fields = ARRAY_SIZE(f), .off = offsetof(struct gpon_olt_hgu_conf, m), \
			  .size = sizeof(((struct gpon_olt_hgu_conf *)0)->m) }

static struct item item_of(unsigned int i)
{
	static const struct item wan = ITEM(wan_fields, wan[0]), acl = ITEM(acl_fields, acl), lan = ITEM(lan_fields, lan),
				 user = ITEM(account_fields, account[0]), admin = ITEM(account_fields, account[1]);
	struct item it = wan;

	switch (i) {
	case GPON_OLT_HGU_ACL: return acl;
	case GPON_OLT_HGU_LAN: return lan;
	case GPON_OLT_HGU_USER: return user;
	case GPON_OLT_HGU_ADMIN: return admin;
	}
	it.off += i * wan.size;
	return it;
}

/* ---- one value ---- */

/* a decimal number up to @max at *@s, *@s moved past it */
static bool digits(const char **s, u32 max, u32 *out)
{
	const char *p = *s;
	u32 v = 0;

	for (; *p >= '0' && *p <= '9'; p++) {
		u32 d = (u32)(*p - '0');

		if (v > (max - d) / 10 || d > max)
			return false;
		v = v * 10 + d;
	}
	if (p == *s)
		return false;
	*s = p;
	*out = v;
	return true;
}

/* one IPv4 address at *@s, ended by the end of the text or a comma */
static bool ip4(const char **s, u32 *out)
{
	unsigned int i;
	u32 v = 0, octet;

	for (i = 0; i < 4; i++) {
		if (i && *(*s)++ != '.')
			return false;
		if (!digits(s, 255, &octet))
			return false;
		v = v << 8 | octet;
	}
	*out = v;
	return !**s || **s == ',';
}

/* the same for IPv6: groups of hex digits, one "::" */
static bool ip6(const char **s, u8 out[16])
{
	const char *p = *s;
	unsigned int n = 0, i, d;
	int gap = -1, h;
	u16 g[8];

	if (*p == ':') {
		if (p[1] != ':')
			return false;
		gap = 0;
		p += 2;
	}
	while (*p && *p != ',') {
		u16 v = 0;

		for (d = 0; d < 4 && (h = gpon_hex_digit(*p)) >= 0; d++, p++)
			v = (u16)(v << 4 | h);
		if (!d || n == 8)
			return false;
		g[n++] = v;
		if (!*p || *p == ',')
			break;
		if (*p++ != ':' || !*p || *p == ',')
			return false;
		if (*p == ':') {
			if (gap >= 0)
				return false;
			gap = (int)n;
			p++;
		}
	}
	if (gap < 0 ? n != 8 : n == 8)
		return false;
	memset(out, 0, 16);
	for (i = 0; i < n; i++) {
		unsigned int at = gap < 0 || i < (unsigned int)gap ? i : 8 - n + i;

		out[2 * at] = (u8)(g[i] >> 8);
		out[2 * at + 1] = (u8)g[i];
	}
	*s = p;
	return true;
}

static bool graphic(const char *s, u32 max)
{
	u32 n = 0;

	for (; s[n]; n++)
		if (n == max || s[n] < '!' || s[n] > '~')
			return false;
	return n;
}

static bool set_field(const struct field *f, u8 *obj, const char *v)
{
	u8 *at = obj + f->off;
	unsigned int i;
	u32 n;

	switch (f->kind) {
	case K_NUM:
		if (!digits(&v, f->max, &n) || *v)
			return false;
		if (f->size == 1)
			*at = (u8)n;
		else if (f->size == 2)
			*(u16 *)at = (u16)n;
		else
			*(u32 *)at = n;
		return true;
	case K_ENUM:
		for (i = 0; i <= f->max; i++)
			if (f->names[i] && !strcmp(f->names[i], v)) {
				*at = (u8)i;
				return true;
			}
		return false;
	case K_IP4:
		return ip4(&v, (u32 *)at) && !*v;
	case K_IP4_LIST:
		return ip4(&v, (u32 *)at) && (!*v || (v++, ip4(&v, (u32 *)at + 1) && !*v));
	case K_IP6:
		return ip6(&v, at) && !*v;
	case K_IP6_LIST:
		return ip6(&v, at) && (!*v || (v++, ip6(&v, at + 16) && !*v));
	}
	if (!graphic(v, f->max))
		return false;
	memset(at, 0, f->max + 1);
	memcpy(at, v, strlen(v));
	return true;
}

/* ---- one item ---- */

static bool netmask(u32 m)
{
	return m && !(~m & (~m + 1));
}

static bool zero(const u8 *p, size_t n)
{
	while (n--)
		if (*p++)
			return false;
	return true;
}

/* as the stock OLT: no port and no VLAN in two WANs, LAN ports exactly on a WAN that serves the LAN, a bridge carries
 * the internet or another service */
static bool wan_ok(const struct gpon_olt_hgu_conf *c, unsigned int index, const struct gpon_olt_wan *w)
{
	bool lan = w->type != GPON_OLT_WAN_TR069 && w->type != GPON_OLT_WAN_VOICE && w->type != GPON_OLT_WAN_VOICE_TR069;
	unsigned int i;

	for (i = 0; i < GPON_OLT_HGU_WANS; i++)
		if (i != index && (c->set & (1u << i)) &&
		    ((c->wan[i].ports & w->ports) || c->wan[i].vlan == w->vlan))
			return false;
	if (lan != !!w->ports || w->mtu < 64 || (!w->vlan && w->pri))
		return false;
	switch (w->mode) {
	case GPON_OLT_WAN_BRIDGE:
		return w->type == GPON_OLT_WAN_INTERNET || w->type == GPON_OLT_WAN_OTHER;
	case GPON_OLT_WAN_STATIC:
		if (w->proto != GPON_OLT_WAN_IPV4 || !w->ip || !netmask(w->mask) || !w->gw)
			return false;
		break;
	case GPON_OLT_WAN_PPPOE:
		if (!w->user[0] || !w->password[0])
			return false;
		break;
	}
	return !(w->proto & GPON_OLT_WAN_IPV6) || w->ip6 != GPON_OLT_WAN_IP6_STATIC ||
	       (!zero(w->addr6, 16) && !zero(w->gw6, 16) && w->prefix6);
}

static bool lan_ok(const struct gpon_olt_hgu_lan *l)
{
	if (!l->ip || !netmask(l->mask))
		return false;
	if (l->dhcp == GPON_OLT_LAN_DHCP_RELAY)
		return l->relay;
	return l->dhcp == GPON_OLT_LAN_DHCP_OFF ||
	       (l->start <= l->end && !((l->start ^ l->ip) & l->mask) && !((l->end ^ l->ip) & l->mask) && l->lease);
}

union any {
	struct gpon_olt_wan wan;
	struct gpon_olt_hgu_acl acl;
	struct gpon_olt_hgu_lan lan;
	struct gpon_olt_hgu_account account;
};

static bool item_ok(const struct gpon_olt_hgu_conf *c, unsigned int item, const union any *v)
{
	if (item < GPON_OLT_HGU_WANS)
		return wan_ok(c, item, &v->wan);
	if (item == GPON_OLT_HGU_LAN)
		return lan_ok(&v->lan);
	return item == GPON_OLT_HGU_ACL || (v->account.name[0] && v->account.password[0]);
}

static void defaults(unsigned int item, union any *v)
{
	memset(v, 0, sizeof(*v));
	if (item < GPON_OLT_HGU_WANS) {
		v->wan.type = GPON_OLT_WAN_INTERNET;
		v->wan.mode = GPON_OLT_WAN_DHCP;
		v->wan.mtu = 1500;
		v->wan.proto = GPON_OLT_WAN_IPV4;
		v->wan.ip6 = GPON_OLT_WAN_IP6_DHCP;
	} else if (item == GPON_OLT_HGU_LAN) {
		v->lan.mask = 0xffffff00;
		v->lan.lease = 86400;
	}
}

static char *word(char **p)
{
	char *w;

	while (**p == ' ')
		(*p)++;
	w = *p;
	*p += strcspn(w, " ");
	if (**p)
		*(*p)++ = 0;
	return w;
}

int gpon_olt_hgu_parse(struct gpon_olt_hgu_conf *c, char *args, bool *changed)
{
	char *w = word(&args);
	unsigned int item, i;
	struct item it;
	union any v;

	for (item = 0; item < GPON_OLT_HGU_ITEMS && strcmp(w, item_names[item]); item++)
		;
	if (item == GPON_OLT_HGU_ITEMS)
		return -EINVAL;
	it = item_of(item);
	defaults(item, &v);
	w = word(&args);
	if (!strcmp(w, "clear")) {
		if (*word(&args))
			return -EINVAL;
		*changed = c->set & (1u << item);
		memset((u8 *)c + it.off, 0, it.size);
		c->set &= (u16)~(1u << item);
		return (int)item;
	}
	for (; *w; w = word(&args)) {
		char *value = w + strcspn(w, "=");

		if (!*value)
			return -EINVAL;
		*value++ = 0;
		for (i = 0; i < it.n_fields && strcmp(w, it.fields[i].key); i++)
			;
		if (i == it.n_fields || !set_field(&it.fields[i], (u8 *)&v, value))
			return -EINVAL;
	}
	if (!item_ok(c, item, &v))
		return -EINVAL;
	*changed = !(c->set & (1u << item)) || memcmp((u8 *)c + it.off, &v, it.size);
	memcpy((u8 *)c + it.off, &v, it.size);
	c->set |= (u16)(1u << item);
	return (int)item;
}

/* ---- the engine's items ---- */

void gpon_olt_omci_hgu_ask(struct gpon_olt_omci *o, unsigned int item, bool changed)
{
	if (!changed && o->hgu.check[item] != GPON_OLT_CHECK_FAIL)
		return;
	o->hgu.check[item] = GPON_OLT_CHECK_NONE;
	o->hgu.due |= (u16)(1u << item);
}

int gpon_olt_omci_hgu(struct gpon_olt_omci *o, char *args)
{
	bool changed;
	int item = gpon_olt_hgu_parse(&o->hgu.conf, args, &changed);

	if (item >= 0)
		gpon_olt_omci_hgu_ask(o, (unsigned int)item, changed);
	return item;
}

void gpon_olt_omci_hgu_load(struct gpon_olt_omci *o, const struct gpon_olt_hgu_conf *c)
{
	if (c)
		o->hgu.conf = *c;
	else
		memset(&o->hgu.conf, 0, sizeof(o->hgu.conf));
}

static int show_ip4(char *buf, size_t size, u32 a)
{
	return scnprintf(buf, size, "%u.%u.%u.%u", a >> 24, a >> 16 & 0xff, a >> 8 & 0xff, a & 0xff);
}

static int show_ip6(char *buf, size_t size, const u8 *a)
{
	unsigned int i;
	int n = 0;

	for (i = 0; i < 16; i += 2)
		n += scnprintf(buf + n, size - n, "%s%x", i ? ":" : "", a[i] << 8 | a[i + 1]);
	return n;
}

/* " <key>=<value>" as the item is written, a value at zero left out */
static int show_field(const struct field *f, const u8 *obj, char *buf, size_t size)
{
	const u8 *at = obj + f->off;
	bool list = f->kind == K_IP4_LIST || f->kind == K_IP6_LIST;
	size_t width = f->kind == K_IP4 || f->kind == K_IP4_LIST ? 4 : f->kind == K_IP6 || f->kind == K_IP6_LIST ? 16 :
		       f->kind == K_NUM ? f->size : 1;
	int n;

	if (f->kind == K_SECRET || (f->kind != K_ENUM && zero(at, width)))
		return 0;
	n = scnprintf(buf, size, " %s=", f->key);
	switch (f->kind) {
	case K_NUM:
		return n + scnprintf(buf + n, size - n, "%u",
				     f->size == 1 ? *at : f->size == 2 ? *(const u16 *)at : *(const u32 *)at);
	case K_ENUM:
		return n + scnprintf(buf + n, size - n, "%s", f->names[*at]);
	case K_TEXT:
		return n + scnprintf(buf + n, size - n, "%s", (const char *)at);
	}
	n += width == 4 ? show_ip4(buf + n, size - n, *(const u32 *)at) : show_ip6(buf + n, size - n, at);
	if (list && !zero(at + width, width)) {
		n += scnprintf(buf + n, size - n, ",");
		n += width == 4 ? show_ip4(buf + n, size - n, ((const u32 *)at)[1]) : show_ip6(buf + n, size - n, at + 16);
	}
	return n;
}

static int show_got(const struct gpon_olt_omci *o, u16 wan, char *buf, size_t size)
{
	static const char *const key[] = { " got_ip=", " got_mask=", " got_gw=" };
	const u8 *v[4];
	unsigned int i;
	int n;
	u8 len;

	for (i = 0; i < 4; i++) {
		v[i] = gpon_olt_mib_get(o, OMCI_ME_HGU_WAN_DATA, wan, (u8)(3 + i), &len);
		if (!v[i] || len != (i ? 4 : 1))
			return 0;
	}
	if (!v[0][0] && zero(v[1], 4))
		return 0;
	n = scnprintf(buf, size, " got_status=%u", v[0][0]);
	for (i = 1; i < 4; i++) {
		n += scnprintf(buf + n, size - n, "%s", key[i - 1]);
		n += show_ip4(buf + n, size - n, (u32)v[i][0] << 24 | v[i][1] << 16 | v[i][2] << 8 | v[i][3]);
	}
	return n;
}

int gpon_olt_omci_hgu_show(const struct gpon_olt_omci *o, unsigned int onu, unsigned int item, char *buf, size_t size)
{
	bool set = o->hgu.conf.set & (1u << item), due = o->hgu.due & (1u << item) || o->hgu.sending == item + 1;
	const struct gpon_olt_fail *f = &o->hgu.fail[item];
	bool failed = o->hgu.check[item] == GPON_OLT_CHECK_FAIL && !due;
	struct item it = item_of(item);
	unsigned int i;
	int n;

	if (!set && !due && !failed)
		return 0;
	n = scnprintf(buf, size, "hgu %u %s state %s why %s me %u result %u", onu, item_names[item],
		      due ? "pending" : gpon_olt_check_name(o->hgu.check[item]), gpon_olt_why_name(failed ? f->why : 0),
		      failed ? f->class_id : 0, failed ? f->got : 0);
	for (i = 0; set && i < it.n_fields; i++)
		n += show_field(&it.fields[i], (const u8 *)&o->hgu.conf + it.off, buf + n, size - n);
	if (set && item < GPON_OLT_HGU_WANS)
		n += show_got(o, (u16)item, buf + n, size - n);
	return n + scnprintf(buf + n, size - n, "\n");
}
