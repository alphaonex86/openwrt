// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CORE */
/*
 * smartoltd: the OLT's SmartOLT management, a ZTE C320 personality served by the OLT itself.
 * Telnet CLI (login, modes, the commands SmartOLT is documented to send) and an SNMP v2c agent,
 * both from one model: the C320 identity file and the OLT's ONU table (ubus olt onus, the source
 * of its LuCI pages too). A line or OID it does not know is answered as a C320 would and logged.
 * Its oracle is the host model dev/olt-personality (smartolt_oracle.py compares both byte by byte).
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <json-c/json.h>
#include <math.h>
#include <netdb.h>
#ifdef HAVE_TACPLUS
#include <tacplus.h>
#endif
#include <netinet/in.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <syslog.h>
#include <time.h>
#include <unistd.h>

#define MAX_SESSIONS 16
#define MAX_BINDS 4
#define IDLE_TIMEOUT_S 1800
#define MAX_LOGIN_ATTEMPTS 3
#define MAX_LINE 1024
#define MAX_ARCS 128
#define MAX_REPETITIONS 32
#define ONUS_DEADLINE_S 20	/* ten times the slowest answer measured (G01 VM, 1.95 s) */
#define ONUS_MAX_BYTES (4 << 20)
#define CTRL_Z "\x1a"

static void die(const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	vsyslog(LOG_ERR, fmt, ap);
	va_end(ap);
	va_start(ap, fmt);
	vfprintf(stderr, fmt, ap);
	va_end(ap);
	fputc('\n', stderr);
	exit(1);
}

static void *xrealloc(void *p, size_t n)
{
	p = realloc(p, n ? n : 1);
	if (!p)
		die("smartoltd: out of memory");
	return p;
}

static char *xstrdup(const char *s)
{
	char *d = strdup(s ? s : "");
	if (!d)
		die("smartoltd: out of memory");
	return d;
}

static void set_str(char **dst, const char *s)
{
	free(*dst);
	*dst = xstrdup(s);
}

/* ---- a growable list of strings ---- */
struct strv { char **v; int n, cap; };

static void sv_push(struct strv *sv, const char *s)
{
	if (sv->n == sv->cap) {
		sv->cap = sv->cap ? 2 * sv->cap : 8;
		sv->v = xrealloc(sv->v, sv->cap * sizeof(*sv->v));
	}
	sv->v[sv->n++] = xstrdup(s);
}

static void sv_pushf(struct strv *sv, const char *fmt, ...)
{
	char *s;
	va_list ap;
	va_start(ap, fmt);
	if (vasprintf(&s, fmt, ap) < 0)
		die("smartoltd: out of memory");
	va_end(ap);
	sv_push(sv, s);
	free(s);
}

static void sv_clear(struct strv *sv)
{
	for (int i = 0; i < sv->n; i++)
		free(sv->v[i]);
	sv->n = 0;
}

static void sv_remove(struct strv *sv, int i)
{
	free(sv->v[i]);
	memmove(sv->v + i, sv->v + i + 1, (sv->n - i - 1) * sizeof(*sv->v));
	sv->n--;
}

static int starts(const char *s, const char *prefix)
{
	return strncmp(s, prefix, strlen(prefix)) == 0;
}

/* ---- the model ---- */
enum phase { WORKING, LOS, DYING_GASP, OFFLINE };
static const char *const PHASE_TEXT[] = { "working", "LOS", "Dying-Gasp", "OffLine" };
static const int ONU_STATUS[] = { 4, 2, 5, 7 };

struct onu {
	char *pon, *sn, *type, *name, *description, *vendor, *version, *equipment_id;
	int onu_id; /* -1: not configured */
	enum phase phase;
	int distance_m;
	double olt_rx_dbm, onu_tx_dbm, onu_rx_dbm; /* NAN: not measured */
	time_t online_since;
};

struct card { int slot, ports, cpu, mem, phymem, temp; char *kind, *cfg_type, *real_type, *hard, *soft, *status; };
struct uplink { char *name; long long speed_mbps; int up; };
struct user { char *name, *password; int privilege; };
struct tcont { char *name; long long type, fbw, abw, mbw; };
struct traffic { char *name; long long sir, pir; };
struct community { char *name, *access; };
struct block { char *header; struct strv lines; };

static struct {
	char *hostname, *sys_descr, *sys_object_id, *sys_contact, *sys_location, *enable_password;
	double pon_tx_dbm, boot_time;
	struct user *users; int nusers;
	struct card *cards; int ncards;
	struct uplink *uplinks; int nuplinks;
	struct onu *onus; int nonus;
	struct tcont *tconts; int ntconts;
	struct traffic *traffics; int ntraffics;
	struct community *communities; int ncommunities;
	struct block *blocks; int nblocks;
	struct strv journal;
} olt;

static const char *onus_cmd = "ubus call olt onus";
static const char *olt_call = "ubus call olt";	/* + method + JSON: the OLT's ONU actions (OLT-MANAGEMENT.md) */
static const char *startup_path;
static int onus_cache_s = 2;
static int onus_known;		/* a complete table was read: until then an ONU is unknown, never absent */
static double onus_read_at;	/* mono_s() at the start of the read olt.onus comes from */
static double onus_tried_at;	/* the same of the last read that ended, failed ones too */
static struct { pid_t pid; int fd, killed; char *text; size_t len; double started; } onus_read = { .fd = -1 };

static double now_s(void)
{
	struct timeval tv;
	gettimeofday(&tv, NULL);
	return tv.tv_sec + tv.tv_usec / 1e6;
}

static double mono_s(void)
{
	struct timespec ts;
	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

static struct strv pon_ports(void)
{
	struct strv out = { 0 };
	for (int i = 0; i < olt.ncards; i++)
		if (!strcmp(olt.cards[i].kind, "pon"))
			for (int p = 1; p <= olt.cards[i].ports; p++)
				sv_pushf(&out, "%d/%d/%d", 1, olt.cards[i].slot, p);
	return out;
}

/* digits '/' digits '/' digits [':' digits] after @prefix, the whole string */
static int iface_shape(const char *s, const char *prefix, int with_onu)
{
	if (!starts(s, prefix))
		return 0;
	s += strlen(prefix);
	for (int part = 0; part < (with_onu ? 4 : 3); part++) {
		if (part)
			if (*s++ != (part == 3 ? ':' : '/'))
				return 0;
		if (!isdigit((unsigned char)*s))
			return 0;
		while (isdigit((unsigned char)*s))
			s++;
	}
	return *s == 0;
}

static int is_olt_iface(const char *s) { return iface_shape(s, "gpon-olt_", 0); }
static int is_onu_iface(const char *s) { return iface_shape(s, "gpon-onu_", 1); }

static void pon_numbers(const char *pon, int *shelf, int *slot, int *port)
{
	*shelf = *slot = *port = 0;
	sscanf(pon, "%d/%d/%d", shelf, slot, port);
}

static void onu_iface(const struct onu *o, char *buf, size_t n)
{
	snprintf(buf, n, "gpon-onu_%s:%d", o->pon, o->onu_id);
}

static int onu_cmp_pon(const struct onu *a, const struct onu *b)
{
	int a1, a2, a3, b1, b2, b3;
	pon_numbers(a->pon, &a1, &a2, &a3);
	pon_numbers(b->pon, &b1, &b2, &b3);
	if (a1 != b1) return a1 - b1;
	if (a2 != b2) return a2 - b2;
	if (a3 != b3) return a3 - b3;
	return a->onu_id - b->onu_id;
}

/* the configured ONUs (of @pon, NULL: all), sorted by port and id; stable */
static int configured(const char *pon, struct onu **out)
{
	int n = 0;
	for (int i = 0; i < olt.nonus; i++)
		if (olt.onus[i].onu_id >= 0 && (!pon || !strcmp(olt.onus[i].pon, pon)))
			out[n++] = &olt.onus[i];
	for (int i = 1; i < n; i++)
		for (int j = i; j > 0 && onu_cmp_pon(out[j - 1], out[j]) > 0; j--) {
			struct onu *t = out[j];
			out[j] = out[j - 1];
			out[j - 1] = t;
		}
	return n;
}

static struct onu **onu_scratch(void)
{
	static struct onu **buf;
	static int cap;
	if (cap < olt.nonus + 1) {
		cap = olt.nonus + 16;
		buf = xrealloc(buf, cap * sizeof(*buf));
	}
	return buf;
}

static struct onu *onu_by_iface(const char *iface)
{
	struct onu **list = onu_scratch();
	int n = configured(NULL, list);
	char buf[96];
	for (int i = 0; i < n; i++) {
		onu_iface(list[i], buf, sizeof(buf));
		if (!strcmp(buf, iface))
			return list[i];
	}
	return NULL;
}

static struct onu *onu_by_sn(const char *sn)
{
	for (int i = 0; i < olt.nonus; i++)
		if (!strcasecmp(olt.onus[i].sn, sn))
			return &olt.onus[i];
	return NULL;
}

static void onu_free(struct onu *o)
{
	free(o->pon); free(o->sn); free(o->type); free(o->name); free(o->description);
	free(o->vendor); free(o->version); free(o->equipment_id);
}

static struct onu *onu_new(const char *pon, const char *sn)
{
	olt.onus = xrealloc(olt.onus, (olt.nonus + 1) * sizeof(*olt.onus));
	struct onu *o = &olt.onus[olt.nonus++];
	memset(o, 0, sizeof(*o));
	o->pon = xstrdup(pon); o->sn = xstrdup(sn);
	o->type = xstrdup(""); o->name = xstrdup(""); o->description = xstrdup("");
	o->vendor = xstrdup(""); o->version = xstrdup(""); o->equipment_id = xstrdup("");
	o->onu_id = -1;
	o->phase = OFFLINE;
	o->olt_rx_dbm = o->onu_tx_dbm = o->onu_rx_dbm = NAN;
	return o;
}

static struct block *block_find(const char *header)
{
	for (int i = 0; i < olt.nblocks; i++)
		if (!strcmp(olt.blocks[i].header, header))
			return &olt.blocks[i];
	return NULL;
}

static struct strv *block(const char *header)
{
	struct block *b = block_find(header);
	if (b)
		return &b->lines;
	olt.blocks = xrealloc(olt.blocks, (olt.nblocks + 1) * sizeof(*olt.blocks));
	b = &olt.blocks[olt.nblocks++];
	memset(b, 0, sizeof(*b));
	b->header = xstrdup(header);
	return &b->lines;
}

static void block_drop(const char *header)
{
	struct block *b = block_find(header);
	if (!b)
		return;
	free(b->header);
	sv_clear(&b->lines);
	free(b->lines.v);
	int i = b - olt.blocks;
	memmove(b, b + 1, (olt.nblocks - i - 1) * sizeof(*b));
	olt.nblocks--;
}

/* ---- the identity file and the ONU table ---- */
static const char *jstr(json_object *o, const char *key, int required)
{
	json_object *v;
	if (json_object_object_get_ex(o, key, &v) && json_object_is_type(v, json_type_string))
		return json_object_get_string(v);
	if (required)
		die("smartoltd: identity: \"%s\" missing or not a string", key);
	return "";
}

static long long jint(json_object *o, const char *key)
{
	json_object *v;
	if (!json_object_object_get_ex(o, key, &v) ||
	    !(json_object_is_type(v, json_type_int) || json_object_is_type(v, json_type_double)))
		die("smartoltd: identity: \"%s\" missing or not a number", key);
	return json_object_get_int64(v);
}

static json_object *jarr(json_object *o, const char *key)
{
	json_object *v;
	if (!json_object_object_get_ex(o, key, &v) || !json_object_is_type(v, json_type_array))
		die("smartoltd: identity: \"%s\" missing or not an array", key);
	return v;
}

static void load_identity(const char *path)
{
	json_object *d = json_object_from_file(path), *a, *v;
	if (!d)
		die("smartoltd: cannot read the identity %s: %s", path, json_util_get_last_err());
	olt.hostname = xstrdup(jstr(d, "hostname", 1));
	olt.sys_descr = xstrdup(jstr(d, "sys_descr", 1));
	olt.sys_object_id = xstrdup(jstr(d, "sys_object_id", 1));
	olt.sys_contact = xstrdup(jstr(d, "sys_contact", 1));
	olt.sys_location = xstrdup(jstr(d, "sys_location", 1));
	olt.enable_password = xstrdup(jstr(d, "enable_password", 1));
	if (!json_object_object_get_ex(d, "pon_tx_dbm", &v))
		die("smartoltd: identity: \"pon_tx_dbm\" missing");
	olt.pon_tx_dbm = json_object_get_double(v);
	olt.boot_time = now_s() - jint(d, "uptime_s");
	a = jarr(d, "users");
	for (size_t i = 0; i < json_object_array_length(a); i++) {
		json_object *u = json_object_array_get_idx(a, i);
		olt.users = xrealloc(olt.users, (olt.nusers + 1) * sizeof(*olt.users));
		olt.users[olt.nusers++] = (struct user){ xstrdup(jstr(u, "name", 1)), xstrdup(jstr(u, "password", 1)),
							 (int)jint(u, "privilege") };
	}
	a = jarr(d, "cards");
	for (size_t i = 0; i < json_object_array_length(a); i++) {
		json_object *c = json_object_array_get_idx(a, i);
		olt.cards = xrealloc(olt.cards, (olt.ncards + 1) * sizeof(*olt.cards));
		olt.cards[olt.ncards++] = (struct card){ (int)jint(c, "slot"), (int)jint(c, "ports"), (int)jint(c, "cpu"),
			(int)jint(c, "mem"), (int)jint(c, "phymem"), (int)jint(c, "temp"), xstrdup(jstr(c, "kind", 1)),
			xstrdup(jstr(c, "cfg_type", 1)), xstrdup(jstr(c, "real_type", 1)), xstrdup(jstr(c, "hard", 1)),
			xstrdup(jstr(c, "soft", 1)), xstrdup(jstr(c, "status", 1)) };
	}
	a = jarr(d, "uplinks");
	for (size_t i = 0; i < json_object_array_length(a); i++) {
		json_object *u = json_object_array_get_idx(a, i), *up;
		if (!json_object_object_get_ex(u, "up", &up))
			die("smartoltd: identity: uplink without \"up\"");
		olt.uplinks = xrealloc(olt.uplinks, (olt.nuplinks + 1) * sizeof(*olt.uplinks));
		olt.uplinks[olt.nuplinks++] = (struct uplink){ xstrdup(jstr(u, "name", 1)), jint(u, "speed_mbps"),
							       json_object_get_boolean(up) };
	}
	a = jarr(d, "tcont_profiles");
	for (size_t i = 0; i < json_object_array_length(a); i++) {
		json_object *p = json_object_array_get_idx(a, i);
		olt.tconts = xrealloc(olt.tconts, (olt.ntconts + 1) * sizeof(*olt.tconts));
		olt.tconts[olt.ntconts++] = (struct tcont){ xstrdup(jstr(p, "name", 1)), jint(p, "type"), jint(p, "fbw"),
							    jint(p, "abw"), jint(p, "mbw") };
	}
	a = jarr(d, "traffic_profiles");
	for (size_t i = 0; i < json_object_array_length(a); i++) {
		json_object *p = json_object_array_get_idx(a, i);
		olt.traffics = xrealloc(olt.traffics, (olt.ntraffics + 1) * sizeof(*olt.traffics));
		olt.traffics[olt.ntraffics++] = (struct traffic){ xstrdup(jstr(p, "name", 1)), jint(p, "sir"),
								  jint(p, "pir") };
	}
	if (json_object_object_get_ex(d, "onus", &v) && json_object_array_length(v))
		die("smartoltd: identity %s lists ONUs: they come from the OLT's ONU table only", path);
	json_object_put(d);
	struct strv ports = pon_ports();
	if (!ports.n)
		die("smartoltd: identity %s has no PON card", path);
	sv_clear(&ports);
	free(ports.v);
}

/* The OLT's ONU table as the C320's ONUs on its first PON port; an ONU keeps what the CLI gave it
 * (type, name, description) and, while online, the time it came online. -> 0, or -1 (logged). */
/* What the OLT measured on one ONU (OLT-MANAGEMENT.md); a field it did not give stays unmeasured. */
static void table_word(json_object *r, const char *key, char **dst)
{
	json_object *v;
	if (json_object_object_get_ex(r, key, &v))
		set_str(dst, json_object_get_string(v));
}

static void table_power(json_object *r, const char *key, double *dst)
{
	json_object *v;
	if (json_object_object_get_ex(r, key, &v))
		*dst = json_object_get_double(v);
}

static void table_fields(struct onu *o, json_object *r, int up, double now)
{
	json_object *v;
	table_word(r, "vendor", &o->vendor);
	table_word(r, "version", &o->version);
	table_word(r, "equipment_id", &o->equipment_id);
	table_power(r, "olt_rx_dbm", &o->olt_rx_dbm);
	table_power(r, "onu_tx_dbm", &o->onu_tx_dbm);
	table_power(r, "onu_rx_dbm", &o->onu_rx_dbm);
	if (json_object_object_get_ex(r, "distance_m", &v))
		o->distance_m = json_object_get_int(v);
	if (up && json_object_object_get_ex(r, "uptime_s", &v) && json_object_get_int(v) > 0)
		o->online_since = (time_t)now - json_object_get_int(v);
}

/* a shell command's output parsed as JSON (NULL: not JSON), its exit status in *rc (-1: it could not start, errno) */
static json_object *command_json(const char *cmd, int *rc)
{
	FILE *p = popen(cmd, "r");
	*rc = -1;
	if (!p)
		return NULL;
	char *text = NULL;
	size_t len = 0, got;
	char chunk[4096];
	while ((got = fread(chunk, 1, sizeof(chunk), p)) > 0) {
		text = xrealloc(text, len + got + 1);
		memcpy(text + len, chunk, got);
		len += got;
	}
	*rc = pclose(p);
	json_object *t = text ? (text[len] = 0, json_tokener_parse(text)) : NULL;
	free(text);
	return t;
}

/* <method> {"sn": <sn>} of the OLT -> NULL done, else why (in @why) */
static const char *olt_onu_action(const char *method, const char *sn, char *why, size_t size)
{
	for (const char *c = sn; *c; c++)
		if (!isalnum((unsigned char)*c)) {
			snprintf(why, size, "serial %s: letters and digits only", sn);
			return why;
		}
	char cmd[512];
	int rc;
	snprintf(cmd, sizeof(cmd), "%s %s '{\"sn\":\"%s\"}'", olt_call, method, sn);
	json_object *t = command_json(cmd, &rc), *v;
	if (rc == 0 && t && json_object_object_get_ex(t, "ok", &v) && json_object_get_boolean(v))
		why = NULL;
	else if (t && json_object_object_get_ex(t, "error", &v))
		snprintf(why, size, "%s", json_object_get_string(v));
	else
		snprintf(why, size, "olt %s: %s", method, rc == -1 ? strerror(errno) : "no answer");
	json_object_put(t);
	return why;
}

/* the ONU command's whole output -> olt.onus; -1: not a table (logged), olt.onus is left as it was */
static int load_onus(const char *text)
{
	json_object *t = json_tokener_parse(text), *rows, *err;
	if (!t || json_object_object_get_ex(t, "error", &err) || !json_object_object_get_ex(t, "onus", &rows) ||
	    !json_object_is_type(rows, json_type_array)) {
		syslog(LOG_ERR, "reading the ONU table (%s): %s", onus_cmd,
		       !t ? "not JSON" : json_object_object_get_ex(t, "error", &err) ? json_object_get_string(err)
										: "no onus array");
		json_object_put(t);
		return -1;
	}
	struct onu *before = olt.onus;
	int nbefore = olt.nonus;
	struct strv ports = pon_ports();
	double now = now_s();
	olt.onus = NULL;
	olt.nonus = 0;
	for (size_t i = 0; i < json_object_array_length(rows); i++) {
		json_object *r = json_object_array_get_idx(rows, i), *sn, *id, *online;
		if (!json_object_object_get_ex(r, "sn", &sn) || !json_object_object_get_ex(r, "id", &id)) {
			syslog(LOG_ERR, "ONU table row %zu without sn or id: skipped", i);
			continue;
		}
		int up = json_object_object_get_ex(r, "online", &online) && json_object_get_boolean(online);
		struct onu *o = onu_new(ports.v[0], json_object_get_string(sn));
		o->onu_id = json_object_get_int(id);
		o->phase = up ? WORKING : OFFLINE;
		o->online_since = up ? (time_t)now : 0;
		for (int b = 0; b < nbefore; b++)
			if (!strcmp(before[b].sn, o->sn)) {
				set_str(&o->type, before[b].type);
				set_str(&o->name, before[b].name);
				set_str(&o->description, before[b].description);
				if (up && before[b].phase == WORKING)
					o->online_since = before[b].online_since;
			}
		table_fields(o, r, up, now);
	}
	for (int b = 0; b < nbefore; b++)
		onu_free(&before[b]);
	free(before);
	sv_clear(&ports);
	free(ports.v);
	json_object_put(t);
	return 0;
}

static void onu_lines_apply(void);

/* one read at a time, in its own process group; its output is collected by the poll loop */
static void onus_read_start(void)
{
	if (onus_read.pid)
		return;
	char *argv[] = { "sh", "-c", (char *)onus_cmd, NULL };
	int p[2], err;
	onus_read.started = mono_s();
	if (pipe2(p, O_CLOEXEC)) {
		syslog(LOG_ERR, "reading the ONU table (%s): pipe: %s", onus_cmd, strerror(errno));
		onus_tried_at = onus_read.started;
		return;
	}
	posix_spawn_file_actions_t files;
	posix_spawnattr_t attr;
	posix_spawn_file_actions_init(&files);
	posix_spawnattr_init(&attr);
	if (!(err = posix_spawn_file_actions_adddup2(&files, p[1], STDOUT_FILENO)) &&
	    !(err = posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETPGROUP)))
		err = posix_spawn(&onus_read.pid, "/bin/sh", &files, &attr, argv, environ);
	posix_spawn_file_actions_destroy(&files);
	posix_spawnattr_destroy(&attr);
	close(p[1]);
	if (err) {
		syslog(LOG_ERR, "reading the ONU table (%s): cannot start: %s", onus_cmd, strerror(err));
		close(p[0]);
		onus_read.pid = 0;
		onus_tried_at = onus_read.started;
		return;
	}
	onus_read.fd = p[0];
	onus_read.killed = 0;
}

static void onus_read_close(void)
{
	if (onus_read.fd >= 0)
		close(onus_read.fd);
	onus_read.fd = -1;
}

static void onus_read_kill(const char *why)
{
	syslog(LOG_ERR, "reading the ONU table (%s): %s: killed", onus_cmd, why);
	if (kill(-onus_read.pid, SIGKILL))
		syslog(LOG_ERR, "killing the ONU command: %s", strerror(errno));
	onus_read.killed = 1;
	onus_read_close();
}

static void onus_read_collect(void)
{
	char chunk[4096];
	ssize_t got = read(onus_read.fd, chunk, sizeof(chunk));
	if (got < 0 && errno == EINTR)
		return;
	if (got < 0) {
		onus_read_kill(strerror(errno));
	} else if (got == 0) {
		onus_read_close();
	} else if (onus_read.len + got > ONUS_MAX_BYTES) {
		onus_read_kill("its output has no end");
	} else {
		onus_read.text = xrealloc(onus_read.text, onus_read.len + got + 1);
		memcpy(onus_read.text + onus_read.len, chunk, got);
		onus_read.len += got;
		onus_read.text[onus_read.len] = 0;
	}
}

/* one turn of the poll loop -> 1 when the read ended, the new table swapped in or the last one kept */
static int onus_read_step(int readable)
{
	int status = 0;
	if (!onus_read.pid)
		return 0;
	if (readable)
		onus_read_collect();
	if (!onus_read.killed && mono_s() - onus_read.started > ONUS_DEADLINE_S)
		onus_read_kill("no end after its deadline");
	if (onus_read.fd >= 0)
		return 0;
	pid_t done = waitpid(onus_read.pid, &status, WNOHANG);
	if (!done || (done < 0 && errno == EINTR))
		return 0;
	if (done < 0)
		syslog(LOG_ERR, "reading the ONU table (%s): waitpid: %s", onus_cmd, strerror(errno));
	else if (!onus_read.killed && WIFSIGNALED(status))
		syslog(LOG_ERR, "reading the ONU table (%s): ended by signal %d", onus_cmd, WTERMSIG(status));
	else if (!onus_read.killed && WEXITSTATUS(status))
		syslog(LOG_ERR, "reading the ONU table (%s): exit %d", onus_cmd, WEXITSTATUS(status));
	else if (!onus_read.killed && !load_onus(onus_read.text ? onus_read.text : "")) {
		if (!onus_known) {
			onus_known = 1;
			onu_lines_apply();
			load_onus(onus_read.text);	/* ids and phases are the table's, types and names stay */
		}
		onus_read_at = onus_read.started;
	}
	onus_tried_at = onus_read.started;
	free(onus_read.text);
	onus_read.text = NULL;
	onus_read.len = 0;
	onus_read.pid = 0;
	return 1;
}

/* is the table no older than the cache allowed at @asked? */
static int onus_fresh(double asked) { return onus_known && onus_read_at >= asked - onus_cache_s; }

/* ---- the CLI ---- */
enum stage { ST_USERNAME, ST_PASSWORD, ST_ENABLE_PASSWORD, ST_CLI };
enum kind { K_CONFIG, K_IF, K_GPON, K_PON, K_VLAN, K_MNG };
enum mode { M_USER = 1, M_PRIV = 2, M_CONFIG = 4, M_IF_OLT = 8, M_IF_ONU = 16, M_IF_OTHER = 32, M_GPON = 64,
	    M_PON = 128, M_VLAN = 256, M_MNG = 512, M_ANY = 1024, M_EXEC = 2048 };
#define M_CONFIG_ANY (M_CONFIG | M_IF_OLT | M_IF_ONU | M_IF_OTHER | M_GPON | M_PON | M_VLAN | M_MNG)
#define M_SUB (M_CONFIG_ANY & ~M_CONFIG)

struct session {
	int fd;
	enum stage stage;
	char *user;
	char base; /* '>' or '#' */
	int depth;
	struct { enum kind kind; char *ctx; } stack[2];
	int attempts, closed;
	struct strv chunk;
	int iac, sb; /* telnet: 0, 'c'ommand or 'o'ption; inside a subnegotiation */
	unsigned char last;
	char line[MAX_LINE];
	int len;
	time_t active;
	double asked_at;	/* > 0: @line waits for a fresh ONU table since then, the bytes after it in @rest */
	unsigned char *rest;
	size_t nrest;
};

struct args { int n; char *s[4]; long ival[4]; };

/* may @s's line run? No: it waits (asked_at) for a read begun after it was typed; a failed one leaves the last table */
static int onus_ready(struct session *s)
{
	if (!s->asked_at)
		s->asked_at = mono_s();
	if (!onus_fresh(s->asked_at) && onus_tried_at < s->asked_at)
		onus_read_start();
	if (!onus_fresh(s->asked_at) && onus_tried_at < s->asked_at)
		return 0;
	s->asked_at = 0;
	return 1;
}

static void pop(struct session *s)
{
	free(s->stack[--s->depth].ctx);
}

static void push(struct session *s, enum kind kind, const char *ctx)
{
	while (s->depth > 1)
		pop(s);
	s->stack[s->depth].kind = kind;
	s->stack[s->depth++].ctx = ctx ? xstrdup(ctx) : NULL;
}

static int secret_input(const struct session *s)
{
	return s->stage == ST_PASSWORD || s->stage == ST_ENABLE_PASSWORD;
}

static void prompt(const struct session *s, char *buf, size_t n)
{
	static const char *const suffix[] = { "config", "config-if", "config-gpon", "config-pon", "config-vlan" };
	if (s->stage == ST_USERNAME)
		snprintf(buf, n, "Username:");
	else if (secret_input(s))
		snprintf(buf, n, "Password:");
	else if (!s->depth)
		snprintf(buf, n, "%s%c", olt.hostname, s->base);
	else if (s->stack[s->depth - 1].kind == K_MNG)
		snprintf(buf, n, "%s(gpon-onu-mng)#", olt.hostname);
	else
		snprintf(buf, n, "%s(%s)#", olt.hostname, suffix[s->stack[s->depth - 1].kind]);
}

static int mode(const struct session *s)
{
	if (!s->depth)
		return s->base == '#' ? M_PRIV : M_USER;
	const char *ctx = s->stack[s->depth - 1].ctx;
	switch (s->stack[s->depth - 1].kind) {
	case K_CONFIG: return M_CONFIG;
	case K_IF: return is_olt_iface(ctx) ? M_IF_OLT : is_onu_iface(ctx) ? M_IF_ONU : M_IF_OTHER;
	case K_GPON: return M_GPON;
	case K_PON: return M_PON;
	case K_VLAN: return M_VLAN;
	case K_MNG: return M_MNG;
	}
	return 0;
}

static void block_header(const struct session *s, char *buf, size_t n)
{
	const char *ctx = s->stack[s->depth - 1].ctx;
	switch (s->stack[s->depth - 1].kind) {
	case K_CONFIG: snprintf(buf, n, "%s", ""); break;
	case K_IF: snprintf(buf, n, "interface %s", ctx); break;
	case K_GPON: snprintf(buf, n, "gpon"); break;
	case K_PON: snprintf(buf, n, "pon"); break;
	case K_VLAN: snprintf(buf, n, "vlan %s", ctx); break;
	case K_MNG: snprintf(buf, n, "pon-onu-mng %s", ctx); break;
	}
}

static void store(struct session *s, const char *text)
{
	char header[MAX_LINE + 32];
	block_header(s, header, sizeof(header));
	struct strv *lines = block(header);
	if (starts(text, "no ")) {
		int removed = 0;
		for (int i = lines->n - 1; i >= 0; i--)
			if (starts(lines->v[i], text + 3)) {
				sv_remove(lines, i);
				removed = 1;
			}
		if (removed)
			return;
	}
	sv_push(lines, text);
}

static void replace_line(struct session *s, const char *prefix, const char *line)
{
	char header[MAX_LINE + 32];
	block_header(s, header, sizeof(header));
	struct strv *lines = block(header);
	for (int i = lines->n - 1; i >= 0; i--)
		if (starts(lines->v[i], prefix))
			sv_remove(lines, i);
	sv_push(lines, line);
}

static char *split_olt_iface(const char *iface)
{
	return is_olt_iface(iface) ? xstrdup(iface + strlen("gpon-olt_")) : NULL;
}

/* the words of @rest */
static int words(const char *rest, char ***out)
{
	static struct strv w;
	sv_clear(&w);
	char *copy = xstrdup(rest), *save, *tok;
	for (tok = strtok_r(copy, " \t\r\n\v\f", &save); tok; tok = strtok_r(NULL, " \t\r\n\v\f", &save))
		sv_push(&w, tok);
	free(copy);
	*out = w.v;
	return w.n;
}

static int all_digits(const char *t)
{
	if (!*t)
		return 0;
	for (; *t; t++)
		if (!isdigit((unsigned char)*t))
			return 0;
	return 1;
}

static void do_enable(struct session *s, struct args *a, struct strv *out)
{
	(void)a; (void)out;
	if (s->base == '>')
		s->stage = ST_ENABLE_PASSWORD;
}

static void do_configure(struct session *s, struct args *a, struct strv *out)
{
	(void)a;
	if (s->base != '#')
		return;
	while (s->depth)
		pop(s);
	push(s, K_CONFIG, NULL);
	sv_push(out, "Enter configuration commands, one per line.  End with CTRL/Z.");
}

static void do_exit(struct session *s, struct args *a, struct strv *out)
{
	(void)a; (void)out;
	if (s->depth)
		pop(s);
	else
		s->closed = 1;
}

static void do_end(struct session *s, struct args *a, struct strv *out)
{
	(void)a; (void)out;
	while (s->depth)
		pop(s);
}

static void do_bang(struct session *s, struct args *a, struct strv *out)
{
	(void)a; (void)out;
	if (s->depth > 1)
		pop(s);
}

static void do_interface(struct session *s, struct args *a, struct strv *out)
{
	(void)out;
	push(s, K_IF, a->s[0]);
	if (!is_olt_iface(a->s[0]) && !is_onu_iface(a->s[0])) {
		char header[MAX_LINE + 16];
		snprintf(header, sizeof(header), "interface %s", a->s[0]);
		block(header);
	}
}

static void do_gpon(struct session *s, struct args *a, struct strv *out) { (void)a; (void)out; push(s, K_GPON, NULL); }
static void do_pon(struct session *s, struct args *a, struct strv *out) { (void)a; (void)out; push(s, K_PON, NULL); }

static void do_vlan(struct session *s, struct args *a, struct strv *out)
{
	(void)out;
	char vid[32], header[48];
	snprintf(vid, sizeof(vid), "%ld", a->ival[0]);
	push(s, K_VLAN, vid);
	snprintf(header, sizeof(header), "vlan %s", vid);
	block(header);
}

static void do_onu_mng(struct session *s, struct args *a, struct strv *out) { (void)out; push(s, K_MNG, a->s[0]); }

static int save_startup(void)
{
	char tmp[4096];
	snprintf(tmp, sizeof(tmp), "%s.tmp", startup_path);
	FILE *f = fopen(tmp, "w");
	if (!f) {
		syslog(LOG_ERR, "write: cannot open %s: %s", tmp, strerror(errno));
		return -1;
	}
	for (int i = 0; i < olt.journal.n; i++)
		fprintf(f, "%s\n", olt.journal.v[i]);
	if (fclose(f) || rename(tmp, startup_path)) {
		syslog(LOG_ERR, "write: cannot save %s: %s", startup_path, strerror(errno));
		return -1;
	}
	return 0;
}

static int replaying;

static void do_write(struct session *s, struct args *a, struct strv *out)
{
	(void)s; (void)a;
	if (!replaying)
		save_startup();
	sv_push(out, "Building configuration...");
	sv_push(out, "...[OK]");
}

static void do_hostname(struct session *s, struct args *a, struct strv *out)
{
	(void)out;
	char line[MAX_LINE + 16];
	set_str(&olt.hostname, a->s[0]);
	snprintf(line, sizeof(line), "hostname %s", a->s[0]);
	store(s, line);
}

static void do_username(struct session *s, struct args *a, struct strv *out)
{
	(void)out;
	char **w, prefix[MAX_LINE + 16], line[2 * MAX_LINE];
	int n = words(a->s[1], &w), privilege = 1;
	for (int i = 0; i < n - 1; i++)
		if (!strcmp(w[i], "privilege")) {
			privilege = atoi(w[i + 1]);
			break;
		}
	struct user *u = NULL;
	for (int i = 0; i < olt.nusers; i++)
		if (!strcmp(olt.users[i].name, a->s[0]))
			u = &olt.users[i];
	if (!u) {
		olt.users = xrealloc(olt.users, (olt.nusers + 1) * sizeof(*olt.users));
		u = &olt.users[olt.nusers++];
		u->name = xstrdup(a->s[0]);
		u->password = NULL;
	}
	set_str(&u->password, n ? w[0] : "");
	u->privilege = privilege;
	snprintf(prefix, sizeof(prefix), "username %s ", a->s[0]);
	snprintf(line, sizeof(line), "username %s password %s", a->s[0], a->s[1]);
	replace_line(s, prefix, line);
}

static void do_community(struct session *s, struct args *a, struct strv *out)
{
	(void)out;
	char **w, prefix[MAX_LINE + 32], line[2 * MAX_LINE];
	int n = words(a->s[1], &w);
	struct community *c = NULL;
	for (int i = 0; i < olt.ncommunities; i++)
		if (!strcmp(olt.communities[i].name, a->s[0]))
			c = &olt.communities[i];
	if (!c) {
		olt.communities = xrealloc(olt.communities, (olt.ncommunities + 1) * sizeof(*olt.communities));
		c = &olt.communities[olt.ncommunities++];
		c->name = xstrdup(a->s[0]);
		c->access = NULL;
	}
	set_str(&c->access, n ? w[n - 1] : "ro");
	snprintf(prefix, sizeof(prefix), "snmp-server community %s ", a->s[0]);
	snprintf(line, sizeof(line), "snmp-server community %s %s", a->s[0], a->s[1]);
	replace_line(s, prefix, line);
}

/* what a CLI line does to the ONU of interface @ctx -> done? */
typedef int (*onu_fn)(const char *ctx, struct args *a, struct strv *out);
/* the startup-config's ONU lines, in order, until the first table says which ONUs there are */
static struct onu_line { onu_fn fn; char *ctx; struct args a; } *onu_lines;
static int nonu_lines;

static int onu_line(onu_fn fn, struct session *s, struct args *a, struct strv *out)
{
	const char *ctx = s->stack[s->depth - 1].ctx;
	if (onus_known)
		return fn(ctx, a, out);
	onu_lines = xrealloc(onu_lines, (nonu_lines + 1) * sizeof(*onu_lines));
	struct onu_line *l = &onu_lines[nonu_lines++];
	*l = (struct onu_line){ fn, xstrdup(ctx), *a };
	for (int i = 0; i < a->n; i++)
		l->a.s[i] = xstrdup(a->s[i]);
	return 1;
}

static void onu_lines_apply(void)
{
	struct strv out = { 0 };
	for (int k = 0; k < nonu_lines; k++) {
		struct onu_line *l = &onu_lines[k];
		l->fn(l->ctx, &l->a, &out);
		for (int i = 0; i < l->a.n; i++)
			free(l->a.s[i]);
		free(l->ctx);
	}
	sv_clear(&out);
	free(out.v);
	free(onu_lines);
	onu_lines = NULL;
	nonu_lines = 0;
}

static int onu_add(const char *ctx, struct args *a, struct strv *out)
{
	char *pon = split_olt_iface(ctx);
	long id = a->ival[0];
	struct onu **list = onu_scratch();
	int n = configured(pon, list);
	for (int i = 0; i < n; i++)
		if (list[i]->onu_id == id) {
			syslog(LOG_NOTICE, "onu add refused: ONU id %ld is taken on %s", id, pon);
			free(pon);
			return 0;
		}
	struct onu *o = onu_by_sn(a->s[2]);
	if (!o) {
		o = onu_new(pon, a->s[2]);
	} else if (o->onu_id >= 0 || strcmp(o->pon, pon)) {
		syslog(LOG_NOTICE, "onu add refused: %s is on %s, id %d", a->s[2], o->pon, o->onu_id);
		free(pon);
		return 0;
	}
	int shelf, slot, port;
	pon_numbers(pon, &shelf, &slot, &port);
	o->onu_id = (int)id;
	set_str(&o->type, a->s[1]);
	char name[64];
	snprintf(name, sizeof(name), "ONU-%d:%ld", port, id);
	set_str(&o->name, name);
	if (!isnan(o->olt_rx_dbm)) {
		o->phase = WORKING;
		o->online_since = time(NULL);
	}
	free(pon);
	sv_push(out, ".[Successful]");
	return 1;
}

static void do_onu_add(struct session *s, struct args *a, struct strv *out) { onu_line(onu_add, s, a, out); }

static int onu_delete(const char *ctx, struct args *a, struct strv *out)
{
	char *pon = split_olt_iface(ctx);
	struct onu **list = onu_scratch();
	int n = configured(pon, list);
	free(pon);
	for (int i = 0; i < n; i++) {
		struct onu *o = list[i];
		if (o->onu_id != a->ival[0])
			continue;
		o->onu_id = -1;
		set_str(&o->type, ""); set_str(&o->name, ""); set_str(&o->description, "");
		o->phase = OFFLINE;
		o->online_since = 0;
		sv_push(out, ".[Successful]");
		return 1;
	}
	return 0;
}

/* its config blocks go now, in the replay too: the lines after it may fill them again */
static void do_onu_delete(struct session *s, struct args *a, struct strv *out)
{
	if (!onu_line(onu_delete, s, a, out))
		return;
	char *pon = split_olt_iface(s->stack[s->depth - 1].ctx), header[128];
	snprintf(header, sizeof(header), "interface gpon-onu_%s:%ld", pon, a->ival[0]);
	block_drop(header);
	snprintf(header, sizeof(header), "pon-onu-mng gpon-onu_%s:%ld", pon, a->ival[0]);
	block_drop(header);
	free(pon);
}

static int onu_name(const char *ctx, struct args *a, struct strv *out)
{
	(void)out;
	struct onu *o = onu_by_iface(ctx);
	if (o)
		set_str(&o->name, a->s[0]);
	return o != NULL;
}

static void do_onu_name(struct session *s, struct args *a, struct strv *out)
{
	char line[MAX_LINE + 16];
	onu_line(onu_name, s, a, out);
	snprintf(line, sizeof(line), "name %s", a->s[0]);
	replace_line(s, "name ", line);
}

static int onu_description(const char *ctx, struct args *a, struct strv *out)
{
	(void)out;
	struct onu *o = onu_by_iface(ctx);
	if (o)
		set_str(&o->description, a->s[0]);
	return o != NULL;
}

static void do_onu_description(struct session *s, struct args *a, struct strv *out)
{
	char line[MAX_LINE + 16];
	onu_line(onu_description, s, a, out);
	snprintf(line, sizeof(line), "description %s", a->s[0]);
	replace_line(s, "description ", line);
}

/* the OLT's OMCI Reboot of the ONU; done: no output, as the C320 */
static void do_onu_reboot(struct session *s, struct args *a, struct strv *out)
{
	(void)a;
	const char *iface = s->stack[s->depth - 1].ctx;
	struct onu *o = onu_by_iface(iface);
	char why[256];
	const char *err = o ? olt_onu_action("onu_reboot", o->sn, why, sizeof(why)) : "no ONU is configured there";
	if (err) {
		syslog(LOG_ERR, "onu reboot of %s refused: %s", iface, err);
		sv_pushf(out, "%%Error: %s", err);
	}
}

/* G.988 has no factory reset message: refused, never pretended */
static void do_onu_restore(struct session *s, struct args *a, struct strv *out)
{
	(void)a;
	syslog(LOG_ERR, "onu restore factory of %s refused: no OMCI factory reset", s->stack[s->depth - 1].ctx);
	sv_push(out, "%Error: restore factory is not available: OMCI has no factory reset");
}

static long long or0(long long v) { return v < 0 ? 0 : v; }

static void do_profile_tcont(struct session *s, struct args *a, struct strv *out)
{
	(void)out;
	char **w, prefix[MAX_LINE + 32], line[2 * MAX_LINE];
	int n = words(a->s[1], &w);
	struct tcont *t = NULL;
	for (int i = 0; i < olt.ntconts; i++)
		if (!strcmp(olt.tconts[i].name, a->s[0]))
			t = &olt.tconts[i];
	if (!t) {
		olt.tconts = xrealloc(olt.tconts, (olt.ntconts + 1) * sizeof(*olt.tconts));
		t = &olt.tconts[olt.ntconts++];
		t->name = xstrdup(a->s[0]);
	}
	/* the last occurrence of a key wins, as in a dict built in order */
	long long type = -1, fixed = -1, assured = -1, maximum = -1;
	for (int i = 0; i < n - 1; i++) {
		if (!all_digits(w[i + 1]))
			continue;
		long long v = atoll(w[i + 1]);
		if (!strcmp(w[i], "type")) type = v;
		else if (!strcmp(w[i], "fixed")) fixed = v;
		else if (!strcmp(w[i], "assured")) assured = v;
		else if (!strcmp(w[i], "maximum")) maximum = v;
	}
	t->type = or0(type); t->fbw = or0(fixed); t->abw = or0(assured); t->mbw = or0(maximum);
	snprintf(prefix, sizeof(prefix), "profile tcont %s ", a->s[0]);
	snprintf(line, sizeof(line), "profile tcont %s %s", a->s[0], a->s[1]);
	replace_line(s, prefix, line);
}

static void do_profile_traffic(struct session *s, struct args *a, struct strv *out)
{
	(void)out;
	char **w, prefix[MAX_LINE + 32], line[2 * MAX_LINE];
	int n = words(a->s[1], &w);
	long long sir = -1, pir = -1, top = -1;
	for (int i = 0; i < n - 1; i++) {
		if (!all_digits(w[i + 1]))
			continue;
		long long v = atoll(w[i + 1]);
		if (!strcmp(w[i], "sir")) sir = v;
		else if (!strcmp(w[i], "pir")) pir = v;
		else if (!strcmp(w[i], "maximum")) top = v;
	}
	top = or0(top);
	struct traffic *t = NULL;
	for (int i = 0; i < olt.ntraffics; i++)
		if (!strcmp(olt.traffics[i].name, a->s[0]))
			t = &olt.traffics[i];
	if (!t) {
		olt.traffics = xrealloc(olt.traffics, (olt.ntraffics + 1) * sizeof(*olt.traffics));
		t = &olt.traffics[olt.ntraffics++];
		t->name = xstrdup(a->s[0]);
	}
	t->sir = sir < 0 ? top : sir;
	t->pir = pir < 0 ? top : pir;
	snprintf(prefix, sizeof(prefix), "profile traffic %s ", a->s[0]);
	snprintf(line, sizeof(line), "profile traffic %s %s", a->s[0], a->s[1]);
	replace_line(s, prefix, line);
}

/* ---- show ---- */
static void fmt_dbm(double v, char *buf, size_t n)
{
	if (isnan(v))
		snprintf(buf, n, "N/A");
	else
		snprintf(buf, n, "%.3f(dbm)", v);
}

static void date_text(time_t stamp, char *buf, size_t n)
{
	if (!stamp) {
		snprintf(buf, n, "0000-00-00 00:00:00");
		return;
	}
	struct tm tm;
	localtime_r(&stamp, &tm);
	strftime(buf, n, "%Y-%m-%d %H:%M:%S", &tm);
}

static void show_card(struct session *s, struct args *a, struct strv *out)
{
	(void)s; (void)a;
	sv_push(out, "Rack Shelf Slot CfgType RealType Port  HardVer SoftVer         Status");
	sv_pushf(out, "%.*s", 79, "-------------------------------------------------------------------------------");
	for (int i = 0; i < olt.ncards; i++) {
		struct card *c = &olt.cards[i];
		sv_pushf(out, "%-5d%-6d%-5d%-8s%-9s%-6d%-8s%-16s%s", 1, 1, c->slot, c->cfg_type, c->real_type, c->ports,
			 c->hard, c->soft, c->status);
	}
}

static const char DASHES[] = "--------------------------------------------------------------------------------";

static void show_system_group(struct session *s, struct args *a, struct strv *out)
{
	(void)s; (void)a;
	long up = (long)(now_s() - olt.boot_time);
	if (up < 0)
		up = 0;
	long days = up / 86400, rest = up % 86400;
	sv_pushf(out, "System Description: %.*s", (int)strcspn(olt.sys_descr, ","), olt.sys_descr);
	sv_pushf(out, "Started before: %ld days, %ld hours, %ld minutes", days, rest / 3600, rest % 3600 / 60);
	sv_pushf(out, "System name:  %s", olt.hostname);
}

static void show_processor(struct session *s, struct args *a, struct strv *out)
{
	(void)s; (void)a;
	sv_push(out, "Rack   Shelf    Slot   CPU(5s)   CPU(1m)    CPU(5m)   PhyMem(MB)  Memory");
	sv_pushf(out, "%.79s", DASHES);
	for (int i = 0; i < olt.ncards; i++) {
		struct card *c = &olt.cards[i];
		if (!c->phymem)
			continue;
		char cpu[16];
		snprintf(cpu, sizeof(cpu), "%d%%", c->cpu);
		sv_pushf(out, "%-8d%-8d%-8d%-10s%-10s%-10s%-12d%d%%", 1, 1, c->slot, cpu, cpu, cpu, c->phymem, c->mem);
	}
}

static void show_card_temperature(struct session *s, struct args *a, struct strv *out)
{
	(void)s; (void)a;
	sv_push(out, "All cards temperature(deg c):");
	sv_pushf(out, "%.76s", DASHES);
	sv_push(out, "Rack Shelf Slot Temperature Temperature(5m) Temperature(1h) Optical-Temp");
	sv_pushf(out, "%.76s", DASHES);
	for (int i = 0; i < olt.ncards; i++) {
		struct card *c = &olt.cards[i];
		sv_pushf(out, "%-5d%-6d%-5d%-12d%-16d%-16dN/A.", 1, 1, c->slot, c->temp, c->temp, c->temp);
	}
}

static void show_ip_route(struct session *s, struct args *a, struct strv *out)
{
	(void)s; (void)a;
	struct strv names = { 0 }, ips = { 0 }, masks = { 0 };
	for (int b = 0; b < olt.nblocks; b++) {
		if (!starts(olt.blocks[b].header, "interface "))
			continue;
		for (int i = 0; i < olt.blocks[b].lines.n; i++) {
			char **w;
			int n = words(olt.blocks[b].lines.v[i], &w);
			if (n >= 4 && !strcmp(w[0], "ip") && !strcmp(w[1], "address")) {
				char label[MAX_LINE + 16], *d = label;
				for (const char *p = olt.blocks[b].header + 10; *p; p++)
					if (*p != ' ')
						*d++ = *p;
				*d = 0;
				sv_push(&names, label);
				sv_push(&ips, w[2]);
				sv_push(&masks, w[3]);
			}
		}
	}
	sv_push(out, "Dest            Mask            Gw              Interface    Owner   Pri Metric");
	struct block *top = block_find("");
	for (int i = 0; top && i < top->lines.n; i++) {
		char **w;
		int n = words(top->lines.v[i], &w);
		if (n == 5 && !strcmp(w[0], "ip") && !strcmp(w[1], "route"))
			sv_pushf(out, "%-16s%-16s%-16s%-13s%-8s%-4d%d", w[2], w[3], w[4], names.n ? names.v[0] : "", "static",
				 1, 0);
	}
	for (int i = 0; i < names.n; i++) {
		unsigned ip[4] = { 0 }, mask[4] = { 0 };
		if (sscanf(ips.v[i], "%u.%u.%u.%u", &ip[0], &ip[1], &ip[2], &ip[3]) != 4 ||
		    sscanf(masks.v[i], "%u.%u.%u.%u", &mask[0], &mask[1], &mask[2], &mask[3]) != 4) {
			syslog(LOG_NOTICE, "show ip route: %s %s is not an IPv4 address and mask", ips.v[i], masks.v[i]);
			continue;
		}
		char net[32];
		snprintf(net, sizeof(net), "%u.%u.%u.%u", ip[0] & mask[0], ip[1] & mask[1], ip[2] & mask[2],
			 ip[3] & mask[3]);
		sv_pushf(out, "%-16s%-16s%-16s%-13s%-8s%-4d%d", net, masks.v[i], ips.v[i], names.v[i], "direct", 0, 0);
		sv_pushf(out, "%-16s%-16s%-16s%-13s%-8s%-4d%d", ips.v[i], "255.255.255.255", ips.v[i], names.v[i],
			 "address", 0, 0);
	}
	sv_clear(&names); sv_clear(&ips); sv_clear(&masks);
	free(names.v); free(ips.v); free(masks.v);
}

static void show_uncfg(struct session *s, struct args *a, struct strv *out)
{
	(void)s;
	char *want = a->n ? split_olt_iface(a->s[0]) : NULL;
	struct strv ports = pon_ports();
	sv_push(out, "OnuIndex                 Sn                  State");
	sv_pushf(out, "%.69s", DASHES);
	for (int p = 0; p < ports.n; p++) {
		if (want && strcmp(want, ports.v[p]))
			continue;
		int k = 0;
		for (int i = 0; i < olt.nonus; i++)
			if (olt.onus[i].onu_id < 0 && !strcmp(olt.onus[i].pon, ports.v[p])) {
				char idx[64];
				snprintf(idx, sizeof(idx), "gpon-onu_%s:%d", ports.v[p], ++k);
				sv_pushf(out, "%-25s%-20s%s", idx, olt.onus[i].sn, "unknown");
			}
	}
	free(want);
	sv_clear(&ports);
	free(ports.v);
}

static void show_state(struct session *s, struct args *a, struct strv *out)
{
	(void)s;
	char *pon = a->n ? split_olt_iface(a->s[0]) : NULL, iface[96];
	struct onu **list = onu_scratch();
	int n = configured(pon, list), working = 0, shown = 0;
	sv_push(out, "OnuIndex               Admin State  OMCC State   O7 State     Phase State");
	sv_pushf(out, "%.76s", DASHES);
	for (int i = 0; i < n; i++) {
		struct onu *o = list[i];
		if (a->n > 1 && o->onu_id != a->ival[1])
			continue;
		int up = o->phase == WORKING;
		onu_iface(o, iface, sizeof(iface));
		sv_pushf(out, "%-23s%-13s%-13s%-13s%s", iface, "enable", up ? "enable" : "disable",
			 up ? "operation" : "unknown", PHASE_TEXT[o->phase]);
		working += up;
		shown++;
	}
	sv_pushf(out, "ONU Number: %d/%d", working, shown);
	free(pon);
}

static void show_detail(struct session *s, struct args *a, struct strv *out)
{
	(void)s;
	struct onu *o = onu_by_iface(a->s[0]);
	if (!o)
		return;
	int up = o->phase == WORKING;
	char distance[32], duration[48];
	if (up) {
		long d = (long)(now_s() - o->online_since);
		snprintf(distance, sizeof(distance), "%dm", o->distance_m);
		snprintf(duration, sizeof(duration), "%ldh %ldm %02lds", d / 3600, d % 3600 / 60, d % 60);
	} else {
		snprintf(distance, sizeof(distance), "N/A");
		snprintf(duration, sizeof(duration), "0h 0m 0s");
	}
	const char *rows[][2] = {
		{ "Name", o->name }, { "Type", o->type }, { "State", "ready" }, { "Admin state", "enable" },
		{ "Phase state", PHASE_TEXT[o->phase] }, { "Authentication mode", "sn" },
		{ "SN Bind", "enable with SN check" }, { "Serial number", o->sn }, { "Password", "" },
		{ "Device ID", "" }, { "Description", o->description }, { "Vport mode", "gemport" },
		{ "DBA Mode", "Hybrid" }, { "ONU Status", "enable" }, { "OMCI BW Profile", "enable" },
		{ "Line Profile", "N/A" }, { "Service Profile", "N/A" }, { "Alarm Profile", "N/A" },
		{ "Performance Profile", "N/A" }, { "ONU Distance", distance }, { "Online Duration", duration },
		{ "FEC", "none" },
	};
	sv_pushf(out, "ONU interface:         %s", a->s[0]);
	for (size_t i = 0; i < sizeof(rows) / sizeof(rows[0]); i++) {
		char key[64];
		snprintf(key, sizeof(key), "%s:", rows[i][0]);
		sv_pushf(out, "  %-21s%s", key, rows[i][1]);
	}
	sv_pushf(out, "%.42s", DASHES);
	sv_push(out, "       Authpass Time          OfflineTime             Cause");
	/* no authentication history is kept: ten empty rows, as a C320 shows for a fresh ONU */
	char none[32];
	date_text(0, none, sizeof(none));
	for (int i = 1; i <= 10; i++)
		sv_pushf(out, "%4d   %-19s    %-19s     %s", i, none, none, "");
}

static void show_by_sn(struct session *s, struct args *a, struct strv *out)
{
	(void)s;
	struct onu *o = onu_by_sn(a->s[0]);
	sv_push(out, "Search result");
	sv_pushf(out, "%.17s", DASHES);
	if (o && o->onu_id >= 0) {
		char iface[96];
		onu_iface(o, iface, sizeof(iface));
		sv_push(out, iface);
	}
}

static void show_attenuation(struct session *s, struct args *a, struct strv *out)
{
	(void)s;
	struct onu *o = onu_by_iface(a->s[0]);
	if (!o)
		return;
	char tx[32], orx[32], otx[32], urx[32], up[32], down[32];
	fmt_dbm(olt.pon_tx_dbm, tx, sizeof(tx));
	sv_push(out, "           OLT                  ONU              Attenuation");
	sv_pushf(out, "%.74s", DASHES);
	if (o->phase != WORKING) {
		sv_pushf(out, " up      Rx :%-18sTx:%-18s%-15s", "no signal", "N/A", "N/A");
		sv_pushf(out, " down    Tx :%-18sRx:%-18s%-15s", tx, "N/A", "N/A");
		return;
	}
	fmt_dbm(o->olt_rx_dbm, orx, sizeof(orx));
	fmt_dbm(o->onu_tx_dbm, otx, sizeof(otx));
	fmt_dbm(o->onu_rx_dbm, urx, sizeof(urx));
	if (isnan(o->onu_tx_dbm) || isnan(o->olt_rx_dbm))
		snprintf(up, sizeof(up), "N/A");
	else
		snprintf(up, sizeof(up), "%.3f(dB)", o->onu_tx_dbm - o->olt_rx_dbm);
	if (isnan(o->onu_rx_dbm))
		snprintf(down, sizeof(down), "N/A");
	else
		snprintf(down, sizeof(down), "%.3f(dB)", olt.pon_tx_dbm - o->onu_rx_dbm);
	sv_pushf(out, " up      Rx :%-18sTx:%-18s%-15s", orx, otx, up);
	sv_pushf(out, " down    Tx :%-18sRx:%-18s%-15s", tx, urx, down);
}

static void show_equip(struct session *s, struct args *a, struct strv *out)
{
	(void)s;
	struct onu *o = onu_by_iface(a->s[0]);
	if (!o)
		return;
	int up = o->phase == WORKING;
	char sn[64];
	snprintf(sn, sizeof(sn), "%s", o->sn);
	for (char *p = sn + (strlen(sn) > 4 ? 4 : strlen(sn)); *p; p++)
		*p = tolower((unsigned char)*p);
	const char *rows[][2] = {
		{ "Vendor ID", o->vendor }, { "Version", o->version }, { "SN", sn }, { "Admin status", "unlock" },
		{ "Battery backup", "false" }, { "Security Mode", "aes" }, { "Product code", "N/A" },
		{ "TotalPrioQueueNum", "N/A" }, { "TotalTrafficSchNum", "N/A" }, { "TrafficMgmtOption", "N/A" },
		{ "OperState", "enable" }, { "EquipID", o->equipment_id }, { "OMCC Version", "N/A" },
		{ "Security Capability", "aes" }, { "Model", o->equipment_id }, { "Survival time", "N/A" },
		{ "TotalGemPortNum", "N/A" }, { "SysUpTime", "N/A" },
	};
	for (size_t i = 0; i < sizeof(rows) / sizeof(rows[0]); i++) {
		char key[64];
		snprintf(key, sizeof(key), "%s:", rows[i][0]);
		sv_pushf(out, "%-21s%s", key, up && *rows[i][1] ? rows[i][1] : "N/A");
	}
}

static void show_mac(struct session *s, struct args *a, struct strv *out)
{
	(void)s; (void)a;
	sv_push(out, "Total mac address : 0");
}

static void show_interface_onu(struct session *s, struct args *a, struct strv *out)
{
	(void)s; (void)a;
	sv_push(out, "ONU statistic:");
	sv_pushf(out, "   Input rate :%19d Bps%17d pps", 0, 0);
	sv_pushf(out, "   Output rate:%19d Bps%17d pps", 0, 0);
	sv_push(out, "   Input bandwidth throughput :0.0%");
	sv_push(out, "   Output bandwidth throughput: N/A");
}

static void show_tcont(struct session *s, struct args *a, struct strv *out)
{
	(void)s; (void)a;
	for (int i = 0; i < olt.ntconts; i++) {
		struct tcont *t = &olt.tconts[i];
		char k[24], f[24], b[24];
		snprintf(k, sizeof(k), "%lld", t->type);
		snprintf(f, sizeof(f), "%lld", t->fbw);
		snprintf(b, sizeof(b), "%lld", t->abw);
		sv_pushf(out, "Name :%s", t->name);
		sv_push(out, " Type           FBW(kbps)   ABW(kbps)   MBW(kbps)");
		sv_pushf(out, " %-15s%-12s%-12s%lld", k, f, b, t->mbw);
	}
}

static void show_traffic(struct session *s, struct args *a, struct strv *out)
{
	(void)s; (void)a;
	for (int i = 0; i < olt.ntraffics; i++) {
		struct traffic *t = &olt.traffics[i];
		char sir[24], pir[24];
		snprintf(sir, sizeof(sir), "%lld", t->sir);
		snprintf(pir, sizeof(pir), "%lld", t->pir);
		sv_pushf(out, "Name  :%s", t->name);
		sv_push(out, "  SIR(kbps)           PIR(kbps)           CBS(kbytes)         PBS(kbytes)");
		sv_pushf(out, " %-20s%-20s%-20s%s", sir, pir, "default", "default");
	}
}

static void config_block(const char *header, struct strv *out)
{
	sv_push(out, header);
	if (starts(header, "interface ") && is_olt_iface(header + 10)) {
		char *pon = split_olt_iface(header + 10);
		struct onu **list = onu_scratch();
		int n = configured(pon, list);
		for (int i = 0; i < n; i++)
			sv_pushf(out, "  onu %d type %s sn %s", list[i]->onu_id, list[i]->type, list[i]->sn);
		free(pon);
	}
	struct block *b = block_find(header);
	for (int i = 0; b && i < b->lines.n; i++)
		sv_pushf(out, "  %s", b->lines.v[i]);
	sv_push(out, "!");
}

static int block_nonempty(const char *header)
{
	struct block *b = block_find(header);
	return b && b->lines.n;
}

static void show_running(struct session *s, struct args *a, struct strv *out)
{
	(void)s; (void)a;
	char header[160], iface[96];
	struct onu **list = onu_scratch();
	int n = configured(NULL, list);
	sv_push(out, "Building configuration...");
	sv_push(out, "!");
	struct block *top = block_find("");
	for (int i = 0; top && i < top->lines.n; i++)
		sv_push(out, top->lines.v[i]);
	sv_push(out, "!");
	for (int b = 0; b < olt.nblocks; b++) {
		const char *h = olt.blocks[b].header;
		int onu_header = 0;
		for (int i = 0; i < n && !onu_header; i++) {
			onu_iface(list[i], iface, sizeof(iface));
			char h1[128], h2[128];
			snprintf(h1, sizeof(h1), "interface %s", iface);
			snprintf(h2, sizeof(h2), "pon-onu-mng %s", iface);
			onu_header = !strcmp(h, h1) || !strcmp(h, h2);
		}
		if (*h && !onu_header && !(starts(h, "interface ") && is_olt_iface(h + 10)))
			config_block(h, out);
	}
	struct strv ports = pon_ports();
	struct onu **on_port = xrealloc(NULL, (olt.nonus + 1) * sizeof(*on_port));
	for (int p = 0; p < ports.n; p++) {
		snprintf(header, sizeof(header), "interface gpon-olt_%s", ports.v[p]);
		if (configured(ports.v[p], on_port) || block_nonempty(header))
			config_block(header, out);
	}
	free(on_port);
	sv_clear(&ports);
	free(ports.v);
	n = configured(NULL, list);
	for (int i = 0; i < n; i++) {
		onu_iface(list[i], iface, sizeof(iface));
		snprintf(header, sizeof(header), "interface %s", iface);
		if (block_nonempty(header))
			config_block(header, out);
		snprintf(header, sizeof(header), "pon-onu-mng %s", iface);
		if (block_nonempty(header))
			config_block(header, out);
	}
	sv_push(out, "end");
}

static void show_running_iface(struct session *s, struct args *a, struct strv *out)
{
	(void)s;
	char header[MAX_LINE + 16];
	snprintf(header, sizeof(header), "interface %s", a->s[0]);
	sv_push(out, "Building configuration...");
	sv_push(out, "!");
	config_block(header, out);
	sv_push(out, "end");
}

static void show_onu_running(struct session *s, struct args *a, struct strv *out)
{
	(void)s;
	char header[MAX_LINE + 16];
	snprintf(header, sizeof(header), "pon-onu-mng %s", a->s[0]);
	sv_push(out, header);
	struct block *b = block_find(header);
	for (int i = 0; b && i < b->lines.n; i++)
		sv_pushf(out, "  %s", b->lines.v[i]);
}

typedef void (*handler_fn)(struct session *, struct args *, struct strv *);

enum { SHOW = 1, ONUS = 2 /* needs the ONU table */ };

/* (modes, pattern, handler, flags) -- first match wins; the syntax sources: SMARTOLT.md section 8 */
static const struct rule { int modes; const char *pattern; handler_fn fn; int flags; } RULES[] = {
	{ M_EXEC, "enable", do_enable, 0 },
	{ M_EXEC, "configure terminal", do_configure, 0 },
	{ M_EXEC, "write", do_write, 0 },
	{ M_ANY, "exit", do_exit, 0 },
	{ M_CONFIG_ANY, "end", do_end, 0 },
	{ M_CONFIG_ANY, CTRL_Z, do_end, 0 },
	{ M_SUB, "!", do_bang, 0 },
	{ M_ANY, "show card", show_card, SHOW },
	{ M_ANY, "show card-temperature", show_card_temperature, SHOW },
	{ M_ANY, "show system-group", show_system_group, SHOW },
	{ M_ANY, "show processor", show_processor, SHOW },
	{ M_ANY, "show ip route", show_ip_route, SHOW },
	{ M_ANY, "show gpon onu uncfg", show_uncfg, SHOW | ONUS },
	{ M_ANY, "show gpon onu uncfg <olt>", show_uncfg, SHOW | ONUS },
	{ M_ANY, "show gpon onu state", show_state, SHOW | ONUS },
	{ M_ANY, "show gpon onu state <olt>", show_state, SHOW | ONUS },
	{ M_ANY, "show gpon onu state <olt> <int>", show_state, SHOW | ONUS },
	{ M_ANY, "show gpon onu detail-info <onu>", show_detail, SHOW | ONUS },
	{ M_ANY, "show gpon onu by sn <word>", show_by_sn, SHOW | ONUS },
	{ M_ANY, "show pon power attenuation <onu>", show_attenuation, SHOW | ONUS },
	{ M_ANY, "show gpon remote-onu equip <onu>", show_equip, SHOW | ONUS },
	{ M_ANY, "show mac gpon onu <onu>", show_mac, SHOW },
	{ M_ANY, "show interface <onu>", show_interface_onu, SHOW },
	{ M_ANY, "show gpon profile tcont", show_tcont, SHOW },
	{ M_ANY, "show gpon profile traffic", show_traffic, SHOW },
	{ M_ANY, "show running-config interface <word>", show_running_iface, SHOW | ONUS },
	{ M_ANY, "show running-config", show_running, SHOW | ONUS },
	{ M_ANY, "show onu running config <onu>", show_onu_running, SHOW },
	{ M_CONFIG, "hostname <word>", do_hostname, 0 },
	{ M_CONFIG, "username <word> password <rest>", do_username, 0 },
	{ M_CONFIG, "snmp-server community <word> <rest?>", do_community, 0 },
	{ M_CONFIG, "interface <rest>", do_interface, 0 },
	{ M_SUB & ~M_MNG, "interface <rest>", do_interface, 0 },
	{ M_CONFIG, "gpon", do_gpon, 0 },
	{ M_CONFIG, "pon", do_pon, 0 },
	{ M_CONFIG, "vlan <int>", do_vlan, 0 },
	{ M_CONFIG, "pon-onu-mng <onu>", do_onu_mng, 0 },
	{ M_SUB, "pon-onu-mng <onu>", do_onu_mng, 0 },
	{ M_IF_OLT, "onu <int> type <word> sn <word>", do_onu_add, ONUS },
	{ M_IF_OLT, "onu <int> <word> sn <word>", do_onu_add, ONUS },
	{ M_IF_OLT, "no onu <int>", do_onu_delete, ONUS },
	{ M_IF_ONU, "name <rest>", do_onu_name, ONUS },
	{ M_IF_ONU, "description <rest>", do_onu_description, ONUS },
	{ M_MNG, "reboot", do_onu_reboot, ONUS },
	{ M_MNG, "restore factory", do_onu_restore, 0 },
	{ M_GPON, "profile tcont <word> <rest>", do_profile_tcont, 0 },
	{ M_GPON, "profile traffic <word> <rest>", do_profile_traffic, 0 },
};

/* config lines a public source shows, kept in the running-config with no further effect */
static const struct { int mode; const char *prefix; } GENERIC[] = {
	{ M_CONFIG, "set-pnp" }, { M_CONFIG, "add-rack" }, { M_CONFIG, "add-shelf" }, { M_CONFIG, "no ssh server only" },
	{ M_CONFIG, "auto-write" }, { M_CONFIG, "mib-compatibility" }, { M_CONFIG, "ntp" }, { M_CONFIG, "no ntp" },
	{ M_CONFIG, "ip route" }, { M_CONFIG, "no ip route" }, { M_CONFIG, "snmp-server enable trap" },
	{ M_CONFIG, "snmp-server host" }, { M_CONFIG, "traffic-profile" }, { M_CONFIG, "no snmp-server host" },
	{ M_IF_OTHER, "ip address" }, { M_IF_OTHER, "no shutdown" }, { M_IF_OTHER, "shutdown" },
	{ M_IF_OTHER, "switchport" }, { M_IF_ONU, "tcont" }, { M_IF_ONU, "gemport" }, { M_IF_ONU, "switchport" },
	{ M_IF_ONU, "service-port" }, { M_IF_ONU, "sn-bind" }, { M_MNG, "service" }, { M_MNG, "vlan port" },
	{ M_MNG, "interface eth" }, { M_MNG, "tr069-mgmt" }, { M_MNG, "security-mgmt" }, { M_MNG, "mgmt-ip" },
	{ M_MNG, "gemport" }, { M_PON, "onu-type" }, { M_PON, "onu-type-if" }, { M_VLAN, "name" },
};

static void join(char **tok, int from, int n, char *buf, size_t cap)
{
	buf[0] = 0;
	for (int i = from; i < n; i++)
		snprintf(buf + strlen(buf), cap - strlen(buf), "%s%s", i > from ? " " : "", tok[i]);
}

/* tokens against a pattern of keywords (any prefix matches, as ZTE accepts) and placeholders -> 1 and @a */
static int match_pattern(const char *pattern, char **tok, int ntok, struct args *a, char *store_buf, size_t cap)
{
	char pat[128], *save, *p;
	int i = 0;
	snprintf(pat, sizeof(pat), "%s", pattern);
	a->n = 0;
	for (p = strtok_r(pat, " ", &save); p; p = strtok_r(NULL, " ", &save), i++) {
		if (!strcmp(p, "<rest?>") || (!strcmp(p, "<rest>") && i < ntok)) {
			join(tok, i, ntok, store_buf, cap);
			a->s[a->n] = store_buf;
			a->ival[a->n++] = 0;
			return 1;
		}
		if (i >= ntok)
			return 0;
		const char *t = tok[i];
		if (!strcmp(p, "<int>")) {
			if (!all_digits(t))
				return 0;
			a->s[a->n] = (char *)t;
			a->ival[a->n++] = strtol(t, NULL, 10);
		} else if (!strcmp(p, "<word>") || (!strcmp(p, "<olt>") && is_olt_iface(t)) ||
			   (!strcmp(p, "<onu>") && is_onu_iface(t))) {
			a->s[a->n] = (char *)t;
			a->ival[a->n++] = 0;
		} else if (p[0] == '<') {
			return 0;
		} else {
			size_t n = strlen(t);
			if (n > strlen(p))
				return 0;
			for (size_t k = 0; k < n; k++)
				if (tolower((unsigned char)t[k]) != p[k])
					return 0;
		}
	}
	return i == ntok;
}

static void redact(const char *line, char *buf, size_t cap)
{
	char **w;
	int n = words(line, &w);
	buf[0] = 0;
	for (int i = 0; i < n; i++) {
		int secret = i > 0 && (!strcasecmp(w[i - 1], "password") || !strcasecmp(w[i - 1], "community") ||
				       !strcasecmp(w[i - 1], "2c"));
		snprintf(buf + strlen(buf), cap - strlen(buf), "%s%s", i ? " " : "", secret ? "<redacted>" : w[i]);
	}
}

/* one stripped command line -> its output in @out; nothing is done yet when it has to wait (asked_at) */
static void run(struct session *s, const char *text, struct strv *out)
{
	if (!*text)
		return;
	int in_config = s->depth > 0, m = mode(s), matched = -1, ntok;
	char **wtok, *tok[MAX_LINE / 2], rest[MAX_LINE + 1];
	ntok = words(text, &wtok);
	char *copies[MAX_LINE / 2];
	for (int i = 0; i < ntok; i++)
		tok[i] = copies[i] = xstrdup(wtok[i]);
	struct args a;
	for (size_t r = 0; r < sizeof(RULES) / sizeof(RULES[0]); r++) {
		int modes = RULES[r].modes;
		if (!((modes & M_ANY) || (modes & m) || ((modes & M_EXEC) && !s->depth)))
			continue;
		if (match_pattern(RULES[r].pattern, tok, ntok, &a, rest, sizeof(rest))) {
			int onus = (RULES[r].flags & ONUS) && !replaying;
			if (onus && !onus_ready(s))
				goto done;
			if (onus && !onus_known) {
				sv_push(out, "%Error: the ONU table cannot be read");
				goto done;
			}
			matched = (int)r;
			RULES[r].fn(s, &a, out);
			break;
		}
	}
	int stored = 0;
	if (matched < 0 && s->depth) {
		int known = 0;
		for (size_t g = 0; g < sizeof(GENERIC) / sizeof(GENERIC[0]) && !known; g++) {
			char pat[160];
			snprintf(pat, sizeof(pat), "%s <rest?>", GENERIC[g].prefix);
			known = GENERIC[g].mode == m && match_pattern(pat, tok, ntok, &a, rest, sizeof(rest));
		}
		if (!known && !replaying) {
			char shown[2 * MAX_LINE];
			redact(text, shown, sizeof(shown));
			syslog(LOG_NOTICE, "UNKNOWN cli line (kept in the running-config): %s", shown);
		}
		store(s, text);
		stored = 1;
	} else if (matched < 0 && !replaying) {
		char shown[2 * MAX_LINE];
		redact(text, shown, sizeof(shown));
		syslog(LOG_NOTICE, "UNKNOWN cli line: %s", shown);
	}
	if ((in_config || s->depth) && (stored || matched < 0 || !(RULES[matched].flags & SHOW)))
		sv_push(&s->chunk, strcmp(text, CTRL_Z) ? text : "end");
	if (in_config && !s->depth) {
		for (int i = 0; i < s->chunk.n; i++)
			sv_push(&olt.journal, s->chunk.v[i]);
		sv_clear(&s->chunk);
	}
done:
	for (int i = 0; i < ntok; i++)
		free(copies[i]);
}

static void strip(const char *in, char *out, size_t cap)
{
	while (isspace((unsigned char)*in))
		in++;
	snprintf(out, cap, "%s", in);
	size_t n = strlen(out);
	while (n && isspace((unsigned char)out[n - 1]))
		out[--n] = 0;
}

/* one typed line -> output lines in @out */
static void feed(struct session *s, const char *line, struct strv *out)
{
	char text[MAX_LINE + 1];
	strip(line, text, sizeof(text));
	if (s->stage == ST_USERNAME) {
		set_str(&s->user, text);
		s->stage = ST_PASSWORD;
		return;
	}
	if (s->stage == ST_PASSWORD) {
		struct user *u = NULL;
		for (int i = 0; i < olt.nusers; i++)
			if (!strcmp(olt.users[i].name, s->user))
				u = &olt.users[i];
		int ok = u && !strcmp(u->password, text);
#ifdef HAVE_TACPLUS
		/* the management login lockout shared with ssh and the web */
		if (login_guard_locked(TACPLUS_CONF, s->user))
			ok = 0;
		else
			login_guard_result(TACPLUS_CONF, s->user, ok, "telnet", NULL);
#endif
		if (ok) {
			s->stage = ST_CLI;
			s->base = u->privilege >= 15 ? '#' : '>';
			syslog(LOG_INFO, "login %s", s->user);
			return;
		}
		syslog(LOG_NOTICE, "login refused for %s", s->user);
		s->closed = ++s->attempts >= MAX_LOGIN_ATTEMPTS;
		s->stage = ST_USERNAME;
		sv_push(out, "");
		return;
	}
	if (s->stage == ST_ENABLE_PASSWORD) {
		if (!strcmp(text, olt.enable_password))
			s->base = '#';
		s->stage = ST_CLI;
		return;
	}
	run(s, text, out);
}

static void session_reset(struct session *s, int fd)
{
	memset(s, 0, sizeof(*s));
	s->fd = fd;
	s->stage = ST_USERNAME;
	s->base = '>';
	s->active = time(NULL);
}

static void session_free(struct session *s)
{
	while (s->depth)
		pop(s);
	free(s->user);
	sv_clear(&s->chunk);
	free(s->chunk.v);
	free(s->rest);
	s->rest = NULL;
	s->asked_at = 0;
	if (s->fd >= 0)
		close(s->fd);
	s->fd = -1;
}

static void replay_startup(void)
{
	FILE *f = fopen(startup_path, "r");
	if (!f) {
		if (errno != ENOENT)
			syslog(LOG_ERR, "cannot read %s: %s", startup_path, strerror(errno));
		return;
	}
	struct session s;
	struct strv out = { 0 };
	char line[MAX_LINE + 2];
	int n = 0;
	session_reset(&s, -1);
	s.stage = ST_CLI;
	s.base = '#';
	replaying = 1;
	while (fgets(line, sizeof(line), f)) {
		line[strcspn(line, "\n")] = 0;
		feed(&s, line, &out);
		sv_clear(&out);
		n++;
	}
	replaying = 0;
	fclose(f);
	free(out.v);
	session_free(&s);
	syslog(LOG_INFO, "startup-config replayed: %d lines", n);
}

/* ---- telnet ---- */
#define IAC 255
#define DONT 254
#define DO 253
#define WONT 252
#define WILL 251
#define SB 250
#define SE 240

static int send_all(struct session *s, const void *data, size_t n)
{
	const char *p = data;
	while (n) {
		ssize_t w = send(s->fd, p, n, MSG_NOSIGNAL);
		if (w < 0) {
			if (errno == EINTR)
				continue;
			syslog(LOG_NOTICE, "telnet: send failed (%s): session closed", strerror(errno));
			s->closed = 1;
			return -1;
		}
		p += w;
		n -= w;
	}
	return 0;
}

static void reply(struct session *s, struct strv *out, const char *prompt_text)
{
	size_t cap = strlen(prompt_text) + 1;
	for (int i = 0; i < out->n; i++)
		cap += strlen(out->v[i]) + 2;
	char *buf = xrealloc(NULL, cap), *p = buf;
	for (int i = 0; i < out->n; i++)
		p += sprintf(p, "%s\r\n", out->v[i]);
	p += sprintf(p, "%s", prompt_text);
	send_all(s, buf, p - buf);
	free(buf);
}

static void telnet_open(struct session *s)
{
	static const unsigned char nego[] = { IAC, WILL, 1, IAC, WILL, 3 };
	static const char *const banner[] = { "************************************************",
					      "Welcome to ZXAN product C320 of ZTE Corporation",
					      "************************************************", "" };
	struct strv out = { 0 };
	struct timeval tv = { 5, 0 };
	setsockopt(s->fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
	send_all(s, nego, sizeof(nego));
	sv_push(&out, "");
	for (int i = 0; i < 4; i++)
		sv_push(&out, banner[i]);
	reply(s, &out, "Username:");
	sv_clear(&out);
	free(out.v);
}

/* the typed line's answer, or none yet: it waits for the ONU table (asked_at) */
static void line_answer(struct session *s)
{
	struct strv out = { 0 };
	char p[256];
	feed(s, s->line, &out);
	if (!s->asked_at) {
		prompt(s, p, sizeof(p));
		reply(s, &out, s->closed ? "" : p);
		s->len = 0;
	}
	sv_clear(&out);
	free(out.v);
}

static void line_done(struct session *s)
{
	s->line[s->len] = 0;
	send_all(s, "\r\n", 2);
	line_answer(s);
}

static void telnet_input(struct session *s, const unsigned char *data, size_t n)
{
	for (size_t i = 0; i < n && !s->closed; i++) {
		unsigned char b = data[i];
		if (s->iac == 'c') {
			s->iac = (b == DO || b == DONT || b == WILL || b == WONT) ? 'o' : 0;
			if (b == SB)
				s->sb = 1;
			else if (b == SE)
				s->sb = 0;
			else if (b != IAC || s->sb)
				continue;
		} else if (s->iac == 'o') {
			s->iac = 0;
			continue;
		} else if (b == IAC) {
			s->iac = 'c';
			continue;
		} else if (s->sb) {
			continue;
		}
		/* a plain byte (an escaped IAC included) */
		if ((b == 10 || b == 0) && s->last == 13) {
			s->last = b;
			continue;
		}
		s->last = b;
		if (b == 13 || b == 10 || b == 0x1a) {
			if (b == 0x1a) {
				s->line[0] = 0x1a;
				s->len = 1;
			}
			line_done(s);
			if (s->asked_at) {
				s->nrest = n - i - 1;
				s->rest = xrealloc(NULL, s->nrest + 1);
				memcpy(s->rest, data + i + 1, s->nrest);
				return;
			}
		} else if (b == 8 || b == 127) {
			if (s->len) {
				s->len--;
				send_all(s, "\b \b", 3);
			}
		} else if (b >= 32) {
			if (s->len < MAX_LINE - 1)
				s->line[s->len++] = b;
			if (!secret_input(s))
				send_all(s, &b, 1);
		}
	}
}

/* a read ended: the waiting line again, then what was typed after it */
static void session_resume(struct session *s)
{
	line_answer(s);
	if (s->asked_at)
		return;
	unsigned char *rest = s->rest;
	s->rest = NULL;
	telnet_input(s, rest, s->nrest);
	free(rest);
}

/* ---- SNMP v2c ---- */
enum { INTEGER = 0x02, OCTETS = 0x04, NUL = 0x05, OID = 0x06, IPADDR = 0x40, COUNTER32 = 0x41, GAUGE32 = 0x42,
       TIMETICKS = 0x43, COUNTER64 = 0x46, NO_SUCH_OBJECT = 0x80, NO_SUCH_INSTANCE = 0x81, END_OF_MIB = 0x82,
       ONUS_UNKNOWN = -1 /* no table was read yet: no wire tag, answered as genErr */, GEN_ERR = 5,
       PDU_GET = 0xA0, PDU_GETNEXT = 0xA1, PDU_RESPONSE = 0xA2, PDU_SET = 0xA3, PDU_GETBULK = 0xA5 };

struct oid { uint32_t a[MAX_ARCS]; int n; };
struct row { struct oid oid; int tag, raw_echo; long long ival; unsigned char *bytes; int blen; };
struct view { struct row *rows; int n; };

static int oid_cmp(const struct oid *x, const struct oid *y)
{
	for (int i = 0; i < x->n && i < y->n; i++)
		if (x->a[i] != y->a[i])
			return x->a[i] < y->a[i] ? -1 : 1;
	return x->n - y->n;
}

static void oid_parse(const char *text, struct oid *o)
{
	o->n = 0;
	for (const char *p = text; *p && o->n < MAX_ARCS;) {
		o->a[o->n++] = (uint32_t)strtoul(p, (char **)&p, 10);
		if (*p == '.')
			p++;
	}
}

static const char *const SUBTREES[] = {
	"1.3.6.1.2.1.1", "1.3.6.1.2.1.2.1.0", "1.3.6.1.2.1.2.2.1", "1.3.6.1.2.1.31.1.1.1",
	"1.3.6.1.4.1.3902.1082.10.1.2.4.1", "1.3.6.1.4.1.3902.1082.10.10.2.1.6.1.2",
	"1.3.6.1.4.1.3902.1082.500.10.2.3.3.1", "1.3.6.1.4.1.3902.1082.500.10.2.3.8.1",
	"1.3.6.1.4.1.3902.1082.500.10.2.3.10.1.2", "1.3.6.1.4.1.3902.1082.500.20.2.2.2.1.10",
	"1.3.6.1.4.1.3902.1012.3.28.1.1.3", "1.3.6.1.4.1.3902.1012.3.50.11.2.1.17",
	"1.3.6.1.4.1.3902.1012.3.50.12.1.1.14", "1.3.6.1.4.1.3902.1012.3.11.4.1.2",
};
enum { T_SYSTEM, T_IF_NUMBER, T_IF_ENTRY, T_IFX_ENTRY, T_CARD, T_CARD_TEMP, T_ONU_CFG, T_ONU_STATE, T_ONU_DISTANCE,
       T_ONU_RX, T_ONU_NAME_1012, T_ONU_TYPE_1012, T_ONU_TX_1012, T_ONU_DISTANCE_1012 };

static void add_row(struct view *v, int base, const uint32_t *index, int nindex, int tag, long long ival,
		    const void *bytes, int blen)
{
	v->rows = xrealloc(v->rows, (v->n + 1) * sizeof(*v->rows));
	struct row *r = &v->rows[v->n++];
	memset(r, 0, sizeof(*r));
	oid_parse(SUBTREES[base], &r->oid);
	if (base == T_IF_NUMBER)
		r->oid.n--; /* the scalar's ".0" is its index */
	for (int i = 0; i < nindex && r->oid.n < MAX_ARCS; i++)
		r->oid.a[r->oid.n++] = index[i];
	r->tag = tag;
	r->ival = ival;
	if (bytes) {
		r->bytes = xrealloc(NULL, blen);
		memcpy(r->bytes, bytes, blen);
		r->blen = blen;
	}
}

static void add_str(struct view *v, int base, const uint32_t *index, int nindex, const char *s)
{
	add_row(v, base, index, nindex, OCTETS, 0, s, (int)strlen(s));
}

static int row_cmp(const void *x, const void *y)
{
	return oid_cmp(&((const struct row *)x)->oid, &((const struct row *)y)->oid);
}

static uint32_t if_index(int slot, int port) { return 0x10000000u | (slot - 1) << 16 | (port - 1) << 8; }
static uint32_t pon_index_1082(const char *pon)
{
	int shelf, slot, port;
	pon_numbers(pon, &shelf, &slot, &port);
	return 1u << 28 | 1u << 24 | (uint32_t)shelf << 16 | (uint32_t)slot << 8 | (uint32_t)port;
}
static uint32_t pon_index_1012(const char *pon)
{
	int shelf, slot, port;
	pon_numbers(pon, &shelf, &slot, &port);
	return 0x10000000u | (uint32_t)slot << 16 | (uint32_t)port << 8;
}

static long long power_raw(double dbm) { return llrint((dbm + 30) / 0.002); }

static void build_view(struct view *v)
{
	double now = now_s();
	memset(v, 0, sizeof(*v));
	const char *sys[] = { olt.sys_descr, NULL, NULL, olt.sys_contact, olt.hostname, olt.sys_location };
	for (uint32_t col = 1; col <= 7; col++) {
		uint32_t idx[2] = { col, 0 };
		if (col == 2) {
			struct oid o;
			oid_parse(olt.sys_object_id, &o);
			add_row(v, T_SYSTEM, idx, 2, OID, 0, o.a, o.n * (int)sizeof(uint32_t));
		} else if (col == 3) {
			add_row(v, T_SYSTEM, idx, 2, TIMETICKS, (long long)((now - olt.boot_time) * 100) % 4294967296LL, NULL,
				0);
		} else if (col == 7) {
			add_row(v, T_SYSTEM, idx, 2, INTEGER, 78, NULL, 0);
		} else {
			add_str(v, T_SYSTEM, idx, 2, sys[col - 1]);
		}
	}
	struct port { uint32_t index; char name[64]; int type; long long speed, high; int up; } ports[64];
	int np = 0;
	struct strv pons = pon_ports();
	for (int i = 0; i < pons.n && np < 64; i++, np++) {
		int shelf, slot, port;
		pon_numbers(pons.v[i], &shelf, &slot, &port);
		ports[np] = (struct port){ if_index(slot, port), "", 250, 2488320000LL, 2488, 1 };
		snprintf(ports[np].name, sizeof(ports[np].name), "gpon_%s", pons.v[i]);
	}
	sv_clear(&pons);
	free(pons.v);
	for (int i = 0; i < olt.nuplinks && np < 64; i++) {
		const char *u = strchr(olt.uplinks[i].name, '_');
		int r = 0, slot = 0, port = 0;
		if (!u || sscanf(u + 1, "%d/%d/%d", &r, &slot, &port) != 3) {
			syslog(LOG_ERR, "uplink %s: not <kind>_<rack>/<slot>/<port>: not served", olt.uplinks[i].name);
			continue;
		}
		long long speed = olt.uplinks[i].speed_mbps * 1000000LL;
		ports[np] = (struct port){ if_index(slot, port), "", 6, speed < 4294967295LL ? speed : 4294967295LL,
					   olt.uplinks[i].speed_mbps, olt.uplinks[i].up };
		snprintf(ports[np++].name, sizeof(ports[0].name), "%s", olt.uplinks[i].name);
	}
	uint32_t zero = 0;
	add_row(v, T_IF_NUMBER, &zero, 1, INTEGER, np, NULL, 0);
	for (int i = 0; i < np; i++) {
		struct port *p = &ports[i];
		const struct { uint32_t col; int tag; long long val; } ifc[] = {
			{ 1, INTEGER, p->index }, { 3, INTEGER, p->type }, { 5, GAUGE32, p->speed }, { 7, INTEGER, 1 },
			{ 8, INTEGER, p->up ? 1 : 2 }, { 10, COUNTER32, 0 }, { 16, COUNTER32, 0 } };
		uint32_t idx[2] = { 2, p->index };
		add_str(v, T_IF_ENTRY, idx, 2, "");
		for (size_t k = 0; k < sizeof(ifc) / sizeof(ifc[0]); k++) {
			idx[0] = ifc[k].col;
			add_row(v, T_IF_ENTRY, idx, 2, ifc[k].tag, ifc[k].val, NULL, 0);
		}
		idx[0] = 1;
		add_str(v, T_IFX_ENTRY, idx, 2, p->name);
		idx[0] = 6;
		add_row(v, T_IFX_ENTRY, idx, 2, COUNTER64, 0, NULL, 0);
		idx[0] = 10;
		add_row(v, T_IFX_ENTRY, idx, 2, COUNTER64, 0, NULL, 0);
		idx[0] = 15;
		add_row(v, T_IFX_ENTRY, idx, 2, GAUGE32, p->high, NULL, 0);
	}
	for (int i = 0; i < olt.ncards; i++) {
		struct card *c = &olt.cards[i];
		uint32_t idx[4] = { 4, 1, 1, (uint32_t)c->slot };
		add_str(v, T_CARD, idx, 4, c->real_type);
		idx[0] = 9;
		add_row(v, T_CARD, idx, 4, INTEGER, c->cpu, NULL, 0);
		idx[0] = 11;
		add_row(v, T_CARD, idx, 4, INTEGER, c->mem, NULL, 0);
		add_row(v, T_CARD_TEMP, idx + 1, 3, INTEGER, c->temp, NULL, 0);
	}
	struct onu **list = onu_scratch();
	int n = configured(NULL, list);
	for (int i = 0; i < n; i++) {
		struct onu *o = list[i];
		uint32_t i82[4] = { 0, pon_index_1082(o->pon), (uint32_t)o->onu_id, 1 };
		uint32_t i12[3] = { pon_index_1012(o->pon), (uint32_t)o->onu_id, 1 };
		i82[0] = 2;
		add_str(v, T_ONU_CFG, i82, 3, o->name);
		i82[0] = 3;
		add_str(v, T_ONU_CFG, i82, 3, o->description);
		i82[0] = 18;
		add_str(v, T_ONU_CFG, i82, 3, o->sn);
		i82[0] = 4;
		add_row(v, T_ONU_STATE, i82, 3, INTEGER, ONU_STATUS[o->phase], NULL, 0);
		add_str(v, T_ONU_NAME_1012, i12, 2, o->name);
		add_str(v, T_ONU_TYPE_1012, i12, 2, o->type);
		if (o->phase != WORKING)
			continue;
		struct tm tm;
		time_t since = o->online_since;
		localtime_r(&since, &tm);
		unsigned char date[8] = { (unsigned char)((tm.tm_year + 1900) >> 8), (unsigned char)(tm.tm_year + 1900),
					  (unsigned char)(tm.tm_mon + 1), (unsigned char)tm.tm_mday, (unsigned char)tm.tm_hour,
					  (unsigned char)tm.tm_min, (unsigned char)tm.tm_sec, 0 };
		i82[0] = 5;
		add_row(v, T_ONU_STATE, i82, 3, OCTETS, 0, date, 8);
		add_row(v, T_ONU_DISTANCE, i82 + 1, 2, INTEGER, o->distance_m, NULL, 0);
		add_row(v, T_ONU_DISTANCE_1012, i12, 2, INTEGER, o->distance_m, NULL, 0);
		/* an unmeasured power (a virtual PON has no optics) has no row, never a made-up value */
		if (!isnan(o->olt_rx_dbm))
			add_row(v, T_ONU_RX, i82 + 1, 3, INTEGER, power_raw(o->olt_rx_dbm), NULL, 0);
		if (!isnan(o->onu_tx_dbm))
			add_row(v, T_ONU_TX_1012, i12, 3, INTEGER, power_raw(o->onu_tx_dbm), NULL, 0);
	}
	qsort(v->rows, v->n, sizeof(*v->rows), row_cmp);
}

static void view_free(struct view *v)
{
	for (int i = 0; i < v->n; i++)
		free(v->rows[i].bytes);
	free(v->rows);
}

static int served(const struct oid *o)
{
	for (size_t i = 0; i < sizeof(SUBTREES) / sizeof(SUBTREES[0]); i++) {
		struct oid s;
		oid_parse(SUBTREES[i], &s);
		int n = o->n < s.n ? o->n : s.n, same = 1;
		for (int k = 0; k < n && same; k++)
			same = o->a[k] == s.a[k];
		if (same)
			return 1;
	}
	return 0;
}

/* a growable byte buffer for the BER encoder */
struct buf { unsigned char *p; size_t n, cap; };

static void put(struct buf *b, const void *data, size_t n)
{
	if (!n)
		return;
	if (b->n + n > b->cap) {
		b->cap = (b->n + n) * 2 + 64;
		b->p = xrealloc(b->p, b->cap);
	}
	memcpy(b->p + b->n, data, n);
	b->n += n;
}

static void put_tlv(struct buf *b, int tag, const void *data, size_t n)
{
	unsigned char head[6];
	int h = 0;
	head[h++] = (unsigned char)tag;
	if (n < 0x80) {
		head[h++] = (unsigned char)n;
	} else {
		int bytes = 0;
		for (size_t t = n; t; t >>= 8)
			bytes++;
		head[h++] = (unsigned char)(0x80 | bytes);
		for (int i = bytes - 1; i >= 0; i--)
			head[h++] = (unsigned char)(n >> (8 * i));
	}
	put(b, head, h);
	put(b, data, n);
}

static int bit_length(unsigned long long v)
{
	int n = 0;
	for (; v; v >>= 1)
		n++;
	return n;
}

static void put_int(struct buf *b, int tag, long long v)
{
	int unsig = tag == COUNTER32 || tag == GAUGE32 || tag == TIMETICKS || tag == COUNTER64;
	int size = unsig ? bit_length((unsigned long long)v) / 8 + 1
			 : bit_length((unsigned long long)(v < 0 ? ~v : v)) / 8 + 1;
	unsigned char out[9];
	for (int i = 0; i < size; i++)
		out[i] = (unsigned char)(i >= size - 8 ? (unsigned long long)v >> (8 * (size - 1 - i)) : (v < 0 ? 0xff : 0));
	put_tlv(b, tag, out, size);
}

static void put_oid(struct buf *b, const struct oid *o)
{
	unsigned char out[MAX_ARCS * 5 + 1];
	size_t n = 0;
	out[n++] = (unsigned char)(o->a[0] * 40 + o->a[1]);
	for (int i = 2; i < o->n; i++) {
		unsigned char chunk[5];
		int k = 0;
		uint32_t arc = o->a[i];
		chunk[k++] = arc & 0x7f;
		for (arc >>= 7; arc; arc >>= 7)
			chunk[k++] = 0x80 | (arc & 0x7f);
		while (k)
			out[n++] = chunk[--k];
	}
	put_tlv(b, OID, out, n);
}

static void put_row(struct buf *b, const struct row *r)
{
	struct buf vb = { 0 };
	put_oid(&vb, &r->oid);
	if (r->tag == OCTETS || r->raw_echo)
		put_tlv(&vb, r->tag, r->bytes, r->blen);
	else if (r->tag == OID) {
		struct oid o = { .n = r->blen / (int)sizeof(uint32_t) };
		memcpy(o.a, r->bytes, r->blen);
		put_oid(&vb, &o);
	} else if (r->tag == INTEGER || r->tag == COUNTER32 || r->tag == GAUGE32 || r->tag == TIMETICKS ||
		   r->tag == COUNTER64)
		put_int(&vb, r->tag, r->ival);
	else
		put_tlv(&vb, r->tag, NULL, 0);
	put_tlv(b, 0x30, vb.p, vb.n);
	free(vb.p);
}

/* ---- SNMP: the request side ---- */
struct varbind { struct oid oid; int tag; const unsigned char *raw; size_t rawlen; };

static int dec_tlv(const unsigned char *b, size_t len, size_t pos, int *tag, size_t *s, size_t *e)
{
	if (pos + 2 > len)
		return -1;
	*tag = b[pos];
	size_t first = b[pos + 1], length = first;
	pos += 2;
	if (first & 0x80) {
		size_t count = first & 0x7f;
		if (count == 0 || count > 4 || pos + count > len)
			return -1;
		length = 0;
		for (size_t i = 0; i < count; i++)
			length = length << 8 | b[pos + i];
		pos += count;
	}
	if (length > len - pos)
		return -1;
	*s = pos;
	*e = pos + length;
	return 0;
}

static int expect(const unsigned char *b, size_t len, size_t pos, int tag, size_t *s, size_t *e)
{
	int got;
	return dec_tlv(b, len, pos, &got, s, e) || got != tag ? -1 : 0;
}

/* an integer of 1..9 bytes; the 9-byte ones that do not fit 64 bits are refused (logged) */
static int dec_int(const unsigned char *b, size_t s, size_t e, int is_signed, long long *out)
{
	if (s == e || e - s > 9)
		return -1;
	if (e - s == 9) {
		unsigned char pad = is_signed && (b[s + 1] & 0x80) ? 0xff : 0;
		if (b[s] != pad) {
			syslog(LOG_NOTICE, "snmp: a 9-byte integer beyond 64 bits: dropped");
			return -1;
		}
	}
	unsigned long long v = is_signed && (b[s] & 0x80) ? ~0ULL : 0;
	for (size_t i = s; i < e; i++)
		v = v << 8 | b[i];
	*out = (long long)v;
	return 0;
}

static int dec_oid(const unsigned char *b, size_t s, size_t e, struct oid *o)
{
	if (s == e || (b[e - 1] & 0x80))
		return -1;
	unsigned first = b[s], top = first / 40 < 2 ? first / 40 : 2;
	o->n = 2;
	o->a[0] = top;
	o->a[1] = first - 40 * top;
	unsigned long long arc = 0;
	for (size_t i = s + 1; i < e; i++) {
		arc = arc << 7 | (b[i] & 0x7f);
		if (arc > UINT32_MAX)
			return -1;
		if (!(b[i] & 0x80)) {
			if (o->n == MAX_ARCS)
				return -1;
			o->a[o->n++] = (uint32_t)arc;
			arc = 0;
		}
	}
	return 0;
}

/* the checks a value passes before it is answered, as the host model decodes it */
static int value_ok(const unsigned char *b, int tag, size_t s, size_t e)
{
	long long v;
	struct oid o;
	if (tag == INTEGER)
		return dec_int(b, s, e, 1, &v) == 0;
	if (tag == COUNTER32 || tag == GAUGE32 || tag == TIMETICKS || tag == COUNTER64)
		return dec_int(b, s, e, 0, &v) == 0;
	if (tag == OID)
		return dec_oid(b, s, e, &o) == 0;
	return 1;
}

struct request {
	long long version, request_id, f1, f2;
	const unsigned char *community;
	size_t community_len;
	int pdu;
	struct varbind *vb;
	int nvb;
};

static int parse_message(const unsigned char *b, size_t len, struct request *m)
{
	size_t s, e, vs, ve, cs, ce, ps, pe, rs, re, f1s, f1e, f2s, f2e, ls, le;
	memset(m, 0, sizeof(*m));
	if (expect(b, len, 0, 0x30, &s, &e) || expect(b, len, s, INTEGER, &vs, &ve) ||
	    expect(b, len, ve, OCTETS, &cs, &ce) || dec_tlv(b, len, ce, &m->pdu, &ps, &pe))
		return -1;
	if (m->pdu != PDU_GET && m->pdu != PDU_GETNEXT && m->pdu != PDU_SET && m->pdu != PDU_GETBULK &&
	    m->pdu != PDU_RESPONSE)
		return -1;
	if (expect(b, len, ps, INTEGER, &rs, &re) || expect(b, len, re, INTEGER, &f1s, &f1e) ||
	    expect(b, len, f1e, INTEGER, &f2s, &f2e) || expect(b, len, f2e, 0x30, &ls, &le))
		return -1;
	for (size_t pos = ls; pos < le;) {
		size_t bs, be, os, oe, xs, xe;
		int tag;
		m->vb = xrealloc(m->vb, (m->nvb + 1) * sizeof(*m->vb));
		struct varbind *v = &m->vb[m->nvb];
		if (expect(b, len, pos, 0x30, &bs, &be) || expect(b, len, bs, OID, &os, &oe) ||
		    dec_tlv(b, len, oe, &tag, &xs, &xe) || dec_oid(b, os, oe, &v->oid) || !value_ok(b, tag, xs, xe))
			return -1;
		v->tag = tag;
		v->raw = b + xs;
		v->rawlen = xe - xs;
		m->nvb++;
		pos = be;
	}
	if (dec_int(b, vs, ve, 1, &m->version) || dec_int(b, rs, re, 1, &m->request_id) ||
	    dec_int(b, f1s, f1e, 1, &m->f1) || dec_int(b, f2s, f2e, 1, &m->f2))
		return -1;
	m->community = b + cs;
	m->community_len = ce - cs;
	return m->pdu == PDU_RESPONSE ? -1 : 0;
}

/* ---- SNMP: the answer side ---- */
static const struct row *view_get(const struct view *v, const struct oid *o)
{
	int lo = 0, hi = v->n;
	while (lo < hi) {
		int mid = (lo + hi) / 2;
		if (oid_cmp(&v->rows[mid].oid, o) < 0)
			lo = mid + 1;
		else
			hi = mid;
	}
	return lo < v->n && !oid_cmp(&v->rows[lo].oid, o) ? &v->rows[lo] : NULL;
}

static const struct row *view_next(const struct view *v, const struct oid *o)
{
	int lo = 0, hi = v->n;
	while (lo < hi) {
		int mid = (lo + hi) / 2;
		if (oid_cmp(&v->rows[mid].oid, o) <= 0)
			lo = mid + 1;
		else
			hi = mid;
	}
	return lo < v->n ? &v->rows[lo] : NULL;
}

static void log_oid(const char *what, const struct oid *o)
{
	char text[MAX_ARCS * 11 + 1] = "";
	for (int i = 0; i < o->n; i++)
		snprintf(text + strlen(text), sizeof(text) - strlen(text), "%s%u", i ? "." : "", o->a[i]);
	syslog(LOG_NOTICE, "UNKNOWN snmp %s %s", what, text);
}

/* does the answer to @o depend on the ONU table? @r: the row found without it */
static int asks_onus(int pdu, const struct oid *o, const struct row *r)
{
	for (int t = T_ONU_CFG; t <= T_ONU_DISTANCE_1012; t++) {
		struct oid root, top = *o;
		oid_parse(SUBTREES[t], &root);
		if (top.n > root.n)
			top.n = root.n;
		if (!oid_cmp(&top, &root) ||
		    (pdu != PDU_GET && oid_cmp(o, &root) < 0 && (!r || oid_cmp(&root, &r->oid) < 0)))
			return 1;
	}
	return 0;
}

static struct row answer_one(const struct view *v, int pdu, const struct oid *o)
{
	struct row out = { .oid = *o };
	const struct row *r = pdu == PDU_GET ? view_get(v, o) : view_next(v, o);
	if (!onus_known && asks_onus(pdu, o, r)) {
		out.tag = ONUS_UNKNOWN;
		return out;
	}
	if (pdu == PDU_GET) {
		if (r)
			return *r;
		out.tag = served(o) ? NO_SUCH_INSTANCE : NO_SUCH_OBJECT;
		log_oid("get", o);
		return out;
	}
	if (!served(o))
		log_oid("getnext", o);
	if (r)
		return *r;
	out.tag = END_OF_MIB;
	return out;
}

static struct row vb_echo(const struct request *m, int i)
{
	return (struct row){ .oid = m->vb[i].oid, .tag = m->vb[i].tag, .bytes = (unsigned char *)m->vb[i].raw,
			     .blen = (int)m->vb[i].rawlen, .raw_echo = 1 };
}

/* one datagram -> its response in @resp (empty: none); -1 when it does not parse */
static int snmp_handle(const struct view *v, const unsigned char *b, size_t len, struct buf *resp)
{
	struct request m;
	resp->n = 0;
	if (parse_message(b, len, &m)) {
		free(m.vb);
		return -1;
	}
	if (m.version != 1) {
		syslog(LOG_NOTICE, "UNKNOWN snmp version %lld: not answered", m.version);
		free(m.vb);
		return 0;
	}
	struct row *ans = NULL;
	int nans = 0, failed = 0; /* the index of the varbind answered with genErr */
#define ANSWER(x) do { ans = xrealloc(ans, (nans + 1) * sizeof(*ans)); ans[nans++] = (x); } while (0)
	if (m.pdu == PDU_SET) {
		for (int i = 0; i < m.nvb; i++) {
			log_oid("set", &m.vb[i].oid);
			ANSWER(vb_echo(&m, i));
		}
	} else if (m.pdu == PDU_GETBULK) {
		long long non_rep = m.f1 < m.nvb ? m.f1 : m.nvb, reps = m.f2 < MAX_REPETITIONS ? m.f2 : MAX_REPETITIONS;
		if (non_rep < 0)
			non_rep = 0;
		for (int i = 0; i < non_rep && !failed; i++) {
			ANSWER(answer_one(v, PDU_GETNEXT, &m.vb[i].oid));
			failed = ans[i].tag == ONUS_UNKNOWN ? i + 1 : 0;
		}
		int ncur = m.nvb - (int)non_rep;
		struct oid *cur = xrealloc(NULL, (ncur + 1) * sizeof(*cur));
		for (int i = 0; i < ncur; i++)
			cur[i] = m.vb[non_rep + i].oid;
		for (long long round = 0; round < reps && ncur && !failed; round++) {
			int all_end = 1;
			for (int i = 0; i < ncur; i++) {
				struct row r = answer_one(v, PDU_GETNEXT, &cur[i]);
				if (r.tag == ONUS_UNKNOWN) {
					/* what is known is a valid shorter answer; the next request gets the error */
					if (nans == non_rep)
						failed = (int)non_rep + i + 1;
					all_end = 1;
					break;
				}
				ANSWER(r);
				cur[i] = r.oid;
				all_end &= r.tag == END_OF_MIB;
			}
			if (all_end)
				break;
		}
		free(cur);
	} else {
		for (int i = 0; i < m.nvb && !failed; i++) {
			ANSWER(answer_one(v, m.pdu, &m.vb[i].oid));
			failed = ans[i].tag == ONUS_UNKNOWN ? i + 1 : 0;
		}
	}
	if (failed) {	/* RFC 3416: the request's own varbinds, with the error and its index */
		nans = 0;
		for (int i = 0; i < m.nvb; i++)
			ANSWER(vb_echo(&m, i));
	}
#undef ANSWER
	struct buf list = { 0 }, pdu = { 0 }, msg = { 0 };
	for (int i = 0; i < nans; i++)
		put_row(&list, &ans[i]);
	put_int(&pdu, INTEGER, m.request_id);
	put_int(&pdu, INTEGER, failed ? GEN_ERR : 0);
	put_int(&pdu, INTEGER, failed);
	put_tlv(&pdu, 0x30, list.p, list.n);
	put_int(&msg, INTEGER, m.version);
	put_tlv(&msg, OCTETS, m.community, m.community_len);
	put_tlv(&msg, PDU_RESPONSE, pdu.p, pdu.n);
	put_tlv(resp, 0x30, msg.p, msg.n);
	free(list.p); free(pdu.p); free(msg.p); free(ans); free(m.vb);
	return 0;
}

static void snmp_input(int fd)
{
	unsigned char b[65536];
	struct sockaddr_storage peer;
	socklen_t plen = sizeof(peer);
	ssize_t n = recvfrom(fd, b, sizeof(b), 0, (struct sockaddr *)&peer, &plen);
	if (n < 0) {
		if (errno != EINTR && errno != EAGAIN)
			syslog(LOG_ERR, "snmp: recvfrom: %s", strerror(errno));
		return;
	}
	if (!onus_fresh(mono_s()))
		onus_read_start();	/* for the next request: this one is answered from the last table */
	struct view v;
	struct buf resp = { 0 };
	build_view(&v);
	if (snmp_handle(&v, b, (size_t)n, &resp))
		syslog(LOG_NOTICE, "snmp: a datagram of %zd bytes that does not parse: dropped", n);
	else if (resp.n && sendto(fd, resp.p, resp.n, 0, (struct sockaddr *)&peer, plen) < 0)
		syslog(LOG_ERR, "snmp: sendto (%zu bytes): %s", resp.n, strerror(errno));
	free(resp.p);
	view_free(&v);
}

/* ---- the server ---- */
static volatile sig_atomic_t stopping;
static void on_signal(int sig) { (void)sig; stopping = 1; }

/* one IPv4 or IPv6 address; FREEBIND: an IPv6 address still in DAD binds now and serves once it is valid */
static int bound_socket(const char *ip, int port, int type)
{
	struct addrinfo hints = { .ai_flags = AI_NUMERICHOST | AI_NUMERICSERV, .ai_socktype = type }, *ai;
	char service[8];
	snprintf(service, sizeof(service), "%d", port);
	if (getaddrinfo(ip, service, &hints, &ai))
		die("smartoltd: --bind %s is not an IPv4 or IPv6 address", ip);
	int v6 = ai->ai_family == AF_INET6;
	if (v6 ? IN6_IS_ADDR_UNSPECIFIED(&((struct sockaddr_in6 *)ai->ai_addr)->sin6_addr)
	       : ((struct sockaddr_in *)ai->ai_addr)->sin_addr.s_addr == htonl(INADDR_ANY))
		die("smartoltd: --bind %s listens on every interface; give the one address SmartOLT reaches", ip);
	int fd = socket(ai->ai_family, type | SOCK_CLOEXEC, 0), one = 1;
	if (fd < 0 || setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)) ||
	    (v6 && (setsockopt(fd, IPPROTO_IPV6, IPV6_V6ONLY, &one, sizeof(one)) ||
		    setsockopt(fd, IPPROTO_IPV6, IPV6_FREEBIND, &one, sizeof(one)))) ||
	    bind(fd, ai->ai_addr, ai->ai_addrlen) || (type == SOCK_STREAM && listen(fd, 8)))
		die("smartoltd: %s port %s:%d: %s", type == SOCK_STREAM ? "telnet" : "snmp", ip, port, strerror(errno));
	freeaddrinfo(ai);
	return fd;
}

static void accept_session(int lfd, struct session *sessions)
{
	int fd = accept4(lfd, NULL, NULL, SOCK_CLOEXEC), slot = -1;
	for (int i = 0; i < MAX_SESSIONS && fd >= 0 && slot < 0; i++)
		if (sessions[i].fd < 0)
			slot = i;
	if (fd < 0) {
		syslog(LOG_ERR, "telnet: accept: %s", strerror(errno));
	} else if (slot < 0) {
		syslog(LOG_NOTICE, "telnet: %d sessions open: a new one is refused", MAX_SESSIONS);
		close(fd);
	} else {
		session_reset(&sessions[slot], fd);
		telnet_open(&sessions[slot]);
	}
}

static void usage(void)
{
	die("usage: smartoltd --bind IP [--bind IP6 ...] --identity FILE --state DIR [--telnet-port 2333] [--snmp-port 2161]\n"
	    "                 [--onus-cmd 'ubus call olt onus'] [--olt-call 'ubus call olt'] [--onus-cache 2] [--foreground]");
}

int main(int argc, char **argv)
{
	const char *bind_ip[MAX_BINDS], *identity = NULL, *state = NULL;
	int nbind = 0;
	int telnet_port = 2333, snmp_port = 2161, foreground = 0;
	for (int i = 1; i < argc; i++) {
		const char *k = argv[i];
		if (!strcmp(k, "--foreground")) {
			foreground = 1;
			continue;
		}
		if (i + 1 >= argc)
			usage();
		const char *v = argv[++i];
		if (!strcmp(k, "--bind")) {
			if (nbind == MAX_BINDS)
				die("smartoltd: more than %d --bind", MAX_BINDS);
			bind_ip[nbind++] = v;
		}
		else if (!strcmp(k, "--identity")) identity = v;
		else if (!strcmp(k, "--state")) state = v;
		else if (!strcmp(k, "--onus-cmd")) onus_cmd = v;
		else if (!strcmp(k, "--olt-call")) olt_call = v;
		else if (!strcmp(k, "--onus-cache")) onus_cache_s = atoi(v);
		else if (!strcmp(k, "--telnet-port")) telnet_port = atoi(v);
		else if (!strcmp(k, "--snmp-port")) snmp_port = atoi(v);
		else usage();
	}
	if (!nbind || !identity || !state)
		usage();
	openlog("smartoltd", LOG_PID | (foreground ? LOG_PERROR : 0), LOG_DAEMON);
	static char path[4096];
	snprintf(path, sizeof(path), "%s/startup-config", state);
	startup_path = path;
	load_identity(identity);
	replay_startup();
	struct sigaction sa = { .sa_handler = on_signal };
	sigaction(SIGTERM, &sa, NULL);
	sigaction(SIGINT, &sa, NULL);
	signal(SIGPIPE, SIG_IGN);
	int lfd[MAX_BINDS], ufd[MAX_BINDS];
	for (int b = 0; b < nbind; b++) {
		lfd[b] = bound_socket(bind_ip[b], telnet_port, SOCK_STREAM);
		ufd[b] = bound_socket(bind_ip[b], snmp_port, SOCK_DGRAM);
		syslog(LOG_INFO, "listening: telnet and snmp on %s ports %d/%d, ONUs from: %s", bind_ip[b], telnet_port,
		       snmp_port, onus_cmd);
	}
	static struct session sessions[MAX_SESSIONS];
	for (int i = 0; i < MAX_SESSIONS; i++)
		sessions[i].fd = -1;
	onus_read_start();
	while (!stopping) {
		struct pollfd fds[MAX_SESSIONS + 2 * MAX_BINDS + 1];
		int map[MAX_SESSIONS + 2 * MAX_BINDS], n = 0;
		for (int b = 0; b < nbind; b++) {
			fds[n++] = (struct pollfd){ lfd[b], POLLIN, 0 };
			fds[n++] = (struct pollfd){ ufd[b], POLLIN, 0 };
		}
		int first = n;
		for (int i = 0; i < MAX_SESSIONS; i++)
			if (sessions[i].fd >= 0) {
				fds[n] = (struct pollfd){ sessions[i].fd, sessions[i].asked_at ? 0 : POLLIN, 0 };
				map[n++] = i;
			}
		/* a negative fd is ignored; its output closed, the command's exit follows within milliseconds */
		fds[n] = (struct pollfd){ onus_read.fd, POLLIN, 0 };
		if (poll(fds, n + 1, onus_read.pid && onus_read.fd < 0 ? 10 : 1000) < 0) {
			if (errno == EINTR)
				continue;
			die("smartoltd: poll: %s", strerror(errno));
		}
		int read_ended = onus_read_step(fds[n].revents);
		for (int b = 0; b < nbind; b++) {
			if (fds[2 * b].revents & POLLIN)
				accept_session(lfd[b], sessions);
			if (fds[2 * b + 1].revents & POLLIN)
				snmp_input(ufd[b]);
		}
		time_t now = time(NULL);
		for (int k = first; k < n; k++) {
			struct session *s = &sessions[map[k]];
			if (s->asked_at) {
				if (fds[k].revents & (POLLHUP | POLLERR))
					s->closed = 1;
				else if (read_ended)
					session_resume(s);
			} else if (fds[k].revents & (POLLIN | POLLHUP | POLLERR)) {
				unsigned char b[4096];
				ssize_t got = recv(s->fd, b, sizeof(b), 0);
				if (got <= 0) {
					if (got < 0 && errno == EINTR)
						continue;
					s->closed = 1;
				} else {
					s->active = now;
					telnet_input(s, b, (size_t)got);
				}
			} else if (now - s->active > IDLE_TIMEOUT_S) {
				syslog(LOG_INFO, "telnet: idle for %d s: closed", IDLE_TIMEOUT_S);
				s->closed = 1;
			}
			if (s->closed)
				session_free(s);
		}
	}
	if (onus_read.pid && !onus_read.killed)
		onus_read_kill("stopping");
	syslog(LOG_INFO, "stopping");
	return 0;
}
