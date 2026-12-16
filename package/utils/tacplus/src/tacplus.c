// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CORE */
/* TACACS+ client (RFC 8907): login authentication (PAP or ASCII), authorization of a session,
 * session accounting; one TCP connection per request and server. */
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <syslog.h>
#include <time.h>
#include <unistd.h>

#include <libubox/md5.h>

#include "tacplus.h"

#define HDR_LEN 12
#define MAJOR 0xc0
#define MINOR_PAP 0x01		/* PAP needs minor version 1 (RFC 8907 5.4.2) */
#define TYPE_AUTHEN 0x01
#define TYPE_AUTHOR 0x02
#define TYPE_ACCT 0x03
#define FLAG_UNENCRYPTED 0x01
#define BODY_MAX 4096
#define MAX_SERVERS 8
#define MAX_ROUNDS 4		/* ASCII prompts answered before giving up */

enum { ACTION_LOGIN = 1, AUTHEN_ASCII = 1, AUTHEN_PAP = 2, SERVICE_LOGIN = 1, METH_TACACSPLUS = 6 };
enum { AUTHOR_PASS_ADD = 1, AUTHOR_PASS_REPL = 2, AUTHOR_FAIL = 0x10 };
enum { ACCT_START = 0x02, ACCT_STOP = 0x04, ACCT_SUCCESS = 1 };
enum { ST_PASS = 1, ST_FAIL = 2, ST_GETDATA = 3, ST_GETUSER = 4, ST_GETPASS = 5, ST_RESTART = 6, ST_ERROR = 7,
       ST_FOLLOW = 0x21 };
enum { MODE_LOCAL, MODE_TACPLUS, MODE_TACPLUS_LOCAL };

struct server {
	char host[64];
	char port[8];
	char secret[128];
};

struct config {
	int mode;
	int pap;
	int timeout_ms;
	int authorization;
	int accounting;
	int servers;
	struct server server[MAX_SERVERS];
};

struct session {
	int fd;
	uint32_t id;
	uint8_t seq;
	uint8_t version;
	const char *secret;
	int64_t deadline;
};

struct reply {
	int status;
	char msg[256];
};

static int64_t now_ms(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void put16(uint8_t *p, unsigned v)
{
	p[0] = v >> 8;
	p[1] = v;
}

static void put32(uint8_t *p, uint32_t v)
{
	put16(p, v >> 16);
	put16(p + 2, v & 0xffff);
}

static uint32_t get32(const uint8_t *p)
{
	return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

/* -1 on a bad file, else 0 (no file: mode local) */
static int read_config(const char *path, struct config *c)
{
	char line[256], key[32], a[128], b[128], s[128];
	int n, bad = 0;
	FILE *f;

	memset(c, 0, sizeof(*c));
	c->timeout_ms = 5000;
	f = fopen(path, "r");
	if (!f) {
		if (errno == ENOENT)
			return 0;
		syslog(LOG_AUTH | LOG_ERR, "tacplus: %s: %m", path);
		return -1;
	}
	while (fgets(line, sizeof(line), f)) {
		n = sscanf(line, "%31s %127s %127s %127s", key, a, b, s);
		if (n <= 0 || key[0] == '#')
			continue;
		if (!strcmp(key, "mode") && n == 2 && !strcmp(a, "tacplus"))
			c->mode = MODE_TACPLUS;
		else if (!strcmp(key, "mode") && n == 2 && !strcmp(a, "tacplus-local"))
			c->mode = MODE_TACPLUS_LOCAL;
		else if (!strcmp(key, "mode") && n == 2 && !strcmp(a, "local"))
			c->mode = MODE_LOCAL;
		else if (!strcmp(key, "authen_type") && n == 2 && (!strcmp(a, "pap") || !strcmp(a, "ascii")))
			c->pap = !strcmp(a, "pap");
		else if (!strcmp(key, "timeout") && n == 2 && atoi(a) > 0 && atoi(a) <= 60)
			c->timeout_ms = atoi(a) * 1000;
		else if (!strcmp(key, "authorization") && n == 2 && (!strcmp(a, "0") || !strcmp(a, "1")))
			c->authorization = a[0] == '1';
		else if (!strcmp(key, "accounting") && n == 2 && (!strcmp(a, "0") || !strcmp(a, "1")))
			c->accounting = a[0] == '1';
		else if ((!strcmp(key, "login_retry") || !strcmp(key, "lockout")) && n == 2)
			;	/* the login guard's lines (login_guard.c) */
		else if (!strcmp(key, "server") && n == 4 && c->servers < MAX_SERVERS && strlen(a) < sizeof(c->server[0].host)
			 && strlen(b) < sizeof(c->server[0].port)) {
			strcpy(c->server[c->servers].host, a);
			strcpy(c->server[c->servers].port, b);
			strcpy(c->server[c->servers].secret, s);
			c->servers++;
		} else {
			syslog(LOG_AUTH | LOG_ERR, "tacplus: %s: bad line: %s", path, line);
			bad = 1;
		}
	}
	fclose(f);
	if (bad || (c->mode != MODE_LOCAL && !c->servers)) {
		if (!bad)
			syslog(LOG_AUTH | LOG_ERR, "tacplus: %s: a TACACS+ mode with no server", path);
		return -1;
	}
	return 0;
}

/* RFC 8907 4.5: the body XORed with MD5(session_id, key, version, seq_no[, previous pad]) */
static void obfuscate(uint8_t *body, size_t len, const uint8_t *hdr, const char *secret)
{
	uint8_t pad[16];
	md5_ctx_t ctx;
	size_t i;

	for (i = 0; i < len; i++) {
		if (i % 16 == 0) {
			md5_begin(&ctx);
			md5_hash(hdr + 4, 4, &ctx);
			md5_hash(secret, strlen(secret), &ctx);
			md5_hash(hdr, 1, &ctx);
			md5_hash(hdr + 2, 1, &ctx);
			if (i)
				md5_hash(pad, sizeof(pad), &ctx);
			md5_end(pad, &ctx);
		}
		body[i] ^= pad[i % 16];
	}
}

/* waits until @fd is ready for @events before the session deadline; -1 on timeout or error */
static int wait_fd(struct session *s, short events)
{
	struct pollfd p = { .fd = s->fd, .events = events };
	int64_t left = s->deadline - now_ms();
	int r;

	do
		r = left > 0 ? poll(&p, 1, (int)left) : 0;
	while (r < 0 && errno == EINTR && (left = s->deadline - now_ms()) > 0);
	return r == 1 ? 0 : -1;
}

static int io_all(struct session *s, uint8_t *buf, size_t len, int out)
{
	ssize_t n;

	while (len) {
		if (wait_fd(s, out ? POLLOUT : POLLIN))
			return -1;
		n = out ? send(s->fd, buf, len, MSG_NOSIGNAL) : recv(s->fd, buf, len, 0);
		if (n < 0 && (errno == EINTR || errno == EAGAIN))
			continue;
		if (n <= 0)
			return -1;
		buf += n;
		len -= n;
	}
	return 0;
}

static int connect_server(struct session *s, const struct server *srv)
{
	struct addrinfo hints = { .ai_socktype = SOCK_STREAM }, *ai, *it;
	int err = 0, r;
	socklen_t len = sizeof(err);

	r = getaddrinfo(srv->host, srv->port, &hints, &ai);
	if (r) {
		syslog(LOG_AUTH | LOG_ERR, "tacplus: %s: %s", srv->host, gai_strerror(r));
		return -1;
	}
	for (it = ai; it; it = it->ai_next) {
		s->fd = socket(it->ai_family, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
		if (s->fd < 0)
			continue;
		if (!connect(s->fd, it->ai_addr, it->ai_addrlen) ||
		    (errno == EINPROGRESS && !wait_fd(s, POLLOUT) &&
		     !getsockopt(s->fd, SOL_SOCKET, SO_ERROR, &err, &len) && !err))
			break;
		close(s->fd);
		s->fd = -1;
	}
	freeaddrinfo(ai);
	if (s->fd < 0)
		syslog(LOG_AUTH | LOG_WARNING, "tacplus: %s port %s: no connection", srv->host, srv->port);
	return s->fd < 0 ? -1 : 0;
}

/* sends one packet of @type, reads the server's reply body into @in (BODY_MAX); its length, -1 on any transport
 * or header fault */
static ssize_t transact(struct session *s, uint8_t type, uint8_t *body, size_t len, uint8_t *in)
{
	uint8_t hdr[HDR_LEN];
	size_t rlen;

	s->seq++;
	hdr[0] = s->version;
	hdr[1] = type;
	hdr[2] = s->seq;
	hdr[3] = 0;
	put32(hdr + 4, s->id);
	put32(hdr + 8, len);
	obfuscate(body, len, hdr, s->secret);
	if (io_all(s, hdr, HDR_LEN, 1) || io_all(s, body, len, 1) || io_all(s, hdr, HDR_LEN, 0))
		return -1;
	s->seq++;
	rlen = get32(hdr + 8);
	if ((hdr[0] & 0xf0) != MAJOR || hdr[1] != type || hdr[2] != s->seq || get32(hdr + 4) != s->id ||
	    (hdr[3] & FLAG_UNENCRYPTED) || rlen < 5 || rlen > BODY_MAX) {
		syslog(LOG_AUTH | LOG_ERR, "tacplus: malformed reply header (type %u seq %u flags %#x length %zu)",
		       hdr[1], hdr[2], hdr[3], rlen);
		return -1;
	}
	if (io_all(s, in, rlen, 0))
		return -1;
	obfuscate(in, rlen, hdr, s->secret);
	return rlen;
}

static void copy_msg(struct reply *rep, const uint8_t *p, size_t n)
{
	if (n >= sizeof(rep->msg))
		n = sizeof(rep->msg) - 1;
	memcpy(rep->msg, p, n);
	rep->msg[n] = 0;
}

static int lengths_disagree(void)
{
	syslog(LOG_AUTH | LOG_ERR, "tacplus: reply lengths disagree (wrong secret?)");
	return -1;
}

/* one authentication packet and its reply; -1 on any transport or protocol fault */
static int exchange(struct session *s, uint8_t *body, size_t len, struct reply *rep)
{
	uint8_t in[BODY_MAX];
	ssize_t rlen = transact(s, TYPE_AUTHEN, body, len, in);
	size_t msg_len, data_len;

	if (rlen < 0)
		return -1;
	if (rlen < 6)
		return lengths_disagree();
	msg_len = (size_t)in[2] << 8 | in[3];
	data_len = (size_t)in[4] << 8 | in[5];
	if (6 + msg_len + data_len != (size_t)rlen)
		return lengths_disagree();
	rep->status = in[0];
	copy_msg(rep, in + 6, msg_len);
	return 0;
}

static size_t put_field(uint8_t *p, const char *v)
{
	size_t n = strlen(v);

	memcpy(p, v, n);
	return n;
}

static int start(struct session *s, int pap, const char *user, const char *password, const char *port,
		 const char *remote, struct reply *rep)
{
	const char *data = pap ? password : "";
	uint8_t body[8 + 4 * 255];
	size_t n = 8;

	body[0] = ACTION_LOGIN;
	body[1] = 1;		/* privilege level: user */
	body[2] = pap ? AUTHEN_PAP : AUTHEN_ASCII;
	body[3] = SERVICE_LOGIN;
	body[4] = strlen(user);
	body[5] = strlen(port);
	body[6] = strlen(remote);
	body[7] = strlen(data);
	n += put_field(body + n, user);
	n += put_field(body + n, port);
	n += put_field(body + n, remote);
	n += put_field(body + n, data);
	return exchange(s, body, n, rep);
}

static int cont(struct session *s, const char *answer, struct reply *rep)
{
	uint8_t body[5 + 255];
	size_t n = strlen(answer);

	put16(body, n);		/* user_msg */
	put16(body + 2, 0);	/* data */
	body[4] = 0;
	memcpy(body + 5, answer, n);
	return exchange(s, body, 5 + n, rep);
}

static int open_session(struct session *s, const struct config *c, const struct server *srv, uint8_t version)
{
	memset(s, 0, sizeof(*s));
	s->fd = -1;
	s->version = version;
	s->secret = srv->secret;
	s->deadline = now_ms() + c->timeout_ms;
	if (getrandom(&s->id, sizeof(s->id), 0) != sizeof(s->id)) {
		syslog(LOG_AUTH | LOG_ERR, "tacplus: getrandom: %m");
		return -1;
	}
	return connect_server(s, srv);
}

/* TACPLUS_PASS / TACPLUS_FAIL from the server's word, -1 when this server gave none */
static int ask_server(const struct config *c, const struct server *srv, const char *user, const char *password,
		      const char *port, const char *remote)
{
	struct session s;
	struct reply rep;
	int round, r;

	if (open_session(&s, c, srv, MAJOR | (c->pap ? MINOR_PAP : 0)))
		return -1;
	r = start(&s, c->pap, user, password, port, remote, &rep);
	for (round = 0; !r && round < MAX_ROUNDS; round++) {
		if (rep.status == ST_GETUSER && !c->pap)
			r = cont(&s, user, &rep);
		else if (rep.status == ST_GETPASS && !c->pap)
			r = cont(&s, password, &rep);
		else
			break;
	}
	close(s.fd);
	if (r) {
		syslog(LOG_AUTH | LOG_WARNING, "tacplus: %s: no valid answer for '%s'", srv->host, user);
		return -1;
	}
	if (rep.status == ST_PASS || rep.status == ST_FAIL) {
		syslog(LOG_AUTH | LOG_NOTICE, "tacplus: %s: '%s' %s%s%s", srv->host, user,
		       rep.status == ST_PASS ? "accepted" : "refused", rep.msg[0] ? ": " : "", rep.msg);
		return rep.status == ST_PASS ? TACPLUS_PASS : TACPLUS_FAIL;
	}
	syslog(LOG_AUTH | LOG_WARNING, "tacplus: %s: status %d for '%s'%s%s", srv->host, rep.status, user,
	       rep.msg[0] ? ": " : "", rep.msg);
	return -1;
}

enum tacplus_verdict tacplus_login(const char *conf, const char *user, const char *password, const char *port,
				   const char *remote)
{
	struct config c;
	int i, r;

	if (read_config(conf, &c))
		return TACPLUS_FAIL;	/* a broken AAA setup must not fall open to the local password */
	if (login_guard_locked(conf, user))
		return TACPLUS_FAIL;
	if (c.mode == MODE_LOCAL)
		return TACPLUS_LOCAL;
	if (!remote)
		remote = "";
	if (strlen(user) > 255 || strlen(password) > 255 || strlen(port) > 255 || strlen(remote) > 255) {
		syslog(LOG_AUTH | LOG_WARNING, "tacplus: a login field over 255 bytes, refused");
		return TACPLUS_FAIL;
	}
	for (i = 0; i < c.servers; i++) {
		r = ask_server(&c, &c.server[i], user, password, port, remote);
		if (r >= 0)
			return r;
	}
	syslog(LOG_AUTH | LOG_ERR, "tacplus: no server answered for '%s'%s", user,
	       c.mode == MODE_TACPLUS_LOCAL ? ", local password" : "");
	return c.mode == MODE_TACPLUS_LOCAL ? TACPLUS_LOCAL : TACPLUS_FAIL;
}

/* the fields after the first byte(s) of an authorization or accounting request (RFC 8907 6.1, 7.1) -> the body's
 * length, 0 when a field or the whole does not fit */
static size_t put_request(uint8_t *body, size_t n, int pap, const char *user, const char *port, const char *remote,
			  const char *const *args, int nargs)
{
	const char *field[] = { user, port, remote };
	size_t len, i;

	if (n + 8 + nargs > BODY_MAX)
		return 0;
	body[n++] = METH_TACACSPLUS;
	body[n++] = 1;		/* privilege level: user */
	body[n++] = pap ? AUTHEN_PAP : AUTHEN_ASCII;
	body[n++] = SERVICE_LOGIN;
	for (i = 0; i < 3; i++)
		body[n + i] = strlen(field[i]);
	body[n + 3] = nargs;
	n += 4;
	for (i = 0; i < (size_t)nargs; i++) {
		len = strlen(args[i]);
		if (len > 255)
			return 0;
		body[n++] = len;
	}
	for (i = 0; i < 3 + (size_t)nargs; i++) {
		const char *v = i < 3 ? field[i] : args[i - 3];

		len = strlen(v);
		if (len > 255 || n + len > BODY_MAX)
			return 0;
		n += put_field(body + n, v);
	}
	return n;
}

/* one authorization request to one server: TACPLUS_PASS / TACPLUS_FAIL from its word, -1 when it gave none */
static int author_server(const struct config *c, const struct server *srv, const char *user, const char *port,
			 const char *remote, const char *const *args, int nargs)
{
	uint8_t body[BODY_MAX], in[BODY_MAX];
	size_t len = put_request(body, 0, c->pap, user, port, remote, args, nargs), need;
	struct session s;
	struct reply rep;
	ssize_t rlen;
	int i;

	if (!len || open_session(&s, c, srv, MAJOR))
		return -1;
	rlen = transact(&s, TYPE_AUTHOR, body, len, in);
	close(s.fd);
	if (rlen < 0)
		return -1;
	if (rlen < 6 || (size_t)rlen < 6 + (size_t)in[1])
		return lengths_disagree();
	need = 6 + in[1] + ((size_t)in[2] << 8 | in[3]) + ((size_t)in[4] << 8 | in[5]);
	for (i = 0; i < in[1]; i++)
		need += in[6 + i];
	if (need != (size_t)rlen)
		return lengths_disagree();
	copy_msg(&rep, in + 6 + in[1], (size_t)in[2] << 8 | in[3]);
	if (in[0] == AUTHOR_PASS_ADD || in[0] == AUTHOR_PASS_REPL || in[0] == AUTHOR_FAIL) {
		syslog(LOG_AUTH | LOG_NOTICE, "tacplus: %s: '%s' %s a session%s%s", srv->host, user,
		       in[0] == AUTHOR_FAIL ? "not authorized for" : "authorized for", rep.msg[0] ? ": " : "", rep.msg);
		return in[0] == AUTHOR_FAIL ? TACPLUS_FAIL : TACPLUS_PASS;
	}
	syslog(LOG_AUTH | LOG_WARNING, "tacplus: %s: authorization status %d for '%s'%s%s", srv->host, in[0], user,
	       rep.msg[0] ? ": " : "", rep.msg);
	return -1;
}

enum tacplus_verdict tacplus_authorize(const char *conf, const char *user, const char *port, const char *remote)
{
	/* stock's session authorization: service=shell with an empty command */
	static const char *const args[] = { "service=shell", "cmd=" };
	struct config c;
	int i, r;

	if (read_config(conf, &c))
		return TACPLUS_FAIL;
	if (c.mode == MODE_LOCAL || !c.authorization)
		return TACPLUS_LOCAL;
	if (!remote)
		remote = "";
	if (strlen(user) > 255 || strlen(port) > 255 || strlen(remote) > 255)
		return TACPLUS_FAIL;
	for (i = 0; i < c.servers; i++) {
		r = author_server(&c, &c.server[i], user, port, remote, args, 2);
		if (r >= 0)
			return r;
	}
	syslog(LOG_AUTH | LOG_ERR, "tacplus: no server answered the authorization of '%s'%s", user,
	       c.mode == MODE_TACPLUS_LOCAL ? ", local rights" : "");
	return c.mode == MODE_TACPLUS_LOCAL ? TACPLUS_LOCAL : TACPLUS_FAIL;
}

/* one accounting record to one server: 0 when it took it, -1 otherwise */
static int acct_server(const struct config *c, const struct server *srv, uint8_t flags, const char *user,
		       const char *port, const char *remote, const char *const *args, int nargs)
{
	uint8_t body[BODY_MAX], in[BODY_MAX];
	size_t len;
	struct session s;
	struct reply rep;
	ssize_t rlen;

	body[0] = flags;
	len = put_request(body, 1, c->pap, user, port, remote, args, nargs);
	if (!len || open_session(&s, c, srv, MAJOR))
		return -1;
	rlen = transact(&s, TYPE_ACCT, body, len, in);
	close(s.fd);
	if (rlen < 0)
		return -1;
	if (5 + ((size_t)in[0] << 8 | in[1]) + ((size_t)in[2] << 8 | in[3]) != (size_t)rlen)
		return lengths_disagree();
	copy_msg(&rep, in + 5, (size_t)in[0] << 8 | in[1]);
	if (in[4] == ACCT_SUCCESS)
		return 0;
	syslog(LOG_AUTH | LOG_WARNING, "tacplus: %s: accounting status %d for '%s'%s%s", srv->host, in[4], user,
	       rep.msg[0] ? ": " : "", rep.msg);
	return -1;
}

int tacplus_account(const char *conf, const char *user, const char *port, const char *remote, int stop,
		    unsigned task_id, long elapsed_s)
{
	char store[4][64];
	const char *args[4];
	struct config c;
	int nargs = 0, i;

	if (read_config(conf, &c))
		return -1;
	if (c.mode == MODE_LOCAL || !c.accounting)
		return 0;
	if (!remote)
		remote = "";
	if (strlen(user) > 255 || strlen(port) > 255 || strlen(remote) > 255)
		return -1;
	snprintf(store[nargs++], sizeof(store[0]), "task_id=%u", task_id);
	snprintf(store[nargs++], sizeof(store[0]), "%s=%lld", stop ? "stop_time" : "start_time", (long long)time(NULL));
	snprintf(store[nargs++], sizeof(store[0]), "service=shell");
	if (stop)
		snprintf(store[nargs++], sizeof(store[0]), "elapsed_time=%ld", elapsed_s);
	for (i = 0; i < nargs; i++)
		args[i] = store[i];
	for (i = 0; i < c.servers; i++)
		if (!acct_server(&c, &c.server[i], stop ? ACCT_STOP : ACCT_START, user, port, remote, args, nargs))
			return 0;
	syslog(LOG_AUTH | LOG_ERR, "tacplus: no server took the accounting %s of '%s'", stop ? "STOP" : "START", user);
	return -1;
}
