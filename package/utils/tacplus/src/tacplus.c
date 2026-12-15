// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CORE */
/* TACACS+ client (RFC 8907): login authentication, PAP or ASCII, over one TCP connection per server. */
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
#define FLAG_UNENCRYPTED 0x01
#define BODY_MAX 4096
#define MAX_SERVERS 8
#define MAX_ROUNDS 4		/* ASCII prompts answered before giving up */

enum { ACTION_LOGIN = 1, AUTHEN_ASCII = 1, AUTHEN_PAP = 2, SERVICE_LOGIN = 1 };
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

/* sends one authentication packet, reads the server's reply; -1 on any transport or protocol fault */
static int exchange(struct session *s, uint8_t *body, size_t len, struct reply *rep)
{
	uint8_t hdr[HDR_LEN], in[BODY_MAX];
	size_t rlen, msg_len, data_len;

	s->seq++;
	hdr[0] = s->version;
	hdr[1] = TYPE_AUTHEN;
	hdr[2] = s->seq;
	hdr[3] = 0;
	put32(hdr + 4, s->id);
	put32(hdr + 8, len);
	obfuscate(body, len, hdr, s->secret);
	if (io_all(s, hdr, HDR_LEN, 1) || io_all(s, body, len, 1) || io_all(s, hdr, HDR_LEN, 0))
		return -1;
	s->seq++;
	rlen = get32(hdr + 8);
	if ((hdr[0] & 0xf0) != MAJOR || hdr[1] != TYPE_AUTHEN || hdr[2] != s->seq || get32(hdr + 4) != s->id ||
	    (hdr[3] & FLAG_UNENCRYPTED) || rlen < 6 || rlen > sizeof(in)) {
		syslog(LOG_AUTH | LOG_ERR, "tacplus: malformed reply header (type %u seq %u flags %#x length %zu)",
		       hdr[1], hdr[2], hdr[3], rlen);
		return -1;
	}
	if (io_all(s, in, rlen, 0))
		return -1;
	obfuscate(in, rlen, hdr, s->secret);
	msg_len = (size_t)in[2] << 8 | in[3];
	data_len = (size_t)in[4] << 8 | in[5];
	if (6 + msg_len + data_len != rlen) {
		syslog(LOG_AUTH | LOG_ERR, "tacplus: reply lengths disagree (wrong secret?)");
		return -1;
	}
	rep->status = in[0];
	if (msg_len >= sizeof(rep->msg))
		msg_len = sizeof(rep->msg) - 1;
	memcpy(rep->msg, in + 6, msg_len);
	rep->msg[msg_len] = 0;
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

/* TACPLUS_PASS / TACPLUS_FAIL from the server's word, -1 when this server gave none */
static int ask_server(const struct config *c, const struct server *srv, const char *user, const char *password,
		      const char *port, const char *remote)
{
	struct session s = { .fd = -1, .version = MAJOR | (c->pap ? MINOR_PAP : 0), .secret = srv->secret,
			     .deadline = now_ms() + c->timeout_ms };
	struct reply rep;
	int round, r;

	if (getrandom(&s.id, sizeof(s.id), 0) != sizeof(s.id)) {
		syslog(LOG_AUTH | LOG_ERR, "tacplus: getrandom: %m");
		return -1;
	}
	if (connect_server(&s, srv))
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
