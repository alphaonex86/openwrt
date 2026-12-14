// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CHIP */
/* rtl8277c_e21_main.c -- our firmware for the RTL8277C PON node's E21 core: the OLT core (gpon_olt_ploam.c) on the
 * GPON MAC, driven by the host through the E31. A request this firmware does not implement is answered -EOPNOTSUPP
 * (where the request has a reply) and named on the console, never ignored. */
#include <linux/errno.h>
#include <linux/string.h>

#include "gpon_olt_ploam.h"
#include "rtl8277c_e21.h"

/* E21_CMD_ONU_STATE: 0x28 octets, {u16 ONU-ID, u16 status, u32 a, u32 serial octets 4-7, u32 octets 0-3} */
#define STATE_LEN		0x28
#define STATE_UP		0x00	/* a = the host's node index */
#define STATE_SN_REPORT		0x0f	/* a serial heard, not authorized: ONU-ID 0 */

/* E21_CMD_NODE subs */
#define NODE_COUNT		0x03	/* -> BE u32: ONUs up */
#define NODE_MAX		0x18	/* u8: ONUs the host serves */
#define NODE_AUTH		0x1f	/* u8 node index, 8 octets serial, u8 1 add / 0 remove */
#define NODE_SN_GRANT		0x24	/* a serial-number grant now; -> u8 status */

static void link_change(void *sh, u8 onu_id, enum gpon_olt_link link, enum gpon_olt_down why);

static const struct gpon_olt_ploam_ops ops = {
	.ds_tx = e21_pon_ds_tx,
	.sn_grant = e21_pon_sn_grant,
	.ranging_grant = e21_pon_ranging_grant,
	.link_change = link_change,
	.unsupported = e21_pon_unsupported,
};

static struct gpon_olt_pon pon;
static u8 host_index[GPON_OLT_PON_ONUS];
u32 e21_not_implemented;	/* requests answered NOT IMPLEMENTED: a symbol the node VM reads */

static struct {
	u16 onu_id, status;
	u32 a;
	u8 sn[8];
} queue[8];
static unsigned int queued;

static void not_done(const char *what, u32 value)
{
	e21_not_implemented++;
	e21_log(what, value);
}

static void report(u16 onu_id, u16 status, u32 a, const u8 *sn)
{
	if (queued == sizeof(queue) / sizeof(queue[0])) {
		e21_log("ONU state queue full, report dropped: status", status);
		return;
	}
	queue[queued].onu_id = onu_id;
	queue[queued].status = status;
	queue[queued].a = a;
	memcpy(queue[queued].sn, sn, 8);
	queued++;
}

static void put_le(u8 *b, u32 v, unsigned int n)
{
	while (n--) {
		*b++ = (u8)v;
		v >>= 8;
	}
}

static void flush_reports(void)
{
	u8 msg[STATE_LEN];
	unsigned int i;

	for (i = 0; i < queued; i++) {
		memset(msg, 0, sizeof(msg));
		put_le(&msg[0], queue[i].onu_id, 2);
		put_le(&msg[2], queue[i].status, 2);
		put_le(&msg[4], queue[i].a, 4);
		put_le(&msg[8], be32(&queue[i].sn[4]), 4);
		put_le(&msg[12], be32(&queue[i].sn[0]), 4);
		if (e21_ipc_call(E21_CMD_ONU_STATE, msg, sizeof(msg), 100))
			e21_log("ONU state not delivered: ONU-ID", queue[i].onu_id);
	}
	queued = 0;
}

static void link_change(void *sh, u8 onu_id, enum gpon_olt_link link, enum gpon_olt_down why)
{
	struct gpon_olt_link_rec *r = gpon_olt_pon_find(&pon, onu_id);

	(void)sh;
	e21_puts("e21: link ");
	e21_puts(gpon_olt_link_name(link));
	e21_puts(" ");
	e21_puts(gpon_olt_down_name(why));
	e21_puts(" ONU-ID ");
	e21_puthex(onu_id);
	e21_puts("\n");
	if (!r)
		return;
	switch (link) {
	case GPON_OLT_LINK_AUTOFIND:
		report(0, STATE_SN_REPORT, 0, r->sn);
		break;
	case GPON_OLT_LINK_UP:
		report(onu_id, STATE_UP, host_index[onu_id - 1], r->sn);
		break;
	case GPON_OLT_LINK_LOST:
	case GPON_OLT_LINK_REJECTED:
	case GPON_OLT_LINK_DISABLED:
		not_done("NOT IMPLEMENTED: the host is not told an ONU left (its cmd 3 status is not read off stock yet): ONU-ID",
			 onu_id);
		break;
	default:
		break;		/* ranging, password, OMCC: the node's own business */
	}
}

static struct gpon_olt_link_rec *by_serial(const u8 *sn)
{
	unsigned int i;

	for (i = 0; i < GPON_OLT_PON_ONUS; i++)
		if (pon.onu[i].used && !memcmp(pon.onu[i].sn, sn, 8))
			return &pon.onu[i];
	return NULL;
}

/* -> the reply's error, 0 when done */
static int authorize(const u8 *body, u32 now)
{
	const u8 *sn = &body[1];
	struct gpon_olt_link_rec *r;
	u8 m[GPON_OLT_PLOAM_US_LEN] = { GPON_ONU_ID_BROADCAST, GPON_OLT_US_SN };
	int id;

	if (!body[9]) {
		r = by_serial(sn);
		if (!r)
			return -ENOENT;
		id = gpon_olt_onu_id((unsigned int)(r - pon.onu));
		gpon_olt_pon_deactivate(&pon, (u8)id, now);
		return 0;
	}
	id = gpon_olt_pon_authorize(&pon, sn, NULL, 0);
	if (id < 0)
		return -ENOSPC;
	host_index[id - 1] = body[0];
	r = gpon_olt_pon_find(&pon, (u8)id);
	if (r && r->state == GPON_OLT_LINK_AUTOFIND) {
		/* heard before it was authorized: the serial is offered to the core again, as the ONU repeats it at
		 * each serial-number grant, so it is assigned now */
		memcpy(&m[2], sn, 8);
		gpon_olt_pon_us(&pon, m, sizeof(m), now);
	}
	return 0;
}

static unsigned int count_up(void)
{
	unsigned int i, n = 0;

	for (i = 0; i < GPON_OLT_PON_ONUS; i++)
		n += pon.onu[i].used && pon.onu[i].state == GPON_OLT_LINK_UP;
	return n;
}

static void node_command(struct e21_chan *req, u32 now)
{
	u8 *body = &req->data[4];
	u32 sub = req->data[0] | (u32)req->data[1] << 8 | (u32)req->data[2] << 16 | (u32)req->data[3] << 24;
	int err = 0;

	if (req->len < 4 + 10 || req->len > sizeof(req->data)) {
		e21_log("node command of a length we cannot read:", req->len);
		put_be32(body, (u32)-EINVAL);
		return;
	}
	switch (sub) {
	case NODE_SN_GRANT:
		e21_pon_sn_grant(NULL);
		body[0] = 0;
		return;
	case NODE_COUNT:
		put_be32(body, count_up());
		return;
	case NODE_MAX:
		pon.slots = body[0] && body[0] < GPON_OLT_PON_ONUS ? body[0] : 0;
		return;
	case NODE_AUTH:
		err = authorize(body, now);
		if (err)
			e21_log("node authorize/remove refused, error", (u32)err);
		break;
	default:
		not_done("NOT IMPLEMENTED: node command answered -EOPNOTSUPP, sub", sub);
		err = -EOPNOTSUPP;
		break;
	}
	if (err)
		put_be32(body, (u32)err);
}

static bool number(const char **s, u32 *v)
{
	const char *p = *s;
	u32 base = 10, d;

	while (*p == ' ')
		p++;
	if (p[0] == '0' && p[1] == 'x') {
		base = 16;
		p += 2;
	}
	*v = 0;
	for (*s = p;; p++) {
		if (*p >= '0' && *p <= '9')
			d = (u32)(*p - '0');
		else if (base == 16 && *p >= 'a' && *p <= 'f')
			d = (u32)(*p - 'a' + 10);
		else
			break;
		*v = *v * base + d;
	}
	if (p == *s)
		return false;
	*s = p;
	return true;
}

/* "gponoh <preamble 3 unranged> <ranged> <guard bits> <preamble 3 pattern> <delimiter>": the upstream burst the
 * receiver is set to, broadcast in Upstream_Overhead and Extended_Burst_Length */
static bool overhead(const char *s)
{
	u32 v[5];
	unsigned int i;

	for (i = 0; i < 5; i++)
		if (!number(&s, &v[i]))
			return false;
	pon.overhead.preamble3_unranged = (u8)v[0];
	pon.overhead.preamble3_ranged = (u8)v[1];
	pon.overhead.guard_bits = (u8)v[2];
	pon.overhead.preamble3_pattern = (u8)v[3];
	pon.overhead.delimiter[0] = (u8)(v[4] >> 16);
	pon.overhead.delimiter[1] = (u8)(v[4] >> 8);
	pon.overhead.delimiter[2] = (u8)v[4];
	return true;
}

static void shell_line(struct e21_chan *req)
{
	char line[sizeof(req->data)];
	u32 n = req->len ? req->data[0] : 0;

	if (n + 1 > req->len || n + 1 > sizeof(req->data))
		n = 0;
	memcpy(line, &req->data[1], n);
	line[n] = '\0';
	if (!memcmp(line, "gponoh ", 7) && overhead(&line[7]))
		return;
	e21_not_implemented++;
	e21_puts("e21: NOT IMPLEMENTED shell line: ");
	e21_puts(line);
	e21_puts("\n");
}

static void serve(struct e21_chan *req, u32 now)
{
	switch (req->cmd) {
	case E21_CMD_NODE:
		node_command(req, now);
		break;
	case E21_CMD_SHELL:
		shell_line(req);
		break;
	case E21_CMD_REMOTE_SHELL:
		not_done("NOT IMPLEMENTED: remote shell (the console stays on the UART), asked", req->data[0]);
		break;
	case E21_CMD_MODE:
		not_done("NOT IMPLEMENTED: node mode command, value", req->data[0]);
		break;
	default:
		not_done("NOT IMPLEMENTED: request cmd", req->cmd);
		break;
	}
	e21_ipc_done(req);
}

void e21_main(void)
{
	struct e21_chan *req;
	u8 m[13];
	u32 rtd, now;

	e21_puts("e21: OLT core on the RTL8277C GPON MAC\n");
	gpon_olt_pon_init(&pon, &ops, NULL);
	pon.eqd_target = e21_pon_setup();
	if (e21_ipc_start())
		e21_puts("e21: the E31 did not take the channel init; its requests are still served\n");
	for (;;) {
		now = e21_now_ms();
		req = e21_ipc_request();
		if (req)
			serve(req, now);
		while (e21_pon_us(m, &rtd))
			gpon_olt_pon_us_burst(&pon, m, rtd, now);
		gpon_olt_pon_tick(&pon, now);
		flush_reports();
	}
}
