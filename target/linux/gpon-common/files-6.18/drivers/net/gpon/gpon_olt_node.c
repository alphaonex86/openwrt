// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CORE */
/*
 * gpon_olt_node.c -- an OLT host's link to its PON node: frames, the node's messages and the boot session
 * (gpon_olt_node.h). The boot table is the chip's (rtl8277c_node_boot.c); proven by rtl8277c_node_test.
 */
#include <linux/errno.h>
#include <linux/string.h>

#include "gpon_olt_node.h"

#define NL_TYPE		0x0e	/* u16 tunnel type, big-endian */
#define NL_MSG		0x18	/* the message: TCI, MT, device id, class, instance, contents */
#define NL_CONTENTS	0x20
#define NL_DISCOVER_LEN	260
#define NL_AK		0x20
#define NL_MT_ACTION	0x1f
#define NL_AVC		0x11
#define NL_DEV_ID	0x0a	/* the baseline device id every boot message carries */
#define NL_TRIES	3	/* INFERRED: the retry count is not in the stock trace; try n waits (n + 2) s */

static void put_be16(u8 *p, u16 v)
{
	p[0] = v >> 8;
	p[1] = v;
}

static u16 get_be16(const u8 *p)
{
	return (u16)(p[0] << 8 | p[1]);
}

int gpon_olt_node_parse(const u8 *frame, unsigned int len, struct gpon_olt_node_msg *m)
{
	if (len < GPON_OLT_NODE_RX_MIN)
		return -EPROTO;
	memset(m, 0, sizeof(*m));
	m->type = (u8)get_be16(frame + NL_TYPE);
	if (m->type < GPON_OLT_NODE_DISCOVER || m->type > GPON_OLT_NODE_MESSAGE ||
	    get_be16(frame + NL_TYPE) > GPON_OLT_NODE_MESSAGE)
		return -EPROTO;
	m->src = frame + 6;
	m->tci = get_be16(frame + NL_MSG);
	m->mt = frame[NL_MSG + 2];
	m->dev_id = frame[NL_MSG + 3];
	m->class_id = get_be16(frame + NL_MSG + 4);
	m->inst = get_be16(frame + NL_MSG + 6);
	m->contents = frame + NL_CONTENTS;
	m->len = len - NL_CONTENTS;
	return 0;
}

unsigned int gpon_olt_node_discover(u8 frame[GPON_OLT_NODE_TX_LEN], const u8 host[6])
{
	memset(frame, 0xff, NL_DISCOVER_LEN);
	memcpy(frame + 6, host, 6);
	put_be16(frame + 12, GPON_OLT_NODE_ETH_P);
	put_be16(frame + NL_TYPE, GPON_OLT_NODE_DISCOVER);
	return NL_DISCOVER_LEN;
}

unsigned int gpon_olt_node_request(u8 frame[GPON_OLT_NODE_TX_LEN], const u8 node[6], const u8 host[6], u16 tci,
				   u8 mt, u16 class_id, u16 inst, const u8 *contents, unsigned int len)
{
	if (len > GPON_OLT_NODE_TX_LEN - NL_CONTENTS)
		return 0;
	memset(frame, 0, GPON_OLT_NODE_TX_LEN);
	memcpy(frame, node, 6);
	memcpy(frame + 6, host, 6);
	put_be16(frame + 12, GPON_OLT_NODE_ETH_P);
	put_be16(frame + NL_TYPE, GPON_OLT_NODE_REQUEST);
	put_be16(frame + NL_MSG, tci);
	frame[NL_MSG + 2] = mt;
	frame[NL_MSG + 3] = NL_DEV_ID;
	put_be16(frame + NL_MSG + 4, class_id);
	put_be16(frame + NL_MSG + 6, inst);
	if (len)
		memcpy(frame + NL_CONTENTS, contents, len);
	return GPON_OLT_NODE_TX_LEN;
}

void gpon_olt_node_init(struct gpon_olt_node *n, const u8 host[6], const struct gpon_olt_node_step *steps,
			unsigned int n_steps)
{
	memset(n, 0, sizeof(*n));
	memcpy(n->host, host, 6);
	n->steps = steps;
	n->n_steps = n_steps;
}

static unsigned int nl_send_step(struct gpon_olt_node *n, u32 now_ms, u8 *tx)
{
	const struct gpon_olt_node_step *s = &n->steps[n->step];
	u8 line[GPON_OLT_NODE_TX_LEN - NL_CONTENTS];
	const u8 *contents = s->contents;
	unsigned int len = s->len;

	if (s->shell) {
		len = strlen(s->shell);
		line[0] = (u8)len;
		memcpy(line + 1, s->shell, len);
		contents = line;
		len++;
	}
	if (!n->tries)
		n->seq = (n->seq + 1) & 0x7fff;
	n->waiting = true;
	n->sent_ms = now_ms;
	n->tx++;
	return gpon_olt_node_request(tx, n->node, n->host, 0x8000 | n->seq, s->mt, s->class_id, s->inst, contents, len);
}

static unsigned int nl_seek(struct gpon_olt_node *n, u32 now_ms, u8 *tx)
{
	n->state = GPON_OLT_NODE_SEEKING;
	n->waiting = true;
	n->tries = 0;
	n->sent_ms = now_ms;
	n->tx++;
	return gpon_olt_node_discover(tx, n->host);
}

/* The node's autonomous message: its shell output kept for the log; the rest counted (ONU reports: stage 2). */
static void nl_autonomous(struct gpon_olt_node *n, const struct gpon_olt_node_msg *m)
{
	unsigned int len;

	n->avc++;
	if (m->class_id != GPON_OLT_NODE_SHELL_CLASS || m->inst != 1 || !m->len)
		return;
	len = m->contents[0];
	if (len > m->len - 1)
		len = m->len - 1;
	if (len > sizeof(n->text) - 1)
		len = sizeof(n->text) - 1;
	memcpy(n->text, m->contents + 1, len);
	n->text[len] = 0;
	n->shell_lines++;
	n->note = "node shell";
}

static unsigned int nl_reply(struct gpon_olt_node *n, const struct gpon_olt_node_msg *m, u32 now_ms, u8 *tx)
{
	if (!n->waiting || m->tci != (0x8000 | n->seq) || !(m->mt & NL_AK)) {
		n->stray++;
		return 0;
	}
	n->replies++;
	n->waiting = false;
	n->tries = 0;
	/* a Get answers with data after its result and the shell class echoes its request: stock goes on whatever
	 * they say; any other non-zero result is the node refusing the step (stock goes on too, ours logs it) */
	if (m->len && m->contents[0] && (m->mt & NL_MT_ACTION) != (GPON_OLT_NODE_GET & NL_MT_ACTION) &&
	    m->class_id != GPON_OLT_NODE_SHELL_CLASS) {
		n->refused++;
		n->note = "node refused a boot step";
	}
	if (++n->step < n->n_steps)
		return nl_send_step(n, now_ms, tx);
	n->state = GPON_OLT_NODE_READY;
	n->note = "node configured";
	return 0;
}

unsigned int gpon_olt_node_poll(struct gpon_olt_node *n, const u8 *rx, unsigned int rx_len, u32 now_ms,
				u8 tx[GPON_OLT_NODE_TX_LEN])
{
	struct gpon_olt_node_msg m;

	if (!rx) {
		if (!n->tx)
			return nl_seek(n, now_ms, tx);
		if (!n->waiting || now_ms - n->sent_ms < (n->tries + 2) * 1000u)
			return 0;
		if (n->state == GPON_OLT_NODE_SEEKING)
			return nl_seek(n, now_ms, tx);
		n->timeouts++;
		if (++n->tries < NL_TRIES)
			return nl_send_step(n, now_ms, tx);
		n->lost++;
		n->note = "node lost: boot step unanswered";
		n->step = 0;
		return nl_seek(n, now_ms, tx);
	}
	if (gpon_olt_node_parse(rx, rx_len, &m)) {
		n->stray++;
		return 0;
	}
	if (m.type == GPON_OLT_NODE_FOUND && n->state == GPON_OLT_NODE_SEEKING) {
		memcpy(n->node, m.src, 6);
		n->dev_id = m.src[5] & 0x0f;
		n->state = GPON_OLT_NODE_CONFIGURING;
		n->step = 0;
		n->tries = 0;
		return nl_send_step(n, now_ms, tx);
	}
	if (m.type != GPON_OLT_NODE_MESSAGE || memcmp(m.src, n->node, 6)) {
		n->stray++;
		return 0;
	}
	if ((m.mt & NL_MT_ACTION) == NL_AVC && !(m.mt & (GPON_OLT_NODE_AR | NL_AK))) {
		nl_autonomous(n, &m);
		return 0;
	}
	return nl_reply(n, &m, now_ms, tx);
}
