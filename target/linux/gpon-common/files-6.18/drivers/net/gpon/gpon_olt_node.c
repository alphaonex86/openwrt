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
#define NL_OMCI_LEN	48
#define NL_UPLOAD_NEXT	(GPON_OLT_NODE_AR | 0x0e)
/* The ONU table's words (stock trace; INFERRED meaning): an AVC 0x2063 reports a serial found, the host's Set
 * 0x4041 admits it, 0x0241 confirms the index the table gave it. */
#define NL_ONU_FOUND	0x2063
#define NL_ONU_ADMIT	0x4041
#define NL_ONU_ACTIVE	0x0241
#define NL_ROW_INDEX	8	/* an ONU table row: u32 index */
#define NL_ROW_SN	33	/* its serial */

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

int gpon_olt_node_init(struct gpon_olt_node *n, const struct gpon_olt_node_ops *ops, void *sh, const u8 host[6],
		       const struct gpon_olt_node_step *steps, unsigned int n_steps)
{
	memset(n, 0, sizeof(*n));
	if (!ops || !ops->admit || !ops->onu_up || !ops->onu_down || !ops->omci_rx)
		return -EINVAL;
	n->ops = ops;
	n->sh = sh;
	memcpy(n->host, host, 6);
	n->steps = steps;
	n->n_steps = n_steps;
	return 0;
}

static bool bit(const u8 *map, unsigned int i)
{
	return map[i / 8] & (1u << (i % 8));
}

static void bit_set(u8 *map, unsigned int i, bool on)
{
	if (on)
		map[i / 8] |= (u8)(1u << (i % 8));
	else
		map[i / 8] &= (u8)~(1u << (i % 8));
}

/* Every ONU reported up goes down: the node was lost, its table with it. */
static void nl_all_down(struct gpon_olt_node *n)
{
	unsigned int i;

	for (i = 0; i < GPON_OLT_NODE_ONUS; i++) {
		if (bit(n->up, i)) {
			bit_set(n->up, i, false);
			n->onus_down++;
			n->ops->onu_down(n->sh, (u16)i);
		}
	}
	n->q_len = 0;
	n->upload_left = 0;
	n->upload_again = false;
	n->cur_is_req = false;
}

static int nl_queue(struct gpon_olt_node *n, u8 mt, u16 class_id, u16 inst, const u8 *contents, unsigned int len)
{
	struct gpon_olt_node_req *r;

	if (len > GPON_OLT_NODE_CONTENTS)
		return -EINVAL;
	if (n->q_len == GPON_OLT_NODE_QUEUE) {
		n->queue_full++;
		return -ENOSPC;
	}
	r = &n->q[(n->q_head + n->q_len++) % GPON_OLT_NODE_QUEUE];
	r->mt = mt;
	r->class_id = class_id;
	r->inst = inst;
	r->len = (u8)len;
	memset(r->contents, 0, sizeof(r->contents));
	if (len)
		memcpy(r->contents, contents, len);
	return 0;
}

int gpon_olt_node_omci_tx(struct gpon_olt_node *n, u16 index, const u8 *pdu, unsigned int len)
{
	u8 c[6 + NL_OMCI_LEN];

	if (index >= GPON_OLT_NODE_ONUS || len != NL_OMCI_LEN)
		return -EINVAL;
	if (n->state != GPON_OLT_NODE_READY)
		return -ENOLINK;
	put_be16(c, index);
	put_be16(c + 2, 0);
	put_be16(c + 4, NL_OMCI_LEN);
	memcpy(c + 6, pdu, NL_OMCI_LEN - 4);	/* the CRC is the node's to compute: stock leaves it zero */
	memset(c + 6 + NL_OMCI_LEN - 4, 0, 4);
	if (nl_queue(n, GPON_OLT_NODE_CREATE, GPON_OLT_NODE_OMCI_CLASS, index, c, sizeof(c)))
		return n->q_len == GPON_OLT_NODE_QUEUE ? -ENOSPC : -EINVAL;
	n->omci_tx++;
	return 0;
}

static unsigned int nl_send(struct gpon_olt_node *n, u32 now_ms, u8 *tx, u8 mt, u16 class_id, u16 inst,
			    const u8 *contents, unsigned int len)
{
	if (!n->tries)
		n->seq = (n->seq + 1) & 0x7fff;
	n->waiting = true;
	n->sent_ms = now_ms;
	n->tx++;
	return gpon_olt_node_request(tx, n->node, n->host, 0x8000 | n->seq, mt, class_id, inst, contents, len);
}

/* The request in flight after the boot (retried as is), else the next queued one, else 0. */
static unsigned int nl_send_req(struct gpon_olt_node *n, u32 now_ms, u8 *tx)
{
	if (!n->cur_is_req) {
		if (!n->q_len)
			return 0;
		n->cur = n->q[n->q_head];
		n->q_head = (n->q_head + 1) % GPON_OLT_NODE_QUEUE;
		n->q_len--;
		n->cur_is_req = true;
		n->tries = 0;
	}
	return nl_send(n, now_ms, tx, n->cur.mt, n->cur.class_id, n->cur.inst, n->cur.contents,
		       n->cur.len);
}

static unsigned int nl_send_step(struct gpon_olt_node *n, u32 now_ms, u8 *tx)
{
	const struct gpon_olt_node_step *s = &n->steps[n->step];
	u8 line[GPON_OLT_NODE_TX_LEN - NL_CONTENTS];
	const u8 *contents = s->contents;
	unsigned int len = s->len;

	if (n->state == GPON_OLT_NODE_READY)
		return nl_send_req(n, now_ms, tx);
	if (s->shell) {
		len = strlen(s->shell);
		line[0] = (u8)len;
		memcpy(line + 1, s->shell, len);
		contents = line;
		len++;
	}
	return nl_send(n, now_ms, tx, s->mt, s->class_id, s->inst, contents, len);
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

static void nl_onu_set(struct gpon_olt_node *n, u16 word, const u8 *sn)
{
	u8 v[15] = { 0 };

	put_be16(v + 2, word);
	memcpy(v + 6, sn, 8);
	v[14] = 1;
	nl_queue(n, GPON_OLT_NODE_SET, GPON_OLT_NODE_ONU_CLASS, 0, v, sizeof(v));
}

static void nl_read_table(struct gpon_olt_node *n)
{
	if (n->upload_left || n->upload_again) {	/* one in progress: read it again once it ends */
		n->upload_again = true;
		return;
	}
	n->upload_left = 0xffff;		/* asked, not yet counted */
	memset(n->seen, 0, sizeof(n->seen));
	nl_queue(n, GPON_OLT_NODE_MIB_UPLOAD, GPON_OLT_NODE_ONU_CLASS, 0, NULL, 0);
}

/* The upload is over: an index the table no longer lists goes down. */
static void nl_table_done(struct gpon_olt_node *n)
{
	unsigned int i;

	n->upload_left = 0;
	for (i = 0; i < GPON_OLT_NODE_ONUS; i++) {
		if (bit(n->up, i) && !bit(n->seen, i)) {
			bit_set(n->up, i, false);
			n->onus_down++;
			n->ops->onu_down(n->sh, (u16)i);
		}
	}
	if (n->upload_again) {
		n->upload_again = false;
		nl_read_table(n);
	}
}

/* One ONU table row: an admitted serial at its index is confirmed then reported up; a new serial on an index that
 * was up is the old ONU gone first. */
static void nl_table_row(struct gpon_olt_node *n, const u8 *row, unsigned int len)
{
	u32 index;

	if (len < NL_ROW_SN + 8 || get_be16(row) != GPON_OLT_NODE_ONU_CLASS) {
		n->stray++;
		return;
	}
	index = (u32)get_be16(row + NL_ROW_INDEX) << 16 | get_be16(row + NL_ROW_INDEX + 2);
	if (index >= GPON_OLT_NODE_ONUS) {
		n->stray++;
		return;
	}
	bit_set(n->seen, index, true);
	if (bit(n->up, index) && !memcmp(n->sn[index], row + NL_ROW_SN, 8))
		return;
	if (bit(n->up, index)) {
		n->onus_down++;
		n->ops->onu_down(n->sh, (u16)index);
	}
	memcpy(n->sn[index], row + NL_ROW_SN, 8);
	nl_onu_set(n, NL_ONU_ACTIVE, n->sn[index]);
	bit_set(n->up, index, true);
	n->onus_up++;
	n->ops->onu_up(n->sh, (u16)index, n->sn[index]);
}

/* The node's autonomous message: an ONU found, a state change, an ONU's OMCI, its shell output; the rest counted. */
static void nl_autonomous(struct gpon_olt_node *n, const struct gpon_olt_node_msg *m)
{
	unsigned int len;

	n->avc++;
	if (m->class_id == GPON_OLT_NODE_ONU_CLASS && m->len >= 17 && get_be16(m->contents + 2) == NL_ONU_FOUND) {
		n->onus_found++;
		if (n->ops->admit(n->sh, m->contents + 9))
			nl_onu_set(n, NL_ONU_ADMIT, m->contents + 9);
		return;
	}
	if (m->class_id == GPON_OLT_NODE_EVENT_CLASS) {
		nl_read_table(n);
		return;
	}
	if (m->class_id == GPON_OLT_NODE_OMCI_CLASS) {
		if (m->inst >= GPON_OLT_NODE_ONUS || !bit(n->up, m->inst) || m->len < NL_OMCI_LEN) {
			n->stray++;
			return;
		}
		n->omci_rx++;
		n->ops->omci_rx(n->sh, m->inst, m->contents, NL_OMCI_LEN);
		return;
	}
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

/* The answer to a request after the boot: the ONU table's upload goes on; any other refusal is counted. */
static void nl_req_answered(struct gpon_olt_node *n, const struct gpon_olt_node_msg *m)
{
	const struct gpon_olt_node_req *r = &n->cur;
	u8 v[2];

	n->cur_is_req = false;
	if (r->mt == GPON_OLT_NODE_MIB_UPLOAD && r->class_id == GPON_OLT_NODE_ONU_CLASS) {
		n->upload_left = m->len >= 2 ? get_be16(m->contents) : 0;
		n->upload_seq = 0;
	} else if (r->mt == NL_UPLOAD_NEXT && r->class_id == GPON_OLT_NODE_ONU_CLASS) {
		nl_table_row(n, m->contents, m->len);
		n->upload_left--;
	} else {
		if (m->len && m->contents[0] && (r->mt & NL_MT_ACTION) != (GPON_OLT_NODE_GET & NL_MT_ACTION)) {
			n->refused++;
			n->note = "node refused a request";
		}
		return;
	}
	if (!n->upload_left) {
		nl_table_done(n);
		return;
	}
	put_be16(v, ++n->upload_seq);	/* INFERRED: the node's upload counts from 1 (stock's one-row trace) */
	nl_queue(n, NL_UPLOAD_NEXT, GPON_OLT_NODE_ONU_CLASS, 0, v, sizeof(v));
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
	if (n->state == GPON_OLT_NODE_READY) {
		nl_req_answered(n, m);
		return 0;
	}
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
	n->alive_ms = now_ms;
	n->note = "node configured";
	return 0;
}

static unsigned int nl_timeout(struct gpon_olt_node *n, u32 now_ms, u8 *tx)
{
	n->timeouts++;
	if (++n->tries < NL_TRIES)
		return nl_send_step(n, now_ms, tx);
	n->lost++;
	n->note = n->state == GPON_OLT_NODE_READY ? "node lost: request unanswered" : "node lost: boot step unanswered";
	n->step = 0;
	nl_all_down(n);
	return nl_seek(n, now_ms, tx);
}

static unsigned int nl_input(struct gpon_olt_node *n, const u8 *rx, unsigned int rx_len, u32 now_ms, u8 *tx)
{
	struct gpon_olt_node_msg m;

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

unsigned int gpon_olt_node_poll(struct gpon_olt_node *n, const u8 *rx, unsigned int rx_len, u32 now_ms,
				u8 tx[GPON_OLT_NODE_TX_LEN])
{
	unsigned int len;

	if (rx) {
		len = nl_input(n, rx, rx_len, now_ms, tx);
	} else if (!n->tx) {
		return nl_seek(n, now_ms, tx);
	} else if (n->waiting && now_ms - n->sent_ms >= (n->tries + 2) * 1000u) {
		if (n->state == GPON_OLT_NODE_SEEKING)
			return nl_seek(n, now_ms, tx);
		return nl_timeout(n, now_ms, tx);
	} else {
		len = 0;
	}
	if (len || n->waiting || n->state != GPON_OLT_NODE_READY)
		return len;
	if (now_ms - n->alive_ms >= GPON_OLT_NODE_ALIVE_MS) {
		static const u8 alive[4] = { 0, 0, 0, 3 };

		n->alive_ms = now_ms;
		nl_queue(n, GPON_OLT_NODE_GET, GPON_OLT_NODE_ALIVE_CLASS, 0, alive, sizeof(alive));
	}
	return nl_send_req(n, now_ms, tx);
}
