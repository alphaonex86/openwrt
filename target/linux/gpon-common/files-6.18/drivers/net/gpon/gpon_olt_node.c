// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CORE */
/*
 * gpon_olt_node.c -- an OLT host's link to its PON node: frames, the node's messages and the boot session
 * (gpon_olt_node.h). The boot table is the chip's (rtl8277c_node_boot.c); proven by rtl8277c_node_test.
 */
#include <linux/errno.h>
#include <linux/string.h>

#include "gpon_olt_node.h"
#include "gpon_olt_omci.h"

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
/* The ONU table's attribute masks: an AVC NL_ONU_STATE reports a serial's state, the host's Set NL_ONU_ADMIT gives
 * the serial its index, NL_ONU_ACTIVE confirms it running (unconfirmed, the node deactivates it). */
#define NL_ONU_STATE	0x2063
#define NL_ONU_ADMIT	0x4041
#define NL_ONU_ACTIVE	0x0241
#define NL_FOUND	10	/* the states: 1 running, 3 and 4 gone, the rest the PON's own */
#define NL_RUNNING	1
#define NL_GONE		3
#define NL_GONE_TOO	4
#define NL_AVC_INDEX	4	/* a state AVC: u16 index, u16 ONU-ID, u8 state, the serial */
#define NL_AVC_LEN	17
#define NL_ROW_INDEX	8	/* an ONU table row: u16 index, u16 ONU-ID */
#define NL_ROW_STATE	32	/* u8 state, the serial */
#define NL_TCONT_MIN_KBPS 0x600	/* stock's floor for a profile without a fixed rate */
#define NL_GPIO_VALUE	0x41	/* a pin event's mask: u16 pin, u32 value */
#define NL_GPIO_LEN	10
#define NL_LASER_LEVEL	4	/* a pin Create: u16 pin, mode, direction, its level (absent: 0) */
#define NL_I2C_SELECT	0x0103	/* the I2C Create's word that selects offsets (0x0101 declares the address, at boot) */
#define NL_I2C_DATA	5	/* a Get's data follow 5 bytes (the G01's module read there: its SFF-8472 checksums hold) */

static void put_be16(u8 *p, u16 v)
{
	p[0] = v >> 8;
	p[1] = v;
}

static void put_be32(u8 *p, u32 v)
{
	put_be16(p, (u16)(v >> 16));
	put_be16(p + 2, (u16)v);
}

static u16 get_be16(const u8 *p)
{
	return (u16)(p[0] << 8 | p[1]);
}

static u32 get_be32(const u8 *p)
{
	return (u32)get_be16(p) << 16 | get_be16(p + 2);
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

static void nl_onu_down(struct gpon_olt_node *n, u16 index)
{
	bit_set(n->up, index, false);
	n->onus_down++;
	n->ops->onu_down(n->sh, index);
}

/* Every ONU reported up goes down: the node was lost, its table with it. */
static void nl_all_down(struct gpon_olt_node *n)
{
	unsigned int i;

	for (i = 0; i < GPON_OLT_NODE_ONUS; i++)
		if (bit(n->up, i))
			nl_onu_down(n, (u16)i);
	n->q_len = 0;
	n->upload_left = 0;
	n->upload_again = false;
	n->cur_is_req = false;
	n->module = GPON_OLT_NODE_MODULE_UNKNOWN;
	n->laser = GPON_OLT_NODE_LASER_UNKNOWN;
	n->laser_asked = false;
	n->laser_refused = false;
	if (n->i2c.rc == -EINPROGRESS)
		n->i2c.rc = -ENOLINK;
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
	if (n->state != GPON_OLT_NODE_READY || !bit(n->up, index))
		return -ENOLINK;
	put_be16(c, n->onu_id[index]);
	put_be16(c + 2, 0);
	put_be16(c + 4, NL_OMCI_LEN);
	memcpy(c + 6, pdu, NL_OMCI_LEN - 4);	/* the CRC is the node's to compute: stock leaves it zero */
	memset(c + 6 + NL_OMCI_LEN - 4, 0, 4);
	if (nl_queue(n, GPON_OLT_NODE_CREATE, GPON_OLT_NODE_OMCI_CLASS, n->onu_id[index], c, sizeof(c)))
		return n->q_len == GPON_OLT_NODE_QUEUE ? -ENOSPC : -EINVAL;
	n->omci_tx++;
	return 0;
}

void gpon_olt_node_profile(struct gpon_olt_profile *p, u16 index)
{
	p->alloc_id = GPON_OLT_NODE_ALLOC(index);
	p->gem_port = GPON_OLT_NODE_GEM(index);
	p->vlan = 0;
}

int gpon_olt_node_service(struct gpon_olt_node *n, u16 index, u32 max_kbps)
{
	u8 tcont[78] = { 0 }, gem[22] = { 0 };

	if (index >= GPON_OLT_NODE_ONUS || n->state != GPON_OLT_NODE_READY || !bit(n->up, index))
		return -ENOLINK;
	if (n->q_len + 2 > GPON_OLT_NODE_QUEUE)
		return -ENOSPC;
	put_be16(tcont, 0x100 + index);
	tcont[5] = 1;				/* type */
	put_be32(tcont + 6, NL_TCONT_MIN_KBPS);
	put_be32(tcont + 70, max_kbps);		/* above the assured rate, which is 0 */
	put_be32(tcont + 74, max_kbps);
	put_be16(gem, GPON_OLT_NODE_GEM(index));
	gem[7] = (u8)index;			/* the ONU */
	gem[15] = 1;				/* crc */
	gem[21] = 1;				/* Ethernet */
	nl_queue(n, GPON_OLT_NODE_CREATE, GPON_OLT_NODE_TCONT_CLASS, 0x100 + index, tcont, sizeof(tcont));
	nl_queue(n, GPON_OLT_NODE_CREATE, GPON_OLT_NODE_GEM_CLASS, GPON_OLT_NODE_GEM(index), gem, sizeof(gem));
	return 0;
}

int gpon_olt_node_i2c_read(struct gpon_olt_node *n, u8 addr, u8 off, unsigned int len)
{
	u8 c[10 + GPON_OLT_NODE_I2C_MAX] = { 0 };
	unsigned int i;

	if ((addr != 0x50 && addr != 0x51) || !len || len > GPON_OLT_NODE_I2C_MAX || off + len > 256)
		return -EINVAL;
	if (n->state != GPON_OLT_NODE_READY)
		return -ENOLINK;
	if (n->i2c.rc == -EINPROGRESS)
		return -EBUSY;
	put_be16(c + 2, NL_I2C_SELECT);
	put_be16(c + 4, addr);
	put_be16(c + 6, 1);
	put_be16(c + 8, (u16)len);
	for (i = 0; i < len; i++)
		c[10 + i] = (u8)(off + i);
	if (nl_queue(n, GPON_OLT_NODE_CREATE, GPON_OLT_NODE_I2C_CLASS, 0, c, 10 + len))
		return -ENOSPC;
	n->i2c.addr = addr;
	n->i2c.len = (u8)len;
	n->i2c.rc = -EINPROGRESS;
	return 0;
}

int gpon_olt_node_i2c_result(const struct gpon_olt_node *n, u8 *buf)
{
	if (!n->i2c.rc)
		return -ENOLINK;
	if (n->i2c.rc > 0)
		memcpy(buf, n->i2c.data, n->i2c.rc);
	return n->i2c.rc;
}

void gpon_olt_node_laser(struct gpon_olt_node *n, u16 pin, bool on)
{
	n->laser_pin = pin;
	n->laser_off = !on;
	n->laser_refused = false;
}

/* Asks for the laser the host wants while the node's differs; a full queue: the next poll. */
static void nl_laser_sync(struct gpon_olt_node *n)
{
	u8 c[NL_LASER_LEVEL + 1] = { 0, 0, 1, 2, !n->laser_off };	/* the pin, mode 1, direction 2 (out), its level */

	if (!n->laser_pin || n->laser_asked || n->laser_refused ||
	    n->laser == (n->laser_off ? GPON_OLT_NODE_LASER_OFF : GPON_OLT_NODE_LASER_ON))
		return;
	put_be16(c, n->laser_pin);
	n->laser_asked = !nl_queue(n, GPON_OLT_NODE_CREATE, GPON_OLT_NODE_GPIO_CLASS, n->laser_pin, c, sizeof(c));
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
	const struct gpon_olt_node_step *s;
	u8 line[GPON_OLT_NODE_TX_LEN - NL_CONTENTS];
	const u8 *contents;
	unsigned int len;

	if (n->state == GPON_OLT_NODE_READY)	/* past the table's end */
		return nl_send_req(n, now_ms, tx);
	s = &n->steps[n->step];
	contents = s->contents;
	len = s->len;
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

static void nl_onu_set(struct gpon_olt_node *n, u16 word, u16 index)
{
	u8 v[15] = { 0 };

	put_be16(v + 2, word);
	put_be16(v + 4, index);
	memcpy(v + 6, n->sn[index], 8);
	v[14] = 1;
	nl_queue(n, GPON_OLT_NODE_SET, GPON_OLT_NODE_ONU_CLASS, index, v, sizeof(v));
}

/* The index of a serial: the one it had, else a free one, else that of an ONU that is not up. -> -1 when all are up */
static int nl_index_for(struct gpon_olt_node *n, const u8 *sn)
{
	int i, spare = -1, unused = -1;

	for (i = GPON_OLT_NODE_ONUS - 1; i >= 0; i--) {
		if (!bit(n->taken, i))
			unused = i;
		else if (!memcmp(n->sn[i], sn, 8))
			return i;
		else if (!bit(n->up, i))
			spare = i;
	}
	return unused >= 0 ? unused : spare;
}

/* A serial running at @index: confirmed, then reported up once; another serial there is the old ONU gone first. */
static void nl_onu_running(struct gpon_olt_node *n, u16 index, u16 onu_id, const u8 *sn)
{
	if (index >= GPON_OLT_NODE_ONUS || onu_id >= GPON_OLT_NODE_ONUS) {
		n->stray++;
		return;
	}
	bit_set(n->seen, index, true);
	if (bit(n->up, index)) {
		if (n->onu_id[index] == onu_id && !memcmp(n->sn[index], sn, 8))
			return;
		nl_onu_down(n, index);
	}
	memcpy(n->sn[index], sn, 8);
	bit_set(n->taken, index, true);
	n->onu_id[index] = (u8)onu_id;
	nl_onu_set(n, NL_ONU_ACTIVE, index);
	bit_set(n->up, index, true);
	n->onus_up++;
	n->ops->onu_up(n->sh, index, sn);
}

static int nl_index_of_id(const struct gpon_olt_node *n, u16 onu_id)
{
	int i;

	for (i = 0; i < GPON_OLT_NODE_ONUS; i++)
		if (bit(n->up, i) && n->onu_id[i] == onu_id)
			return i;
	return -1;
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
	for (i = 0; i < GPON_OLT_NODE_ONUS; i++)
		if (bit(n->up, i) && !bit(n->seen, i))
			nl_onu_down(n, (u16)i);
	if (n->upload_again) {
		n->upload_again = false;
		nl_read_table(n);
	}
}

static void nl_table_row(struct gpon_olt_node *n, const u8 *row, unsigned int len)
{
	if (len < NL_ROW_STATE + 9 || get_be16(row) != GPON_OLT_NODE_ONU_CLASS) {
		n->stray++;
		return;
	}
	if (row[NL_ROW_STATE] == NL_RUNNING)
		nl_onu_running(n, get_be16(row + NL_ROW_INDEX), get_be16(row + NL_ROW_INDEX + 2), row + NL_ROW_STATE + 1);
}

/* @c: a state AVC's contents */
static void nl_onu_state(struct gpon_olt_node *n, const u8 *c)
{
	u16 index = get_be16(c + NL_AVC_INDEX), onu_id = get_be16(c + NL_AVC_INDEX + 2);
	const u8 *sn = c + NL_AVC_INDEX + 5;
	int i;

	switch (c[NL_AVC_INDEX + 4]) {
	case NL_FOUND:
		n->onus_found++;
		if (!n->ops->admit(n->sh, sn))
			return;
		i = nl_index_for(n, sn);
		if (i < 0) {
			n->note = "every ONU index is up: a serial left out";
			return;
		}
		if (bit(n->up, i))	/* found again: it left without a word */
			nl_onu_down(n, (u16)i);
		memcpy(n->sn[i], sn, 8);
		bit_set(n->taken, i, true);
		nl_onu_set(n, NL_ONU_ADMIT, (u16)i);
		return;
	case NL_RUNNING:
		nl_onu_running(n, index, onu_id, sn);
		return;
	case NL_GONE:
	case NL_GONE_TOO:
		i = nl_index_of_id(n, onu_id);
		if (i >= 0)
			nl_onu_down(n, (u16)i);
		return;
	}
}

/* A pin's event: only the optical module's is known (instance and pin 0; value 0 = inserted). */
static void nl_gpio_event(struct gpon_olt_node *n, const struct gpon_olt_node_msg *m)
{
	u8 module;

	if (m->inst || m->len < NL_GPIO_LEN || get_be32(m->contents) != NL_GPIO_VALUE || get_be16(m->contents + 4)) {
		n->stray++;
		return;
	}
	module = get_be32(m->contents + 6) ? GPON_OLT_NODE_MODULE_REMOVED : GPON_OLT_NODE_MODULE_INSERTED;
	if (module == n->module)
		return;
	n->module = module;
	n->note = module == GPON_OLT_NODE_MODULE_INSERTED ? "optical module inserted" : "optical module removed";
}

/* The node's autonomous message: an ONU's state, a PON event, an ONU's OMCI, a pin, its shell output; the rest counted. */
static void nl_autonomous(struct gpon_olt_node *n, const struct gpon_olt_node_msg *m)
{
	unsigned int len;
	int index;

	n->avc++;
	if (m->class_id == GPON_OLT_NODE_ONU_CLASS && m->len >= NL_AVC_LEN && get_be16(m->contents + 2) == NL_ONU_STATE) {
		nl_onu_state(n, m->contents);
		return;
	}
	if (m->class_id == GPON_OLT_NODE_EVENT_CLASS) {
		nl_read_table(n);
		return;
	}
	if (m->class_id == GPON_OLT_NODE_OMCI_CLASS) {
		index = nl_index_of_id(n, m->inst);
		if (index < 0 || m->len < NL_OMCI_LEN) {
			n->stray++;
			return;
		}
		n->omci_rx++;
		n->ops->omci_rx(n->sh, (u16)index, m->contents, NL_OMCI_LEN);
		return;
	}
	if (m->class_id == GPON_OLT_NODE_GPIO_CLASS) {
		nl_gpio_event(n, m);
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

/* The module read's own answer: the select accepted asks for the bytes, the Get brings them. */
static void nl_i2c_answered(struct gpon_olt_node *n, const struct gpon_olt_node_msg *m)
{
	u8 v[4] = { 0 };

	if (!m->len || m->contents[0]) {
		n->refused++;
		n->note = "node refused a PON module read";
		n->i2c.rc = -EIO;
	} else if (n->cur.mt == GPON_OLT_NODE_CREATE) {
		put_be16(v + 2, n->i2c.addr);
		if (nl_queue(n, GPON_OLT_NODE_GET, GPON_OLT_NODE_I2C_CLASS, 0, v, sizeof(v)))
			n->i2c.rc = -ENOSPC;
	} else if (m->len < NL_I2C_DATA + (unsigned int)n->i2c.len) {
		n->i2c.rc = -EPROTO;
	} else {
		memcpy(n->i2c.data, m->contents + NL_I2C_DATA, n->i2c.len);
		n->i2c.rc = n->i2c.len;
	}
}

static void nl_laser_answered(struct gpon_olt_node *n, const struct gpon_olt_node_msg *m)
{
	bool on = n->cur.contents[NL_LASER_LEVEL];

	n->laser_asked = false;
	if (m->len && !m->contents[0]) {
		n->laser = on ? GPON_OLT_NODE_LASER_ON : GPON_OLT_NODE_LASER_OFF;
		return;
	}
	n->refused++;
	n->laser_refused = on != n->laser_off;	/* still what the host wants */
	n->note = on ? "node refused the laser on" : "node refused the laser off";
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
	} else if (r->class_id == GPON_OLT_NODE_I2C_CLASS) {
		nl_i2c_answered(n, m);
		return;
	} else if (r->class_id == GPON_OLT_NODE_GPIO_CLASS) {
		nl_laser_answered(n, m);
		return;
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
	} else if (n->steps[n->step].class_id == GPON_OLT_NODE_GPIO_CLASS && n->steps[n->step].inst) {
		n->laser = n->steps[n->step].len > NL_LASER_LEVEL && n->steps[n->step].contents[NL_LASER_LEVEL] ?
			   GPON_OLT_NODE_LASER_ON : GPON_OLT_NODE_LASER_OFF;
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
	nl_laser_sync(n);
	return nl_send_req(n, now_ms, tx);
}
