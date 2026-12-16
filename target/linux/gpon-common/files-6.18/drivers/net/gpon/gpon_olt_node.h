/* SPDX-License-Identifier: GPL-2.0-or-later */
/* TIER: CORE */
/*
 * gpon_olt_node.h -- an OLT host's link to its PON node (the chip that runs the PON MAC, reached over Ethernet):
 * the tunnel frames, the node's messages in G.988 framing (TCI, MT, device id, class, instance, contents), and one
 * request/reply session matched by TCI that discovers the node and replays the chip's boot configuration table.
 * Byte math only: no MMIO, lock, allocator, sleep or clock (time is an input), host-testable. Facts:
 * docs/devices/olt/port/G01-PON-NODE.md "Stage 2 facts".
 */
#ifndef GPON_OLT_NODE_H
#define GPON_OLT_NODE_H

#include <linux/types.h>

#define GPON_OLT_NODE_ETH_P	0x88b6
#define GPON_OLT_NODE_TX_LEN	264	/* a host request; the discovery is 260 */
#define GPON_OLT_NODE_RX_MIN	0x28	/* a node frame holds at least the type, 8 bytes and the message header */
#define GPON_OLT_NODE_TEXT	128	/* one node shell output line, kept for the log */

#define GPON_OLT_NODE_AR	0x40
#define GPON_OLT_NODE_CREATE	(GPON_OLT_NODE_AR | 0x04)
#define GPON_OLT_NODE_DELETE	(GPON_OLT_NODE_AR | 0x06)
#define GPON_OLT_NODE_SET	(GPON_OLT_NODE_AR | 0x08)
#define GPON_OLT_NODE_GET	(GPON_OLT_NODE_AR | 0x09)
#define GPON_OLT_NODE_MIB_UPLOAD (GPON_OLT_NODE_AR | 0x0d)
#define GPON_OLT_NODE_SHELL_CLASS 0x07	/* instance 0: the node shell on/off, 1: one command line (u8 length + text) */
#define GPON_OLT_NODE_ALIVE_CLASS 0x04	/* the host's periodic Get, every GPON_OLT_NODE_ALIVE_MS */
#define GPON_OLT_NODE_OMCI_CLASS 0x86	/* an ONU's OMCI: host Create (instance = ONU index), node AVC = its answer */
#define GPON_OLT_NODE_EVENT_CLASS 0x87	/* the node's ONU state change: the host reads the ONU table again */
#define GPON_OLT_NODE_ONU_CLASS	0x88	/* the ONU table: an AVC for a serial found, Set to admit, MIB upload to list */
#define GPON_OLT_NODE_ALIVE_MS	6000
#define GPON_OLT_NODE_ONUS	128	/* ONU indexes 0..127 on the node */
#define GPON_OLT_NODE_QUEUE	32	/* host requests waiting for the one in flight */
#define GPON_OLT_NODE_CONTENTS	(GPON_OLT_NODE_TX_LEN - 0x20)

enum gpon_olt_node_type {
	GPON_OLT_NODE_DISCOVER = 1,	/* host broadcast */
	GPON_OLT_NODE_FOUND = 2,	/* the node's answer: its MAC, its device id in the low nibble */
	GPON_OLT_NODE_REQUEST = 3,	/* host -> node message */
	GPON_OLT_NODE_MESSAGE = 4,	/* node -> host message: a reply or an autonomous one */
};

/* One boot configuration step: an ME message, or (shell) one node shell command line. */
struct gpon_olt_node_step {
	u8 mt;
	u16 class_id;
	u16 inst;
	u8 len;
	const u8 *contents;
	const char *shell;
};

#define GPON_OLT_NODE_ME(m, c, i, ...) { .mt = (m), .class_id = (c), .inst = (i), \
	.len = sizeof((const u8[]){ __VA_ARGS__ }), .contents = (const u8[]){ __VA_ARGS__ } }
#define GPON_OLT_NODE_SHELL(line) { .mt = GPON_OLT_NODE_SET, .class_id = GPON_OLT_NODE_SHELL_CLASS, .inst = 1, \
	.shell = (line) }

struct gpon_olt_node_msg {
	u8 type;
	const u8 *src;
	u16 tci;
	u8 mt;
	u8 dev_id;
	u16 class_id;
	u16 inst;
	const u8 *contents;	/* from +0x20 to the frame end */
	unsigned int len;
};

/* -> 0 with @m filled, -EPROTO for a frame that is not a node link frame (too short, unknown type) */
int gpon_olt_node_parse(const u8 *frame, unsigned int len, struct gpon_olt_node_msg *m);
/* -> the frame length (260) */
unsigned int gpon_olt_node_discover(u8 frame[GPON_OLT_NODE_TX_LEN], const u8 host[6]);
/* -> the frame length (264), 0 when @len does not fit */
unsigned int gpon_olt_node_request(u8 frame[GPON_OLT_NODE_TX_LEN], const u8 node[6], const u8 host[6], u16 tci,
				   u8 mt, u16 class_id, u16 inst, const u8 *contents, unsigned int len);

/* What the host decides and receives: every op is mandatory (gpon_olt_node_init refuses a NULL one). */
struct gpon_olt_node_ops {
	bool (*admit)(void *sh, const u8 sn[8]);		/* a serial the node found: admit it? */
	void (*onu_up)(void *sh, u16 index, const u8 sn[8]);	/* admitted and in the node's table */
	void (*onu_down)(void *sh, u16 index);		/* gone from the table, or the node lost */
	void (*omci_rx)(void *sh, u16 index, const u8 *pdu, unsigned int len);
};

struct gpon_olt_node_req {
	u8 mt;
	u16 class_id;
	u16 inst;
	u8 len;
	u8 contents[GPON_OLT_NODE_CONTENTS];
};

enum gpon_olt_node_state {
	GPON_OLT_NODE_SEEKING,		/* discovery sent, no node yet */
	GPON_OLT_NODE_CONFIGURING,	/* replaying the boot configuration */
	GPON_OLT_NODE_READY,		/* every boot step answered */
};

struct gpon_olt_node {
	const struct gpon_olt_node_ops *ops;
	void *sh;
	const struct gpon_olt_node_step *steps;
	unsigned int n_steps;
	u8 host[6];
	u8 node[6];
	u8 dev_id;
	u8 state;
	unsigned int step;		/* the boot step in flight or next */
	u16 seq;			/* the last TCI's sequence (TCI = 0x8000 | seq) */
	bool waiting;
	unsigned int tries;
	u32 sent_ms;
	u64 tx, replies, refused, timeouts, lost, stray, avc, shell_lines;
	struct gpon_olt_node_req q[GPON_OLT_NODE_QUEUE];	/* after the boot: a ring, one request in flight */
	unsigned int q_head, q_len;
	struct gpon_olt_node_req cur;	/* the request in flight (retried as is) */
	bool cur_is_req;		/* in flight: cur, not a boot step */
	u32 alive_ms;
	u16 upload_left, upload_seq;	/* the ONU table's MIB upload in progress */
	bool upload_again;		/* a change came during the upload: read it again after */
	u8 sn[GPON_OLT_NODE_ONUS][8];	/* the serial on each index the table listed */
	u8 seen[GPON_OLT_NODE_ONUS / 8];	/* listed by the upload in progress */
	u8 up[GPON_OLT_NODE_ONUS / 8];	/* reported up to the host */
	u64 queue_full, omci_tx, omci_rx, onus_found, onus_up, onus_down;
	const char *note;		/* an event the shell logs then clears: a refusal, a timeout, the node lost */
	char text[GPON_OLT_NODE_TEXT];	/* the node shell's last output line, when note says so */
};

/* -> 0, -EINVAL for a missing op */
int gpon_olt_node_init(struct gpon_olt_node *n, const struct gpon_olt_node_ops *ops, void *sh, const u8 host[6],
		       const struct gpon_olt_node_step *steps, unsigned int n_steps);
/* One G.988 baseline OMCI message (48 bytes, its CRC left to the node) to the ONU at @index.
 * -> 0, -ENOLINK when the node is not ready, -ENOSPC when the queue is full, -EINVAL for a bad index/length. */
int gpon_olt_node_omci_tx(struct gpon_olt_node *n, u16 index, const u8 *pdu, unsigned int len);
/* One frame from the node (@rx, @rx_len) or a tick (@rx NULL) at @now_ms.
 * -> the length of the frame to send now into @tx, 0 for none. */
unsigned int gpon_olt_node_poll(struct gpon_olt_node *n, const u8 *rx, unsigned int rx_len, u32 now_ms,
				u8 tx[GPON_OLT_NODE_TX_LEN]);

/* The kernel shell (gpon_olt_node_net.c): the session on @netdev with the chip's boot table. */
int gpon_olt_node_net_start(const char *netdev, const struct gpon_olt_node_step *steps, unsigned int n_steps);

#endif /* GPON_OLT_NODE_H */
