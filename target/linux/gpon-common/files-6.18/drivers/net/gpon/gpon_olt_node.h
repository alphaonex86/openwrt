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

struct gpon_olt_profile;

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
#define GPON_OLT_NODE_GEM_CLASS	0x5b	/* a GEM port: instance = its id */
#define GPON_OLT_NODE_GPIO_CLASS 0x69	/* a pin: instance 0 = the optical module's presence, the chip's pin = the laser */
#define GPON_OLT_NODE_TCONT_CLASS 0x8e	/* a T-CONT's bandwidth: instance = 0x100 + ONU index */
#define GPON_OLT_NODE_OMCI_CLASS 0x86	/* an ONU's OMCI: host Create (instance = its ONU-ID), node AVC = its answer */
#define GPON_OLT_NODE_EVENT_CLASS 0x87	/* the node's ONU state change: the host reads the ONU table again */
#define GPON_OLT_NODE_ONU_CLASS	0x88	/* the ONU table: an AVC per state change, Set to admit, MIB upload to list */
#define GPON_OLT_NODE_I2C_CLASS	0x8a	/* the PON module's I2C: a Create selects up to 20 offsets, a Get reads them */
#define GPON_OLT_NODE_I2C_MAX	20	/* bytes per read */
#define GPON_OLT_NODE_ALIVE_MS	6000
#define GPON_OLT_NODE_ONUS	128	/* ONU indexes 0..127, given by the host; the ONU-ID is the node's */
/* stock's numbers for the ONU at an index: its service T-CONT and GEM port */
#define GPON_OLT_NODE_ALLOC(index)	((u16)(((index) + 0x80) * 8 + ((index) < 0x40 ? 0 : 4)))
#define GPON_OLT_NODE_GEM(index)	((u16)((index) + 0x800))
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
	void (*onu_up)(void *sh, u16 index, const u8 sn[8]);	/* admitted and running on the PON */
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

enum gpon_olt_node_module {
	GPON_OLT_NODE_MODULE_UNKNOWN,	/* the node has not reported it */
	GPON_OLT_NODE_MODULE_INSERTED,
	GPON_OLT_NODE_MODULE_REMOVED,
};

enum gpon_olt_node_laser_state {
	GPON_OLT_NODE_LASER_UNKNOWN,	/* no answer from the node yet */
	GPON_OLT_NODE_LASER_ON,
	GPON_OLT_NODE_LASER_OFF,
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
	u8 sn[GPON_OLT_NODE_ONUS][8];	/* the serial an index was given to */
	u8 onu_id[GPON_OLT_NODE_ONUS];	/* the node's ONU-ID of an index that is up */
	u8 taken[GPON_OLT_NODE_ONUS / 8];	/* sn[] is set */
	u8 seen[GPON_OLT_NODE_ONUS / 8];	/* listed by the upload in progress */
	u8 up[GPON_OLT_NODE_ONUS / 8];	/* reported up to the host */
	u64 queue_full, omci_tx, omci_rx, onus_found, onus_up, onus_down;
	struct {			/* the PON module read asked by gpon_olt_node_i2c_read() */
		u8 addr, len;
		int rc;			/* -EINPROGRESS, then the bytes read or the error */
		u8 data[GPON_OLT_NODE_I2C_MAX];
	} i2c;
	u8 module;			/* the optical module, enum gpon_olt_node_module */
	u8 laser;			/* what the node accepted last, enum gpon_olt_node_laser_state */
	bool laser_off;			/* what the host wants: sent once ready until the node accepts or refuses it */
	bool laser_asked;		/* queued or in flight */
	bool laser_refused;		/* the node refused what the host wants: not asked again before a new switch */
	u16 laser_pin;			/* 0: the host has not given it, the laser is left to the boot table */
	const char *note;		/* an event the shell logs then clears: a refusal, a timeout, the node lost */
	char text[GPON_OLT_NODE_TEXT];	/* the node shell's last output line, when note says so */
};

/* -> 0, -EINVAL for a missing op */
int gpon_olt_node_init(struct gpon_olt_node *n, const struct gpon_olt_node_ops *ops, void *sh, const u8 host[6],
		       const struct gpon_olt_node_step *steps, unsigned int n_steps);
/* One G.988 baseline OMCI message (48 bytes, its CRC left to the node) to the ONU at @index.
 * -> 0, -ENOLINK when the node is not ready, -ENOSPC when the queue is full, -EINVAL for a bad index/length. */
int gpon_olt_node_omci_tx(struct gpon_olt_node *n, u16 index, const u8 *pdu, unsigned int len);
/* Open the service of the ONU at @index once its OMCI is done: its T-CONT up to @max_kbps, then its GEM port.
 * -> 0, -ENOLINK when the ONU is not up, -ENOSPC when the queue cannot hold both. */
int gpon_olt_node_service(struct gpon_olt_node *n, u16 index, u32 max_kbps);
/* Index @index's line profile, from gpon_olt_profile_default(): its T-CONT and GEM port, every VLAN passed as it is
 * (stock's default service: the node drops a frame tagged with a VID no service declares). */
void gpon_olt_node_profile(struct gpon_olt_profile *p, u16 index);
/* Ask @len bytes at @off of the PON module's EEPROM (@addr 0x50) or diagnostics (0x51), one read at a time.
 * -> 0, -ENOLINK when the node is not ready, -EBUSY while one is in flight, -ENOSPC when the queue is full, -EINVAL. */
int gpon_olt_node_i2c_read(struct gpon_olt_node *n, u8 addr, u8 off, unsigned int len);
/* -> the bytes read, copied to @buf; -EINPROGRESS; or, @buf untouched, -EIO (the node refused), -EPROTO (a short
 * answer), -ENOLINK (the node lost, or no read asked) */
int gpon_olt_node_i2c_result(const struct gpon_olt_node *n, u8 *buf);
/* The PON laser wanted on or off, on the node's pin @pin; n->laser is what the node made of it. */
void gpon_olt_node_laser(struct gpon_olt_node *n, u16 pin, bool on);
/* One frame from the node (@rx, @rx_len) or a tick (@rx NULL) at @now_ms.
 * -> the length of the frame to send now into @tx, 0 for none. */
unsigned int gpon_olt_node_poll(struct gpon_olt_node *n, const u8 *rx, unsigned int rx_len, u32 now_ms,
				u8 tx[GPON_OLT_NODE_TX_LEN]);

/* The kernel shell (gpon_olt_node_net.c): the session on @netdev with the chip's boot table. */
int gpon_olt_node_net_start(const char *netdev, const struct gpon_olt_node_step *steps, unsigned int n_steps);
extern const u16 gpon_olt_node_laser_pin;	/* the chip file's: without it the build does not link */

#endif /* GPON_OLT_NODE_H */
