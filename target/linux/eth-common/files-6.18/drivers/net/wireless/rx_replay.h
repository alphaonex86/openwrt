/* SPDX-License-Identifier: GPL-2.0 */
/* TIER: CORE */
/* The duplicate and replay checks of a station's received unicast data (IEEE 802.11-2020
 * 10.3.2.14.3, 12.5.3.4.4): done in the driver, mac80211 is told so (DUP_VALIDATED, PN_VALIDATED)
 * and keeps its fast RX path. Kernel-free, so the host test runs the shipping code. */
#ifndef _RX_REPLAY_H
#define _RX_REPLAY_H

#define RX_REPLAY_QUEUES	17	/* the 16 TIDs, then non-QoS data: mac80211's numbering */
#define RX_CCMP_HDR_LEN		8
#define RX_CCMP_EXT_IV		0x20

struct rx_replay {
	u64 pn[RX_REPLAY_QUEUES];	/* the last accepted CCMP packet number */
	u16 seq_ctrl[RX_REPLAY_QUEUES];	/* the last sequence control, a retry repeating it is a duplicate */
	u8 keyidx;
	bool ccmp;			/* a CCMP pairwise key is installed: the counters are its */
};

static inline void rx_replay_init(struct rx_replay *r)
{
	memset(r, 0, sizeof(*r));
	memset(r->seq_ctrl, 0xff, sizeof(r->seq_ctrl));	/* no first frame matches: a retried one is kept */
}

/* A new pairwise key starts its counters from zero. */
static inline void rx_replay_rekey(struct rx_replay *r, bool ccmp, u8 keyidx)
{
	memset(r->pn, 0, sizeof(r->pn));
	r->ccmp = ccmp;
	r->keyidx = keyidx;
}

/* -> true for a duplicate: a retry carrying the last sequence control of its queue. */
static inline bool rx_replay_dup(struct rx_replay *r, unsigned int q, u16 seq_ctrl, bool retry)
{
	if (retry && r->seq_ctrl[q] == seq_ctrl)
		return true;
	r->seq_ctrl[q] = seq_ctrl;
	return false;
}

/* The CCMP header at @iv -> its packet number, false when it is none of the installed key's. */
static inline bool rx_replay_ccmp_pn(const struct rx_replay *r, const u8 *iv, u64 *pn)
{
	if (!r->ccmp || !(iv[3] & RX_CCMP_EXT_IV) || (iv[3] >> 6) != r->keyidx)
		return false;
	*pn = (u64)iv[0] | (u64)iv[1] << 8 | (u64)iv[4] << 16 | (u64)iv[5] << 24 |
	      (u64)iv[6] << 32 | (u64)iv[7] << 40;
	return true;
}

/* -> true when @pn is past the last one of its queue, which it becomes; false for a replay. */
static inline bool rx_replay_pn_fresh(struct rx_replay *r, unsigned int q, u64 pn)
{
	if (pn <= r->pn[q])
		return false;
	r->pn[q] = pn;
	return true;
}

#endif
