/* SPDX-License-Identifier: GPL-2.0 */
/* TIER: CORE */
/* The A-MPDU receive reorder window of one (station, TID) block-ack session (IEEE 802.11-2020
 * 10.25.6): frames leave in sequence order, each once. Kernel-free, so the host test runs the
 * shipping code; the caller holds the lock and hands frames on through emit(). */
#ifndef _BA_REORDER_H
#define _BA_REORDER_H

#define BA_SN_MASK		0xfff
#define BA_SN_HALF		0x800
#define BA_REORDER_SLOTS	64	/* an HT session's largest window; divides 4096 */

typedef void (*ba_reorder_emit)(void *ctx, void *frame, bool keep);

struct ba_reorder {
	u16 head;	/* the sequence number owed next */
	u16 size;	/* the window the peer agreed, <= BA_REORDER_SLOTS */
	u16 stored;
	void *frame[BA_REORDER_SLOTS];
	u32 arrived[BA_REORDER_SLOTS];
};

static inline u16 ba_sn_sub(u16 a, u16 b)
{
	return (a - b) & BA_SN_MASK;
}

static inline void ba_reorder_init(struct ba_reorder *r, u16 ssn, u16 buf_size)
{
	memset(r, 0, sizeof(*r));
	r->head = ssn & BA_SN_MASK;
	r->size = buf_size && buf_size < BA_REORDER_SLOTS ? buf_size : BA_REORDER_SLOTS;
}

static inline void ba_reorder_release_run(struct ba_reorder *r, ba_reorder_emit emit, void *ctx)
{
	void **slot;

	while (r->stored && *(slot = &r->frame[r->head % BA_REORDER_SLOTS])) {
		emit(ctx, *slot, true);
		*slot = NULL;
		r->stored--;
		r->head = (r->head + 1) & BA_SN_MASK;
	}
}

/* The head moves on to `to`: the frames it passes leave, the holes are given up. */
static inline void ba_reorder_move_head(struct ba_reorder *r, u16 to, ba_reorder_emit emit, void *ctx)
{
	to &= BA_SN_MASK;	/* an unmasked target is never met: the walk would not end */
	while (r->stored && r->head != to) {
		void **slot = &r->frame[r->head % BA_REORDER_SLOTS];

		if (*slot) {
			emit(ctx, *slot, true);
			*slot = NULL;
			r->stored--;
		}
		r->head = (r->head + 1) & BA_SN_MASK;
	}
	r->head = to;
	ba_reorder_release_run(r, emit, ctx);
}

static inline void ba_reorder_insert(struct ba_reorder *r, u16 sn, void *frame, u32 now,
				      ba_reorder_emit emit, void *ctx)
{
	void **slot;

	sn &= BA_SN_MASK;
	if (ba_sn_sub(sn, r->head) >= BA_SN_HALF) {
		emit(ctx, frame, false);	/* behind the window: late or a retry already passed */
		return;
	}
	if (ba_sn_sub(sn, r->head) >= r->size)
		ba_reorder_move_head(r, (sn - r->size + 1) & BA_SN_MASK, emit, ctx);
	slot = &r->frame[sn % BA_REORDER_SLOTS];
	if (*slot) {
		emit(ctx, frame, false);	/* a retry of a frame already held */
		return;
	}
	*slot = frame;
	r->arrived[sn % BA_REORDER_SLOTS] = now;
	r->stored++;
	ba_reorder_release_run(r, emit, ctx);
}

/* A BlockAckReq: the originator gave up everything before ssn. */
static inline void ba_reorder_bar(struct ba_reorder *r, u16 ssn, ba_reorder_emit emit, void *ctx)
{
	if (ba_sn_sub(ssn, r->head) < BA_SN_HALF)
		ba_reorder_move_head(r, ssn, emit, ctx);
}

/* Each hole whose next held frame waited `timeout` is given up. -> frames still held. */
static inline u16 ba_reorder_expire(struct ba_reorder *r, u32 now, u32 timeout,
				     ba_reorder_emit emit, void *ctx)
{
	while (r->stored) {
		u16 sn = r->head;
		unsigned int i;

		for (i = 0; i < r->size && !r->frame[sn % BA_REORDER_SLOTS]; i++)
			sn = (sn + 1) & BA_SN_MASK;
		if (i == r->size) {
			r->stored = 0;	/* the count lost its frames: nothing is held */
			break;
		}
		if ((s32)(now - r->arrived[sn % BA_REORDER_SLOTS]) < (s32)timeout)
			break;
		ba_reorder_move_head(r, sn, emit, ctx);
	}
	return r->stored;
}

/* The session ends: every held frame is handed back, delivered or not. */
static inline void ba_reorder_flush(struct ba_reorder *r, bool keep, ba_reorder_emit emit, void *ctx)
{
	unsigned int i;

	for (i = 0; i < BA_REORDER_SLOTS; i++) {
		if (r->frame[i]) {
			emit(ctx, r->frame[i], keep);
			r->frame[i] = NULL;
		}
	}
	r->stored = 0;
}

#endif