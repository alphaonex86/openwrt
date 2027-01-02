// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CHIP */
#include <stddef.h>
#include "bus.h"
#include "rtl9607f_wifi_ring.h"
#include "cortina-ni-regs.h"

#define PORT		3			/* the QM sends ldpid 0x10 + n to CPU port n (PEW_LDPID) */
#define VOQ0		0
/* drain ring entry: word 0 the buffer (128-byte aligned) and flags, word 1 the length; the frame starts at FRAME_OFF */
#define ENT_BUF		0xffffff80u
#define ENT_WHOLE	0x50u			/* SOP | EOP */
#define ENT_LEN		0x3fffu
#define ENT_SWID_SHIFT	14			/* mdata, of which stock reads 6 bits back */
#define ENT_SWID_MASK	0x3f
#define FRAME_OFF	0x50
#define LEN_EXTRA	0x10
#define EPP_OFFSET	0xffffffu
/* LDMA channel */
#define LDMA_CMD	0x04
#define LDMA_DST	0x08
#define LDMA_SRC	0x0c			/* writing it queues the copy */
#define LDMA_CTRL	0x10
#define LDMA_QPTR	0x20
#define LDMA_USED	0x1f000000u
#define LDMA_ENABLE	0x80000000u
#define LDMA_RESET	0x10000000u
#define LDMA_POLLS	20000
/* FBM pool block: one store gives a 4 KiB buffer back, once the store port is open for that pool */
#define FBM_PORT	0x30
#define FBM_PORT_OPEN	(1u << 15 | 4)		/* pool 4, which QM pool EQ7 refills from */
#define FBM_PUSH	0x40
#define FBM_BUF_SIZE	4096u

#define ETH_ADDRS	12
#define FRAME_MIN	(ETH_ADDRS + 2)
#define FRAME_MAX	(PEW_BUF_WD - PEW_TMPL_HDR + ETH_ADDRS)
#define BACKLOG_MAX	(64 * 8)		/* bytes of drain ring kept waiting for TX buffers: the QM pool is shared */
#define BD_HW_IDX(v)	(((v) >> 16) & 0xfff)

_Static_assert(((PEW_SLOTS - 1) << PEW_MDATA_SLOT_SHIFT) <= ENT_SWID_MASK, "a slot past the id a drain entry carries");

#define SHARED(w, field)	((w)->shared + offsetof(struct pew_shared, field))

struct wtx_job {
	u32 buf;		/* TX buffer, or PEW_BUFS + exception buffer */
	u32 meta;		/* exception: its ring word */
};

struct wtx_pass {		/* one VOQ's turn */
	u32 pause, exc_rp;	/* the host's words, read once */
	u32 bds, excs, jobs;	/* TXBDs left, exceptions and copies so far */
	struct wtx_job job[WTX_BATCH];
};

static u32 buf_addr(const struct wtx *w, u32 buf)
{
	return w->chunk[buf / PEW_CHUNK_BUFS] + (buf % PEW_CHUNK_BUFS) * PEW_BUF_SIZE;
}

static void copy_start(const struct wtx *w, u32 dst, u32 src, u32 len)
{
	mmio_write(w->ldma + LDMA_DST, dst);
	mmio_write(w->ldma + LDMA_CMD, len - 1);
	mmio_write(w->ldma + LDMA_SRC, src);
}

/* -> 0 once every queued copy is in memory: nothing queued, and as many ended as started */
static int copy_wait(const struct wtx *w)
{
	for (u32 i = 0; i < LDMA_POLLS; i++) {
		u32 v = mmio_read(w->ldma + LDMA_QPTR);

		if (!(v & LDMA_USED) && !(((v >> 8) ^ v) & 0xff))
			return 0;
	}
	mmio_write(w->ldma + LDMA_CTRL, LDMA_RESET);
	(void)mmio_read(w->ldma + LDMA_CTRL);
	mmio_write(w->ldma + LDMA_CTRL, LDMA_ENABLE);
	return -1;
}

static void buf_free(struct wtx *w, u32 buf)
{
	w->slot[w->buf_slot[buf]].inflight--;
	w->buf_slot[buf] = PEW_SLOTS;
	w->free[w->nfree++] = buf;
}

static void release(struct wtx *w)
{
	u32 wp = mmio_read(SHARED(w, rel_wp));

	if (wp - w->rel_rp > PEW_REL_COUNT) {	/* the host never gets there: more than every buffer */
		w->count[WTX_BAD_RELEASE]++;
		w->rel_rp = wp;
	}
	for (; w->rel_rp != wp; w->rel_rp++) {
		u32 i = w->rel_rp % PEW_REL_COUNT;
		u32 buf = mmio_read(SHARED(w, rel) + (i & ~1u) * 2) >> (16 * (i & 1)) & 0xffff;

		if (buf >= PEW_BUFS || w->buf_slot[buf] == PEW_SLOTS) {
			w->count[WTX_BAD_RELEASE]++;
			continue;
		}
		buf_free(w, buf);
		w->count[WTX_RELEASED]++;
	}
}

/* A buffer keeps its template from one frame to the next: only a new one is written whole. */
static void template_write(const struct wtx_slot *s, u32 at, u32 buf)
{
	u32 wd = at + PEW_BUF_WD, i;

	for (i = 0; i < PEW_TMPL_HDR / 4; i++)
		mmio_write(at + 4 * i, s->hdr[i]);
	for (i = 0; i < PEW_WD_WORDS; i++)
		mmio_write(wd + 4 * i, s->wd[i]);
	mmio_write(wd + 56, PEW_WP_VALID | PEW_SEQ_BASE | buf);
	mmio_write(wd + 60, 0);
	mmio_write(wd + 68, at >> 16);
}

/* The Ethernet frame at @src becomes the 802.11 frame in @buf: the addresses change place, the rest is copied. */
static void frame_build(struct wtx *w, struct wtx_slot *s, u32 buf, u32 src, u32 len)
{
	u32 at = buf_addr(w, buf), wd = at + PEW_BUF_WD, size = PEW_TMPL_HDR + len - ETH_ADDRS;
	u32 sa_lo = mmio_read(src + 4) >> 16, sa_hi = mmio_read(src + 8);

	copy_start(w, at + PEW_TMPL_HDR, src + ETH_ADDRS, len - ETH_ADDRS);
	if (w->buf_gen[buf] != s->gen) {
		template_write(s, at, buf);
		w->buf_gen[buf] = s->gen;
	}
	mmio_write(at + 16, sa_lo | sa_hi << 16);		/* address 3 = the source */
	mmio_write(at + 20, sa_hi >> 16 | s->seq << 20);
	mmio_write(wd + 8, (s->wd[2] & ~PEW_WD2_PKT_SIZE) | size);
	mmio_write(wd + 12, (s->wd[3] & ~PEW_WD3_SEQ) | s->seq);
	mmio_write(wd + 16, (s->wd[4] & ~(~0u << PEW_WD4_PN_SHIFT)) | s->pn_lo << PEW_WD4_PN_SHIFT);
	mmio_write(wd + 20, s->pn_lo >> 16 | s->pn_hi << 16);
	mmio_write(wd + 64, PEW_AI_LAST | size | at << 16);
	s->seq = (s->seq + 1) & PEW_WD3_SEQ;
	if (!++s->pn_lo)
		s->pn_hi++;
}

static u32 bd_room(struct wtx *w, u32 want)
{
	u32 room = (w->bd_rp + w->txbd_num - w->bd_wp - 1) % w->txbd_num;

	if (room < want) {
		w->bd_rp = BD_HW_IDX(mmio_read(w->doorbell)) % w->txbd_num;
		room = (w->bd_rp + w->txbd_num - w->bd_wp - 1) % w->txbd_num;
	}
	return room;
}

/* No station may take every buffer while another is served. */
static int slot_over(const struct wtx *w, const struct wtx_slot *s)
{
	return w->nslots > 1 && s->inflight >= PEW_BUFS * 3 / 4;
}

/* The frames copied: their descriptors to the radio, the others to the host's exception ring. */
static void publish(struct wtx *w, const struct wtx_job *job, u32 n)
{
	u32 bd = w->bd_wp, exc = w->exc_wp;

	if (copy_wait(w)) {
		for (u32 i = 0; i < n; i++)
			if (job[i].buf < PEW_BUFS)
				buf_free(w, job[i].buf);
		w->count[WTX_DROP_LDMA] += n;
		return;
	}
	for (u32 i = 0; i < n; i++) {
		if (job[i].buf < PEW_BUFS) {
			mmio_write(w->txbd + 8 * bd, PEW_WD_LEN | PEW_BD_LAST << 16);
			mmio_write(w->txbd + 8 * bd + 4, buf_addr(w, job[i].buf) + PEW_BUF_WD);
			bd = (bd + 1) % w->txbd_num;
			w->count[WTX_SENT]++;
		} else {
			mmio_write(SHARED(w, exc) + 4 * (exc++ % PEW_EXC_BUFS), job[i].meta);
			w->count[WTX_EXC]++;
		}
	}
	wmb();
	if (bd != w->bd_wp) {
		w->bd_wp = bd;
		mmio_write16(w->doorbell, bd);
	}
	if (exc != w->exc_wp) {
		w->exc_wp = exc;
		mmio_write(SHARED(w, exc_wp), exc);
	}
}

/* One frame of a drain ring -> 1 consumed, 0 it stays queued. */
static int take(struct wtx *w, struct wtx_pass *p, u32 ent0, u32 ent1, u32 backlog)
{
	u32 src = (ent0 & ENT_BUF) + FRAME_OFF, len = ent1 & ENT_LEN;
	u32 slot = ent1 >> (ENT_SWID_SHIFT + PEW_MDATA_SLOT_SHIFT) & (PEW_SLOTS - 1);
	struct wtx_slot *s = &w->slot[slot];
	struct wtx_job *job = &p->job[p->jobs];

	if ((ent0 & ENT_WHOLE) != ENT_WHOLE || len < FRAME_MIN + LEN_EXTRA || len > FRAME_MAX + LEN_EXTRA) {
		w->count[WTX_DROP_BAD]++;
		return 1;
	}
	len -= LEN_EXTRA;
	if (!s->on || p->pause & 1u << slot) {
		u32 at = w->exc_wp + p->excs;

		if (at - p->exc_rp >= PEW_EXC_BUFS) {
			w->count[WTX_DROP_EXC_FULL]++;
			return 1;
		}
		job->buf = PEW_BUFS + at % PEW_EXC_BUFS;
		job->meta = len | slot << 16;
		copy_start(w, buf_addr(w, job->buf), src, len);
		p->excs++;
		p->jobs++;
		return 1;
	}
	if (!w->nfree || !p->bds || slot_over(w, s)) {
		if (backlog <= BACKLOG_MAX)
			return 0;
		w->count[WTX_DROP_FULL]++;
		return 1;
	}
	job->buf = w->free[--w->nfree];
	w->buf_slot[job->buf] = slot;
	s->inflight++;
	frame_build(w, s, job->buf, src, len);
	p->bds--;
	p->jobs++;
	return 1;
}

/* The ring entries up to @to are done with: the QM may reuse them, then their buffers. At most WTX_BATCH of them. */
static void entries_done(struct wtx *w, u32 q, u32 to)
{
	struct wtx_voq *v = &w->voq[q];
	u32 buf[WTX_BATCH], n = 0;

	for (; v->rd != to; v->rd = (v->rd + 8) % v->bytes)
		buf[n++] = mmio_read(v->ring + v->rd) & -FBM_BUF_SIZE;
	wmb();
	mmio_write(w->qm + CA_NI_QM_EPP64_RDPTR(PORT, VOQ0 + q), to);
	while (n--)
		mmio_write(w->fbm + FBM_PUSH, buf[n]);
}

static u32 voq_poll(struct wtx *w, u32 q)
{
	struct wtx_voq *v = &w->voq[q];
	u32 wr = mmio_read(w->qm + CA_NI_QM_EPP64_WRPTR(PORT, VOQ0 + q)) & EPP_OFFSET, n = 0, rd = v->rd;
	struct wtx_pass p;

	if (wr == rd)
		return 0;
	if (!w->run) {
		for (; rd != wr && n < WTX_BATCH; n++)
			rd = (rd + 8) % v->bytes;
		w->count[WTX_DROP_STOPPED] += n;
		entries_done(w, q, rd);
		return n;
	}
	p.pause = mmio_read(SHARED(w, pause));
	p.exc_rp = mmio_read(SHARED(w, exc_rp));
	p.bds = bd_room(w, WTX_BATCH);
	p.excs = p.jobs = 0;
	while (rd != wr && n < WTX_BATCH &&
	       take(w, &p, mmio_read(v->ring + rd), mmio_read(v->ring + rd + 4), (wr + v->bytes - rd) % v->bytes)) {
		rd = (rd + 8) % v->bytes;
		n++;
	}
	if (p.jobs)
		publish(w, p.job, p.jobs);
	w->count[WTX_IN] += n;
	if (n)
		entries_done(w, q, rd);
	return n;
}

u32 wtx_poll(struct wtx *w)
{
	u32 n = 0;

	if (w->run)
		release(w);
	for (u32 q = WTX_VOQS; q--;)		/* VO first */
		n += voq_poll(w, q);
	return n;
}

static u32 start(struct wtx *w, const struct pew_msg *m)
{
	u32 i;

	if (w->run || !m->start.doorbell || !m->start.txbd || !m->start.shared || m->start.txbd_num <= WTX_BATCH ||
	    m->start.txbd_num > 0xfff)
		return 1;
	for (i = 0; i < PEW_CHUNKS; i++) {
		if (!m->start.chunk[i])
			return 1;
		w->chunk[i] = m->start.chunk[i];
	}
	w->doorbell = m->start.doorbell;
	w->txbd = m->start.txbd;
	w->txbd_num = m->start.txbd_num;
	w->shared = m->start.shared;
	i = mmio_read(w->doorbell);
	w->bd_wp = (i & 0xfff) % w->txbd_num;
	w->bd_rp = BD_HW_IDX(i) % w->txbd_num;
	w->rel_rp = mmio_read(SHARED(w, rel_wp));
	w->exc_wp = mmio_read(SHARED(w, exc_wp));
	for (i = 0; i < PEW_BUFS; i++) {
		w->free[i] = i;
		w->buf_slot[i] = PEW_SLOTS;
		w->buf_gen[i] = 0;
	}
	w->nfree = PEW_BUFS;
	w->nslots = 0;
	for (i = 0; i < PEW_SLOTS; i++)
		w->slot[i].on = w->slot[i].inflight = 0;
	mmio_write(w->ldma + LDMA_CTRL, LDMA_ENABLE);
	w->run = 1;
	return 0;
}

static u32 sta_set(struct wtx *w, const struct pew_msg *m)
{
	struct wtx_slot *s;
	u32 i;

	if (!w->run || m->sta.slot >= PEW_SLOTS || w->slot[m->sta.slot].on)
		return 1;
	s = &w->slot[m->sta.slot];
	for (i = 0; i < PEW_TMPL_HDR / 4; i++)
		s->hdr[i] = m->sta.hdr[i];
	for (i = 0; i < PEW_WD_WORDS; i++)
		s->wd[i] = m->sta.wd[i];
	s->seq = m->sta.seq & PEW_WD3_SEQ;
	s->pn_lo = m->sta.pn_lo;
	s->pn_hi = m->sta.pn_hi;
	w->gen = w->gen % 0xffff + 1;
	for (i = 0; i < PEW_BUFS; i++)			/* a generation number coming back */
		if (w->buf_gen[i] == w->gen)
			w->buf_gen[i] = 0;
	s->gen = w->gen;
	s->on = 1;
	w->nslots++;
	return 0;
}

u32 wtx_request(struct wtx *w, const struct pew_msg *m, u32 len)
{
	if (len < sizeof(*m))
		return 1;
	switch (m->type) {
	case PEW_START:
		return start(w, m);
	case PEW_STOP:
		w->run = 0;
		return 0;
	case PEW_STA_SET:
		return sta_set(w, m);
	case PEW_STA_DEL:
		if (m->sta.slot >= PEW_SLOTS)
			return 1;
		if (w->slot[m->sta.slot].on) {
			w->slot[m->sta.slot].on = 0;
			w->nslots--;
		}
		return 0;
	}
	return 1;
}

void wtx_init(struct wtx *w, const struct wtx_res *r)
{
	w->qm = r->qm;
	w->ldma = r->ldma;
	w->fbm = r->fbm;
	w->count = r->count;
	w->run = 0;
	w->gen = 0;
	for (u32 q = 0; q < WTX_VOQS; q++) {
		struct wtx_voq *v = &w->voq[q];

		v->ring = mmio_read(w->qm + CA_NI_QM_EPP64_PADDR_START(PORT, VOQ0 + q));
		v->bytes = q ? 0xd0 * 8 : 0x190 * 8;	/* the FIFO profiles the host programs for these VOQs */
		v->rd = mmio_read(w->qm + CA_NI_QM_EPP64_RDPTR(PORT, VOQ0 + q)) & EPP_OFFSET;
	}
	if (mmio_read(w->fbm + FBM_PORT) & 1u << 15)
		return;				/* this core restarted: the pool has its buffers */
	mmio_write(w->fbm + FBM_PORT, FBM_PORT_OPEN);
	for (u32 i = 0; i < r->pool_bufs; i++)
		mmio_write(w->fbm + FBM_PUSH, r->pool + i * FBM_BUF_SIZE);
}
