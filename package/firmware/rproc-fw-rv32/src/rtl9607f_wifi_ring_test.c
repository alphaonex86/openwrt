// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CHIP */
/* Host test of rtl9607f_wifi_ring.c (make host-test: ASan + UBSan) on a model of its bus: QM pointers, drain rings, the LDMA
 * channel, the radio's TX ring and the memory it lends. The model checks what the hardware would read. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>
#include "bus.h"
#include "rtl9607f_wifi_ring.h"
#include "cortina-ni-regs.h"

#define QM	0xf4300000u
#define LDMA	0x90301240u
#define DLM	0x9081de00u
#define DDR	0x10000000u
#define DDR_LEN	0x1d0000u
#define BELL	0xa0401068u
#define FBM	0x90300d00u
#define SHARED	DDR
#define TXBD	(DDR + 0x2000)
#define CHUNKS	(DDR + 0x10000)		/* 18 x 64 KiB */
#define NIBUF	(DDR + 0x180000)	/* the QM pool: 4 KiB each */
#define NIBUFS	80
#define TXBDS	32

static u8 ddr[DDR_LEN], dlm[0x2200];
static u32 wr[4], rd[4], bell_host, bell_chip, ldma_src, ldma_dst, ldma_cmd, ldma_stuck, ldma_on, copies, copies_max;
static u32 count[WTX_COUNTS];
static u32 fbm_port, fbm[NIBUFS], fbm_n;		/* the FBM pool: free QM buffers */
static u8 fbm_in[NIBUFS];
static struct wtx w;
static int fails;

#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __func__, __LINE__, #c); fails++; } } while (0)

static u8 *mem(u32 a, u32 n)
{
	if (a >= DDR && a + n <= DDR + DDR_LEN)
		return ddr + (a - DDR);
	if (a >= DLM && a + n <= DLM + sizeof(dlm))
		return dlm + (a - DLM);
	printf("FAIL access at 0x%08x\n", a);
	exit(1);
}

static u32 g32(u32 a) { u32 v; memcpy(&v, mem(a, 4), 4); return v; }
static void p32(u32 a, u32 v) { memcpy(mem(a, 4), &v, 4); }

u32 mmio_read(u32 a)
{
	for (u32 q = 0; q < 4; q++) {
		if (a == QM + CA_NI_QM_EPP64_WRPTR(3, q))
			return wr[q];
		if (a == QM + CA_NI_QM_EPP64_RDPTR(3, q))
			return rd[q];
		if (a == QM + CA_NI_QM_EPP64_PADDR_START(3, q))
			return DLM + (q ? 0xc80 + (q - 1) * 0x680 : 0);
	}
	if (a == BELL)
		return bell_chip << 16 | bell_host;
	if (a == LDMA + 0x20)
		return ldma_stuck ? 0x01000100 : 0;
	if (a == LDMA + 0x10)
		return 0;
	if (a == FBM + 0x30)
		return fbm_port;
	return g32(a);
}

void mmio_write(u32 a, u32 v)
{
	for (u32 q = 0; q < 4; q++)
		if (a == QM + CA_NI_QM_EPP64_RDPTR(3, q)) {
			rd[q] = v;
			copies = 0;
			return;
		}
	switch (a) {
	case LDMA + 0x04: ldma_cmd = v; return;
	case LDMA + 0x08: ldma_dst = v; return;
	case LDMA + 0x0c:
		ldma_src = v;
		CHECK(ldma_on);
		if (++copies > copies_max)
			copies_max = copies;
		memcpy(mem(ldma_dst, ldma_cmd + 1), mem(ldma_src, ldma_cmd + 1), ldma_cmd + 1);
		return;
	case LDMA + 0x10: ldma_on = v >> 31; return;
	case FBM + 0x30: fbm_port = v; return;
	case FBM + 0x40:
		CHECK(fbm_port == 0x8004 && v % 4096 == 0);
		v = (v - NIBUF) / 4096;
		CHECK(v < NIBUFS && !fbm_in[v]);		/* never the same buffer twice */
		if (v < NIBUFS && !fbm_in[v]) {
			fbm_in[v] = 1;
			fbm[fbm_n++] = NIBUF + v * 4096;
		}
		return;
	}
	p32(a, v);
}

void mmio_write16(u32 a, u16 v)
{
	CHECK(a == BELL && v < TXBDS);
	bell_host = v;
}

void wmb(void) { }

static struct pew_msg msg_start(void)
{
	struct pew_msg m = { .type = PEW_START };

	m.start.doorbell = BELL;
	m.start.txbd = TXBD;
	m.start.txbd_num = TXBDS;
	m.start.shared = SHARED;
	for (u32 i = 0; i < PEW_CHUNKS; i++)
		m.start.chunk[i] = CHUNKS + i * PEW_CHUNK_BUFS * PEW_BUF_SIZE;
	return m;
}

static struct pew_msg msg_sta(u32 slot, u32 seq, u32 pn_lo, u32 pn_hi)
{
	struct pew_msg m = { .type = PEW_STA_SET };

	m.sta.slot = slot;
	m.sta.seq = seq;
	m.sta.pn_lo = pn_lo;
	m.sta.pn_hi = pn_hi;
	for (u32 i = 0; i < 8; i++)
		m.sta.hdr[i] = 0xb0000000 | slot << 16 | i;
	for (u32 i = 0; i < PEW_WD_WORDS; i++)
		m.sta.wd[i] = 0xa5a5c000 | slot << 8 | i;
	return m;
}

static const struct wtx_res res = {
	.qm = QM, .ldma = LDMA, .fbm = FBM, .pool = NIBUF, .pool_bufs = NIBUFS, .count = count
};

static void reset(void)
{
	memset(ddr, 0, sizeof(ddr));
	memset(dlm, 0, sizeof(dlm));
	memset(wr, 0, sizeof(wr));
	memset(count, 0, sizeof(count));
	memset(rd, 0, sizeof(rd));
	memset(&w, 0, sizeof(w));
	memset(fbm_in, 0, sizeof(fbm_in));
	bell_host = bell_chip = ldma_stuck = ldma_on = copies = copies_max = fbm_port = fbm_n = 0;
	wtx_init(&w, &res);
	CHECK(fbm_n == NIBUFS);
}

static u32 ask(struct pew_msg m)
{
	return wtx_request(&w, &m, sizeof(m));
}

/* the QM queues an Ethernet frame of @len for @slot on port 3 VOQ @q; the entry: length, 6-bit id, unknown bits set */
static void rx(u32 q, u32 slot, u32 len, u32 flags)
{
	u32 bytes = q ? 0xd0 * 8 : 0x190 * 8, at;
	u32 ring = mmio_read(QM + CA_NI_QM_EPP64_PADDR_START(3, q));
	u8 *f;

	if (!fbm_n)				/* no empty buffer: the QM drops */
		return;
	at = fbm[0];
	memmove(fbm, fbm + 1, --fbm_n * sizeof(*fbm));
	fbm_in[(at - NIBUF) / 4096] = 0;
	f = mem(at + 0x50, 2048 - 0x50);
	for (u32 i = 0; i < 1900 && i < 2048 - 0x50; i++)
		f[i] = i * 7 + len;
	p32(ring + wr[q], at | flags);
	p32(ring + wr[q] + 4, ((len + 0x10) & 0x3fff) | (slot << 3 | q) << 14 | 0xfffu << 20);
	wr[q] = (wr[q] + 8) % bytes;
}

static void host_release(u32 buf)
{
	u32 wp = g32(SHARED + offsetof(struct pew_shared, rel_wp));
	u16 v = buf;

	memcpy(mem(SHARED + offsetof(struct pew_shared, rel) + wp % PEW_REL_COUNT * 2, 2), &v, 2);
	p32(SHARED + offsetof(struct pew_shared, rel_wp), wp + 1);
}

/* the radio reads TXBD @i -> the buffer; the frame and every descriptor word are checked against what was sent */
static u32 radio(u32 i, u32 slot, u32 len, u32 seq, u32 pn_lo, u32 pn_hi)
{
	struct pew_msg t = msg_sta(slot, 0, 0, 0);
	u32 bd0 = g32(TXBD + 8 * i), wd = g32(TXBD + 8 * i + 4), at = wd - PEW_BUF_WD, size = len + 20;
	u32 buf = (at - CHUNKS) / PEW_BUF_SIZE;
	const u8 *f = mem(at, size), *h = (const u8 *)t.sta.hdr;

	CHECK(bd0 == (70 | 0x4000u << 16));
	CHECK(at % PEW_BUF_SIZE == 0 && buf < PEW_BUFS);
	CHECK(!memcmp(f, h, 16) && !memcmp(f + 24, h + 24, 8));
	for (u32 k = 0; k < 6; k++)
		CHECK(f[16 + k] == (u8)((6 + k) * 7 + len));
	CHECK((f[22] | f[23] << 8) == (int)(seq << 4));
	for (u32 k = 12; k < len; k++)
		if (f[k + 20] != (u8)(k * 7 + len)) {
			CHECK(!"payload");
			break;
		}
	for (u32 k = 0; k < PEW_WD_WORDS; k++) {
		u32 v = g32(wd + 4 * k), e = t.sta.wd[k];

		if (k == 2)
			e = (e & ~0x3fffu) | size;
		else if (k == 3)
			e = (e & ~0xfffu) | seq;
		else if (k == 4)
			e = (e & 0xffff) | pn_lo << 16;
		else if (k == 5)
			e = pn_lo >> 16 | pn_hi << 16;
		CHECK(v == e);
	}
	CHECK(g32(wd + 56) == (0x8000 | 0x4000 | buf) && g32(wd + 60) == 0);
	CHECK(g32(wd + 64) == (0x8000u | size | (at & 0xffff) << 16));
	CHECK((g32(wd + 68) & 0xffff) == at >> 16);
	return buf;
}

static void test_send(void)
{
	u32 b;

	reset();
	CHECK(ask(msg_start()) == 0);
	CHECK(ask(msg_sta(3, 0xffe, 0xffffffff, 0x100)) == 0);
	rx(0, 3, 1414, 0x50);
	rx(0, 3, 60, 0x50);
	rx(0, 3, 1514, 0x50);
	CHECK(wtx_poll(&w) == 3);
	CHECK(bell_host == 3 && rd[0] == 24);
	b = radio(0, 3, 1414, 0xffe, 0xffffffff, 0x100);
	radio(1, 3, 60, 0xfff, 0, 0x101);
	radio(2, 3, 1514, 0, 1, 0x101);
	CHECK(w.nfree == PEW_BUFS - 3);
	host_release(b);
	host_release(b);			/* twice: refused */
	host_release(PEW_BUFS);			/* no buffer: refused */
	wtx_poll(&w);
	CHECK(w.nfree == PEW_BUFS - 2 && count[WTX_BAD_RELEASE] == 2 && count[WTX_RELEASED] == 1);
	/* the freed buffer is next, for another station: every template word is the new one's */
	CHECK(ask(msg_sta(5, 7, 9, 0)) == 0);
	rx(0, 5, 100, 0x50);
	CHECK(wtx_poll(&w) == 1);
	CHECK(radio(3, 5, 100, 7, 9, 0) == b);
}

static void test_exception(void)
{
	u32 e;

	reset();
	ask(msg_start());
	ask(msg_sta(1, 0, 0, 0));
	p32(SHARED + offsetof(struct pew_shared, pause), 1u << 1);
	rx(0, 1, 200, 0x50);			/* asleep */
	rx(1, 2, 300, 0x50);			/* no such station */
	CHECK(wtx_poll(&w) == 2 && bell_host == 0 && count[WTX_EXC] == 2);
	CHECK(g32(SHARED + offsetof(struct pew_shared, exc_wp)) == 2);
	e = g32(SHARED + offsetof(struct pew_shared, exc));
	CHECK(e == (300 | 2 << 16));
	CHECK(*mem(CHUNKS + PEW_BUFS * PEW_BUF_SIZE + 1, 1) == (u8)(7 + 300));
	for (u32 i = 0; i < PEW_EXC_BUFS; i++)
		rx(0, 1, 200, 0x50);
	while (wtx_poll(&w))
		;
	CHECK(count[WTX_EXC] == PEW_EXC_BUFS && count[WTX_DROP_EXC_FULL] == 2);
	p32(SHARED + offsetof(struct pew_shared, pause), 0);
	rx(0, 1, 200, 0x50);
	wtx_poll(&w);
	CHECK(bell_host == 1);
	radio(0, 1, 200, 0, 0, 0);
}

static void test_bounds(void)
{
	static const struct { u32 len, flags; } bad[] = { { 13, 0x50 }, { 1901, 0x50 }, { 200, 0x10 }, { 200, 0x40 } };

	reset();
	ask(msg_start());
	ask(msg_sta(0, 0, 0, 0));
	for (u32 i = 0; i < 4; i++)
		rx(0, 0, bad[i].len, bad[i].flags);
	wtx_poll(&w);
	CHECK(count[WTX_DROP_BAD] == 4 && bell_host == 0 && rd[0] == 32);
	rx(0, 0, 1900, 0x50);
	wtx_poll(&w);
	CHECK(bell_host == 1);
	radio(0, 0, 1900, 0, 0, 0);
}

/* the radio stops: buffers and TXBDs run out, the QM's backlog stays bounded, then everything comes back */
static void test_backpressure(void)
{
	u32 sent = 0, i, seq = 0;

	reset();
	ask(msg_start());
	ask(msg_sta(0, 0, 0, 0));
	for (i = 0; i < 390; i++) {
		rx(0, 0, 100, 0x50);
		if (i % 10 == 9)
			while (wtx_poll(&w))
				;
	}
	CHECK(count[WTX_SENT] == TXBDS - 1 && count[WTX_DROP_FULL] > 0);
	CHECK(((wr[0] + 0xc80 - rd[0]) % 0xc80) / 8 <= 64);
	CHECK(copies_max <= 15);
	while (bell_chip != bell_host || rd[0] != wr[0]) {
		while (bell_chip != bell_host) {
			host_release(radio(bell_chip, 0, 100, seq, seq, 0));
			seq++;
			bell_chip = (bell_chip + 1) % TXBDS;
			sent++;
		}
		wtx_poll(&w);
		wtx_poll(&w);
	}
	wtx_poll(&w);
	CHECK(sent == count[WTX_SENT] && w.nfree == PEW_BUFS && w.slot[0].inflight == 0);
	CHECK(sent + count[WTX_DROP_FULL] == 390 && fbm_n == NIBUFS);
}

/* every QM buffer comes back: sent, refused, for the host, or taken by an engine without a radio or restarted */
static void test_pool(void)
{
	reset();
	for (u32 i = 0; i < 3 * NIBUFS; i++) {		/* stopped */
		rx(i % 4, 0, 100, 0x50);
		if (i % 40 == 39)
			while (wtx_poll(&w))
				;
	}
	CHECK(count[WTX_DROP_STOPPED] == 3 * NIBUFS && fbm_n == NIBUFS);
	ask(msg_start());
	ask(msg_sta(0, 0, 0, 0));
	rx(0, 0, 100, 0x50);
	rx(0, 0, 100, 0x10);
	rx(1, 2, 100, 0x50);
	wtx_poll(&w);
	CHECK(count[WTX_SENT] == 1 && count[WTX_DROP_BAD] == 1 && count[WTX_EXC] == 1 && fbm_n == NIBUFS);
	for (u32 i = 0; i < 20; i++)
		rx(0, 0, 100, 0x50);
	memset(&w, 0, sizeof(w));			/* the core restarts with frames queued: no second fill */
	wtx_init(&w, &res);
	CHECK(fbm_n == NIBUFS - 20);
	while (wtx_poll(&w))
		;
	CHECK(fbm_n == NIBUFS);
}

/* releases never come: no station holds more than its share while two are served */
static void test_share(void)
{
	reset();
	ask(msg_start());
	ask(msg_sta(0, 0, 0, 0));
	ask(msg_sta(1, 0, 0, 0));
	for (u32 n = 0; n < 600; n++) {
		rx(0, 0, 100, 0x50);
		wtx_poll(&w);
		bell_chip = bell_host;
	}
	CHECK(w.slot[0].inflight == PEW_BUFS * 3 / 4);
	for (u32 n = 0; n < 80; n++) {
		rx(1, 1, 100, 0x50);
		wtx_poll(&w);
		bell_chip = bell_host;
	}
	CHECK(w.slot[1].inflight == 80);
}

static void test_control(void)
{
	struct pew_msg m = msg_start();

	reset();
	rx(0, 0, 100, 0x50);
	wtx_poll(&w);				/* stopped: the QM's pool is never held */
	CHECK(rd[0] == wr[0] && count[WTX_DROP_STOPPED] == 1);
	CHECK(ask(msg_sta(0, 0, 0, 0)) == 1);
	CHECK(wtx_request(&w, &m, sizeof(m) - 1) == 1);
	m.start.chunk[17] = 0;
	CHECK(ask(m) == 1);
	m = msg_start();
	m.start.txbd_num = WTX_BATCH;
	CHECK(ask(m) == 1);
	bell_host = bell_chip = 30;		/* a ring already used */
	CHECK(ask(msg_start()) == 0);
	CHECK(ask(msg_start()) == 1);
	CHECK(ask(msg_sta(PEW_SLOTS, 0, 0, 0)) == 1);
	CHECK(ask(msg_sta(0, 0, 0, 0)) == 0);
	CHECK(ask(msg_sta(0, 0, 0, 0)) == 1);
	for (u32 i = 0; i < 3; i++)
		rx(0, 0, 100, 0x50);
	wtx_poll(&w);
	CHECK(bell_host == 1);			/* wrapped */
	radio(30, 0, 100, 0, 0, 0);
	radio(0, 0, 100, 2, 2, 0);
	m = msg_sta(0, 0, 0, 0);
	m.type = PEW_STA_DEL;
	CHECK(ask(m) == 0 && !w.slot[0].on);
	m.type = PEW_STOP;
	CHECK(ask(m) == 0);
	m.type = 99;
	CHECK(ask(m) == 1);
}

static void test_ldma_stuck(void)
{
	reset();
	ask(msg_start());
	ask(msg_sta(0, 0, 0, 0));
	ldma_stuck = 1;
	rx(0, 0, 100, 0x50);
	wtx_poll(&w);
	CHECK(bell_host == 0 && count[WTX_DROP_LDMA] == 1 && w.nfree == PEW_BUFS && rd[0] == wr[0] && ldma_on);
}

/* template numbers come round: a buffer never keeps an old station's header */
static void test_generation(void)
{
	struct pew_msg del = msg_sta(0, 0, 0, 0);

	reset();
	ask(msg_start());
	ask(msg_sta(0, 0, 0, 0));
	rx(0, 0, 100, 0x50);
	wtx_poll(&w);
	host_release(radio(0, 0, 100, 0, 0, 0));
	del.type = PEW_STA_DEL;
	ask(del);
	w.gen = 0xffff;				/* the next template is number 1 again */
	ask(msg_sta(7, 0, 0, 0));		/* the last slot */
	rx(0, 7, 100, 0x50);
	wtx_poll(&w);
	radio(1, 7, 100, 0, 0, 0);
}

int main(void)
{
	test_send();
	test_exception();
	test_bounds();
	test_backpressure();
	test_share();
	test_pool();
	test_control();
	test_ldma_stuck();
	test_generation();
	printf("rtl9607f_wifi_ring: %s\n", fails ? "FAIL" : "PASS");
	return !!fails;
}
