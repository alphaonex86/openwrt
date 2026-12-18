// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CORE */
/* Host test of wfo_rx_to_8023 (make host-test: ASan + UBSan). Every guard has a frame that must hit it. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "wfo_rx.h"
#include "rxd_ax.h"

static int fails;

static void put_le32(uint8_t *p, uint32_t v)
{
	for (int i = 0; i < 4; i++)
		p[i] = v >> (8 * i);
}

/* An AX short RXD (+ drv_info, shift) and an 802.11 data frame from @fc @qos, carrying IPv4 payload "PAYL". */
static uint32_t build(uint8_t *b, uint32_t cap, uint8_t fc0, uint8_t fc1, int qos, uint32_t w3, uint32_t drv, uint32_t shift)
{
	static const uint8_t llc[8] = { 0xaa, 0xaa, 0x03, 0, 0, 0, 0x08, 0x00 };
	uint32_t off = 16 + drv * 8 + shift * 2, n = 0;
	uint8_t *h = b + off;

	memset(b, 0, cap);
	h[n++] = fc0;
	h[n++] = fc1;
	n += 2;
	for (int a = 1; a <= 3; a++)
		for (int i = 0; i < 6; i++)
			h[n++] = a * 0x10 + i;	/* a1 = 10.., a2 = 20.., a3 = 30.. */
	n += 2;				/* sequence control */
	if ((fc1 & 3) == 3)
		for (int i = 0; i < 6; i++)
			h[n++] = 0x40 + i;	/* a4 */
	if (qos) {
		h[n++] = qos >> 8;
		h[n++] = 0;
	}
	if (fc1 & 0x40)
		n += 8;			/* IV */
	memcpy(h + n, llc, 8);
	n += 8;
	memcpy(h + n, "PAYL", 4);
	n += 4 + 4;			/* + FCS */
	put_le32(b, n | (shift << 14) | (drv << 28));
	put_le32(b + 12, w3);
	return off + n;
}

/* run on an exact-size heap copy, so one byte read past @n is an ASan error */
static enum wfo_rx_verdict conv(uint8_t *b, uint32_t n, struct wfo_rx_frame *f)
{
	uint8_t *t = malloc(n ? n : 1);
	enum wfo_rx_verdict v;

	if (!t) {
		perror("malloc");
		exit(2);
	}
	memcpy(t, b, n);
	v = wfo_rx_to_8023(t, n, f);
	memcpy(b, t, n);
	free(t);
	return v;
}

static void expect(const char *what, enum wfo_rx_verdict got, enum wfo_rx_verdict want)
{
	if (got != want) {
		printf("FAIL %s: verdict %d, want %d\n", what, got, want);
		fails++;
	} else {
		printf("ok   %s\n", what);
	}
}

static void expect_eth(const char *what, const uint8_t *b, const struct wfo_rx_frame *f, uint8_t da0, uint8_t sa0)
{
	const uint8_t *e = b + f->eth_off;
	int ok = f->eth_len == 14 + 4 && e[0] == da0 && e[5] == da0 + 5 && e[6] == sa0 && e[11] == sa0 + 5 &&
		 e[12] == 0x08 && e[13] == 0x00 && !memcmp(e + 14, "PAYL", 4);

	printf("%s %s (eth_off %u len %u da %02x sa %02x)\n", ok ? "ok  " : "FAIL", what, f->eth_off, f->eth_len, e[0], e[6]);
	fails += !ok;
}

int main(void)
{
	uint8_t b[256];
	struct wfo_rx_frame f;
	uint32_t n;

	n = build(b, sizeof(b), 0x08, 0x01, 0, 0, 0, 0);	/* data, ToDS: DA = a3, SA = a2 */
	expect("ToDS data converts", conv(b, n, &f), WFO_RX_OK);
	expect_eth("ToDS: DA = a3, SA = a2, payload in place", b, &f, 0x30, 0x20);
	n = build(b, sizeof(b), 0x88, 0x01, 0x0100, 0, 1, 1);	/* QoS data, drv_info 8 B, shift 2 B */
	expect("QoS data with drv_info and shift converts", conv(b, n, &f), WFO_RX_OK);
	expect_eth("QoS: the QoS field is skipped", b, &f, 0x30, 0x20);
	n = build(b, sizeof(b), 0x08, 0x02, 0, 0, 0, 0);
	conv(b, n, &f);
	expect_eth("FromDS: DA = a1, SA = a3", b, &f, 0x10, 0x30);
	n = build(b, sizeof(b), 0x08, 0x03, 0, 0, 0, 0);
	conv(b, n, &f);
	expect_eth("4-address: DA = a3, SA = a4", b, &f, 0x30, 0x40);
	n = build(b, sizeof(b), 0x88, 0x41, 0x0100, AX_RXD_HW_DEC, 0, 0);
	expect("protected, hardware-decrypted converts past the IV", conv(b, n, &f), WFO_RX_OK);
	expect_eth("protected: IV skipped", b, &f, 0x30, 0x20);

	n = build(b, sizeof(b), 0x88, 0x41, 0x0100, 0, 0, 0);
	expect("protected, not decrypted: the host's", conv(b, n, &f), WFO_RX_ENCRYPTED);
	n = build(b, sizeof(b), 0x08, 0x01, 0, AX_RXD_CRC32_ERR, 0, 0);
	expect("CRC error dropped", conv(b, n, &f), WFO_RX_BAD_FCS);
	n = build(b, sizeof(b), 0x08, 0x01, 0, AX_RXD_ICV_ERR, 0, 0);
	expect("ICV error dropped", conv(b, n, &f), WFO_RX_BAD_FCS);
	n = build(b, sizeof(b), 0x88, 0x01, 0x8000, 0, 0, 0);
	expect("A-MSDU is not split", conv(b, n, &f), WFO_RX_AMSDU);
	n = build(b, sizeof(b), 0x08, 0x05, 0, 0, 0, 0);
	expect("more-fragments: the host's", conv(b, n, &f), WFO_RX_FRAG);
	n = build(b, sizeof(b), 0x08, 0x01, 0, 0, 0, 0);
	b[16 + 22] = 1;
	expect("fragment number: the host's", conv(b, n, &f), WFO_RX_FRAG);
	n = build(b, sizeof(b), 0x48, 0x01, 0, 0, 0, 0);
	expect("null data: the host's", conv(b, n, &f), WFO_RX_NOT_DATA);
	n = build(b, sizeof(b), 0x80, 0x00, 0, 0, 0, 0);
	expect("management (beacon): the host's", conv(b, n, &f), WFO_RX_NOT_DATA);
	n = build(b, sizeof(b), 0x08, 0x01, 0, 0, 0, 0);
	b[16 + 24] = 0x42;
	expect("no SNAP: not converted", conv(b, n, &f), WFO_RX_NO_SNAP);
	n = build(b, sizeof(b), 0x08, 0x01, 0, 0, 0, 0);
	b[3] |= 0x1;					/* rpkt_type 1: not WiFi */
	expect("a report is not a WiFi frame", conv(b, n, &f), WFO_RX_NOT_WIFI);
	n = build(b, sizeof(b), 0x08, 0x01, 0, 0, 0, 0);
	expect("a length past the buffer is refused", conv(b, n - 1, &f), WFO_RX_BAD_RXD);
	n = build(b, sizeof(b), 0x08, 0x01, 0, 0, 0, 0);
	expect("a buffer shorter than a descriptor is refused", conv(b, 15, &f), WFO_RX_BAD_RXD);
	expect("a buffer shorter than a descriptor word is refused", conv(b, 3, &f), WFO_RX_BAD_RXD);
	n = build(b, sizeof(b), 0x08, 0x01, 0, 0, 7, 3);
	expect("drv_info + shift past the buffer is refused", conv(b, 16 + 7 * 8 + 5, &f), WFO_RX_BAD_RXD);
	put_le32(b, 16 + 4);
	expect("a frame too short for its header is refused", conv(b, sizeof(b), &f), WFO_RX_SHORT);
	n = build(b, sizeof(b), 0x88, 0x01, 0x0100, 0, 0, 0);
	put_le32(b, 24 + 1 + 4);
	b[16 + 24] = 0x80;				/* past the cut: an A-MSDU bit only an unguarded read sees */
	expect("a QoS frame cut inside its QoS field is refused", conv(b, sizeof(b), &f), WFO_RX_SHORT);
	b[16 + 24] = 0;
	put_le32(b, 26 + 7 + 4);
	expect("a frame cut inside its LLC is refused", conv(b, sizeof(b), &f), WFO_RX_SHORT);

	/* every length of every frame kind: never a read or write outside the buffer (ASan) */
	for (int kind = 0; kind < 4; kind++)
		for (uint32_t cut = 0; cut <= 96; cut++) {
			static const uint8_t fc1[4] = { 0x01, 0x02, 0x03, 0x41 };
			uint8_t t[96 + 1];

			n = build(b, sizeof(b), 0x88, fc1[kind], 0x0100, AX_RXD_HW_DEC, 0, 0);
			memcpy(t, b, cut);
			wfo_rx_to_8023(t, cut, &f);
		}
	printf("wfo_rx: %d failed\n", fails);
	return fails != 0;
}
