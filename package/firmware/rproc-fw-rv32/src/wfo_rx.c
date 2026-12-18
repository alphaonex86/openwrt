// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CORE */
/* The descriptor fields are rtw89's (rxd_ax.h is generated from its txrx.h at build time); 802.11 per IEEE 802.11-2020
 * 9.2.4 / 9.3.2, LLC/SNAP per RFC 1042 and 802.1H. Byte math only: the core and the host differ in endianness. */
#include "wfo_rx.h"
#include "rxd_ax.h"

#define RXD_SHORT_LEN	16
#define RXD_LONG_LEN	32
#define RPKT_TYPE_WIFI	0	/* rtw89 RTW89_CORE_RX_TYPE_WIFI */

#define FC_TYPE_DATA	2
#define FC_SUBTYPE_QOS	0x8	/* subtype bit 3: QoS data; bit 2: no payload */
#define FC_SUBTYPE_NULL	0x4
#define FC1_TODS	0x01
#define FC1_FROMDS	0x02
#define FC1_MOREFRAG	0x04
#define FC1_PROTECTED	0x40
#define FC1_ORDER	0x80
#define HDR3_LEN	24
#define QOS_LEN		2
#define HTC_LEN		4
#define QOS_AMSDU	0x80	/* QoS control byte 0 bit 7 */
#define IV_LEN		8	/* CCMP/GCMP header left by hardware decryption */
#define LLC_LEN		8
#define ETH_HLEN	14
#define FCS_LEN		4	/* the 8852C hands the FCS up (rtw89: RX_INCLUDES_FCS) */

static uint32_t le32(const uint8_t *p)
{
	return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

static uint32_t field(uint32_t word, uint32_t mask)
{
	return (word & mask) / (mask & -mask);
}

static void copy6(uint8_t *dst, const uint8_t *src)
{
	uint8_t t[6];

	for (int i = 0; i < 6; i++)
		t[i] = src[i];
	for (int i = 0; i < 6; i++)
		dst[i] = t[i];
}

enum wfo_rx_verdict wfo_rx_to_8023(uint8_t *buf, uint32_t buf_len, struct wfo_rx_frame *out)
{
	static const uint8_t rfc1042[6] = { 0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00 };
	static const uint8_t bridge_tunnel[6] = { 0xaa, 0xaa, 0x03, 0x00, 0x00, 0xf8 };
	uint32_t w0, w3, off, len, hdr, llc;
	const uint8_t *da, *sa;
	uint8_t *h, fc0, fc1;
	int snap = 1, tunnel = 1;

	if (buf_len < RXD_SHORT_LEN)
		return WFO_RX_BAD_RXD;
	w0 = le32(buf);
	off = (w0 & AX_RXD_LONG_RXD ? RXD_LONG_LEN : RXD_SHORT_LEN) + field(w0, AX_RXD_SHIFT_MASK) * 2 +
	      field(w0, AX_RXD_DRV_INFO_SIZE_MASK) * 8;
	len = field(w0, AX_RXD_RPKT_LEN_MASK);
	if (off > buf_len || len > buf_len - off)
		return WFO_RX_BAD_RXD;
	if (field(w0, AX_RXD_RPKT_TYPE_MASK) != RPKT_TYPE_WIFI)
		return WFO_RX_NOT_WIFI;
	w3 = le32(buf + 12);
	if (w3 & (AX_RXD_CRC32_ERR | AX_RXD_ICV_ERR))
		return WFO_RX_BAD_FCS;
	if (len < HDR3_LEN + FCS_LEN)
		return WFO_RX_SHORT;
	len -= FCS_LEN;
	h = buf + off;
	fc0 = h[0];
	fc1 = h[1];
	if (((fc0 >> 2) & 3) != FC_TYPE_DATA || (fc0 >> 4) & FC_SUBTYPE_NULL)
		return WFO_RX_NOT_DATA;
	if (fc1 & FC1_MOREFRAG || (h[22] & 0x0f))
		return WFO_RX_FRAG;
	hdr = HDR3_LEN + ((fc1 & (FC1_TODS | FC1_FROMDS)) == (FC1_TODS | FC1_FROMDS) ? 6 : 0);
	if ((fc0 >> 4) & FC_SUBTYPE_QOS) {
		if (len < hdr + QOS_LEN)
			return WFO_RX_SHORT;
		if (h[hdr] & QOS_AMSDU)
			return WFO_RX_AMSDU;
		hdr += QOS_LEN + (fc1 & FC1_ORDER ? HTC_LEN : 0);
	}
	if (fc1 & FC1_PROTECTED && !(w3 & AX_RXD_HW_DEC))
		return WFO_RX_ENCRYPTED;
	llc = hdr + (fc1 & FC1_PROTECTED ? IV_LEN : 0);
	if (len < llc + LLC_LEN)
		return WFO_RX_SHORT;
	for (int i = 0; i < 6; i++) {
		snap &= h[llc + i] == rfc1042[i];
		tunnel &= h[llc + i] == bridge_tunnel[i];
	}
	if (!snap && !tunnel)
		return WFO_RX_NO_SNAP;

	switch (fc1 & (FC1_TODS | FC1_FROMDS)) {
	case 0:			da = h + 4; sa = h + 10; break;
	case FC1_TODS:		da = h + 16; sa = h + 10; break;
	case FC1_FROMDS:	da = h + 4; sa = h + 16; break;
	default:		da = h + 16; sa = h + 24; break;
	}
	/* DA SA end on the ethertype, which stays where the LLC put it: the payload never moves */
	out->eth_off = off + llc + LLC_LEN - ETH_HLEN;
	out->eth_len = len - (llc + LLC_LEN) + ETH_HLEN;
	copy6(buf + out->eth_off + 6, sa);	/* SA first: its source may lie under DA's destination */
	copy6(buf + out->eth_off, da);
	return WFO_RX_OK;
}
