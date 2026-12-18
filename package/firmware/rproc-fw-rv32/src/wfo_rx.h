/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* One WiFi RX buffer (AX RX descriptor + 802.11 data frame) -> an 802.3 frame, in place. Pure, host-testable. */
#ifndef WFO_RX_H
#define WFO_RX_H
#include <stdint.h>

enum wfo_rx_verdict {
	WFO_RX_OK = 0,
	WFO_RX_BAD_RXD,		/* the descriptor's lengths do not fit the buffer */
	WFO_RX_NOT_WIFI,	/* rpkt_type is not a WiFi frame (a report, a C2H) */
	WFO_RX_NOT_DATA,	/* management, control, null data: the host's */
	WFO_RX_SHORT,		/* the 802.11 header or LLC does not fit */
	WFO_RX_NO_SNAP,		/* no RFC 1042 / 802.1H LLC: not convertible */
	WFO_RX_FRAG,		/* a fragment (more-fragments or fragment number): the host's */
	WFO_RX_AMSDU,		/* an A-MSDU: subframes are not split here yet */
	WFO_RX_BAD_FCS,		/* the hardware flagged a CRC or ICV error */
	WFO_RX_ENCRYPTED,	/* protected and not decrypted by the hardware: the host's */
	WFO_RX_NVERDICT
};

struct wfo_rx_frame {
	uint32_t eth_off;	/* the 802.3 frame (DA SA type payload) starts here in the buffer */
	uint32_t eth_len;	/* its length, no FCS */
};

enum wfo_rx_verdict wfo_rx_to_8023(uint8_t *buf, uint32_t buf_len, struct wfo_rx_frame *out);

#endif
