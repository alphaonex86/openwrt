/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/* TIER: CHIP */
/*
 * rtw89 <-> RTL9607F PE1 firmware: the WiFi downlink the packet engine sends by itself. Control goes over rpmsg
 * (struct pew_msg, every request answered), the rest through one block of coherent host memory (struct pew_shared).
 */
#ifndef RTL9607F_PE_WIFI_H
#define RTL9607F_PE_WIFI_H

#ifdef __KERNEL__
#include <linux/types.h>
#else
#include <stdint.h>
typedef uint32_t u32;
#endif

#define PEW_CHANNEL	"rtl9607f-pe-wifi"
#define PEW_ADDR	0x401
#define PEW_LDPID	0x13		/* the L3FE egress that lands on QM CPU port 3 (= ldpid - 0x10) */
#define PEW_SLOTS	8		/* stations; the others stay on the host */
#define PEW_MDATA_SLOT_SHIFT 3		/* the slot is mdata [5:3] of the flow action; [2:0] stay 0: measured on VOQ 0, other values untested */

/* One TX buffer: the 802.11 frame at 0, its WiFi descriptor (WD) at PEW_BUF_WD */
#define PEW_BUF_SIZE	2048
#define PEW_BUF_WD	1920
#define PEW_BUFS	512
#define PEW_EXC_BUFS	64		/* buffers of frames handed back to the host */
#define PEW_CHUNK_BUFS	32		/* buffers per DMA allocation */
#define PEW_CHUNKS	((PEW_BUFS + PEW_EXC_BUFS) / PEW_CHUNK_BUFS)
#define PEW_SEQ_BASE	0x4000		/* release-report sequence = base | buffer: above every one rtw89 uses */
#define PEW_REL_COUNT	1024		/* > PEW_BUFS: the release ring never overruns */

#define PEW_HDR_LEN	26		/* QoS data, three addresses */
#define PEW_TMPL_HDR	32		/* + LLC/SNAP up to the ethertype */
#define PEW_WD_WORDS	14		/* body v1 (8) + info (6) */
/* WD fields the PE fills per frame, from the template's words */
#define PEW_WD2_PKT_SIZE	0x3fffu
#define PEW_WD3_SEQ		0xfffu
#define PEW_WD4_PN_SHIFT	16	/* PN 15:0 in word 4 31:16, PN 47:16 = word 5 */
#define PEW_WP_VALID		0x8000u
#define PEW_AI_LEN_MASK		0x7ffu
#define PEW_AI_LAST		0x8000u
#define PEW_WD_LEN		(4 * PEW_WD_WORDS + 8 + 6)	/* + WP info + one address entry */
#define PEW_BD_LAST		0x4000u

enum pew_type { PEW_START = 1, PEW_STOP, PEW_STA_SET, PEW_STA_DEL, PEW_EXC, PEW_ACK = 0x80 };

struct pew_shared {
	u32 rel_wp;			/* host: release ring, free-running */
	u32 pause;			/* host: bit per slot, station asleep: its frames go to the host */
	u32 exc_rp;			/* host: exception ring, free-running */
	u32 exc_seen;			/* host: id of the last PEW_EXC it started to serve */
	u32 exc_wp;			/* PE */
	u32 rsvd[11];
	u32 rel[PEW_REL_COUNT / 2];	/* host: buffer numbers, 16 bits each */
	u32 exc[PEW_EXC_BUFS];		/* PE: length | slot << 16; the frame is in exception buffer (index % count) */
};

struct pew_msg {
	u32 type;			/* a request; | PEW_ACK in its answer */
	u32 id;				/* echoed in the answer; PEW_EXC: its number */
	u32 status;			/* answer: 0 or 1 (refused) */
	union {
		struct {
			u32 doorbell;	/* the TX ring's index register: host index 15:0, chip index 27:16 */
			u32 txbd;	/* the ring's TXBDs */
			u32 txbd_num;
			u32 shared;
			u32 chunk[PEW_CHUNKS];
		} start;
		struct {
			u32 slot;
			u32 seq;	/* first sequence number */
			u32 pn_lo, pn_hi;	/* first packet number */
			u32 hdr[PEW_TMPL_HDR / 4];
			u32 wd[PEW_WD_WORDS];
		} sta;
	};
};
#endif
