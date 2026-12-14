/* SPDX-License-Identifier: GPL-2.0-or-later */
/* TIER: CHIP */
/* rtl8277c_e21.h -- our firmware for the RTL8277C PON node's E21 core: the register facts it uses (read off the
 * stock node image and the node VM) and the interfaces between its parts. Design: dev docs/devices/olt/port/G01-PON-NODE.md */
#ifndef RTL8277C_E21_H
#define RTL8277C_E21_H

#include <linux/types.h>

#define E21_MTIME		0x0200bff8u	/* 64-bit machine timer, 32768 Hz */
#define E21_MTIME_HZ		32768u
#define E21_UART		0x2000c000u	/* 16550: THR +0, LSR +0x14 (bit 5: THR empty) */
#define E21_MBOX		0x20014000u	/* the E31<->E21 mailbox, the E21's face */

#define E21_PON_BASE_DELAY	0x201000ccu	/* bits 17:15 frame, 14:0 byte: the equalisation base */
#define E21_PON_RANGE_WINDOW	0x2010c468u
#define E21_PON_GRANT		0x2010c458u	/* 15:4 SN grant id, 0 go; 31:20 ONU-ID, 16 ranging go */
#define E21_PON_US_ACK		0x2010d008u	/* + 4 i: 1 frees receive buffer i */
#define E21_PON_DS_GO		0x2010d02cu	/* bit 0: send the downstream PLOAM, reads back 0 once taken */
#define E21_PON_US_PENDING	0x2010d044u	/* bits 7:4: receive buffers 4..7 hold an upstream PLOAM */
#define E21_PON_US_BUF		0x2010d100u	/* + 0x20 i: 7 words, word k = byte 2k << 8 | byte 2k+1 */
#define E21_PON_US_TIMING	0x2010d218u	/* + 0x20 i: the arrival time's second word */
#define E21_PON_DS_BUF		0x2010d320u	/* 6 words byte 2k << 8 | 2k+1, then byte 12 << 8 */
#define E21_PON_DS_MIRROR	0x2010d420u	/* cleared beside each word */

#define E21_FRAME_BYTES		0x4bf0u		/* upstream bytes per 125 us frame */
#define E21_BASE_20KM		0x10000u	/* frame 2, byte 0: the 20 km logic reach */
#define E21_RANGE_WINDOW_20KM	0x13760u

static inline u32 rd32(u32 a)
{
	return *(volatile u32 *)(unsigned long)a;
}

static inline void wr32(u32 a, u32 v)
{
	*(volatile u32 *)(unsigned long)a = v;
}

static inline u32 be32(const u8 *b)
{
	return (u32)b[0] << 24 | (u32)b[1] << 16 | (u32)b[2] << 8 | b[3];
}

static inline void put_be32(u8 *b, u32 v)
{
	b[0] = (u8)(v >> 24);
	b[1] = (u8)(v >> 16);
	b[2] = (u8)(v >> 8);
	b[3] = (u8)v;
}

/* rtl8277c_e21_rt.c: time and the console */
u64 e21_ticks(void);
u32 e21_now_ms(void);
void e21_puts(const char *s);
void e21_puthex(u32 value);
void e21_log(const char *what, u32 value);	/* a line "e21: <what> 0x<value>" */

/* rtl8277c_e21_ipc.c: the request channel to the E31 (a buffer each way, signalled through mailbox slot 0) */
struct e21_chan {
	volatile u32 flag;	/* the peer's reply: nonzero */
	volatile u32 cmd;
	volatile u32 len;
	u8 data[0x100 - 12];
};
#define E21_CMD_INIT		1	/* {our send buffer, our receive buffer}: the E31 learns them */
#define E21_CMD_ONU_STATE	3	/* an ONU's state, to the host */
#define E21_CMD_REMOTE_SHELL	9
#define E21_CMD_SHELL		10	/* a shell line: u8 length, text */
#define E21_CMD_NODE		0x0b	/* a node command: u32 sub, then its body; replied in place */
#define E21_CMD_MODE		0x0f
#define E21_EVENT_READY		2
int e21_ipc_start(void);
int e21_ipc_call(u32 cmd, const void *payload, u32 len, u32 timeout_ms);
struct e21_chan *e21_ipc_request(void);	/* the E31's request, or NULL */
void e21_ipc_done(struct e21_chan *req);

/* rtl8277c_e21_ponmac.c: the PON MAC shell behind the OLT core's op table */
u32 e21_pon_setup(void);
void e21_pon_ds_tx(void *sh, const u8 m[13]);
void e21_pon_sn_grant(void *sh);
void e21_pon_ranging_grant(void *sh, u8 onu_id);
void e21_pon_unsupported(void *sh, const char *kind, int cls, u32 val, const char *want, const u8 *data,
			 unsigned int len);
bool e21_pon_us(u8 m[13], u32 *rtd_bits);
extern u32 e21_pon_faults;

#endif
