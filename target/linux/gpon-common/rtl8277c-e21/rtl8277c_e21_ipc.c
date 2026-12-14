// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CHIP */
/* rtl8277c_e21_ipc.c -- the E21 side of the node's E31<->E21 channel. Mailbox slot 0: a send writes its word at +0x10,
 * then +0 = what +0x34 holds | tag << 4 | 1 (+0x34 bit 0 set: the peer has not taken the last one); a receive finds
 * +8 bit 0 set, the tag in bits 6:4, the word at +0x20, and is cleared by 0x71 to +0xc. Tag 1 = a request in the
 * sender's buffer, tag 0 = an event. A request: flag 0, cmd, len, payload; the peer runs it and sets the flag. */
#include <linux/string.h>

#include "rtl8277c_e21.h"

#define MBOX_SEND	(E21_MBOX + 0x00)
#define MBOX_RX		(E21_MBOX + 0x08)
#define MBOX_CLEAR	(E21_MBOX + 0x0c)
#define MBOX_WORD	(E21_MBOX + 0x10)
#define MBOX_RX_WORD	(E21_MBOX + 0x20)
#define MBOX_BUSY	(E21_MBOX + 0x34)
#define TAG_EVENT	0
#define TAG_REQUEST	1

static struct e21_chan send_buf __attribute__((aligned(16)));	/* our requests, the E31 replies in its flag */
static struct e21_chan recv_buf __attribute__((aligned(16)));	/* the E31's requests, we reply in its flag */

static void barrier(void)
{
	__asm__ volatile("fence" ::: "memory");
}

static bool waited(volatile u32 *flag, u32 timeout_ms)
{
	u64 end = e21_ticks() + timeout_ms * 32u + timeout_ms * 768u / 1000u;	/* 32.768 ticks a ms */

	do {
		barrier();
		if (*flag) {
			*flag = 0;
			return true;
		}
	} while (e21_ticks() < end);
	return false;
}

static int post(u32 tag, u32 word)
{
	u64 end = e21_ticks() + E21_MTIME_HZ / 100u;

	while (rd32(MBOX_BUSY) & 1)
		if (e21_ticks() >= end) {
			e21_log("mailbox busy 10 ms, word not sent", word);
			return -1;
		}
	barrier();
	wr32(MBOX_WORD, word);
	wr32(MBOX_SEND, rd32(MBOX_BUSY) | (tag & 7) << 4 | 1);
	return 0;
}

int e21_ipc_call(u32 cmd, const void *payload, u32 len, u32 timeout_ms)
{
	if (len > sizeof(send_buf.data)) {
		e21_log("request longer than the channel, cmd", cmd);
		return -1;
	}
	send_buf.flag = 0;
	send_buf.cmd = cmd;
	send_buf.len = len;
	memcpy(send_buf.data, payload, len);
	if (post(TAG_REQUEST, (u32)(unsigned long)&send_buf))
		return -1;
	if (waited(&send_buf.flag, timeout_ms))
		return 0;
	e21_log("no reply from the E31 in time, cmd", cmd);
	return -1;
}

int e21_ipc_start(void)
{
	u32 bufs[2] = { (u32)(unsigned long)&send_buf, (u32)(unsigned long)&recv_buf };
	int err = e21_ipc_call(E21_CMD_INIT, bufs, sizeof(bufs), 10);

	if (post(TAG_EVENT, E21_EVENT_READY))
		err = -1;
	return err;
}

struct e21_chan *e21_ipc_request(void)
{
	u32 rx = rd32(MBOX_RX), word;

	if (!(rx & 1))
		return NULL;
	word = rd32(MBOX_RX_WORD);
	wr32(MBOX_CLEAR, 0x71);
	barrier();
	if ((rx >> 4 & 7) == TAG_REQUEST)
		return &recv_buf;
	e21_log("mailbox message with a tag we do not handle, word", word);
	e21_log("  its slot 0 status", rx);
	return NULL;
}

void e21_ipc_done(struct e21_chan *req)
{
	barrier();
	req->flag = 1;
}
