// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CHIP */
/* rtl8277c_e21_ponmac.c -- the PON MAC shell under the OLT core (gpon_olt_ploam.c): downstream PLOAM, the grants,
 * the upstream receive buffers and their arrival time, as the RTL8277C's GPON MAC takes them. */
#include <linux/string.h>

#include "gpon_olt_ploam.h"
#include "rtl8277c_e21.h"

u32 e21_pon_faults;

static bool cleared(u32 reg, u32 bits)
{
	u64 end = e21_ticks() + E21_MTIME_HZ / 100u;

	while (rd32(reg) & bits)
		if (e21_ticks() >= end)
			return false;
	return true;
}

static void fault(const char *what, u32 value)
{
	e21_pon_faults++;
	e21_log(what, value);
}

void e21_pon_ds_tx(void *sh, const u8 m[GPON_OLT_PLOAM_DS_LEN])
{
	unsigned int k;

	(void)sh;
	for (k = 0; k < 6; k++) {
		wr32(E21_PON_DS_BUF + 4 * k, (u32)m[2 * k] << 8 | m[2 * k + 1]);
		wr32(E21_PON_DS_MIRROR + 4 * k, 0);
	}
	wr32(E21_PON_DS_BUF + 24, (u32)m[12] << 8);
	wr32(E21_PON_DS_MIRROR + 24, 0);
	wr32(E21_PON_DS_GO, rd32(E21_PON_DS_GO) | 1);
	if (!cleared(E21_PON_DS_GO, 1))
		fault("downstream PLOAM not taken in 10 ms, type", m[1]);
}

void e21_pon_sn_grant(void *sh)
{
	(void)sh;
	wr32(E21_PON_GRANT, (rd32(E21_PON_GRANT) & 0xffff000fu) | 0xfeu << 4);
	wr32(E21_PON_GRANT, rd32(E21_PON_GRANT) | 1);
	if (!cleared(E21_PON_GRANT, 1))
		fault("serial-number grant not done in 10 ms", rd32(E21_PON_GRANT));
}

void e21_pon_ranging_grant(void *sh, u8 onu_id)
{
	(void)sh;
	wr32(E21_PON_GRANT, (rd32(E21_PON_GRANT) & 0x000fffffu) | (u32)onu_id << 20);
	wr32(E21_PON_GRANT, rd32(E21_PON_GRANT) | 1u << 16);
	if (!cleared(E21_PON_GRANT, 1u << 16))
		fault("ranging grant not done in 10 ms, ONU-ID", onu_id);
}

void e21_pon_unsupported(void *sh, const char *kind, int cls, u32 val, const char *want, const u8 *data,
			 unsigned int len)
{
	(void)sh;
	(void)cls;
	(void)data;
	(void)len;
	e21_puts("e21: UNSUP ");
	e21_puts(kind);
	e21_puts(" want ");
	e21_puts(want ? want : "-");
	e21_log("", val);
}

/* -> the common equalised delay in bits: the base the MAC is given, 20 km of logic reach */
u32 e21_pon_setup(void)
{
	u32 base = E21_BASE_20KM;

	wr32(E21_PON_BASE_DELAY, base);
	wr32(E21_PON_RANGE_WINDOW, E21_RANGE_WINDOW_20KM);
	return ((base >> 15 & 7) * E21_FRAME_BYTES + (base & 0x7fff)) * 8u;
}

/* An arrival time: bits 17:15 frame (mod 8), 14:0 byte */
static u32 arrival_bytes(u32 t, bool wrapped)
{
	return ((t >> 15 & 7) + (wrapped ? 8 : 0)) * E21_FRAME_BYTES + (t & 0x7fff);
}

/* The oldest upstream PLOAM (12 octets and the 13th the MAC checked) and its round trip in bits: time A (timing
 * word bits 13:0, buffer word 6 bits 31:28) minus time B (timing word bits 31:14), plus word 6 bits 27:22. */
bool e21_pon_us(u8 m[13], u32 *rtd_bits)
{
	u32 pending = (rd32(E21_PON_US_PENDING) & 0xff) >> 4, buf, w, timing, a, b, i, k;
	s32 bytes;

	if (!pending)
		return false;
	i = 4 + (u32)__builtin_ctz(pending);
	buf = E21_PON_US_BUF + 0x20 * i;
	for (k = 0; k < 6; k++) {
		w = rd32(buf + 4 * k);
		m[2 * k] = (u8)(w >> 8);
		m[2 * k + 1] = (u8)w;
	}
	w = rd32(buf + 24);
	m[12] = (u8)(w >> 8);
	timing = rd32(E21_PON_US_TIMING + 0x20 * i);
	a = (timing & 0x3fff) << 4 | w >> 28;
	b = timing >> 14;
	bytes = (s32)(arrival_bytes(a, (a >> 15 & 7) < (b >> 15 & 7)) - arrival_bytes(b, false));
	*rtd_bits = bytes < 0 ? 0 : (u32)bytes * 8u + (w >> 22 & 0x3f);
	wr32(E21_PON_US_ACK + 4 * i, 1);
	return true;
}
