// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CHIP */
/* rtl8277c_e21_rt.c -- the E21's runtime: what the OLT core needs from a C library, the clock and the console. */
#include <linux/string.h>

#include "rtl8277c_e21.h"

void *memset(void *d, int c, size_t n)
{
	u8 *p = d;

	while (n--)
		*p++ = (u8)c;
	return d;
}

void *memcpy(void *d, const void *s, size_t n)
{
	u8 *p = d;
	const u8 *q = s;

	while (n--)
		*p++ = *q++;
	return d;
}

void *memmove(void *d, const void *s, size_t n)
{
	u8 *p = d;
	const u8 *q = s;

	if (p <= q)
		return memcpy(d, s, n);
	while (n--)
		p[n] = q[n];
	return d;
}

int memcmp(const void *a, const void *b, size_t n)
{
	const u8 *p = a, *q = b;

	for (; n; n--, p++, q++)
		if (*p != *q)
			return *p - *q;
	return 0;
}

u64 e21_ticks(void)
{
	u32 hi, lo;

	do {
		hi = rd32(E21_MTIME + 4);
		lo = rd32(E21_MTIME);
	} while (hi != rd32(E21_MTIME + 4));
	return (u64)hi << 32 | lo;
}

u32 e21_now_ms(void)
{
	return (u32)(e21_ticks() >> 5);	/* 32768 Hz: 1.024 ms per step, as the node's own firmware counts */
}

static void putc_uart(char c)
{
	unsigned int spin = 100000;

	while (!(rd32(E21_UART + 0x14) & 0x20) && --spin)
		;
	wr32(E21_UART, (u8)c);
}

void e21_puts(const char *s)
{
	for (; *s; s++) {
		if (*s == '\n')
			putc_uart('\r');
		putc_uart(*s);
	}
}

void e21_puthex(u32 value)
{
	static const char hexd[] = "0123456789abcdef";
	char hex[11];
	int i;

	hex[0] = '0';
	hex[1] = 'x';
	for (i = 0; i < 8; i++)
		hex[2 + i] = hexd[value >> (28 - 4 * i) & 0xf];
	hex[10] = '\0';
	e21_puts(hex);
}

void e21_log(const char *what, u32 value)
{
	e21_puts("e21: ");
	e21_puts(what);
	e21_puts(" ");
	e21_puthex(value);
	e21_puts("\n");
}
