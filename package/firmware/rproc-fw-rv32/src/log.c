// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CORE */
/* The remoteproc trace buffer: text, NUL-terminated, wraps to the start when full. */
#include "rproc_fw.h"

#define LOG_LEN 4096
char fw_log[LOG_LEN];
static u32 log_pos;

void log_puts(const char *s)
{
	while (*s) {
		if (log_pos >= LOG_LEN - 1)
			log_pos = 0;
		fw_log[log_pos++] = *s++;
	}
	fw_log[log_pos] = 0;
}

void log_hex(u32 v)
{
	char b[11] = "0x";

	for (int i = 0; i < 8; i++)
		b[2 + i] = "0123456789abcdef"[(v >> (28 - 4 * i)) & 0xf];
	b[10] = 0;
	log_puts(b);
}
