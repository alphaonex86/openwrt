/* SPDX-License-Identifier: GPL-2.0-or-later */
/* TIER: CORE -- the ring below is pure and host-tested; gpon_log.c adds the lock and the clock. */
/* gpon_log.h -- the GPON protocol log of an ONU shell: a ring read at /proc/gpon_log, never
 * printk (operator, 2026-10-07: dmesg is for the device itself). Protocol events run in the FSM
 * timer, where a console line cost the production OLT's Password deadline. */
#ifndef GPON_LOG_H
#define GPON_LOG_H

#include <linux/types.h>

struct seq_file;

struct gpon_log_ring {
	char *buf;
	unsigned int size;	/* a power of two: head runs free, the index is a mask, not a division per byte */
	unsigned int head;
};

static inline void gpon_log_put(struct gpon_log_ring *r, const char *s, unsigned int n)
{
	while (n--)
		r->buf[r->head++ & (r->size - 1)] = *s++;
}

/* The bytes still held, oldest first, into @out (r->size bytes); *@start skips an oldest line
 * the ring overwrote in part. -> bytes copied */
static inline unsigned int gpon_log_copy(const struct gpon_log_ring *r, char *out,
					 unsigned int *start)
{
	unsigned int len = r->head < r->size ? r->head : r->size, i;

	for (i = 0; i < len; i++)
		out[i] = r->buf[(r->head - len + i) & (r->size - 1)];
	*start = 0;
	if (r->head > r->size)
		while (*start < len && out[(*start)++] != '\n')
			;
	return len;
}

/* A shell prefixes its lines "<family>-gpon: " and stamps nothing: the stamp is dmesg's. */
__attribute__((format(printf, 1, 2))) void gpon_log_raw(const char *fmt, ...);
int gpon_log_show(struct seq_file *s, void *v);

#endif /* GPON_LOG_H */
