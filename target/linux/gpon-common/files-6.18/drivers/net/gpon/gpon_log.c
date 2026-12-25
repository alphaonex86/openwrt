// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CORE, not in the STRICT subset */
/* gpon_log.c -- see gpon_log.h. */
#include <linux/export.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/mm.h>
#include <linux/sched/clock.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/time64.h>
#include "gpon_log.h"

#define GPON_LOG_BYTES	(32 * 1024)
static_assert((GPON_LOG_BYTES & (GPON_LOG_BYTES - 1)) == 0);

static char gpon_log_buf[GPON_LOG_BYTES];
static struct gpon_log_ring gpon_log = { .buf = gpon_log_buf, .size = GPON_LOG_BYTES };
static DEFINE_SPINLOCK(gpon_log_lock);

void gpon_log_raw(const char *fmt, ...)
{
	u64 ns = local_clock();
	u32 us = do_div(ns, NSEC_PER_SEC) / NSEC_PER_USEC;
	unsigned long flags;
	char line[320];
	va_list ap;
	int n;

	n = scnprintf(line, sizeof(line), "[%5llu.%06u] ", ns, us);
	va_start(ap, fmt);
	n += vscnprintf(line + n, sizeof(line) - n, fmt, ap);
	va_end(ap);
	spin_lock_irqsave(&gpon_log_lock, flags);
	gpon_log_put(&gpon_log, line, n);
	spin_unlock_irqrestore(&gpon_log_lock, flags);
}
EXPORT_SYMBOL_GPL(gpon_log_raw);

int gpon_log_show(struct seq_file *s, void *v)
{
	char *snap = kvmalloc(GPON_LOG_BYTES, GFP_KERNEL);
	unsigned int len, start;
	unsigned long flags;

	if (!snap)
		return -ENOMEM;
	spin_lock_irqsave(&gpon_log_lock, flags);
	len = gpon_log_copy(&gpon_log, snap, &start);
	spin_unlock_irqrestore(&gpon_log_lock, flags);
	seq_write(s, snap + start, len - start);
	kvfree(snap);
	return 0;
}
EXPORT_SYMBOL_GPL(gpon_log_show);
