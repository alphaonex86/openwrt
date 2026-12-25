// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CORE, not in the STRICT subset */
/* gpon_timing.c -- see gpon_timing.h. */
#include <linux/export.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include "gpon_timing.h"

static void put_figure(struct seq_file *s, const char *key, u32 v)
{
	seq_puts(s, key);
	if (v == GPON_TIMING_NA)
		seq_puts(s, "n/a");
	else
		seq_printf(s, "%u", v);
}

int gpon_timing_render(struct seq_file *s, const struct gpon_timing *t,
		       const struct gpon_lat *lat, struct spinlock *lock)
{
	struct {
		struct gpon_lat lat;
		u32 out[GPON_LAT_RING];
	} *c = kmalloc(sizeof(*c), GFP_KERNEL);
	unsigned long flags;
	unsigned int i, n;

	if (!c)
		return -ENOMEM;
	spin_lock_irqsave(lock, flags);
	c->lat = *lat;
	spin_unlock_irqrestore(lock, flags);
	n = gpon_lat_samples(&c->lat, c->out);
	put_figure(s, "fsm_tick_ms ", t->fsm_tick_ms);
	seq_printf(s, "\no5_ms %u\nomci_first_ms %u\ndata_ms %u\n",
		   t->marks.o5_ms, t->marks.omci_ms, t->marks.data_ms);
	put_figure(s, "ds_ploam irq=", t->ds_irqs);
	put_figure(s, " unsignalled=", t->ds_unsignalled);
	put_figure(s, " parked=", t->ds_parks);
	seq_printf(s, "\nomci_turnaround_us n=%u max=%u sum=%llu\nomci_turnaround_ring",
		   c->lat.n, c->lat.max_us, c->lat.sum_us);
	for (i = 0; i < n; i++)
		seq_printf(s, " %u", c->out[i]);
	seq_putc(s, '\n');
	kfree(c);
	return 0;
}
EXPORT_SYMBOL_GPL(gpon_timing_render);
