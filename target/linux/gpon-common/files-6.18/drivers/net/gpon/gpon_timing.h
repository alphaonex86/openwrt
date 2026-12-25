/* SPDX-License-Identifier: GPL-2.0-or-later */
/* TIER: CORE -- /proc/gpon_timing, one rendering for every ONU shell: this boot's activation
 * timeline and the OMCI turnaround, read by the suite's gpon_timing case. The shell hands every
 * value in; what its silicon cannot give is GPON_TIMING_NA, printed n/a and never 0. */
#ifndef GPON_TIMING_H
#define GPON_TIMING_H

#include <linux/types.h>
#include "gpon_lat.h"

struct seq_file;
struct spinlock;

#define GPON_TIMING_NA	(~0u)

/* ms since boot, 0 = not yet: the first O5, the first OMCI request, the data GEM installed.
 * A re-range keeps the first values. */
struct gpon_marks {
	u32 o5_ms, omci_ms, data_ms;
};

static inline void gpon_mark(u32 *m, u32 now_ms)
{
	if (!*m)
		*m = now_ms;
}

struct gpon_timing {
	struct gpon_marks marks;
	u32 fsm_tick_ms;
	u32 ds_irqs, ds_unsignalled, ds_parks;	/* the downstream PLOAM drain */
};

/* @lat is copied under @lock, its writers' own. */
int gpon_timing_render(struct seq_file *s, const struct gpon_timing *t,
		       const struct gpon_lat *lat, struct spinlock *lock);

#endif /* GPON_TIMING_H */
