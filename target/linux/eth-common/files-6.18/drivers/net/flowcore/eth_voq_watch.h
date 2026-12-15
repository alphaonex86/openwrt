/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* eth_voq_watch.h -- the queue manager ran out of buffers: which egress queue holds them and never sends them? The
 * no-buffer interrupt masks itself and starts a watch, one pass a tick. Its first pass asks the chip which ports to
 * watch; then a queue whose two egress counters stay equal and non-zero for ETH_VOQ_STUCK_PASSES passes is drained,
 * a port counting nothing leaves the watch, and after ETH_VOQ_IDLE_PASSES passes with nothing counting the watch ends
 * and the interrupt is armed again. The chip gives the operations.
 */
#ifndef _ETH_VOQ_WATCH_H
#define _ETH_VOQ_WATCH_H

#include <linux/bitmap.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#define ETH_VOQ_PORTS		32
#define ETH_VOQ_COS		8
#define ETH_VOQ_STUCK_PASSES	11
#define ETH_VOQ_IDLE_PASSES	10

struct eth_voq_watch_ops {
	bool (*watched)(void *ctx, unsigned int port);
	int (*count)(void *ctx, unsigned int port, unsigned int cos, u32 *a, u32 *b);
	void (*drain)(void *ctx, unsigned int port, unsigned int cos);
	void (*arm)(void *ctx, bool on);	/* the no-buffer interrupt; off also acknowledges it */
};

struct eth_voq_watch {
	const struct eth_voq_watch_ops *ops;
	void *ctx;
	struct delayed_work work;
	bool rescan;
	unsigned int passes;
	u32 drains, count_errors;
	DECLARE_BITMAP(watch, ETH_VOQ_PORTS);
	u8 stuck[ETH_VOQ_PORTS * ETH_VOQ_COS];
};

static inline void eth_voq_watch_port(struct eth_voq_watch *w, unsigned int p, bool *counting)
{
	unsigned int cos;
	u64 sum = 0;

	for (cos = 0; cos < ETH_VOQ_COS; cos++) {
		u8 *s = &w->stuck[p * ETH_VOQ_COS + cos];
		u32 a, b;

		if (w->ops->count(w->ctx, p, cos, &a, &b)) {
			w->count_errors++;
			continue;
		}
		sum += a;
		if (!a || a != b) {
			*s = 0;
		} else if (++*s < ETH_VOQ_STUCK_PASSES) {
			*counting = true;
		} else {
			w->ops->drain(w->ctx, p, cos);
			w->drains++;
			*s = 0;
		}
	}
	if (!sum)
		__clear_bit(p, w->watch);
}

/* one pass; -> false when the watch is over */
static inline bool eth_voq_watch_pass(struct eth_voq_watch *w)
{
	bool counting = false;
	unsigned int p;

	if (w->rescan) {
		bitmap_zero(w->watch, ETH_VOQ_PORTS);
		memset(w->stuck, 0, sizeof(w->stuck));
		for (p = 0; p < ETH_VOQ_PORTS; p++)
			if (w->ops->watched(w->ctx, p))
				__set_bit(p, w->watch);
		w->rescan = false;
	} else {
		for_each_set_bit(p, w->watch, ETH_VOQ_PORTS)
			eth_voq_watch_port(w, p, &counting);
	}
	if (counting || ++w->passes < ETH_VOQ_IDLE_PASSES)
		return true;
	w->rescan = true;
	w->passes = 0;
	return false;
}

static inline void eth_voq_watch_work(struct work_struct *work)
{
	struct eth_voq_watch *w = container_of(to_delayed_work(work), struct eth_voq_watch, work);

	if (eth_voq_watch_pass(w))
		schedule_delayed_work(&w->work, 1);
	else
		w->ops->arm(w->ctx, true);
}

static inline void eth_voq_watch_init(struct eth_voq_watch *w, const struct eth_voq_watch_ops *ops, void *ctx)
{
	w->ops = ops;
	w->ctx = ctx;
	w->rescan = true;
	INIT_DELAYED_WORK(&w->work, eth_voq_watch_work);
	ops->arm(ctx, true);
}

/* from the no-buffer interrupt */
static inline void eth_voq_watch_kick(struct eth_voq_watch *w)
{
	w->ops->arm(w->ctx, false);
	mod_delayed_work(system_wq, &w->work, 1);
}

/* the interrupt can no longer kick it */
static inline void eth_voq_watch_stop(struct eth_voq_watch *w)
{
	cancel_delayed_work_sync(&w->work);
	w->ops->arm(w->ctx, false);
}

#endif
