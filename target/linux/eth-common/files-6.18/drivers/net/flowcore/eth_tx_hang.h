/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* eth_tx_hang.h -- a DMA engine that stops sending with frames queued, as its chip's DT describes it: a debug word
 * test <offset mask value> says it is stuck once enough descriptors are outstanding, a reset pulse <offset bits> ...
 * restarts it. The recovery is an eth_core_recovery: rings frozen, the engine quiesced, the pulse, the in-flight
 * frames dropped, the driver's engine and rings replayed, rings thawed, queues woken.
 */
#ifndef _ETH_TX_HANG_H
#define _ETH_TX_HANG_H

#include "eth_core_recovery.h"
#include "eth_init_table.h"

struct eth_tx_hang_ops {
	void (*freeze)(void *ctx, bool frozen);
	void (*quiesce)(void *ctx);
	void (*drop)(void *ctx);
	int (*restart)(void *ctx);
	void (*wake)(void *ctx);
};

struct eth_tx_hang {
	struct eth_core_recovery rec;
	struct eth_core_recover_ops rops;
	struct eth_init_step steps[2];
	const struct eth_tx_hang_ops *ops;
	void *ctx;
	void __iomem *base;
	struct eth_reg_match stuck;
	struct eth_reg_pulse reset;
	bool on;
};

static inline bool eth_tx_hang_begin(void *p)
{
	struct eth_tx_hang *h = p;

	h->ops->freeze(h->ctx, true);
	return true;
}

static inline void eth_tx_hang_quiesce(void *p)
{
	struct eth_tx_hang *h = p;

	h->ops->quiesce(h->ctx);
}

static inline void eth_tx_hang_pulse(void *p)
{
	struct eth_tx_hang *h = p;

	eth_reg_pulse(h->base, &h->reset);
}

static inline int eth_tx_hang_drop(void *p)
{
	struct eth_tx_hang *h = p;

	h->ops->drop(h->ctx);
	return 0;
}

static inline int eth_tx_hang_restart(void *p)
{
	struct eth_tx_hang *h = p;

	return h->ops->restart(h->ctx);
}

static inline void eth_tx_hang_resume(void *p)
{
	struct eth_tx_hang *h = p;

	h->ops->freeze(h->ctx, false);
}

static inline void eth_tx_hang_end(void *p)
{
	struct eth_tx_hang *h = p;

	h->ops->wake(h->ctx);
}

/* @base/@size: the engine's register window; @stuck/@reset: the DT properties. -> 1 on, 0 when the DT describes no
 * hang, or -errno (one property without the other, or out of the window) */
static inline int eth_tx_hang_init(struct eth_tx_hang *h, struct net_device *ndev, struct device *dev,
				   void __iomem *base, size_t size, const char *stuck, const char *reset,
				   const struct eth_tx_hang_ops *ops, void *ctx)
{
	int has_stuck = eth_reg_match_dt(dev, size, dev->of_node, stuck, &h->stuck);
	int has_reset = eth_reg_pulse_dt(dev, size, dev->of_node, reset, &h->reset);

	h->ops = ops;
	h->ctx = ctx;
	h->base = base;
	h->steps[0] = (struct eth_init_step){ "drop in-flight frames", eth_tx_hang_drop };
	h->steps[1] = (struct eth_init_step){ "engine and rings", eth_tx_hang_restart };
	h->rops = (struct eth_core_recover_ops){ .quiesce = eth_tx_hang_quiesce, .reset = eth_tx_hang_pulse,
						 .resume = eth_tx_hang_resume, .steps = h->steps,
						 .n_steps = ARRAY_SIZE(h->steps) };
	eth_core_recovery_init(&h->rec, ndev, h, &h->rops, eth_tx_hang_begin, eth_tx_hang_end, NULL);
	if (has_stuck < 0 || has_reset < 0)
		return -EINVAL;
	if (has_stuck != has_reset) {
		dev_err(dev, "%s and %s: both or neither\n", stuck, reset);
		return -EINVAL;
	}
	h->on = has_stuck;
	return has_stuck;
}

/* from the transmit path, @outstanding descriptors queued; -> true when this call asked the recovery */
static inline bool eth_tx_hang_check(struct eth_tx_hang *h, unsigned int outstanding, unsigned int min)
{
	return h->on && outstanding > min && eth_reg_match(h->base, &h->stuck) && eth_core_recovery_ask(&h->rec);
}

/* the kernel's transmit watchdog: the queue stood still, whatever the debug word says */
static inline bool eth_tx_hang_timeout(struct eth_tx_hang *h)
{
	return h->on && eth_core_recovery_ask(&h->rec);
}

/* a recovery asked and cancelled never ran: the next hang may ask again */
static inline void eth_tx_hang_cancel(struct eth_tx_hang *h)
{
	if (cancel_work_sync(&h->rec.work))
		clear_bit(0, &h->rec.busy);
}

#endif
