// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CORE */
/*
 * lan_loop.c -- LAN loop detection for every Ethernet shell, on by default like
 * stock (operator 2026-11-02).
 *
 * A switch with its own engine (struct lan_loop_engine) probes each LAN port and
 * says which port its probe came back on; any other gets a CPU probe per port
 * (lan_loop_logic.h). Either way the looped port is taken down the way stock does
 * it -- MAC link and PHY power, through the shell's gate -- for loop_block_s, then
 * probed again.
 */
#include <linux/device.h>
#include <linux/etherdevice.h>
#include <linux/module.h>
#include <linux/random.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include "lan_loop.h"
#include "lan_loop_logic.h"

static bool loop_detect = true;
module_param(loop_detect, bool, 0644);
MODULE_PARM_DESC(loop_detect, "LAN loop detection: the LAN port a probe returns on goes down for loop_block_s");

static unsigned int loop_probe_s = 5;
module_param(loop_probe_s, uint, 0644);
MODULE_PARM_DESC(loop_probe_s, "seconds between two loop checks (a CPU probe sent, or the switch engine read)");

static unsigned int loop_block_s = 300;
module_param(loop_block_s, uint, 0644);
MODULE_PARM_DESC(loop_block_s, "seconds a looped LAN port stays down before it is probed again (stock: 300)");

static unsigned int loop_ethertype;
module_param(loop_ethertype, uint, 0444);
MODULE_PARM_DESC(loop_ethertype, "the ethertype of the loop probe this die sends; 0 while no detector runs");

struct lan_loop {
	struct net_device		*ndev;
	const struct lan_loop_ops	*ops;
	const struct lan_loop_engine	*engine;	/* NULL: the CPU probe */
	void				*hw;		/* the engine's context */
	u32				lan;		/* bit per LAN port watched */
	struct delayed_work		work;
	spinlock_t			lock;	/* @seen and @hold.down vs the RX path */
	u32				seen;	/* CPU probe: ports to take down */
	u32				retry;	/* looped, but the take-down failed: no second port */
	u32				failed;	/* ports whose last gate call failed */
	u32				taking;	/* being taken down: already down to an OMCI unlock */
	struct lan_loop_hold		hold;
	u8				id[LAN_LOOP_ID_LEN];
};

static void loop_probe_send(struct lan_loop *l, unsigned int port)
{
	struct sk_buff *skb = netdev_alloc_skb(l->ndev, LAN_LOOP_FRAME_LEN);

	if (!skb) {
		l->ndev->stats.tx_dropped++;
		return;
	}
	rcu_read_lock();
	lan_loop_probe_build(skb_put(skb, LAN_LOOP_FRAME_LEN), lan_loop_own_addr(l->ndev),
			     l->id, port);
	rcu_read_unlock();
	if (l->ops->xmit(l->ndev, skb, port))
		l->ndev->stats.tx_dropped++;
}

/* Gate @p, logging a failure once per run of failures; -> true when it took. */
static bool loop_gate(struct lan_loop *l, unsigned int p, bool down)
{
	int rc = l->ops->gate(l->ndev, p, down);

	if (!rc) {
		l->failed &= ~BIT(p);
		return true;
	}
	if (!(l->failed & BIT(p)))
		netdev_err(l->ndev, "loop detection FAILED: LAN port %u %s (%d), retried every %u s, logged again once it takes\n",
			   p, down ? "looped but did not go down" : "did not come back up", rc,
			   max(READ_ONCE(loop_probe_s), 1U));
	l->failed |= BIT(p);
	return false;
}

/* Each period: release the ports whose hold expired, take down the ports found
 * looped (and those whose take-down failed before), then probe (a die without
 * the engine). A port is held only once its take-down took. */
static void loop_work(struct work_struct *w)
{
	struct lan_loop *l = container_of(to_delayed_work(w), struct lan_loop, work);
	bool on = READ_ONCE(loop_detect);
	unsigned long now = jiffies, flags;
	u32 due, take, released = 0, downed = 0, again = 0;
	unsigned int p;

	take = l->engine ? l->engine->read(l->hw, on, READ_ONCE(l->hold.down) | READ_ONCE(l->retry)) : 0;
	spin_lock_irqsave(&l->lock, flags);
	take = on ? (take | l->seen | l->retry) & ~l->hold.down : 0;
	l->taking = take;
	due = lan_loop_hold_due(&l->hold, now, !on) | (on ? 0 : l->retry);
	l->seen = 0;
	spin_unlock_irqrestore(&l->lock, flags);

	for (p = 0; p < LAN_LOOP_PORTS; p++) {
		if (!(due & BIT(p)))
			continue;
		if (!loop_gate(l, p, false)) {
			again |= BIT(p) & ~l->hold.down;	/* a half-gated port, detection off */
			continue;
		}
		released |= BIT(p);
		if (l->hold.down & BIT(p))
			netdev_warn(l->ndev, "loop detection: LAN port %u forwarding again\n", p);
	}
	for (p = 0; p < LAN_LOOP_PORTS; p++) {
		if (!(take & BIT(p)))
			continue;
		if (!loop_gate(l, p, true)) {
			again |= BIT(p);
			continue;
		}
		downed |= BIT(p);
		netdev_warn(l->ndev, "loop detected: LAN port %u down for %u s\n", p, READ_ONCE(loop_block_s));
	}
	spin_lock_irqsave(&l->lock, flags);
	l->hold.down &= ~released;
	l->retry = again;
	lan_loop_hold_add(&l->hold, downed, now, msecs_to_jiffies(READ_ONCE(loop_block_s) * 1000U));
	l->taking = 0;
	spin_unlock_irqrestore(&l->lock, flags);
	if (released && l->engine)
		l->engine->rearm(l->hw, released, on);

	if (on && !l->engine && netif_running(l->ndev))
		for (p = 0; p < LAN_LOOP_PORTS; p++)
			if (l->lan & ~READ_ONCE(l->hold.down) & BIT(p))
				loop_probe_send(l, p);
	schedule_delayed_work(&l->work, max(READ_ONCE(loop_probe_s), 1U) * HZ);
}

static void loop_stop(void *data)
{
	disable_delayed_work_sync(&((struct lan_loop *)data)->work);
}

/* -> NULL when out of memory. The worker ends with @dev. */
struct lan_loop *lan_loop_attach(struct device *dev, struct net_device *ndev, u32 lan_ports,
				 const struct lan_loop_ops *ops,
				 const struct lan_loop_engine *engine, void *hw)
{
	struct lan_loop *l = devm_kzalloc(dev, sizeof(*l), GFP_KERNEL);

	if (!l)
		return NULL;
	l->ndev = ndev;
	l->ops = ops;
	l->engine = engine;
	l->hw = hw;
	l->lan = lan_ports;
	spin_lock_init(&l->lock);
	INIT_DELAYED_WORK(&l->work, loop_work);
	return devm_add_action_or_reset(dev, loop_stop, l) ? NULL : l;
}
EXPORT_SYMBOL_GPL(lan_loop_attach);

/* Once the switch is up. A die whose engine does not take, or that has neither
 * an engine nor a CPU probe path, says so and detects nothing. */
void lan_loop_start(struct lan_loop *l)
{
	if (!l)
		return;
	get_random_bytes(l->id, sizeof(l->id));
	if (l->engine ? l->engine->arm(l->hw, READ_ONCE(loop_detect)) : !l->ops->xmit) {
		netdev_err(l->ndev, "loop detection FAILED: unavailable, %s\n",
			   l->engine ? "the switch engine did not take" : "no engine and no CPU probe path");
		return;
	}
	loop_ethertype = l->engine ? l->engine->ethertype : LAN_LOOP_ETHERTYPE;
	netdev_info(l->ndev, "loop detection: %s (ethertype %#06x) on LAN ports %#x, on=%d\n",
		    l->engine ? "switch engine" : "CPU probe", loop_ethertype, l->lan, READ_ONCE(loop_detect));
	schedule_delayed_work(&l->work, max(READ_ONCE(loop_probe_s), 1U) * HZ);
}
EXPORT_SYMBOL_GPL(lan_loop_start);

/* Our own frame came back from the switch: note its port if it is our probe. RCU read side (NAPI). */
void lan_loop_rx(struct lan_loop *l, const u8 *f, unsigned int len, unsigned int rx_port)
{
	unsigned long flags;
	int tx, p;

	if (!l || l->engine || !READ_ONCE(loop_detect))
		return;
	tx = lan_loop_probe_tx_port(f, len, lan_loop_own_addr(l->ndev), l->id);
	if (tx < 0)
		return;
	spin_lock_irqsave(&l->lock, flags);
	p = lan_loop_port_to_block(tx, rx_port, l->lan, l->hold.down | l->retry | l->seen);
	if (p >= 0)
		l->seen |= BIT(p);
	spin_unlock_irqrestore(&l->lock, flags);
	if (p >= 0)
		mod_delayed_work(system_wq, &l->work, 0);
}
EXPORT_SYMBOL_GPL(lan_loop_rx);

static bool loop_held(struct lan_loop *l, unsigned int port)
{
	unsigned long flags;
	bool held;

	spin_lock_irqsave(&l->lock, flags);
	held = (l->hold.down | l->taking) & BIT(port);
	spin_unlock_irqrestore(&l->lock, flags);
	return held;
}

bool lan_loop_port_down(struct lan_loop *l, unsigned int port)
{
	return l && port < LAN_LOOP_PORTS && loop_held(l, port);
}
EXPORT_SYMBOL_GPL(lan_loop_port_down);

MODULE_DESCRIPTION("LAN loop detection");
MODULE_LICENSE("GPL");
