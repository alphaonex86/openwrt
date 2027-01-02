// SPDX-License-Identifier: GPL-2.0
/* TIER: FAMILY */
/* The NE's IEEE 1588 timer as a PTP hardware clock. The timer runs from reset; it takes a new time only through its
 * load registers, at a nanosecond match (settime, adjtime) or at the PON MAC's superframe match (the OLT's time of
 * day): one load at a time, the last request wins. */
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/ptp_clock_kernel.h>
#include <linux/spinlock.h>

#include "cortina-access.h"
#include "cortina-ni.h"

#define PTP_LOAD_LEAD_NS	50000	/* now -> match: room to write the load registers */
#define PTP_LOAD_WAIT_US	1000
#define PTP_MAX_ADJ_PPB		100000000	/* 10 %, linear on the board from 0x40000000 to 0xffffffff */

struct cortina_ptp {
	struct device		*dev;
	void __iomem		*ne;
	spinlock_t		lock;	/* the load registers, and a time read */
	struct ptp_clock_info	info;
	struct ptp_clock	*clock;
};

static struct cortina_ptp *cortina_ptp;	/* the one NE, for the GPON driver */

/* the three words are not latched together: a second that turns between them is read again */
static u64 ptp_now(void __iomem *ne, struct ptp_system_timestamp *sts)
{
	u32 ns, sec_lo, sec_hi;

	do {
		ptp_read_system_prets(sts);
		ns = readl(ne + CA_NI_PTP_TIME_NS);
		ptp_read_system_postts(sts);
		sec_hi = readl(ne + CA_NI_PTP_TIME_SEC_HI) & 0xffff;
		sec_lo = readl(ne + CA_NI_PTP_TIME_SEC_LO);
	} while (readl(ne + CA_NI_PTP_TIME_NS) < ns);
	return ((u64)sec_hi << 32 | sec_lo) * NSEC_PER_SEC + ns;
}

/* disarms a load still waiting, so that it never takes half of the new time */
static void ptp_load_stage(void __iomem *ne, u64 sec, u32 nsec)
{
	writel(0, ne + CA_NI_PTP_MATCH_LOAD);
	writel(lower_32_bits(sec), ne + CA_NI_PTP_LOAD_SEC_LO);
	writel(upper_32_bits(sec) & 0xffff, ne + CA_NI_PTP_LOAD_SEC_HI);
	writel(nsec, ne + CA_NI_PTP_LOAD_NS);
}

/* the timer becomes @base + @delta, @base being its own time now when @relative */
static int ptp_step(struct cortina_ptp *p, bool relative, s64 delta)
{
	unsigned long flags;
	u64 now, target;
	u32 v, nsec;
	int ret;

	spin_lock_irqsave(&p->lock, flags);
	now = ptp_now(p->ne, NULL);
	target = (relative ? now : 0) + delta + PTP_LOAD_LEAD_NS;
	target = div_u64_rem(target, NSEC_PER_SEC, &nsec);
	if (target >= KTIME_SEC_MAX) {	/* a step below zero wraps to there too */
		spin_unlock_irqrestore(&p->lock, flags);
		return -ERANGE;
	}
	ptp_load_stage(p->ne, target, nsec);
	div_u64_rem(now + PTP_LOAD_LEAD_NS, NSEC_PER_SEC, &nsec);
	writel(nsec, p->ne + CA_NI_PTP_MATCH_NS);
	writel(CA_NI_PTP_MATCH_LOAD_LOCAL, p->ne + CA_NI_PTP_MATCH_LOAD);
	ret = readl_poll_timeout_atomic(p->ne + CA_NI_PTP_MATCH_LOAD, v, !(v & CA_NI_PTP_MATCH_LOAD_LOCAL),
					1, PTP_LOAD_WAIT_US);
	if (ret)
		writel(0, p->ne + CA_NI_PTP_MATCH_LOAD);
	spin_unlock_irqrestore(&p->lock, flags);
	if (ret)
		dev_warn_ratelimited(p->dev, "PTP clock: the timer did not take its new time\n");
	return ret;
}

static int ptp_gettimex(struct ptp_clock_info *info, struct timespec64 *ts, struct ptp_system_timestamp *sts)
{
	struct cortina_ptp *p = container_of(info, struct cortina_ptp, info);
	unsigned long flags;
	u64 now;

	spin_lock_irqsave(&p->lock, flags);
	now = ptp_now(p->ne, sts);
	spin_unlock_irqrestore(&p->lock, flags);
	*ts = ns_to_timespec64(now);
	return 0;
}

static int ptp_settime(struct ptp_clock_info *info, const struct timespec64 *ts)
{
	if (!timespec64_valid_strict(ts))
		return -EINVAL;
	return ptp_step(container_of(info, struct cortina_ptp, info), false, timespec64_to_ns(ts));
}

static int ptp_adjtime(struct ptp_clock_info *info, s64 delta)
{
	return ptp_step(container_of(info, struct cortina_ptp, info), true, delta);
}

static int ptp_adjfine(struct ptp_clock_info *info, long scaled_ppm)
{
	struct cortina_ptp *p = container_of(info, struct cortina_ptp, info);

	writel(adjust_by_scaled_ppm(CA_NI_PTP_PERIOD_UNITY, scaled_ppm), p->ne + CA_NI_PTP_PERIOD);
	return 0;
}

int cortina_ni_ptp_tod_arm(void __iomem *superframe_reg, u32 superframe, u64 sec, u32 nsec)
{
	struct cortina_ptp *p = READ_ONCE(cortina_ptp);
	unsigned long flags;

	if (!p)
		return -ENODEV;
	if (sec >= KTIME_SEC_MAX || nsec >= NSEC_PER_SEC)
		return -EINVAL;
	spin_lock_irqsave(&p->lock, flags);
	ptp_load_stage(p->ne, sec, nsec);
	writel(superframe, superframe_reg);
	writel(CA_NI_PTP_MATCH_LOAD_PON, p->ne + CA_NI_PTP_MATCH_LOAD);
	spin_unlock_irqrestore(&p->lock, flags);
	return 0;
}
EXPORT_SYMBOL_GPL(cortina_ni_ptp_tod_arm);

int cortina_ni_ptp_tod_late(u64 sec, u32 nsec, u64 late_ns)
{
	struct cortina_ptp *p = READ_ONCE(cortina_ptp);
	unsigned long flags;
	bool missed;

	if (!p)
		return -ENODEV;
	spin_lock_irqsave(&p->lock, flags);
	missed = readl(p->ne + CA_NI_PTP_MATCH_LOAD) & CA_NI_PTP_MATCH_LOAD_PON;
	if (missed)
		writel(0, p->ne + CA_NI_PTP_MATCH_LOAD);
	spin_unlock_irqrestore(&p->lock, flags);
	return missed ? ptp_step(p, false, sec * NSEC_PER_SEC + nsec + late_ns) : 0;
}
EXPORT_SYMBOL_GPL(cortina_ni_ptp_tod_late);

static void cortina_ni_ptp_remove(void *data)
{
	struct cortina_ptp *p = data;

	WRITE_ONCE(cortina_ptp, NULL);
	ptp_clock_unregister(p->clock);
}

int cortina_ni_ptp_probe(struct cortina_ni *ni)
{
	struct cortina_ptp *p = devm_kzalloc(ni->dev, sizeof(*p), GFP_KERNEL);

	if (!p)
		return -ENOMEM;
	p->dev = ni->dev;
	p->ne = ni->win[CA_NI_WIN_NI];
	spin_lock_init(&p->lock);
	p->info = (struct ptp_clock_info){
		.owner		= THIS_MODULE,
		.name		= "cortina-ni",
		.max_adj	= PTP_MAX_ADJ_PPB,
		.gettimex64	= ptp_gettimex,
		.settime64	= ptp_settime,
		.adjtime	= ptp_adjtime,
		.adjfine	= ptp_adjfine,
	};
	/* the boot loader may leave another rate; the timer runs from reset, stock sets the bit all the same */
	writel(CA_NI_PTP_PERIOD_UNITY, p->ne + CA_NI_PTP_PERIOD);
	writel(readl(p->ne + CA_NI_PTP_PPS_CFG_0) | CA_NI_PTP_PPS_CFG_0_EN, p->ne + CA_NI_PTP_PPS_CFG_0);
	p->clock = ptp_clock_register(&p->info, ni->dev);
	if (IS_ERR(p->clock))
		return PTR_ERR(p->clock);
	WRITE_ONCE(cortina_ptp, p);
	return devm_add_action_or_reset(ni->dev, cortina_ni_ptp_remove, p);
}
