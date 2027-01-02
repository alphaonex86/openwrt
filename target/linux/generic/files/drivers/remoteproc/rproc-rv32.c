// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CORE */
/*
 * One remoteproc per RV32 core running our own firmware (package rproc-fw-rv32, ABI rproc-fw-rv32.h),
 * e.g. the RTL9607F packet engines (cortina,pe-rproc). Reset bits, clock gate and memory come from DT.
 */
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/list.h>
#include <linux/log2.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/remoteproc.h>
#include <linux/remoteproc/rproc-fw-rv32.h>
#include <linux/stringify.h>
#include <linux/virtio_ring.h>
#include <linux/workqueue.h>

#include "remoteproc_internal.h"

#define RV32_WATCH_PERIOD_MS	1000
#define RV32_WATCH_MISSES		3	/* heartbeat unchanged this many periods = core stuck */
#define RV32_RESTART_MAX	3	/* restarts without a healthy period between them, then the core stays stopped */
#define RV32_HEALTHY_PERIODS	60	/* heartbeats in a row that give a core its restarts back */

/* The core's address translation unit (DT reg): one entry is written through the DATA words, then committed by CTL. */
#define RV32_ATU_CTL		0x00	/* [7:0] entry enables, [29:24] entry index, [31] write strobe */
#define RV32_ATU_IN		0x04	/* input address [31:16] to match */
#define RV32_ATU_MASK		0x08	/* input address bits [31:16] compared */
#define RV32_ATU_OUT		0x0c	/* output address [34:16] */
#define RV32_ATU_ATTR		0x10	/* AXI attribute overrides: none */
#define RV32_ATU_ENTRY_RESET	0	/* the reset vector's 64 KiB, enabled by hardware onto another target */
#define RV32_ATU_ENTRY_RAM	1
#define RV32_RESET_VECTOR	0xbfc00000
#define RV32_ATU_WRITE		BIT(31)

/* The peripheral block (DT reg 1, shared by the cores): a firmware rings its host by letting timer 5 expire. */
#define RV32_PER_TIMER5		BIT(5)
#define RV32_PER_INT_STAT	0x08
#define RV32_PER_INT_EN		0x10
#define RV32_PER_TIMER5_ACK	0xd4

struct rv32_rproc {
	struct device *dev;
	struct rproc *rproc;
	struct regmap *syscon;
	u32 rst_reg, rst_first, rst_second;	/* deassert order: first, 1 ms, second */
	u32 gate_reg, gate_bit;			/* set = clock gated */
	void __iomem *atu;			/* NULL: the core's address 0 already is mem_pa (virt) */
	void __iomem *per;			/* NULL: no doorbell, the firmware cannot call the host */
	void __iomem *mem;
	phys_addr_t mem_pa;			/* the bus address of the core's address 0 */
	size_t mem_size;
	u32 ncfg, cfg[RFW_HOST_CFG_WORDS];	/* DT firmware-cfg, handed to the firmware's host resource */
	struct rfw_status __iomem *status;	/* from the firmware's vendor resource */
	u32 last_heartbeat;
	unsigned int misses, healthy;		/* periods in a row without / with a new heartbeat */
	unsigned int restarts;			/* since the last healthy period */
	struct delayed_work watch;
	struct work_struct give_up;
	struct list_head doorbell;		/* in rv32_doorbells */
};

static LIST_HEAD(rv32_doorbells);		/* the cores sharing the doorbell line */
static DEFINE_SPINLOCK(rv32_doorbells_lock);

static int rv32_rproc_bits(struct rv32_rproc *rp, u32 reg, u32 mask, u32 val)
{
	int ret = regmap_update_bits(rp->syscon, reg, mask, val);

	if (ret)
		dev_err(rp->dev, "syscon 0x%x mask 0x%08x <- 0x%08x failed: %d\n", reg, mask, val, ret);
	return ret;
}

/* Both resets asserted, then the clock gated: the core runs no code we did not load. */
static int rv32_rproc_hold(struct rv32_rproc *rp)
{
	u32 both = BIT(rp->rst_first) | BIT(rp->rst_second);

	return rv32_rproc_bits(rp, rp->rst_reg, both, both) ?:
	       rv32_rproc_bits(rp, rp->gate_reg, BIT(rp->gate_bit), BIT(rp->gate_bit));
}

static void rv32_rproc_atu_entry(struct rv32_rproc *rp, u32 idx, u32 in, size_t size)
{
	u32 en = (readl(rp->atu + RV32_ATU_CTL) & 0xff) | BIT(idx);

	writel(in >> 16, rp->atu + RV32_ATU_IN);
	writel((u32)-(size >> 16) & 0xffff, rp->atu + RV32_ATU_MASK);
	writel(rp->mem_pa >> 16, rp->atu + RV32_ATU_OUT);
	writel(0, rp->atu + RV32_ATU_ATTR);
	writel(RV32_ATU_WRITE | (idx << 24) | en, rp->atu + RV32_ATU_CTL);
}

/* Both entries land on mem_pa: the reset vector's 64 KiB (the hardware default targets elsewhere, the core would
 * fetch foreign code and may wedge its bus port) and the link window [0, mem_size). Written with the core held,
 * before its first release. */
static void rv32_rproc_atu_map(struct rv32_rproc *rp)
{
	if (!rp->atu)
		return;
	rv32_rproc_atu_entry(rp, RV32_ATU_ENTRY_RESET, RV32_RESET_VECTOR, SZ_64K);
	rv32_rproc_atu_entry(rp, RV32_ATU_ENTRY_RAM, 0, rp->mem_size);
}

/* Not from the watch, which the stop waits for. */
static void rv32_rproc_give_up(struct work_struct *work)
{
	struct rv32_rproc *rp = container_of(work, struct rv32_rproc, give_up);
	int ret = rproc_shutdown(rp->rproc);

	if (ret)
		dev_err(rp->dev, "the stop after the last restart failed: %d\n", ret);
}

static void rv32_rproc_give_up_cancel(void *data)
{
	struct rv32_rproc *rp = data;

	cancel_work_sync(&rp->give_up);
}

/* Lets remoteproc restart the core; out of restarts, holds it in reset and stops it as user space would: its rpmsg
 * device goes, so what used it falls back to the host. User space may start it again. */
static void rv32_rproc_fault(struct rv32_rproc *rp, enum rproc_crash_type type, const char *what)
{
	bool stop = rp->restarts >= RV32_RESTART_MAX;

	dev_err(rp->dev, "%s: magic 0x%08x state %u mcause 0x%x mepc 0x%x mtval 0x%x%s\n", what,
		readl(&rp->status->magic), readl(&rp->status->state), readl(&rp->status->mcause),
		readl(&rp->status->mepc), readl(&rp->status->mtval),
		stop ? "; left stopped after " __stringify(RV32_RESTART_MAX) " restarts" : "");
	rp->restarts = stop ? 0 : rp->restarts + 1;
	if (stop) {
		rv32_rproc_hold(rp);	/* logs its own failure */
		schedule_work(&rp->give_up);
	} else {
		rproc_report_crash(rp->rproc, type);
	}
}

static void rv32_rproc_watch(struct work_struct *work)
{
	struct rv32_rproc *rp = container_of(work, struct rv32_rproc, watch.work);
	u32 magic = readl(&rp->status->magic), state = readl(&rp->status->state);
	u32 heartbeat = readl(&rp->status->heartbeat);

	if (magic != RFW_STATUS_MAGIC || state == RFW_STATE_FAULT) {
		rv32_rproc_fault(rp, RPROC_FATAL_ERROR, "firmware fault");
		return;
	}
	rp->misses = heartbeat == rp->last_heartbeat ? rp->misses + 1 : 0;
	rp->healthy = rp->misses ? 0 : rp->healthy + 1;
	rp->last_heartbeat = heartbeat;
	if (rp->misses >= RV32_WATCH_MISSES) {
		rv32_rproc_fault(rp, RPROC_WATCHDOG, "heartbeat stuck");
		return;
	}
	if (rp->healthy >= RV32_HEALTHY_PERIODS)
		rp->restarts = 0;
	schedule_delayed_work(&rp->watch, msecs_to_jiffies(RV32_WATCH_PERIOD_MS));
}

static int rv32_rproc_start(struct rproc *rproc)
{
	struct rv32_rproc *rp = rproc->priv;
	int ret;

	if (!rp->status) {
		dev_err(rp->dev, "the firmware declares no status resource: it cannot be watched, not started\n");
		return -EINVAL;
	}
	if (rproc->bootaddr) {
		dev_err(rp->dev, "firmware entry 0x%llx: the core starts at 0\n", (u64)rproc->bootaddr);
		return -EINVAL;
	}
	ret = rv32_rproc_hold(rp);	/* another syscon writer may have released the resets meanwhile */
	if (ret)
		return ret;
	rv32_rproc_atu_map(rp);
	ret = rv32_rproc_bits(rp, rp->gate_reg, BIT(rp->gate_bit), 0) ?:
	      rv32_rproc_bits(rp, rp->rst_reg, BIT(rp->rst_first), 0);
	if (ret)
		return ret;
	usleep_range(1000, 1500);
	ret = rv32_rproc_bits(rp, rp->rst_reg, BIT(rp->rst_second), 0);
	if (ret)
		return ret;
	rp->last_heartbeat = readl(&rp->status->heartbeat);
	rp->misses = 0;
	rp->healthy = 0;
	schedule_delayed_work(&rp->watch, msecs_to_jiffies(RV32_WATCH_PERIOD_MS));
	return 0;
}

static int rv32_rproc_stop(struct rproc *rproc)
{
	struct rv32_rproc *rp = rproc->priv;

	cancel_delayed_work_sync(&rp->watch);
	return rv32_rproc_hold(rp);
}

static void *rv32_rproc_da_to_va(struct rproc *rproc, u64 da, size_t len, bool *is_iomem)
{
	struct rv32_rproc *rp = rproc->priv;

	if (da >= rp->mem_size || len > rp->mem_size - da)
		return NULL;
	if (is_iomem)
		*is_iomem = true;
	return (void __force *)(rp->mem + da);
}

/* Written into the cached table, which remoteproc copies over the loaded image's before the start. */
static void rv32_rproc_fill_host(struct rv32_rproc *rp, struct rfw_rsc_host *h)
{
	h->pa_lo = lower_32_bits(rp->mem_pa);
	h->pa_hi = upper_32_bits(rp->mem_pa);
	h->ncfg = rp->ncfg;
	memcpy(h->cfg, rp->cfg, sizeof(h->cfg));
	dev_info(rp->dev, "host resource: RAM at %pa, %u firmware-cfg word(s)\n", &rp->mem_pa, rp->ncfg);
}

static int rv32_rproc_handle_rsc(struct rproc *rproc, u32 type, void *rsc, int offset, int avail)
{
	struct rv32_rproc *rp = rproc->priv;
	const size_t hdr = sizeof(u32);		/* the core passes the entry past its type */
	const struct rfw_rsc_status *st = rsc - hdr;
	size_t need;

	if (type == RFW_RSC_STATUS)
		need = sizeof(struct rfw_rsc_status);
	else if (type == RFW_RSC_HOST)
		need = sizeof(struct rfw_rsc_host);
	else
		return RSC_IGNORED;
	if (avail < (int)(need - hdr)) {
		dev_err(rp->dev, "resource %u at 0x%x truncated: %d bytes, %zu needed\n", type, offset, avail,
			need - hdr);
		return -EINVAL;
	}
	if (type == RFW_RSC_HOST) {
		rv32_rproc_fill_host(rp, rsc - hdr);
		return RSC_HANDLED;
	}
	if (st->len < sizeof(struct rfw_status) || !rv32_rproc_da_to_va(rproc, st->da, st->len, NULL)) {
		dev_err(rp->dev, "status resource at 0x%x: bad (da 0x%x len %u)\n", offset, st->da, st->len);
		return -EINVAL;
	}
	rp->status = (struct rfw_status __iomem *)(rp->mem + st->da);
	return RSC_HANDLED;
}

/* The carve-out must sit inside the PE RAM window rp->mem maps. */
static bool rv32_carveout_fits(struct rv32_rproc *rp, const char *name, u32 da, size_t len)
{
	if (da >= rp->mem_size || len > rp->mem_size - da) {
		dev_err(rp->dev, "carveout %s da 0x%x len 0x%zx outside the %zu KiB PE RAM\n",
			name, da, len, rp->mem_size / 1024);
		return false;
	}
	return true;
}

/* The vdev's vrings live in the PE's own RAM, in the window rp->mem maps: the alloc/release
 * callbacks ioremap/iounmap them, the pattern of xlnx_r5_remoteproc.c (tcm_mem_map, drivers/remoteproc/
 * xlnx_r5_remoteproc.c:611). Without them the core DMA-allocates them in host DDR instead. The vdev
 * buffer is registered without callbacks, see rv32_rsc_scan_cb. */
static int rv32_carveout_map(struct rproc *rproc, struct rproc_mem_entry *mem)
{
	struct rv32_rproc *rp = rproc->priv;
	void __iomem *va;

	if (!rv32_carveout_fits(rp, mem->name, mem->da, mem->len))
		return -EINVAL;
	va = ioremap_wc(rp->mem_pa + mem->da, mem->len);
	if (!va) {
		dev_err(rp->dev, "cannot map carveout %s at %pa size 0x%zx\n",
			mem->name, &rp->mem_pa, mem->len);
		return -ENOMEM;
	}
	mem->va = va;
	return 0;
}

static int rv32_carveout_release(struct rproc *rproc, struct rproc_mem_entry *mem)
{
	if (mem->va)	/* never mapped: the boot failed before the allocation */
		iounmap(mem->va);
	return 0;
}

struct rv32_rsc_scan {
	struct rv32_rproc *rp;
	int vdevs;	/* vdevs seen so far: the core indexes vdevs by their table order */
};

/* Registers the fw's vdev carve-outs (the buffer and each vring) over the PE RAM, before the core
 * sees the table: rproc_handle_carveout/rproc_parse_vring then find them by name and leave the
 * host-DDR allocation alone. Any other resource type is none of our concern here. */
static int rv32_rsc_scan_cb(u32 type, void *rsc, int offset, int avail, void *data)
{
	struct rv32_rsc_scan *scan = data;
	struct rv32_rproc *rp = scan->rp;
	struct rproc_mem_entry *mem;
	int i;

	if (type == RFW_RSC_CARVEOUT) {
		const struct fw_rsc_carveout *c = rsc;
		int vdev, end = 0;

		if (avail < (int)sizeof(*c)) {
			dev_err(rp->dev, "carveout rsc at 0x%x truncated: %d bytes\n", offset, avail);
			return -EINVAL;
		}
		/* exactly "vdev<N>buffer": %n is reached only past "buffer", then the name must end */
		if (strnlen((const char *)c->name, sizeof(c->name)) == sizeof(c->name)) {
			dev_err(rp->dev, "carveout rsc at 0x%x: name not terminated\n", offset);
			return -EINVAL;
		}
		if (sscanf((const char *)c->name, "vdev%dbuffer%n", &vdev, &end) == 1 && end &&
		    !c->name[end]) {
			/* The core looks the buffer up by this name (remoteproc_virtio.c:385) and, with
			 * mem->va set, takes pa = rproc_va_to_pa(va) (:400-403) — wrong for an ioremap
			 * address. Register it without alloc callbacks and va NULL, dma carrying the PE
			 * bus address, so the core takes pa = mem->dma (:406) for dma_declare_coherent_memory. */
			if (!rv32_carveout_fits(rp, (const char *)c->name, c->da, c->len))
				return -EINVAL;
			mem = rproc_mem_entry_init(rp->dev, NULL, rp->mem_pa + c->da, c->len, c->da,
						   NULL, NULL, "%s", c->name);
		} else {
			mem = rproc_mem_entry_init(rp->dev, NULL, 0, c->len, c->da,
						   rv32_carveout_map, rv32_carveout_release, "%s", c->name);
		}
		if (!mem)
			return -ENOMEM;
		rproc_add_carveout(rp->rproc, mem);
		return 0;
	}
	if (type != RFW_RSC_VDEV)
		return 0;

	{
		const struct fw_rsc_vdev *v = rsc;

		if (avail < (int)sizeof(*v) || !v->num_of_vrings || v->num_of_vrings > 2) {
			dev_err(rp->dev, "vdev %d at 0x%x: %u vrings (1-2 expected)\n",
				scan->vdevs, offset, v->num_of_vrings);
			return -EINVAL;
		}
		for (i = 0; i < v->num_of_vrings; i++) {
			const struct fw_rsc_vdev_vring *vr = &v->vring[i];
			unsigned int size;

			if (avail < (int)(sizeof(*v) + (i + 1) * sizeof(*vr))) {
				dev_err(rp->dev, "vdev %d vring %d at 0x%x truncated\n",
					scan->vdevs, i, offset);
				return -EINVAL;
			}
			if (!vr->num || !vr->align || vr->align & (vr->align - 1)) {
				dev_err(rp->dev, "vdev %d vring %d: num %u align %u\n",
					scan->vdevs, i, vr->num, vr->align);
				return -EINVAL;
			}
			/* the same size the core computes for the request it checks us against */
			size = PAGE_ALIGN(vring_size(vr->num, vr->align));
			mem = rproc_mem_entry_init(rp->dev, NULL, 0, size, vr->da,
						   rv32_carveout_map, rv32_carveout_release,
						   "vdev%dvring%d", scan->vdevs, i);
			if (!mem)
				return -ENOMEM;
			rproc_add_carveout(rp->rproc, mem);
		}
	}
	scan->vdevs++;
	return 0;
}

static int rv32_rproc_parse_fw(struct rproc *rproc, const struct firmware *fw)
{
	struct rv32_rsc_scan scan = { .rp = rproc->priv };
	int ret;

	ret = rproc_elf_load_rsc_table(rproc, fw);
	if (ret)
		return ret;
	ret = rsc_table_for_each_entry(rproc->table_ptr, rproc->table_sz,
				       &rproc->dev, rv32_rsc_scan_cb, &scan);
	if (ret) {
		/* the core skips its own cleanup on a parse_fw error: drop what this scan registered */
		dev_err(&rproc->dev, "vdev carve-out registration failed: %d\n", ret);
		rproc_resource_cleanup(rproc);
		kfree(rproc->cached_table);
		rproc->cached_table = NULL;
		rproc->table_ptr = NULL;
	}
	return ret;
}

/* Nothing rings the core: the firmware polls its rings. */
static void rv32_rproc_kick(struct rproc *rproc, int vq_id)
{
}

static const struct rproc_ops rv32_rproc_ops = {
	.start = rv32_rproc_start,
	.stop = rv32_rproc_stop,
	.kick = rv32_rproc_kick,
	.da_to_va = rv32_rproc_da_to_va,
	.handle_rsc = rv32_rproc_handle_rsc,
	.parse_fw = rv32_rproc_parse_fw,
	.find_loaded_rsc_table = rproc_elf_find_loaded_rsc_table,
	.load = rproc_elf_load_segments,
	.sanity_check = rproc_elf_sanity_check,
	.get_boot_addr = rproc_elf_get_boot_addr,
};

static int rv32_rproc_of(struct rv32_rproc *rp, struct device_node *np)
{
	struct reserved_mem *rmem;
	struct device_node *mem_np;
	u32 rst[3], gate[2];
	int ret;

	rp->syscon = syscon_regmap_lookup_by_phandle(np, "syscon");
	if (IS_ERR(rp->syscon))
		return dev_err_probe(rp->dev, PTR_ERR(rp->syscon), "syscon\n");
	ret = of_property_read_u32_array(np, "reset-bits", rst, ARRAY_SIZE(rst)) ?:
	      of_property_read_u32_array(np, "clock-gate", gate, ARRAY_SIZE(gate));
	if (ret)
		return dev_err_probe(rp->dev, ret, "reset-bits = <reg first second>, clock-gate = <reg bit>\n");
	if (rst[1] > 31 || rst[2] > 31 || rst[1] == rst[2] || gate[1] > 31)
		return dev_err_probe(rp->dev, -EINVAL, "reset bits %u/%u, gate bit %u\n", rst[1], rst[2], gate[1]);
	rp->rst_reg = rst[0];
	rp->rst_first = rst[1];
	rp->rst_second = rst[2];
	rp->gate_reg = gate[0];
	rp->gate_bit = gate[1];

	ret = of_property_count_u32_elems(np, "firmware-cfg");
	if (ret == -EINVAL)
		ret = 0;			/* no property: the firmware runs without its board words */
	if (ret < 0 || ret > RFW_HOST_CFG_WORDS)
		return dev_err_probe(rp->dev, ret < 0 ? ret : -EINVAL, "firmware-cfg: %d words, at most %d\n", ret,
				     RFW_HOST_CFG_WORDS);
	rp->ncfg = ret;
	ret = rp->ncfg ? of_property_read_u32_array(np, "firmware-cfg", rp->cfg, rp->ncfg) : 0;
	if (ret)
		return dev_err_probe(rp->dev, ret, "firmware-cfg\n");

	mem_np = of_parse_phandle(np, "memory-region", 0);
	if (!mem_np)
		return dev_err_probe(rp->dev, -EINVAL, "no memory-region\n");
	rmem = of_reserved_mem_lookup(mem_np);
	of_node_put(mem_np);
	if (!rmem)
		return dev_err_probe(rp->dev, -EINVAL, "memory-region is not reserved memory\n");
	rp->mem = devm_ioremap_wc(rp->dev, rmem->base, rmem->size);
	if (!rp->mem)
		return dev_err_probe(rp->dev, -ENOMEM, "map %pa size %pa\n", &rmem->base, &rmem->size);
	rp->mem_pa = rmem->base;
	rp->mem_size = rmem->size;

	if (!of_property_present(np, "reg")) {
		dev_info(rp->dev, "no ATU reg: the core's address 0 is taken as %pa\n", &rp->mem_pa);
		return 0;
	}
	if (!is_power_of_2(rp->mem_size) || rp->mem_size < SZ_64K || rp->mem_size > SZ_2G ||
	    !IS_ALIGNED(rp->mem_pa, rp->mem_size) || rp->mem_pa >> 35)
		return dev_err_probe(rp->dev, -EINVAL, "PE RAM %pa size 0x%zx: no single ATU entry maps it\n",
				     &rp->mem_pa, rp->mem_size);
	rp->atu = devm_platform_ioremap_resource(to_platform_device(rp->dev), 0);
	if (IS_ERR(rp->atu))
		return dev_err_probe(rp->dev, PTR_ERR(rp->atu), "ATU reg\n");
	return 0;
}

/* One line and one status bit for every core: whoever acknowledges makes every core's thread look at its rings,
 * after the acknowledge, so a doorbell rung meanwhile interrupts again. */
static irqreturn_t rv32_rproc_doorbell(int irq, void *data)
{
	struct rv32_rproc *rp = data;

	if (!(readl(rp->per + RV32_PER_INT_STAT) & RV32_PER_TIMER5))
		return IRQ_NONE;
	writel(1, rp->per + RV32_PER_TIMER5_ACK);
	spin_lock(&rv32_doorbells_lock);
	list_for_each_entry(rp, &rv32_doorbells, doorbell)
		irq_wake_thread(irq, rp);
	spin_unlock(&rv32_doorbells_lock);
	return IRQ_HANDLED;
}

static irqreturn_t rv32_rproc_rings(int irq, void *data)
{
	struct rv32_rproc *rp = data;
	int id;

	for (id = 0; id <= rp->rproc->max_notifyid; id++)
		rproc_vq_interrupt(rp->rproc, id);
	return IRQ_HANDLED;
}

static void rv32_rproc_doorbell_unlink(void *data)
{
	struct rv32_rproc *rp = data;

	spin_lock_irq(&rv32_doorbells_lock);
	list_del(&rp->doorbell);
	spin_unlock_irq(&rv32_doorbells_lock);
}

static int rv32_rproc_doorbell_of(struct rv32_rproc *rp, struct platform_device *pdev)
{
	struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	int irq, ret;

	if (!res)
		return 0;
	rp->per = devm_ioremap(rp->dev, res->start, resource_size(res));	/* not requested: the cores share it */
	if (!rp->per)
		return dev_err_probe(rp->dev, -ENOMEM, "map %pR\n", res);
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	spin_lock_irq(&rv32_doorbells_lock);
	list_add_tail(&rp->doorbell, &rv32_doorbells);
	spin_unlock_irq(&rv32_doorbells_lock);
	ret = devm_add_action_or_reset(rp->dev, rv32_rproc_doorbell_unlink, rp);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(rp->dev, irq, rv32_rproc_doorbell, rv32_rproc_rings, IRQF_SHARED,
					dev_name(rp->dev), rp);
	if (ret)
		return dev_err_probe(rp->dev, ret, "irq %d\n", irq);
	writel(RV32_PER_TIMER5, rp->per + RV32_PER_INT_EN);	/* alone: nothing acknowledges the other sources */
	return 0;
}

static int rv32_rproc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const char *fw_name;
	struct rproc *rproc;
	struct rv32_rproc *rp;
	int ret;

	ret = rproc_of_parse_firmware(dev, 0, &fw_name);
	if (ret)
		return dev_err_probe(dev, ret, "firmware-name\n");
	rproc = devm_rproc_alloc(dev, dev_name(dev), &rv32_rproc_ops, fw_name, sizeof(*rp));
	if (!rproc)
		return -ENOMEM;
	rp = rproc->priv;
	rp->dev = dev;
	rp->rproc = rproc;
	INIT_DELAYED_WORK(&rp->watch, rv32_rproc_watch);
	INIT_WORK(&rp->give_up, rv32_rproc_give_up);
	ret = devm_add_action_or_reset(dev, rv32_rproc_give_up_cancel, rp);
	if (ret)
		return ret;
	ret = rv32_rproc_of(rp, dev->of_node);
	if (ret)
		return ret;
	ret = rv32_rproc_hold(rp);
	if (ret)
		return ret;
	rv32_rproc_atu_map(rp);
	rproc->auto_boot = false;	/* started from user space once the rootfs holds the firmware */
	rproc->has_iommu = false;
	platform_set_drvdata(pdev, rproc);
	ret = rv32_rproc_doorbell_of(rp, pdev);
	if (ret)
		return ret;
	ret = devm_rproc_add(dev, rproc);
	if (ret)
		return dev_err_probe(dev, ret, "rproc_add\n");
	dev_info(dev, "held in reset, firmware %s, %zu KiB\n", fw_name, rp->mem_size / 1024);
	return 0;
}

static const struct of_device_id rv32_rproc_of_match[] = {
	{ .compatible = "cortina,pe-rproc" },
	{ }
};
MODULE_DEVICE_TABLE(of, rv32_rproc_of_match);

static struct platform_driver rv32_rproc_driver = {
	.probe = rv32_rproc_probe,
	.driver = {
		.name = "rproc-rv32",
		.of_match_table = rv32_rproc_of_match,
	},
};
module_platform_driver(rv32_rproc_driver);

MODULE_DESCRIPTION("remoteproc for RV32 cores running the rproc-fw-rv32 firmware");
MODULE_LICENSE("GPL");
