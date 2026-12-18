// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CORE */
/*
 * One remoteproc per RV32 core running our own firmware (package rproc-fw-rv32, ABI rproc-fw-rv32.h),
 * e.g. the RTL9607F packet engines (cortina,pe-rproc). Reset bits, clock gate and memory come from DT.
 */
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/remoteproc.h>
#include <linux/remoteproc/rproc-fw-rv32.h>
#include <linux/workqueue.h>

#include "remoteproc_internal.h"

#define RV32_WATCH_PERIOD_MS	1000
#define RV32_WATCH_MISSES		3	/* heartbeat unchanged this many periods = core stuck */

struct rv32_rproc {
	struct device *dev;
	struct rproc *rproc;
	struct regmap *syscon;
	u32 rst_reg, rst_first, rst_second;	/* deassert order: first, 1 ms, second */
	u32 gate_reg, gate_bit;			/* set = clock gated */
	void __iomem *mem;
	phys_addr_t mem_pa;			/* the bus address of the core's address 0 */
	size_t mem_size;
	u32 ncfg, cfg[RFW_HOST_CFG_WORDS];	/* DT firmware-cfg, handed to the firmware's host resource */
	struct rfw_status __iomem *status;	/* from the firmware's vendor resource */
	u32 last_heartbeat;
	unsigned int misses;
	struct delayed_work watch;
};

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

static void rv32_rproc_watch(struct work_struct *work)
{
	struct rv32_rproc *rp = container_of(work, struct rv32_rproc, watch.work);
	u32 magic = readl(&rp->status->magic), state = readl(&rp->status->state);
	u32 heartbeat = readl(&rp->status->heartbeat);

	if (magic != RFW_STATUS_MAGIC || state == RFW_STATE_FAULT) {
		dev_err(rp->dev, "firmware fault: magic 0x%08x state %u mcause 0x%x mepc 0x%x mtval 0x%x\n",
			magic, state, readl(&rp->status->mcause), readl(&rp->status->mepc),
			readl(&rp->status->mtval));
		rproc_report_crash(rp->rproc, RPROC_FATAL_ERROR);
		return;
	}
	rp->misses = heartbeat == rp->last_heartbeat ? rp->misses + 1 : 0;
	rp->last_heartbeat = heartbeat;
	if (rp->misses >= RV32_WATCH_MISSES) {
		dev_err(rp->dev, "heartbeat stuck at %u for %u s (state %u)\n", heartbeat,
			RV32_WATCH_MISSES * RV32_WATCH_PERIOD_MS / 1000, state);
		rproc_report_crash(rp->rproc, RPROC_WATCHDOG);
		return;
	}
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

/* remoteproc refuses a firmware vdev without .kick; no PE doorbell is wired yet, the firmware polls its vrings. */
static void rv32_rproc_kick(struct rproc *rproc, int vqid)
{
	struct rv32_rproc *rp = rproc->priv;

	dev_warn_once(rp->dev, "kick of vq %d rings no doorbell (not ported): the firmware polls\n", vqid);
}

static const struct rproc_ops rv32_rproc_ops = {
	.start = rv32_rproc_start,
	.stop = rv32_rproc_stop,
	.kick = rv32_rproc_kick,
	.da_to_va = rv32_rproc_da_to_va,
	.handle_rsc = rv32_rproc_handle_rsc,
	.parse_fw = rproc_elf_load_rsc_table,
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
	ret = rv32_rproc_of(rp, dev->of_node);
	if (ret)
		return ret;
	ret = rv32_rproc_hold(rp);
	if (ret)
		return ret;
	rproc->auto_boot = false;	/* started from user space once the rootfs holds the firmware */
	rproc->has_iommu = false;
	platform_set_drvdata(pdev, rproc);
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
