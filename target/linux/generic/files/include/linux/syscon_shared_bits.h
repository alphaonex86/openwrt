/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/*
 * A syscon register whose bits several drivers own. A DT node declares two of them its own with
 * syscon = <&x> and reset-bits = <reg first second> (e.g. a remoteproc). A driver writing the rest of the
 * register leaves those alone, and every write goes through the syscon regmap, so all owners share its lock.
 */
#ifndef _LINUX_SYSCON_SHARED_BITS_H
#define _LINUX_SYSCON_SHARED_BITS_H

#include <linux/bits.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/printk.h>
#include <linux/regmap.h>

struct syscon_shared {
	struct regmap	*map;
	u32		reg;
	u32		others;		/* bits another node declares: never written here */
};

static inline u32 syscon_shared_others(struct device_node *syscon_np, u32 reg)
{
	struct device_node *np, *syscon;
	u32 rst[3], others = 0;

	for_each_node_with_property(np, "reset-bits") {
		syscon = of_parse_phandle(np, "syscon", 0);
		of_node_put(syscon);
		if (syscon == syscon_np && of_device_is_available(np) &&
		    !of_property_read_u32_array(np, "reset-bits", rst, ARRAY_SIZE(rst)) &&
		    rst[0] == reg && rst[1] < 32 && rst[2] < 32)
			others |= BIT(rst[1]) | BIT(rst[2]);
	}
	return others;
}

static inline int syscon_shared_get(struct syscon_shared *s, const char *compatible, u32 reg)
{
	struct device_node *np = of_find_compatible_node(NULL, NULL, compatible);

	if (!np)
		return -ENODEV;
	s->map = syscon_node_to_regmap(np);
	s->reg = reg;
	s->others = IS_ERR(s->map) ? 0 : syscon_shared_others(np, reg);
	of_node_put(np);
	return PTR_ERR_OR_ZERO(s->map);
}

/* regmap_write_bits: written even when unchanged, like a plain register write */
static inline int syscon_shared_write_bits(const struct syscon_shared *s, u32 mask, u32 val)
{
	int ret = regmap_write_bits(s->map, s->reg, mask & ~s->others, val);

	if (ret)
		pr_err("syscon 0x%x mask 0x%08x <- 0x%08x failed: %d\n", s->reg, mask & ~s->others, val, ret);
	return ret;
}

/* U32_MAX when the read fails (logged) */
static inline u32 syscon_shared_read(const struct syscon_shared *s)
{
	u32 v;
	int ret = regmap_read(s->map, s->reg, &v);

	if (ret) {
		pr_err("syscon 0x%x read failed: %d\n", s->reg, ret);
		return U32_MAX;
	}
	return v;
}

#endif
