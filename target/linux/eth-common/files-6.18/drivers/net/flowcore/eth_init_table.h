/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* eth_init_table.h -- a chip's init as data, the way its stock firmware leaves it: register values, and rows of
 * an indirect table engine (wait for its ready flag, select the row, write the data words high to low: the
 * lowest commits the row). The chip gives the tables and its engine's offsets.
 */
#ifndef _ETH_INIT_TABLE_H
#define _ETH_INIT_TABLE_H

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/types.h>
#include <dt-bindings/phy/phy.h>

struct eth_reg_val {
	u32 off, val;
};

static inline void eth_reg_vals_write(void __iomem *base, const struct eth_reg_val *v, unsigned int n)
{
	for (; n; n--, v++)
		writel(v->val, base + v->off);
}

struct eth_tbl {
	struct device *dev;
	void __iomem *base;
	u32 select, ready, data;	/* offsets from an engine */
	u32 ready_bit;
};

static inline int eth_tbl_write(const struct eth_tbl *t, u32 eng, u32 sel, const u32 *w, unsigned int n)
{
	void __iomem *at = t->base + eng;
	u32 v;

	if (readl_poll_timeout(at + t->ready, v, v & t->ready_bit, 10, 100000)) {
		dev_err(t->dev, "table engine 0x%x row 0x%x never ready (0x%08x)\n", eng, sel, v);
		return -ETIMEDOUT;
	}
	writel(sel, at + t->select);
	while (n--)
		writel(w[n], at + t->data + 4 * n);
	return 0;
}

/* rows laid out flat, { select, words[n] } each; stops at the first row not written */
static inline int eth_tbl_write_rows(const struct eth_tbl *t, u32 eng, const u32 *rows, unsigned int count,
				     unsigned int n)
{
	int ret = 0;

	for (; count && !ret; count--, rows += 1 + n)
		ret = eth_tbl_write(t, eng, rows[0], rows + 1, n);
	return ret;
}

/* A SerDes behind an indirect pair: the value to the data register, then go | write | index to the command one;
 * a read sends go | index and takes the read-data register. Its profile is DT data, <index value> pairs (/bits/ 16),
 * written in order as stock writes them. */
struct eth_sds_ind {
	void __iomem *data, *rdata, *cmd;
	u32 write, read;
};

static inline u16 eth_sds_ind_read(const struct eth_sds_ind *s, u16 idx)
{
	writel(s->read | idx, s->cmd);
	udelay(10);
	return readl(s->rdata);
}

static inline void eth_sds_ind_write(const struct eth_sds_ind *s, u16 idx, u16 val)
{
	writel(val, s->data);
	udelay(10);
	writel(s->write | idx, s->cmd);
	udelay(10);
}

static inline int eth_sds_ind_profile(struct device *dev, const struct eth_sds_ind *s, const struct device_node *np,
				      const char *prop)
{
	int n = of_property_count_u16_elems(np, prop), i, ret;
	u16 *pv;

	if (n <= 0 || n % 2) {
		dev_err(dev, "%pOF: %s absent or not <index value> pairs (%d)\n", np, prop, n);
		return n < 0 ? n : -EINVAL;
	}
	pv = kmalloc_array(n, sizeof(*pv), GFP_KERNEL);
	if (!pv)
		return -ENOMEM;
	ret = of_property_read_u16_array(np, prop, pv, n);
	if (ret)
		dev_err(dev, "%pOF: %s unreadable (%d)\n", np, prop, ret);
	for (i = 0; !ret && i < n; i += 2)
		eth_sds_ind_write(s, pv[i], pv[i + 1]);
	kfree(pv);
	return ret;
}

/* -> 1 when the DT inverts @prop (phy-common-props "rx-polarity"/"tx-polarity", absent = normal), 0, or -errno */
static inline int eth_dt_pol_inverted(struct device *dev, const struct device_node *np, const char *prop)
{
	u32 pol = PHY_POL_NORMAL;
	int ret = of_property_read_u32(np, prop, &pol);

	if (ret && ret != -EINVAL) {
		dev_err(dev, "%pOF: %s unreadable (%d)\n", np, prop, ret);
		return ret;
	}
	if (pol != PHY_POL_NORMAL && pol != PHY_POL_INVERT) {
		dev_err(dev, "%pOF: %s %u not supported\n", np, prop, pol);
		return -EINVAL;
	}
	return pol == PHY_POL_INVERT;
}

/* Both DT polarities as the @rx_inv and @tx_inv bits of SerDes word @idx, in one read-modify-write: the word holds
 * other fields. */
static inline int eth_sds_ind_polarity(struct device *dev, const struct eth_sds_ind *s, const struct device_node *np,
				       u16 idx, u16 rx_inv, u16 tx_inv)
{
	int rx = eth_dt_pol_inverted(dev, np, "rx-polarity"), tx = eth_dt_pol_inverted(dev, np, "tx-polarity");
	u16 val;

	if (rx < 0 || tx < 0)
		return rx < 0 ? rx : tx;
	val = eth_sds_ind_read(s, idx) & ~(rx_inv | tx_inv);
	eth_sds_ind_write(s, idx, val | (rx ? rx_inv : 0) | (tx ? tx_inv : 0));
	return 0;
}

/* A register block as DT data, <offset count value> triplets: @count words from @offset take @value, in order, as
 * stock leaves them; a triplet past the @size window refuses the whole block. -> the words written, or -errno */
static inline int eth_reg_runs_dt(struct device *dev, void __iomem *base, size_t size, const struct device_node *np,
				  const char *prop)
{
	int n = of_property_count_u32_elems(np, prop), i, ret, wrote = 0;
	u32 *r, k;

	if (n <= 0 || n % 3)
		return n < 0 ? n : -EINVAL;
	r = kmalloc_array(n, sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	ret = of_property_read_u32_array(np, prop, r, n);
	for (i = 0; !ret && i < n; i += 3)
		if ((u64)r[i] + 4ULL * r[i + 1] > size || r[i] % 4)
			ret = -ERANGE;
	if (ret)
		dev_err(dev, "%pOF: %s refused (%d)\n", np, prop, ret);
	for (i = 0; !ret && i < n; i += 3)
		for (k = 0; k < r[i + 1]; k++, wrote++)
			writel(r[i + 2], base + r[i] + 4 * k);
	kfree(r);
	return ret ?: wrote;
}

/* A register state test as DT data, <offset mask value>: the word at @offset, masked, is @value. */
struct eth_reg_match {
	u32 off, mask, val;
};

/* -> 1 when @prop is a test inside the @size window, 0 when absent, or -errno */
static inline int eth_reg_match_dt(struct device *dev, size_t size, const struct device_node *np, const char *prop,
				   struct eth_reg_match *m)
{
	u32 r[3];
	int ret;

	if (!of_property_present(np, prop))
		return 0;
	ret = of_property_read_u32_array(np, prop, r, 3);
	if (!ret && (r[0] % 4 || (u64)r[0] + 4 > size))
		ret = -ERANGE;
	if (ret) {
		dev_err(dev, "%pOF: %s refused (%d)\n", np, prop, ret);
		return ret;
	}
	*m = (struct eth_reg_match){ .off = r[0], .mask = r[1], .val = r[2] };
	return 1;
}

static inline bool eth_reg_match(void __iomem *base, const struct eth_reg_match *m)
{
	return (readl(base + m->off) & m->mask) == m->val;
}

/* A reset pulse as DT data, <offset bits> pairs: every pair's bits set, in order, then every pair's bits cleared. */
#define ETH_REG_PULSE_MAX	4
struct eth_reg_pulse {
	unsigned int n;
	struct eth_reg_val bits[ETH_REG_PULSE_MAX];
};

/* -> 1 when @prop is a pulse inside the @size window, 0 when absent, or -errno */
static inline int eth_reg_pulse_dt(struct device *dev, size_t size, const struct device_node *np, const char *prop,
				   struct eth_reg_pulse *p)
{
	int n = of_property_count_u32_elems(np, prop), i, ret;
	u32 r[2 * ETH_REG_PULSE_MAX];

	if (n == -EINVAL)
		return 0;
	ret = n <= 0 || n % 2 || n > 2 * ETH_REG_PULSE_MAX ? -EINVAL : of_property_read_u32_array(np, prop, r, n);
	for (i = 0; !ret && i < n; i += 2)
		if (r[i] % 4 || (u64)r[i] + 4 > size)
			ret = -ERANGE;
	if (ret) {
		dev_err(dev, "%pOF: %s refused (%d)\n", np, prop, ret);
		return ret;
	}
	for (p->n = 0, i = 0; i < n; i += 2, p->n++)
		p->bits[p->n] = (struct eth_reg_val){ .off = r[i], .val = r[i + 1] };
	return 1;
}

static inline void eth_reg_pulse(void __iomem *base, const struct eth_reg_pulse *p)
{
	unsigned int i;

	for (i = 0; i < p->n; i++)
		writel(readl(base + p->bits[i].off) | p->bits[i].val, base + p->bits[i].off);
	for (i = 0; i < p->n; i++)
		writel(readl(base + p->bits[i].off) & ~p->bits[i].val, base + p->bits[i].off);
}

/* A block's register state as DT data, applied in order: <0 offset count value> = count words from offset; <1 access
 * mask first count d0..d(fls(mask)-1)> = count entries of an indirect table from entry first, each written as the data
 * words w of mask (dw at access+4+4w; the others left alone) then @store(@ctx, access, entry), which issues the write
 * and waits for it.  Every op is checked before the
 * first write; an absent @prop writes nothing.  -> the words and entries written, or -errno */
static inline int eth_reg_ops_dt(struct device *dev, void __iomem *base, size_t size, const struct device_node *np,
				 const char *prop, int (*store)(void *ctx, u32 access, u32 entry), void *ctx)
{
	int n = of_property_count_u32_elems(np, prop), i, pass, ret, wrote = 0;
	u32 *r, k, w, nd;

	if (n == -EINVAL)
		return 0;
	if (n <= 0)
		return n ?: -EINVAL;
	r = kmalloc_array(n, sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	ret = of_property_read_u32_array(np, prop, r, n);
	for (pass = 0; !ret && pass < 2; pass++) {	/* pass 0 checks, pass 1 writes */
		for (i = 0; !ret && i < n;) {
			if (r[i] == 0 && i + 4 <= n) {
				if (r[i + 1] % 4 || (u64)r[i + 1] + 4ULL * r[i + 2] > size)
					ret = -ERANGE;
				for (k = 0; pass && !ret && k < r[i + 2]; k++, wrote++)
					writel(r[i + 3], base + r[i + 1] + 4 * k);
				i += 4;
			} else if (r[i] == 1 && i + 5 <= n && i + 5 + (nd = fls(r[i + 2])) <= n) {
				if (r[i + 1] % 4 || (u64)r[i + 1] + 4ULL * (nd + 1) > size)
					ret = -ERANGE;
				for (k = 0; pass && !ret && k < r[i + 4]; k++, wrote++) {
					for (w = 0; w < nd; w++)
						if (r[i + 2] & BIT(w))
							writel(r[i + 5 + w], base + r[i + 1] + 4 * (w + 1));
					ret = store(ctx, r[i + 1], r[i + 3] + k);
				}
				i += 5 + nd;
			} else {
				ret = -EINVAL;
			}
		}
	}
	kfree(r);
	if (ret)
		dev_err(dev, "%pOF: %s failed after %d writes (%d)\n", np, prop, wrote, ret);
	return ret ?: wrote;
}

/* One indirect table entry named in DT @prop as <access entry>, the engine's access register inside the @size window:
 * -> 1 read into @at, 0 absent, -errno malformed */
static inline int eth_ind_entry_dt(const struct device_node *np, const char *prop, size_t size, u32 at[2])
{
	int ret = of_property_read_u32_array(np, prop, at, 2);

	if (ret == -EINVAL)
		return 0;
	if (ret)
		return ret;
	return at[0] % 4 || at[0] >= size ? -ERANGE : 1;
}

/* That entry written: data words w[0..n-1] at access+4.., then @store(@ctx, access, entry). -> 0 or -errno */
static inline int eth_ind_entry_write(void __iomem *base, size_t size, const u32 at[2], const u32 *w, unsigned int n,
				      int (*store)(void *ctx, u32 access, u32 entry), void *ctx)
{
	unsigned int i;

	if ((u64)at[0] + 4ULL * (n + 1) > size)
		return -ERANGE;
	for (i = 0; i < n; i++)
		writel(w[i], base + at[0] + 4 * (i + 1));
	return store(ctx, at[0], at[1]);
}

/* A device's register windows, by the index of its DT reg entry; size 0 = unmapped. */
struct eth_reg_window {
	void __iomem *base;
	size_t size;
};

/* One write sequence across register windows as DT data, <window offset count value> quadruples applied in order:
 * count words from offset of reg entry @window take value.  Stock's order is kept across windows (a reset pulse
 * between two SerDes blocks).  Every quadruple is checked before the first write; an absent @prop writes nothing.
 * -> the words written, or -errno */
static inline int eth_reg_seq_dt(struct device *dev, const struct device_node *np, const char *prop,
				 const struct eth_reg_window *win, unsigned int count)
{
	int n = of_property_count_u32_elems(np, prop), i, ret, wrote = 0;
	u32 *r, k;

	if (n == -EINVAL)
		return 0;
	if (n <= 0 || n % 4) {
		dev_err(dev, "%pOF: %s not <window offset count value> quadruples (%d)\n", np, prop, n);
		return n < 0 ? n : -EINVAL;
	}
	r = kmalloc_array(n, sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	ret = of_property_read_u32_array(np, prop, r, n);
	for (i = 0; !ret && i < n; i += 4)
		if (r[i] >= count || r[i + 1] % 4 || (u64)r[i + 1] + 4ULL * r[i + 2] > win[r[i]].size)
			ret = -ERANGE;
	if (ret)
		dev_err(dev, "%pOF: %s refused at quadruple %d (%d)\n", np, prop, i / 4 - 1, ret);
	for (i = 0; !ret && i < n; i += 4)
		for (k = 0; k < r[i + 2]; k++, wrote++)
			writel(r[i + 3], win[r[i]].base + r[i + 1] + 4 * k);
	kfree(r);
	return ret ?: wrote;
}

/* Read-modify-writes as DT data, <offset clear set> triplets applied in order; an absent @prop writes nothing, an
 * offset past the @size window refuses the whole list. -> the words written, or -errno */
static inline int eth_reg_rmw_dt(struct device *dev, void __iomem *base, size_t size, const struct device_node *np,
				 const char *prop)
{
	int n = of_property_count_u32_elems(np, prop), i, ret;
	u32 *r;

	if (n == -EINVAL)
		return 0;
	if (n <= 0 || n % 3) {
		dev_err(dev, "%pOF: %s not <offset clear set> triplets (%d)\n", np, prop, n);
		return n < 0 ? n : -EINVAL;
	}
	r = kmalloc_array(n, sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	ret = of_property_read_u32_array(np, prop, r, n);
	for (i = 0; !ret && i < n; i += 3)
		if ((u64)r[i] + 4 > size || r[i] % 4)
			ret = -ERANGE;
	if (ret)
		dev_err(dev, "%pOF: %s refused (%d)\n", np, prop, ret);
	for (i = 0; !ret && i < n; i += 3)
		writel((readl(base + r[i]) & ~r[i + 1]) | r[i + 2], base + r[i]);
	kfree(r);
	return ret ?: n / 3;
}

/* -> the index of @off among the @n words of @list, @n when it is not there */
static inline size_t eth_word_index(const u32 *list, size_t n, u32 off)
{
	size_t i;

	for (i = 0; i < n; i++)
		if (list[i] == off)
			break;
	return i;
}

/* -> @off is one of the @n words of @list */
static inline bool eth_word_listed(const u32 *list, size_t n, u32 off)
{
	return eth_word_index(list, n, off) < n;
}

#endif /* _ETH_INIT_TABLE_H */
