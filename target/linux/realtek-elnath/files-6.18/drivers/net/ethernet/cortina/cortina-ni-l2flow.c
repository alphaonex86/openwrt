// SPDX-License-Identifier: GPL-2.0
/* TIER: FAMILY */
/* The Cortina NE main hash as the hardware of eth_flower_l2.h (RTL8277C sockets): a bridged MAC pair is one entry of
 * the L2 tuple (mask 1 of the stock hash state the DT applies) per IP version, which the NE forwards without the CPU.
 * Unicast IP frames take hash profile 0, whose one tuple is mask slot 0, so the L2 mask goes there: stock's 5-tuple
 * mask is never used by ours. MEASURED (G01 unit, 2026-12-24): a profile's pointer to slot 1 never matched.
 * Key layout, CRC and the bridged action: dev/virt/cortina_l3fe_hash.h (the VM's model of the same engine). Untagged
 * frames with TOS 0 only; anything else stays on the software path. */
#include <linux/bitrev.h>
#include <linux/io.h>
#include <linux/of_address.h>
#include <linux/slab.h>

#include "cortina-ni.h"
#include "cortina-l3fe-regs.h"
#include "cortina_ni_flowoffload_logic.h"
#include "eth_flower_l2.h"

#define L2F_ENTRIES		65536
#define L2F_GEOMETRY		0x1d		/* L3FE_HS_HASH_INI [4:0]: 64K entries, CN_L3E_HASH_WAYS a bucket */
#define L2F_MASK_SLOT		0
#define L2F_ACTION_BYTES	32
#define L2F_AGE_WRITE		BIT(30)
#define L2F_AGE_GO		BIT(31)
#define L2F_AGE_LIVE		1		/* stock's value for a live flow; a hit raises it (6 read on the unit) */
#define L2F_CACHE_INVALIDATE	BIT(30)

/* key bit positions of the L2 tuple (cortina_l3fe_hash.h); the TOS [397:390] stays 0 */
#define L2F_K_IP_VLD	399
#define L2F_K_ETHERTYPE	481
#define L2F_K_MAC_SA	497
#define L2F_K_MAC_DA	552
#define L2F_K_LSPID	712

/* an entry's handle: its index, and its crc16 that the hash cache is invalidated by */
#define L2F_HANDLE(idx, crc16)	((u64)(crc16) << 32 | (idx))
#define L2F_IDX(h)		((u32)(h))
#define L2F_CRC16(h)		((u16)((h) >> 32))

struct l2f {
	struct device		*dev;
	void __iomem		*ne;
	u32			*main;		/* one crc32 per entry, 0 = free */
	u8			*action;	/* L2F_ACTION_BYTES per entry */
	struct eth_l2_offload	off;
};

static int l2f_age_set(struct l2f *t, u32 idx, u32 age)
{
	u32 bucket = idx >> 5 & 0x7ff, at = L3FE_HS_AGE_DATA_LO - ((idx & 0x1f) >> 3) * 4, shift = (idx & 7) * 4;
	int ret;

	ret = l3fe_access_go(t->ne, L3FE_HS_AGE_ACCESS, bucket | L2F_AGE_GO, L2F_AGE_GO);
	if (ret)
		return ret;
	writel((readl(t->ne + at) & ~(0xfu << shift)) | age << shift, t->ne + at);
	return l3fe_access_go(t->ne, L3FE_HS_AGE_ACCESS, bucket | L2F_AGE_GO | L2F_AGE_WRITE, L2F_AGE_GO);
}

static int l2f_age_get(struct l2f *t, u32 idx, u32 *age)
{
	u32 at = L3FE_HS_AGE_DATA_LO - ((idx & 0x1f) >> 3) * 4;
	int ret = l3fe_access_go(t->ne, L3FE_HS_AGE_ACCESS, (idx >> 5 & 0x7ff) | L2F_AGE_GO, L2F_AGE_GO);

	if (!ret)
		*age = readl(t->ne + at) >> (idx & 7) * 4 & 0xf;
	return ret;
}

static int l2f_cache_invalidate(struct l2f *t, u32 idx, u16 crc16)
{
	int ret;

	writel((u32)crc16 << 5 | (idx & (CN_L3E_HASH_WAYS - 1)) | L2F_CACHE_INVALIDATE, t->ne + L3FE_HS_CACHE_CTRL);
	ret = l3fe_access_wait(t->ne, L3FE_HS_CACHE_CTRL_REQ, BIT(0));
	if (!ret)
		ret = l3fe_access_go(t->ne, L3FE_HS_CACHE_CTRL_REQ, readl(t->ne + L3FE_HS_CACHE_CTRL_REQ) | 1, BIT(0));
	return ret;
}

/* The L2-tuple key's CRCs; their input is the 736-bit key reversed as a whole. */
static void l2f_key_crc(unsigned int lspid, const u8 *da, const u8 *sa, u16 ethertype, u16 *crc16, u32 *crc32)
{
	u8 key[CN_L3E_KEY_BYTES], in[CN_L3E_KEY_BYTES];
	unsigned int i;

	memset(key, 0, sizeof(key));
	cn_l3e_hdri_set(key, L2F_K_LSPID, 6, lspid);
	for (i = 0; i < ETH_ALEN; i++) {
		cn_l3e_hdri_set(key, L2F_K_MAC_DA + 8 * (5 - i), 8, da[i]);
		cn_l3e_hdri_set(key, L2F_K_MAC_SA + 8 * (5 - i), 8, sa[i]);
	}
	cn_l3e_hdri_set(key, L2F_K_ETHERTYPE, 16, ethertype);
	cn_l3e_hdri_set(key, L2F_K_IP_VLD, 1, 1);
	for (i = 0; i < CN_L3E_KEY_BYTES; i++)
		in[i] = bitrev8(key[CN_L3E_KEY_BYTES - 1 - i]);
	*crc16 = cn_l3e_crc16(in, sizeof(in));
	*crc32 = cn_l3e_crc32(in, sizeof(in));
}

static void l2f_del(void *hw, u64 h)
{
	struct l2f *t = hw;
	u32 idx = L2F_IDX(h);
	int ret = l2f_age_set(t, idx, 0);

	WRITE_ONCE(t->main[idx], 0);
	wmb();	/* the key is gone before its action */
	ret = ret ?: l2f_cache_invalidate(t, idx, L2F_CRC16(h));
	memset(t->action + (size_t)idx * L2F_ACTION_BYTES, 0, L2F_ACTION_BYTES);
	if (ret)
		dev_err(t->dev, "l2flow: entry %u: age or cache did not answer (%d): a stale hit may remain\n", idx, ret);
}

/* fc's bridged action: forwarded as it arrived, out of @out's ldpid through its deep queue */
static int l2f_add(void *hw, unsigned int in, unsigned int out, const u8 *da, const u8 *sa, u16 ethertype, u64 *h)
{
	const u32 w[L2F_ACTION_BYTES / 4] = { 0x700000f1 | out << 8, 0x410, 0, 0x10, 0, 0x10, 0, 0 };
	struct l2f *t = hw;
	__le32 *a;
	u32 crc32, word, idx;
	unsigned int i;
	u16 crc16;
	int ret;

	l2f_key_crc(in, da, sa, ethertype, &crc16, &crc32);
	word = (__force u32)cpu_to_le32(crc32);	/* the engine reads the table little-endian */
	ret = cn_hs_way_pick(t->main, crc16, word, &idx);
	if (ret)
		return ret;
	a = (__le32 *)(t->action + (size_t)idx * L2F_ACTION_BYTES);
	for (i = 0; i < ARRAY_SIZE(w); i++)
		a[i] = cpu_to_le32(w[i]);
	wmb();	/* the action is in place before its key can match */
	WRITE_ONCE(t->main[idx], word);
	wmb();
	*h = L2F_HANDLE(idx, crc16);
	ret = l2f_age_set(t, idx, L2F_AGE_LIVE);
	if (ret) {
		dev_err(t->dev, "l2flow: entry %u: age did not answer (%d)\n", idx, ret);
		l2f_del(t, *h);
	}
	return ret;
}

static int l2f_hit(void *hw, u64 h, bool *hit)
{
	struct l2f *t = hw;
	u32 idx = L2F_IDX(h), age;
	int ret = l2f_age_get(t, idx, &age);

	*hit = !ret && age > L2F_AGE_LIVE;
	if (*hit)
		ret = l2f_age_set(t, idx, L2F_AGE_LIVE);
	if (ret)
		dev_err(t->dev, "l2flow: entry %u: age did not answer (%d)\n", idx, ret);
	return ret;
}

static const struct eth_l2_hw_ops l2f_ops = {
	.ethertypes	= { ETH_P_IP, ETH_P_IPV6 },
	.add		= l2f_add,
	.del		= l2f_del,
	.hit		= l2f_hit,
};

int cortina_ni_l2flow(void *owner, unsigned int port, struct flow_cls_offload *f)
{
	struct cortina_ni *ni = owner;

	return ni->l2flow ? eth_l2_flower(&ni->l2flow->off, port, f) : -EOPNOTSUPP;
}

static void l2f_release(void *data)
{
	eth_l2_offload_release(data);
}

/* The tables where the DT's stock state put them (NE 0x383c/0x3844, the low 32 bits of window 7), emptied. */
int cortina_ni_l2flow_probe(struct cortina_ni *ni)
{
	void __iomem *ne = ni->win[CA_NI_WIN_NI];
	u32 main = readl(ne + L3FE_HS_BA_MH0), action = readl(ne + L3FE_HS_BA_MA0);
	static const u32 l2_lo[4] = { 0xffffffff, 0x027fffff, 0x1f403000, 0xc0f017e1 };	/* stock's mask 1 */
	static const u32 l2_hi[4] = { 0xffff807f, 0xffffffff, 0xfeffffff, 0xffffffff };
	struct resource res;
	struct l2f *t;
	int ret;

	ret = of_address_to_resource(ni->dev->of_node, CA_NI_WIN_DDR_PKT, &res);
	if (ret)
		return dev_err_probe(ni->dev, ret, "l2flow: no NE DDR window\n");
	if (!ni->ne_stock || main < lower_32_bits(res.start) || action < main + L2F_ENTRIES * 4 ||
	    action + L2F_ENTRIES * L2F_ACTION_BYTES > lower_32_bits(res.start) + resource_size(&res))
		return dev_err_probe(ni->dev, -EINVAL, "l2flow: main hash at 0x%x/0x%x outside the NE DDR window %pR\n",
				     main, action, &res);
	if ((readl(ne + L3FE_HS_HASH_INI) & 0x1f) != L2F_GEOMETRY)
		return dev_err_probe(ni->dev, -EINVAL, "l2flow: main hash geometry 0x%x, expected 0x%x in [4:0]\n",
				     readl(ne + L3FE_HS_HASH_INI), L2F_GEOMETRY);
	t = devm_kzalloc(ni->dev, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->dev = ni->dev;
	t->ne = ne;
	t->main = devm_memremap(ni->dev, res.start + main - lower_32_bits(res.start), L2F_ENTRIES * 4, MEMREMAP_WC);
	t->action = devm_memremap(ni->dev, res.start + action - lower_32_bits(res.start),
				  L2F_ENTRIES * L2F_ACTION_BYTES, MEMREMAP_WC);
	if (IS_ERR(t->main) || IS_ERR(t->action))
		return dev_err_probe(ni->dev, -ENOMEM, "l2flow: main hash tables not mapped\n");
	memset(t->main, 0, L2F_ENTRIES * 4);
	memset(t->action, 0, L2F_ENTRIES * L2F_ACTION_BYTES);
	wmb();
	ret = cortina_l3fe_mask_write(ne, L2F_MASK_SLOT, l2_lo, l2_hi);
	if (ret)
		return dev_err_probe(ni->dev, ret, "l2flow: hash mask not written\n");
	eth_l2_offload_init(&t->off, &l2f_ops, t, &ni->ports);
	ret = devm_add_action_or_reset(ni->dev, l2f_release, &t->off);
	if (ret)
		return ret;
	ni->l2flow = t;
	dev_info(ni->dev, "l2flow: tc flower MAC pairs to the main hash (%u entries)\n", L2F_ENTRIES);
	return 0;
}
