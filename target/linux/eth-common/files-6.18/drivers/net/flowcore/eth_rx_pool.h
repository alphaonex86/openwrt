/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* An RX ring's pages from a page_pool, recycled: a page given back by whoever frees the skb (a WiFi TX completion, a
 * drop) is armed again without the page allocator or a new mapping. Nothing is preallocated: the pool keeps only
 * pages returned and not yet re-armed. page_pool never trims, so once the ring's window is back at its floor after a
 * load the worker makes a fresh empty pool, the poll takes it and the worker destroys the old one with its cache.
 * One consumer: the ring's poll. The window's worker maps its own pages (skb->pp_recycle tells them apart). */
#ifndef ETH_RX_POOL_H
#define ETH_RX_POOL_H

#include <linux/skbuff.h>
#include <linux/dma-mapping.h>
#include <net/page_pool/helpers.h>

struct eth_rx_pool {
	struct page_pool *cur;		/* the poll's */
	struct page_pool *next, *old;	/* idle renewal: worker -> poll -> worker */
	unsigned int peak;		/* the window's peak since cur began */
	struct device *dev;
	unsigned int size, headroom, buf_len;
};

static inline struct page_pool *eth_rx_pool_new(const struct eth_rx_pool *rp)
{
	struct page_pool_params pp = {
		.flags = PP_FLAG_DMA_MAP | PP_FLAG_DMA_SYNC_DEV,
		.pool_size = rp->size,
		.nid = NUMA_NO_NODE,
		.dev = rp->dev,
		.dma_dir = DMA_FROM_DEVICE,
		.offset = rp->headroom,
		.max_len = rp->buf_len,
	};

	return page_pool_create(&pp);
}

/* size: the pages a burst of frees may return at once (one ring's worth). */
static inline int eth_rx_pool_start(struct eth_rx_pool *rp, struct device *dev, unsigned int size,
				    unsigned int headroom, unsigned int buf_len)
{
	struct page_pool *pool;

	*rp = (struct eth_rx_pool){ .dev = dev, .size = size, .headroom = headroom, .buf_len = buf_len };
	pool = eth_rx_pool_new(rp);
	if (IS_ERR(pool))
		return PTR_ERR(pool);
	rp->cur = pool;
	return 0;
}

/* page_pool_destroy() waits out the pages the stack still holds. */
static inline void eth_rx_pool_stop(struct eth_rx_pool *rp)
{
	struct page_pool **pool[] = { &rp->cur, &rp->next, &rp->old };
	unsigned int k;

	for (k = 0; k < ARRAY_SIZE(pool); k++) {
		if (*pool[k])
			page_pool_destroy(*pool[k]);
		*pool[k] = NULL;
	}
}

/* The poll's refill -> the skb (headroom reserved, *da its device address), or NULL. */
static inline struct sk_buff *eth_rx_pool_alloc(struct page_pool *pool, struct net_device *ndev,
						 unsigned int headroom, dma_addr_t *da)
{
	struct page *page = page_pool_dev_alloc_pages(pool);
	struct sk_buff *skb;

	if (!page)
		return NULL;
	skb = build_skb(page_address(page), PAGE_SIZE);
	if (!skb) {
		page_pool_put_full_page(pool, page, false);
		return NULL;
	}
	skb_mark_for_recycle(skb);
	skb_reserve(skb, headroom);
	skb->dev = ndev;
	*da = page_pool_get_dma_addr(page) + headroom;
	return skb;
}

/* A buffer leaving its slot: a pool page stays mapped (the pool owns that mapping), a worker's page is unmapped. */
static inline void eth_rx_buf_release(struct device *dev, const struct sk_buff *skb, dma_addr_t da,
				      unsigned int buf_len)
{
	if (skb->pp_recycle)
		dma_sync_single_for_cpu(dev, da, buf_len, DMA_FROM_DEVICE);
	else
		dma_unmap_single(dev, da, buf_len, DMA_FROM_DEVICE);
}

/* The poll, once per call: notes the window's peak and takes a pool the worker renewed. -> true: wake the worker. */
static inline bool eth_rx_pool_take(struct eth_rx_pool *rp, unsigned int armed)
{
	struct page_pool *fresh = smp_load_acquire(&rp->next);

	if (armed > rp->peak)
		WRITE_ONCE(rp->peak, armed);
	if (!fresh)
		return false;
	WARN_ON_ONCE(xchg(&rp->old, rp->cur));
	rp->cur = fresh;
	WRITE_ONCE(rp->peak, armed);
	smp_store_release(&rp->next, NULL);
	return true;
}

/* The worker, after each window resize. -> true: wake the poll to take the fresh pool. */
static inline bool eth_rx_pool_trim(struct eth_rx_pool *rp, unsigned int armed, unsigned int floor)
{
	struct page_pool *old = xchg(&rp->old, NULL);
	struct page_pool *fresh;

	if (old)
		page_pool_destroy(old);
	if (armed > floor || READ_ONCE(rp->peak) <= floor || READ_ONCE(rp->next))
		return false;
	fresh = eth_rx_pool_new(rp);
	if (IS_ERR(fresh)) {
		pr_warn("eth_rx_pool: not renewed (%ld): its idle cache stays\n", PTR_ERR(fresh));
		return false;
	}
	smp_store_release(&rp->next, fresh);
	return true;
}

#endif
