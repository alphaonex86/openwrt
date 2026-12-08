/* SPDX-License-Identifier: GPL-2.0 */
/* TIER: CORE */
/* A mac80211 driver's own A-MPDU reorder windows and duplicate/replay checks
 * (SUPPORTS_REORDERING_BUFFER, DUP_VALIDATED, PN_VALIDATED), so mac80211 runs its fast RX path.
 * The driver embeds a wifi_rx_sta in each station's drv_priv and calls these from its ops and its
 * RX path. A session's window is allocated when it starts; all of it lives under the one lock. */
#ifndef _WIFI_RX_SESSIONS_H
#define _WIFI_RX_SESSIONS_H

#include <linux/ieee80211.h>
#include <linux/slab.h>
#include <linux/timer.h>
#include <net/mac80211.h>
#include "ba_reorder.h"
#include "rx_replay.h"

#define WIFI_RX_HOLE_TIMEOUT	(HZ / 10)	/* the hole timeout mac80211 uses itself */

struct wifi_rx_tid {
	struct list_head list;		/* wifi_rx_sessions.active */
	struct ieee80211_sta *sta;
	struct ba_reorder r;
};

struct wifi_rx_sta {
	struct wifi_rx_tid *tid[IEEE80211_NUM_TIDS];
	struct rx_replay replay;
};

struct wifi_rx_sessions {
	spinlock_t lock;
	struct list_head active;
	struct timer_list timer;
	struct ieee80211_hw *hw;
	size_t sta_off;			/* where the wifi_rx_sta sits in a station's drv_priv */
};

struct wifi_rx_emit {
	struct wifi_rx_sessions *s;
	struct ieee80211_sta *sta;
	struct list_head *list;
};

static inline struct wifi_rx_sta *wifi_rx_sta(struct wifi_rx_sessions *s, struct ieee80211_sta *sta)
{
	return (struct wifi_rx_sta *)(sta->drv_priv + s->sta_off);
}

/* The checks mac80211 skips for a frame flagged validated. -> false to drop it. */
static inline bool wifi_rx_validate(struct rx_replay *r, struct sk_buff *skb)
{
	struct ieee80211_rx_status *status = IEEE80211_SKB_RXCB(skb);
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	__le16 fc = hdr->frame_control;
	unsigned int hdrlen = ieee80211_hdrlen(fc);
	unsigned int q = ieee80211_is_data_qos(fc) ? ieee80211_get_tid(hdr) : IEEE80211_NUM_TIDS;
	u64 pn;

	if (!ieee80211_is_data_present(fc) || skb->len < hdrlen)
		return true;	/* mac80211 checks it itself */
	if (rx_replay_dup(r, q, le16_to_cpu(hdr->seq_ctrl), ieee80211_has_retry(fc)))
		return false;
	status->flag |= RX_FLAG_DUP_VALIDATED;
	/* only a frame the chip decrypted: a software decrypt keeps mac80211's own replay check */
	if (!ieee80211_has_protected(fc) || !(status->flag & RX_FLAG_DECRYPTED) ||
	    skb->len < hdrlen + RX_CCMP_HDR_LEN || !rx_replay_ccmp_pn(r, skb->data + hdrlen, &pn))
		return true;
	if (!rx_replay_pn_fresh(r, q, pn))
		return false;
	status->flag |= RX_FLAG_PN_VALIDATED;
	return true;
}

static inline void wifi_rx_emit(void *ctx, void *frame, bool keep)
{
	struct wifi_rx_emit *e = ctx;

	if (keep && wifi_rx_validate(&wifi_rx_sta(e->s, e->sta)->replay, frame))
		ieee80211_rx_list(e->s->hw, e->sta, frame, e->list);
	else
		dev_kfree_skb_any(frame);
}

/* Unhooks a session's window and drops what it held. -> the window to free. */
static inline struct wifi_rx_tid *wifi_rx_take(struct wifi_rx_sta *rs, u16 tid)
{
	struct wifi_rx_tid *rt = rs->tid[tid];

	rs->tid[tid] = NULL;
	if (rt) {
		list_del(&rt->list);
		ba_reorder_flush(&rt->r, false, wifi_rx_emit, NULL);
	}
	return rt;
}

static inline int wifi_rx_start(struct wifi_rx_sessions *s, struct ieee80211_sta *sta, u16 tid,
				u16 ssn, u16 buf_size)
{
	struct wifi_rx_tid *rt, *old;

	if (tid >= IEEE80211_NUM_TIDS)
		return -EINVAL;
	rt = kzalloc(sizeof(*rt), GFP_KERNEL);
	if (!rt) {
		pr_warn_ratelimited("wifi: RX BA %pM tid %u refused: no memory\n", sta->addr, tid);
		return -ENOMEM;
	}
	rt->sta = sta;
	ba_reorder_init(&rt->r, ssn, buf_size);
	spin_lock_bh(&s->lock);
	old = wifi_rx_take(wifi_rx_sta(s, sta), tid);
	wifi_rx_sta(s, sta)->tid[tid] = rt;
	list_add_tail(&rt->list, &s->active);
	spin_unlock_bh(&s->lock);
	kfree(old);
	return 0;
}

static inline void wifi_rx_stop(struct wifi_rx_sessions *s, struct ieee80211_sta *sta, u16 tid)
{
	struct wifi_rx_tid *rt;

	if (tid >= IEEE80211_NUM_TIDS)
		return;
	spin_lock_bh(&s->lock);
	rt = wifi_rx_take(wifi_rx_sta(s, sta), tid);
	spin_unlock_bh(&s->lock);
	kfree(rt);
}

static inline void wifi_rx_sta_add(struct wifi_rx_sessions *s, struct ieee80211_sta *sta)
{
	spin_lock_bh(&s->lock);
	memset(wifi_rx_sta(s, sta)->tid, 0, sizeof(wifi_rx_sta(s, sta)->tid));
	rx_replay_init(&wifi_rx_sta(s, sta)->replay);
	spin_unlock_bh(&s->lock);
}

static inline void wifi_rx_sta_remove(struct wifi_rx_sessions *s, struct ieee80211_sta *sta)
{
	for (u16 tid = 0; tid < IEEE80211_NUM_TIDS; tid++)
		wifi_rx_stop(s, sta, tid);
}

/* A station's pairwise key changed: its replay counters restart with it. */
static inline void wifi_rx_rekey(struct wifi_rx_sessions *s, struct ieee80211_sta *sta, bool ccmp, u8 keyidx)
{
	spin_lock_bh(&s->lock);
	rx_replay_rekey(&wifi_rx_sta(s, sta)->replay, ccmp, keyidx);
	spin_unlock_bh(&s->lock);
}

/* -> the TID and sequence number the frame is reordered by, or false when it bypasses. */
static inline bool wifi_rx_reorder_key(struct sk_buff *skb, u16 *tid, u16 *sn)
{
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	__le16 fc = hdr->frame_control;
	u8 ack;

	if (ieee80211_is_back_req(fc)) {
		struct ieee80211_bar *bar = (struct ieee80211_bar *)skb->data;

		if (skb->len < sizeof(*bar))
			return false;
		*tid = le16_to_cpu(bar->control) >> IEEE80211_BAR_CTRL_TID_INFO_SHIFT;
		*sn = IEEE80211_SEQ_TO_SN(le16_to_cpu(bar->start_seq_num));
		return true;
	}
	if (skb->len < ieee80211_hdrlen(fc) || !ieee80211_is_data_qos(fc) ||
	    ieee80211_is_qos_nullfunc(fc) || ieee80211_has_morefrags(fc) ||
	    (le16_to_cpu(hdr->seq_ctrl) & IEEE80211_SCTL_FRAG))
		return false;
	ack = *ieee80211_get_qos_ctl(hdr) & IEEE80211_QOS_CTL_ACK_POLICY_MASK;
	if (ack != IEEE80211_QOS_CTL_ACK_POLICY_NORMAL && ack != IEEE80211_QOS_CTL_ACK_POLICY_BLOCKACK)
		return false;
	*tid = ieee80211_get_tid(hdr);
	*sn = IEEE80211_SEQ_TO_SN(le16_to_cpu(hdr->seq_ctrl));
	return true;
}

/* A received frame to mac80211 on @list: a station's unicast data through its checks, and through
 * its session's window when it has one. RCU held. */
static inline void wifi_rx_frame(struct wifi_rx_sessions *s, struct sk_buff *skb, struct list_head *list)
{
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	struct wifi_rx_emit e = { .s = s, .list = list };
	__le16 fc = hdr->frame_control;
	struct wifi_rx_tid *rt = NULL;
	struct wifi_rx_sta *rs;
	bool bar, keep = true;
	u16 tid, sn;

	/* addr1 and addr2 end at byte 16 */
	if (skb->len < 16 || is_multicast_ether_addr(hdr->addr1) ||
	    !(ieee80211_is_data_present(fc) || ieee80211_is_back_req(fc)) ||
	    !(e.sta = ieee80211_find_sta_by_ifaddr(s->hw, hdr->addr2, NULL))) {
		ieee80211_rx_list(s->hw, NULL, skb, list);
		return;
	}
	rs = wifi_rx_sta(s, e.sta);
	bar = ieee80211_is_back_req(fc);	/* read before the frame leaves */
	spin_lock(&s->lock);
	if (wifi_rx_reorder_key(skb, &tid, &sn) && tid < IEEE80211_NUM_TIDS)
		rt = rs->tid[tid];
	if (rt && bar)
		ba_reorder_bar(&rt->r, sn, wifi_rx_emit, &e);
	else if (rt)
		ba_reorder_insert(&rt->r, sn, skb, jiffies, wifi_rx_emit, &e);
	else if (!bar)
		keep = wifi_rx_validate(&rs->replay, skb);
	if (rt && rt->r.stored && !timer_pending(&s->timer))
		mod_timer(&s->timer, jiffies + WIFI_RX_HOLE_TIMEOUT);
	spin_unlock(&s->lock);
	if (rt && bar)
		dev_kfree_skb_any(skb);		/* consumed here: mac80211 has no window to apply it to */
	else if (!rt && keep)
		ieee80211_rx_list(s->hw, e.sta, skb, list);
	else if (!rt)
		dev_kfree_skb_any(skb);		/* a duplicate or a replay */
}

/* The holes nobody fills are given up after the timeout, in every window. */
static inline void wifi_rx_timer(struct timer_list *t)
{
	struct wifi_rx_sessions *s = timer_container_of(s, t, timer);
	struct wifi_rx_tid *rt;
	LIST_HEAD(list);
	bool held = false;

	rcu_read_lock();
	spin_lock(&s->lock);
	list_for_each_entry(rt, &s->active, list) {
		struct wifi_rx_emit e = { .s = s, .sta = rt->sta, .list = &list };

		held |= ba_reorder_expire(&rt->r, jiffies, WIFI_RX_HOLE_TIMEOUT, wifi_rx_emit, &e) != 0;
	}
	if (held)
		mod_timer(t, jiffies + WIFI_RX_HOLE_TIMEOUT / 4);
	spin_unlock(&s->lock);
	rcu_read_unlock();
	netif_receive_skb_list(&list);
}

static inline void wifi_rx_init(struct wifi_rx_sessions *s, struct ieee80211_hw *hw, size_t sta_off)
{
	spin_lock_init(&s->lock);
	INIT_LIST_HEAD(&s->active);
	timer_setup(&s->timer, wifi_rx_timer, 0);
	s->hw = hw;
	s->sta_off = sta_off;
}

static inline void wifi_rx_deinit(struct wifi_rx_sessions *s)
{
	struct wifi_rx_tid *rt, *next;

	timer_delete_sync(&s->timer);
	spin_lock_bh(&s->lock);
	list_for_each_entry_safe(rt, next, &s->active, list) {
		pr_warn("wifi: an RX BA window outlived its station, freed at deinit\n");
		list_del(&rt->list);
		ba_reorder_flush(&rt->r, false, wifi_rx_emit, NULL);
		kfree(rt);
	}
	spin_unlock_bh(&s->lock);
}

#endif
