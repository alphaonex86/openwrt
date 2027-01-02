// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
/* TIER: FAMILY */
/*
 * 8852C on the RTL9607F: a packet engine sends an AP station's routed downlink without the host CPU.
 *
 * The engine owns TX ring RTW89_PE_TXCH and one TID per station, reserved in mac80211, with its own BA session: its
 * sequence and packet numbers never meet the host's. It is described a station by a ready 802.11 header and WD; it
 * fills in the lengths, numbers and address 3. The flowtable is offered the path (net_fill_forward_path) only while
 * the engine has answered for that station; taking it back removes the station's hardware flows first. Frames the
 * engine cannot send (station asleep, just gone) come back through the exception ring and take the normal path.
 */
#include <linux/etherdevice.h>
#include <linux/pci.h>
#include <linux/rpmsg.h>
#include <net/netfilter/nf_flow_table.h>

#include "core.h"
#include "debug.h"
#include "pci.h"
#include "pe.h"
#include "txrx.h"

#define PE_TID			3		/* best effort; mac80211 sends the host's TID 3 frames on TID 0 */
#define PE_ACK_MS		200
#define PE_RETRY		(10 * HZ)	/* a peer that ended or refused the BA session is asked again */
#define PE_PN_EPOCH_SHIFT	8		/* PN 47:40 = the engine's turn with this key; the host stays in turn 0 */
#define PE_PN_EPOCH_MAX		0xff
#define PE_CHUNK_BYTES		(PEW_CHUNK_BUFS * PEW_BUF_SIZE)

struct rtw89_pe_sta {
	struct ieee80211_sta *sta;		/* NULL: free slot */
	struct ieee80211_vif *vif;
	struct ieee80211_key_conf *key;
	struct net_device *ndev;
	u8 addr[ETH_ALEN];
	u16 ssn;
	u8 epoch;
	bool authorized, reserved, armed;
	unsigned long free_at;			/* jiffies: no frame of its last station is left in the engine */
};

struct rtw89_pe {
	struct rtw89_dev *rtwdev;
	struct rpmsg_driver drv;
	struct rpmsg_device *rpdev;		/* NULL: the engine's firmware is not running */
	struct completion answered;
	struct pew_msg req;
	u32 answer_status;
	bool running;				/* it answered PEW_START and holds the ring */
	bool dead;				/* it left a request unanswered: not used again before it restarts */
	spinlock_t lock;			/* sta[].sta/ndev/addr and asleep against the BH readers */
	u32 asleep;
	struct rtw89_pe_sta sta[PEW_SLOTS];
	struct pew_shared *sh;
	dma_addr_t sh_dma;
	void *chunk[PEW_CHUNKS];
	dma_addr_t chunk_dma[PEW_CHUNKS];
	struct wiphy_delayed_work arm_work;
	unsigned long idle_at;			/* jiffies: the radio has let go of the last run's buffers */
};

static_assert(sizeof(struct rtw89_txwd_body_v1) + sizeof(struct rtw89_txwd_info) == 4 * PEW_WD_WORDS);
static_assert(PEW_WD2_PKT_SIZE == RTW89_TXWD_BODY2_TXPKT_SIZE && PEW_WD3_SEQ == RTW89_TXWD_BODY3_SW_SEQ);
static_assert(BIT(PEW_WD4_PN_SHIFT) == (RTW89_TXWD_BODY4_SEC_IV_L0 & -RTW89_TXWD_BODY4_SEC_IV_L0));
static_assert(PEW_WP_VALID == RTW89_PCI_TXWP_VALID && PEW_BD_LAST == RTW89_PCI_TXBD_OPT_LS);
static_assert(PEW_AI_LEN_MASK == B_PCIADDR_LEN_V1_MASK && PEW_AI_LAST == B_PCIADDR_LS_V1_MASK);
static_assert(PEW_SEQ_BASE >= RTW89_PCI_TXWD_NUM_MAX);

static struct device *pe_dma_dev(struct rtw89_pe *pe)
{
	return &((struct rtw89_pci *)pe->rtwdev->priv)->pdev->dev;
}

/* One request and its answer -> 0, or why the engine did not do it. */
static int pe_ask(struct rtw89_pe *pe, u32 type)
{
	int ret;

	lockdep_assert_wiphy(pe->rtwdev->hw->wiphy);

	if (!pe->rpdev || pe->dead)
		return -ENODEV;
	reinit_completion(&pe->answered);
	pe->req.type = type;
	WRITE_ONCE(pe->req.id, pe->req.id + 1);
	ret = rpmsg_send(pe->rpdev->ept, &pe->req, sizeof(pe->req));
	if (!ret && !wait_for_completion_timeout(&pe->answered, msecs_to_jiffies(PE_ACK_MS))) {
		pe->dead = true;
		ret = -ETIMEDOUT;
	}
	if (!ret && pe->answer_status)
		ret = -EREMOTEIO;
	if (ret)
		rtw89_warn(pe->rtwdev, "pe: request %u: %d\n", type, ret);
	return ret;
}

static void pe_mem_free(struct rtw89_pe *pe)
{
	struct pew_shared *sh = pe->sh;
	int i;

	if (pe->dead) {
		rtw89_warn(pe->rtwdev, "pe: its buffers are kept, it may still write there\n");
		return;
	}
	spin_lock_bh(&pe->lock);
	pe->sh = NULL;
	spin_unlock_bh(&pe->lock);
	if (sh)
		dma_free_coherent(pe_dma_dev(pe), sizeof(*sh), sh, pe->sh_dma);
	for (i = 0; i < PEW_CHUNKS; i++)
		if (pe->chunk[i]) {
			dma_free_coherent(pe_dma_dev(pe), PE_CHUNK_BYTES, pe->chunk[i], pe->chunk_dma[i]);
			pe->chunk[i] = NULL;
		}
}

/* Allocated when the first station needs it, freed when the radio stops. */
static int pe_mem_alloc(struct rtw89_pe *pe)
{
	struct pew_shared *sh;
	int i;

	if (pe->sh)
		return 0;
	for (i = 0; i < PEW_CHUNKS; i++) {
		pe->chunk[i] = dma_alloc_coherent(pe_dma_dev(pe), PE_CHUNK_BYTES, &pe->chunk_dma[i],
						  GFP_KERNEL | __GFP_NOWARN);
		if (!pe->chunk[i])
			goto err;
	}
	sh = dma_alloc_coherent(pe_dma_dev(pe), sizeof(*sh), &pe->sh_dma, GFP_KERNEL);
	if (!sh)
		goto err;
	spin_lock_bh(&pe->lock);
	sh->pause = pe->asleep;
	pe->sh = sh;
	spin_unlock_bh(&pe->lock);
	return 0;
err:
	rtw89_warn(pe->rtwdev, "pe: no memory for its buffers\n");
	pe_mem_free(pe);
	return -ENOMEM;
}

static int pe_start(struct rtw89_pe *pe)
{
	struct rtw89_pci *rtwpci = (struct rtw89_pci *)pe->rtwdev->priv;
	struct rtw89_pci_dma_ring *ring = &rtwpci->tx.rings[RTW89_PE_TXCH].bd_ring;
	u64 bell = pci_resource_start(rtwpci->pdev, 2) + ring->addr.idx;
	int ret, i;

	if (pe->running)
		return 0;
	if (time_before(jiffies, pe->idle_at))
		return -EAGAIN;
	ret = pe_mem_alloc(pe);
	if (ret)
		return ret;
	if (upper_32_bits(bell) || upper_32_bits(ring->dma) || upper_32_bits(pe->sh_dma)) {
		rtw89_warn(pe->rtwdev, "pe: an address above 4 GiB\n");
		return -ERANGE;
	}
	pe->req.start.doorbell = bell;
	pe->req.start.txbd = ring->dma;
	pe->req.start.txbd_num = ring->len;
	pe->req.start.shared = pe->sh_dma;
	for (i = 0; i < PEW_CHUNKS; i++) {
		if (upper_32_bits(pe->chunk_dma[i]))
			return -ERANGE;
		pe->req.start.chunk[i] = pe->chunk_dma[i];
	}
	ret = pe_ask(pe, PEW_START);
	if (!ret)
		WRITE_ONCE(pe->running, true);
	return ret;
}

/* The path is no longer offered, then its hardware flows go, then the engine forgets the station. */
static void pe_disarm(struct rtw89_pe *pe, struct rtw89_pe_sta *s)
{
	if (!s->armed)
		return;
	WRITE_ONCE(s->armed, false);
	synchronize_net();
	nf_flow_table_cleanup(s->ndev);
	pe->req.sta.slot = s - pe->sta;
	pe_ask(pe, PEW_STA_DEL);
}

static bool pe_cipher_ok(const struct ieee80211_key_conf *key)
{
	switch (key->cipher) {
	case WLAN_CIPHER_SUITE_CCMP:
	case WLAN_CIPHER_SUITE_CCMP_256:
	case WLAN_CIPHER_SUITE_GCMP:
	case WLAN_CIPHER_SUITE_GCMP_256:
		return true;
	}
	return false;
}

/* The BA session of PE_TID is up: describe the station and offer the path. */
static void pe_arm(struct rtw89_pe *pe, struct rtw89_pe_sta *s)
{
	struct rtw89_sta_link *rtwsta_link = rtw89_get_designated_link(sta_to_rtwsta(s->sta));
	struct ieee80211_qos_hdr *hdr;
	struct sk_buff *skb;
	u64 pn;

	if (s->armed || !pe->running || !s->authorized || !s->key || !rtwsta_link)
		return;
	if (s->epoch == PE_PN_EPOCH_MAX) {
		rtw89_debug(pe->rtwdev, RTW89_DBG_TXRX, "pe: %pM needs a new key first\n", s->addr);
		return;
	}
	skb = alloc_skb(PEW_TMPL_HDR + 2, GFP_KERNEL);
	if (!skb)
		return;
	hdr = skb_put_zero(skb, sizeof(*hdr));
	hdr->frame_control = cpu_to_le16(IEEE80211_FTYPE_DATA | IEEE80211_STYPE_QOS_DATA | IEEE80211_FCTL_FROMDS |
					 IEEE80211_FCTL_PROTECTED);
	ether_addr_copy(hdr->addr1, s->addr);
	ether_addr_copy(hdr->addr2, s->vif->addr);
	hdr->qos_ctrl = cpu_to_le16(PE_TID);
	skb_put_data(skb, rfc1042_header, sizeof(rfc1042_header));
	put_unaligned_be16(ETH_P_IP, skb_put(skb, 2));
	skb->priority = PE_TID;
	IEEE80211_SKB_CB(skb)->control.hw_key = s->key;
	IEEE80211_SKB_CB(skb)->flags = IEEE80211_TX_CTL_AMPDU;

	pn = (u64)++s->epoch << (32 + PE_PN_EPOCH_SHIFT);
	memset(&pe->req.sta, 0, sizeof(pe->req.sta));
	pe->req.sta.slot = s - pe->sta;
	pe->req.sta.seq = s->ssn;
	pe->req.sta.pn_lo = lower_32_bits(pn);
	pe->req.sta.pn_hi = upper_32_bits(pn);
	memcpy(pe->req.sta.hdr, skb->data, sizeof(pe->req.sta.hdr));
	rtw89_core_tx_template(pe->rtwdev, rtwsta_link, skb, RTW89_PE_TXCH, pe->req.sta.wd);
	dev_kfree_skb(skb);

	if (!pe_ask(pe, PEW_STA_SET))
		WRITE_ONCE(s->armed, true);
}

static void pe_arm_later(struct rtw89_pe *pe, unsigned long delay)
{
	if (pe->rpdev)			/* its probe asks again: nothing is queued once the driver has left */
		wiphy_delayed_work_queue(pe->rtwdev->hw->wiphy, &pe->arm_work, delay);
}

static void pe_arm_work(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct rtw89_pe *pe = container_of(work, struct rtw89_pe, arm_work.work);
	struct rtw89_pe_sta *s;
	int ret;

	if (!pe->rpdev || pe->dead || !test_bit(RTW89_FLAG_RUNNING, pe->rtwdev->flags))
		return;
	for (s = pe->sta; s < pe->sta + PEW_SLOTS; s++) {
		if (!s->authorized || !s->key || s->armed || s->epoch == PE_PN_EPOCH_MAX)
			continue;
		if (pe_start(pe)) {
			pe_arm_later(pe, PE_RETRY);
			return;
		}
		if (!s->reserved) {
			if (ieee80211_reserve_tid(s->sta, PE_TID))
				continue;
			s->reserved = true;
		}
		if (test_bit(PE_TID, sta_to_rtwsta(s->sta)->ampdu_map)) {
			/* up already, with numbers this engine did not give: start again from a fresh session */
			ieee80211_stop_tx_ba_session(s->sta, PE_TID);
			continue;
		}
		ret = ieee80211_start_tx_ba_session(s->sta, PE_TID, 0);
		if (ret) {
			rtw89_debug(pe->rtwdev, RTW89_DBG_TXRX, "pe: %pM BA session: %d\n", s->addr, ret);
			pe_arm_later(pe, PE_RETRY);
		}
	}
}

static struct rtw89_pe_sta *pe_sta_find(struct rtw89_pe *pe, const struct ieee80211_sta *sta)
{
	int i;

	for (i = 0; sta && i < PEW_SLOTS; i++)
		if (READ_ONCE(pe->sta[i].sta) == sta)
			return &pe->sta[i];
	return NULL;
}

static struct rtw89_pe_sta *pe_sta_free(struct rtw89_pe *pe)
{
	int i;

	for (i = 0; i < PEW_SLOTS; i++)
		if (!pe->sta[i].sta && time_after_eq(jiffies, pe->sta[i].free_at))
			return &pe->sta[i];
	return NULL;
}

static void pe_sta_add(struct rtw89_pe *pe, struct ieee80211_vif *vif, struct ieee80211_sta *sta)
{
	struct wireless_dev *wdev = ieee80211_vif_to_wdev(vif);
	struct rtw89_pe_sta *s;

	if (vif->type != NL80211_IFTYPE_AP || vif->p2p || ieee80211_vif_is_mld(vif) || !sta->wme || !wdev ||
	    !(sta->deflink.ht_cap.ht_supported || sta->deflink.he_cap.has_he) || pe_sta_find(pe, sta))
		return;
	s = pe_sta_free(pe);
	if (!s)
		return;				/* the host serves it */
	spin_lock_bh(&pe->lock);
	s->vif = vif;
	s->ndev = wdev->netdev;
	ether_addr_copy(s->addr, sta->addr);
	WRITE_ONCE(s->sta, sta);
	spin_unlock_bh(&pe->lock);
}

static void pe_pause(struct rtw89_pe *pe, struct rtw89_pe_sta *s, bool asleep)
{
	lockdep_assert_held(&pe->lock);
	if (asleep)
		pe->asleep |= BIT(s - pe->sta);
	else
		pe->asleep &= ~BIT(s - pe->sta);
	if (pe->sh)
		WRITE_ONCE(pe->sh->pause, pe->asleep);
}

static void pe_sta_del(struct rtw89_pe *pe, struct rtw89_pe_sta *s)
{
	pe_disarm(pe, s);
	spin_lock_bh(&pe->lock);
	pe_pause(pe, s, false);
	memset(s, 0, sizeof(*s));
	s->free_at = jiffies + HZ;
	spin_unlock_bh(&pe->lock);
}

void rtw89_pe_sta_state(struct rtw89_dev *rtwdev, struct ieee80211_vif *vif, struct ieee80211_sta *sta,
			enum ieee80211_sta_state old_state, enum ieee80211_sta_state new_state)
{
	struct rtw89_pe *pe = rtwdev->pe;
	struct rtw89_pe_sta *s;

	if (!pe)
		return;
	if (old_state == IEEE80211_STA_AUTH && new_state == IEEE80211_STA_ASSOC)
		pe_sta_add(pe, vif, sta);
	s = pe_sta_find(pe, sta);
	if (!s)
		return;
	s->authorized = new_state == IEEE80211_STA_AUTHORIZED;
	if (s->authorized)
		pe_arm_later(pe, 0);
	else if (new_state == IEEE80211_STA_NOTEXIST)
		pe_sta_del(pe, s);
	else
		pe_disarm(pe, s);
}

/* @key: the station's new pairwise key, already in the chip; NULL: the old one is about to leave it */
void rtw89_pe_set_key(struct rtw89_dev *rtwdev, struct ieee80211_sta *sta, struct ieee80211_key_conf *key)
{
	struct rtw89_pe *pe = rtwdev->pe;
	struct rtw89_pe_sta *s = pe ? pe_sta_find(pe, sta) : NULL;

	if (!s)
		return;
	pe_disarm(pe, s);
	if (key == s->key)
		return;				/* put back after a restart: its packet numbers go on */
	s->key = key && pe_cipher_ok(key) ? key : NULL;
	s->epoch = 0;
	if (s->key)
		pe_arm_later(pe, HZ);
}

void rtw89_pe_ampdu(struct rtw89_dev *rtwdev, struct ieee80211_ampdu_params *params)
{
	struct rtw89_pe *pe = rtwdev->pe;
	struct rtw89_pe_sta *s = pe && params->tid == PE_TID ? pe_sta_find(pe, params->sta) : NULL;

	if (!s || !s->reserved)
		return;
	switch (params->action) {
	case IEEE80211_AMPDU_TX_START:
		s->ssn = params->ssn;
		break;
	case IEEE80211_AMPDU_TX_OPERATIONAL:
		pe_arm(pe, s);
		break;
	case IEEE80211_AMPDU_TX_STOP_CONT:
	case IEEE80211_AMPDU_TX_STOP_FLUSH:
	case IEEE80211_AMPDU_TX_STOP_FLUSH_CONT:
		pe_disarm(pe, s);
		pe_arm_later(pe, PE_RETRY);
		break;
	default:
		break;
	}
}

void rtw89_pe_sta_notify(struct rtw89_dev *rtwdev, enum sta_notify_cmd cmd, struct ieee80211_sta *sta)
{
	struct rtw89_pe *pe = rtwdev->pe;
	struct rtw89_pe_sta *s;

	if (!pe)
		return;
	spin_lock_bh(&pe->lock);
	s = pe_sta_find(pe, sta);
	if (s)
		pe_pause(pe, s, cmd == STA_NOTIFY_SLEEP);
	spin_unlock_bh(&pe->lock);
}

int rtw89_pe_fill_forward_path(struct rtw89_dev *rtwdev, struct ieee80211_sta *sta,
			       struct net_device_path_ctx *ctx, struct net_device_path *path)
{
	struct rtw89_pe *pe = rtwdev->pe;
	struct rtw89_pe_sta *s = pe ? pe_sta_find(pe, sta) : NULL;

	if (!s || !READ_ONCE(s->armed) || ctx->dev != s->ndev)
		return -EOPNOTSUPP;
	path->type = DEV_PATH_MTK_WDMA;
	path->dev = ctx->dev;
	path->mtk_wdma.queue = PEW_LDPID;
	path->mtk_wdma.wcid = s - pe->sta;
	ctx->dev = NULL;
	return 0;
}

/* A release report (trx_lock held). true: one of the engine's buffers, the chip is done with it. */
bool rtw89_pe_release(struct rtw89_dev *rtwdev, u16 seq)
{
	struct rtw89_pe *pe = rtwdev->pe;
	struct pew_shared *sh = pe ? READ_ONCE(pe->sh) : NULL;
	u32 wp, i;

	if (!pe || seq < PEW_SEQ_BASE)
		return false;
	if (!sh)
		return true;
	wp = sh->rel_wp;
	i = wp % PEW_REL_COUNT;
	WRITE_ONCE(((u16 *)sh->rel)[i], seq - PEW_SEQ_BASE);
	dma_wmb();
	WRITE_ONCE(sh->rel_wp, wp + 1);
	return true;
}
EXPORT_SYMBOL(rtw89_pe_release);

bool rtw89_pe_owns_txch(struct rtw89_dev *rtwdev, u8 txch)
{
	return rtwdev->pe && txch == RTW89_PE_TXCH;	/* stopped too: the chip's index stays where the engine left it */
}
EXPORT_SYMBOL(rtw89_pe_owns_txch);

/* A frame the engine gave back takes the normal way out of its interface. */
static void pe_exception_one(struct rtw89_pe *pe, const u8 *frame, u32 len, u32 slot)
{
	struct rtw89_pe_sta *s = &pe->sta[slot];
	struct net_device *ndev = NULL;
	struct sk_buff *skb;
	u8 addr[ETH_ALEN];

	spin_lock_bh(&pe->lock);
	if (s->sta) {
		ndev = s->ndev;
		dev_hold(ndev);
		ether_addr_copy(addr, s->addr);
	}
	spin_unlock_bh(&pe->lock);
	if (!ndev)
		return;				/* its station left */
	skb = netdev_alloc_skb_ip_align(ndev, len);
	if (skb) {
		skb_put_data(skb, frame, len);
		ether_addr_copy(skb->data, addr);
		skb_reset_mac_header(skb);
		skb->protocol = eth_hdr(skb)->h_proto;
		skb_set_network_header(skb, ETH_HLEN);
		dev_queue_xmit(skb);
	} else {
		ndev->stats.tx_dropped++;
	}
	dev_put(ndev);
}

static void pe_exceptions(struct rtw89_pe *pe, u32 id)
{
	struct pew_shared *sh = pe->sh;
	u32 rp, e;

	if (!sh)
		return;
	WRITE_ONCE(sh->exc_seen, id);
	dma_mb();				/* frames added after this are told again */
	for (rp = sh->exc_rp; rp != READ_ONCE(sh->exc_wp); rp++) {
		u32 i = rp % PEW_EXC_BUFS;
		u32 buf = PEW_BUFS + i;

		dma_rmb();
		e = sh->exc[i];
		if ((e & 0xffff) < ETH_HLEN || (e & 0xffff) > PEW_BUF_SIZE || e >> 16 >= PEW_SLOTS) {
			rtw89_warn(pe->rtwdev, "pe: bad exception entry 0x%08x\n", e);
		} else {
			pe_exception_one(pe, pe->chunk[buf / PEW_CHUNK_BUFS] + buf % PEW_CHUNK_BUFS * PEW_BUF_SIZE,
					 e & 0xffff, e >> 16);
		}
		WRITE_ONCE(sh->exc_rp, rp + 1);
	}
}

static int pe_rx(struct rpmsg_device *rpdev, void *data, int len, void *priv, u32 src)
{
	struct rtw89_pe *pe = dev_get_drvdata(&rpdev->dev);
	const struct pew_msg *m = data;

	if (len < offsetof(struct pew_msg, start)) {
		rtw89_warn(pe->rtwdev, "pe: message of %d bytes\n", len);
	} else if (m->type == PEW_EXC) {
		pe_exceptions(pe, m->id);
	} else if (m->id == READ_ONCE(pe->req.id)) {
		pe->answer_status = m->status;
		complete(&pe->answered);
	}
	return 0;
}

static int pe_probe(struct rpmsg_device *rpdev)
{
	struct rtw89_pe *pe = container_of(rpdev->dev.driver, struct rtw89_pe, drv.drv);
	struct wiphy *wiphy = pe->rtwdev->hw->wiphy;

	dev_set_drvdata(&rpdev->dev, pe);
	wiphy_lock(wiphy);
	pe->rpdev = rpdev;
	pe->dead = false;
	pe_arm_later(pe, 0);
	wiphy_unlock(wiphy);
	rtw89_info(pe->rtwdev, "pe: packet engine firmware found\n");
	return 0;
}

static void pe_quiesce(struct rtw89_pe *pe)
{
	struct rtw89_pe_sta *s;

	for (s = pe->sta; s < pe->sta + PEW_SLOTS; s++)
		pe_disarm(pe, s);
	if (!pe->running)
		return;
	pe_ask(pe, PEW_STOP);
	WRITE_ONCE(pe->running, false);
	pe->idle_at = jiffies + PE_RETRY;
}

/* The firmware stops or has crashed: every flow is back on the host when this returns. */
static void pe_remove(struct rpmsg_device *rpdev)
{
	struct rtw89_pe *pe = dev_get_drvdata(&rpdev->dev);
	struct wiphy *wiphy = pe->rtwdev->hw->wiphy;

	wiphy_lock(wiphy);
	pe_quiesce(pe);
	pe->rpdev = NULL;
	wiphy_unlock(wiphy);
	rtw89_info(pe->rtwdev, "pe: packet engine gone, the host forwards\n");
}

static const struct rpmsg_device_id pe_ids[] = { { .name = PEW_CHANNEL }, { } };

void rtw89_pe_stop(struct rtw89_dev *rtwdev)
{
	struct rtw89_pe *pe = rtwdev->pe;

	if (!pe)
		return;
	wiphy_delayed_work_cancel(rtwdev->hw->wiphy, &pe->arm_work);
	pe_quiesce(pe);
}

void rtw89_pe_resume(struct rtw89_dev *rtwdev)
{
	if (rtwdev->pe)
		pe_arm_later(rtwdev->pe, HZ);
}

void rtw89_pe_free(struct rtw89_dev *rtwdev)
{
	if (rtwdev->pe)
		pe_mem_free(rtwdev->pe);
}

void rtw89_pe_init(struct rtw89_dev *rtwdev)
{
	struct rtw89_pe *pe;
	int ret, i;

	if (rtwdev->chip->chip_id != RTL8852C || rtwdev->hci.type != RTW89_HCI_TYPE_PCIE)
		return;
	pe = kzalloc(sizeof(*pe), GFP_KERNEL);
	if (!pe)
		return;
	pe->rtwdev = rtwdev;
	pe->idle_at = jiffies;
	for (i = 0; i < PEW_SLOTS; i++)
		pe->sta[i].free_at = jiffies;
	spin_lock_init(&pe->lock);
	init_completion(&pe->answered);
	wiphy_delayed_work_init(&pe->arm_work, pe_arm_work);
	pe->drv.drv.name = "rtw89-pe";
	pe->drv.id_table = pe_ids;
	pe->drv.probe = pe_probe;
	pe->drv.callback = pe_rx;
	pe->drv.remove = pe_remove;
	rtwdev->pe = pe;
	ret = register_rpmsg_driver(&pe->drv);
	if (ret) {
		rtw89_warn(rtwdev, "pe: rpmsg driver: %d, the host forwards\n", ret);
		rtwdev->pe = NULL;
		kfree(pe);
	}
}

void rtw89_pe_detach(struct rtw89_dev *rtwdev)
{
	struct rtw89_pe *pe = rtwdev->pe;

	if (!pe)
		return;
	unregister_rpmsg_driver(&pe->drv);
	wiphy_lock(rtwdev->hw->wiphy);
	wiphy_delayed_work_cancel(rtwdev->hw->wiphy, &pe->arm_work);
	wiphy_unlock(rtwdev->hw->wiphy);
}

void rtw89_pe_deinit(struct rtw89_dev *rtwdev)
{
	struct rtw89_pe *pe = rtwdev->pe;

	if (!pe)
		return;
	rtwdev->pe = NULL;
	pe_mem_free(pe);
	kfree(pe);
}
