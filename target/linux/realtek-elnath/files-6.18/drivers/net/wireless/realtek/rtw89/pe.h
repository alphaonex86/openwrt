/* SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause */
/* TIER: FAMILY */
#ifndef __RTW89_PE_H__
#define __RTW89_PE_H__

#include <linux/remoteproc/rtl9607f-pe-wifi.h>

/* The RTL9607F packet engine sends an AP station's routed downlink by itself (pe.c). Every op but release, notify and
 * fill_forward_path runs with the wiphy locked. */
#ifdef CONFIG_RTW89_PE
#define RTW89_PE_TXCH	RTW89_TXCH_ACH4		/* the TX ring lent to it: rtw89 maps no queue to it */

void rtw89_pe_init(struct rtw89_dev *rtwdev);
void rtw89_pe_detach(struct rtw89_dev *rtwdev);	/* the engine gives up the ring; the chip may still read its buffers */
void rtw89_pe_deinit(struct rtw89_dev *rtwdev);	/* after the chip has stopped */
void rtw89_pe_stop(struct rtw89_dev *rtwdev);	/* no station, no ring access left */
void rtw89_pe_resume(struct rtw89_dev *rtwdev);	/* the rings are back after a chip error recovery */
void rtw89_pe_free(struct rtw89_dev *rtwdev);	/* after the chip's DMA is off */
void rtw89_pe_sta_state(struct rtw89_dev *rtwdev, struct ieee80211_vif *vif, struct ieee80211_sta *sta,
			enum ieee80211_sta_state old_state, enum ieee80211_sta_state new_state);
void rtw89_pe_set_key(struct rtw89_dev *rtwdev, struct ieee80211_sta *sta, struct ieee80211_key_conf *key);
void rtw89_pe_ampdu(struct rtw89_dev *rtwdev, struct ieee80211_ampdu_params *params);
void rtw89_pe_sta_notify(struct rtw89_dev *rtwdev, enum sta_notify_cmd cmd, struct ieee80211_sta *sta);
int rtw89_pe_fill_forward_path(struct rtw89_dev *rtwdev, struct ieee80211_sta *sta,
			       struct net_device_path_ctx *ctx, struct net_device_path *path);
bool rtw89_pe_release(struct rtw89_dev *rtwdev, u16 seq);
bool rtw89_pe_owns_txch(struct rtw89_dev *rtwdev, u8 txch);
#else
static inline void rtw89_pe_init(struct rtw89_dev *rtwdev) {}
static inline void rtw89_pe_detach(struct rtw89_dev *rtwdev) {}
static inline void rtw89_pe_deinit(struct rtw89_dev *rtwdev) {}
static inline void rtw89_pe_stop(struct rtw89_dev *rtwdev) {}
static inline void rtw89_pe_resume(struct rtw89_dev *rtwdev) {}
static inline void rtw89_pe_free(struct rtw89_dev *rtwdev) {}
static inline void rtw89_pe_sta_state(struct rtw89_dev *rtwdev, struct ieee80211_vif *vif, struct ieee80211_sta *sta,
				      enum ieee80211_sta_state old_state, enum ieee80211_sta_state new_state) {}
static inline void rtw89_pe_set_key(struct rtw89_dev *rtwdev, struct ieee80211_sta *sta,
				    struct ieee80211_key_conf *key) {}
static inline void rtw89_pe_ampdu(struct rtw89_dev *rtwdev, struct ieee80211_ampdu_params *params) {}
static inline void rtw89_pe_sta_notify(struct rtw89_dev *rtwdev, enum sta_notify_cmd cmd, struct ieee80211_sta *sta) {}
static inline int rtw89_pe_fill_forward_path(struct rtw89_dev *rtwdev, struct ieee80211_sta *sta,
					     struct net_device_path_ctx *ctx, struct net_device_path *path)
{
	return -EOPNOTSUPP;
}
static inline bool rtw89_pe_release(struct rtw89_dev *rtwdev, u16 seq) { return false; }
static inline bool rtw89_pe_owns_txch(struct rtw89_dev *rtwdev, u8 txch) { return false; }
#endif

#endif
