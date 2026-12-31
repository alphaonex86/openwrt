// SPDX-License-Identifier: GPL-2.0
/* Copyright(c) 2009-2012  Realtek Corporation.*/

#include "wifi.h"
#include "core.h"
#include "pci.h"
#include "eth_rx_geom.h"
#include "base.h"
#include "ps.h"
#include "efuse.h"
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/export.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/debugfs.h>
#include <linux/seq_file.h>

MODULE_AUTHOR("lizhaoming	<chaoming_li@realsil.com.cn>");
MODULE_AUTHOR("Realtek WlanFAE	<wlanfae@realtek.com>");
MODULE_AUTHOR("Larry Finger	<Larry.FInger@lwfinger.net>");
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("PCI basic driver for rtlwifi");

/* MEASURED 2026-09-28 on the G24W: stock leaves the endpoint's DevCtl2 at 0x0000 (completion
 * timeouts ENABLED); mainline sets Completion Timeout Disable below, so a read whose completion
 * the host delays waits forever -- the shape of "the PCIe engine reports itself stuck".
 * 1 = mainline (the A/B control), 0 = the chip's timeout stays enabled, as stock. */
/* DIAGNOSTIC (G24W TXDMA 0x6000, 2026-09-28): the vendor keeps ONE persistent beacon buffer
 * and rewrites it in place; ours maps a fresh skb per beacon, so the descriptor's buffer
 * address moves at every TBTT. bcn_bounce=1 publishes every beacon from one fixed coherent
 * buffer instead -- no varying address, no cache maintenance on the payload. MEASURED
 * 2026-09-28 04:40: 4 errors in 7.5 min with it, the idle rate unchanged -- REFUTED as the
 * cause, kept as an arm (default off). */
static int bcn_bounce;
module_param(bcn_bounce, int, 0444);
MODULE_PARM_DESC(bcn_bounce, "DIAGNOSTIC: publish beacons from one fixed coherent buffer (default 0)");
#define BCN_BOUNCE_SIZE 2048

/* DIAGNOSTIC ARM (G24W TXDMA 0x6000, 2026-09-28): on a CPU_HAS_WB SoC `dma_wmb()` is a
 * plain sync, which does not drain the external write buffer; the vendor drains it with
 * wbflush (mb()/iob()). With tx_wbflush=1 a TX or beacon descriptor is handed to the chip
 * only after mb(), so no descriptor or payload write-back can still be in flight when the
 * chip fetches it. Default 0: the shipped behaviour, unchanged. */
static int tx_wbflush;
module_param(tx_wbflush, int, 0444);
MODULE_PARM_DESC(tx_wbflush, "DIAGNOSTIC: drain the write buffer (mb) before a TX descriptor is handed over (default 0)");

#ifdef CONFIG_RTLWIFI_TX_TIMING
/* ns with IRQs off per data frame: all, bookkeeping, free-descriptor read, fill, publish; then frames. */
static unsigned long long tx_ns[6];
module_param_array(tx_ns, ullong, NULL, 0644);
MODULE_PARM_DESC(tx_ns, "DIAGNOSTIC: IRQ-off TX ns: all,bookkeeping,avail_read,fill,publish,frames (write zeros to restart)");

static void tx_ns_account(const u64 *t)
{
	tx_ns[0] += t[4] - t[0];
	tx_ns[1] += t[1] - t[0];
	tx_ns[2] += t[2] - t[1];
	tx_ns[3] += t[3] - t[2];
	tx_ns[4] += t[4] - t[3];
	tx_ns[5]++;
}
#define TX_NS(t, i)	((t)[i] = ktime_get_ns())
#else
#define TX_NS(t, i)	do { } while (0)
#define tx_ns_account(t)	do { } while (0)
#endif

static int comp_tmout_dis = 1;
module_param(comp_tmout_dis, int, 0444);
MODULE_PARM_DESC(comp_tmout_dis,
		 "set the endpoint's PCIe Completion Timeout Disable bit as mainline does "
		 "(default 1); 0 leaves the chip's completion timeout enabled, as stock");

static const u16 pcibridge_vendors[PCI_BRIDGE_VENDOR_MAX] = {
	INTEL_VENDOR_ID,
	ATI_VENDOR_ID,
	AMD_VENDOR_ID,
	SIS_VENDOR_ID
};

static const u8 ac_to_hwq[] = {
	VO_QUEUE,
	VI_QUEUE,
	BE_QUEUE,
	BK_QUEUE
};

#if IS_ENABLED(CONFIG_MAC80211_DEBUGFS) || IS_ENABLED(CONFIG_RTLWIFI_DEBUG)
static int rtl_pci_tx_queues_show(struct seq_file *m, void *unused)
{
	struct ieee80211_hw *hw = m->private;
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	unsigned int rows[RTL_PCI_MAX_TX_QUEUE_COUNT][6];
	u64 addresses[RTL_PCI_MAX_TX_QUEUE_COUNT];
	u32 bcn_irq, bcn_tasklet, bcn_late, txdma_err, txdma_status, hang_resets;
	u32 rx_partial = rtlpci->rx_partial, rx_oversize = rtlpci->rx_oversize;
	u32 rx_peak = READ_ONCE(rtlpci->rx_peak), rx_rdu = READ_ONCE(rtlpci->rx_rdu);
	u32 rx_fovw = READ_ONCE(rtlpci->rx_fovw);
	unsigned long flags;
	int q;

	(void)unused;
	spin_lock_irqsave(&rtlpriv->locks.irq_th_lock, flags);
	for (q = 0; q < RTL_PCI_MAX_TX_QUEUE_COUNT; q++) {
		struct rtl8192_tx_ring *ring = &rtlpci->tx_ring[q];
		u8 *entry = rtlpriv->use_new_trx_flow ?
			(u8 *)&ring->buffer_desc[ring->idx] :
			(u8 *)&ring->desc[ring->idx];

		rows[q][0] = ring->entries;
		rows[q][1] = skb_queue_len(&ring->queue);
		rows[q][2] = ring->idx;
		rows[q][3] = ring->cur_tx_wp;
		rows[q][4] = ring->cur_tx_rp;
		rows[q][5] = rtlpriv->cfg->ops->get_desc(hw, entry, true, HW_DESC_OWN);
		addresses[q] = rtlpriv->cfg->ops->get_desc(hw, entry, true,
							HW_DESC_TXBUFF_ADDR);
	}
	bcn_irq = rtlpci->bcn_irq;
	bcn_tasklet = rtlpci->bcn_tasklet;
	bcn_late = rtlpci->bcn_late;
	txdma_err = rtlpci->txdma_err;
	txdma_status = rtlpci->txdma_status;
	hang_resets = rtlpci->tx_hang_resets;
	spin_unlock_irqrestore(&rtlpriv->locks.irq_th_lock, flags);

	seq_puts(m, "queue entries queued head write cached_read own dma\n");
	for (q = 0; q < RTL_PCI_MAX_TX_QUEUE_COUNT; q++)
		seq_printf(m, "%d %u %u %u %u %u %u %016llx\n", q, rows[q][0],
			   rows[q][1], rows[q][2], rows[q][3], rows[q][4],
			   rows[q][5], addresses[q]);
	seq_printf(m, "bcn_irq %u bcn_tasklet %u bcn_late %u txdma_err %u txdma_status %08x hang_resets %u\n",
		   bcn_irq, bcn_tasklet, bcn_late, txdma_err, txdma_status,
		   hang_resets);
	seq_printf(m, "rx_partial %u rx_oversize %u\n", rx_partial, rx_oversize);
	seq_printf(m, "rx_ring %u rx_peak %u rx_rdu %u rx_fovw %u\n", rtlpci->rxringcount, rx_peak,
		   rx_rdu, rx_fovw);
	{
		const struct eth_rx_window_ring *rw = &rtlpci->rx_ring[RTL_PCI_RX_MPDU_QUEUE].rw;
		u64 v[ETH_RX_WINDOW_STATS];

		eth_rx_window_ring_stats(rw, v);
		seq_printf(m, "rx_window %llu target %llu floor %u cap %u grows %llu shrinks %llu grow_fail %llu\n",
			   v[0], v[1], READ_ONCE(rw->w.floor), rw->w.cap, v[2], v[3], v[4]);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(rtl_pci_tx_queues);
#endif

static u8 _rtl_mac_to_hwqueue(struct ieee80211_hw *hw, struct sk_buff *skb)
{
	struct rtl_hal *rtlhal = rtl_hal(rtl_priv(hw));
	__le16 fc = rtl_get_fc(skb);
	u8 queue_index = skb_get_queue_mapping(skb);
	struct ieee80211_hdr *hdr;

	if (unlikely(ieee80211_is_beacon(fc)))
		return BEACON_QUEUE;
	if (ieee80211_is_mgmt(fc) || ieee80211_is_ctl(fc))
		return MGNT_QUEUE;
	if (rtlhal->hw_type == HARDWARE_TYPE_RTL8192SE)
		if (ieee80211_is_nullfunc(fc))
			return HIGH_QUEUE;
	if (rtlhal->hw_type == HARDWARE_TYPE_RTL8822BE) {
		hdr = rtl_get_hdr(skb);

		if (is_multicast_ether_addr(hdr->addr1) ||
		    is_broadcast_ether_addr(hdr->addr1))
			return HIGH_QUEUE;
	}

	return ac_to_hwq[queue_index];
}

/* Update PCI dependent default settings*/
static void _rtl_pci_update_default_setting(struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci_priv *pcipriv = rtl_pcipriv(hw);
	struct rtl_ps_ctl *ppsc = rtl_psc(rtl_priv(hw));
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	u8 pcibridge_vendor = pcipriv->ndis_adapter.pcibridge_vendor;
	u16 init_aspm;

	ppsc->reg_rfps_level = 0;
	ppsc->support_aspm = false;

	/*Update PCI ASPM setting */
	switch (rtlpci->const_pci_aspm) {
	case 0:
		/*No ASPM */
		break;

	case 1:
		/*ASPM dynamically enabled/disable. */
		ppsc->reg_rfps_level |= RT_RF_LPS_LEVEL_ASPM;
		break;

	case 2:
		/*ASPM with Clock Req dynamically enabled/disable. */
		ppsc->reg_rfps_level |= (RT_RF_LPS_LEVEL_ASPM |
					 RT_RF_OFF_LEVL_CLK_REQ);
		break;

	case 3:
		/* Always enable ASPM and Clock Req
		 * from initialization to halt.
		 */
		ppsc->reg_rfps_level &= ~(RT_RF_LPS_LEVEL_ASPM);
		ppsc->reg_rfps_level |= (RT_RF_PS_LEVEL_ALWAYS_ASPM |
					 RT_RF_OFF_LEVL_CLK_REQ);
		break;

	case 4:
		/* Always enable ASPM without Clock Req
		 * from initialization to halt.
		 */
		ppsc->reg_rfps_level &= ~(RT_RF_LPS_LEVEL_ASPM |
					  RT_RF_OFF_LEVL_CLK_REQ);
		ppsc->reg_rfps_level |= RT_RF_PS_LEVEL_ALWAYS_ASPM;
		break;
	}

	ppsc->reg_rfps_level |= RT_RF_OFF_LEVL_HALT_NIC;

	/*Update Radio OFF setting */
	switch (rtlpci->const_hwsw_rfoff_d3) {
	case 1:
		if (ppsc->reg_rfps_level & RT_RF_LPS_LEVEL_ASPM)
			ppsc->reg_rfps_level |= RT_RF_OFF_LEVL_ASPM;
		break;

	case 2:
		if (ppsc->reg_rfps_level & RT_RF_LPS_LEVEL_ASPM)
			ppsc->reg_rfps_level |= RT_RF_OFF_LEVL_ASPM;
		ppsc->reg_rfps_level |= RT_RF_OFF_LEVL_HALT_NIC;
		break;

	case 3:
		ppsc->reg_rfps_level |= RT_RF_OFF_LEVL_PCI_D3;
		break;
	}

	/*Set HW definition to determine if it supports ASPM. */
	switch (rtlpci->const_support_pciaspm) {
	case 0:
		/*Not support ASPM. */
		ppsc->support_aspm = false;
		break;
	case 1:
		/*Support ASPM. */
		ppsc->support_aspm = true;
		ppsc->support_backdoor = true;
		break;
	case 2:
		/*ASPM value set by chipset. */
		if (pcibridge_vendor == PCI_BRIDGE_VENDOR_INTEL)
			ppsc->support_aspm = true;
		break;
	default:
		pr_err("switch case %#x not processed\n",
		       rtlpci->const_support_pciaspm);
		break;
	}

	/* toshiba aspm issue, toshiba will set aspm selfly
	 * so we should not set aspm in driver
	 */
	pcie_capability_read_word(rtlpci->pdev, PCI_EXP_LNKCTL, &init_aspm);
	if (rtlpriv->rtlhal.hw_type == HARDWARE_TYPE_RTL8192SE &&
	    ((u8)init_aspm) == (PCI_EXP_LNKCTL_ASPM_L0S |
				PCI_EXP_LNKCTL_ASPM_L1 | PCI_EXP_LNKCTL_CCC))
		ppsc->support_aspm = false;

}

static bool _rtl_pci_platform_switch_device_pci_aspm(
			struct ieee80211_hw *hw,
			u8 value)
{
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl_hal *rtlhal = rtl_hal(rtl_priv(hw));

	value &= PCI_EXP_LNKCTL_ASPMC;

	if (rtlhal->hw_type != HARDWARE_TYPE_RTL8192SE)
		value |= PCI_EXP_LNKCTL_CCC;

	pcie_capability_clear_and_set_word(rtlpci->pdev, PCI_EXP_LNKCTL,
					   PCI_EXP_LNKCTL_ASPMC | value,
					   value);

	return false;
}

/* @value is PCI_EXP_LNKCTL_CLKREQ_EN or 0 to enable/disable clk request. */
static void _rtl_pci_switch_clk_req(struct ieee80211_hw *hw, u16 value)
{
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl_hal *rtlhal = rtl_hal(rtl_priv(hw));

	value &= PCI_EXP_LNKCTL_CLKREQ_EN;

	pcie_capability_clear_and_set_word(rtlpci->pdev, PCI_EXP_LNKCTL,
					   PCI_EXP_LNKCTL_CLKREQ_EN,
					   value);

	if (rtlhal->hw_type == HARDWARE_TYPE_RTL8192SE)
		udelay(100);
}

/*Disable RTL8192SE ASPM & Disable Pci Bridge ASPM*/
static void __rtl_pci_disable_aspm(struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci_priv *pcipriv = rtl_pcipriv(hw);
	struct rtl_ps_ctl *ppsc = rtl_psc(rtl_priv(hw));
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	u8 pcibridge_vendor = pcipriv->ndis_adapter.pcibridge_vendor;
	/*Retrieve original configuration settings. */
	u8 linkctrl_reg = pcipriv->ndis_adapter.linkctrl_reg;
	u16 aspmlevel = 0;
	u16 tmp_u1b = 0;

	if (pcibridge_vendor == PCI_BRIDGE_VENDOR_UNKNOWN) {
		rtl_dbg(rtlpriv, COMP_POWER, DBG_TRACE,
			"PCI(Bridge) UNKNOWN\n");

		return;
	}

	if (ppsc->reg_rfps_level & RT_RF_OFF_LEVL_CLK_REQ) {
		RT_CLEAR_PS_LEVEL(ppsc, RT_RF_OFF_LEVL_CLK_REQ);
		_rtl_pci_switch_clk_req(hw, 0x0);
	}

	/*for promising device will in L0 state after an I/O. */
	pcie_capability_read_word(rtlpci->pdev, PCI_EXP_LNKCTL, &tmp_u1b);

	/*Set corresponding value. */
	aspmlevel |= PCI_EXP_LNKCTL_ASPM_L0S | PCI_EXP_LNKCTL_ASPM_L1;
	linkctrl_reg &= ~aspmlevel;

	_rtl_pci_platform_switch_device_pci_aspm(hw, linkctrl_reg);
}

static void rtl_pci_disable_aspm(struct ieee80211_hw *hw)
{
	struct rtl_ps_ctl *ppsc = rtl_psc(rtl_priv(hw));

	if (!ppsc->support_aspm)
		return;

	__rtl_pci_disable_aspm(hw);
}

/*Enable RTL8192SE ASPM & Enable Pci Bridge ASPM for
 *power saving We should follow the sequence to enable
 *RTL8192SE first then enable Pci Bridge ASPM
 *or the system will show bluescreen.
 */
static void rtl_pci_enable_aspm(struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci_priv *pcipriv = rtl_pcipriv(hw);
	struct rtl_ps_ctl *ppsc = rtl_psc(rtl_priv(hw));
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	u8 pcibridge_vendor = pcipriv->ndis_adapter.pcibridge_vendor;
	u16 aspmlevel;
	u8 u_device_aspmsetting;

	if (!ppsc->support_aspm)
		return;

	if (pcibridge_vendor == PCI_BRIDGE_VENDOR_UNKNOWN) {
		rtl_dbg(rtlpriv, COMP_POWER, DBG_TRACE,
			"PCI(Bridge) UNKNOWN\n");
		return;
	}

	/*Get ASPM level (with/without Clock Req) */
	aspmlevel = rtlpci->const_devicepci_aspm_setting;
	u_device_aspmsetting = pcipriv->ndis_adapter.linkctrl_reg;

	/*_rtl_pci_platform_switch_device_pci_aspm(dev,*/
	/*(priv->ndis_adapter.linkctrl_reg | ASPMLevel)); */

	u_device_aspmsetting |= aspmlevel;

	_rtl_pci_platform_switch_device_pci_aspm(hw, u_device_aspmsetting);

	if (ppsc->reg_rfps_level & RT_RF_OFF_LEVL_CLK_REQ) {
		_rtl_pci_switch_clk_req(hw, (ppsc->reg_rfps_level &
					     RT_RF_OFF_LEVL_CLK_REQ) ?
					     PCI_EXP_LNKCTL_CLKREQ_EN : 0);
		RT_SET_PS_LEVEL(ppsc, RT_RF_OFF_LEVL_CLK_REQ);
	}
	udelay(100);
}

static bool rtl_pci_get_amd_l1_patch(struct ieee80211_hw *hw)
{
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));

	bool status = false;
	u8 offset_e0;
	unsigned int offset_e4;

	pci_write_config_byte(rtlpci->pdev, 0xe0, 0xa0);

	pci_read_config_byte(rtlpci->pdev, 0xe0, &offset_e0);

	if (offset_e0 == 0xA0) {
		pci_read_config_dword(rtlpci->pdev, 0xe4, &offset_e4);
		if (offset_e4 & BIT(23))
			status = true;
	}

	return status;
}

static void rtl_pci_parse_configuration(struct pci_dev *pdev,
					struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci_priv *pcipriv = rtl_pcipriv(hw);

	u8 tmp;
	u16 linkctrl_reg;

	/*Link Control Register */
	pcie_capability_read_word(pdev, PCI_EXP_LNKCTL, &linkctrl_reg);
	pcipriv->ndis_adapter.linkctrl_reg = (u8)linkctrl_reg;

	rtl_dbg(rtlpriv, COMP_INIT, DBG_TRACE, "Link Control Register =%x\n",
		pcipriv->ndis_adapter.linkctrl_reg);

	if (comp_tmout_dis)
		pcie_capability_set_word(pdev, PCI_EXP_DEVCTL2,
					 PCI_EXP_DEVCTL2_COMP_TMOUT_DIS);

	tmp = 0x17;
	pci_write_config_byte(pdev, 0x70f, tmp);
}

static void rtl_pci_init_aspm(struct ieee80211_hw *hw)
{
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl_ps_ctl *ppsc = rtl_psc(rtl_priv(hw));
	struct rtl_priv *rtlpriv = rtl_priv(hw);

	_rtl_pci_update_default_setting(hw);

	/*
	 * RTL8723BE found on some ASUSTek laptops, such as F441U and
	 * X555UQ with subsystem ID 11ad:1723 are known to output large
	 * amounts of PCIe AER errors during and after boot up, causing
	 * heavy lags, poor network throughput, and occasional lock-ups.
	 */
	if (rtlpriv->rtlhal.hw_type == HARDWARE_TYPE_RTL8723BE &&
	    (rtlpci->pdev->subsystem_vendor == 0x11ad &&
	     rtlpci->pdev->subsystem_device == 0x1723)) {
		__rtl_pci_disable_aspm(hw);
		ppsc->support_aspm = false;
	}

	if (ppsc->reg_rfps_level & RT_RF_PS_LEVEL_ALWAYS_ASPM) {
		/*Always enable ASPM & Clock Req. */
		rtl_pci_enable_aspm(hw);
		RT_SET_PS_LEVEL(ppsc, RT_RF_PS_LEVEL_ALWAYS_ASPM);
	}
}

static void _rtl_pci_io_handler_init(struct device *dev,
				     struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);

	rtlpriv->io.dev = dev;

	rtlpriv->io.write8 = pci_write8_async;
	rtlpriv->io.write16 = pci_write16_async;
	rtlpriv->io.write32 = pci_write32_async;

	rtlpriv->io.read8 = pci_read8_sync;
	rtlpriv->io.read16 = pci_read16_sync;
	rtlpriv->io.read32 = pci_read32_sync;
}

static bool _rtl_update_earlymode_info(struct ieee80211_hw *hw,
				       struct sk_buff *skb,
				       struct rtl_tcb_desc *tcb_desc, u8 tid)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct rtl_hal *rtlhal = rtl_hal(rtl_priv(hw));
	struct sk_buff *next_skb;
	u8 additionlen = FCS_LEN;

	/* here open is 4, wep/tkip is 8, aes is 12*/
	if (info->control.hw_key)
		additionlen += info->control.hw_key->icv_len;

	/* The most skb num is 6 */
	tcb_desc->empkt_num = 0;
	spin_lock_bh(&rtlpriv->locks.waitq_lock);
	skb_queue_walk(&rtlpriv->mac80211.skb_waitq[tid], next_skb) {
		struct ieee80211_tx_info *next_info;

		next_info = IEEE80211_SKB_CB(next_skb);
		if (next_info->flags & IEEE80211_TX_CTL_AMPDU) {
			tcb_desc->empkt_len[tcb_desc->empkt_num] =
				next_skb->len + additionlen;
			tcb_desc->empkt_num++;
		} else {
			break;
		}

		if (skb_queue_is_last(&rtlpriv->mac80211.skb_waitq[tid],
				      next_skb))
			break;

		if (tcb_desc->empkt_num >= rtlhal->max_earlymode_num)
			break;
	}
	spin_unlock_bh(&rtlpriv->locks.waitq_lock);

	return true;
}

/* just for early mode now */
static void _rtl_pci_tx_chk_waitq(struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_mac *mac = rtl_mac(rtl_priv(hw));
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct sk_buff *skb = NULL;
	struct ieee80211_tx_info *info = NULL;
	struct rtl_hal *rtlhal = rtl_hal(rtl_priv(hw));
	int tid;

	if (!rtlpriv->rtlhal.earlymode_enable)
		return;

	/* we just use em for BE/BK/VI/VO */
	for (tid = 7; tid >= 0; tid--) {
		u8 hw_queue = ac_to_hwq[rtl_tid_to_ac(tid)];
		struct rtl8192_tx_ring *ring = &rtlpci->tx_ring[hw_queue];

		while (!mac->act_scanning &&
		       rtlpriv->psc.rfpwr_state == ERFON) {
			struct rtl_tcb_desc tcb_desc;

			memset(&tcb_desc, 0, sizeof(struct rtl_tcb_desc));

			spin_lock(&rtlpriv->locks.waitq_lock);
			if (!skb_queue_empty(&mac->skb_waitq[tid]) &&
			    (ring->entries - skb_queue_len(&ring->queue) >
			     rtlhal->max_earlymode_num)) {
				skb = skb_dequeue(&mac->skb_waitq[tid]);
			} else {
				spin_unlock(&rtlpriv->locks.waitq_lock);
				break;
			}
			spin_unlock(&rtlpriv->locks.waitq_lock);

			/* Some macaddr can't do early mode. like
			 * multicast/broadcast/no_qos data
			 */
			info = IEEE80211_SKB_CB(skb);
			if (info->flags & IEEE80211_TX_CTL_AMPDU)
				_rtl_update_earlymode_info(hw, skb,
							   &tcb_desc, tid);

			rtlpriv->intf_ops->adapter_tx(hw, NULL, skb, &tcb_desc);
		}
	}
}

/* rtl_lps_leave() queues a work item: not per received frame with no power save to leave. */
static void _rtl_pci_lps_leave(struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);

	if (rtl_psc(rtlpriv)->dot11_psmode == EACTIVE)
		rtlpriv->enter_ps = false;
	else
		rtl_lps_leave(hw, false);
}

static void _rtl_pci_tx_isr(struct ieee80211_hw *hw, int prio)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));

	struct rtl8192_tx_ring *ring = &rtlpci->tx_ring[prio];

	while (skb_queue_len(&ring->queue)) {
		struct sk_buff *skb;
		struct ieee80211_tx_info *info;
		__le16 fc;
		u16 queue, behind;
		u8 tid;
		u8 *entry;

		if (rtlpriv->use_new_trx_flow)
			entry = (u8 *)(&ring->buffer_desc[ring->idx]);
		else
			entry = (u8 *)(&ring->desc[ring->idx]);

		/* The cached chip read index only lags the real one: a slot behind it in
		 * the in-flight window is done, so the chip is asked once per batch. */
		behind = (ring->cur_tx_rp + ring->entries - ring->idx) % ring->entries;
		if (!(rtlpriv->use_new_trx_flow && behind &&
		      behind <= skb_queue_len(&ring->queue)) &&
		    !rtlpriv->cfg->ops->is_tx_desc_closed(hw, prio, ring->idx))
			return;
		ring->idx = (ring->idx + 1) % ring->entries;

		skb = __skb_dequeue(&ring->queue);
		dma_unmap_single(&rtlpci->pdev->dev,
				 rtlpriv->cfg->ops->get_desc(hw, (u8 *)entry,
						true, HW_DESC_TXBUFF_ADDR),
				 skb->len, DMA_TO_DEVICE);

		/* remove early mode header */
		if (rtlpriv->rtlhal.earlymode_enable)
			skb_pull(skb, EM_HDR_LEN);

		rtl_dbg(rtlpriv, (COMP_INTR | COMP_SEND), DBG_TRACE,
			"new ring->idx:%d, free: skb_queue_len:%d, free: seq:%x\n",
			ring->idx,
			skb_queue_len(&ring->queue),
			*(u16 *)(skb->data + 22));

		if (prio == TXCMD_QUEUE) {
			dev_kfree_skb(skb);
			goto tx_status_ok;
		}

		/* for sw LPS, just after NULL skb send out, we can
		 * sure AP knows we are sleeping, we should not let
		 * rf sleep
		 */
		fc = rtl_get_fc(skb);
		if (ieee80211_is_nullfunc(fc)) {
			if (ieee80211_has_pm(fc)) {
				rtlpriv->mac80211.offchan_delay = true;
				rtlpriv->psc.state_inap = true;
			} else {
				rtlpriv->psc.state_inap = false;
			}
		}
		/* frames the driver built itself (SMPS action, HT NDPA) never reach mac80211 */
		if (ieee80211_is_mgmt(fc)) {
			struct ieee80211_mgmt *action_frame =
				(struct ieee80211_mgmt *)skb->data;
			if ((ieee80211_is_action(fc) &&
			     skb->len >= offsetofend(struct ieee80211_mgmt, u.action.u.ht_smps.action) &&
			     action_frame->u.action.u.ht_smps.action ==
			     WLAN_HT_ACTION_SMPS) || rtl_is_ht_ndpa(fc)) {
				dev_kfree_skb(skb);
				goto tx_status_ok;
			}
		}

		/* update tid tx pkt num */
		tid = rtl_get_tid(skb);
		if (tid <= 7)
			rtlpriv->link_info.tidtx_inperiod[tid]++;

		queue = skb_get_queue_mapping(skb);
		info = IEEE80211_SKB_CB(skb);

		if (likely(!ieee80211_is_nullfunc(fc))) {
			ieee80211_tx_info_clear_status(info);
			info->flags |= IEEE80211_TX_STAT_ACK;
			/*info->status.rates[0].count = 1; */
			ieee80211_tx_status_irqsafe(hw, skb);
		} else {
			rtl_tx_ackqueue(hw, skb);
		}

		if ((ring->entries - skb_queue_len(&ring->queue)) <= 4) {
			rtl_dbg(rtlpriv, COMP_ERR, DBG_DMESG,
				"more desc left, wake skb_queue@%d, ring->idx = %d, skb_queue_len = 0x%x\n",
				prio, ring->idx,
				skb_queue_len(&ring->queue));

			ieee80211_wake_queue(hw, queue);
		}
tx_status_ok:
		skb = NULL;
	}

	if (((rtlpriv->link_info.num_rx_inperiod +
	      rtlpriv->link_info.num_tx_inperiod) > 8) ||
	      rtlpriv->link_info.num_rx_inperiod > 2)
		rtl_lps_leave(hw, false);
}

/* A chip run without TX-done interrupts (stock's 8192F mask) has its rings reclaimed
 * on every interrupt it does take and, past this backlog, on the send path itself. */
#define RTL_PCI_TX_RECLAIM_BACKLOG 10

static void _rtl_pci_tx_reclaim_all(struct ieee80211_hw *hw)
{
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	int prio;

	for (prio = 0; prio < RTL_PCI_MAX_TX_QUEUE_COUNT; prio++)
		if (prio != BEACON_QUEUE && skb_queue_len(&rtlpci->tx_ring[prio].queue))
			_rtl_pci_tx_isr(hw, prio);
}

/* One order covers the buffer: order 0 (one 4 KB page, as stock's) for the 4042-byte request. */
#define RTL_PCI_RX_ORDER	get_order(RTL_PCI_RX_BUFFER_SIZE)

static int _rtl_pci_rx_buf_alloc(struct ieee80211_hw *hw, struct rtl_rx_buf *rb)
{
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct page *page = alloc_pages(GFP_KERNEL, RTL_PCI_RX_ORDER);
	dma_addr_t dma;

	if (!page)
		return -ENOMEM;
	dma = dma_map_page(&rtlpci->pdev->dev, page, 0, rtlpci->rxbuffersize,
			   DMA_FROM_DEVICE);
	if (dma_mapping_error(&rtlpci->pdev->dev, dma)) {
		__free_pages(page, RTL_PCI_RX_ORDER);
		return -ENOMEM;
	}
	rb->page = page;
	rb->dma = dma;
	return 0;
}

static void _rtl_pci_rx_buf_free(struct ieee80211_hw *hw, struct rtl_rx_buf *rb)
{
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));

	if (!rb->page)
		return;
	dma_unmap_page(&rtlpci->pdev->dev, rb->dma, rtlpci->rxbuffersize,
		       DMA_FROM_DEVICE);
	__free_pages(rb->page, RTL_PCI_RX_ORDER);
	rb->page = NULL;
}

/* A descriptor handed back to the chip with the mapped buffer `dma`. */
static void _rtl_pci_prepare_rxdesc(struct ieee80211_hw *hw, u8 *entry, dma_addr_t dma);

ETH_RX_WINDOW_LAB_PARAM();
ETH_RX_WINDOW_DRAM_MIB();

static u8 *_rtl_pci_rx_entry(struct rtl_priv *rtlpriv, struct rtl8192_rx_ring *ring, unsigned int slot)
{
	return rtlpriv->use_new_trx_flow ? (u8 *)&ring->buffer_desc[slot] : (u8 *)&ring->desc[slot];
}

/* The slot the chip writes next: its index at 0x3B4 [26:16] less the chip's lead. A leading chip reads 0 until its
 * first frame, which then is no backlog. */
static u32 _rtl_pci_rxw_hw_pos(void *ctx)
{
	struct ieee80211_hw *hw = ctx;
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl8192_rx_ring *ring = &rtl_pcidev(rtl_pcipriv(hw))->rx_ring[RTL_PCI_RX_MPDU_QUEUE];
	u32 pos = (rtl_read_dword(rtlpriv, RTL_PCI_RXBD_IDX) >> 16) & 0x7ff;
	u8 lead = rtlpriv->cfg->rx_bd_lead;

	if (lead && !ring->hw_moved) {
		if (!pos)
			return ring->idx;
		ring->hw_moved = true;
	}
	return (pos + RTL_PCI_MAX_RX_COUNT - lead) % RTL_PCI_MAX_RX_COUNT;
}

static bool _rtl_pci_rxw_arm(void *ctx, unsigned int slot, struct eth_rx_window_buf b)
{
	struct ieee80211_hw *hw = ctx;
	struct rtl8192_rx_ring *ring = &rtl_pcidev(rtl_pcipriv(hw))->rx_ring[RTL_PCI_RX_MPDU_QUEUE];
	struct rtl_rx_buf *rb = &ring->rx_buf[slot];

	if (WARN_ON_ONCE(rb->page))
		return false;
	rb->page = b.buf;
	rb->dma = b.dma;
	_rtl_pci_prepare_rxdesc(hw, _rtl_pci_rx_entry(rtl_priv(hw), ring, slot), rb->dma);
	return true;
}

static void _rtl_pci_rxw_disarm(void *ctx, unsigned int slot, struct eth_rx_window_buf *b)
{
	struct ieee80211_hw *hw = ctx;
	struct rtl8192_rx_ring *ring = &rtl_pcidev(rtl_pcipriv(hw))->rx_ring[RTL_PCI_RX_MPDU_QUEUE];
	struct rtl_rx_buf *rb = &ring->rx_buf[slot];

	_rtl_pci_prepare_rxdesc(hw, _rtl_pci_rx_entry(rtl_priv(hw), ring, slot), ring->sink.dma);
	b->buf = rb->page;
	b->dma = rb->dma;
	rb->page = NULL;
}

static int _rtl_pci_rxw_alloc(void *ctx, struct eth_rx_window_buf *b)
{
	struct rtl_rx_buf rb;

	if (_rtl_pci_rx_buf_alloc(ctx, &rb))
		return -ENOMEM;
	b->buf = rb.page;
	b->dma = rb.dma;
	return 0;
}

static void _rtl_pci_rxw_free(void *ctx, struct eth_rx_window_buf b)
{
	struct rtl_rx_buf rb = { .page = b.buf, .dma = b.dma };

	_rtl_pci_rx_buf_free(ctx, &rb);
}

static const struct eth_rx_window_ops _rtl_pci_rxw_ops = {
	.hw_pos = _rtl_pci_rxw_hw_pos,
	.arm = _rtl_pci_rxw_arm,
	.disarm = _rtl_pci_rxw_disarm,
	.alloc = _rtl_pci_rxw_alloc,
	.free = _rtl_pci_rxw_free,
};

/* The slot just taken gives its buffer to the slot `armed` on: the window moves by one, the slot left behind points
 * at the sink. */
static void _rtl_pci_rx_rearm(struct ieee80211_hw *hw, struct rtl8192_rx_ring *ring, unsigned int i)
{
	unsigned int j = eth_rx_window_slot(i, ring->rw.armed, RTL_PCI_MAX_RX_COUNT);
	struct eth_rx_window_buf b;

	if (j == i) {
		_rtl_pci_prepare_rxdesc(hw, _rtl_pci_rx_entry(rtl_priv(hw), ring, i), ring->rx_buf[i].dma);
		return;
	}
	_rtl_pci_rxw_disarm(hw, i, &b);
	if (!_rtl_pci_rxw_arm(hw, j, b))	/* j held one: never while the window keeps its invariant (WARN) */
		_rtl_pci_rxw_free(hw, b);
}

/* Frames the chip wrote and the RX pass has not taken; the largest is kept for the debugfs and the window. */
static unsigned int _rtl_pci_rx_backlog(struct ieee80211_hw *hw, struct rtl8192_rx_ring *ring)
{
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	unsigned int b = eth_rx_window_backlog(_rtl_pci_rxw_hw_pos(hw), ring->idx, ring->rw.armed,
					       RTL_PCI_MAX_RX_COUNT);

	if (b > ring->rw.peak)
		WRITE_ONCE(ring->rw.peak, b);
	if (b > rtlpci->rx_peak)
		rtlpci->rx_peak = b;
	return b;
}

/* After the RX pass, its only descriptor writer: the window grows or gives slots back at its end, then the chip's
 * limit is written once. A shrink moves that limit backwards, only past slots the chip cannot have reached. */
static void _rtl_pci_rx_window_publish(struct ieee80211_hw *hw, struct rtl8192_rx_ring *ring, int done)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	unsigned int armed = ring->rw.armed;

	if (eth_rx_window_ring_resize(&ring->rw, &_rtl_pci_rxw_ops, hw, ring->idx, RTL_PCI_MAX_RX_COUNT))
		schedule_work(&rtl_pcidev(rtl_pcipriv(hw))->rxw_work);
	if (!done && armed == ring->rw.armed)
		return;
	wmb();		/* the descriptors before the limit that hands them to the chip */
	rtlpriv->io.write16(rtlpriv, RTL_PCI_RXBD_IDX, rtl_pci_rx_doorbell(ring));
}

/* From every RX tasklet run (the engine decides once per ETH_RX_WINDOW_TICK_MS): the window's decision. */
static void _rtl_pci_rx_window_tick(struct ieee80211_hw *hw)
{
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl8192_rx_ring *ring = &rtlpci->rx_ring[RTL_PCI_RX_MPDU_QUEUE];

	if (!ring->armed || !rtl_priv(hw)->use_new_trx_flow)
		return;
	if (eth_rx_window_ring_tick(&ring->rw, jiffies_to_msecs(jiffies), READ_ONCE(rx_window_lab)) &
	    ETH_RX_WINDOW_KICK_WORK)
		schedule_work(&rtlpci->rxw_work);
}

static void _rtl_pci_rx_window_work(struct work_struct *work)
{
	struct rtl_pci *rtlpci = container_of(work, struct rtl_pci, rxw_work);

	if (eth_rx_window_ring_work(&rtlpci->rx_ring[RTL_PCI_RX_MPDU_QUEUE].rw, &_rtl_pci_rxw_ops,
				    pci_get_drvdata(rtlpci->pdev)))
		tasklet_schedule(&rtlpci->rx_tasklet);
}

/* A descriptor handed back to the chip with the mapped buffer `dma`. */
static void _rtl_pci_prepare_rxdesc(struct ieee80211_hw *hw, u8 *entry,
				    dma_addr_t dma)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	u32 bufferaddress = dma;
	u8 tmp_one = 1;

	if (rtlpriv->use_new_trx_flow) {
		rtlpriv->cfg->ops->set_desc(hw, entry, false,
					    HW_DESC_RX_PREPARE, (u8 *)&dma);
	} else {
		rtlpriv->cfg->ops->set_desc(hw, entry, false,
					    HW_DESC_RXBUFF_ADDR,
					    (u8 *)&bufferaddress);
		rtlpriv->cfg->ops->set_desc(hw, entry, false,
					    HW_DESC_RXPKT_LEN,
					    (u8 *)&rtlpci->rxbuffersize);
		rtlpriv->cfg->ops->set_desc(hw, entry, false,
					    HW_DESC_RXOWN,
					    (u8 *)&tmp_one);
	}
}

/* Every descriptor of the window at its own buffer while the ring is armed, else at the sink: the chip can
 * only ever reach memory mapped for it. */
static void _rtl_pci_rx_point(struct ieee80211_hw *hw, int rxring_idx)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl8192_rx_ring *ring = &rtlpci->rx_ring[rxring_idx];
	u8 *entry = NULL;
	u8 tmp_one = 1;
	int i;

	for (i = 0; i < rtlpci->rxringcount; i++) {
		entry = _rtl_pci_rx_entry(rtlpriv, ring, i);
		_rtl_pci_prepare_rxdesc(hw, entry, ring->armed && ring->rx_buf[i].page ?
					ring->rx_buf[i].dma : ring->sink.dma);
	}
	if (!rtlpriv->use_new_trx_flow)
		rtlpriv->cfg->ops->set_desc(hw, entry, false, HW_DESC_RXERO,
					    &tmp_one);
}

/* ifup: the window's buffers, from slot 0 up to its floor, all or none. The descriptors leave the sink only once
 * every slot of the window holds its buffer, so a failure leaves nothing the chip or the RX pass can reach. A new
 * flow chip keeps one slot from itself (its limit is the slot before the doorbell): the engine's cap, the ring less one;
 * an old-flow chip owns each descriptor by its OWN bit and takes the whole ring. */
static int _rtl_pci_rx_arm(struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl8192_rx_ring *ring = &rtlpci->rx_ring[RTL_PCI_RX_MPDU_QUEUE];
	unsigned int n = rtlpci->rxringcount + !rtlpriv->use_new_trx_flow;
	bool fixed = rtlpriv->cfg->rx_window_fixed || !rtlpriv->use_new_trx_flow;
	int i;

	if (ring->armed) {	/* a start after a failed hw_init: the window moves to slot 0 with the chip */
		eth_rx_window_rotate(ring->rx_buf, rtlpci->rxringcount, sizeof(ring->rx_buf[0]), ring->idx);
		ring->idx = 0;
		ring->hw_moved = false;
		_rtl_pci_rx_point(hw, RTL_PCI_RX_MPDU_QUEUE);
		return 0;
	}
	ring->idx = 0;
	ring->hw_moved = false;
	eth_rx_window_init(&ring->rw.w, n, fixed ? eth_rx_window_cap(n) : eth_rx_window_floor(n, eth_rx_window_dram_mib()),
			   jiffies_to_msecs(jiffies));
	for (i = 0; i < ring->rw.w.target; i++)
		if (_rtl_pci_rx_buf_alloc(hw, &ring->rx_buf[i]))
			goto unwind;
	ring->rw.armed = ring->rw.w.target;
	ring->armed = true;
	_rtl_pci_rx_point(hw, RTL_PCI_RX_MPDU_QUEUE);
	return 0;

unwind:
	pr_err("rtlwifi: no memory for RX buffer %d of %d: the interface stays down\n",
	       i + 1, ring->rw.w.target);
	while (i--)
		_rtl_pci_rx_buf_free(hw, &ring->rx_buf[i]);
	return -ENOMEM;
}

/* ifdown, with the chip's DMA already off: the descriptors back at the sink, then the buffers. */
static void _rtl_pci_rx_release(struct ieee80211_hw *hw, int rxring_idx)
{
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl8192_rx_ring *ring = &rtlpci->rx_ring[rxring_idx];
	int i;

	if (ring->armed) {
		ring->armed = false;
		_rtl_pci_rx_point(hw, rxring_idx);
	}
	for (i = 0; i < rtlpci->rxringcount; i++)
		_rtl_pci_rx_buf_free(hw, &ring->rx_buf[i]);
	eth_rx_window_ring_release(&ring->rw, &_rtl_pci_rxw_ops, hw);
	ring->rw.armed = 0;
}

/*hsisr interrupt handler*/
static void _rtl_pci_hs_interrupt(struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));

	rtl_write_byte(rtlpriv, rtlpriv->cfg->maps[MAC_HSISR],
		       rtl_read_byte(rtlpriv, rtlpriv->cfg->maps[MAC_HSISR]) |
		       rtlpci->sys_irq_mask);
}

/* At most `budget` descriptors; -> how many were consumed. What mac80211
 * delivers is queued on `stack` for one netif_receive_skb_list() per pass. */
static int _rtl_pci_rx_interrupt(struct ieee80211_hw *hw, int budget,
				 struct list_head *stack)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	int rxring_idx = RTL_PCI_RX_MPDU_QUEUE;
	struct ieee80211_rx_status rx_status = { 0 };
	int done = 0;
	u8 own;
	u8 tmp_one = 1;
	bool unicast;
	u8 hw_queue = 0;
	unsigned int rx_remained_cnt = 0;
	struct rtl8192_rx_ring *ring = &rtlpci->rx_ring[rxring_idx];
	struct rtl_stats stats = {
		.signal = 0,
		.rate = 0,
	};

	/* no buffer behind the descriptors: whatever the chip reports went to the sink */
	if (unlikely(!rtlpci->rx_ring[rxring_idx].armed))
		return 0;
	/*RX NORMAL PKT */
	while (done < budget) {
		struct ieee80211_hdr *hdr;
		__le16 fc;
		u32 len, off, used;
		/*rx buffer descriptor */
		struct rtl_rx_buffer_desc *buffer_desc = NULL;
		/*if use new trx flow, it means wifi info */
		struct rtl_rx_desc *pdesc = NULL;
		struct rtl_rx_buf *rb;
		struct sk_buff *skb;
		bool whole = true;
		u8 *buf;

		if (rtlpriv->use_new_trx_flow) {
			if (rx_remained_cnt == 0)
				rx_remained_cnt = _rtl_pci_rx_backlog(hw, ring);
			if (rx_remained_cnt == 0)
				break;
			buffer_desc = &rtlpci->rx_ring[rxring_idx].buffer_desc[
				rtlpci->rx_ring[rxring_idx].idx];
		} else {	/* rx descriptor */
			pdesc = &rtlpci->rx_ring[rxring_idx].desc[
				rtlpci->rx_ring[rxring_idx].idx];

			own = (u8)rtlpriv->cfg->ops->get_desc(hw, (u8 *)pdesc,
							      false,
							      HW_DESC_OWN);
			if (own) /* wait data to be filled by hardware */
				break;
		}

		/* the chip filled this slot, so the ring is armed */
		rb = &rtlpci->rx_ring[rxring_idx].rx_buf[rtlpci->rx_ring[rxring_idx].idx];
		buf = page_address(rb->page);
		if (rtlpriv->use_new_trx_flow)
			pdesc = (struct rtl_rx_desc *)buf;
		used = rtlpci->rxbuffersize;
		dma_sync_single_for_cpu(&rtlpci->pdev->dev, rb->dma,
					rtlpci->rxbuffersize, DMA_FROM_DEVICE);

		if (rtlpriv->use_new_trx_flow)
			whole = rtlpriv->cfg->ops->rx_check_dma_ok(hw,
								   (u8 *)buffer_desc,
								   hw_queue);
		/* A frame over several buffers is never read: a later buffer starts with frame
		 * bytes, which a peer's payload could shape into a descriptor. A buffer holds
		 * the 3839-byte A-MSDU we advertise, so only a frame past it spans. */
		if (unlikely(!whole)) {
			rtlpci->rx_partial++;
			pr_warn_once("rtlwifi: a received frame spans several buffers: dropped (rx_partial)\n");
			goto new_trx_end;
		}

		memset(&rx_status, 0, sizeof(rx_status));
		rtlpriv->cfg->ops->query_rx_desc(hw, &stats,
						 &rx_status, (u8 *)pdesc, buf);

		len = rtlpriv->cfg->ops->get_desc(hw, (u8 *)pdesc, false,
						  HW_DESC_RXPKT_LEN);
		off = stats.rx_drvinfo_size + stats.rx_bufshift +
		      (rtlpriv->use_new_trx_flow ? 24 : 0);
		if (unlikely(!eth_rx_fits(off, len, rtlpci->rxbuffersize))) {
			rtlpci->rx_oversize++;
			pr_warn_once("rtlwifi: a received length %u+%u is past the %u-byte buffer: dropped (rx_oversize)\n",
				     off, len, rtlpci->rxbuffersize);
			goto new_trx_end;
		}
		used = off + len;
		/* The frame leaves as a copy of its own size: the ring buffer stays
		 * mapped in its slot, nothing is allocated per buffer. */
		skb = dev_alloc_skb(len + 128);
		if (unlikely(!skb)) {
			rtl_dbg(rtlpriv, COMP_ERR, DBG_WARNING,
				"RX frame %u+%u dropped: no memory\n", off, len);
			goto new_trx_end;
		}
		skb_put_data(skb, buf + off, len);
		/* handle command packet here */
		if (stats.packet_report_type == C2H_PACKET) {
			rtl_c2hcmd_enqueue(hw, skb);
			goto new_trx_end;
		}

		/* NOTICE This can not be use for mac80211,
		 * this is done in mac80211 code,
		 * if done here sec DHCP will fail
		 * skb_trim(skb, skb->len - 4);
		 */

		hdr = rtl_get_hdr(skb);
		fc = rtl_get_fc(skb);

		if (!stats.crc && !stats.hwerror && (skb->len > FCS_LEN)) {
			memcpy(IEEE80211_SKB_RXCB(skb), &rx_status,
			       sizeof(rx_status));

			unicast = !is_multicast_ether_addr(hdr->addr1);
			if (unicast)
				rtlpriv->stats.rxbytesunicast += skb->len;
			rtl_is_special_data(hw, skb, false, true);

			if (ieee80211_is_data(fc)) {
				/* one LED call per tick: no rtlwifi chip blinks per frame */
				if (rtlpriv->ledctl.rx_led_jiffies != jiffies) {
					rtlpriv->ledctl.rx_led_jiffies = jiffies;
					rtlpriv->cfg->ops->led_control(hw, LED_CTL_RX);
				}
				if (unicast)
					rtlpriv->link_info.num_rx_inperiod++;
			}

			/* the hooks below read management frames only: one test spares a data frame
			 * seven out-of-line calls (pps-bound WiFi->WAN, 2026-12-13) */
			if (likely(!ieee80211_is_mgmt(fc))) {
				rtl_rx_reorder_frame(hw, skb, stack);
				goto new_trx_end;
			}
			rtl_collect_scan_list(hw, skb);

			/* static bcn for roaming */
			rtl_beacon_statistic(hw, skb);
			rtl_p2p_info(hw, (void *)skb->data, skb->len);
			/* for sw lps */
			rtl_swlps_beacon(hw, (void *)skb->data, skb->len);
			rtl_recognize_peer(hw, (void *)skb->data, skb->len);
			if (unlikely(rtl_is_any_assoc_req(fc)) &&
			    rtlpriv->cfg->ops->txbf_assoc_req)
				rtlpriv->cfg->ops->txbf_assoc_req(hw, skb->data,
								 skb->len - FCS_LEN);
			if (rtl_rx_drop_neighbour_bss(&rtlpriv->mac80211,
						      rtlpriv->rtlhal.current_bandtype, fc)) {
				dev_kfree_skb_any(skb);
			} else if (unlikely(!rtl_action_proc(hw, skb, false))) {
				dev_kfree_skb_any(skb);
			} else {
				rtl_rx_reorder_frame(hw, skb, stack);
			}
		} else {
			/* drop packets with errors or those too short */
			dev_kfree_skb_any(skb);
		}
new_trx_end:
		/* only what was read can be stale in the cache when the slot refills */
		dma_sync_single_for_device(&rtlpci->pdev->dev, rb->dma, used,
					   DMA_FROM_DEVICE);
		if (rtlpriv->use_new_trx_flow)
			rx_remained_cnt--;
		if (((rtlpriv->link_info.num_rx_inperiod +
		      rtlpriv->link_info.num_tx_inperiod) > 8) ||
		      rtlpriv->link_info.num_rx_inperiod > 2)
			_rtl_pci_lps_leave(hw);
		if (rtlpriv->use_new_trx_flow) {
			/* the chip gets the window's new end with the limit after the pass */
			_rtl_pci_rx_rearm(hw, ring, ring->idx);
		} else {
			_rtl_pci_prepare_rxdesc(hw, (u8 *)pdesc, rb->dma);
			if (rtlpci->rx_ring[rxring_idx].idx ==
			    rtlpci->rxringcount - 1)
				rtlpriv->cfg->ops->set_desc(hw, (u8 *)pdesc,
							    false,
							    HW_DESC_RXERO,
							    (u8 *)&tmp_one);
		}
		rtlpci->rx_ring[rxring_idx].idx =
				(rtlpci->rx_ring[rxring_idx].idx + 1) %
				rtlpci->rxringcount;
		done++;
	}
	if (rtlpriv->use_new_trx_flow)
		_rtl_pci_rx_window_publish(hw, ring, done);
	return done;
}

/* HISRE carries TXERR and RXFOVW alone; a cleared interrupt is ours. */
static bool _rtl_pci_irq_ours(const struct rtl_int *intvec)
{
	return intvec->intb || (intvec->inta && intvec->inta != 0xffff);
}

/* ★ RX IS NOT DRAINED IN HARD IRQ (2026-10-24, X111W OOM): the hard handler
 * copied every frame and queued it on mac80211's unbounded irqsafe list, so a
 * small-frame flood that saturates the CPU grew that list until ~80 MB of slab
 * OOM-killed hostapd. The tasklet hands frames to mac80211 directly, a budget at
 * a time, with the RX interrupt sources masked until the ring is empty: what is
 * in flight is bounded by the ring, and an overrun is dropped by the chip. */
#define RTL_PCI_RX_BUDGET 64

static u32 _rtl_pci_rx_imr(struct rtl_priv *rtlpriv, int reg)
{
	if (reg == 0)
		return rtlpriv->cfg->maps[RTL_IMR_ROK] |
		       rtlpriv->cfg->maps[RTL_IMR_RDU];
	return rtlpriv->cfg->maps[RTL_IMR_RXFOVW];
}

/* Give the RX interrupt sources back; written to the chip only if it is armed. */
static void _rtl_pci_rx_unmask(struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	unsigned long flags;

	spin_lock_irqsave(&rtlpriv->locks.irq_th_lock, flags);
	if (rtlpci->rx_deferred) {
		rtlpci->rx_deferred = false;
		rtlpci->irq_mask[0] |= rtlpci->rx_masked[0];
		rtlpci->irq_mask[1] |= rtlpci->rx_masked[1];
		if (rtlpci->irq_enabled)
			rtlpriv->cfg->ops->enable_interrupt(hw);
	}
	spin_unlock_irqrestore(&rtlpriv->locks.irq_th_lock, flags);
}

static void _rtl_pci_rx_tasklet(struct tasklet_struct *t)
{
	struct rtl_pci *rtlpci = from_tasklet(rtlpci, t, rx_tasklet);
	struct ieee80211_hw *hw = pci_get_drvdata(rtlpci->pdev);
	struct sk_buff *skb;
	LIST_HEAD(stack);
	int done;

	while ((skb = skb_dequeue(&rtlpci->rx_inject)))
		ieee80211_rx(hw, skb);
	_rtl_pci_rx_window_tick(hw);
	rcu_read_lock();
	done = _rtl_pci_rx_interrupt(hw, RTL_PCI_RX_BUDGET, &stack);
	rcu_read_unlock();
	netif_receive_skb_list(&stack);
	if (done >= RTL_PCI_RX_BUDGET) {
		tasklet_schedule(t);
		return;
	}
	_rtl_pci_rx_unmask(hw);
}

static irqreturn_t _rtl_pci_interrupt(int irq, void *dev_id)
{
	struct ieee80211_hw *hw = dev_id;
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_hal *rtlhal = rtl_hal(rtl_priv(hw));
	unsigned long flags;
	struct rtl_int intvec = {0};

	irqreturn_t ret = IRQ_HANDLED;

	/* ★★ CLAIMING AN INTERRUPT WE DID NOT SERVICE IS WHAT KILLS THIS BOARD.
	 *
	 * This path touches NO endpoint register at all, so whatever asserted
	 * the line is still asserting it on return.  The Luna INTC drives
	 * handle_level_irq and its irq_chip implements only .irq_mask /
	 * .irq_unmask -- there is no .irq_ack and no .irq_eoi, and the PCIe root
	 * complex performs no bridge-side INTx acknowledge either.  So a level
	 * that nobody clears is re-entered immediately, forever, in hard-IRQ
	 * context: the timer never runs, the console never drains, and the board
	 * stops dead with nothing printed.  That is exactly the X111W signature
	 * -- serial and Ethernet ceasing together, no oops, no panic, at a
	 * varying moment.
	 *
	 * Returning IRQ_HANDLED also DISARMS the one thing that could have saved
	 * it: note_interrupt()'s spurious detector, which after 100k unhandled
	 * interrupts prints "nobody cared" and disables the line.  A driver that
	 * always says "mine" can never be caught by it.
	 *
	 * IRQ_NONE is the truthful answer and the Linux contract: IRQ_HANDLED
	 * means "this was mine AND I serviced it".  On this board it converts a
	 * silent whole-system lockup into a printed, recoverable, DIAGNOSABLE
	 * "nobody cared, disabling IRQ N" -- the radio dies instead of the box.
	 *
	 * ⚠ The sibling G24W already MEASURED this storm, where it was re-entered
	 * in softirq context and so printed "soft lockup ... CPU#0 stuck for 26s!
	 * [hostapd]" instead of dying silently.  Same defect, two presentations.
	 */
	if (rtlpci->irq_enabled == 0)
		return IRQ_NONE;

	spin_lock_irqsave(&rtlpriv->locks.irq_th_lock, flags);
	rtlpriv->cfg->ops->disable_interrupt(hw);

	/*read ISR: 4/8bytes */
	rtlpriv->cfg->ops->interrupt_recognized(hw, &intvec);

	/* Shared IRQ or HW disappeared.  interrupt_recognized() is WRITE-1-TO-
	 * CLEAR (it reads ISR/HISRE, masks, and writes the value straight back),
	 * so with inta == 0 there was nothing of ours to clear and writing zero
	 * cleared nothing: the line is asserted by something that is NOT this
	 * device, or by a bit outside irq_mask.  Either way we serviced nothing,
	 * and saying IRQ_HANDLED here is the same lie as above -- it keeps the
	 * kernel from ever noticing a line that will not go away.
	 * 0xffff is the bus-abort / device-gone pattern; also not ours. */
	if (!_rtl_pci_irq_ours(&intvec)) {
		ret = IRQ_NONE;
		goto done;
	}

	/*<1> beacon related */
	if (intvec.inta & rtlpriv->cfg->maps[RTL_IMR_TBDOK]) {
		WRITE_ONCE(rtlpriv->bcn_tx_ok, rtlpriv->bcn_tx_ok + 1);
		rtl_dbg(rtlpriv, COMP_INTR, DBG_TRACE,
			"beacon ok interrupt!\n");
	}

	if (unlikely(intvec.inta & rtlpriv->cfg->maps[RTL_IMR_TBDER]))
		rtl_dbg(rtlpriv, COMP_INTR, DBG_TRACE,
			"beacon err interrupt!\n");

	if (intvec.inta & rtlpriv->cfg->maps[RTL_IMR_BDOK])
		rtl_dbg(rtlpriv, COMP_INTR, DBG_TRACE, "beacon interrupt!\n");

	if (intvec.inta & rtlpriv->cfg->maps[RTL_IMR_BCNINT]) {
		rtl_dbg(rtlpriv, COMP_INTR, DBG_TRACE,
			"prepare beacon for interrupt!\n");
		rtlpci->bcn_irq++;
		WRITE_ONCE(rtlpci->bcn_irq_us, (u32)ktime_to_us(ktime_get()));
		tasklet_schedule(&rtlpriv->works.irq_prepare_bcn_tasklet);
	}

	/*<2> Tx related */
	if (unlikely(intvec.intb & rtlpriv->cfg->maps[RTL_IMR_TXFOVW]))
		rtl_dbg(rtlpriv, COMP_ERR, DBG_WARNING, "IMR_TXFOVW!\n");

	if (intvec.inta & rtlpriv->cfg->maps[RTL_IMR_MGNTDOK]) {
		rtl_dbg(rtlpriv, COMP_INTR, DBG_TRACE,
			"Manage ok interrupt!\n");
		_rtl_pci_tx_isr(hw, MGNT_QUEUE);
	}

	if (intvec.inta & rtlpriv->cfg->maps[RTL_IMR_HIGHDOK]) {
		rtl_dbg(rtlpriv, COMP_INTR, DBG_TRACE,
			"HIGH_QUEUE ok interrupt!\n");
		_rtl_pci_tx_isr(hw, HIGH_QUEUE);
	}

	if (intvec.inta & rtlpriv->cfg->maps[RTL_IMR_BKDOK]) {
		rtlpriv->link_info.num_tx_inperiod++;

		rtl_dbg(rtlpriv, COMP_INTR, DBG_TRACE,
			"BK Tx OK interrupt!\n");
		_rtl_pci_tx_isr(hw, BK_QUEUE);
	}

	if (intvec.inta & rtlpriv->cfg->maps[RTL_IMR_BEDOK]) {
		rtlpriv->link_info.num_tx_inperiod++;

		rtl_dbg(rtlpriv, COMP_INTR, DBG_TRACE,
			"BE TX OK interrupt!\n");
		_rtl_pci_tx_isr(hw, BE_QUEUE);
	}

	if (intvec.inta & rtlpriv->cfg->maps[RTL_IMR_VIDOK]) {
		rtlpriv->link_info.num_tx_inperiod++;

		rtl_dbg(rtlpriv, COMP_INTR, DBG_TRACE,
			"VI TX OK interrupt!\n");
		_rtl_pci_tx_isr(hw, VI_QUEUE);
	}

	if (intvec.inta & rtlpriv->cfg->maps[RTL_IMR_VODOK]) {
		rtlpriv->link_info.num_tx_inperiod++;

		rtl_dbg(rtlpriv, COMP_INTR, DBG_TRACE,
			"Vo TX OK interrupt!\n");
		_rtl_pci_tx_isr(hw, VO_QUEUE);
	}

	if (rtlhal->hw_type == HARDWARE_TYPE_RTL8822BE) {
		if (intvec.intd & rtlpriv->cfg->maps[RTL_IMR_H2CDOK]) {
			rtlpriv->link_info.num_tx_inperiod++;

			rtl_dbg(rtlpriv, COMP_INTR, DBG_TRACE,
				"H2C TX OK interrupt!\n");
			_rtl_pci_tx_isr(hw, H2C_QUEUE);
		}
	}

	if (rtlhal->hw_type == HARDWARE_TYPE_RTL8192SE) {
		if (intvec.inta & rtlpriv->cfg->maps[RTL_IMR_COMDOK]) {
			rtlpriv->link_info.num_tx_inperiod++;

			rtl_dbg(rtlpriv, COMP_INTR, DBG_TRACE,
				"CMD TX OK interrupt!\n");
			_rtl_pci_tx_isr(hw, TXCMD_QUEUE);
		}
	}

	if (rtlpci->tx_reclaim_poll)
		_rtl_pci_tx_reclaim_all(hw);

	/*<3> Rx related: drained by rx_tasklet, the RX sources masked meanwhile */
	if (intvec.inta & rtlpriv->cfg->maps[RTL_IMR_RDU])
		rtlpci->rx_rdu++;
	if (intvec.intb & rtlpriv->cfg->maps[RTL_IMR_RXFOVW])
		rtlpci->rx_fovw++;
	if ((intvec.inta & _rtl_pci_rx_imr(rtlpriv, 0)) ||
	    (intvec.intb & _rtl_pci_rx_imr(rtlpriv, 1))) {
		if (!rtlpci->rx_deferred) {
			rtlpci->rx_masked[0] = rtlpci->irq_mask[0] & _rtl_pci_rx_imr(rtlpriv, 0);
			rtlpci->rx_masked[1] = rtlpci->irq_mask[1] & _rtl_pci_rx_imr(rtlpriv, 1);
		}
		rtlpci->irq_mask[0] &= ~_rtl_pci_rx_imr(rtlpriv, 0);
		rtlpci->irq_mask[1] &= ~_rtl_pci_rx_imr(rtlpriv, 1);
		rtlpci->rx_deferred = true;
		tasklet_schedule(&rtlpci->rx_tasklet);
	}

	/*<4> fw related*/
	if (rtlhal->hw_type == HARDWARE_TYPE_RTL8723AE) {
		if (intvec.inta & rtlpriv->cfg->maps[RTL_IMR_C2HCMD]) {
			rtl_dbg(rtlpriv, COMP_INTR, DBG_TRACE,
				"firmware interrupt!\n");
			queue_delayed_work(rtlpriv->works.rtl_wq,
					   &rtlpriv->works.fwevt_wq, 0);
		}
	}

	/*<5> hsisr related*/
	/* Only 8188EE & 8723BE Supported.
	 * If Other ICs Come in, System will corrupt,
	 * because maps[RTL_IMR_HSISR_IND] & maps[MAC_HSISR]
	 * are not initialized
	 */
	if (rtlhal->hw_type == HARDWARE_TYPE_RTL8188EE ||
	    rtlhal->hw_type == HARDWARE_TYPE_RTL8723BE) {
		if (unlikely(intvec.inta &
		    rtlpriv->cfg->maps[RTL_IMR_HSISR_IND])) {
			rtl_dbg(rtlpriv, COMP_INTR, DBG_TRACE,
				"hsisr interrupt!\n");
			_rtl_pci_hs_interrupt(hw);
		}
	}

	if (rtlpriv->rtlhal.earlymode_enable)
		tasklet_schedule(&rtlpriv->works.irq_tasklet);

done:
	rtlpriv->cfg->ops->enable_interrupt(hw);
	spin_unlock_irqrestore(&rtlpriv->locks.irq_th_lock, flags);
	return ret;
}

static void _rtl_pci_irq_tasklet(struct tasklet_struct *t)
{
	struct rtl_priv *rtlpriv = from_tasklet(rtlpriv, t, works.irq_tasklet);
	struct ieee80211_hw *hw = rtlpriv->hw;
	_rtl_pci_tx_chk_waitq(hw);
}

static int rtl_pci_tx(struct ieee80211_hw *hw, struct ieee80211_sta *sta,
		      struct sk_buff *skb, struct rtl_tcb_desc *ptcb_desc);
static int rtl_pci_tx_timed(struct ieee80211_hw *hw, struct ieee80211_sta *sta,
			    struct sk_buff *skb, struct rtl_tcb_desc *ptcb_desc,
			    bool beacon_window);

static void _rtl_pci_prepare_bcn_tasklet(struct tasklet_struct *t)
{
	struct rtl_priv *rtlpriv = from_tasklet(rtlpriv, t,
						works.irq_prepare_bcn_tasklet);
	struct ieee80211_hw *hw = rtlpriv->hw;
	struct rtl_mac *mac = rtl_mac(rtl_priv(hw));
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct ieee80211_vif *vif = READ_ONCE(mac->vif);
	struct rtl_tcb_desc tcb_desc = {};
	struct sk_buff *skb;
	u32 late_us;

	/* The only steady-state beacon writer: inside the beacon-early window.
	 * A run that starts past the budget could still be rewriting when the
	 * chip downloads the beacon, so the chip keeps the previous one.
	 */
	rtlpci->bcn_tasklet++;
	if (!vif)	/* a beacon interrupt that outlived the interface */
		return;
	late_us = (u32)ktime_to_us(ktime_get()) - READ_ONCE(rtlpci->bcn_irq_us);
	if (rtlpci->bcn_prep_budget_us && late_us > rtlpci->bcn_prep_budget_us) {
		rtlpci->bcn_late++;
		return;
	}
	skb = ieee80211_beacon_get(hw, vif, 0);
	if (skb)
		rtl_pci_tx_timed(hw, NULL, skb, &tcb_desc, true);
	rtlpci->bcn_done_us = (u32)ktime_to_us(ktime_get());
}

static void _rtl_pci_init_trx_var(struct ieee80211_hw *hw)
{
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_hal *rtlhal = rtl_hal(rtlpriv);
	u8 i;
	u16 desc_num;

	if (rtlhal->hw_type == HARDWARE_TYPE_RTL8192EE)
		desc_num = TX_DESC_NUM_92E;
	else if (rtlhal->hw_type == HARDWARE_TYPE_RTL8822BE)
		desc_num = TX_DESC_NUM_8822B;
	else
		desc_num = RT_TXDESC_NUM;

	for (i = 0; i < RTL_PCI_MAX_TX_QUEUE_COUNT; i++)
		rtlpci->txringcount[i] = desc_num;

	/*we just alloc 2 desc for beacon queue,
	 *because we just need first desc in hw beacon.
	 */
	rtlpci->txringcount[BEACON_QUEUE] = 2;

	/*BE queue need more descriptor for performance
	 *consideration or, No more tx desc will happen,
	 *and may cause mac80211 mem leakage.
	 */
	if (!rtl_priv(hw)->use_new_trx_flow)
		rtlpci->txringcount[BE_QUEUE] = RT_TXDESC_NUM_BE_QUEUE;

	/* rtl8192fe/trx.c BUILD_BUG_ONs this >= MAX_RECEIVE_BUFFER_SIZE +
	 * RX_DESC_SIZE.  Upstream's 9100 asked for an 8K A-MSDU and bought a
	 * 16 KiB kmalloc bucket per descriptor.
	 */
	rtlpci->rxbuffersize = RTL_PCI_RX_BUFFER_SIZE;
	rtlpci->rxringcount = RTL_PCI_MAX_RX_COUNT;	/*64; */
}

static void _rtl_pci_init_struct(struct ieee80211_hw *hw,
				 struct pci_dev *pdev)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_mac *mac = rtl_mac(rtl_priv(hw));
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl_hal *rtlhal = rtl_hal(rtl_priv(hw));

	rtlpci->up_first_time = true;
	rtlpci->being_init_adapter = false;

	rtlhal->hw = hw;
	rtlpci->pdev = pdev;

	/*Tx/Rx related var */
	_rtl_pci_init_trx_var(hw);

	/*IBSS*/
	mac->beacon_interval = 100;

	/*AMPDU*/
	mac->min_space_cfg = 0;
	mac->max_mss_density = 0;
	/*set sane AMPDU defaults */
	mac->current_ampdu_density = 7;
	mac->current_ampdu_factor = 3;

	/*Retry Limit*/
	mac->retry_short = 7;
	mac->retry_long = 7;

	/*QOS*/
	rtlpci->acm_method = EACMWAY2_SW;

	/*task */
	tasklet_setup(&rtlpci->rx_tasklet, _rtl_pci_rx_tasklet);
	INIT_WORK(&rtlpci->rxw_work, _rtl_pci_rx_window_work);
	skb_queue_head_init(&rtlpci->rx_inject);
	tasklet_setup(&rtlpriv->works.irq_tasklet, _rtl_pci_irq_tasklet);
	tasklet_setup(&rtlpriv->works.tx_tasklet, rtl_tx_tasklet);
	tasklet_setup(&rtlpriv->works.irq_prepare_bcn_tasklet,
		     _rtl_pci_prepare_bcn_tasklet);
	INIT_WORK(&rtlpriv->works.lps_change_work,
		  rtl_lps_change_work_callback);
}

static int _rtl_pci_init_tx_ring(struct ieee80211_hw *hw,
				 unsigned int prio, unsigned int entries)
{
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_tx_buffer_desc *buffer_desc;
	struct rtl_tx_desc *desc;
	dma_addr_t buffer_desc_dma, desc_dma;
	u32 nextdescaddress;
	int i;

	/* alloc tx buffer desc for new trx flow*/
	if (rtlpriv->use_new_trx_flow) {
		buffer_desc =
		   dma_alloc_coherent(&rtlpci->pdev->dev,
				      sizeof(*buffer_desc) * entries,
				      &buffer_desc_dma, GFP_KERNEL);

		if (!buffer_desc || (unsigned long)buffer_desc & 0xFF) {
			pr_err("Cannot allocate TX ring (prio = %d)\n",
			       prio);
			return -ENOMEM;
		}

		rtlpci->tx_ring[prio].buffer_desc = buffer_desc;
		rtlpci->tx_ring[prio].buffer_desc_dma = buffer_desc_dma;

		rtlpci->tx_ring[prio].cur_tx_rp = 0;
		rtlpci->tx_ring[prio].cur_tx_wp = 0;
	}

	/* alloc dma for this ring */
	desc = dma_alloc_coherent(&rtlpci->pdev->dev, sizeof(*desc) * entries,
				  &desc_dma, GFP_KERNEL);

	if (!desc || (unsigned long)desc & 0xFF) {
		pr_err("Cannot allocate TX ring (prio = %d)\n", prio);
		return -ENOMEM;
	}

	rtlpci->tx_ring[prio].desc = desc;
	rtlpci->tx_ring[prio].dma = desc_dma;

	rtlpci->tx_ring[prio].idx = 0;
	rtlpci->tx_ring[prio].entries = entries;
	skb_queue_head_init(&rtlpci->tx_ring[prio].queue);

	rtl_dbg(rtlpriv, COMP_INIT, DBG_LOUD, "queue:%d, ring_addr:%p\n",
		prio, desc);

	/* init every desc in this ring */
	if (!rtlpriv->use_new_trx_flow) {
		for (i = 0; i < entries; i++) {
			nextdescaddress = (u32)desc_dma +
					  ((i +	1) % entries) *
					  sizeof(*desc);

			rtlpriv->cfg->ops->set_desc(hw, (u8 *)&desc[i],
						    true,
						    HW_DESC_TX_NEXTDESC_ADDR,
						    (u8 *)&nextdescaddress);
		}
	}
	if (prio == BEACON_QUEUE && bcn_bounce) {
		rtlpci->bcn_bounce = dma_alloc_coherent(&rtlpci->pdev->dev, BCN_BOUNCE_SIZE,
							&rtlpci->bcn_bounce_dma, GFP_KERNEL);
		if (!rtlpci->bcn_bounce)
			pr_warn("rtlwifi: no coherent beacon buffer -- beacons map their own skb\n");
	}
	return 0;
}

/* ★ ONLY RX RING 0 EXISTS AS FAR AS THE HARDWARE IS CONCERNED, so only ring 0
 * is allocated.  _rtl_pci_rx_interrupt() drains RTL_PCI_RX_MPDU_QUEUE and
 * nothing else, and the chip is handed exactly one RX ring base address
 * (rtl8192fe: REG_RX_DESA <- rx_ring[RX_MPDU_QUEUE].dma).  Nothing in rtlwifi
 * ever reads RTL_PCI_RX_CMD_QUEUE, yet it was allocated and filled with
 * `rxringcount` receive buffers no hardware could write into and no code could
 * take back out.
 *
 * MEASURED 2026-09-15 on RTL9602C/HSGQ/X111W, /proc/allocinfo, unchanged
 * across a 3.4 GB load -- a sizing decision, not a leak:
 *
 *	16777216  1024  net/core/skbuff.c:618  func:kmalloc_reserve
 *
 * 1024 = 2 rings x 512 descriptors, and dev_alloc_skb(9100) lands in a 16 KiB
 * kmalloc_large bucket, so half of that 16 MiB was unreachable -- on a product
 * whose RAM budget is 64 MB.  The 8 MiB this recovers costs nothing on air:
 * the ring it drops was never attached to the hardware.
 *
 * ⚠ ALLOC, FREE AND RESET MUST WALK THIS SAME BOUND.  A smaller allocation loop
 * beside a larger free loop would dma_free_coherent() a ring that was never
 * mapped, which is why this is one constant and not three edits.
 */
#define RTL_PCI_RX_QUEUE_USED	1

static void _rtl_pci_free_rx_ring(struct ieee80211_hw *hw, int rxring_idx);

/* Probe: the descriptor ring and its sink, every descriptor at the sink; the buffers come at ifup. */
static int _rtl_pci_init_rx_ring(struct ieee80211_hw *hw, int rxring_idx)
{
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl8192_rx_ring *ring = &rtlpci->rx_ring[rxring_idx];
	void *descs;

	if (rtlpriv->use_new_trx_flow) {
		descs = ring->buffer_desc =
		    dma_alloc_coherent(&rtlpci->pdev->dev,
				       sizeof(*ring->buffer_desc) * rtlpci->rxringcount,
				       &ring->dma, GFP_KERNEL);
	} else {
		descs = ring->desc =
		    dma_alloc_coherent(&rtlpci->pdev->dev,
				       sizeof(*ring->desc) * rtlpci->rxringcount,
				       &ring->dma, GFP_KERNEL);
	}
	if (!descs || (ulong)descs & 0xFF) {
		pr_err("Cannot allocate RX ring\n");
		return -ENOMEM;
	}
	ring->idx = 0;
	if (_rtl_pci_rx_buf_alloc(hw, &ring->sink)) {
		pr_err("Cannot allocate the RX sink buffer\n");
		_rtl_pci_free_rx_ring(hw, rxring_idx);
		return -ENOMEM;
	}
	_rtl_pci_rx_point(hw, rxring_idx);
	return 0;
}

/* The mapping to retire with a queued TX skb: a beacon published from the fixed copy keeps
 * its own mapping in bcn_cur_dma while the descriptor holds the copy's address. */
static dma_addr_t _rtl_pci_tx_skb_dma(struct ieee80211_hw *hw, unsigned int prio, u8 *entry)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));

	if (prio == BEACON_QUEUE && rtlpci->bcn_bounce)
		return rtlpci->bcn_cur_dma;
	return rtlpriv->cfg->ops->get_desc(hw, entry, true, HW_DESC_TXBUFF_ADDR);
}

static void _rtl_pci_free_tx_ring(struct ieee80211_hw *hw,
				  unsigned int prio)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl8192_tx_ring *ring = &rtlpci->tx_ring[prio];

	/* free every desc in this ring */
	while (skb_queue_len(&ring->queue)) {
		u8 *entry;
		struct sk_buff *skb = __skb_dequeue(&ring->queue);

		if (rtlpriv->use_new_trx_flow)
			entry = (u8 *)(&ring->buffer_desc[ring->idx]);
		else
			entry = (u8 *)(&ring->desc[ring->idx]);

		dma_unmap_single(&rtlpci->pdev->dev, _rtl_pci_tx_skb_dma(hw, prio, entry),
				 skb->len, DMA_TO_DEVICE);
		kfree_skb(skb);
		ring->idx = (ring->idx + 1) % ring->entries;
	}

	if (prio == BEACON_QUEUE && rtlpci->bcn_prev) {
		dma_unmap_single(&rtlpci->pdev->dev, rtlpci->bcn_prev_dma,
				 rtlpci->bcn_prev->len, DMA_TO_DEVICE);
		kfree_skb(rtlpci->bcn_prev);
		rtlpci->bcn_prev = NULL;
	}
	if (prio == BEACON_QUEUE && rtlpci->bcn_bounce) {
		dma_free_coherent(&rtlpci->pdev->dev, BCN_BOUNCE_SIZE, rtlpci->bcn_bounce,
				  rtlpci->bcn_bounce_dma);
		rtlpci->bcn_bounce = NULL;
	}

	/* free dma of this ring */
	dma_free_coherent(&rtlpci->pdev->dev,
			  sizeof(*ring->desc) * ring->entries, ring->desc,
			  ring->dma);
	ring->desc = NULL;
	if (rtlpriv->use_new_trx_flow) {
		dma_free_coherent(&rtlpci->pdev->dev,
				  sizeof(*ring->buffer_desc) * ring->entries,
				  ring->buffer_desc, ring->buffer_desc_dma);
		ring->buffer_desc = NULL;
	}
}

static void _rtl_pci_free_rx_ring(struct ieee80211_hw *hw, int rxring_idx)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl8192_rx_ring *ring = &rtlpci->rx_ring[rxring_idx];

	_rtl_pci_rx_release(hw, rxring_idx);
	_rtl_pci_rx_buf_free(hw, &ring->sink);
	if (rtlpriv->use_new_trx_flow) {
		dma_free_coherent(&rtlpci->pdev->dev,
				  sizeof(*ring->buffer_desc) * rtlpci->rxringcount,
				  ring->buffer_desc, ring->dma);
		ring->buffer_desc = NULL;
	} else {
		dma_free_coherent(&rtlpci->pdev->dev,
				  sizeof(*ring->desc) * rtlpci->rxringcount,
				  ring->desc, ring->dma);
		ring->desc = NULL;
	}
}

static int _rtl_pci_init_trx_ring(struct ieee80211_hw *hw)
{
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	int ret;
	int i, rxring_idx;

	/* rxring_idx 0:RX_MPDU_QUEUE
	 * rxring_idx 1:RX_CMD_QUEUE
	 */
	for (rxring_idx = 0; rxring_idx < RTL_PCI_RX_QUEUE_USED; rxring_idx++) {
		ret = _rtl_pci_init_rx_ring(hw, rxring_idx);
		if (ret)
			goto err_free_rings;
	}

	for (i = 0; i < RTL_PCI_MAX_TX_QUEUE_COUNT; i++) {
		ret = _rtl_pci_init_tx_ring(hw, i, rtlpci->txringcount[i]);
		if (ret)
			goto err_free_rings;
	}

	return 0;

err_free_rings:
	/* Only the rings that exist are freed, and the error that stopped us is the one
	 * returned: an RX failure used to leak every ring before it (Codex, 2026-09-28). */
	for (rxring_idx = 0; rxring_idx < RTL_PCI_RX_QUEUE_USED; rxring_idx++)
		if (rtlpci->rx_ring[rxring_idx].desc ||
		    rtlpci->rx_ring[rxring_idx].buffer_desc)
			_rtl_pci_free_rx_ring(hw, rxring_idx);

	for (i = 0; i < RTL_PCI_MAX_TX_QUEUE_COUNT; i++)
		if (rtlpci->tx_ring[i].desc ||
		    rtlpci->tx_ring[i].buffer_desc)
			_rtl_pci_free_tx_ring(hw, i);

	return ret;
}

static int _rtl_pci_deinit_trx_ring(struct ieee80211_hw *hw)
{
	u32 i, rxring_idx;

	/*free rx rings */
	for (rxring_idx = 0; rxring_idx < RTL_PCI_RX_QUEUE_USED; rxring_idx++)
		_rtl_pci_free_rx_ring(hw, rxring_idx);

	/*free tx rings */
	for (i = 0; i < RTL_PCI_MAX_TX_QUEUE_COUNT; i++)
		_rtl_pci_free_tx_ring(hw, i);

	return 0;
}

int rtl_pci_reset_trx_ring(struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	int i, rxring_idx;
	unsigned long flags;
	u8 tmp_one = 1;
	u32 bufferaddress;
	/* rxring_idx 0:RX_MPDU_QUEUE */
	/* rxring_idx 1:RX_CMD_QUEUE */
	for (rxring_idx = 0; rxring_idx < RTL_PCI_RX_QUEUE_USED; rxring_idx++) {
		/* force the rx_ring[RX_MPDU_QUEUE/
		 * RX_CMD_QUEUE].idx to the first one
		 *new trx flow, do nothing
		 */
		if (!rtlpriv->use_new_trx_flow &&
		    rtlpci->rx_ring[rxring_idx].desc) {
			struct rtl_rx_desc *entry = NULL;

			rtlpci->rx_ring[rxring_idx].idx = 0;
			for (i = 0; i < rtlpci->rxringcount; i++) {
				entry = &rtlpci->rx_ring[rxring_idx].desc[i];
				bufferaddress =
				  rtlpriv->cfg->ops->get_desc(hw, (u8 *)entry,
				  false, HW_DESC_RXBUFF_ADDR);
				memset((u8 *)entry, 0,
				       sizeof(*rtlpci->rx_ring
				       [rxring_idx].desc));/*clear one entry*/
				if (rtlpriv->use_new_trx_flow) {
					rtlpriv->cfg->ops->set_desc(hw,
					    (u8 *)entry, false,
					    HW_DESC_RX_PREPARE,
					    (u8 *)&bufferaddress);
				} else {
					rtlpriv->cfg->ops->set_desc(hw,
					    (u8 *)entry, false,
					    HW_DESC_RXBUFF_ADDR,
					    (u8 *)&bufferaddress);
					rtlpriv->cfg->ops->set_desc(hw,
					    (u8 *)entry, false,
					    HW_DESC_RXPKT_LEN,
					    (u8 *)&rtlpci->rxbuffersize);
					rtlpriv->cfg->ops->set_desc(hw,
					    (u8 *)entry, false,
					    HW_DESC_RXOWN,
					    (u8 *)&tmp_one);
				}
			}
			rtlpriv->cfg->ops->set_desc(hw, (u8 *)entry, false,
					    HW_DESC_RXERO, (u8 *)&tmp_one);
		}
		rtlpci->rx_ring[rxring_idx].idx = 0;
	}

	/*after reset, release previous pending packet,
	 *and force the  tx idx to the first one
	 */
	spin_lock_irqsave(&rtlpriv->locks.irq_th_lock, flags);
	for (i = 0; i < RTL_PCI_MAX_TX_QUEUE_COUNT; i++) {
		if (rtlpci->tx_ring[i].desc ||
		    rtlpci->tx_ring[i].buffer_desc) {
			struct rtl8192_tx_ring *ring = &rtlpci->tx_ring[i];

			while (skb_queue_len(&ring->queue)) {
				u8 *entry;
				struct sk_buff *skb =
					__skb_dequeue(&ring->queue);
				if (rtlpriv->use_new_trx_flow)
					entry = (u8 *)(&ring->buffer_desc
								[ring->idx]);
				else
					entry = (u8 *)(&ring->desc[ring->idx]);

				dma_unmap_single(&rtlpci->pdev->dev,
						 _rtl_pci_tx_skb_dma(hw, i, entry),
						 skb->len, DMA_TO_DEVICE);
				dev_kfree_skb_irq(skb);
				ring->idx = (ring->idx + 1) % ring->entries;
			}

			if (rtlpriv->use_new_trx_flow) {
				rtlpci->tx_ring[i].cur_tx_rp = 0;
				rtlpci->tx_ring[i].cur_tx_wp = 0;
			}

			ring->idx = 0;
			ring->entries = rtlpci->txringcount[i];
		}
	}
	spin_unlock_irqrestore(&rtlpriv->locks.irq_th_lock, flags);
	/* A queue stopped on a full ring survives a driver stop/start otherwise. */
	ieee80211_wake_queues(hw);

	return 0;
}

static bool rtl_pci_tx_chk_waitq_insert(struct ieee80211_hw *hw,
					struct ieee80211_sta *sta,
					struct sk_buff *skb)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_sta_info *sta_entry = NULL;
	u8 tid = rtl_get_tid(skb);
	__le16 fc = rtl_get_fc(skb);

	if (!sta)
		return false;
	sta_entry = (struct rtl_sta_info *)sta->drv_priv;

	if (!rtlpriv->rtlhal.earlymode_enable)
		return false;
	if (ieee80211_is_nullfunc(fc))
		return false;
	if (ieee80211_is_qos_nullfunc(fc))
		return false;
	if (ieee80211_is_pspoll(fc))
		return false;
	if (sta_entry->tids[tid].agg.agg_state != RTL_AGG_OPERATIONAL)
		return false;
	if (_rtl_mac_to_hwqueue(hw, skb) > VO_QUEUE)
		return false;
	if (tid > 7)
		return false;

	/* maybe every tid should be checked */
	if (!rtlpriv->link_info.higher_busytxtraffic[tid])
		return false;

	spin_lock_bh(&rtlpriv->locks.waitq_lock);
	skb_queue_tail(&rtlpriv->mac80211.skb_waitq[tid], skb);
	spin_unlock_bh(&rtlpriv->locks.waitq_lock);

	return true;
}

/* A data slot for ring index @idx, built in cached memory (the ring is uncached and the
 * fill is read-modify-write) -> the buffer address the chip layer wrote, 0 if it wrote none. */
static u64 rtl_pci_stage(struct ieee80211_hw *hw, struct rtl8192_tx_ring *ring, u16 idx,
			 struct ieee80211_hdr *hdr, struct ieee80211_tx_info *info,
			 struct ieee80211_sta *sta, struct sk_buff *skb, u8 hw_queue,
			 struct rtl_tcb_desc *ptcb_desc, struct rtl_tx_desc *sd,
			 struct rtl_tx_buffer_desc *sbd)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	u8 *bd = rtlpriv->use_new_trx_flow ? (u8 *)sbd : NULL;

	memset(sd, 0, sizeof(*sd));
	memset(sbd, 0, sizeof(*sbd));
	if (!rtlpriv->use_new_trx_flow) {
		u32 next = (u32)ring->dma + ((idx + 1) % ring->entries) * sizeof(*sd);

		rtlpriv->cfg->ops->set_desc(hw, (u8 *)sd, true, HW_DESC_TX_NEXTDESC_ADDR, (u8 *)&next);
	}
	rtlpriv->cfg->ops->fill_tx_desc(hw, hdr, (u8 *)sd, bd, info, sta, skb, hw_queue, ptcb_desc);
	return rtlpriv->cfg->ops->get_desc(hw, bd ? bd : (u8 *)sd, true, HW_DESC_TXBUFF_ADDR);
}

static int rtl_pci_tx_timed(struct ieee80211_hw *hw,
		      struct ieee80211_sta *sta,
		      struct sk_buff *skb,
		      struct rtl_tcb_desc *ptcb_desc, bool beacon_window)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct rtl8192_tx_ring *ring;
	struct rtl_tx_desc *pdesc;
	struct rtl_tx_buffer_desc *ptx_bd_desc = NULL;
	u8 *entry;
	u16 idx;
	u8 hw_queue = ptcb_desc->cmd_or_init ? BEACON_QUEUE :
		      _rtl_mac_to_hwqueue(hw, skb);
	unsigned long flags;
	struct ieee80211_hdr *hdr = rtl_get_hdr(skb);
	__le16 fc = rtl_get_fc(skb);
	u8 *pda_addr = hdr->addr1;
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	u64 before, after;
	u8 own;
	u8 temp_one = 1;
	struct rtl_tx_desc stage_desc;
	struct rtl_tx_buffer_desc stage_bd;
	u64 tx_t[5] __maybe_unused;
	u16 staged_idx = U16_MAX;

	if (ieee80211_is_mgmt(fc))
		rtl_tx_mgmt_proc(hw, skb);

	if (rtlpriv->psc.sw_ps_enabled) {
		if (ieee80211_is_data(fc) && !ieee80211_is_nullfunc(fc) &&
		    !ieee80211_has_pm(fc))
			hdr->frame_control |= cpu_to_le16(IEEE80211_FCTL_PM);
	}

	rtl_action_proc(hw, skb, true);

	if (is_multicast_ether_addr(pda_addr))
		rtlpriv->stats.txbytesmulticast += skb->len;
	else if (is_broadcast_ether_addr(pda_addr))
		rtlpriv->stats.txbytesbroadcast += skb->len;
	else
		rtlpriv->stats.txbytesunicast += skb->len;

	/* The cache write-back of a data frame runs before the IRQ-off section;
	 * early mode still writes into the frame inside the fill, so it maps there. */
	ptcb_desc->premapped = hw_queue != BEACON_QUEUE &&
			       !rtlpriv->rtlhal.earlymode_enable;
	if (ptcb_desc->premapped) {
		ptcb_desc->dma = dma_map_single(&rtlpci->pdev->dev, skb->data,
						skb->len, DMA_TO_DEVICE);
		if (dma_mapping_error(&rtlpci->pdev->dev, ptcb_desc->dma)) {
			rtl_dbg(rtlpriv, COMP_ERR, DBG_WARNING, "TX DMA mapping error\n");
			ieee80211_free_txskb(hw, skb);
			return -ENOBUFS;
		}
	}

	ring = &rtlpci->tx_ring[hw_queue];
	after = 0;
	if (ptcb_desc->premapped) {
		u16 slot = rtlpriv->use_new_trx_flow ? READ_ONCE(ring->cur_tx_wp) :
			   (ring->idx + skb_queue_len(&ring->queue)) % ring->entries;

		after = rtl_pci_stage(hw, ring, slot, hdr, info, sta, skb, hw_queue,
				      ptcb_desc, &stage_desc, &stage_bd);
		/* The chip layer reads the write pointer itself: a fill it moved under is rebuilt. */
		if (!rtlpriv->use_new_trx_flow || READ_ONCE(ring->cur_tx_wp) == slot)
			staged_idx = slot;
	}

	spin_lock_irqsave(&rtlpriv->locks.irq_th_lock, flags);
	TX_NS(tx_t, 0);
	if (beacon_window && rtlpci->bcn_prep_budget_us &&
	    (u32)((u32)ktime_to_us(ktime_get()) - READ_ONCE(rtlpci->bcn_irq_us)) >
	    rtlpci->bcn_prep_budget_us) {
		rtlpci->bcn_late++;
		goto drop;
	}
	if (rtlpci->tx_reclaim_poll && hw_queue != BEACON_QUEUE &&
	    skb_queue_len(&ring->queue) > RTL_PCI_TX_RECLAIM_BACKLOG)
		_rtl_pci_tx_isr(hw, hw_queue);
	if (hw_queue != BEACON_QUEUE) {
		if (rtlpriv->use_new_trx_flow)
			idx = ring->cur_tx_wp;
		else
			idx = (ring->idx + skb_queue_len(&ring->queue)) %
			      ring->entries;
	} else {
		idx = 0;
	}

	pdesc = &ring->desc[idx];
	if (rtlpriv->use_new_trx_flow) {
		ptx_bd_desc = &ring->buffer_desc[idx];
	} else {
		own = (u8)rtlpriv->cfg->ops->get_desc(hw, (u8 *)pdesc,
				true, HW_DESC_OWN);

		if (own == 1 && hw_queue != BEACON_QUEUE) {
			rtl_dbg(rtlpriv, COMP_ERR, DBG_WARNING,
				"No more TX desc@%d, ring->idx = %d, idx = %d, skb_queue_len = 0x%x\n",
				hw_queue, ring->idx, idx,
				skb_queue_len(&ring->queue));

			goto drop;
		}
	}

	entry = rtlpriv->use_new_trx_flow ? (u8 *)ptx_bd_desc : (u8 *)pdesc;
	if (hw_queue == BEACON_QUEUE) {
		struct sk_buff *old;

		/* BCN_OWN enables repeated downloads; it is not TX completion. */
		if (rtlpriv->use_new_trx_flow)
			ptx_bd_desc->dword[0] &= cpu_to_le32(~BIT(31));
		else {
			u8 zero = 0;

			rtlpriv->cfg->ops->set_desc(hw, entry, true,
						    HW_DESC_OWN, &zero);
		}
		dma_wmb();
		/* The MAC downloads again before each TBTT and may hold the
		 * previous descriptor's address; a beacon is freed only once
		 * the NEXT one has been published, never at its own replacement.
		 */
		if (rtlpci->bcn_prev) {
			dma_unmap_single(&rtlpci->pdev->dev, rtlpci->bcn_prev_dma,
					 rtlpci->bcn_prev->len, DMA_TO_DEVICE);
			kfree_skb(rtlpci->bcn_prev);
			rtlpci->bcn_prev = NULL;
		}
		old = __skb_dequeue(&ring->queue);
		if (old) {
			rtlpci->bcn_prev = old;
			rtlpci->bcn_prev_dma = rtlpci->bcn_cur_dma;
		}
	}

	TX_NS(tx_t, 1);
	/* The in-flight count bounds the chip's own: ask it only near full. */
	if (hw_queue != BEACON_QUEUE && rtlpriv->cfg->ops->get_available_desc &&
	    skb_queue_len(&ring->queue) + 2 > ring->entries &&
	    rtlpriv->cfg->ops->get_available_desc(hw, hw_queue) == 0) {
		rtl_dbg(rtlpriv, COMP_ERR, DBG_WARNING,
			"get_available_desc fail\n");
		goto drop;
	}
	TX_NS(tx_t, 2);

	if (ieee80211_is_data(fc))
		rtlpriv->cfg->ops->led_control(hw, LED_CTL_TX);

	/* The beacon slot is read by the chip on its own clock, so it keeps
	 * its last valid contents; a host-indexed slot is read only after
	 * the index write and starts from zero.
	 */
	if (hw_queue != BEACON_QUEUE) {
		/* Built before the IRQ-off section for the slot then predicted; rebuilt here
		 * only when the slot moved meanwhile. */
		if (staged_idx != idx)
			after = rtl_pci_stage(hw, ring, idx, hdr, info, sta, skb, hw_queue,
					      ptcb_desc, &stage_desc, &stage_bd);
		if (!after)
			goto drop;
		memcpy(pdesc, &stage_desc, sizeof(*pdesc));
		if (ptx_bd_desc)
			memcpy(ptx_bd_desc, &stage_bd, sizeof(*ptx_bd_desc));
	} else {
		before = rtlpriv->cfg->ops->get_desc(hw, entry, true,
						     HW_DESC_TXBUFF_ADDR);
		if (ptcb_desc->cmd_or_init)
			rtlpriv->cfg->ops->fill_tx_cmddesc(hw, (u8 *)pdesc, skb);
		else
			rtlpriv->cfg->ops->fill_tx_desc(hw, hdr, (u8 *)pdesc,
				(u8 *)ptx_bd_desc, info, sta, skb, hw_queue, ptcb_desc);
		/* A descriptor the chip layer did not fill is never published. */
		after = rtlpriv->cfg->ops->get_desc(hw, entry, true, HW_DESC_TXBUFF_ADDR);
		if (!after || after == before)
			goto drop;
	}
	if (hw_queue == BEACON_QUEUE) {
		/* The skb keeps its own mapping (unmapped when it is retired); the chip is
		 * pointed at the one fixed coherent copy when there is one. */
		rtlpci->bcn_cur_dma = after;
		if (rtlpci->bcn_bounce && skb->len <= BCN_BOUNCE_SIZE) {
			u32 bounce = (u32)rtlpci->bcn_bounce_dma;

			memcpy(rtlpci->bcn_bounce, skb->data, skb->len);
			rtlpriv->cfg->ops->set_desc(hw, entry, true, HW_DESC_TXBUFF_ADDR,
						    (u8 *)&bounce);
		}
	}

	TX_NS(tx_t, 3);
	__skb_queue_tail(&ring->queue, skb);

	if (tx_wbflush)
		mb();
	else
		dma_wmb();
	if (rtlpriv->use_new_trx_flow) {
		rtlpriv->cfg->ops->set_desc(hw, entry, true,
					    HW_DESC_OWN, &hw_queue);
	} else {
		rtlpriv->cfg->ops->set_desc(hw, (u8 *)pdesc, true,
					    HW_DESC_OWN, &temp_one);
	}

	if ((ring->entries - skb_queue_len(&ring->queue)) < 2 &&
	    hw_queue != BEACON_QUEUE) {
		rtl_dbg(rtlpriv, COMP_ERR, DBG_LOUD,
			"less desc left, stop skb_queue@%d, ring->idx = %d, idx = %d, skb_queue_len = 0x%x\n",
			 hw_queue, ring->idx, idx,
			 skb_queue_len(&ring->queue));

		ieee80211_stop_queue(hw, skb_get_queue_mapping(skb));
	}

	if (hw_queue != BEACON_QUEUE) {
		TX_NS(tx_t, 4);
		tx_ns_account(tx_t);
	}
	spin_unlock_irqrestore(&rtlpriv->locks.irq_th_lock, flags);

	rtlpriv->cfg->ops->tx_polling(hw, hw_queue);

	return 0;

drop:
	spin_unlock_irqrestore(&rtlpriv->locks.irq_th_lock, flags);
	if (ptcb_desc->premapped)
		dma_unmap_single(&rtlpci->pdev->dev, ptcb_desc->dma, skb->len,
				 DMA_TO_DEVICE);
	/* adapter_tx consumes the packet even when the ring is full -- and SAYS so: a
	 * command packet the chip never took must not be reported as sent (Codex, 2026-09-28). */
	ieee80211_free_txskb(hw, skb);
	return -ENOBUFS;
}

static int rtl_pci_tx(struct ieee80211_hw *hw, struct ieee80211_sta *sta,
		     struct sk_buff *skb, struct rtl_tcb_desc *ptcb_desc)
{
	return rtl_pci_tx_timed(hw, sta, skb, ptcb_desc, false);
}

static void rtl_pci_flush(struct ieee80211_hw *hw, u32 queues, bool drop)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci_priv *pcipriv = rtl_pcipriv(hw);
	struct rtl_hal *rtlhal = rtl_hal(rtl_priv(hw));
	struct rtl_mac *mac = rtl_mac(rtl_priv(hw));
	u16 i = 0;
	int queue_id;
	struct rtl8192_tx_ring *ring;

	if (mac->skip_scan)
		return;

	for (queue_id = RTL_PCI_MAX_TX_QUEUE_COUNT - 1; queue_id >= 0;) {
		u32 queue_len;

		if (((queues >> queue_id) & 0x1) == 0) {
			queue_id--;
			continue;
		}
		ring = &pcipriv->dev.tx_ring[queue_id];
		queue_len = skb_queue_len(&ring->queue);
		if (queue_len == 0 || queue_id == BEACON_QUEUE ||
		    queue_id == TXCMD_QUEUE) {
			queue_id--;
			continue;
		} else {
			msleep(20);
			i++;
		}

		/* we just wait 1s for all queues */
		if (rtlpriv->psc.rfpwr_state == ERFOFF ||
		    is_hal_stop(rtlhal) || i >= 200)
			return;
	}
}

static void rtl_pci_deinit(struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));

	synchronize_irq(rtlpci->pdev->irq);
	tasklet_kill(&rtlpci->rx_tasklet);
	cancel_work_sync(&rtlpci->rxw_work);
	skb_queue_purge(&rtlpci->rx_inject);
	tasklet_kill(&rtlpriv->works.irq_tasklet);
	tasklet_kill(&rtlpriv->works.tx_tasklet);
	tasklet_kill(&rtlpriv->works.irq_prepare_bcn_tasklet);
	cancel_work_sync(&rtlpriv->works.lps_change_work);

	/* only once nothing can run on them */
	_rtl_pci_deinit_trx_ring(hw);
}

static int rtl_pci_init(struct ieee80211_hw *hw, struct pci_dev *pdev)
{
	int err;

	_rtl_pci_init_struct(hw, pdev);

	err = _rtl_pci_init_trx_ring(hw);
	if (err) {
		pr_err("tx ring initialization failed\n");
		return err;
	}

	return 0;
}

static int rtl_pci_start(struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_hal *rtlhal = rtl_hal(rtl_priv(hw));
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl_ps_ctl *ppsc = rtl_psc(rtl_priv(hw));
	struct rtl_mac *rtlmac = rtl_mac(rtl_priv(hw));
	struct rtl_btc_ops *btc_ops = rtlpriv->btcoexist.btc_ops;

	int err;

	/* no RX pass between the ring reset and hw_init's index clear */
	tasklet_disable(&rtlpci->rx_tasklet);
	/* The receive buffers exist while the interface is up. A failed hw_init keeps them: the
	 * chip may be part way up, so only a stop's power-off may free them. */
	err = _rtl_pci_rx_arm(hw);
	if (err) {
		tasklet_enable(&rtlpci->rx_tasklet);
		return err;
	}
	rtl_pci_reset_trx_ring(hw);

	rtlpci->driver_is_goingto_unload = false;
	if (rtlpriv->cfg->ops->get_btc_status &&
	    rtlpriv->cfg->ops->get_btc_status()) {
		rtlpriv->btcoexist.btc_info.ap_num = 36;
		btc_ops->btc_init_variables(rtlpriv);
		btc_ops->btc_init_hal_vars(rtlpriv);
	} else if (btc_ops) {
		btc_ops->btc_init_variables_wifi_only(rtlpriv);
	}

	err = rtlpriv->cfg->ops->hw_init(hw);
	tasklet_enable(&rtlpci->rx_tasklet);
	if (err) {
		rtl_dbg(rtlpriv, COMP_INIT, DBG_DMESG,
			"Failed to config hardware!\n");
		kfree(rtlpriv->btcoexist.btc_context);
		kfree(rtlpriv->btcoexist.wifi_only_context);
		return err;
	}
	rtlpriv->cfg->ops->set_hw_reg(hw, HW_VAR_RETRY_LIMIT,
			&rtlmac->retry_long);

	rtlpriv->cfg->ops->enable_interrupt(hw);
	rtl_dbg(rtlpriv, COMP_INIT, DBG_LOUD, "enable_interrupt OK\n");

	rtl_init_rx_config(hw);

	/*should be after adapter start and interrupt enable. */
	set_hal_start(rtlhal);

	RT_CLEAR_PS_LEVEL(ppsc, RT_RF_OFF_LEVL_HALT_NIC);

	rtlpci->up_first_time = false;

	rtl_dbg(rtlpriv, COMP_INIT, DBG_DMESG, "%s OK\n", __func__);
	return 0;
}

static void rtl_pci_stop(struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl_ps_ctl *ppsc = rtl_psc(rtl_priv(hw));
	struct rtl_hal *rtlhal = rtl_hal(rtl_priv(hw));
	unsigned long flags;
	u8 rf_timeout = 0;

	if (rtlpriv->cfg->ops->get_btc_status())
		rtlpriv->btcoexist.btc_ops->btc_halt_notify(rtlpriv);

	if (rtlpriv->btcoexist.btc_ops)
		rtlpriv->btcoexist.btc_ops->btc_deinit_variables(rtlpriv);

	/*should be before disable interrupt&adapter
	 *and will do it immediately.
	 */
	set_hal_stop(rtlhal);

	rtlpci->driver_is_goingto_unload = true;
	rtlpriv->cfg->ops->disable_interrupt(hw);
	tasklet_kill(&rtlpci->rx_tasklet);
	tasklet_kill(&rtlpriv->works.tx_tasklet);
	_rtl_pci_rx_unmask(hw);
	cancel_work_sync(&rtlpriv->works.lps_change_work);

	spin_lock_irqsave(&rtlpriv->locks.rf_ps_lock, flags);
	while (ppsc->rfchange_inprogress) {
		spin_unlock_irqrestore(&rtlpriv->locks.rf_ps_lock, flags);
		if (rf_timeout > 100) {
			spin_lock_irqsave(&rtlpriv->locks.rf_ps_lock, flags);
			break;
		}
		mdelay(1);
		rf_timeout++;
		spin_lock_irqsave(&rtlpriv->locks.rf_ps_lock, flags);
	}
	ppsc->rfchange_inprogress = true;
	spin_unlock_irqrestore(&rtlpriv->locks.rf_ps_lock, flags);

	rtlpriv->cfg->ops->hw_disable(hw);
	/* the chip's DMA is off: only now may its receive buffers go, with no RX pass or worker meanwhile */
	tasklet_disable(&rtlpci->rx_tasklet);
	cancel_work_sync(&rtlpci->rxw_work);
	_rtl_pci_rx_release(hw, RTL_PCI_RX_MPDU_QUEUE);
	tasklet_enable(&rtlpci->rx_tasklet);
	/* some things are not needed if firmware not available */
	if (!rtlpriv->max_fw_size)
		return;
	rtlpriv->cfg->ops->led_control(hw, LED_CTL_POWER_OFF);

	spin_lock_irqsave(&rtlpriv->locks.rf_ps_lock, flags);
	ppsc->rfchange_inprogress = false;
	spin_unlock_irqrestore(&rtlpriv->locks.rf_ps_lock, flags);

	rtl_pci_enable_aspm(hw);
}

static bool _rtl_pci_find_adapter(struct pci_dev *pdev,
				  struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci_priv *pcipriv = rtl_pcipriv(hw);
	struct rtl_hal *rtlhal = rtl_hal(rtl_priv(hw));
	struct pci_dev *bridge_pdev = pdev->bus->self;
	u16 venderid;
	u16 deviceid;
	u8 revisionid;
	u16 irqline;
	u8 tmp;

	pcipriv->ndis_adapter.pcibridge_vendor = PCI_BRIDGE_VENDOR_UNKNOWN;
	venderid = pdev->vendor;
	deviceid = pdev->device;
	pci_read_config_byte(pdev, 0x8, &revisionid);
	pci_read_config_word(pdev, 0x3C, &irqline);

	/* PCI ID 0x10ec:0x8192 occurs for both RTL8192E, which uses
	 * r8192e_pci, and RTL8192SE, which uses this driver. If the
	 * revision ID is RTL_PCI_REVISION_ID_8192PCIE (0x01), then
	 * the correct driver is r8192e_pci, thus this routine should
	 * return false.
	 */
	if (deviceid == RTL_PCI_8192SE_DID &&
	    revisionid == RTL_PCI_REVISION_ID_8192PCIE)
		return false;

	if (deviceid == RTL_PCI_8192_DID ||
	    deviceid == RTL_PCI_0044_DID ||
	    deviceid == RTL_PCI_0047_DID ||
	    deviceid == RTL_PCI_8192SE_DID ||
	    deviceid == RTL_PCI_8174_DID ||
	    deviceid == RTL_PCI_8173_DID ||
	    deviceid == RTL_PCI_8172_DID ||
	    deviceid == RTL_PCI_8171_DID) {
		switch (revisionid) {
		case RTL_PCI_REVISION_ID_8192PCIE:
			rtl_dbg(rtlpriv, COMP_INIT, DBG_DMESG,
				"8192 PCI-E is found - vid/did=%x/%x\n",
				venderid, deviceid);
			rtlhal->hw_type = HARDWARE_TYPE_RTL8192E;
			return false;
		case RTL_PCI_REVISION_ID_8192SE:
			rtl_dbg(rtlpriv, COMP_INIT, DBG_DMESG,
				"8192SE is found - vid/did=%x/%x\n",
				venderid, deviceid);
			rtlhal->hw_type = HARDWARE_TYPE_RTL8192SE;
			break;
		default:
			rtl_dbg(rtlpriv, COMP_ERR, DBG_WARNING,
				"Err: Unknown device - vid/did=%x/%x\n",
				venderid, deviceid);
			rtlhal->hw_type = HARDWARE_TYPE_RTL8192SE;
			break;
		}
	} else if (deviceid == RTL_PCI_8723AE_DID) {
		rtlhal->hw_type = HARDWARE_TYPE_RTL8723AE;
		rtl_dbg(rtlpriv, COMP_INIT, DBG_DMESG,
			"8723AE PCI-E is found - vid/did=%x/%x\n",
			venderid, deviceid);
	} else if (deviceid == RTL_PCI_8192CET_DID ||
		   deviceid == RTL_PCI_8192CE_DID ||
		   deviceid == RTL_PCI_8191CE_DID ||
		   deviceid == RTL_PCI_8188CE_DID) {
		rtlhal->hw_type = HARDWARE_TYPE_RTL8192CE;
		rtl_dbg(rtlpriv, COMP_INIT, DBG_DMESG,
			"8192C PCI-E is found - vid/did=%x/%x\n",
			venderid, deviceid);
	} else if (deviceid == RTL_PCI_8192DE_DID ||
		   deviceid == RTL_PCI_8192DE_DID2) {
		rtlhal->hw_type = HARDWARE_TYPE_RTL8192DE;
		rtl_dbg(rtlpriv, COMP_INIT, DBG_DMESG,
			"8192D PCI-E is found - vid/did=%x/%x\n",
			venderid, deviceid);
	} else if (deviceid == RTL_PCI_8188EE_DID) {
		rtlhal->hw_type = HARDWARE_TYPE_RTL8188EE;
		rtl_dbg(rtlpriv, COMP_INIT, DBG_LOUD,
			"Find adapter, Hardware type is 8188EE\n");
	} else if (deviceid == RTL_PCI_8723BE_DID) {
		rtlhal->hw_type = HARDWARE_TYPE_RTL8723BE;
		rtl_dbg(rtlpriv, COMP_INIT, DBG_LOUD,
			"Find adapter, Hardware type is 8723BE\n");
	} else if (deviceid == RTL_PCI_8192EE_DID) {
		rtlhal->hw_type = HARDWARE_TYPE_RTL8192EE;
		rtl_dbg(rtlpriv, COMP_INIT, DBG_LOUD,
			"Find adapter, Hardware type is 8192EE\n");
	} else if (deviceid == RTL_PCI_8821AE_DID) {
		rtlhal->hw_type = HARDWARE_TYPE_RTL8821AE;
		rtl_dbg(rtlpriv, COMP_INIT, DBG_LOUD,
			"Find adapter, Hardware type is 8821AE\n");
	} else if (deviceid == RTL_PCI_8812AE_DID) {
		rtlhal->hw_type = HARDWARE_TYPE_RTL8812AE;
		rtl_dbg(rtlpriv, COMP_INIT, DBG_LOUD,
			"Find adapter, Hardware type is 8812AE\n");
	} else if (deviceid == RTL_PCI_8822BE_DID) {
		rtlhal->hw_type = HARDWARE_TYPE_RTL8822BE;
		rtlhal->bandset = BAND_ON_BOTH;
		rtl_dbg(rtlpriv, COMP_INIT, DBG_LOUD,
			"Find adapter, Hardware type is 8822BE\n");
	} else {
		rtl_dbg(rtlpriv, COMP_ERR, DBG_WARNING,
			"Err: Unknown device - vid/did=%x/%x\n",
			 venderid, deviceid);

		rtlhal->hw_type = RTL_DEFAULT_HARDWARE_TYPE;
	}

	if (rtlhal->hw_type == HARDWARE_TYPE_RTL8192DE) {
		if (revisionid == 0 || revisionid == 1) {
			if (revisionid == 0) {
				rtl_dbg(rtlpriv, COMP_INIT, DBG_LOUD,
					"Find 92DE MAC0\n");
				rtlhal->interfaceindex = 0;
			} else if (revisionid == 1) {
				rtl_dbg(rtlpriv, COMP_INIT, DBG_LOUD,
					"Find 92DE MAC1\n");
				rtlhal->interfaceindex = 1;
			}
		} else {
			rtl_dbg(rtlpriv, COMP_INIT, DBG_LOUD,
				"Unknown device - VendorID/DeviceID=%x/%x, Revision=%x\n",
				 venderid, deviceid, revisionid);
			rtlhal->interfaceindex = 0;
		}
	}

	switch (rtlhal->hw_type) {
	case HARDWARE_TYPE_RTL8192EE:
	case HARDWARE_TYPE_RTL8822BE:
		/* use new trx flow */
		rtlpriv->use_new_trx_flow = true;
		break;

	default:
		rtlpriv->use_new_trx_flow = false;
		break;
	}

	/*find bus info */
	pcipriv->ndis_adapter.busnumber = pdev->bus->number;
	pcipriv->ndis_adapter.devnumber = PCI_SLOT(pdev->devfn);
	pcipriv->ndis_adapter.funcnumber = PCI_FUNC(pdev->devfn);

	/*find bridge info */
	pcipriv->ndis_adapter.pcibridge_vendor = PCI_BRIDGE_VENDOR_UNKNOWN;
	/* some ARM have no bridge_pdev and will crash here
	 * so we should check if bridge_pdev is NULL
	 */
	if (bridge_pdev) {
		/*find bridge info if available */
		for (tmp = 0; tmp < PCI_BRIDGE_VENDOR_MAX; tmp++) {
			if (bridge_pdev->vendor == pcibridge_vendors[tmp]) {
				pcipriv->ndis_adapter.pcibridge_vendor = tmp;
				rtl_dbg(rtlpriv, COMP_INIT, DBG_DMESG,
					"Pci Bridge Vendor is found index: %d\n",
					tmp);
				break;
			}
		}
	}

	if (pcipriv->ndis_adapter.pcibridge_vendor !=
		PCI_BRIDGE_VENDOR_UNKNOWN) {
		pcipriv->ndis_adapter.pcibridge_busnum =
		    bridge_pdev->bus->number;
		pcipriv->ndis_adapter.pcibridge_devnum =
		    PCI_SLOT(bridge_pdev->devfn);
		pcipriv->ndis_adapter.pcibridge_funcnum =
		    PCI_FUNC(bridge_pdev->devfn);

		if (pcipriv->ndis_adapter.pcibridge_vendor ==
		    PCI_BRIDGE_VENDOR_AMD) {
			pcipriv->ndis_adapter.amd_l1_patch =
			    rtl_pci_get_amd_l1_patch(hw);
		}
	}

	rtl_dbg(rtlpriv, COMP_INIT, DBG_DMESG,
		"pcidev busnumber:devnumber:funcnumber:vendor:link_ctl %d:%d:%d:%x:%x\n",
		pcipriv->ndis_adapter.busnumber,
		pcipriv->ndis_adapter.devnumber,
		pcipriv->ndis_adapter.funcnumber,
		pdev->vendor, pcipriv->ndis_adapter.linkctrl_reg);

	rtl_dbg(rtlpriv, COMP_INIT, DBG_DMESG,
		"pci_bridge busnumber:devnumber:funcnumber:vendor:amd %d:%d:%d:%x:%x\n",
		pcipriv->ndis_adapter.pcibridge_busnum,
		pcipriv->ndis_adapter.pcibridge_devnum,
		pcipriv->ndis_adapter.pcibridge_funcnum,
		pcibridge_vendors[pcipriv->ndis_adapter.pcibridge_vendor],
		pcipriv->ndis_adapter.amd_l1_patch);

	rtl_pci_parse_configuration(pdev, hw);

	return true;
}

static int rtl_pci_intr_mode_msi(struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci_priv *pcipriv = rtl_pcipriv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(pcipriv);
	int ret;

	ret = pci_enable_msi(rtlpci->pdev);
	if (ret < 0)
		return ret;

	ret = request_irq(rtlpci->pdev->irq, &_rtl_pci_interrupt,
			  IRQF_SHARED, KBUILD_MODNAME, hw);
	if (ret < 0) {
		pci_disable_msi(rtlpci->pdev);
		return ret;
	}

	rtlpci->using_msi = true;

	rtl_dbg(rtlpriv, COMP_INIT | COMP_INTR, DBG_DMESG,
		"MSI Interrupt Mode!\n");
	return 0;
}

static int rtl_pci_intr_mode_legacy(struct ieee80211_hw *hw)
{
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci_priv *pcipriv = rtl_pcipriv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(pcipriv);
	int ret;

	ret = request_irq(rtlpci->pdev->irq, &_rtl_pci_interrupt,
			  IRQF_SHARED, KBUILD_MODNAME, hw);
	if (ret < 0)
		return ret;

	rtlpci->using_msi = false;
	rtl_dbg(rtlpriv, COMP_INIT | COMP_INTR, DBG_DMESG,
		"Pin-based Interrupt Mode!\n");
	return 0;
}

static int rtl_pci_intr_mode_decide(struct ieee80211_hw *hw)
{
	struct rtl_pci_priv *pcipriv = rtl_pcipriv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(pcipriv);
	int ret;

	if (rtlpci->msi_support) {
		ret = rtl_pci_intr_mode_msi(hw);
		if (ret < 0)
			ret = rtl_pci_intr_mode_legacy(hw);
	} else {
		ret = rtl_pci_intr_mode_legacy(hw);
	}
	return ret;
}

static void platform_enable_dma64(struct pci_dev *pdev, bool dma64)
{
	u8	value;

	pci_read_config_byte(pdev, 0x719, &value);

	/* 0x719 Bit5 is DMA64 bit fetch. */
	if (dma64)
		value |= BIT(5);
	else
		value &= ~BIT(5);

	pci_write_config_byte(pdev, 0x719, value);
}

int rtl_pci_probe(struct pci_dev *pdev,
		  const struct pci_device_id *id)
{
	struct ieee80211_hw *hw = NULL;

	struct rtl_priv *rtlpriv = NULL;
	struct rtl_pci_priv *pcipriv = NULL;
	struct rtl_pci *rtlpci;
	unsigned long pmem_start, pmem_len, pmem_flags;
	int err;

	err = pci_enable_device(pdev);
	if (err) {
		WARN_ONCE(true, "%s : Cannot enable new PCI device\n",
			  pci_name(pdev));
		return err;
	}

	if (((struct rtl_hal_cfg *)id->driver_data)->mod_params->dma64 &&
	    !dma_set_mask(&pdev->dev, DMA_BIT_MASK(64))) {
		if (dma_set_coherent_mask(&pdev->dev, DMA_BIT_MASK(64))) {
			WARN_ONCE(true,
				  "Unable to obtain 64bit DMA for consistent allocations\n");
			err = -ENOMEM;
			goto fail1;
		}

		platform_enable_dma64(pdev, true);
	} else if (!dma_set_mask(&pdev->dev, DMA_BIT_MASK(32))) {
		if (dma_set_coherent_mask(&pdev->dev, DMA_BIT_MASK(32))) {
			WARN_ONCE(true,
				  "rtlwifi: Unable to obtain 32bit DMA for consistent allocations\n");
			err = -ENOMEM;
			goto fail1;
		}

		platform_enable_dma64(pdev, false);
	}

	pci_set_master(pdev);

	hw = ieee80211_alloc_hw(sizeof(struct rtl_pci_priv) +
				sizeof(struct rtl_priv), &rtl_ops);
	if (!hw) {
		WARN_ONCE(true,
			  "%s : ieee80211 alloc failed\n", pci_name(pdev));
		err = -ENOMEM;
		goto fail1;
	}

	SET_IEEE80211_DEV(hw, &pdev->dev);
	pci_set_drvdata(pdev, hw);

	rtlpriv = hw->priv;
	rtlpriv->hw = hw;
	pcipriv = (void *)rtlpriv->priv;
	pcipriv->dev.pdev = pdev;
	init_completion(&rtlpriv->firmware_loading_complete);
	/*proximity init here*/
	rtlpriv->proximity.proxim_on = false;

	pcipriv = (void *)rtlpriv->priv;
	pcipriv->dev.pdev = pdev;

	/* init cfg & intf_ops */
	rtlpriv->rtlhal.interface = INTF_PCI;
	rtlpriv->cfg = (struct rtl_hal_cfg *)(id->driver_data);
	rtlpriv->intf_ops = &rtl_pci_ops;
	rtl_efuse_ops_init(hw);

	/* MEM map */
	err = pci_request_regions(pdev, KBUILD_MODNAME);
	if (err) {
		WARN_ONCE(true, "rtlwifi: Can't obtain PCI resources\n");
		goto fail1;
	}

	pmem_start = pci_resource_start(pdev, rtlpriv->cfg->bar_id);
	pmem_len = pci_resource_len(pdev, rtlpriv->cfg->bar_id);
	pmem_flags = pci_resource_flags(pdev, rtlpriv->cfg->bar_id);

	/*shared mem start */
	rtlpriv->io.pci_mem_start =
			(unsigned long)pci_iomap(pdev,
			rtlpriv->cfg->bar_id, pmem_len);
	if (rtlpriv->io.pci_mem_start == 0) {
		WARN_ONCE(true, "rtlwifi: Can't map PCI mem\n");
		err = -ENOMEM;
		goto fail2;
	}

	rtl_dbg(rtlpriv, COMP_INIT, DBG_DMESG,
		"mem mapped space: start: 0x%08lx len:%08lx flags:%08lx, after map:0x%08lx\n",
		pmem_start, pmem_len, pmem_flags,
		rtlpriv->io.pci_mem_start);

	/* Disable Clk Request */
	pci_write_config_byte(pdev, 0x81, 0);
	/* leave D3 mode */
	pci_write_config_byte(pdev, 0x44, 0);
	pci_write_config_byte(pdev, 0x04, 0x06);
	pci_write_config_byte(pdev, 0x04, 0x07);

	/* find adapter */
	if (!_rtl_pci_find_adapter(pdev, hw)) {
		err = -ENODEV;
		goto fail2;
	}

	/* Init IO handler */
	_rtl_pci_io_handler_init(&pdev->dev, hw);

	/*like read eeprom and so on */
	rtlpriv->cfg->ops->read_eeprom_info(hw);

	if (rtlpriv->cfg->ops->init_sw_vars(hw)) {
		pr_err("Can't init_sw_vars\n");
		err = -ENODEV;
		goto fail2;
	}
	rtl_init_sw_leds(hw);

	/*aspm */
	rtl_pci_init_aspm(hw);

	/* Init mac80211 sw */
	err = rtl_init_core(hw);
	if (err) {
		pr_err("Can't allocate sw for mac80211\n");
		goto fail3;
	}

	/* Init PCI sw */
	err = rtl_pci_init(hw, pdev);
	if (err) {
		pr_err("Failed to init PCI\n");
		goto fail4;
	}

	err = ieee80211_register_hw(hw);
	if (err) {
		pr_err("Can't register mac80211 hw.\n");
		err = -ENODEV;
		goto fail5;
	}
	rtlpriv->mac80211.mac80211_registered = 1;

	/* add for debug */
	rtl_debug_add_one(hw);

	/*init rfkill */
	rtl_init_rfkill(hw);	/* Init PCI sw */

	rtlpci = rtl_pcidev(pcipriv);
	err = rtl_pci_intr_mode_decide(hw);
	if (err) {
		rtl_dbg(rtlpriv, COMP_INIT, DBG_DMESG,
			"%s: failed to register IRQ handler\n",
			wiphy_name(hw->wiphy));
		goto fail6;
	}
	rtlpci->irq_alloc = 1;

	set_bit(RTL_STATUS_INTERFACE_START, &rtlpriv->status);
#if IS_ENABLED(CONFIG_MAC80211_DEBUGFS) || IS_ENABLED(CONFIG_RTLWIFI_DEBUG)
	{
		/* The product build has no mac80211 debugfs, so the wiphy dir is NULL and
		 * this file never appeared (2026-09-28); rtlwifi's own dir is there. */
		struct dentry *dir = NULL;
#ifdef CONFIG_MAC80211_DEBUGFS
		dir = hw->wiphy->debugfsdir;
#endif
#ifdef CONFIG_RTLWIFI_DEBUG
		if (IS_ERR_OR_NULL(dir))
			dir = rtlpriv->dbg.debugfs_dir;
#endif
		if (IS_ERR_OR_NULL(dir) ||
		    IS_ERR_OR_NULL(debugfs_create_file("rtlwifi_tx_queues", 0400, dir, hw,
						       &rtl_pci_tx_queues_fops)))
			pr_warn("rtlwifi: TX queue diagnostics unavailable\n");
	}
#endif
	return 0;

fail6:
	rtl_deinit_rfkill(hw);
	rtl_debug_remove_one(hw);
	ieee80211_unregister_hw(hw);
fail5:
	rtl_pci_deinit(hw);
fail4:
	rtl_deinit_core(hw);
fail3:
	wait_for_completion(&rtlpriv->firmware_loading_complete);
	rtlpriv->cfg->ops->deinit_sw_vars(hw);

fail2:
	if (rtlpriv->io.pci_mem_start != 0)
		pci_iounmap(pdev, (void __iomem *)rtlpriv->io.pci_mem_start);

	pci_release_regions(pdev);

fail1:
	if (hw)
		ieee80211_free_hw(hw);
	pci_disable_device(pdev);

	return err;
}
EXPORT_SYMBOL(rtl_pci_probe);

void rtl_pci_disconnect(struct pci_dev *pdev)
{
	struct ieee80211_hw *hw = pci_get_drvdata(pdev);
	struct rtl_pci_priv *pcipriv = rtl_pcipriv(hw);
	struct rtl_priv *rtlpriv = rtl_priv(hw);
	struct rtl_pci *rtlpci = rtl_pcidev(pcipriv);
	struct rtl_mac *rtlmac = rtl_mac(rtlpriv);

	/* just in case driver is removed before firmware callback */
	wait_for_completion(&rtlpriv->firmware_loading_complete);
	clear_bit(RTL_STATUS_INTERFACE_START, &rtlpriv->status);

	/* remove form debug */
	rtl_debug_remove_one(hw);

	/*ieee80211_unregister_hw will call ops_stop */
	if (rtlmac->mac80211_registered == 1) {
		ieee80211_unregister_hw(hw);
		rtlmac->mac80211_registered = 0;
	} else {
		rtl_deinit_deferred_work(hw, false);
		rtlpriv->intf_ops->adapter_stop(hw);
	}
	rtlpriv->cfg->ops->disable_interrupt(hw);

	/*deinit rfkill */
	rtl_deinit_rfkill(hw);

	rtl_pci_deinit(hw);
	rtl_deinit_core(hw);
	rtlpriv->cfg->ops->deinit_sw_vars(hw);

	if (rtlpci->irq_alloc) {
		free_irq(rtlpci->pdev->irq, hw);
		rtlpci->irq_alloc = 0;
	}

	if (rtlpci->using_msi)
		pci_disable_msi(rtlpci->pdev);

	if (rtlpriv->io.pci_mem_start != 0) {
		pci_iounmap(pdev, (void __iomem *)rtlpriv->io.pci_mem_start);
		pci_release_regions(pdev);
	}

	pci_disable_device(pdev);

	rtl_pci_disable_aspm(hw);

	pci_set_drvdata(pdev, NULL);

	ieee80211_free_hw(hw);
}
EXPORT_SYMBOL(rtl_pci_disconnect);

/* Reboot: the card stops raising interrupts and loses bus mastering before the restart, as stock stops its WiFi
 * hardware first; a panic skips this and the platform's reset line covers it. */
void rtl_pci_shutdown(struct pci_dev *pdev)
{
	struct ieee80211_hw *hw = pci_get_drvdata(pdev);

	if (hw)
		rtl_priv(hw)->cfg->ops->disable_interrupt(hw);
	pci_clear_master(pdev);
}
EXPORT_SYMBOL(rtl_pci_shutdown);

#ifdef CONFIG_PM_SLEEP
/***************************************
 * kernel pci power state define:
 * PCI_D0         ((pci_power_t __force) 0)
 * PCI_D1         ((pci_power_t __force) 1)
 * PCI_D2         ((pci_power_t __force) 2)
 * PCI_D3hot      ((pci_power_t __force) 3)
 * PCI_D3cold     ((pci_power_t __force) 4)
 * PCI_UNKNOWN    ((pci_power_t __force) 5)

 * This function is called when system
 * goes into suspend state mac80211 will
 * call rtl_mac_stop() from the mac80211
 * suspend function first, So there is
 * no need to call hw_disable here.
 ****************************************/
int rtl_pci_suspend(struct device *dev)
{
	struct ieee80211_hw *hw = dev_get_drvdata(dev);
	struct rtl_priv *rtlpriv = rtl_priv(hw);

	rtlpriv->cfg->ops->hw_suspend(hw);
	rtl_deinit_rfkill(hw);

	return 0;
}
EXPORT_SYMBOL(rtl_pci_suspend);

int rtl_pci_resume(struct device *dev)
{
	struct ieee80211_hw *hw = dev_get_drvdata(dev);
	struct rtl_priv *rtlpriv = rtl_priv(hw);

	rtlpriv->cfg->ops->hw_resume(hw);
	rtl_init_rfkill(hw);
	return 0;
}
EXPORT_SYMBOL(rtl_pci_resume);
#endif /* CONFIG_PM_SLEEP */

/* ethtool -g: rx = the window now, rx max = its cap; tx = the BE ring, fixed. */
static void rtl_pci_rx_ring_get(struct ieee80211_hw *hw, u32 *tx, u32 *tx_max, u32 *rx, u32 *rx_max)
{
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	const struct rtl8192_rx_ring *ring = &rtlpci->rx_ring[RTL_PCI_RX_MPDU_QUEUE];

	*tx = *tx_max = rtlpci->txringcount[BE_QUEUE];
	*rx = READ_ONCE(ring->rw.armed);
	*rx_max = ring->rw.w.cap;
}

/* ethtool -G rx N pins the window at N rounded up to a group, floor..cap, while the interface stays up. */
static int rtl_pci_rx_ring_pin(struct ieee80211_hw *hw, u32 tx, u32 rx)
{
	struct rtl_pci *rtlpci = rtl_pcidev(rtl_pcipriv(hw));
	struct rtl8192_rx_ring *ring = &rtlpci->rx_ring[RTL_PCI_RX_MPDU_QUEUE];

	if (!ring->armed)
		return -EBUSY;
	if (tx != rtlpci->txringcount[BE_QUEUE] || rx < ring->rw.w.floor || rx > ring->rw.w.cap)
		return -EINVAL;
	tasklet_disable(&rtlpci->rx_tasklet);	/* the window's tick runs in it */
	eth_rx_window_ring_pin(&ring->rw, rx);
	tasklet_enable(&rtlpci->rx_tasklet);
	schedule_work(&rtlpci->rxw_work);
	tasklet_schedule(&rtlpci->rx_tasklet);
	return 0;
}

static void rtl_pci_rx_ring_stats(struct ieee80211_hw *hw, u64 *data)
{
	eth_rx_window_ring_stats(&rtl_pcidev(rtl_pcipriv(hw))->rx_ring[RTL_PCI_RX_MPDU_QUEUE].rw, data);
}

const struct rtl_intf_ops rtl_pci_ops = {
	.adapter_start = rtl_pci_start,
	.adapter_stop = rtl_pci_stop,
	.adapter_tx = rtl_pci_tx,
	.flush = rtl_pci_flush,
	.reset_trx_ring = rtl_pci_reset_trx_ring,
	.waitq_insert = rtl_pci_tx_chk_waitq_insert,

	.disable_aspm = rtl_pci_disable_aspm,
	.enable_aspm = rtl_pci_enable_aspm,

	.rx_ring_get = rtl_pci_rx_ring_get,
	.rx_ring_pin = rtl_pci_rx_ring_pin,
	.rx_ring_stats = rtl_pci_rx_ring_stats,
};
