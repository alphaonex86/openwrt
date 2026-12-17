// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: FAMILY -- the Luna GPON MAC shell: registers, DMA, interrupts and board glue for EVERY Luna
 * die. */

#include "luna_gpon_priv.h"

/* The GPON/protocol log: a ring read at /proc/gpon_log, never printk (operator,
 * 2026-10-07: dmesg is for the device itself). Protocol events run in the FSM
 * timer, where a console line cost the production OLT's Password deadline.
 * Lines keep the dmesg spelling, so a reader only changes its source. */
#define LUNA_LOG_BYTES	(32 * 1024)
static char luna_log_buf[LUNA_LOG_BYTES];
static unsigned int luna_log_head;
static DEFINE_SPINLOCK(luna_log_lock);

__printf(1, 2) void luna_log_raw(const char *fmt, ...)
{
	u64 ns = local_clock();
	u32 us = do_div(ns, NSEC_PER_SEC) / NSEC_PER_USEC;
	unsigned long flags;
	char line[320];
	va_list ap;
	int n, i;

	n = scnprintf(line, sizeof(line), "[%5llu.%06u] ", ns, us);
	va_start(ap, fmt);
	n += vscnprintf(line + n, sizeof(line) - n, fmt, ap);
	va_end(ap);
	spin_lock_irqsave(&luna_log_lock, flags);
	for (i = 0; i < n; i++)
		luna_log_buf[luna_log_head++ % LUNA_LOG_BYTES] = line[i];
	spin_unlock_irqrestore(&luna_log_lock, flags);
}

#define GPON_UNSUP_LOG		luna_log_raw

/* Anything this driver receives and cannot place leaves through ONE spelling. */
#define GPON_UNSUP_SUBSYS	"luna-gpon"
#include "gpon_unsup.h"		/* shared: the UNSUP report + its rate limit */

static int luna_log_show(struct seq_file *s, void *v)
{
	char *snap = kvmalloc(LUNA_LOG_BYTES, GFP_KERNEL);
	unsigned int head, len, i, start = 0;
	unsigned long flags;

	if (!snap)
		return -ENOMEM;
	spin_lock_irqsave(&luna_log_lock, flags);
	head = luna_log_head;
	len = min_t(unsigned int, head, LUNA_LOG_BYTES);
	for (i = 0; i < len; i++)
		snap[i] = luna_log_buf[(head - len + i) % LUNA_LOG_BYTES];
	spin_unlock_irqrestore(&luna_log_lock, flags);
	if (head > LUNA_LOG_BYTES)	/* the oldest line was overwritten in part */
		while (start < len && snap[start++] != '\n')
			;
	seq_write(s, snap + start, len - start);
	kvfree(snap);
	return 0;
}

#define GPON_PHYS_BASE	0x1b700000u

#define   GPON_BOH_LEN		12		/* stored bytes (TOTAL_OVERHEAD_BITS(96)/8); HW extends via REPEAT */
#define   GPON_BOH_MAX_LEN	252		/* hardware BOH_LENGTH field cap */

#define   GEM_US_PORT_MAP_STRIDE 4u		/* MUST be 4: the register array's
						 * declared "32" is the element BIT width, so the
						 * byte stride is 32/8 and flow 64 lands at 0x6500.
						 * A 0x20 stride writes 0x6C00 instead -- the
						 * per-T-CONT idle-byte STAT counter, live and
						 * non-zero on any online ONU, so write and readback
						 * agree on a wrong offset while the real port-map
						 * slot stays unmapped and the OMCC drains nothing. */
/* Compile-time guard: the stride must stay 4 (see above); catch any regression. */
static_assert(GEM_US_PORT_MAP_STRIDE == 4u,
	      "GEM_US_PORT_MAP stride MUST be 4 (32-bit words) per register map array-offset 32");
/* PLOAM message path (G.984.3 management channel driving the ONU through O3..O5). */
#define GPON_GTC_US_ONU_ID_SHIFT 8		/* [15:8] OLT-assigned ONU-ID  */

/* SoC hardware I2C master (SWCORE register file). */

/* SoC GPIO controller (its own register page at phys 0x18003300, outside the switch-core window). */
/* ONU activation FSM states (HW encodes the G.984.3 O-states directly). */
static const char * const gpon_onu_state_name[] = {
	[0] = "unknown",   [1] = "O1-initial",  [2] = "O2-standby",
	[3] = "O3-serial", [4] = "O4-ranging",  [5] = "O5-operation",
	[6] = "O6-popup",  [7] = "O7-emergency",
};

static void __iomem *gpon_base;
void __iomem *swcore_base;
void __iomem *ponip_base;

/* PLOAM activation FSM state (the FSM is defined below the proc dump). onu_sn is
 * empty until provisioned; the parameter is writable, re-parses on write, and the
 * FSM re-reads the parsed serial for each Serial_Number_ONU. */
static void gpon_parse_sn(const char *s);	/* defined below; re-parses onu_sn */
static bool gpon_sn_differs(const char *s);	/* defined below; parsed-byte compare */
/* NO COMPILED-IN SERIAL. */
static char *onu_sn = "";
DEFINE_MUTEX(bosa_lock);
static bool luna_driver_ready;
bool luna_activation_ready;
static bool luna_stopping;
bool bosa_gn_identified;
bool bosa_ux_identified;
bool bosa_cal_ready;
static int bosa_cal_error;
static int luna_optical_init_error;
static int luna_health_los = -1;
static struct proc_dir_entry *luna_health_proc;
static int luna_activate_locked(bool identity_changed);
static int luna_quiesce_locked(void);
static void luna_resume_poll(void);
static void luna_omci_identity_reset(const u8 sn[8]);
static void luna_omci_seq_show(struct seq_file *s);
static int luna_data_retire(void);
static void luna_svc_teardown_all(void);
static int luna_queue_drain(u8 qid);
static void luna_queue_arm(u8 qid);
static void luna_us_classify_edge(void);
static bool ctrl_queue = true;
module_param(ctrl_queue, bool, 0444);
static bool luna_ctrl_flow_wanted(void);
MODULE_PARM_DESC(ctrl_queue, "CPU WAN control frames (PPP LCP/auth/IPCP, PPPoE discovery, ARP) on "
		 "their own flow, the data T-CONT's next queue (default on)");
static u8 luna_data_qid;
static bool gpon_sn_changed;		/* SN (re)provisioned -> FSM must re-range */
/* An OMCI identity value changed: the next serial write re-registers as a changed serial does,
 * since an OLT reads the identity only at a fresh MIB (field X111W on Entel, 2026-11-18). */
static bool luna_omci_id_dirty;

/* Forward declaration: the core FSM object is defined with the rest of the shell far below, but the
 * onu_sn setter above must hand it the new serial and can fire at insmod, before the GPON probe has
 * run. */
struct gpon_ploam luna_ploam;
static u8 gpon_sn_bytes[8];		/* defined here for the same reason */

/* gponmon0: every PLOAM and OMCI PDU as an Ethernet frame for packet sockets
 * (tcpdump, Wireshark), never printk. Down by default; while down a PDU costs
 * one flag test. Control plane only: the GEM data path never passes here. */
static struct net_device *luna_mon;

static netdev_tx_t luna_mon_xmit(struct sk_buff *skb, struct net_device *dev)
{
	dev_kfree_skb_any(skb);
	return NETDEV_TX_OK;
}

static const struct net_device_ops luna_mon_ops = {
	.ndo_start_xmit = luna_mon_xmit,
};

static void luna_mon_setup(struct net_device *dev)
{
	ether_setup(dev);
	dev->netdev_ops = &luna_mon_ops;
	/* Receive-only: no ARP, no IPv6 address, no multicast report of its own,
	 * so a capture holds the control plane and nothing else. */
	dev->flags = (dev->flags | IFF_NOARP) & ~IFF_MULTICAST;
	dev->priv_flags |= IFF_NO_QUEUE | IFF_NO_ADDRCONF;
}

static void luna_mon_frame(enum gpon_mon_proto proto, int upstream, const u8 *pdu, int len)
{
	struct net_device *dev = READ_ONCE(luna_mon);
	struct sk_buff *skb;

	if (!dev || !netif_running(dev) || !pdu || len <= 0)
		return;
	skb = netdev_alloc_skb(dev, GPON_MON_HDR + len);
	if (!skb) {
		dev_core_stats_rx_dropped_inc(dev);
		return;
	}
	gpon_mon_encap(skb_put(skb, GPON_MON_HDR + len), proto, upstream, pdu, len);
	skb->protocol = eth_type_trans(skb, dev);
	netif_rx(skb);
}

static void luna_mon_register(void)
{
	struct net_device *dev = alloc_netdev(0, "gponmon%d", NET_NAME_ENUM, luna_mon_setup);

	if (!dev) {
		pr_err("luna-gpon: gponmon netdev not allocated -- no control-plane capture\n");
		return;
	}
	eth_hw_addr_random(dev);
	if (register_netdev(dev)) {
		pr_err("luna-gpon: gponmon netdev not registered -- no control-plane capture\n");
		free_netdev(dev);
		return;
	}
	WRITE_ONCE(luna_mon, dev);
}

static void luna_mon_unregister(void)
{
	struct net_device *dev = luna_mon;

	if (!dev)
		return;
	WRITE_ONCE(luna_mon, NULL);
	unregister_netdev(dev);
	free_netdev(dev);
}

#ifdef CONFIG_GPON_OLT_DIAG
/* The PLOAM half of the far end's conversation: the OMCI ring's codec and
 * clock, in a ring of its own because the OMCI burst alone overflows that one. */
GPON_OLT_CAPTURE(luna_ploam_cap, GPON_OLT_RECORDS);
GPON_OLT_CAPTURE(luna_ploam_unknown, GPON_OLT_PLOAM_UNKNOWN_RECORDS);
static DEFINE_SPINLOCK(luna_ploam_cap_lock);
#endif

/* When the downstream PLOAM being handled landed: its record is timed from
 * arrival, as G.984.3's 750 us answer budget is. 0 outside a drain. */
static u64 luna_ds_rx_ns;
static u32 luna_ds_irqs;	/* interrupts; drains the tick found unannounced; times the line went off */
static u32 luna_ds_unsignalled;
static u32 luna_ds_parks;

static void luna_ploam_capture(enum gpon_olt_dir dir, const u8 *m, unsigned int len)
{
#ifdef CONFIG_GPON_OLT_DIAG
	unsigned long flags;

	spin_lock_irqsave(&luna_ploam_cap_lock, flags);
	gpon_olt_capture_add(&luna_ploam_cap,
			     div_u64(dir == GPON_OLT_DS && luna_ds_rx_ns ? luna_ds_rx_ns :
				     ktime_get_boottime_ns(), 1000),
			     (u8)luna_ploam.state, dir, m, len);
	spin_unlock_irqrestore(&luna_ploam_cap_lock, flags);
#endif
	luna_mon_frame(GPON_MON_PLOAM, dir == GPON_OLT_US, m, len);
}

static int onu_sn_set(const char *val, const struct kernel_param *kp)
{
	u8 parsed[8];
	bool changed;
	int ret;

	/* Validate before publishing either the string or the on-wire identity. */
	ret = gpon_sn_parse(val, parsed);
	if (ret || !gpon_sn_is_set(parsed))
		return -EINVAL;
	mutex_lock(&bosa_lock);
	changed = gpon_sn_differs(val) || READ_ONCE(luna_omci_id_dirty);
	if (luna_stopping) {
		ret = -ESHUTDOWN;
		goto out;
	}
	if (changed && luna_driver_ready) {
		ret = luna_quiesce_locked();
		if (ret)
			goto out;
		/* Keep the old serial and model until its data ownership is gone.
		 * A failed retirement stays inhibited and retries on the next write. */
		ret = luna_data_retire();
		if (ret)
			goto out;
	}
	ret = param_set_charp(val, kp);
	if (ret)
		goto out;
	if (changed) {
		WRITE_ONCE(luna_omci_id_dirty, false);
		memcpy(gpon_sn_bytes, parsed, sizeof(parsed));
		gpon_sn_changed = true;
		gpon_ploam_set_sn(&luna_ploam, gpon_sn_bytes);
		luna_omci_identity_reset(gpon_sn_bytes);
	}
	/* Early parameters only latch identity. A failed late attempt is retryable
	 * with the same bytes; a healthy duplicate does not re-range. */
	if (luna_driver_ready)
		ret = luna_activate_locked(changed);
out:
	luna_resume_poll();
	mutex_unlock(&bosa_lock);
	return ret;
}
static const struct kernel_param_ops onu_sn_ops = {
	.set = onu_sn_set,
	.get = param_get_charp,
};
module_param_cb(onu_sn, &onu_sn_ops, &onu_sn, 0644);
MODULE_PARM_DESC(onu_sn, "ONU serial number (G.984.3 ONU-SN): 4 ASCII ID chars + 8 hex digits");

/* The G.984.3 Password stock sends: the unit's own MIB value, which gpon_provision writes
 * here, else stock's default (operator 2026-09-30: "mandar lo mismo que mandaria stock").
 * The FSM timer is the only writer of the core copy. */
static char *onu_password = "1234567890";
static u8 luna_pwd[GPON_PLOAM_PASSWORD_LEN];
static bool luna_pwd_dirty;
static u32 luna_us_ploam_full_drops;	/* urgent PLOAMs refused on a full queue */
static DEFINE_SPINLOCK(luna_pwd_lock);

static int onu_password_set(const char *val, const struct kernel_param *kp)
{
	u8 pwd[GPON_PLOAM_PASSWORD_LEN];
	int ret;

	if (gpon_ploam_password_parse(val, pwd))
		return -EINVAL;
	ret = param_set_charp(val, kp);
	if (ret)
		return ret;
	spin_lock_bh(&luna_pwd_lock);
	memcpy(luna_pwd, pwd, sizeof(pwd));
	luna_pwd_dirty = true;
	spin_unlock_bh(&luna_pwd_lock);
	return 0;
}
static const struct kernel_param_ops onu_password_ops = {
	.set = onu_password_set,
	.get = param_get_charp,
};
module_param_cb(onu_password, &onu_password_ops, &onu_password, 0644);
MODULE_PARM_DESC(onu_password, "G.984.3 PLOAM Password: up to 10 printable characters, or the 20 hex digits a vendor MIB may store, sent zero-padded (default: stock's 1234567890)");
/* Invalidate unused alloc-CAM entries with the stock CLEAN operation before
 * management activation. Keep the existing parameter name for compatibility;
 * Alloc-ID 0xfff is assignable and cannot serve as an invalid entry value. */
static bool alloc_cam_park = true;
static u16 luna_idle_alloc[LUNA_IDLE_TCONT_N];	/* the alloc each idle T-CONT holds, 0 = free */
static u16 luna_svc_gem[LUNA_IDLE_TCONT_N];	/* the service GEM a pool T-CONT carries, 0 = idle GEM only */
static struct omci_meter luna_meter;		/* ME 280 on the upstream queues */
static u32 luna_svc_vid_flow[LUNA_SVC_VIDS];	/* vid << 8 | flow, 0 = free; read lockless by the WAN TX */
static u16 luna_data_tcont_alloc;		/* the alloc GPON_DATA_TCONT holds, 0 = none */
module_param(alloc_cam_park, bool, 0644);
MODULE_PARM_DESC(alloc_cam_park, "clean unused GTC allocation entries before management activation");

/* Diagnostic: skip the BOSA cold-init so that, on a warm boot where the BOSA is
 * already working, the SoC datapath and FSM run on top of it. */
bool skip_bosa;
module_param(skip_bosa, bool, 0444);
MODULE_PARM_DESC(skip_bosa, "leave external BOSA as-is (warm-boot bisection)");

/* Route the 9607C I2C-indirect hole (0xB0-0xD8) via the SMI proxy? The proxy
 * currently reads back 0xffffffff (broken), so default OFF = direct MMIO, to
 * test whether the window decodes directly like the 9602C. */
static bool i2c_proxy;
module_param(i2c_proxy, bool, 0644);

/* Set once at init from the DT compatible: the RTL9607C shares the family
 * PON-MAC/GTC/PLOAM core but uses the c7 SerDes path of its own revision (read
 * from MODEL_NAME_INFO, never assumed), needs the rev>A PON-IP power bit, and has
 * NO external BOSA (internal SerDes front-end). */
static bool is_9607c;
static int rtl9607c_rev = LUNA_REV_C;
/* The THIRD chip. Stock treats the RTL9603CVD as its own silicon -- its own DAL,
 * its own register table, PON SerDes at SWCORE +0x040000 -- and this tree already
 * carries its table; see the note at the assignment. */
bool is_9603cvd;

/* RTL9602C, and the RTL9601D, whose stock X100DG reads the same block version
 * 0x16030301 and drives its lamps at these offsets. */
static const struct luna_led_regs luna_led_9602c = {
	.force_value = LED_FORCE_VALUE, .blink_rate = LED_BLINK_RATE, .blink_lsb = 12,
	.para_en = LED_PARA_EN, .pad_en = LED_IO_EN,
	.seri_para = BIT(19) | BIT(18), .seri_pad = BIT(17),
	.cpu_force_bit = 12, .pon_type = 0x1b, .link_act = 0xf78, .indices = 16,
};

/* RTL9603CVD: 18 indices, so the force values take two words and 0x1e05c is the
 * blink rate here; the stock G24W's own capture names the same index set. */
static const struct luna_led_regs luna_led_9603cvd = {
	.force_value = 0x1e054, .blink_rate = 0x1e05c, .blink_lsb = 3,
	.para_en = 0x1e068, .pad_en = 0x23010,
	.seri_para = BIT(25), .seri_pad = BIT(23),
	.cpu_force_bit = 14, .pon_type = 0x07, .link_act = 0x1e78, .indices = 18,
};

static const struct gpon_swc_map gpon_swc_9602c = {
	.chip = "RTL9602C",
	.led = &luna_led_9602c,
	/* REGISTERED, NOT LEFT TO THE COMPILER (2026-09-14, operator's rule: where a value must
	 * be registered, a compile-time default may not validate). */
	.alloc_idx_swap = false,	/* the logical T-CONT permutation is the RTL9603CVD's alone */
	/* The DS DRAM-pool words both 9602C-family stocks run (X111W and X100DG,
	 * read 2026-09-30); written only for a board whose DT reserves a DS pool. */
	.ds_dsc_cfg = 0x1fff001fu, .ds_dscrunout = 0x1fb8001eu,
	.ds_fc_config = 0x1f321f52u,
	.pi_moves = NULL,		/* no PON-IP relocation table for this die */
	.omcc_flow = GPON_OMCC_FLOW_9602C,
	.ds_dram_order = 0,	/* SRAM-only DS, as this chip's stock does */
	.sch_qmap_bits = 32,	/* register map array offset 32 */
	.sid_rpv_entries = 65,	/* register map array index 0..64 */
	.classify_sid_num = 65,	/* CLASSIFY_SID_MAX 65 == PON_SID2QID's 65 entries */
	.sw = &rtl9602c_sw_map,
	.omcc_phys_qid = 64,	/* TCONT_QUEUE_MAX(32)*(16/8)+0 */
	/* ⚠ THE SAME QUEUE AS THE OMCC, AND DELIBERATELY UNCHANGED. */
	.scratch_phys_qid = 64,
	.tcont_queue_max = 32, .tcont_group = 8,	/* data T-CONT 8 -> qid 32 */
	/* four ports (PON=2, CPU=3): 0..3 already covers every one of them,
	 * and the PON takes @amax_val like the rest. UNCHANGED. */
	.amax_msb = 1, .amax_val = 0x3, .amax_pon_val = 0,  /* two SELECTORS */
	.amax_last_port = 3,
	.io_mode_en = 0x23018, .io_i2c_en_bus0 = 13, .io_oem_en = 19,
	.io_gpio_en = 0x00048,
	.sds_fib_status = 0x001e4,
	.sds_reg0 = 0x22800, .fib_reg16 = 0x22c40, .fib_ext_reg21 = 0x22e54,
	.wsds_dig_18 = 0x22090, .sds_gpon42 = 0x22728,
	.i2c_ind_wd = 0x000b0, .i2c_ind_adr = 0x000b8,
	.i2c_ind_cmd = 0x000c0, .i2c_ind_rd = 0x000c8,
	.sds_win = 0x22000, .sds_cfg = 0x001d0,
	.omci_cnt = 0x329b8,
	.sc_ind_wd = 0x0003c,
	.wrap_gphy_misc = 0x00110,
	.thermal_ctrl_0 = 0x00130,
	.force_p_ablty = 0x00180,
	.ablty_force_mode = 0x001b4,
	.dyngasp_ctrl = 0x001ec,
	.accept_max_len_ctrl = 0x11008,
	.pon_trap_cfg = 0x111f8,
	.cf_cfg = 0x1600c,
	.lut_unkn_uc_da_ctrl = 0x1c008,
	.lut_learn_over_ctrl = 0x1c00c,
	.unkn_l2_mc = 0x1c010,
	.unkn_ip4_mc = 0x1c014,
	.unkn_mc_cfg = 0x1c01c,
	.lut_bc_flood = 0x1c020,
	.lut_unkn_mc_flood = 0x1c024,
	.lut_unkn_uc_flood = 0x1c028,
	.lut_sys_lrn_limit = 0x1c02c,
	.rma_ctrl01 = 0x1c03c,
	.rma_ctrl02 = 0x1c040,
	.rma_cfg = 0x1c084,
	.qos_uni_trap_pri_ctrl = 0x1c0cc,
	.oam_ctrl_0 = 0x1c100,
	.cfg_unhiol = 0x23040,
};

static const struct gpon_swc_map gpon_swc_9603cvd = {
	.chip = "RTL9603CVD",
	.led = &luna_led_9603cvd,
	.alloc_idx_swap = true,
	.omcc_flow = GPON_OMCC_FLOW_9603CVD,
	/* the DS PBO DRAM pool, from the G24W's own stock live at O5 */
	.ds_dram_order = PI_DS_DRAM_ORDER,
	.ds_dsc_cfg = 0x1fff4007u, .ds_dscrunout = 0x1fd00006u,	/* 512 B pages: PAGE_SIZE 2 */
	.ds_fc_config = 0x1f961fb6u,
	.sch_qmap_bits = 8,	/* register map array offset 8 -- 4 entries per word */
	.sid_rpv_entries = 8,	/* register map array index 0..7 -- NOT 65 */
	.classify_sid_num = 128,	/* CLASSIFY_SID_MAX 128 == PON_SID2QID/SIDVALID entries */
	.sw = &rtl9603cvd_sw_map,
	.omcc_phys_qid = 127,	/* the DAL's OMCI special case, NOT the formula */
	/* T-CONT 15 / queue 6, the vendor's own pre-pass choice:
	 * TCONT_QUEUE_MAX(8)*15 + 6 = 126. Queue 7 there would be 127, which the
	 * DAL refuses because that IS the OMCI queue. */
	.scratch_phys_qid = 126,
	.tcont_queue_max = 8, .tcont_group = 1,	/* data T-CONT 8 -> qid 64 */
	/* [T1] MEASURED ON STOCK SILICON, all six ports, G24W 2026-09-09 (`diag register get
	 * all`, 0x1100C + port*4). */
	.amax_msb = 13, .amax_val = 16368, .amax_pon_val = 2031,  /* a LENGTH */
	.amax_last_port = 5,	/* six ports, and stock writes all six */
	.io_mode_en = 0x23014, .io_i2c_en_bus0 = 11, .io_oem_en = 16,
	.io_gpio_en = 0x0003c,
	.sds_fib_status = 0x00214,
	.sds_reg0 = 0x40800, .fib_reg16 = 0x40c40, .fib_ext_reg21 = 0x40e54,
	.wsds_dig_18 = 0x40090,
	.i2c_ind_wd = 0x000b0, .i2c_ind_adr = 0x000b8,
	.i2c_ind_cmd = 0x000c0, .i2c_ind_rd = 0x000c8,
	.sds_win = 0x40000, .sds_cfg = 0x00200,
	/* 16 PON-IP registers relocate on this chip -- see pi_x(). Derived from
	 * this chip's OWN register map, and one of them is already confirmed by the
	 * board's stock-vs-ours capture. */
	.pi_moves = luna_pi_moves_9603cvd,
	.omci_cnt = 0x32f38,
	.sc_ind_wd = 0x00028,
	.wrap_gphy_misc = 0x000ec,
	.thermal_ctrl_0 = 0x0010c,
	.force_p_ablty = 0x00198,
	.ablty_force_mode = 0x001dc,
	.dyngasp_ctrl = 0x0021c,
	.accept_max_len_ctrl = 0x1100c,
	.pon_trap_cfg = 0x110ec,
	.cf_cfg = 0x1600c,
	.lut_unkn_uc_da_ctrl = 0x1c00c,
	.lut_learn_over_ctrl = 0x1c010,
	.unkn_l2_mc = 0x1c018,
	.unkn_ip4_mc = 0x1c01c,
	.unkn_mc_cfg = 0x1c024,
	.lut_bc_flood = 0x1c028,
	.lut_unkn_mc_flood = 0x1c02c,
	.lut_unkn_uc_flood = 0x1c030,
	.lut_sys_lrn_limit = 0x1c014,
	.rma_ctrl01 = 0x1c064,
	.rma_ctrl02 = 0x1c068,
	.rma_cfg = 0x1c0ac,
	.qos_uni_trap_pri_ctrl = 0x1c214,
	.oam_ctrl_0 = 0x1c254,
	.cfg_unhiol = 0x2304c,
};

static const struct gpon_swc_map gpon_swc_9607c = {
	.chip = "RTL9607C",
	.led = NULL,	/* no lamp table for this die yet */
	/* REGISTERED, NOT LEFT TO THE COMPILER (2026-09-14, operator's rule: where a value must
	 * be registered, a compile-time default may not validate). */
	.alloc_idx_swap = false,	/* the logical T-CONT permutation is the RTL9603CVD's alone */
	.ds_dsc_cfg = 0, .ds_dscrunout = 0,	/* DRAM-order DS words: .ds_dram_order is 0 here, so they are never written */
	.ds_fc_config = 0,		/* likewise -- gated on ds_dram_order at the write site */
	.pi_moves = NULL,		/* no PON-IP relocation table for this die */
	.omcc_flow = GPON_OMCC_FLOW_9607C,
	.ds_dram_order = 0,	/* not measured on this chip -- SRAM-only, unchanged */
	.sch_qmap_bits = 32,	/* no PON-IP block in this register map; keep the identity packing */
	.sid_rpv_entries = 0,	/* no PON-IP block in this register map */
	.classify_sid_num = 65,	/* UNESTABLISHED: no PON-IP block in this register map; unchanged */
	.sw = &rtl9607c_sw_map,
	.omcc_phys_qid = 120,	/* TCONT_QUEUE_MAX(32)*(31/8)+24 */
	/* ⚠ OWED: unchanged from what the code wrote before the per-chip split,
	 * and no evidence either way for this die. Not guessed. */
	.scratch_phys_qid = 120,
	/* ⚠ OWED: unchanged from the single #define, no evidence for this die. */
	.tcont_queue_max = 32, .tcont_group = 8,
	/* ⚠ OWED: this die has NOT been read. The values below reproduce exactly
	 * what the old loop wrote (0..3 plus the PON at 5), so nothing about this
	 * chip changes here. Closing it needs the same measurement the RTL9603CVD
	 * just had: `diag register get all` on ITS stock, ports 0..9. */
	.amax_msb = 13, .amax_val = 2031, .amax_pon_val = 2031,  /* a LENGTH */
	.amax_last_port = 3,
	.io_mode_en = 0x23014, .io_i2c_en_bus0 = 13, .io_oem_en = 19,
	/* IO_GPIO_EN is 0x38 here, but this chip's optical front-end is internal
	 * and none of the 9602C pad recipe applies, so it is left undeclared:
	 * nothing may write a GPIO pad-enable word on the 9607C. */
	.io_gpio_en = 0,
	/* SDS_FIB_STATUS is a 3-lane ARRAY here (0x28c, stride 0x20); lane 0 is
	 * the one the GPON RX uses. ddm_probe_9607c() scans all three. */
	.sds_fib_status = 0x0028c,
	.sds_reg0 = 0x40800, .fib_reg16 = 0x40c40, .fib_ext_reg21 = 0x40e54,
	.wsds_dig_18 = 0x40090, .sds_gpon42 = 0x40728,
	.i2c_ind_wd = 0x000b4, .i2c_ind_adr = 0x000bc,
	.i2c_ind_cmd = 0x000c4, .i2c_ind_rd = 0x000cc,
	.sds_win = 0x40000, .sds_cfg = 0x00270,
	.omci_cnt = 0x32f38,
	.sc_ind_wd = 0x00024,
	.wrap_gphy_misc = 0x00114,
	.thermal_ctrl_0 = 0x00150,
	.force_p_ablty = 0x001cc,
	.ablty_force_mode = 0x00238,
	.dyngasp_ctrl = 0x0029c,
	.accept_max_len_ctrl = 0x11028,
	.pon_trap_cfg = 0x11144,
	.cf_cfg = 0x16004,
	.lut_unkn_uc_da_ctrl = 0x1c00c,
	.lut_learn_over_ctrl = 0x1c010,
	.unkn_l2_mc = 0x1c018,
	.unkn_ip4_mc = 0x1c01c,
	.unkn_mc_cfg = 0x1c024,
	.lut_bc_flood = 0x1c028,
	.lut_unkn_mc_flood = 0x1c02c,
	.lut_unkn_uc_flood = 0x1c030,
	.lut_sys_lrn_limit = 0x1c014,
	.rma_ctrl01 = 0x1c0c8,
	.rma_ctrl02 = 0x1c0cc,
	.rma_cfg = 0x1c110,
	.qos_uni_trap_pri_ctrl = 0x1c2a8,
	.oam_ctrl_0 = 0x1c2ec,
	.cfg_unhiol = 0x23104,
};

/* Resolved from the DT compatible in probe(), BEFORE any sw_rd/sw_wr of a
 * chip-selected offset. Defaults to the 9602C so a boot on an undeclared board
 * behaves exactly as this driver did before the table existed. */
const struct gpon_swc_map *swc = &gpon_swc_9602c;

/* The physical queue a T-CONT drains its logical queue 0 on. */
static u8 luna_tcont_phys_qid(u8 tcont)
{
	if (tcont == GPON_OMCC_TCONT)
		return swc->omcc_phys_qid;
	return (u8)(swc->tcont_queue_max * (tcont / swc->tcont_group));
}

/* A pool T-CONT's service rides its own flow and its own queue of the T-CONT group: two queues per
 * T-CONT, the data T-CONT keeping its pair (data + control). */
static u8 luna_svc_flow(unsigned int i)
{
	return LUNA_SVC_FLOW_FIRST + i;
}

static u8 luna_svc_qid(unsigned int i)
{
	u8 tcont = LUNA_IDLE_TCONT_FIRST + i;

	return luna_tcont_phys_qid(tcont) + 2 * (tcont % swc->tcont_group);
}

/* Own G24 stock tcont_{get,set,del} all apply this permutation to the alloc
 * CAM index. Scheduler indices remain logical; X111 uses the identity map. */
static u8 luna_tcont_cam_index(u8 tcont)
{
	if (!swc->alloc_idx_swap)
		return tcont;
	switch (tcont) {
	case 4: return 7;
	case 7: return 4;
	case 5: return 11;
	case 11: return 5;
	default: return tcont;
	}
}

/* THE UPSTREAM-OPTICS OPERATING VALUES ARE A PER-CHIP TABLE, NOT LITERALS. */
struct luna_gtc_tune {
	const char *chip;
	u32 us_laser;
	u32 us_optic_sd_th;
	bool us_pwr_sav_dg_tx_opt;
};

static const struct luna_gtc_tune luna_gtc_tune_9602c = {
	.chip = "RTL9602C", .us_laser = 0x2028u, .us_optic_sd_th = 0x00504bfau,
	.us_pwr_sav_dg_tx_opt = false,
};

static const struct luna_gtc_tune luna_gtc_tune_9603cvd = {
	.chip = "RTL9603CVD", .us_laser = 0x1820u, .us_optic_sd_th = 0x00a07fffu,
	.us_pwr_sav_dg_tx_opt = true,
};

static const struct luna_gtc_tune *gtune = &luna_gtc_tune_9602c;

/* The PON-IP block moves between the Luna chips, and NOT by a window. */
const struct luna_pi_move luna_pi_moves_9603cvd[] = {
	{ 0x020e4, 0x020f8 },	/* PI_DRN_CMD */
	{ 0x0a0b4, 0x0a0cc },	/* PI_DSCRUNOUT_DS */
	{ 0x020e0, 0x020f4 },	/* PI_DSCRUNOUT_US */
	{ 0x02568, 0x026f4 },	/* PI_GPON_DPRU_RPT_PRD */
	{ 0x0a0b8, 0x0a0d0 },	/* PI_IP_MSTBASE_DS */
	{ 0x020e8, 0x020fc },	/* PI_IP_MSTBASE_US */
	{ 0x02170, 0x021c0 },	/* PI_MOCIR_FRC_MD */
	{ 0x02174, 0x021c4 },	/* PI_MOCIR_FRC_VAL */
	{ 0x02184, 0x021d4 },	/* PI_MOCIR_TH_H */
	{ 0x02188, 0x021d8 },	/* PI_MOCIR_TH_L */
	{ 0x0a0ac, 0x0a0c0 },	/* PI_PONIP_CTL_DS */
	{ 0x020d8, 0x020ec },	/* PI_PONIP_CTL_US */
	{ 0x0255c, 0x026e8 },	/* PI_PONIP_DBG_CTRL_US */
	{ 0x02578, 0x02708 },	/* PI_PONIP_SID_OVER_LATCH_STS */
	{ 0x0256c, 0x026f8 },	/* PI_PONIP_SID_OVER_STS */
	{ 0x02564, 0x026f0 },	/* PI_PONIP_SID_USED_PAGE_CNT_US */
	{ 0x02560, 0x026ec },	/* PI_PONIP_TOTAL_PAGE_CNT_US */
	{ 0x02150, 0x021a0 },	/* PI_PON_BW_THRES */
	{ 0x0a0cc, 0x0a0e4 },	/* PI_PON_DSC_CFG_DS */
	{ 0x0215c, 0x021ac },	/* PI_PON_DSC_CFG_US */
	{ 0x0a0c8, 0x0a0e0 },	/* PI_PON_DSC_STS_DS */
	{ 0x02158, 0x021a8 },	/* PI_PON_DSC_STS_US */
	{ 0x0a0bc, 0x0a0d4 },	/* PI_PON_DSC_USAGE_DS */
	{ 0x020ec, 0x02100 },	/* PI_PON_DSC_USAGE_US */
	{ 0x0a100, 0x0a114 },	/* PI_PON_DS_PBO_PAGE_Q0 */
	{ 0x0a0fc, 0x0a110 },	/* PI_PON_FC_CONFIG_DS */
	{ 0x0a0c0, 0x0a0d8 },	/* PI_PON_IPSTS_DS */
	{ 0x020f4, 0x02108 },	/* PI_PON_IPSTS_US */
	{ 0x0218c, 0x021dc },	/* PI_PON_OLT_BW_MTR_FULL */
	{ 0x02154, 0x021a4 },	/* PI_PON_OMCI_CFG */
	{ 0x02198, 0x021e8 },	/* PI_PON_QID_CIR_RATE */
	{ 0x0229c, 0x023e8 },	/* PI_PON_QID_PIR_RATE */
	{ 0x02194, 0x021e4 },	/* PI_PON_SCH_CTRL */
	{ 0x025d8, 0x0276c },	/* PI_PON_SCH_OPT */
	{ 0x023a0, 0x025e8 },	/* PI_PON_SCH_QMAP */
	{ 0x020f8, 0x0210c },	/* PI_PON_SID2QID */
	{ 0x0213c, 0x0218c },	/* PI_PON_SIDVALID */
	{ 0x02454, 0x026c4 },	/* PI_PON_SID_GLB_TH */
	{ 0x0a0e4, 0x0a0ec },	/* PI_PON_SID_Q_MAP_DS */
	{ 0x02458, 0x026c8 },	/* PI_PON_SID_RPV_TH */
	{ 0x02450, 0x026c0 },	/* PI_PON_SID_STOP_TH */
	{ 0x02190, 0x021e0 },	/* PI_PON_TB_CTRL */
	{ 0x023e4, 0x025fc },	/* PI_PON_TCONT_EN */
	{ 0x020f0, 0x02104 },	/* PI_PON_US_FIFO_CTL */
	{ 0x023e8, 0x02600 },	/* PI_PON_WFQ_TYPE */
	{ 0x023f8, 0x02614 },	/* PI_PON_WFQ_WEIGHT */
	{ 0x0a10c, 0x0a130 },	/* PI_RSVD_PONIP_DS */
	{ 0, 0 },
};

u32 pi_x(u32 a9602c)
{
	const struct luna_pi_move *m = swc->pi_moves;

	if (!m)
		return a9602c;
	for (; m->from; m++)
		if (m->from == a9602c)
			return m->to;
	return a9602c;
}
/* Open the DS GEM unicast/broadcast pass gate (GEM_DS_MC_CFG). */
static bool gem_gate_open;
module_param(gem_gate_open, bool, 0444);
MODULE_PARM_DESC(gem_gate_open, "open DS GEM pass gate (needs the PON-IP->host OMCI drain; default off = stable online)");
/* Install the WAN data-GEM datapath. */
static bool data_gem_en = true;
module_param(data_gem_en, bool, 0644);
MODULE_PARM_DESC(data_gem_en, "install the WAN data GEM datapath during config (default on)");
/* trace=0 (default) silences the routine per-PLOAM/per-ACK dumps so the compact
 * O5 timeline survives the lossy serial console; key-PLOAM EVT + O5 lines always print. */
#ifdef CONFIG_GPON_PLOAM_DIAG
bool trace;	/* default 0: per-PLOAM/ACK tracing is SLOW (printk over serial) and perturbs the
			 * activation timing (breaks ranging when on). Set luna_gpon.trace=1 only for short diagnostics. */
module_param(trace, bool, 0644);
MODULE_PARM_DESC(trace, "verbose per-PLOAM/per-ACK serial spam (default 0)");
#endif

static bool cdr_reseat_on_reactivate = true;	/* default ON (A/B 2026-06-15): on a deactivate->O1 re-range, re-pulse the
			 * softirq-safe US-TX SerDes interface reset-B (WSDS_DIG_1D[16], the same primitive the
			 * boot path + the O3 re-sync use) so a marginal serializer lock from the prior activation
			 * is re-attempted immediately, cutting the cold-start O5<->O1 activation flapping. Opt-in
			 * A/B: TX-interface only (the locked DS RX framer is undisturbed). */
module_param(cdr_reseat_on_reactivate, bool, 0644);
MODULE_PARM_DESC(cdr_reseat_on_reactivate, "re-seat US-TX SerDes reset-B on re-range to cut activation flapping (default 0)");
#ifdef CONFIG_GPON_PLOAM_DIAG
static bool ploam_tx_dbg = true;	/* TEST: log per-send US-PLOAM TX (ENQ self-clear = HW transmitted) to
					 * prove whether the urgent-queue ACK/Password actually leaves the ONU
					 * (OLT raises LOAi = never gets our acks). Logs first 40 sends. */
module_param(ploam_tx_dbg, bool, 0644);
MODULE_PARM_DESC(ploam_tx_dbg, "log US-PLOAM CPU-TX ENQ self-clear per send (urgent-queue TX diagnostic)");
#else
static const bool ploam_tx_dbg;
#endif
/* o5_rearm_burst_gate: re-apply the US burst-gate cluster (0x5188/0x526c/0x6024/0x6260)
 * and re-arm the HW auto-No_message keepalive template on every O5 entry (not just __init),
 * so a re-ranged O5 after a GMAC/SDS reset does not run on US-side reset defaults. Default on;
 * A/B with luna_gpon.o5_rearm_burst_gate=0. */
static bool o5_rearm_burst_gate = true;
module_param(o5_rearm_burst_gate, bool, 0644);
MODULE_PARM_DESC(o5_rearm_burst_gate, "re-apply US burst-gate cluster + No_message keepalive on each O5 entry (default on)");
/* o5_ploam_keepalive_ticks: emit a No_message US PLOAM (HW auto queue 0x7) every N FSM ticks
 * (10ms each) while at O5 with an assigned ONU-ID, so a valid PLOAM is present in the OLT's
 * granted slots regardless of how the shared US-PLOAM buffer was last written, defeating the
 * OLT's PLOAM/ack-liveness timeout. 0 = disabled. Default 100 (~1s). */
static uint o5_ploam_keepalive_ticks;	/* default OFF (match stock: zero unsolicited US-PLOAM at O5) */
module_param(o5_ploam_keepalive_ticks, uint, 0644);
MODULE_PARM_DESC(o5_ploam_keepalive_ticks, "emit No_message US-PLOAM every N 10ms ticks at O5 (0=off, default 0 -- stock emits no unsolicited US-PLOAM at O5)");

/* o5_provision_watchdog_ticks: a "Laser out" boot reaches O5 LOCALLY while the OLT cannot frame our
 * US burst. */
static uint o5_provision_watchdog_ticks;	/* default 0 = off (proven ineffective, see above) */
module_param(o5_provision_watchdog_ticks, uint, 0644);
MODULE_PARM_DESC(o5_provision_watchdog_ticks, "re-range if at O5 this many ticks with gpon0 RX=0 (0=off default; PROVEN INEFFECTIVE: re-range does not re-roll the cold-start serializer lock)");
/* o5_ungranted_ticks: leave O5 for O1 after this many ~10 ms ticks with no grant to our ONU-ID
 * (the OLT dropped us: "Laser out", Offline) -- the X111W sat at O5 13 min so (2026-10-12). A healthy
 * O5 sees grants every second; misses in a row double the wait, up to 32x. */
static uint o5_ungranted_ticks = 1000;
module_param(o5_ungranted_ticks, uint, 0644);
MODULE_PARM_DESC(o5_ungranted_ticks, "re-activate after this many 10 ms ticks at O5 with no grant to our ONU-ID, doubling per miss up to 32x (0=off, default 1000)");

/* los_rerange_ticks: autonomous downstream-LOS recovery. */
static uint los_rerange_ticks = 30;		/* ~300ms of (optic_los & !sds_sdet): catches a real
						 * 2-4s fiber pull, ~3x stock's 100ms TO2; a sub-second
						 * pad-steal can neither reach it nor (lacking
						 * !sds_sdet) be counted at all */
module_param(los_rerange_ticks, uint, 0644);
MODULE_PARM_DESC(los_rerange_ticks, "drop to O1 + re-range after a REAL downstream LOS (optic_los AND no SerDes sig-detect) persists this many ~10ms ticks (fiber-pull recovery; 0=off, default 30 ~300ms ~= stock TO2)");
static u32 gpon_los_run;			/* consecutive real-LOS (optic_los & !sds_sdet) tick count */

/* G.984.3 TO1: an ONU-ID with no Ranging_Time for this long goes back to O1.  Stock
 * runs TO1 10000 ms (G24W `diag gpon get`, ONU-G24W.md); without it an OLT that
 * restarts with its light on leaves this ONU at O4 for good. */
static uint o4_ranging_timeout_ticks = GPON_DWELL_TO1_TICKS;
module_param(o4_ranging_timeout_ticks, uint, 0644);
MODULE_PARM_DESC(o4_ranging_timeout_ticks, "G.984.3 TO1: back to O1 when no Ranging_Time follows the ONU-ID within this many ~10ms ticks (0=off, default 1000 = stock's 10 s)");

/* The O1/O2/O3 dwell report -- the half the activation diagnostic was missing. */
static uint early_dwell_report_ticks = 500;	/* ~5 s at the ~10ms tick */
module_param(early_dwell_report_ticks, uint, 0644);
MODULE_PARM_DESC(early_dwell_report_ticks, "report the PLOAM dwell at O1/O2/O3 every this many ~10ms ticks, with the GTC's serial-number and ranging request counters (0=silent, default 500 ~5s). Reports only; it never changes the FSM");

/* Fiber-pull / re-range diagnostic (event-driven, NO per-tick logging -- the feed_rekick flood
 * lesson). */
static u32 gpon_rerange_cnt;
static u32 gpon_last_outage_ms;
static unsigned long gpon_rerange_start_j;
static unsigned long gpon_rerange_last_log_j;

/* Every O5 loss with its UTC time and the last decisive core event before it, in this driver's
 * log at most once a minute and the last one in /proc/gpon (o5_lost), which `crashlog o5` keeps in
 * the unit's events (operator, 2026-10-19: an OLT re-ranging us, maybe daily at a fixed hour, must
 * not go unseen in the lab or the field). */
#define O5LOSS_SPACING_S	60
struct o5loss_rec {
	time64_t at;
	u32 up_s, held_s, ev_age_s, a, b, unknown;
	int ev;			/* -1: no decisive core event since O5 */
};
static struct {
	spinlock_t lock;
	u32 losses, saved;
	unsigned long since_j, ev_j, saved_j;
	struct o5loss_rec now, lost;
} o5loss = { .lock = __SPIN_LOCK_UNLOCKED(o5loss.lock), .now.ev = -1, .lost.ev = -1 };
static void o5loss_save(struct work_struct *w);
static const char *o5loss_ev_name(int ev, char *b, size_t n);
static DECLARE_DELAYED_WORK(o5loss_work, o5loss_save);

static void o5loss_arm(void)
{
	unsigned long flags;

	spin_lock_irqsave(&o5loss.lock, flags);
	o5loss.since_j = jiffies;
	o5loss.now.ev = -1;
	o5loss.now.unknown = 0;
	spin_unlock_irqrestore(&o5loss.lock, flags);
}

static void o5loss_event(int ev, u32 a, u32 b)
{
	unsigned long flags;

	spin_lock_irqsave(&o5loss.lock, flags);
	o5loss.now.ev = ev;
	o5loss.now.a = a;
	o5loss.now.b = b;
	o5loss.ev_j = jiffies;
	spin_unlock_irqrestore(&o5loss.lock, flags);
}

static void o5loss_note(void)
{
	unsigned long flags, wait = 0;

	spin_lock_irqsave(&o5loss.lock, flags);
	o5loss.losses++;
	o5loss.lost = o5loss.now;
	o5loss.lost.at = ktime_get_real_seconds();
	o5loss.lost.up_s = ktime_get_boottime_seconds();
	o5loss.lost.held_s = (jiffies - o5loss.since_j) / HZ;
	o5loss.lost.ev_age_s = o5loss.now.ev < 0 ? 0 : (jiffies - o5loss.ev_j) / HZ;
	if (o5loss.saved_j && time_before(jiffies, o5loss.saved_j + O5LOSS_SPACING_S * HZ))
		wait = o5loss.saved_j + O5LOSS_SPACING_S * HZ - jiffies;
	spin_unlock_irqrestore(&o5loss.lock, flags);
	schedule_delayed_work(&o5loss_work, wait);
}

static void o5loss_utc(char *b, size_t n, time64_t t)
{
	struct tm tm;

	time64_to_tm(t, 0, &tm);
	scnprintf(b, n, "%04ld-%02d-%02dT%02d:%02d:%02dZ", tm.tm_year + 1900, tm.tm_mon + 1,
		  tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
}

/* last DS PLOAM type drained this cycle, surfaced on the periodic O5 line */
static u8 gpon_last_ds_type;
/* DIAGNOSTIC: force the upstream laser continuously on (US_CFG.FS_LON). Tests
 * whether the SoC SerDes-TX can drive the BOSA at all, independent of the GTC
 * burst scheduler. DEV-ONLY — continuous light jams a multi-ONU PON. */
static bool force_laser;
module_param(force_laser, bool, 0444);
MODULE_PARM_DESC(force_laser, "force US laser CW on (US_CFG FS_LON) — SerDes-TX emission diagnostic");

/* serdes_cdr_reset: replicate the stock SerDes CDR-reset behavior (SDS_ANA_COM_REG08. */
static bool serdes_cdr_reset = true;
module_param(serdes_cdr_reset, bool, 0644);
MODULE_PARM_DESC(serdes_cdr_reset, "pulse SDS_ANA_COM_REG12 (0x225b0) bit15 10ms (stock serdesCdr_reset RX_SD_POR_SEL) (stock ponmac step; default on)");
/* usnic_initrdy_poll: stock-aligned US-NIC readiness gate. */
bool usnic_initrdy_poll = true;
module_param(usnic_initrdy_poll, bool, 0644);
MODULE_PARM_DESC(usnic_initrdy_poll, "wait PON_IPSTS_US.PONIC_INITRDY (0x1bf020f4 bit0)==1 before US GMII latch (default on; bounded 200ms, read-only)");
/* usnic_initrdy_repulse: ACTIVE escalation (experiment). On PONIC_INITRDY timeout,
 * re-pulse the CDR (COM_REG12 bit15, same as serdes_cdr_reset) + re-poll once
 * — re-rolls the analog lock without reordering config/reset. Default off. */
bool usnic_initrdy_repulse;
module_param(usnic_initrdy_repulse, bool, 0644);
MODULE_PARM_DESC(usnic_initrdy_repulse, "on PONIC_INITRDY timeout, re-pulse CDR (COM_REG12 bit15) + re-poll once (default 0)");
/* cdr_stuck_recover: replica of the stock runtime link-state-check DS-CDR-wedge recovery this
 * driver was MISSING. */
static bool cdr_stuck_recover = true;
module_param(cdr_stuck_recover, bool, 0644);
MODULE_PARM_DESC(cdr_stuck_recover, "recover a wedged DS CDR (GTC_DS_STS==0xca0eca0f) by toggling SP_SDS_EN_RX, like stock (default on)");

/* Periodic DS multiframe/BWmap ESD-recover (stock gpon_esdRecover). */
#define GTC_DS_STS_LOF		BIT(1)		/* loss-of-frame; clear = framer byte-locked */
#define GPON_ESD_INTERVAL_MS	5000		/* stock gpon_esdRecover_interval */
#define GPON_ESD_THRESHOLD	20		/* stock gpon_esdRecover_threshold */
static bool gpon_esd_recover = true;
module_param(gpon_esd_recover, bool, 0644);
MODULE_PARM_DESC(gpon_esd_recover, "periodic RX-CDR re-lock when the DS PLEND/LOM parse fails while byte-locked (stock gpon_esdRecover; fixes the ~1/4 grant-deaf churn; default on)");
#define GPON_CDR_STUCK_MAX	8	/* FAST re-acquire attempts before backing off */
/* RATE-BOUNDED, NEVER COUNT-CAPPED -- the standing rule, and the shape cortina-gpon.c already uses. */
#define GPON_CDR_STUCK_SLOW_TICKS	6000	/* ~60 s at the 10 ms poll */
static unsigned int gpon_cdr_stuck_tries;	/* consecutive attempts THIS episode */
static unsigned int gpon_cdr_stuck_count;	/* diag: total wedges detected */
static unsigned int gpon_cdr_stuck_fixed;	/* diag: wedges cleared by the toggle */
static u32 gpon_gtc_ds_sts_last;		/* diag: last raw GTC DS status seen */

/* serdes_txpll_relock: at the O1/O2->O3 edge, re-lock the TX CMU PLL by toggling the CMU enable
 * 1->0->1, then re-sync the SerDes word FIFO pointer. */
static bool serdes_txpll_relock = true;
module_param(serdes_txpll_relock, bool, 0644);
MODULE_PARM_DESC(serdes_txpll_relock, "1=re-lock the TX CMU PLL (toggle CMU enable + FIFO re-sync) at O3 entry before the first US burst — fixes the ~50% cold-start lock-to-wrong-rate (default on); 0=skip");
/* The periodic US-TX interface reset-B pulse while un-ranged (poll loop, every 200 ticks). */
static bool unranged_reseat = true;
module_param(unranged_reseat, bool, 0644);
MODULE_PARM_DESC(unranged_reseat, "pulse the US-TX SerDes interface reset-B every ~200 ticks while un-ranged (default 1 = as shipped; 0 = the O4-wall A/B)");
/* optical_poll: the ANI-G levels from the live chain, every 60 s and on O5 entry (2026-10-29) */
static bool optical_poll = true;
module_param(optical_poll, bool, 0644);
MODULE_PARM_DESC(optical_poll, "1=ANI-G optical levels from the live chain every 60 s and on O5 entry (default); 0=the boot constants stay");
/* bosa_i2c_restore_pad: optional cleanup — return bus-0's SoC pad to the optical-SD function
 * (SOC_IO_MODE_EN[13]=0) after each BOSA I2C transaction. */
bool bosa_i2c_restore_pad;
/* The I2C bus the BOSA hangs on, from DT (/pon-optics realtek,i2c-bus): 1 on
 * the X100DG, whose stock loads its BOSA driver with I2C_PORT=1. */
unsigned int bosa_i2c_bus;
module_param(bosa_i2c_restore_pad, bool, 0644);
MODULE_PARM_DESC(bosa_i2c_restore_pad, "restore SOC_IO_MODE_EN[13]=0 (optical-SD pad) after each BOSA I2C transaction (default 0; optic_los works without it)");
/* bosa_before_serdes: CROSS-SUBSYSTEM ORDER fix candidate (cold-start ~50% determinism). */
static bool bosa_before_serdes;
module_param(bosa_before_serdes, bool, 0644);
MODULE_PARM_DESC(bosa_before_serdes, "1=power+settle the BOSA RX before the SerDes bring-up (stock order); 0=legacy SerDes-first");
/* bosa_settle_ms: settle delay after bosa_rx_enable when bosa_before_serdes=1, emulating
 * the working firmware's ~21ms post-reset + ready-check analog-settle before the SerDes CMU locks. */
static uint bosa_settle_ms = 50;
module_param(bosa_settle_ms, uint, 0644);
MODULE_PARM_DESC(bosa_settle_ms, "ms to settle the BOSA analog before the SerDes bring-up when bosa_before_serdes=1 (default 50)");
/* sc_ldo_init: stock runs an LDO-init step (early in boot) that we OMIT. */
static bool sc_ldo_init = true;
module_param(sc_ldo_init, bool, 0644);
MODULE_PARM_DESC(sc_ldo_init, "run stock rtk_ldo_init (SC-indirect 0xfdca analog LDO + THERMAL_CTRL_0); default on");

/* Register accessor the family lib injects: absolute phys -> KSEG1 uncached MMIO
 * (phys < 0x20000000 on this SoC: swcore 0x1b000000 / PON-IP 0x1bf00000). */
static u32 r960_phys_rd(u32 phys)
{
	return ioread32((void __iomem *)(unsigned long)(0xa0000000u | phys));
}
static void r960_phys_wr(u32 phys, u32 val)
{
	iowrite32(val, (void __iomem *)(unsigned long)(0xa0000000u | phys));
}
static const struct luna_ops rtl9602c_r960_ops = {
	.rd = r960_phys_rd,
	.wr = r960_phys_wr,
};
/* DIAGNOSTIC: skip BOSA TX power-on + APC ignition (keep RX golden / bosa_rx_enable) to isolate
 * whether laser emission is what destabilises the downstream framer lock. */
static bool gpio_pad_9603cvd;
module_param(gpio_pad_9603cvd, bool, 0444);
MODULE_PARM_DESC(gpio_pad_9603cvd,
		 "apply the RTL9603CVD optical-SD pad recipe derived from its own stock (default 0)");

bool laser_off;		/* default false; set via luna_gpon.laser_off=1 for the isolation test */
module_param(laser_off, bool, 0444);
MODULE_PARM_DESC(laser_off, "skip laser TX-enable+APC (DS-RX-vs-laser isolation: laser-on deafens DS RX)");
/* TEMP default true (LAN+WiFi ACCESS build). */
static bool gpon_hold;	/* default false: range to O5 normally (so the O5 selftest fires) */
module_param(gpon_hold, bool, 0444);
MODULE_PARM_DESC(gpon_hold, "hold the GPON FSM at O1 (no ranging) -> stable br-lan/WiFi for LAN+WiFi access (GPON/WAN disabled)");

/* One O5 loss asked from our own side (device_api pon_rerange, a lab board): the FSM poll serves it. */
static atomic_t pon_rerange_req = ATOMIC_INIT(0);

static int pon_rerange_set(const char *val, const struct kernel_param *kp)
{
	unsigned int s;

	if (kstrtouint(val, 0, &s) || !s || s > 600)
		return -EINVAL;
	atomic_set(&pon_rerange_req, s);
	return 0;
}
static const struct kernel_param_ops pon_rerange_ops = { .set = pon_rerange_set };
module_param_cb(pon_rerange, &pon_rerange_ops, NULL, 0200);
MODULE_PARM_DESC(pon_rerange, "write 1..600: leave the activation now, stay silent at O1 that many seconds, then range again");
/* gpon_sn_bytes is defined near the top: the onu_sn setter needs it. */
static struct timer_list gpon_fsm_timer;
/* The tick and the downstream-PLOAM interrupt both drive the core under it. */
static DEFINE_SPINLOCK(luna_fsm_lock);
static int luna_gpon_irq;		/* 0: the device tree wires none */
u8 gpon_fsm_state = 1;		/* O1 */

/* Deferred US-TX CDR-reset (re-range path). */
static struct work_struct gpon_cdr_reset_work;

/* Last upstream-burst-overhead parameters the OLT dictated. */
static const u8 gpon_boh_guard;
static const u8 gpon_boh_ptn = 0xaa;			/* Type-3 preamble pattern */
static const u8 gpon_boh_delim[3] = { 0xab, 0x59, 0x83 };
static const u8 gpon_boh_t3pre;				/* Type-3 pre-ranged length */
static const u8 gpon_boh_t3ranged;			/* Type-3 ranged length */
/* THE TICK PERIOD IS DEFINED ONCE, AND THE TWO HALVES ARE NOT THE SAME NUMBER. */
static uint gpon_fsm_tick_req_ms = 10;
module_param(gpon_fsm_tick_req_ms, uint, 0644);
MODULE_PARM_DESC(gpon_fsm_tick_req_ms,
	"requested FSM/PLOAM poll period in ms (default 10; the timer rounds UP to a jiffy, so at HZ=250 this becomes 12 -- 4 is the floor). Lower it to test whether downstream-PLOAM latency is what the OLT is reacting to");

#define GPON_FSM_TICK_REQ_MS	gpon_fsm_tick_req_ms
#define GPON_FSM_TICK_JIFFIES	msecs_to_jiffies(GPON_FSM_TICK_REQ_MS)

/* The core's clock: ms-based protocol timers never depend on the FSM tick. */
static u32 luna_now_ms(void)
{
	return max_t(u32, 1, (u32)div_u64(ktime_get_boottime_ns(), NSEC_PER_MSEC));
}

static u32 gpon_fsm_ticks;
static u32 luna_fsm_first_ms;
static u8 gpon_sds_synced;	/* one-shot SDS TX re-sync done */
static u32 gpon_ds_rx;		/* total downstream PLOAMs drained (DS-lock liveness) */
/* The GEM the install SUCCEEDED on.  Deliberately NOT gpon_omcc_gem_port, which
 * gpon_install_omcc() stamps on entry and therefore also holds the port of an
 * install that FAILED -- believing that one would latch the failure as done and
 * never retry.  Written only beside the flag, cleared with it. */
static bool gpon_data_installed;	/* WAN data GEM (193) datapath installed (one-shot, on OMCI GEM-CTP create) */
static bool gpon_data_gem_solicited;	/* OLT has sent the OMCI GEM-CTP (ME268) Create -> only THEN install
					 * our data GEM, idempotently OVER the OLT's gem. Installing it
					 * proactively at PLOAM config (before the OLT's ME268) made the OLT
					 * unable to reconcile our gem on a 2nd+ admit and churn-lock (op=0xff
					 * reclaim->DEACT). Stock waits for the OLT's create. Cleared on Deactivate
					 * so each re-admit waits for the OLT's fresh ME268. Set from the eth OMCI rx. */
static bool gpon_data_tcont_installed;	/* the OLT's DATA Alloc-ID bound to the DATA T-CONT.
					 * SESSION STATE: cleared by EVERY teardown, like its three
					 * siblings above. It used to have no teardown clear at all --
					 * only the OLT's Assign_Alloc-ID DEALLOCATE, which additionally
					 * demands the Alloc-ID of the session that just ended. A
					 * re-config handing out a DIFFERENT one was then refused by the
					 * install guard, and the only recovery was waiting for an
					 * Alloc-ID the OLT will never send again: the WAN data T-CONT
					 * dark until a reboot. Pinned by gpon_data_bind{,_policy}_test. */
/* The WIRE GEM Port-ID the OLT assigned in its OMCI ME 268 (GEM Port Network CTP)
 * Create, attribute 1 — set from the eth OMCI RX snoop, and what the data-GEM
 * install actually programs. It is the OLT's to choose (measured on this lab OLT:
 * 223 to one board, 193 to another), exactly as the OMCC's GEM Port-ID comes from
 * Configure_Port-ID. GPON_DATA_GEM_DEFAULT is only the value held before the OLT
 * has spoken; the install is gated on gpon_data_gem_solicited, so it is never the
 * value that reaches the wire on a provisioned session. */
static u16 gpon_data_gem_port = GPON_DATA_GEM_DEFAULT;
static u16 gpon_omcc_alloc;	/* OMCC Alloc-ID override; 0 (default) = bind the LIVE ONU-ID.
		 * The OMCC's upstream Alloc-ID IS the ONU-ID (G.984.3 implicit default), and
		 * stock binds the GTC alloc-CAM entry to the live ONU-ID. The OLT grants on
		 * alloc = ONU-ID with NO Assign_Alloc-ID, the CAM resolves that grant and the
		 * framer drains. The OLD 0x100 default was WRONG: the CAM then held an alloc
		 * the OLT never grants, so every default-alloc grant MISSED it, the OMCC
		 * T-CONT was unreachable, DBRu reported 0 and the OLT never escalated the
		 * BWmap flags from overhead to payload. The "0x100 makes bwm_acpt>0" note was
		 * a RED HERRING: bwm_acpt counts ONU-ID-addressed grants, not CAM hits. */
#define GPON_OMCC_TCONT_ALT	1	/* Alternative T-CONT for alloc 0x100 (OLT's tcont 1) */
module_param(gpon_omcc_alloc, ushort, 0644);
MODULE_PARM_DESC(gpon_omcc_alloc, "OMCC Alloc-ID override (0=auto, 1=ONU-ID+1 for OLTs that grant T-CONT 1 not 0)");
static u16 gpon_data_alloc;		/* the OLT's data Alloc-ID, on T-CONT 8 */
/* data_tcont: route the WAN data GEM's upstream to the DATA T-CONT's queue instead of riding the
 * OMCC T-CONT's grants. */
static bool data_tcont = true;	/* default ON: data US rides the DATA T-CONT 8's grants */
module_param(data_tcont, bool, 0644);
MODULE_PARM_DESC(data_tcont, "route the WAN data GEM US to the data T-CONT 8 queue 32 (default ON: measured 0.2 -> 106 Mbps upstream on HSGQ-G008; =0 rides the OMCC T-CONT 16 for an OLT that grants one Alloc-ID for both)");

static inline u32 gpon_rd(u32 off) { return ioread32(gpon_base + off); }
static inline void gpon_wr(u32 off, u32 v) { iowrite32(v, gpon_base + off); }

/* GPON_GTC_DS_MISC_CNTR_BWM_ACPT clears on read and has several readers: one fold keeps the
 * total, and each reader takes its own delta, so none reads another's grants as its own. */
static atomic_t gpon_bwm_acpt_total = ATOMIC_INIT(0);
static u32 gpon_bwm_acpt_ds_cntr_last;
static u32 gpon_bwm_acpt_us_tx_last;
static u32 gpon_bwm_acpt_diag_last;
static u32 gpon_bwm_acpt_watch_last;
static u32 gpon_bwm_acpt_us_watch_last;

static u32 gpon_bwm_acpt_since(u32 *last)
{
	u32 total = (u32)atomic_add_return((int)gpon_rd(GPON_GTC_DS_MISC_CNTR_BWM_ACPT),
					   &gpon_bwm_acpt_total);
	u32 delta = total - *last;

	*last = total;
	return delta;
}

/* RTL9607C SWCORE proxy: the I2C-indirect registers (0xB0-0xD8) are a decode hole on the 9607C,
 * reachable only via the switch-internal SMI master through PHY 10. */
#define   SW_MDX_M_EN		BIT(10)

/* THE PROXY BODIES ARE THE FAMILY'S, in luna_gpon_regs.h. */


inline u32 sw_proxy_rd(u32 swc_off)
{
	return luna_sw_proxy_rd(swcore_base, swc_off);
}

static inline void sw_proxy_wr(u32 swc_off, u32 val)
{
	luna_sw_proxy_wr(swcore_base, swc_off, val);
}

/*
 * SWCORE 32-bit access. On the 9607C route the I2C-indirect hole (0xB0-0xD8)
 * through the PHY-10 proxy; everything else (and all of the 9602C) is direct.
 */
u32 sw_rd(u32 off)
{
	if (is_9607c && i2c_proxy && off >= 0xB0u && off <= 0xD8u)
		return sw_proxy_rd(off);
	return ioread32(swcore_base + off);
}

void sw_wr(u32 off, u32 v)
{
	if (is_9607c && i2c_proxy && off >= 0xB0u && off <= 0xD8u) {
		sw_proxy_wr(off, v);
		return;
	}
	iowrite32(v, swcore_base + off);
}

inline u32 pi_rd(u32 off) { return ioread32(ponip_base + off); }
inline void pi_wr(u32 off, u32 v) { iowrite32(v, ponip_base + off); }

/* The three register blocks as flowcore `struct hwio`. */
static u32  sw_hwio_rd(void *ctx, u32 off)		{ return sw_rd(off); }
static void sw_hwio_wr(void *ctx, u32 off, u32 v)	{ sw_wr(off, v); }
const struct hwio sw_io = { .rd = sw_hwio_rd, .wr = sw_hwio_wr };
static u32  pi_hwio_rd(void *ctx, u32 off)		{ return pi_rd(off); }
static void pi_hwio_wr(void *ctx, u32 off, u32 v)	{ pi_wr(off, v); }
static const struct hwio pi_io = { .rd = pi_hwio_rd, .wr = pi_hwio_wr };
static u32  gpon_hwio_rd(void *ctx, u32 off)		{ return gpon_rd(off); }
static void gpon_hwio_wr(void *ctx, u32 off, u32 v)	{ gpon_wr(off, v); }
static const struct hwio gpon_io = { .rd = gpon_hwio_rd, .wr = gpon_hwio_wr };

/* The shell's sleep for the shared indirect-CAM helper (regtable.h) -- the
 * r960_delay_us idiom from luna_ponmac.c: the flowcore tier cannot call
 * udelay() itself, time is an explicit input there so the same function runs
 * on x86 under the write-stream differential. */
static void gpon_cam_delay_us(unsigned int us)
{
	udelay(us);
}

/* gpon_ind_poll()/gpon_ind_go() (flowcore/regtable.h) take their per-iteration wait as a
 * void(*)(void): the core has no clock, so the PACE is the SHELL's. */
static void pi_pause_1us(void)
{
	udelay(1);
}

/* PONIP_DBG_CTRL_US strobe -- ONE spelling of a sequence this file had TWICE (the OMCC page probe
 * and the data-flow page probe, 21 lines apart, differing only in the SID). */
static int pi_sid_page_cnt(u32 sid, u32 *cnt)
{
	int rc = gpon_ind_go(&pi_io, reg_make(0x255c),
			     0x00086000u | (sid & 0x7fu) | (1u << 7),
			     1u << 9, 2000, pi_pause_1us);

	*cnt = pi_rd(0x2564);
	return rc;
}

/* Read-modify-write the bit-field [msb:lsb] of the SWCORE register at off. */
void sw_field(u32 off, unsigned int msb, unsigned int lsb, u32 val)
{
	hwio_rmw(&sw_io, off, msb, lsb, val);
}

/* Read-modify-write the bit-field [msb:lsb] of the PON-IP register at off. */
void pi_field(u32 off, unsigned int msb, unsigned int lsb, u32 val)
{
	hwio_rmw(&pi_io, off, msb, lsb, val);
}

/* Packed pi-register array entry write (shared locate: pi_packed_locate in
 * flowcore_hash.c). Defined below with the SID2QID helpers; forward-
 * declared so the early scheduler init writes WFQ_TYPE through the SAME
 * addressing as everything else. */
static u32 pi_packed_get(u32 base, unsigned int idx, unsigned int bits);

/* Read-modify-write the bit-field [msb:lsb] of the GPON-block register at off.
 * Same canonical mask RMW as sw_field/pi_field (flowcore hwio.h). */
static void gpon_field(u32 off, unsigned int msb, unsigned int lsb, u32 val)
{
	hwio_rmw(&gpon_io, off, msb, lsb, val);
}

/* DEV live register poke (uses the driver's own ioremap — no /dev/mem, immune to STRICT_DEVMEM). */
static char poke_buf[8];
static int poke_set_locked(const char *val, const struct kernel_param *kp);
static int poke_set(const char *val, const struct kernel_param *kp)
{
	int ret;

	mutex_lock(&bosa_lock);
	ret = luna_stopping ? -ESHUTDOWN : poke_set_locked(val, kp);
	mutex_unlock(&bosa_lock);
	return ret;
}

static int poke_set_locked(const char *val, const struct kernel_param *kp)
{
	char c = 0;
	unsigned int off = 0, v = 0;
	int n = sscanf(val, " %c %x %x", &c, &off, &v);

	if (n < 2) {
		pr_info("luna-gpon: poke usage: <g|G|p|P> <hexoff> [hexval]\n");
		return 0;
	}
	/* Raw writes cannot bypass the indirect-CAM owner or republish a live
	 * data path behind its ledger. Read-only diagnostics remain available. */
	if ((c == 'G' || c == 'P' || c == 'M') && READ_ONCE(luna_driver_ready))
		return -EBUSY;
	switch (c) {
	case 'g':
		pr_info("luna-gpon: poke GTC[%#x]=%#x\n", off, gpon_rd(off));
		break;
	case 'G':
		gpon_wr(off, v);
		pr_info("luna-gpon: poke GTC[%#x]<=%#x ->%#x\n", off, v, gpon_rd(off));
		break;
	case 'p':
		pr_info("luna-gpon: poke PI[%#x]=%#x\n", off, pi_rd(off));
		break;
	case 'P':
		pi_wr(off, v);
		pr_info("luna-gpon: poke PI[%#x]<=%#x ->%#x\n", off, v, pi_rd(off));
		break;
	case 'm': {	/* generic phys read (GMAC 0x18012048 CPUTAGCR, SWCORE 0x1b00xxxx) */
		void __iomem *a = ioremap(off, 4);
		if (a) { pr_info("luna-gpon: poke MEM[%#x]=%#x\n", off, ioread32(a)); iounmap(a); }
		break;
	}
	case 'M': {	/* generic phys write */
		void __iomem *a = ioremap(off, 4);
		if (a) { iowrite32(v, a); pr_info("luna-gpon: poke MEM[%#x]<=%#x ->%#x\n", off, v, ioread32(a)); iounmap(a); }
		break;
	}
	case 'b':	/* BOSA I2C read (12-bit reg; slave banking internal) — live US-TX-vs-stock diff */
		pr_info("luna-gpon: poke BOSA[%#x]=%#x\n", off, bosa_read_reg(off));
		break;
	case 'B':	/* BOSA I2C write — live laser/extinction tweak */
		bosa_write_reg(off, v);
		pr_info("luna-gpon: poke BOSA[%#x]<=%#x ->%#x\n", off, v, bosa_read_reg(off));
		break;
	default:
		pr_info("luna-gpon: poke bad cmd '%c'\n", c);
		break;
	}
	return 0;
}
static const struct kernel_param_ops poke_ops = { .set = poke_set };
module_param_cb(poke, &poke_ops, poke_buf, 0644);
MODULE_PARM_DESC(poke, "DEV: <g|G|p|P> <hexoff> [hexval] live GTC/PON-IP reg read/write");

/*
 * Wait (bounded) for the GPON MAC to report RST_DONE after the SerDes sequence
 * has issued the SDS+MAC reset. Returns 0 on RST_DONE, -ETIMEDOUT otherwise.
 */
static int __init gpon_wait_rst_done(void)
{
	int i;

	for (i = 0; i < GPON_RST_POLL_MAX; i++) {
		if (gpon_rd(GPON_RESET) & GPON_RST_DONE)
			return 0;
		udelay(10);
	}
	return -ETIMEDOUT;
}

#if IS_ENABLED(CONFIG_RTL9602C_ETH)	/* the RTL9602C Ethernet driver is the only caller */
/* Faithful port of the stock all-module GPON datapath bring-up, in stock MODULE ORDER. */
unsigned int table_engine_ok;	/* 0: the operational VLAN setup (our Ethernet driver) owns the VLAN table now; isolate the VLAN_CTRL=0x19 enable test */
module_param(table_engine_ok, uint, 0644);
MODULE_PARM_DESC(table_engine_ok, "1=also run the L2 LUT clear + VLAN-enable table-engine steps (risky), 0=field-writes only");
#endif

/* Bind the OMCC Alloc-ID to a SECOND T-CONT as well. */
static bool omcc_alt_bind;
module_param(omcc_alt_bind, bool, 0644);
MODULE_PARM_DESC(omcc_alt_bind, "1=also bind the OMCC alloc to T-CONT 1 (non-stock double-bind that makes the DBRu report the empty T-CONT; default off = stock one-T-CONT-per-alloc)");
/* Re-assert AUTO_PROC_SSTART (US_PROC_MODE 0x5200 bit0) at O5. */
static bool o5_sstart = true;
module_param(o5_sstart, bool, 0644);
MODULE_PARM_DESC(o5_sstart, "1=re-assert AUTO_PROC_SSTART (0x5200 bit0) at O5 so the HW starts the US burst on each grant (default on)");
/* Re-arm the GEM-US US-feed run-state with the FULL WSDS GPON-datapath reset-B edge (WSDS_DIG_00
 * 0x22030 bit10) right after the O3 TX-PLL relock — the one edge the O5-light re-arm omits. */
static bool o3_feed_reset;
module_param(o3_feed_reset, bool, 0644);
MODULE_PARM_DESC(o3_feed_reset, "1=pulse WSDS GPON datapath reset-B + light feed re-arm after the O3 TX-PLL relock to un-park the GEM-US framer (default off; risks DS lock)");
/* Per-tick US-feed re-arm at O5. */
static bool feed_rekick;
module_param(feed_rekick, bool, 0644);
MODULE_PARM_DESC(feed_rekick, "1=per-tick US-feed FIFO re-arm at O5 (DEFAULT OFF: the per-tick GMII edge truncates in-flight US bursts + kills sustained WAN data; opt-in diagnostic only)");
/* DIAGNOSTIC bisection: force the GTC framer to emit idle-GEM on grant windows
 * (FS_GEM_IDLE 0x6020 bit31=1), independent of the page feed. If idle16 then climbs, the
 * framer IS receiving T-CONT16 grants (fault is US-feed starvation -> feed_rekick). If
 * idle16 STAYS 0, grants never reach the framer (scheduling/drain dead). Stock=0; test only. */
static bool force_idle;
module_param(force_idle, bool, 0644);
MODULE_PARM_DESC(force_idle, "1=set FS_GEM_IDLE (0x6020 bit31) to force idle-GEM on grants -- bisection diagnostic (default off, stock=0)");

/* us_intr_svc: service (read-to-clear) the upstream GPON interrupt DELTA latches each O5 tick. */
static bool us_intr_svc;
module_param(us_intr_svc, bool, 0644);
MODULE_PARM_DESC(us_intr_svc, "1=read-to-clear the US GPON interrupt deltas (0x5000/0x5008/0x6000/0x6008) each O5 tick (default off)");

static bool datapath_rearm = true;
module_param(datapath_rearm, bool, 0644);
MODULE_PARM_DESC(datapath_rearm,
	"re-arm the US-feed FSM at the end of device init (WSDS GPON soft-reset edge + re-run pbo_init), matching stock dataPath_reset; fixes the empty GEM-US TX bank (gemus_omcc=0) on the first grant");

static bool o5_feed_rearm = true;
module_param(o5_feed_rearm, bool, 0644);
MODULE_PARM_DESC(o5_feed_rearm,
	"re-arm the US-feed FIFO at O5 (after OMCC install), softirq-safe (feed FIFO edge only, NO WSDS soft-reset). Needed because our O3 TX-PLL relock (a SerDes reset) re-parks the US-feed AFTER the pre-ranging datapath_rearm, so it underflows on the first grant unless re-armed post-relock");

static u32 gpon_us_feed_rearm_cnt;	/* count of US-feed re-arms (pre-FSM + O5), shown in /proc/gpon */
static u32 gpon_us_intr_svc_cnt;	/* count of US-intr delta reads that found a latched event (us_intr_svc) */

/* Faithful re-express of the working firmware's GPON datapath soft-reset, run as the LAST step of
 * device initialisation: a soft-reset EDGE on WSDS_DIG_00 bit10, then a full PBO / US-feed re-arm. */
static void gpon_us_feed_rearm(void)
{
	if (!READ_ONCE(luna_activation_ready))
		return;
	sw_field(WSDS_DIG_00, 10, 10, 0);	/* assert GPON datapath reset-B */
	sw_field(WSDS_DIG_00, 10, 10, 1);	/* release -> soft-reset edge   */
	gpon_pbo_init();			/* re-arm US-feed (pool persists)*/
	gpon_us_feed_rearm_cnt++;
	luna_log("US-feed re-armed (WSDS GPON reset edge + pbo re-init, cnt=%u)\n",
		gpon_us_feed_rearm_cnt);
}

/* Softirq-safe US-feed FIFO re-arm: the pi_* feed writes of gpon_pbo_init WITHOUT the pool alloc /
 * PONIC_INITRDY poll / WSDS soft-reset — so it is safe in the FSM timer AND keeps the DS lock at
 * O5. */
static void gpon_us_feed_rearm_light(void)
{
	if (!READ_ONCE(luna_activation_ready))
		return;
	pi_wr(PI_IO_CMD_0_US, 0x90101050u);	/* GMII off: park the feed       */
	pi_field(PI_PONIP_CTL_US, 0, 0, 0);	/* PBUF_EN = 0                   */
	pi_field(PI_PON_US_FIFO_CTL, 5, 4, 1);	/* USFIFO_SPACE = 1              */
	pi_field(PI_PON_US_FIFO_CTL, 3, 0, 3);	/* USFIFO_START = 3 (feed edge)  */
	pi_field(PI_PONIP_CTL_US, 0, 0, 1);	/* PBUF_EN = 1                   */
	pi_wr(PI_IO_CMD_0_US, 0x90101070u);	/* GMII latch -> re-arm the feed */
	gpon_us_feed_rearm_cnt++;
	/* Heartbeat only: this fires every FSM tick, so logging each one floods the console
	 * and drowns serial diagnostics. The count is the useful signal -- log it periodically
	 * (still readable, no flood). */
	if (!(gpon_us_feed_rearm_cnt % 1000))
		luna_log("US-feed FIFO re-armed at O5 (feed edge, no reset, cnt=%u)\n",
			gpon_us_feed_rearm_cnt);
}

/* The O3 post-relock feed un-park, in ONE place. */
static void gpon_o3_feed_unpark(void)
{
	sw_field(WSDS_DIG_00, 10, 10, 0);
	sw_field(WSDS_DIG_00, 10, 10, 1);
	gpon_us_feed_rearm_light();
	luna_log("O3 post-relock WSDS feed-reset edge (un-park GEM-US framer)\n");
}

/* Full BOSA page2 (slave 0x54) + page3 (slave 0x55) register dump for diagnostics.
 * Reads all 512 regs via the kernel I2C path. */
static int bosadump_proc_show_locked(struct seq_file *s, void *v);
static int bosadump_proc_show(struct seq_file *s, void *v)
{
	int ret;

	mutex_lock(&bosa_lock);
	ret = luna_stopping ? -ESHUTDOWN : bosadump_proc_show_locked(s, v);
	mutex_unlock(&bosa_lock);
	return ret;
}

static int bosadump_proc_show_locked(struct seq_file *s, void *v)
{
	int i, j;

	for (i = 0; i < 256; i += 16) {
		seq_printf(s, "P2_%02x:", i);
		for (j = 0; j < 16; j++)
			seq_printf(s, " %02x", bosa_read_reg(0x200 + i + j) & 0xff);
		seq_puts(s, "\n");
	}
	for (i = 0; i < 256; i += 16) {
		seq_printf(s, "P3_%02x:", i);
		for (j = 0; j < 16; j++)
			seq_printf(s, " %02x", bosa_read_reg(0x300 + i + j) & 0xff);
		seq_puts(s, "\n");
	}
	return 0;
}

/* Full PON-IP register dump in the EXACT format of cross-compiler/stock_dump_good.txt
 * ("0x1bf0XXXX YYYYYYYY"), so mine-vs-stock diffing needs no reformatting. Covers the
 * 0x0000-0x54fc span the stock oracle captured. Read once: cat /proc/pidump. */
/* Only the mapped PON-IP windows (gaps bus-fault on read): the readable spans of
 * cross-compiler/stock_dump_good.txt, in order. */
static const struct eth_reg_range pidump_ranges[] = {
	{ 0x0000, 256 },		/* no register of this span is named here */
	{ 0x2000, 768 },		/* US SID counters, scheduler, pages: PI_RX_SID_GOOD_CNT_US .. PI_PON_SCH_OPT */
	{ 0x4000, 64 },			/* US NI: PI_PKT_OK_CNT_US .. PI_MEDIA_STS_US */
	{ PI_PROBE_SELECT_US, 64 },	/* US IO: PI_PROBE_SELECT_US, PI_IO_CMD_0_US, PI_IO_CMD_1_US */
};

static u32 pidump_rd(void *ctx, u32 at)
{
	return pi_rd(at);
}

/* The same windows in the kernel log, at the first stalled port of a boot (luna_eth_mib.c). */
void luna_gpon_stall_dump(struct net_device *ndev)
{
	if (ponip_base)
		eth_regs_log(ndev, "stall pon", pidump_ranges, ARRAY_SIZE(pidump_ranges), pidump_rd, NULL);
}
EXPORT_SYMBOL_GPL(luna_gpon_stall_dump);

/* ethtool -d gpon0: the same windows, as (offset, value) pairs; none before the PON-IP is mapped. */
int luna_gpon_regs_len(void)
{
	return ponip_base ? eth_regs_words(pidump_ranges, ARRAY_SIZE(pidump_ranges)) * 2 * sizeof(u32) : 0;
}
EXPORT_SYMBOL_GPL(luna_gpon_regs_len);

void luna_gpon_regs_get(u32 *out)
{
	if (ponip_base)
		eth_regs_pairs(pidump_ranges, ARRAY_SIZE(pidump_ranges), pidump_rd, NULL, out);
}
EXPORT_SYMBOL_GPL(luna_gpon_regs_get);

/* gpon_us_watch.h; the frames counted in SID counter group 4, where every SID not enrolled in CNT_MASK_US counts (the
 * OMCC is group 0): lab X111W 2026-11-19, 20 WAN pings moved it by 22 taken and 22 sent, gpon0's tx_packets by 22. */
#define LUNA_US_SID_GRP_ALL	(4u * PI_SID_CNT_GROUP_STRIDE)
static struct gpon_us_watch luna_us_watch;

void luna_gpon_us_sample(struct net_device *wan)
{
	struct eth_egress_watch *e = &luna_us_watch.e;
	enum gpon_us v = gpon_us_watch_sample(&luna_us_watch, READ_ONCE(luna_activation_ready) && gpon_fsm_state == 5 &&
					      luna_ploam.omcc_installed,
					      gpon_base ? gpon_bwm_acpt_since(&gpon_bwm_acpt_us_watch_last) : GPON_US_GRANTS_UNKNOWN,
					      pi_rd(PI_RX_SID_CNT_US + LUNA_US_SID_GRP_ALL),
					      pi_rd(PI_TX_SID_CNT_US + LUNA_US_SID_GRP_ALL), jiffies64_to_msecs(get_jiffies_64()));

	if (v != GPON_US_OK && e->stalls == 1)
		luna_gpon_stall_dump(wan);
	switch (v) {
	case GPON_US_OK:
		return;
	case GPON_US_GRANTLESS:
		netdev_err(wan, "PON upstream: frames waited %u s and the OLT granted nothing (#%u): not recovered\n",
			   ETH_EGRESS_STALL_MS / 1000, luna_us_watch.grantless);
		return;
	case GPON_US_UNASKED:
		netdev_err(wan, "PON upstream: none sent for %u s, grants COULD NOT ASK (#%u): re-armed\n",
			   ETH_EGRESS_STALL_MS / 1000, luna_us_watch.unasked);
		break;
	case GPON_US_SPENT:
		eth_egress_watch_act(wan, e, ETH_WATCH_REBOOT, "PON upstream");
		return;
	case GPON_US_WEDGE:
		eth_egress_watch_act(wan, e, ETH_WATCH_RECOVER, "PON upstream");
		break;
	}
	gpon_us_feed_rearm_light();
}
EXPORT_SYMBOL_GPL(luna_gpon_us_sample);

u32 luna_gpon_us_stalls(void)
{
	return READ_ONCE(luna_us_watch.e.stalls);
}
EXPORT_SYMBOL_GPL(luna_gpon_us_stalls);

u32 luna_gpon_us_grantless(void)
{
	return READ_ONCE(luna_us_watch.grantless);
}
EXPORT_SYMBOL_GPL(luna_gpon_us_grantless);

static int pidump_proc_show(struct seq_file *s, void *v)
{
	u32 off, val;
	int r;

	for (r = 0; r < (int)ARRAY_SIZE(pidump_ranges); r++)
		for (off = pidump_ranges[r].at; off < pidump_ranges[r].at + pidump_ranges[r].words * 4; off += 4) {
			val = pi_rd(off);
			if (val)	/* skip zeros: keeps the dump small for reliable serial read */
				seq_printf(s, "0x%08x %08x\n", 0x1bf00000u + off, val);
		}
	seq_puts(s, "0x1bf0ffff ffffffff\n");	/* end marker */
	return 0;
}

/* Switch-core + GMAC + SerDes + GTC dump (the GMAC0->switch->US-NIC handoff path that is
 * OUTSIDE PON-IP space). Same "0xADDR VAL" format as stock_dump_good.txt for direct diff.
 * 0x1bxxxxxx regs come via swcore_base (sw_rd); GMAC 0x18012/0x18013 via a local ioremap. */
static bool swdump_is_pcie(u32 phys)
{
	return phys >= 0x18b00000u && phys < 0x18c00000u;
}

static int swdump_proc_show(struct seq_file *s, void *v)
{
	static const u32 sw[][2] = {		/* offsets into swcore_base (phys 0x1b000000) */
		{0x00000, 0x000fc},
		/* 0x00100..0x002fc: the three per-port ABILITY arrays (FORCE_P_ABLTY 0x198 |
		 * P_ABLTY 0x1b8 | ABLTY_FORCE_MODE 0x1dc), SDS_CFG (0x200 on the RTL9603CVD) and
		 * SDS_FIB_STATUS (0x214). */
		{0x00100, 0x002fc},
		{0x1c000, 0x1c0fc}, {0x20800, 0x2083c},
		{0x20c00, 0x20c3c}, {0x23000, 0x230fc}, {0x27000, 0x2703c},
		/* The registers this driver writes and COULD NOT READ BACK. */
		{0x11000, 0x1104c},	/* ACCEPT_MAX_LEN_CTRL, every die + its ports  */
		{0x110e0, 0x111fc},	/* PON_TRAP_CFG: 0x110ec / 0x111f8 / 0x11144   */
		{0x12000, 0x1200c},	/* TBL_CTRL_OFF / TBL_WRDATA_OFF               */
		{0x16000, 0x1601c},	/* CF_CFG                                      */
		{0x1c100, 0x1c2fc},	/* RMA_CFG, QOS_UNI_TRAP_PRI_CTRL, OAM_CTRL_0  */
		{0x1e000, 0x1e05c},	/* LED_MODE_SEL .. LED_PARA_EN + LED_DATA_CFG  */
		{0x23100, 0x2311c},	/* CFG_UNHIOL on the 9607C                     */
		{0x2d890, 0x2d8bc},	/* SW_SCH_WFQ_TKN_CTRL, SW_LINE_RATE_2500M     */
		/* SW_P_MISC_PORT is base 0x20004 + port * macpp_stride and BOTH halves are per
		 * chip. */
		{0x13000, 0x1300c},	/* VLAN_PORT_ACCEPT_FRAME_TYPE/INGRESS/CTRL   */
		{0x17000, 0x1700c},	/* SW_LUT_CFG, SW_LUT_AGEOUT_CTRL             */
		{0x20400, 0x20430},	/* P_MISC[4] -- the RTL9603CVD's PON          */
		{0x20500, 0x20530},	/* P_MISC[5] -- its CPU, and the 9607C's PON  */
		{0x20900, 0x20930},	/* P_MISC[9] -- the RTL9607C's CPU            */
		{0x25000, 0x2500c},	/* SW_METER_TB_CTRL                           */
		{0x2a000, 0x2a024},	/* SW_VLAN_EGRESS_TAG + 4*port, ports 0..9    */
		/* The RTL9603CVD PON SerDes page: 0x022xxx on the RTL9602C, 0x040xxx here
		 * (+0x1e000), which is the offset error that kept the GTC in reset. */
	};
	/* The GPON MAC / GTC block, through its OWN accessor. */
	static const u32 gt[][2] = {		/* offsets into gpon_base (phys 0x1b700000) */
		{GPON_GTC_DS_PLOAM_MSG, 0x010c4}, {GPON_GTC_DS_MISC_CNTR_BIP_ERR_BLK, 0x011c8},
		{GPON_GTC_DS_TRAFFIC_CFG, 0x015fc}, {GPON_BWMAP_DATA, 0x027fc},
		{0x04280, 0x042a8}, {GPON_GTC_US_BOH_DATA, 0x050ac},
		{GPON_GTC_US_PLOAM_DATA, 0x05100}, {GPON_GEM_US_PORT_MAP, 0x065fc},
		/* swdump_readback_guard.py scanned only sw_field/sw_wr while its COVERAGE table
		 * already included this gt[] block, so its headline "WRITTEN BLIND. */
		{GPON_RESET, 0x00014}, {GPON_GTC_DS_INTR_MASK, 0x01080}, {GPON_GTC_DS_TDM_PTI, 0x01208},
		{GPON_BWMAP_CTRL, GPON_BWMAP_CTRL}, {0x03010, 0x03024}, {GPON_GEM_DS_MISC_IND, 0x04098},
		{GPON_GTC_US_ONU_ID, 0x05054}, {GPON_GTC_US_PLOAM_IND, GPON_GTC_US_PLOAM_IND}, {0x05140, 0x05140},
		{GPON_GTC_US_PROC_MODE, GPON_GTC_US_PROC_MODE}, {0x0526c, 0x0526c},
		{GPON_GEM_US_PTI_CFG, 0x06024}, {GPON_GEM_US_EOB_MERGE, GPON_GEM_US_EOB_MERGE},
	};
	static const u32 gm[][2] = {		/* absolute phys (separate ioremap) */
		{0x18012000, 0x180120fc}, {0x18013400, 0x180134fc},
		/* The PCIe host controller, so its link state can be COMPARED with stock instead of
		 * interpreted. */
		/* ⚠⚠ THIS SPAN STOPPED ONE PAGE SHORT OF THE ENGINE, and the page
		 * it did cover is the EMPTY one.  MEASURED 2026-09-16 on two
		 * independent stock captures of the RTL9603CVD: the NAPT control
		 * page 0x800000 answers 1024 words and every one is ZERO on that
		 * die, while the FLOWBASED engine at 0x801000 carries 43 non-zero
		 * words with the vendor forwarding.  So every capture of OURS held
		 * the empty page and not one word of the engine this port is
		 * missing -- swcore_blocks_from_capture said exactly that
		 * ("NO DECLARED ACCESSOR REACHES 0x00801008.."), and no
		 * stock-vs-ours diff could ever have shown it.
		 * ⚠ Both pages are kept: which model a die carries is a DIE fact,
		 * and a span that covered only the live one here would go blind on
		 * the NAPT dies where the other page is the live one. */
		{0x1b800000, 0x1b801ffc},	/* the flow/connection tables	*/
		{0x18b00700, 0x18b0073c},	/* HOSTCFG: 0x728 = LTSSM state	*/
		{0x18b01000, 0x18b0101c},	/* HOSTEXT: 0x008 = LTSSM enable	*/
		{0x18000040, 0x1800005c},	/* SOC_PINMUX at 0x4c		*/
	};
	/* The extra spans are PER DIE, and this set is the RTL9603CVD's. */
	static const u32 xsw9603[][2] = {	/* extra SWCORE spans, RTL9603CVD only */
		{0x10000, 0x1000c},	/*   4  MODEL_NAME_INFO/CHIP_INFO */
		{0x11058, 0x110c0},	/*  27  OUTPUT_DROP_CFG/OUTPUT_DROP_EN */
		{0x110d4, 0x110dc},	/*   3  PTP_P_EN */
		{0x12010, 0x1202c},	/*   8  TBL_ACCESS_RD_DATA */
		{0x13000, 0x13020},	/*   9  VLAN_PORT_ACCEPT_FRAME_TYPE/VLAN_INGRESS */
		{0x13040, 0x130e0},	/*  41  VLAN_PPB_VLAN_VAL/VLAN_PORT_PPB_VLAN */
		{0x14000, 0x1401c},	/*   8  SVLAN_P_SVID/SVLAN_EXT_SVID */
		{0x15008, 0x1518c},	/*  98  ACL_TEMPLATE_CTRL/ACL_EN */
		{0x15450, 0x15470},	/*   9  RNG_CHK_PKTLEN_RNG/RGF_VER_ALE_ACL */
		{0x17000, 0x171b8},	/* 111  LUT_CFG/LUT_AGEOUT_CTRL */
		{0x18000, 0x18000},	/*   1  RGF_VER_ALE_MLTVLAN */
		{0x1b008, 0x1b008},	/*   1  PTP_TIME_NSEC */
		{0x1b014, 0x1b020},	/*   4  PTP_TIME_OFFSET_8NSEC/PTP_TIME_FREQ */
		{0x1b02c, 0x1b02c},	/*   1  PTP_PON_TOD_NSEC */
		{0x1b038, 0x1b078},	/*  17  RGF_VER_ALE_EAV_AFBK/RSVD_ALE_EAV_AFBK */
		{0x1c458, 0x1c460},	/*   3  RGF_VER_ALE_DPM/RSVD_ALE_DPM */
		{0x1d000, 0x1d010},	/*   5  INTR_CTRL/INTR_DBGO_POS */
		{0x1d01c, 0x1d030},	/*   6  INTR_STAT_POS/INTR_STAT_NEG */
		{0x1e068, 0x1e070},	/*   3  LED_EN/SERI_LED_CLK_PER */
		{0x1e078, 0x1e078},	/*   1  PON_LED_CFG */
		{0x1e090, 0x1e09c},	/*   4  LED_FLT_MPCP/RGF_VER_LED */
		{0x1f000, 0x1f034},	/*  14  PHY_RG0X_CEN/PHY_RG1X_CEN */
		{0x1f040, 0x1f090},	/*  21  PHY_RG0X_PLL/PHY_RG1X_PLL */
		{0x20000, 0x20030},	/*  13  P_TX_ERR_CNT/P_MISC */
		{0x20100, 0x20130},	/*  13   */
		{0x20200, 0x20230},	/*  13   */
		{0x20300, 0x20330},	/*  13   */
		{0x22000, 0x220dc},	/*  56  EXTG_ACTYPE0/EXTG_ACTYPE1 */
		{0x23120, 0x23140},	/*   9  FC_PON_GLB_HI_TH/FC_PON_GLB_LO_TH */
		{0x23154, 0x231b0},	/*  24  SPG_GLB_CTRL/FC_SWPBO_GLB_HI_TH */
		{0x24000, 0x241fc},	/* 128  EXTHDR_DAT */
		{0x2518c, 0x2519c},	/*   5  METER_PKT_RATE/RGF_VER_ALE_METER */
		{0x26000, 0x26014},	/*   6  DOS_EN/DOS_CFG */
		{0x28040, 0x280a8},	/*  27  HSB_DATA */
		{0x280c0, 0x280c8},	/*   3  HSB_PARSER */
		{0x28100, 0x28158},	/*  23  HSA_DATA */
		{0x28164, 0x28234},	/*  53  HSM_DATA/FBHSA_DATA */
		{0x2a000, 0x2a120},	/*  73  VLAN_EGRESS_TAG/IP4MC_EGRESS_MODE */
		{0x2a130, 0x2a1a0},	/*  29  RMK_P_DSCP_SEL/RMK_P_1P_SEL */
		{0x2d000, 0x2d010},	/*   5  LOW_QUEUE_TH/HIGH_QUEUE_MSK */
		{0x2d020, 0x2d14c},	/*  76  FC_P_EGR_DROP_TH/FC_DBG_CTRL */
		{0x2d800, 0x2d88c},	/*  36  WFQ_CTRL/EGR_BWCTRL_P_CTRL */
		{0x2d8c0, 0x2d8f8},	/*  15  MOCIR_BPT/BYTE_TOKEN_METER */
		{0x31000, 0x3105c},	/*  24  SW_BIST_CFG_3/SW_BIST_CFG_6 */
		{0x31064, 0x310c8},	/*  26  SW_BIST_CFG_OQ_0/SW_BIST_CFG_OQ_1 */
		{0x32c80, 0x32f50},	/* 181  STAT_ACL_CNT/DOT3_Q_TX_FRAMES */
		{0x34000, 0x34000},	/*   1  STAT_CTRL */
		{0x34014, 0x3401c},	/*   3  STAT_PORT_RST/STAT_RST */
		{0x34034, 0x34034},	/*   1  RGF_VER_MIB_CTRL */
		{0x36000, 0x36038},	/*  15  EPON_FEC_CONFIG/EPON_ASIC_TIMING_ADJUST1 */
		{0x3609c, 0x360a4},	/*   3  EPON_MPCP_CTR/EPON_TX_CTRL */
		{0x360e8, 0x36108},	/*   9  EPON_SCB_DECRYP_KEY0/EPON_SCB_DECRYP_KEY1 */
		{0x36120, 0x361b8},	/*  39  EPON_SCH_TIMING/EPON_FEC_RST */
	};
	static const u32 xgt9603[][2] = {	/* extra GTC spans, RTL9603CVD only    */
		{0x00020, 0x00024},	/*   2  GPON_AES_BYPASS/GPON_FRAME_PULSE_CFG */
		{0x00040, 0x00044},	/*   2  GPON_INTR_MASK/GPON_INTR_STS */
		{0x00280, 0x00280},	/*   1  GPON_MAC_BIST_RSLT */
		{0x010cc, 0x010cc},	/*   1  GPON_GTC_DS_ALLOC_RD */
		{0x01100, 0x01104},	/*   2  GPON_GTC_DS_PORT_IND/GPON_GTC_DS_PORT_WR */
		{0x0110c, 0x0110c},	/*   1  GPON_GTC_DS_PORT_RD */
		{0x01140, 0x01140},	/*   1  GPON_GTC_DS_PORT_CNTR_IND */
		{0x01240, 0x01244},	/*   2  GPON_GTC_DS_BPOS_SUB/GPON_GTC_DS_BPOS_ADD */
		{0x01260, 0x0126c},	/*   4  GPON_GTC_DS_DUMMY_1/GPON_GTC_DS_DUMMY_2 */
		{0x01280, 0x0128c},	/*   4  DS_FEC/PLOAM */
		{0x01294, 0x012a4},	/*   5  BWMAP_CAP/BWMAP_BUF */
		{0x0200c, 0x02010},	/*   2  GPON_BWMAP_CTRL/GPON_BWMAP_STS */
		{0x03004, 0x03008},	/*   2  GPON_AES_INTR_MASK/GPON_AES_INTR_STS */
		{0x03280, 0x03290},	/*   5  CTL_INFO/CTL_DATA */
		{0x04040, 0x04040},	/*   1  GPON_GEM_DS_RX_CNTR_IND */
		{0x0404c, 0x0404c},	/*   1  GPON_GEM_DS_FWD_CNTR_IND */
		{0x04098, 0x040a0},	/*   3  GPON_GEM_DS_FRM_TIMEOUT/GPON_GEM_DS_MC_ADDR_PTN_IPV4 */
		{0x05004, 0x05008},	/*   2  GPON_GTC_US_INTR_MASK/GPON_GTC_US_INTR_STS */
		{0x05180, 0x05188},	/*   3  GPON_GTC_US_RDI/GPON_GTC_US_DG */
		{0x05260, 0x05270},	/*   5  G_DMY_XX_01/G_DMY_XX_02 */
		{0x05280, 0x05294},	/*   6  BWM_TBL/BWM_MEM0 */
		{0x06004, 0x06008},	/*   2  GPON_GEM_US_INTR_MASK/GPON_GEM_US_INTR_STS */
		{0x06048, 0x06048},	/*   1  GPON_GEM_US_ETH_GEM_RX_CNTR_IDX */
		{0x06054, 0x06054},	/*   1  GPON_GEM_US_PTN_CTRL */
		{0x06280, 0x06294},	/*   6  PCFG/GEM_BCNT */
	};
	/* The configuration blocks the RTL9602C/RTL9601D stock capture reads and
	 * sw[] does not: ACL, CF, SVLAN, RLDP, DOS, METER, remark, LED, queues. */
	static const u32 xsw9602[][2] = {
		{0x10000, 0x1001c},	/*   8  MODEL_NAME_INFO/RSVD_CHIP_INFO */
		{0x11050, 0x1108c},	/*  16  OUTPUT_DROP_CFG */
		{0x11200, 0x1120c},	/*   4  RSVD_ALE_GLB */
		{0x13010, 0x13080},	/*  29  RSVD_ALE_CVLAN */
		{0x14000, 0x14020},	/*   9  SVLAN_EP_DMAC_CTRL/RSVD_ALE_SVLAN */
		{0x15008, 0x151e8},	/* 121  ACL_TEMPLATE_CTRL/RNG_CHK_VID_RNG */
		{0x1556c, 0x1559c},	/*  13  RNG_CHK_PKTLEN_RNG/RSVD_ALE_ACL */
		{0x16030, 0x16448},	/* 263  CF_PATTERN0_TEMPLATE_CFG/RSVD_ALE_CF */
		{0x17014, 0x17018},	/*   2  LUT_SYS_LRN_LIMITNO */
		{0x17020, 0x170a4},	/*  34  LUT_SYS_LRN_OVER_CTRL/RSVD_ALE_L2 */
		{0x18000, 0x18010},	/*   5  RGF_VER_ALE_MLTVLAN/RSVD_ALE_MLTVLAN */
		{0x1a000, 0x1a008},	/*   3  RLDP_CTRL_1/RLDP_LP_STS_CTRL */
		{0x1a01c, 0x1a044},	/*  11  RLDP_PORT_TX_EN/RSVD_ALE_RLDP */
		{0x1e060, 0x1e06c},	/*   4  SERI_LED_CLK_PER/PON_LED_CFG */
		{0x1e084, 0x1e098},	/*   6  LED_FLT_MPCP/RSVD_LED */
		{0x1f000, 0x1f070},	/*  29  PHY_RG0X_CEN/RSVD_PHY_IP */
		{0x20004, 0x20038},	/*  14  P_MISC/RSVD_PER_PORT_MAC */
		{0x20100, 0x20138},	/*  15 */
		{0x20200, 0x20238},	/*  15 */
		{0x20300, 0x20338},	/*  15 */
		{0x21000, 0x21048},	/*  19  WSDS_HSG_ANA_00/RSVD_HSG_SDSREG */
		{0x21800, 0x2187c},	/*  32  HSG_SDS_REG0/HSG_SDS_REG31 */
		{0x21a00, 0x21a7c},	/*  32  HSG_SDS_EXT_REG0/HSG_SDS_EXT_REG31 */
		{0x21c00, 0x21c20},	/*   9  HSG_FIB_REG0/HSG_FIB_REG8 */
		{0x21c34, 0x21c5c},	/*  11  HSG_FIB_REG13/HSG_FIB_REG23 */
		{0x21c68, 0x21c68},	/*   1  HSG_FIB_REG26 */
		{0x21c70, 0x21c7c},	/*   4  HSG_FIB_REG28/HSG_FIB_REG31 */
		{0x21e00, 0x21e20},	/*   9  HSG_FIB_EXT_REG0/HSG_FIB_EXT_REG8 */
		{0x21e34, 0x21e7c},	/*  19  HSG_FIB_EXT_REG13/HSG_FIB_EXT_REG31 */
		{0x23120, 0x23128},	/*   3  FC_PON_GLB_LO_TH/FC_PON_P_LO_TH */
		{0x23138, 0x23194},	/*  24  SPG_GLB_CTRL/RSVD_SWCORE */
		{0x25088, 0x2509c},	/*   6  METER_PKT_RATE/RSVD_ALE_METER */
		{0x26000, 0x26024},	/*  10  DOS_EN/RSVD_ALE_RMA_ATTACK */
		{0x28000, 0x28000},	/*   1  HSB_CTRL */
		{0x28140, 0x28144},	/*   2  HSB_PARSER */
		{0x2a028, 0x2a058},	/*  13  SVLAN_SP2C/RMK_DOT1Q_RMK_EN_CTRL */
		{0x2a068, 0x2a06c},	/*   2  RMK_P_DSCP_SEL/RMK_P_1P_SEL */
		{0x2a0b0, 0x2a110},	/*  25  HSARAM_5_CFG/RSVD_ALE_HSA */
		{0x2d000, 0x2d008},	/*   3  LOW_QUEUE_TH/HIGH_QUEUE_LSK */
		{0x2d018, 0x2d020},	/*   3  FC_P_EGR_DROP_TH/FC_DBG_CTRL */
		{0x2d02c, 0x2d034},	/*   3  ? */
		{0x2d058, 0x2d0d4},	/*  32  RSVD_EGR_OUTQ */
		{0x2d800, 0x2d88c},	/*  36  WFQ_CTRL/MOCIR_BPT */
	};
	const u32 (*xsw)[2] = NULL, (*xgt)[2] = NULL;
	int nxsw = 0, nxgt = 0;
	bool no_pcie;
	u32 off, a, val;
	int r;

	/* The per-die extras, selected by the SAME pointer every other per-chip
	 * fact in this driver comes from.  Any other die keeps NULL/0 and dumps
	 * exactly what it dumped before. */
	/* The RTL9601D has no PCIe host block: a read of 0x18b00720 hangs its bus
	 * until the watchdog resets it (measured on its stock, 2026-10-01). */
	no_pcie = of_machine_is_compatible("realtek,rtl9601d");
	if (swc == &gpon_swc_9602c) {
		xsw = xsw9602;
		nxsw = (int)ARRAY_SIZE(xsw9602);
	}
	if (swc == &gpon_swc_9603cvd) {
		xsw = xsw9603;
		nxsw = (int)ARRAY_SIZE(xsw9603);
		xgt = xgt9603;
		nxgt = (int)ARRAY_SIZE(xgt9603);
	}

	/* The dump declares its own COVERAGE first. */
	for (r = 0; r < (int)ARRAY_SIZE(sw); r++)
		seq_printf(s, "#cover 0x%08x 0x%08x\n",
			   0x1b000000u + sw[r][0], 0x1b000000u + sw[r][1]);
	for (r = 0; r < (int)ARRAY_SIZE(gm); r++)
		if (!(no_pcie && swdump_is_pcie(gm[r][0])))
			seq_printf(s, "#cover 0x%08x 0x%08x\n", gm[r][0], gm[r][1]);
	for (r = 0; r < (int)ARRAY_SIZE(gt); r++)
		seq_printf(s, "#cover 0x%08x 0x%08x\n",
			   0x1b700000u + gt[r][0], 0x1b700000u + gt[r][1]);
	for (r = 0; r < nxsw; r++)
		seq_printf(s, "#cover 0x%08x 0x%08x\n",
			   0x1b000000u + xsw[r][0], 0x1b000000u + xsw[r][1]);
	for (r = 0; r < nxgt; r++)
		seq_printf(s, "#cover 0x%08x 0x%08x\n",
			   0x1b700000u + xgt[r][0], 0x1b700000u + xgt[r][1]);
	seq_printf(s, "#cover 0x%08x 0x%08x\n",
		   0x1b000000u + SDS(0x22000), 0x1b000000u + SDS(0x22ffc));

	/* The SerDes page is per chip, so its range must be DERIVED. */
	for (off = SDS(0x22000); off <= SDS(0x22ffc); off += 4)
		seq_printf(s, "0x%08x %08x\n", 0x1b000000u + off, sw_rd(off));

	for (r = 0; r < (int)ARRAY_SIZE(gt); r++)
		for (off = gt[r][0]; off <= gt[r][1]; off += 4)
			seq_printf(s, "0x%08x %08x\n", 0x1b700000u + off,
				   gpon_rd(off));
	for (r = 0; r < (int)ARRAY_SIZE(sw); r++)
		for (off = sw[r][0]; off <= sw[r][1]; off += 4) {
			val = sw_rd(off);
			if (val)
				seq_printf(s, "0x%08x %08x\n", 0x1b000000u + off, val);
		}
	for (r = 0; r < nxgt; r++)
		for (off = xgt[r][0]; off <= xgt[r][1]; off += 4)
			seq_printf(s, "0x%08x %08x\n", 0x1b700000u + off,
				   gpon_rd(off));
	for (r = 0; r < nxsw; r++)
		for (off = xsw[r][0]; off <= xsw[r][1]; off += 4) {
			val = sw_rd(off);
			if (val)
				seq_printf(s, "0x%08x %08x\n", 0x1b000000u + off, val);
		}
	for (r = 0; r < (int)ARRAY_SIZE(gm); r++) {
		void __iomem *b;

		if (no_pcie && swdump_is_pcie(gm[r][0]))
			continue;
		b = ioremap(gm[r][0], gm[r][1] - gm[r][0] + 4);
		if (!b)
			continue;
		for (a = gm[r][0]; a <= gm[r][1]; a += 4) {
			val = ioread32(b + (a - gm[r][0]));
			if (val)
				seq_printf(s, "0x%08x %08x\n", a, val);
		}
		iounmap(b);
	}
	seq_puts(s, "0xffffffff ffffffff\n");	/* end marker */
	return 0;
}

/* Serialize complete indirect transactions, including readback. A timed-out
 * CAM retains its own pending state after the lock is released. */
static DEFINE_SPINLOCK(gpon_ind_lock);
static bool gpon_cam_pending[LUNA_CAMS];

static int luna_cam_xact(enum luna_cam cam, u32 mode, u32 index, u16 *value, bool *hit)
{
	const struct gpon_gtc_regs *r = &luna_gpon_chip.gtc;
	struct reg ind = r->ds_port_ind, wr = r->ds_port_wr, rd = r->ds_port_rd;
	u32 mask = r->ds_port_idx_mask;
	unsigned long flags;
	int rc;

	if (cam == LUNA_CAM_ALLOC) {
		ind = r->ds_alloc_ind, wr = r->ds_alloc_wr, rd = r->ds_alloc_rd;
		mask = r->ds_alloc_idx_mask;
	} else if (cam == LUNA_CAM_MC_FILTER) {
		ind = r->gem_ds_mc_ind, wr = reg_none(), rd = r->gem_ds_mc_rd;
		mask = r->gem_ds_mc_idx_mask;
	}

	if (index > mask || (mode == GPON_GTC_CAM_OP_READ && (!value || !hit)))
		return -EINVAL;
	/* UNSET and DECLARED-ABSENT are different repairs, so the rc says which. */
	if (mode == GPON_GTC_CAM_OP_READ) {
		rc = reg_rc(rd);
		if (rc)
			return rc;
	}
	if (cam == LUNA_CAM_ALLOC)
		index = luna_tcont_cam_index(index);
	spin_lock_irqsave(&gpon_ind_lock, flags);
	rc = gpon_gtc_cam_xact_pending(&gpon_io, ind, mode, mask, index, wr,
				       mode == GPON_GTC_CAM_OP_WRITE && value ? *value : 0,
				       gpon_cam_delay_us,
				       &gpon_cam_pending[cam]);
	if (rc >= 0 && mode == GPON_GTC_CAM_OP_READ) {
		*hit = !!(hwio_rd(&gpon_io, reg_at(ind)) & GPON_GTC_CAM_OP_HIT);
		*value = hwio_rd(&gpon_io, reg_at(rd)) & GPON_GTC_CAM_VAL_MASK;
	}
	spin_unlock_irqrestore(&gpon_ind_lock, flags);
	return rc < 0 ? rc : 0;
}

static int luna_port_cam_write(u32 flow, u16 gem)
{
	return luna_cam_xact(LUNA_CAM_PORT, GPON_GTC_CAM_OP_WRITE, flow, &gem, NULL);
}

static int luna_alloc_cam_write(u32 tcont, u16 alloc)
{
	return luna_cam_xact(LUNA_CAM_ALLOC, GPON_GTC_CAM_OP_WRITE, tcont, &alloc, NULL);
}

#ifdef CONFIG_GPON_GEM_DIAG
static u64 luna_mcast_flow_rx_total;	/* summed over every clear-on-read read, whoever made it */
#endif

/* Per-flow downstream GEM Ethernet RX packet count (clear-on-read). */
static u32 gpon_gem_ds_rx_cnt(u8 flow)
{
	u32 cnt;
	unsigned long flags;
	int rc;

	spin_lock_irqsave(&gpon_ind_lock, flags);
	rc = gpon_gtc_gem_ds_rx_cnt_read(&gpon_io, &luna_gpon_chip.gtc, flow,
					 &cnt, gpon_cam_delay_us);
#ifdef CONFIG_GPON_GEM_DIAG
	if (rc >= 0 && flow == GPON_MCAST_FLOW)
		luna_mcast_flow_rx_total += cnt;
#endif
	spin_unlock_irqrestore(&gpon_ind_lock, flags);
	return rc < 0 ? 0xffffffffu : cnt;
}

/* Per-flow downstream GEM FORWARDED-to-PON-IP count (clear-on-read), same indirect protocol. */
static u32 gpon_gem_ds_fwd_cnt(u8 flow)
{
	u32 cnt;
	unsigned long flags;
	int rc;

	spin_lock_irqsave(&gpon_ind_lock, flags);
	rc = gpon_gtc_gem_ds_fwd_cnt_read(&gpon_io, &luna_gpon_chip.gtc, flow,
					 &cnt, gpon_cam_delay_us);
	spin_unlock_irqrestore(&gpon_ind_lock, flags);
	return rc < 0 ? 0xffffffffu : cnt;
}

/* Read back the DS GEM-port CAM entry for `flow`: does the CAM actually hold the OMCC gem at
 * runtime? */
static int gpon_ds_cam_read(u8 flow)
{
	u16 gem;
	bool hit;
	int rc = luna_cam_xact(LUNA_CAM_PORT, GPON_GTC_CAM_OP_READ, flow, &gem, &hit);

	if (rc < 0)
		return rc;
	return (hit ? BIT(16) : 0) | gem;
}

/* Invalidate non-management DS GEM-port CAM entries (CLEAN op = OP_MODE 3). */
static int gpon_ds_cam_clean(unsigned int f)
{
	int rc = luna_cam_xact(LUNA_CAM_PORT, GPON_GTC_CAM_OP_CLEAN, f, NULL, NULL);

	if (!rc)
		gpon_field(GPON_GTC_DS_TRAFFIC_CFG + f * DS_TRAFFIC_CFG_STRIDE, 4, 0, 0);
	return rc;
}

static int gpon_ds_cam_clear_all(void)
{
	unsigned int f;

	for (f = 0; f < 128; f++) {
		int rc = f == GPON_OMCC_FLOW ? 0 : gpon_ds_cam_clean(f);

		if (rc)
			return rc;
	}
	return 0;
}

/* GEM_DS_MC_CFG runs the DS multicast MAC filter in EXCLUDE mode, and the reset leaves its
 * SRAM as random VALID entries: a group one matches is dropped before the switch, on some
 * boots only (X111W 2026-11-01). Nothing here writes an entry, so all are cleared once. */
static int gpon_ds_mc_filter_clear(void)
{
	u32 idx;
	int rc;

	for (idx = 0; idx <= luna_gpon_chip.gtc.gem_ds_mc_idx_mask; idx++) {
		rc = luna_cam_xact(LUNA_CAM_MC_FILTER, GPON_GTC_CAM_OP_CLEAN, idx, NULL, NULL);
		if (rc < 0) {
			pr_err("luna-gpon: DS multicast filter entry %u not cleared (%d): a group it matches is dropped\n",
			       idx, rc);
			return rc;
		}
	}
	return 0;
}

#ifdef CONFIG_GPON_GEM_DIAG
static int gpon_ds_mc_filter_read(u32 idx, bool *hit)
{
	u16 val;

	return luna_cam_xact(LUNA_CAM_MC_FILTER, GPON_GTC_CAM_OP_READ, idx, &val, hit);
}
#endif

/* The reset's garbage is gone (cleared once after it): a Configure_Port-ID then
 * cleans only the flows this driver programs, 127 transactions fewer (~0.6 ms on
 * the RLX) between the request and its Acknowledge. */
static bool luna_ds_cam_scrubbed;

/* GTC US MISC PM counter (GPON_GTC_US_MISC_CNTR_IDX 0x5140 [2:0] / STAT 0x5148): write the raw type
 * index, read the 32-bit count. */
static u32 gpon_us_misc_cnt(u8 idx)
{
	unsigned long flags;
	u32 value;
	spin_lock_irqsave(&gpon_ind_lock, flags);
	gpon_wr(0x5140, idx & 0x7);
	udelay(5);
	value = gpon_rd(0x5148);
	spin_unlock_irqrestore(&gpon_ind_lock, flags);
	return value;
}

/* GEM DS MISC PM counter (clear-on-read) -- GLOBAL, CAM-independent de-encap stage counters:
 * 0=MC_RX 1=UC_RX 2=MC_FWD 3=MC_LEAK 4=ETH_CRC_ERR 5=OVER_INTERLEAV 6=OMCI_RX. */
static u32 gpon_gem_ds_misc_cnt(u8 idx)
{
	unsigned long flags;
	u32 value;
	int i;

	spin_lock_irqsave(&gpon_ind_lock, flags);
	gpon_wr(GPON_GEM_DS_MISC_IND, idx & 0xf);
	for (i = 0; i < 16; i++) {
		if (gpon_rd(GPON_GEM_DS_MISC_IND) & BIT(15))
			break;
		udelay(2);
	}
	value = gpon_rd(GPON_GEM_DS_MISC_CNTR_STAT);
	spin_unlock_irqrestore(&gpon_ind_lock, flags);
	return value;
}

/* Read back the GTC alloc CAM entry for a T-CONT (READ op, same indirect protocol as the DS GEM
 * CAM): does T-CONT 16 actually hold alloc 0x400 + HIT? */
static int gpon_alloc_cam_read(u8 tcont)
{
	u16 alloc;
	bool hit;
	int rc = luna_cam_xact(LUNA_CAM_ALLOC, GPON_GTC_CAM_OP_READ, tcont, &alloc, &hit);

	if (rc < 0)
		return rc;
	return (hit ? BIT(16) : 0) | alloc;
}

/* Invalidate every allocation except the management T-CONT before activation.
 * Alloc-ID 4095 is assignable: writing 0xfff is not an invalidation. Both own
 * stock dies use CLEAN, with the CVD logical-index permutation in luna_cam_xact.
 * A failed audit/clean stops the caller before it publishes a new assignment. */
static int gpon_alloc_cam_clear_others(u8 keep)
{
	u8 t;
	int rc;

	if (keep >= 32)
		return -EINVAL;
	rc = luna_data_retire();
	if (rc)
		return rc;
	for (t = 0; t < 32; t++) {
		int rb, rc;

		if (t == keep)
			continue;
		rb = gpon_alloc_cam_read(t);
		if (rb < 0)
			return rb;
		if (rb & BIT(16)) {
			u8 dmp[4] = { t, keep, (u8)((rb >> 8) & 0xf), (u8)rb };

			gpon_unsup_report("alloc_cam_stale", GPON_UNSUP_RANGE,
					  rb & 0xfff,
					  "no-hit-outside-kept-tcont", dmp, sizeof(dmp));
		}
		rc = luna_cam_xact(LUNA_CAM_ALLOC, GPON_GTC_CAM_OP_CLEAN, t, NULL, NULL);
		if (rc)
			return rc;
	}
	luna_svc_teardown_all();
	memset(luna_idle_alloc, 0, sizeof(luna_idle_alloc));
	luna_data_tcont_alloc = 0;
	return 0;
}

/* DS-pipeline stage A: per-flow de-encapsulated GEM frame count (clear-on-read). */
static u32 gpon_gem_flow_cnt(u32 idx, int rsel)
{
	u32 cnt;
	unsigned long flags;
	int rc;

	spin_lock_irqsave(&gpon_ind_lock, flags);
	rc = gpon_gtc_ds_port_cnt_read(&gpon_io, &luna_gpon_chip.gtc, idx,
				      (rsel & 1) != 0, &cnt,
				      gpon_cam_delay_us);
	spin_unlock_irqrestore(&gpon_ind_lock, flags);
	return rc < 0 ? 0xffffffffu : cnt;
}

static int gpon_proc_show_locked(struct seq_file *s, void *v);
static int gpon_proc_show(struct seq_file *s, void *v)
{
	int ret;

	mutex_lock(&bosa_lock);
	ret = luna_stopping ? -ESHUTDOWN : gpon_proc_show_locked(s, v);
	mutex_unlock(&bosa_lock);
	return ret;
}

static int gpon_proc_show_locked(struct seq_file *s, void *v)
{
	u32 rst    = gpon_rd(GPON_RESET);
	u32 status = gpon_rd(GPON_GTC_DS_ONU_ID_STATUS);
	u32 eqd    = gpon_rd(GPON_GTC_US_EQD);
	u32 state  = status & GPON_ONU_STATE_MASK;

	luna_omci_seq_show(s);
	seq_puts(s, OMCI_ID_FIELDS_LINE "\n");
	if (is_9607c)
		luna_c7_diag(&rtl9602c_r960_ops, s);
	seq_printf(s, "optics: backend=%s gn_cal_ready=%u upstream_ready=%u error=%d\n",
		bosa_regs_live() ? "RTL8290B" : bosa_gn_identified ? "GN25L95" :
		bosa_ux_identified ? "UX3320" : "unknown",
		bosa_cal_ready, luna_activation_ready, bosa_cal_error);
	seq_printf(s, "version:     0x%02x\n", gpon_rd(GPON_VERSION) & GPON_VER_ID_MASK);
	seq_printf(s, "reset:       0x%08x (soft_rst=%d rst_done=%d)\n",
		   rst, !!(rst & GPON_SOFT_RST), !!(rst & GPON_RST_DONE));
	seq_printf(s, "onu_state:   O%u (%s)\n", state,
		   state < ARRAY_SIZE(gpon_onu_state_name) &&
		   gpon_onu_state_name[state] ? gpon_onu_state_name[state] : "?");
#ifdef CONFIG_GPON_PLOAM_DIAG
	{	/* every DS PLOAM by type/addressing, every US one queued: no printk */
		char types[320];

		gpon_ploam_types_format(types, sizeof(types), &luna_ploam);
		seq_printf(s, "%s | us_full_drops %u\n", types, luna_us_ploam_full_drops);
	}
#endif
	/* fiber: one-glance fibre-pull / optical recovery verdict. */
	{
		u32 los = gpon_rd(GPON_GTC_DS_LOS_CFG_STS);
		s32 rx_cdbm = bosa_rx_power_cdbm();	/* calibrated ratiometric RX (was a linear 0x311 fit) */
		char rx_s[16], sdet_s[8];

		/* NEITHER FIELD MAY PRINT A NUMBER IT DID NOT MEASURE. rx was a
		 * hard floor constant (-29.85 dBm) on every failed I2C read, and
		 * sdet was a read of whatever the 9602C's SDS_FIB_STATUS offset
		 * happens to be on this chip. Three states each: value / n/a. */
		if (rx_cdbm == BOSA_RX_CDBM_NA)
			strscpy(rx_s, "n/a", sizeof(rx_s));
		else
			scnprintf(rx_s, sizeof(rx_s), "%s%d.%02ddBm",
				  rx_cdbm == bosa_code_to_cdbm(BOSA_RX_CODE_FLOOR) ? "<=" : "",
				  rx_cdbm / 100, (rx_cdbm < 0 ? -rx_cdbm : rx_cdbm) % 100);
		if (SDS_FIB_STATUS)
			scnprintf(sdet_s, sizeof(sdet_s), "%d",
				  !!(sw_rd(SDS_FIB_STATUS) & SDS_FIB_SDS_SDET));
		else
			strscpy(sdet_s, "n/a", sizeof(sdet_s));

		/* The two OLT-ASSIGNED identities of the WAN datapath are printed
		 * beside their install flags: without them a "solicited=1
		 * DATA_GEM_inst=1" line cannot tell a correct bind from a bind to
		 * a retired Alloc-ID or to another board's gem-port. */
		seq_printf(s, "fiber:       rerange=%u last_outage=%ums | optic_los=%d sdet=%s rx=%s | omcc_inst=%d DATA_GEM_inst=%d solicited=%d gem=%u alloc=0x%x tcont_bound=%d\n",
			   gpon_rerange_cnt, gpon_last_outage_ms,
			   !!(los & GPON_OPTIC_LOS_SIG),
			   sdet_s, rx_s,
			   luna_ploam.omcc_installed, gpon_data_installed, gpon_data_gem_solicited,
			   gpon_data_gem_port, gpon_data_alloc, gpon_data_tcont_installed);
	}
	{
		char at[24] = "never", nm[12];
		struct o5loss_rec r;
		unsigned long flags;
		u32 losses, saved;

		spin_lock_irqsave(&o5loss.lock, flags);
		r = o5loss.lost;
		losses = o5loss.losses;
		saved = o5loss.saved;
		spin_unlock_irqrestore(&o5loss.lock, flags);
		if (losses)
			o5loss_utc(at, sizeof(at), r.at);
		seq_printf(s, "o5_lost:     %u recorded=%u last=%s held=%us last_core_event=%s a=%u b=%u %us_before unknown_ploam_in_o5=%u\n",
			   losses, saved, at, r.held_s, o5loss_ev_name(r.ev, nm, sizeof(nm)), r.a, r.b,
			   r.ev_age_s, r.unknown);
	}
	seq_printf(s, "onu_id:      %u\n",
		   (status >> GPON_ONU_ID_SHIFT) & GPON_ONU_ID_MASK);
	seq_printf(s, "eqd:         inframe=%u multiframe=%u\n",
		   eqd & GPON_EQD_INFRAME_MASK,
		   (eqd >> GPON_EQD_MF_SHIFT) & GPON_EQD_MF_MASK);
	seq_printf(s, "min_delay:   0x%08x\n", gpon_rd(GPON_GTC_US_MIN_DELAY));
	seq_printf(s, "us_cfg:      0x%08x (ben_polar=%u scrm_dis=%u plm_dis=%u)\n",
		   gpon_rd(GPON_GTC_US_CFG),
		   (gpon_rd(GPON_GTC_US_CFG) >> 3) & 1,
		   gpon_rd(GPON_GTC_US_CFG) & 1,
		   (gpon_rd(GPON_GTC_US_CFG) >> 9) & 1);
	seq_printf(s, "us_laser:    0x%08x (lon=%u loff=%u)\n",
		   gpon_rd(GPON_GTC_US_LASER),
		   (gpon_rd(GPON_GTC_US_LASER) >> 8) & 0x3f,
		   gpon_rd(GPON_GTC_US_LASER) & 0x3f);
	{
		int i;

		seq_printf(s, "boh_cfg:     0x%08x (repeat=%u length=%u) data=",
			   gpon_rd(GPON_GTC_US_BOH_CFG),
			   (gpon_rd(GPON_GTC_US_BOH_CFG) >> 8) & 0xf,
			   gpon_rd(GPON_GTC_US_BOH_CFG) & 0xff);
		for (i = 0; i < GPON_BOH_LEN; i++)
			seq_printf(s, "%02x", gpon_rd(GPON_GTC_US_BOH_DATA + i * 4) & 0xff);
		seq_puts(s, "\n");
	}
	seq_printf(s, "test:        0x%08x\n", gpon_rd(GPON_TEST));
	seq_printf(s, "intr_mask:   0x%08x\n", gpon_rd(GPON_INTR_MASK));
	seq_printf(s, "intr_sts:    0x%08x\n", gpon_rd(GPON_INTR_STS));
	seq_printf(s, "gtc_ds_dlt:  0x%08x\n", gpon_rd(GPON_GTC_DS_INTR_DLT));
	seq_printf(s, "gtc_ds_mask: 0x%08x\n", gpon_rd(GPON_GTC_DS_INTR_MASK));
	seq_printf(s, "gtc_ds_sts:  0x%08x\n", gpon_rd(GPON_GTC_DS_INTR_STS));
	seq_printf(s, "cdr_recover: wedged=%u fixed=%u last_sts=0x%08x (sentinel=0x%08x)\n",
		   gpon_cdr_stuck_count, gpon_cdr_stuck_fixed, gpon_gtc_ds_sts_last,
		   GTC_DS_CDR_STUCK);
	{
		u32 los = gpon_rd(GPON_GTC_DS_LOS_CFG_STS);

		/* cdr_los IS ONLY A STATUS WHILE ITS MONITOR IS ON. */
		seq_printf(s, "los_cfg_sts: 0x%08x (optic_los=%d cdr_los=%s en=%d polar=%d)\n",
			   los, !!(los & GPON_OPTIC_LOS_SIG),
			   (los & GPON_CDR_LOS_EN)
				? ((los & GPON_CDR_LOS_SIG) ? "1" : "0")
				: "disabled",
			   !!(los & GPON_OPTIC_LOS_EN),
			   !!(los & GPON_OPTIC_LOS_POLAR));
	}

	/* PLOAM channel view, read-only. */
	{
		u32 ds_ind  = gpon_rd(GPON_GTC_DS_PLOAM_IND);
		u32 us_ind  = gpon_rd(GPON_GTC_US_PLOAM_IND);
		u32 us_cfg  = gpon_rd(GPON_GTC_US_PLOAM_CFG);
		u32 us_onu  = gpon_rd(GPON_GTC_US_ONU_ID);

		seq_printf(s, "ds_ploam_ind:  0x%08x (buf_empty=%d buf_full=%d)\n",
			   ds_ind, !!(ds_ind & GPON_DS_PLM_BUF_EMPTY),
			   !!(ds_ind & GPON_DS_PLM_BUF_FULL));
		seq_printf(s, "us_ploam_ind:  0x%08x (nrm_empty=%d nrm_full=%d urg_empty=%d urg_full=%d)\n",
			   us_ind, !!(us_ind & GPON_US_PLM_NRM_EMPTY),
			   !!(us_ind & GPON_US_PLM_NRM_FULL),
			   !!(us_ind & GPON_US_PLM_URG_EMPTY),
			   !!(us_ind & GPON_US_PLM_URG_FULL));
		seq_printf(s, "us_ploam_cfg:  0x%08x (crc_gen=%d onuid_ovrd=%d)\n",
			   us_cfg, !!(us_cfg & GPON_US_PLM_CRC_GEN_EN),
			   !!(us_cfg & GPON_US_PLM_ONUID_OVRD));
		seq_printf(s, "us_onu_id:     %u\n",
			   (us_onu >> GPON_GTC_US_ONU_ID_SHIFT) & GPON_ONU_ID_MASK);
		seq_printf(s, "ds_ploam_cfg:  0x%08x\n",
			   gpon_rd(GPON_GTC_DS_PLOAM_CFG));
	}

	/*
	 * DS framer config against its O5 operating values. A mismatch in ds_cfg is
	 * the prime suspect for "configured correctly yet will not frame-lock".
	 */
	seq_printf(s, "gtc_cfg: ds_cfg=0x%08x intr_mask=0x%08x sf_cnt=0x%08x tod_sf_ctrl=0x%08x pps_ctrl=0x%08x\n",
		   gpon_rd(GPON_GTC_DS_CFG), gpon_rd(GPON_GTC_DS_INTR_MASK), gpon_rd(GPON_GTC_DS_SUPERFRAME_CNT),
		   gpon_rd(GPON_GTC_DS_TOD_SUPERFRAME_CTRL), gpon_rd(GPON_GTC_DS_PPS_CTRL));
	/* DS_MISC counters (GTC-relative, register-map base 0x7011xx): do we even SEE/accept the
	 * OLT's BWmap grants + DS PLOAMs? */
	{
		/* `active=` used to print this word raw: it is two 16-bit counters,
		 * the SN requests and the RANGING requests the GTC received (register map
		 * field names), and the split is what decides an activation fork. */
		u32 act = gpon_rd(GPON_GTC_DS_MISC_CNTR_ACTIVE);

		seq_printf(s, "ds_cntr: ploam_acpt=%u ploam_fail=%u bwm_acpt=%u bwm_fail=%u bwm_inv=%u sn_req=%u rng_req=%u (all clear-on-read)\n",
			   gpon_rd(GPON_GTC_DS_MISC_CNTR_PLOAM_ACPT), gpon_rd(GPON_GTC_DS_MISC_CNTR_PLOAM_FAIL),
			   gpon_bwm_acpt_since(&gpon_bwm_acpt_ds_cntr_last),
			   gpon_rd(GPON_GTC_DS_MISC_CNTR_BWM_FAIL), gpon_rd(GPON_GTC_DS_MISC_CNTR_BWM_INV),
			   GPON_GTC_DS_ACTIVE_SN_REQ(act), GPON_GTC_DS_ACTIVE_RNG_REQ(act));
	}
	/* THE FLOW IS THE CHIP'S, AND THE LABEL PRINTS IT (2026-09-08). */
	seq_printf(s, "gem_ds_rx: omcc(f%u)=%u f0=%u f1=%u f2(mcast)=%u  (>0 => OLT is sending DS GEM/OMCI)\n",
		   GPON_OMCC_FLOW, gpon_gem_ds_rx_cnt(GPON_OMCC_FLOW),
		   gpon_gem_ds_rx_cnt(0),
		   gpon_gem_ds_rx_cnt(1), gpon_gem_ds_rx_cnt(GPON_MCAST_FLOW));
	/* GLOBAL CAM-independent de-assembly counters (the decisive OMCI detector):
	 * UC_RX>0 => DS unicast GEM reaches the de-assembler; OMCI_RX>0 => it de-encapped
	 * an OMCI frame; ETH_CRC_ERR>0 => frames arrive but fail FCS (then are dropped). */
	seq_printf(s, "ds_misc: UC_RX=%u MC_RX=%u OMCI_RX=%u ETH_CRC_ERR=%u OVER_INTL=%u MC_LEAK=%u\n",
		   gpon_gem_ds_misc_cnt(1), gpon_gem_ds_misc_cnt(0), gpon_gem_ds_misc_cnt(6),
		   gpon_gem_ds_misc_cnt(4), gpon_gem_ds_misc_cnt(5), gpon_gem_ds_misc_cnt(3));
	/* GTC-layer GEM health (direct regs): distinguishes "GEM arrives but FAILS" (FAIL
	 * or HEC climbs => garble/sync) from "no GEM at all" (all flat). NON_IDLE/IDLE =
	 * good frames; FAIL=0x11c0 LOS=0x11b4 HEC=0x11b8 frm_to(0x4098). */
	seq_printf(s, "ds_gem: NON_IDLE=%u IDLE=%u FAIL=%u LOS=%u HEC=%u | frm_to(0x4098)=0x%x\n",
		   gpon_rd(GPON_GTC_DS_MISC_CNTR_GEM_NON_IDLE), gpon_rd(GPON_GTC_DS_MISC_CNTR_GEM_IDLE), gpon_rd(GPON_GTC_DS_MISC_CNTR_GEM_FAIL),
		   gpon_rd(GPON_GTC_DS_MISC_CNTR_GEM_LOS), gpon_rd(GPON_GTC_DS_MISC_CNTR_HEC_CORRECT), gpon_rd(GPON_GEM_DS_FRM_TIMEOUT));
	/* DS pipeline stages for the OMCI frame (read with the gate open at O5):
	 * A=de-encap pkt(f64)+global non-idle; B=PBO HIGH-queue(Q0) page cur/max;
	 * C=DS SRAM pool used/peak; D=PON-IP->NIC RX_OK/MISS/ERR + init-ready.
	 * Walk A->D: first 0 (or non-zero-meets-zero boundary) = the stall stage. */
	{
		u32 a = gpon_gem_flow_cnt(GPON_OMCC_FLOW, 0);
		u32 q0 = pi_rd(PI_PON_DS_PBO_PAGE_Q0), us = pi_rd(PI_PON_DSC_USAGE_DS),
		    sts = pi_rd(PI_PON_DSC_STS_DS);
		u32 ok = pi_rd(PI_PKT_OK_CNT_DS), ms = pi_rd(PI_PKT_MISS_CNT_DS), er = pi_rd(PI_PKT_ERR_CNT_DS);

		seq_printf(s, "ds_pipe: A_deenc(f%u)=%u nonidle=%u | B_q0cur=%u q0max=%u | C_sram=%u peak=%u | D_rxok=%u miss=%u err=%u initrdy=%u\n",
			   GPON_OMCC_FLOW, a, gpon_rd(GPON_GTC_DS_MISC_CNTR_GEM_NON_IDLE),
			   q0 & 0x1fff, (q0 >> 13) & 0x1fff,
			   us & 0x1fff, sts & 0x1fff,
			   ok & 0xffff, (ms >> 16) & 0xffff, er & 0xffff,
			   pi_rd(PI_PON_IPSTS_DS) & 1);
		/* DECISIVE break-localizer: FWD(f64)=GEM frames the GTC FORWARDED to the
		 * PON-IP (0x404c/0x4050) vs A_deenc(=de-encap'd). media_sts(0x1bf0c058) bit18
		 * = internal DS-GMII FORCELINK (stock ~0x106e8400). de-encap>FWD => GTC drops;
		 * FWD>0 & C_sram flat => PON-IP rejects (descriptor base or DS-GMII down). */
		seq_printf(s, "ds_fwd: FWD(f%u)=%u FWD(f0)=%u | media_sts=0x%08x (bit18 link=%u) gmii_en=%u\n",
			   GPON_OMCC_FLOW, gpon_gem_ds_fwd_cnt(GPON_OMCC_FLOW),
			   gpon_gem_ds_fwd_cnt(0),
			   pi_rd(PI_MEDIA_STS_DS), (pi_rd(PI_MEDIA_STS_DS) >> 18) & 1,
			   (pi_rd(PI_IO_CMD_0_DS) >> 5) & 1);
		/* Read-back the DS-engine enables (a later reset may have cleared them): ctl_ds
		 * expect 0x81 (CFG_PBUF_EN bit0 + bit7), io0_ds expect 0x90081070 (GMII_RX_EN bit5
		 * + GMII_TX_EN bit4 must be set). */
		seq_printf(s, "ds_en: ctl_ds(0xa0ac)=0x%08x io0_ds(0xd434)=0x%08x io1_ds(0xd438)=0x%08x\n",
			   pi_rd(PI_PONIP_CTL_DS), pi_rd(PI_IO_CMD_0_DS), pi_rd(PI_IO_CMD_1_DS));
		seq_printf(s, "ds_nic: cfg_ds(0xc04c)=0x%08x[RX_SID=%u] rxcfg_ds(0xc044)=0x%08x media_ds(0xc058)=0x%08x rxfdp_ds(0xd3f0)=0x%08x\n",
			   pi_rd(PI_CFG_DS), pi_rd(PI_CFG_DS) & 0x7f, pi_rd(PI_RX_CFG_DS),
			   pi_rd(PI_MEDIA_STS_DS), pi_rd(PI_RXFDP1_DS));
		/* US-NIC. */
		seq_printf(s, "us_nic: cfg_us(0x%05x)=0x%08x[RX_SID=%u] ctl_us(0x%05x)=0x%08x io0_us(0x%05x)=0x%08x io1_us(0x%05x)=0x%08x rxfdp_us(0x%05x)=0x%08x cnt_mask_us[omcc](0x%05x)=0x%08x\n",
			   PI_CFG_US, pi_rd(PI_CFG_US), pi_rd(PI_CFG_US) & 0x7f,
			   PI_PONIP_CTL_US, pi_rd(PI_PONIP_CTL_US),
			   PI_IO_CMD_0_US, pi_rd(PI_IO_CMD_0_US),
			   PI_IO_CMD_1_US, pi_rd(PI_IO_CMD_1_US),
			   PI_RXFDP1_US, pi_rd(PI_RXFDP1_US),
			   PI_CNT_MASK_US_WORD(0, GPON_OMCC_FLOW),
			   pi_rd(PI_CNT_MASK_US_WORD(0, GPON_OMCC_FLOW)));
		/* US-NIC per-group RX SID counters: good>0 confirms a CPU-injected US OMCI frame
		 * reached the US-NIC and matched THIS CHIP's OMCC SID, bad>0 is a SID mismatch. */
		seq_printf(s, "us_rxsid[grp0..4]: good=%u/%u/%u/%u/%u bad=%u  (enrolled group is 0)\n",
			   pi_rd(PI_RX_SID_GOOD_CNT_US),
			   pi_rd(PI_RX_SID_GOOD_CNT_US + 1 * PI_SID_CNT_GROUP_STRIDE),
			   pi_rd(PI_RX_SID_GOOD_CNT_US + 2 * PI_SID_CNT_GROUP_STRIDE),
			   pi_rd(PI_RX_SID_GOOD_CNT_US + 3 * PI_SID_CNT_GROUP_STRIDE),
			   pi_rd(PI_RX_SID_GOOD_CNT_US + 4 * PI_SID_CNT_GROUP_STRIDE),
			   pi_rd(PI_RX_SID_BAD_CNT_US));
		/* THE SPLIT THIS BOARD'S OPEN FAULT NEEDS: switch->PON-IP ingress
		 * (rx) beside PON->OLT egress (tx), for the same enrolled SID.  See
		 * PI_TX_SID_CNT_US for how to read the pair. */
		seq_printf(s, "us_sidcnt[grp0]: rx=%u tx=%u  (SID %u enrolled in CNT_MASK_US group 0)\n",
			   (u32)pi_rd(PI_RX_SID_CNT_US), (u32)pi_rd(PI_TX_SID_CNT_US),
			   GPON_OMCC_FLOW);
		/* The old "these bus-abort, never read them" note about PI_PKT_*_CNT_US/DS is
		 * OVERTAKEN, and corrected rather than deleted because it was true once. */
		seq_printf(s, "us_arm: media_us(0x4058)=0x%08x io0_us(0x5434)=0x%08x gemus_map%u=0x%08x sidvld=0x%08x s2q=0x%08x s2q%u=%lu omcicfg=0x%08x\n",
			   pi_rd(PI_MEDIA_STS_US), pi_rd(PI_IO_CMD_0_US),
			   GPON_OMCC_FLOW,
			   gpon_rd(GPON_GEM_US_PORT_MAP + GPON_OMCC_FLOW * GEM_US_PORT_MAP_STRIDE),
			   pi_rd(PI_PON_SIDVALID + (GPON_OMCC_FLOW / 32u) * 4u),
			   pi_rd(PI_PON_SID2QID + (GPON_OMCC_FLOW / 4u) * PI_SID2QID_STRIDE),
			   GPON_OMCC_FLOW,
			   (pi_rd(PI_PON_SID2QID + (GPON_OMCC_FLOW / 4u) * PI_SID2QID_STRIDE)
			    >> ((GPON_OMCC_FLOW % 4u) * 7u)) & 0x7fUL,
			   pi_rd(PI_PON_OMCI_CFG));
		/* sched64: the OMCC queue's drain-side witnesses on one line. */
		{
			/* The word is the OMCC SID's and the latch is its own register: this dump
			 * used SID 64's word and reached the latch as OVER_STS+0x14, both RTL9602C
			 * facts. */
			unsigned int ow = (GPON_OMCC_FLOW / 32u) * 4u;
			unsigned int ob = GPON_OMCC_FLOW % 32u;

			seq_printf(s, "sched64: total_pg=%u over_sts%u=%u over_latch%u=%u bank_underfl=%u dis_dbru_latch=%u [over w0/1/2=%08x/%08x/%08x latch=%08x schopt=%08x gemintr=%08x]\n",
				   pi_rd(PI_PONIP_TOTAL_PAGE_CNT_US) & 0x1fffu,
				   GPON_OMCC_FLOW,
				   (pi_rd(PI_PONIP_SID_OVER_STS + ow) >> ob) & 1u,
				   GPON_OMCC_FLOW,
				   (pi_rd(PI_PONIP_SID_OVER_LATCH_STS + ow) >> ob) & 1u,
				   gpon_rd(GPON_GEM_US_INTR_STS) & 1u,
				   (pi_rd(PI_PON_SCH_OPT) >> 19) & 1u,
				   pi_rd(PI_PONIP_SID_OVER_STS), pi_rd(PI_PONIP_SID_OVER_STS + 4),
				   pi_rd(PI_PONIP_SID_OVER_STS + 8),
				   pi_rd(PI_PONIP_SID_OVER_LATCH_STS + ow), pi_rd(PI_PON_SCH_OPT),
				   gpon_rd(GPON_GEM_US_INTR_STS));
		}
		/* feed64: the US-feed / framer witnesses. */
		seq_printf(s, "feed64: dsc_sts=0x%08x[sram_used=%u dram_used=%u] sstart(0x5200)=%u feed_cnt=%u\n",
			   pi_rd(PI_PON_DSC_STS_US), pi_rd(PI_PON_DSC_STS_US) & 0x1fffu,
			   (pi_rd(PI_PON_DSC_STS_US) >> 16) & 0x1fffu,
			   gpon_rd(GPON_GTC_US_PROC_MODE) & 1u, gpon_us_feed_rearm_cnt);
		/* usdram: the AUTHORITATIVE US SRAM->DRAM staging state -- the drain is
		 * HW-autonomous, so stalled staging is a DRAM-config fault, not a missing kick. */
		seq_printf(s, "usdram: usage(0x20ec)=0x%08x[pipe_vld=%u] mstbase(0x20e8)=0x%08x dsccfg(0x215c)=0x%08x runout(0x20e0)=0x%08x ponipctl(0x20d8)=0x%08x[pbuf_en=%u]\n",
			   pi_rd(PI_PON_DSC_USAGE_US), (pi_rd(PI_PON_DSC_USAGE_US) >> 31) & 1u,
			   pi_rd(PI_IP_MSTBASE_US), pi_rd(PI_PON_DSC_CFG_US), pi_rd(PI_DSCRUNOUT_US),
			   pi_rd(PI_PONIP_CTL_US), pi_rd(PI_PONIP_CTL_US) & 1u);
		/* usintr: the GPON interrupt latch state -- the discriminator for an
		 * HW-event-latched FSM state a write-diff cannot see. */
		seq_printf(s, "usintr: top[mask0x40=0x%08x sts0x44=0x%08x] gtcus[dlt=0x%08x mask=0x%08x sts=0x%08x] gemus[dlt=0x%08x mask=0x%08x sts=0x%08x] svc_cnt=%u\n",
			   gpon_rd(GPON_INTR_MASK), gpon_rd(GPON_INTR_STS),
			   gpon_rd(GPON_GTC_US_INTR_DLT), gpon_rd(GPON_GTC_US_INTR_MASK), gpon_rd(GPON_GTC_US_INTR_STS),
			   gpon_rd(GPON_GEM_US_INTR_DLT), gpon_rd(GPON_GEM_US_INTR_MASK), gpon_rd(GPON_GEM_US_INTR_STS),
			   gpon_us_intr_svc_cnt);
		/* PON-IP OMCI packet counters. */
		seq_printf(s, "omci_pi: rx=%u drop=%u crcerr=%u ustx=%u trapcfg=0x%08x cpu_tx=%u cpu_drop=%u  (swcore OMCI block @0x%05x, PON_TRAP_CFG @0x%05x -- PER-CHIP)\n",
			   sw_rd(OMCI_RX_PKT_CNT), sw_rd(OMCI_DROP_PKT_CNT), sw_rd(OMCI_CRC_ERROR_PKT_CNT),
			   sw_rd(OMCI_TX_PKT_CNT), sw_rd(PON_TRAP_CFG),
			   rtl9602c_eth_omci_tx_dirty(), rtl9602c_eth_omci_tx_dropped(),
			   swc->omci_cnt, swc->pon_trap_cfg);
		/* The UNGATED US-NIC ingress witness, printed beside the two gated ones. */
		seq_printf(s, "us_nic_cnt: rx_ok=%u tx_ok=%u err=%u miss=%u  (PI 0x04010/14/18, UNGATED)\n",
			   (u32)(pi_rd(PI_PKT_OK_CNT_US) & 0xffff),
			   (u32)((pi_rd(PI_PKT_OK_CNT_US) >> 16) & 0xffff),
			   (u32)pi_rd(PI_PKT_ERR_CNT_US), (u32)pi_rd(PI_PKT_MISS_CNT_US));
		/* GTC upstream grant accounting: if the ONU transmits ANY upstream GEM on
		 * the OLT's BWMAP grants these climb. */
		seq_printf(s, "us_tx: ploam_acpt(0x119c)=%u bwm_acpt(0x11b0)=%u bwm_fail(0x11a4)=%u bwm_inv(0x11a8)=%u | us_onu_id=%u ds_cfg(0x1014)=0x%08x\n",
			   gpon_rd(GPON_GTC_DS_MISC_CNTR_PLOAM_ACPT), gpon_bwm_acpt_since(&gpon_bwm_acpt_us_tx_last),
			   gpon_rd(GPON_GTC_DS_MISC_CNTR_BWM_FAIL), gpon_rd(GPON_GTC_DS_MISC_CNTR_BWM_INV),
			   (gpon_rd(GPON_GTC_US_ONU_ID) >> 8) & 0xff, gpon_rd(GPON_GTC_DS_CFG));
		/* Alloc CAM read-back: T-CONT 16 must hold alloc 0x400 (HIT) for the GTC to
		 * accept the OLT's operational BWMAP grant on that alloc-id. */
		{
			int a16 = gpon_alloc_cam_read(16);
			u8 t;

			if (a16 < 0)
				seq_printf(s, "us_alloc: tc16=READ-FAILED rc=%d", a16);
			else
				seq_printf(s, "us_alloc: tc16=alloc0x%x hit%u", a16 & 0xfff, !!(a16 & BIT(16)));
			for (t = 0; t < 32; t++) {	/* every other bound entry: one alloc, one T-CONT */
				int a = t == 16 ? 0 : gpon_alloc_cam_read(t);

				if (a > 0 && (a & BIT(16)))
					seq_printf(s, " tc%u=alloc0x%x", t, a & 0xfff);
			}
			seq_putc(s, '\n');
		}
		/* bwmap: what the GTC BWMAP capture engine holds -- which T-CONT the OLT's grants
		 * RESOLVE TO, and whether we ever configured it. */
		{
			u32 en = pi_rd(PI_PON_TCONT_EN);
			int i, nvalid = 0;

			gpon_wr(GPON_BWMAP_CTRL, gpon_rd(GPON_BWMAP_CTRL) | (1u << 15));	/* CAP_EN arm */
			seq_printf(s, "bwmap: ctrl(0x200c)=0x%08x sts(0x2010)=0x%08x[OVERFL=%lu] tcont_en=0x%08x alloc[0..2]=%08x/%08x %08x/%08x %08x/%08x\n",
				   gpon_rd(GPON_BWMAP_CTRL), gpon_rd(GPON_BWMAP_STS),
				   (gpon_rd(GPON_BWMAP_STS) >> 8) & 1UL, en,
				   /* allocation i = words 2i, 2i+1 of the 256-word array;
				    * word 0 is spelled as the base so the alias guard keeps
				    * its gpon_rd() window evidence for GPON_BWMAP_DATA */
				   gpon_rd(GPON_BWMAP_DATA), gpon_rd(BWMAP_DATA(1)),
				   gpon_rd(BWMAP_DATA(2)), gpon_rd(BWMAP_DATA(3)),
				   gpon_rd(BWMAP_DATA(4)), gpon_rd(BWMAP_DATA(5)));

			/* 32 allocations is what the vendor's own readers walk, of
			 * the 128 the address space holds; entries past 32 are
			 * never exercised by any vendor code, so we do not invent a
			 * meaning for them. */
			for (i = 0; i < 32; i++) {
				u32 w0 = gpon_rd(BWMAP_DATA(2 * i));	/* 8-byte allocation i */
				u32 w1 = gpon_rd(BWMAP_DATA(2 * i + 1));
				u8 tc, dmp[9];

				if (!(w0 & BIT(23)))		/* VALID */
					continue;
				nvalid++;
				tc = (u8)(w0 & 0x1f);
				if (en & BIT(tc))		/* configured: fine */
					continue;

				/* The dump is the whole allocation plus the
				 * bitmap it was judged against, so the line is
				 * self-contained: entry index, both captured
				 * words big-endian, and tcont_en. */
				dmp[0] = (u8)i;
				dmp[1] = (u8)(w0 >> 24); dmp[2] = (u8)(w0 >> 16);
				dmp[3] = (u8)(w0 >> 8);  dmp[4] = (u8)w0;
				dmp[5] = (u8)(en >> 24); dmp[6] = (u8)(en >> 16);
				dmp[7] = (u8)(en >> 8);  dmp[8] = (u8)en;
				gpon_unsup_report("bwmap_tcont", GPON_UNSUP_RANGE,
						  tc, "a-tcont-set-in-tcont_en",
						  dmp, sizeof(dmp));
				seq_printf(s, "bwmap_grant: entry%d -> T-CONT %u NOT in tcont_en=0x%08x (w0=%08x w1=%08x)\n",
					   i, tc, en, w0, w1);
			}
			seq_printf(s, "bwmap_scan: %d valid allocation(s) of 32 examined\n",
				   nvalid);
		}
		/* US GTC emission breakdown: PLOAM (idx2 cpu / idx3 auto) against GEM (idx4 byte /
		 * idx1 dbru), plus the per-T-CONT idle-GEM byte counter. */
		seq_printf(s, "us_gtc: ploam_cpu=%u ploam_auto=%u | gem_byte=%u gem_dbru=%u | idle16=%u/%u idle8=%u gemus_omcc(f%u)=%u/%u gem2=%u(0x6810) | us_cfg=0x%04x pti=0x%08x\n",
			   gpon_us_misc_cnt(2), gpon_us_misc_cnt(3),
			   gpon_us_misc_cnt(4), gpon_us_misc_cnt(1),
			   gpon_rd(TCONT_IDLE_STAT(16)), gpon_rd(TCONT_IDLE_STAT(16) + 4),
			   gpon_rd(TCONT_IDLE_STAT(8)),
			   (unsigned int)GPON_OMCC_FLOW,
			   gpon_rd(GEM_US_STAT(GPON_OMCC_FLOW)),
			   gpon_rd(GEM_US_STAT(GPON_OMCC_FLOW) + 4),
			   gpon_rd(GEM_US_STAT(2)),
			   gpon_rd(GPON_GTC_US_CFG), gpon_rd(GPON_GEM_US_PTI_CFG));
		/* GEM_US_BYTE_STAT full scan (base 0x6800, stride 8): which flow does the
		 * port-2 OMCI actually land on? Non-zero on flow!=64 => SID-stamp/SID2QID
		 * misroute; all-zero => the US-NIC drops it before any flow (ingest gap). */
		{
			int f, n = 0; char gbuf[220];
			for (f = 0; f < 128 && n < 200; f++) {
				u32 gv = gpon_rd(GPON_GEM_US_BYTE_STAT + f * 8);
				if (gv)
					n += scnprintf(gbuf + n, sizeof(gbuf) - n, " f%d=%u", f, gv);
			}
			seq_printf(s, "gemus_scan:%s\n", n ? gbuf : " (all flows 0)");
		}
		/* US-scheduler readback: did the gpon_install_tcont writes actually LAND, or were
		 * they write-protected or at the wrong offset? */
		seq_printf(s, "us_sched: pirQ%u=0x%08x cirQ%u=0x%08x tcont_en=0x%08x qmapT%u=0x%08x wfqtypeQ%u=0x%08x wfqwtQ%u=0x%08x drn=0x%08x sch_ctrl=0x%08x[PIR_DROP=%lu]\n",
			   (unsigned int)GPON_OMCC_PHYS_QID,
			   pi_rd(PI_PON_QID_PIR_RATE + GPON_OMCC_PHYS_QID * PI_QID_RATE_STRIDE),
			   (unsigned int)GPON_OMCC_PHYS_QID,
			   pi_rd(PI_PON_QID_CIR_RATE + GPON_OMCC_PHYS_QID * PI_QID_RATE_STRIDE),
			   pi_rd(PI_PON_TCONT_EN),
			   (unsigned int)GPON_OMCC_TCONT,
			   pi_packed_get(PI_PON_SCH_QMAP, GPON_OMCC_TCONT, swc->sch_qmap_bits),
			   (unsigned int)GPON_OMCC_PHYS_QID,
			   pi_packed_get(PI_PON_WFQ_TYPE, GPON_OMCC_PHYS_QID, 1),
			   (unsigned int)GPON_OMCC_PHYS_QID,
			   pi_packed_get(PI_PON_WFQ_WEIGHT, GPON_OMCC_PHYS_QID, 10),
			   pi_rd(PI_DRN_CMD),
			   pi_rd(PI_PON_SCH_CTRL), (pi_rd(PI_PON_SCH_CTRL) >> 18) & 1UL);
		seq_printf(s, "meter: applied=%u owed=%u failed=%u\n",
			   luna_meter.applied, luna_meter.owed, luna_meter.failed);
		/* SID page-occupancy probe, an OLT-INDEPENDENT verify of the descriptor sideband:
		 * MAX_PAGE_CNT for the OMCC SID is non-zero iff an OMCI frame was ever classified
		 * and enqueued to its physical queue. */
		{
			u32 pc;
			int prc = pi_sid_page_cnt(GPON_OMCC_FLOW, &pc);

			seq_printf(s, "sidpage_omcc: used=%u max=%u (max>0 = OMCI ENQUEUED to the OMCC queue) [r255c=0x%08x r2564=0x%08x poll=%d]\n",
				   pc & 0x1fff, (pc >> 16) & 0x1fff, pi_rd(PI_PONIP_DBG_CTRL_US), pc, prc);
		}
		/* Data-flow US datapath witness. */
		{
			u32 pc1;
			int prc1;
			u32 s2q1 = (pi_rd(PI_PON_SID2QID) >> ((GPON_DATA_FLOW % 4) * 7)) & 0x7fu;
			u32 svl1 = (pi_rd(PI_PON_SIDVALID) >> GPON_DATA_FLOW) & 1u;

			/* Same strobe as sidpage_omcc above, different SID: one helper.
			 * pgpoll= is NEW and is the helper's rc -- this site used to
			 * compute the poll count and THROW IT AWAY, so a wedged strobe
			 * printed a stale pgbank1 that read exactly like a fresh one. */
			prc1 = pi_sid_page_cnt(GPON_DATA_FLOW, &pc1);
			/* `q32_idle` was REMOVED here (2026-09-10) and the removal is the repair. */
			seq_printf(s, "data1: s2q[1]=%u sidvld[1]=%u usmap1(0x%05x)=0x%x usbyte1(0x%05x)=%u pgbank1_used=%u max=%u pgpoll=%d\n",
				   s2q1, svl1,
				   GPON_GEM_US_PORT_MAP + GPON_DATA_FLOW * GEM_US_PORT_MAP_STRIDE,
				   gpon_rd(GPON_GEM_US_PORT_MAP + GPON_DATA_FLOW * GEM_US_PORT_MAP_STRIDE),
				   GEM_US_STAT(GPON_DATA_FLOW),
				   gpon_rd(GEM_US_STAT(GPON_DATA_FLOW)),
				   pc1 & 0x1fff, (pc1 >> 16) & 0x1fff,
				   prc1);
		}
		/* CAM read-back: does the DS GEM CAM actually map gem->flow 64 at runtime?
		 * e64 should read gem=2 (the OMCC) HIT=1; traffic_cfg[64] should be 0x4. */
		{
			int c64 = gpon_ds_cam_read(GPON_OMCC_FLOW), c0 = gpon_ds_cam_read(0);
			int c1 = gpon_ds_cam_read(GPON_DATA_FLOW);

			if (c64 < 0 || c0 < 0 || c1 < 0)
				seq_printf(s, "ds_cam: READ-FAILED e%u=%d e0=%d e%u=%d\n",
					   GPON_OMCC_FLOW, c64, c0, GPON_DATA_FLOW, c1);
			else
				seq_printf(s, "ds_cam: e%u=gem%u hit%u tcfg=0x%x | e0=gem%u hit%u | e%u(data)=gem%u hit%u tcfg=0x%x\n",
					   GPON_OMCC_FLOW, c64 & 0xfff, !!(c64 & BIT(16)),
					   gpon_rd(GPON_GTC_DS_TRAFFIC_CFG +
						   GPON_OMCC_FLOW * DS_TRAFFIC_CFG_STRIDE) & 0x1f,
					   c0 & 0xfff, !!(c0 & BIT(16)),
					   GPON_DATA_FLOW, c1 & 0xfff, !!(c1 & BIT(16)),
					   gpon_rd(GPON_GTC_DS_TRAFFIC_CFG + GPON_DATA_FLOW * 4) & 0x1f);
		}
#ifdef CONFIG_GPON_GEM_DIAG
		{
			struct gpon_gem_mc_diag mc = {
				.flow = GPON_MCAST_FLOW, .cam = gpon_ds_cam_read(GPON_MCAST_FLOW),
				.tcfg = gpon_rd(GPON_GTC_DS_TRAFFIC_CFG + GPON_MCAST_FLOW * DS_TRAFFIC_CFG_STRIDE) & 0x1f,
				.mc_cfg = gpon_rd(GPON_GEM_DS_MC_CFG),
				.filter_depth = luna_gpon_chip.gtc.gem_ds_mc_idx_mask + 1,
			};
			char line[128];
			unsigned long flags;

			mc.filter_hits = gpon_gem_diag_cam_hits(gpon_ds_mc_filter_read, mc.filter_depth);
			gpon_gem_ds_rx_cnt(GPON_MCAST_FLOW);	/* folds the pending count in */
			spin_lock_irqsave(&gpon_ind_lock, flags);
			mc.rx_total = luna_mcast_flow_rx_total;
			spin_unlock_irqrestore(&gpon_ind_lock, flags);
			gpon_gem_diag_mc_line(&mc, line, sizeof(line));
			seq_printf(s, "%s\n", line);
		}
#endif
	}
	/* Full per-flow de-encap sweep: does ANY flow de-encapsulate a GEM frame?
	 * If some flow > 0 => the OLT IS sending de-encodable GEM (find the OMCI
	 * flow). If NONE => frames arrive but de-encap is globally not happening
	 * (gem-port CAM / OMCI not classifying), or the OLT sends only idle GEM. */
	{
		int f, n = 0;

		seq_printf(s, "ds_deenc_sweep:");
		for (f = 0; f < 128; f++) {
			u32 v = gpon_gem_flow_cnt(f, 0);

			if (v && v != 0xffffffffu) {
				seq_printf(s, " f%d=%u", f, v);
				n++;
			}
		}
		seq_printf(s, "%s\n", n ? "" : " (NONE de-encap)");
	}
	/* The "operational" reference values are Board C's (RTL9602C) -- printing
	 * them beside another chip's reading invites a diff that means nothing, so
	 * they appear only on the chip they were measured on. Where the chip
	 * declares no IO_GPIO_EN the words are not read at all. */
	if (SOC_IO_GPIO_EN)
		seq_printf(s, "io: io_mode_en=0x%08x@0x%05x gpio_en0=0x%08x gpio_en1=0x%08x%s\n",
			   sw_rd(SOC_IO_MODE_EN), swc->io_mode_en,
			   sw_rd(SOC_IO_GPIO_EN), sw_rd(SOC_IO_GPIO_EN + 4),
			   swc == &gpon_swc_9602c
				? "  (operational 0x12050/0x40202006/0x819)" : "");
	else
		seq_printf(s, "io: io_mode_en=0x%08x@0x%05x gpio_en=n/a (%s declares no optical GPIO pad map)\n",
			   sw_rd(SOC_IO_MODE_EN), swc->io_mode_en, swc->chip);
	seq_printf(s, "io: oem_en(bit%u)=%d i2c_en_bus0(bit%u)=%d\n",
		   swc->io_oem_en, !!(sw_rd(SOC_IO_MODE_EN) & IO_OEM_EN),
		   swc->io_i2c_en_bus0,
		   !!(sw_rd(SOC_IO_MODE_EN) & (1u << swc->io_i2c_en_bus0)));

	/*
	 * SerDes RX/analog readback against the known-good O5 values with light
	 * present. Mismatches here explain an RX that will not lock.
	 */
	seq_printf(s, "sds: dig00=0x%08x dig1d=0x%08x  (golden 0xf30 / 0x1c000)\n",
		   sw_rd(WSDS_DIG_00), sw_rd(WSDS_DIG_1D));
	seq_printf(s, "sds: com03=0x%08x com26=0x%08x ",
		   sw_rd(SDS_ANA_COM_REG03), sw_rd(SDS_ANA_COM_REG26));
	if (SDS_ANA_GPON_REG42)
		seq_printf(s, "gpon42=0x%08x", sw_rd(SDS_ANA_GPON_REG42));
	else
		seq_puts(s, "gpon42=n/a");
	seq_printf(s, " dig18=0x%08x@0x%05x\n", sw_rd(WSDS_DIG_18), swc->wsds_dig_18);
	/* THE ONE LINE THAT SAYS WHETHER optic_los IS SAMPLED OR FORCED. */
	{
		u32 d18 = sw_rd(WSDS_DIG_18);

		seq_printf(s, "optic_los_src: %s (dig18 frc=%d frcv=%d sel_epon=%d ben_oe=%d)\n",
			   (d18 & WSDS_FRC_OPTIC_LOS) ? "FORCED -- the pad is NOT being sampled"
						      : "the pad (sampled)",
			   !!(d18 & WSDS_FRC_OPTIC_LOS), !!(d18 & WSDS_FRCV_OPTIC_LOS),
			   !!(d18 & WSDS_OPTIC_LOS_SEL_EPON), !!(d18 & BIT(12)));
	}
	seq_printf(s, "sds: misc00=0x%08x misc01=0x%08x misc02=0x%08x fib21=0x%08x\n",
		   sw_rd(SDS_ANA_MISC_REG00), sw_rd(SDS_ANA_MISC_REG01),
		   sw_rd(SDS_ANA_MISC_REG02), sw_rd(FIB_EXT_REG21));
	/* TX-path verification: confirm my TX serializer writes actually landed. */
	seq_printf(s, "sds_tx: cfg=0x%08x com22_txamp=0x%08x reg24=0x%08x dig1e_d2a=0x%08x dig02_pdben=0x%08x dig03_txdis=0x%08x forceben=0x%08x\n",
		   sw_rd(SDS_CFG), sw_rd(SDS_ANA_COM_REG22), sw_rd(SDS(0x225e0)),
		   sw_rd(SDS(0x220a8)), sw_rd(WSDS_DIG_02), sw_rd(WSDS_DIG_03), sw_rd(SDS(0x220e4)));
	if (SDS_FIB_STATUS) {
		u32 fibsts = sw_rd(SDS_FIB_STATUS);

		seq_printf(s, "sds: fib_status=0x%08x@0x%05x (sds_sdet=%u fib100_sdet=%u link_ok=%u) fib_reg16=0x%08x@0x%05x\n",
			   fibsts, swc->sds_fib_status, !!(fibsts & SDS_FIB_SDS_SDET),
			   !!(fibsts & BIT(2)), !!(fibsts & BIT(4)),
			   sw_rd(FIB_REG16), swc->fib_reg16);
	} else {
		seq_printf(s, "sds: fib_status=n/a (%s declares no SDS_FIB_STATUS in this driver)\n",
			   swc->chip);
	}
	/* The probe's own cache is subject to the same rule as the live reads: these
	 * five come from bosa_probe(), which reads the RTL8290B pages, so on a module
	 * that does not carry them they are the same phantom. */
	if (bosa_regs_live())
		seq_printf(s, "bosa: rtl8290b num=0x%04x vid=0x%02x w41=0x%02x ctrl2=0x%02x status2=0x%02x\n",
			   bosa_id_num, bosa_id_vid, bosa_w41, bosa_ctrl2,
			   bosa_status2);
	else
		seq_puts(s, "bosa: n/a -- the RTL8290B chip-ID read did not complete, so nothing this driver holds about that device is a reading\n");
	seq_printf(s, "fsm: state=O%u onu_id=%u sn_tx=%u ds_rx=%u sds_sync=%u ticks=%u sn=%*phN\n",
		   gpon_fsm_state, luna_ploam.onu_id, luna_ploam.sn_tx, gpon_ds_rx,
		   gpon_sds_synced, gpon_fsm_ticks, 8, gpon_sn_bytes);
	/* Live BOSA laser-emission status: R30 (txsd/valid/apc-done/mpd-fault),
	 * R33 bias-DAC readback (nonzero => bias driven), R32 mod, FAULT_STATUS. */
	if (!bosa_regs_live()) {
		char idbuf[16];

		if (bosa_id_num < 0)
			strscpy(idbuf, "COULD NOT ASK", sizeof(idbuf));
		else
			scnprintf(idbuf, sizeof(idbuf), "0x%04x", bosa_id_num);
		seq_printf(s, "bosa_regs: n/a -- this module exposes no RTL8290B register interface (chip id %s, want 0x8290; I2C slaves 0x54/0x55 do not answer). The RTL8290B-derived lines are SUPPRESSED rather than printed as values.\n",
			   idbuf);
	} else {
		int r30 = bosa_read_reg(0x31e), r33 = bosa_read_reg(0x321);
		int r32 = bosa_read_reg(0x320), fault = bosa_read_reg(0x389);

		seq_printf(s, "bosa_tx: R30=0x%02x txsd=%d valid=%d apc_done=%d mpd_vhi=%d mpd_vlo=%d bias=0x%02x mod=0x%02x fault=0x%02x\n",
			   r30 & 0xff, !!(r30 & BIT(6)), !!(r30 & BIT(5)),
			   !!(r30 & BIT(7)), !!(r30 & BIT(3)), !!(r30 & BIT(2)),
			   r33 & 0xff, r32 & 0xff, fault & 0xff);
	}
	/* Fibre optical power. */
	{
		/* RX optical power: the live RSSI ADC byte at 0x311 (slave 0x55) tracks the optic
		 * -- bench-confirmed against the 5 dB attenuator: code 0x3a. */
		/* only an RTL8290B is read: a foreign module is not polled over I2C */
		bool live = bosa_regs_live();
		int rxc = live ? bosa_read_reg(0x311) & 0xff : 0;	/* raw 8-bit RSSI tap: kept as instrument */
		u32 rx_code = live ? bosa_rx_code() : BOSA_RX_CODE_NA;
		u32 rssi_uv = live ? bosa_rssi_uv() : 0;		/* ratiometric fraction*10000, info */
		int txw = live ? bosa_read16_median(0x166) : -1;
		char cdbm_s[16];

		/* Same rule as the "fiber:" line: a chain that produced no reading
		 * prints n/a, never the -4000 floor. */
		if (rx_code == BOSA_RX_CODE_NA)
			strscpy(cdbm_s, "n/a", sizeof(cdbm_s));
		else
			scnprintf(cdbm_s, sizeof(cdbm_s), "%d",
				  bosa_code_to_cdbm(rx_code));
		if (bosa_regs_live()) {
			seq_printf(s, "optic_rx_raw: 0x%02x optic_rx_cdbm: %s optic_tx_raw: 0x%04x\n",
				   rxc, cdbm_s, txw & 0xffff);
			seq_printf(s, "optic_env:   temp_dc=%d bias_ua=%u tx_cdbm=%d\n",
				   bosa_temp_dc(), bosa_bias_ua(), bosa_tx_power_cdbm());
		} else {
			bosa_a2h_show(s);
		}
		/* The module's OWN optical monitor, raw, beside the derived dBm --
		 * the witness that is independent of the SoC pad mux and the SerDes.
		 * Printed unconditionally so the raw words are visible even when the
		 * conversion declines to produce a number. */
		{
			int a2h = bosa_i2c_read8(0x51, 104);
			int a2l = bosa_i2c_read8(0x51, 105);
			s32 a2c = bosa_rx_power_sff8472_cdbm();
			char a2s[16];

			if (a2c == BOSA_RX_CDBM_NA)
				strscpy(a2s, "n/a", sizeof(a2s));
			else
				scnprintf(a2s, sizeof(a2s), "%d.%02ddBm", a2c / 100,
					  (a2c < 0 ? -a2c : a2c) % 100);
			seq_printf(s, "optic_a2:    rx_pwr_raw=%02x%02x (0.1uW) -> %s  [SFF-8472 A2 slave 0x51 b104/105 -- %s]\n",
				   a2h < 0 ? 0xff : a2h & 0xff,
				   a2l < 0 ? 0xff : a2l & 0xff, a2s,
				   bosa_regs_live() ? "an RTL8290B page nothing refreshes, NOT a reading" :
				   "the MODULE's own monitor");
			/* The rest of the same page, and on a module with no RTL8290B register
			 * interface it is the ONLY optical witness there is: b96/97 temperature,
			 * b98/99 Vcc, b100/101 TX bias, b102/103 TX power. */
			{
				int k, b[8];
				char t[8][8];

				for (k = 0; k < 8; k++) {
					b[k] = bosa_i2c_read8(0x51, 96 + k);
					if (b[k] < 0)
						strscpy(t[k], "n/a", sizeof(t[k]));
					else
						scnprintf(t[k], sizeof(t[k]), "%02x", b[k]);
				}
				seq_printf(s, "optic_a2_env: temp=%s%s vcc=%s%s tx_bias=%s%s tx_pwr=%s%s  [b96..b103, raw]\n",
					   t[0], t[1], t[2], t[3], t[4], t[5], t[6], t[7]);
			}
		}
		if (bosa_regs_live()) {
			s32 v = bosa_vmpd_mv(0x3B3);	/* one live MPD sample -> latch its taps */

			seq_printf(s, "optic_txchain: dark=%d vmpd=%d code=%u hi=%d zero=%d iavg=%02x range=%d\n",
				   bosa_vmpd_dark, v, bosa_tx_dbg_code, bosa_tx_dbg_hi,
				   bosa_tx_dbg_zero, bosa_read_reg(0x23A) & 0xff,
				   (bosa_read_reg(0x246) >> 6) & 3);
		}
		/* Full RX chain intermediates: a HW read at a known attenuation pins the exact
		 * ref-tap roles + rx_thr against the -14 dBm anchor (code 398 = 0.1uW at -14 dBm). */
		if (bosa_regs_live())
			seq_printf(s, "optic_rxchain: rssi_uv=%u code=%u cdbm=%s | adcA=%06x ref305=%06x ref314=%06x\n",
				   rssi_uv, rx_code, cdbm_s, bosa_read24(0x30e), bosa_read24(0x305), bosa_read24(0x314));
		if (bosa_regs_live())
			seq_printf(s, "optic_dbg: 30c=%02x 30d=%02x 30e=%02x 30f=%02x 310=%02x 311=%02x 312=%02x | 166=%02x 167=%02x 168=%02x 169=%02x\n",
			   bosa_read_reg(0x30c) & 0xff, bosa_read_reg(0x30d) & 0xff,
			   bosa_read_reg(0x30e) & 0xff, bosa_read_reg(0x30f) & 0xff,
			   bosa_read_reg(0x310) & 0xff, bosa_read_reg(0x311) & 0xff,
			   bosa_read_reg(0x312) & 0xff, bosa_read_reg(0x166) & 0xff,
			   bosa_read_reg(0x167) & 0xff, bosa_read_reg(0x168) & 0xff,
			   bosa_read_reg(0x169) & 0xff);
		/* ANI-G ME263 #10/#14 cached levels (OMCI 0.002 dB, 2's-comp) reported to
		 * the OLT — refreshed from the DDM words on the FSM tick. */
		seq_printf(s, "anig_rx_level: 0x%04x anig_tx_level: 0x%04x\n",
			   (u16)anig_rx_level, (u16)anig_tx_level);
	}
	/* BOSA page0 (slave 0x50) control regs — compare against the O5 operating
	 * state to find the APCDIG clock/power enable (O5 p0: 02 04 0b ff ff ff ff 0c
	 * .. 52 54 20). */
	seq_printf(s, "bosa_p0: 00=%02x 01=%02x 02=%02x 03=%02x 04=%02x 05=%02x 08=%02x 0c=%02x 10=%02x 14=%02x 18=%02x 1c=%02x\n",
		   bosa_read_reg(0x00) & 0xff, bosa_read_reg(0x01) & 0xff,
		   bosa_read_reg(0x02) & 0xff, bosa_read_reg(0x03) & 0xff,
		   bosa_read_reg(0x04) & 0xff, bosa_read_reg(0x05) & 0xff,
		   bosa_read_reg(0x08) & 0xff, bosa_read_reg(0x0c) & 0xff,
		   bosa_read_reg(0x10) & 0xff, bosa_read_reg(0x14) & 0xff,
		   bosa_read_reg(0x18) & 0xff, bosa_read_reg(0x1c) & 0xff);
	if (bosa_regs_live()) {
		seq_printf(s, "bosa_p3: 31c=%02x 31d=%02x 31f=%02x 322=%02x 323=%02x (O5 00 33 00 da 00)\n",
			   bosa_read_reg(0x31c) & 0xff, bosa_read_reg(0x31d) & 0xff,
			   bosa_read_reg(0x31f) & 0xff, bosa_read_reg(0x322) & 0xff,
			   bosa_read_reg(0x323) & 0xff);
		seq_printf(s, "bosa_p2: W54_236=%02x W56_238=%02x W57_239=%02x W61_24d=%02x W88_284=%02x (O5 19 22 2d b0 76)\n",
			   bosa_read_reg(0x236) & 0xff, bosa_read_reg(0x238) & 0xff,
			   bosa_read_reg(0x239) & 0xff, bosa_read_reg(0x24d) & 0xff,
			   bosa_read_reg(BOSA_W(88)) & 0xff);
		seq_printf(s, "bosa_apc: loop_mode=%u(0x27c[7:6]) W58_23a=%02x(iavg) W72_248=%02x(biasmax) W73_249=%02x(biasmin 0x2a) startup_err=%d fsu_settled=%d fsu_polls_left=%d ibim_evals=%u ibim_kicks=%u ibim_err=%d ibim_bias_ua=%u ibim_mod_ua=%u\n",
			   rtl8290b_loop_mode_of(bosa_get_field(0x27c, 0xff)), bosa_read_reg(0x23a) & 0xff,
			   bosa_read_reg(0x248) & 0xff, bosa_read_reg(0x249) & 0xff,
			   laser_startup_res.err, laser_fsu_latched, laser_fsu_polls, laser_ibim.evals,
			   laser_ibim.kicks, laser_ibim.err, laser_ibim.bias_ua, laser_ibim.mod_ua);
	}
	/* SerDes/serializer run-state vs LIVE working-stock O5 (stock_usburst.txt golden in [..]). */
	seq_printf(s, "sds_run: 280c=%04x[3106] 281c=%04x[1359] 225a0=%04x[713] 220a8=%04x[2] 225d8=%04x[29]\n",
		   sw_rd(SDS(0x2280c)) & 0xffff, sw_rd(SDS(0x2281c)) & 0xffff,
		   sw_rd(SDS_ANA_COM_REG08) & 0xffff, sw_rd(SDS(0x220a8)) & 0xffff,
		   sw_rd(SDS_ANA_COM_REG22) & 0xffff);
	seq_printf(s, "sds_ext: 22a2c=%04x[0] 22a30=%04x[4] 22a34=%04x[326a]\n",
		   sw_rd(SDS(0x22a2c)) & 0xffff, sw_rd(SDS(0x22a30)) & 0xffff,
		   sw_rd(SDS(0x22a34)) & 0xffff);
	return 0;
}

/* FSM state exposed to /proc (defined with the FSM below). */
static void gpon_parse_sn_into(u8 *out, const char *s)
{
	if (!s || !*s)
		return;		/* nothing provisioned yet: not an error, leave `out` alone */
	if (gpon_sn_parse(s, out))
		pr_warn("gpon: ONU-SN \"%s\" is not 4 ID chars + 8 hex digits -- keeping the serial in force\n",
			s);
}

static void gpon_parse_sn(const char *s)
{
	gpon_parse_sn_into(gpon_sn_bytes, s);
}

/* True when `s` decodes to a DIFFERENT ONU-SN than the one in force.  The
 * caller uses this to decide whether a write is an identity change (re-range)
 * or a rewrite of the same serial (do nothing). */
static bool gpon_sn_differs(const char *s)
{
	u8 want[8];

	/* Match gpon_parse_sn_into()'s "leave untouched what the string does not
	 * supply" behaviour: seed from the serial in force, so a SHORT string
	 * compares as equal exactly when it leaves every byte alone. */
	memcpy(want, gpon_sn_bytes, sizeof(want));
	gpon_parse_sn_into(want, s);
	return memcmp(want, gpon_sn_bytes, sizeof(want)) != 0;
}

/* Compose and transmit a 12-byte upstream PLOAM on the given US_PLOAM_IND queue. */
static void gpon_send_cpu_ploam(u8 queue, const u8 m[12])
{
	u32 ind, full = queue == PLM_US_QUEUE_URG ? GPON_US_PLM_URG_FULL : 0;
	int i;

	if (!READ_ONCE(luna_activation_ready))
		return;

	/* The CPU US-PLOAM path has a SINGLE transmit buffer and a self-clearing ENQ bit: the HW
	 * sends the enqueued message in the next granted PLOAM slot and clears ENQ. */
	for (i = 0; i < 1000; i++) {
		if (!(gpon_rd(GPON_GTC_US_PLOAM_IND) & GPON_US_PLM_ENQ))
			break;
		udelay(5);
	}

	ind = gpon_rd(GPON_GTC_US_PLOAM_IND);
	ind &= ~((0x7u << GPON_US_PLM_TYPE_SHIFT) | GPON_US_PLM_ENQ);
	ind |= ((u32)queue << GPON_US_PLM_TYPE_SHIFT);		/* select queue, ENQ=0 */
	gpon_wr(GPON_GTC_US_PLOAM_IND, ind);

	/* Never write a FULL queue, as stock refuses (RT_ERR_GPON_PLOAM_QUEUE_FULL):
	 * the single data buffer would overwrite the message still waiting for a
	 * PLOAMu grant. Give the grants a bounded spell to drain it, else drop. */
	for (i = 0; full && (gpon_rd(GPON_GTC_US_PLOAM_IND) & full) && i < 400; i++)
		udelay(5);
	if (full && (gpon_rd(GPON_GTC_US_PLOAM_IND) & full)) {
		luna_us_ploam_full_drops++;
		pr_warn_ratelimited("luna-gpon: US PLOAM queue %u still full after 2 ms: type 0x%02x dropped\n",
				    queue, m[1]);
		return;
	}

	for (i = 0; i < 6; i++)
		gpon_wr(GPON_GTC_US_PLOAM_DATA + i * 4,
			((u32)m[2 * i] << 8) | m[2 * i + 1]);
	/* The comment said 0x13 and the expression made 0x03 (fixed 2026-09-08). */
	gpon_wr(GPON_GTC_US_PLOAM_CFG, GPON_US_PLM_CFG_REST);	/* 0x13, as stock rests */

	ind |= GPON_US_PLM_ENQ;			/* ENQ 0->1 edge: transmit */
	gpon_wr(GPON_GTC_US_PLOAM_IND, ind);
	if (queue != PLM_US_QUEUE_DYING_GASP && !gpon_ploam_us_repetitive(m[1]))
		luna_ploam_capture(GPON_OLT_US, m, GPON_PLOAM_US_LEN);

	/* DBG (ploam_tx_dbg): did the HW actually TRANSMIT this CPU PLOAM? */
	if (ploam_tx_dbg) {
		static int dbgn;
		int j, cleared = 0;
		u32 i2;

		for (j = 0; j < 400; j++) {	/* up to ~2ms */
			i2 = gpon_rd(GPON_GTC_US_PLOAM_IND);
			if (!(i2 & GPON_US_PLM_ENQ)) { cleared = 1; break; }
			udelay(5);
		}
		if (dbgn++ < 40)
			luna_log("PLM_TX q=%u enq_cleared=%d(%dus) IND=0x%08x urg_e=%d urg_f=%d nrm_e=%d nrm_f=%d cputx=%u autotx=%u\n",
				queue, cleared, j * 5, i2,
				!!(i2 & GPON_US_PLM_URG_EMPTY), !!(i2 & GPON_US_PLM_URG_FULL),
				!!(i2 & GPON_US_PLM_NRM_EMPTY), !!(i2 & GPON_US_PLM_NRM_FULL),
				gpon_us_misc_cnt(2), gpon_us_misc_cnt(3));
	}
}


/* Respond to a downstream Request_Password (0x09) with the US Password message (type 0x02, 10-octet
 * password). */
static void gpon_aes_stage_key(const u8 *key)
{
	int idx, i;

	gpon_wr(0x3010, 0x0000);			/* CFG_ACTIVE_KEY=0 (staged), REQ=0     */
	gpon_wr(0x3010, 0x8000);			/* KEY_CFG_REQ 0->1: config staged bank */
	for (idx = 0; idx < 8; idx++) {
		gpon_wr(0x3024, ((u32)key[2 * idx] << 8) | key[2 * idx + 1]);
		gpon_wr(0x3020, idx);			/* KEY_WORD_IDX=idx, KEY_WR_REQ=0       */
		gpon_wr(0x3020, idx | 0x8000);		/* KEY_WR_REQ 0->1: latch word idx      */
		for (i = 0; i < 200; i++) {		/* bounded; timeout != success          */
			if (gpon_rd(0x3020) & BIT(14))	/* KEY_WR_COMPL                         */
				break;
			udelay(5);
		}
	}
}


/* OMCI channel (OMCC) GEM datapath. */
static_assert(GPON_GEM_US_RANGE_OK(GPON_OMCC_FLOW_9602C, 1u, GEM_US_PORT_MAP_IDX_MAX),
	      "the RTL9602C OMCC flow index runs past the US port-map array");
static_assert(GPON_GEM_US_RANGE_OK(GPON_OMCC_FLOW_9603CVD, 1u, GEM_US_PORT_MAP_IDX_MAX),
	      "the RTL9603CVD OMCC flow index runs past the US port-map array");
static_assert(GPON_GEM_US_RANGE_OK(GPON_OMCC_FLOW_9607C, 1u, GEM_US_PORT_MAP_IDX_MAX),
	      "the RTL9607C OMCC flow index runs past the US port-map array");
static_assert(GPON_GEM_US_RANGE_OK(GPON_DATA_FLOW, 1u, GEM_US_PORT_MAP_IDX_MAX),
	      "the data flow index runs past the US port-map array");
/* GPON_DATA_FLOW(1) / the OLT's gem-port-id — the WAN data GEM (clean-room nas0-equivalent) —
 * are defined in luna_gpon_nic.h (shared with the eth driver's gpon0 TX descriptor). */
#define GPON_OMCC_DSQ_HIGH	2

/* Dedicated DATA T-CONT for the WAN data GEM. */
#define GPON_DATA_ALLOC		256u	/* OLT data Alloc-ID for THIS OLT (consistent; from ME262) */
static int gpon_install_tcont(u8 tcont, u16 alloc);	/* fwd: data-GEM install binds the data T-CONT */
/* fwd: the Assign_Alloc-ID handler binds the data T-CONT through it. */
static int gpon_omci_rx_cnt(void)
{
	u32 v = rtl9602c_eth_omci_rx_count();

	return v == GPON_OMCI_RX_UNAVAIL ? -1 : (int)v;
}

/* Set a `bits`-wide entry at index `idx` in the packed pi-register array based at `base`. */
void pi_packed_set(u32 base, unsigned int idx, unsigned int bits, u32 val)
{
	struct pi_packed_slot slot = pi_packed_locate(base, idx, bits);

	pi_wr(slot.reg, pi_packed_insert(pi_rd(slot.reg), &slot, val));
}

/* pi_packed_set() of `val` into every entry below n not in `keep`, each register
 * word read and written once: the same end state, a 128-entry classify table in
 * 36 accesses instead of 512 (~0.5 ms before a Configure_Port-ID's Acknowledge). */
static void pi_packed_fill(u32 base, unsigned int n, unsigned int bits, u32 val,
			   const unsigned long *keep)
{
	unsigned int i = 0;

	while (i < n) {
		struct pi_packed_slot s = pi_packed_locate(base, i, bits);
		u32 reg = s.reg, w = pi_rd(reg);

		for (; i < n && (s = pi_packed_locate(base, i, bits)).reg == reg; i++)
			if (!test_bit(i, keep))
				w = pi_packed_insert(w, &s, val);
		pi_wr(reg, w);
	}
}

/* Read the `bits`-wide entry back through the SAME locate, so a /proc readback
 * shows the TRUE value -- the old contiguous read showed the wrong SID's, which
 * is why the SID2QID mis-addressing stayed invisible across many boots. */
static u32 pi_packed_get(u32 base, unsigned int idx, unsigned int bits)
{
	struct pi_packed_slot slot = pi_packed_locate(base, idx, bits);

	return pi_packed_extract(pi_rd(slot.reg), &slot);
}

/* Faithful port of the stock PON-MAC GPON mode-set branch, run as ONE ordered block at O5. */
static void rtl9602c_ponmac_modeset_gpon(bool keep_data)
{
	DECLARE_BITMAP(keep, LUNA_CLASSIFY_SID_MAX) = { 0 };
	unsigned int i;

	/* (1) all-SID classify invalidation pre-pass, so the US-NIC resolves the
	 * OMCC SID cleanly at the re-latch, as stock does. */
	__set_bit(GPON_OMCC_FLOW, keep);
	if (keep_data) {
		__set_bit(GPON_DATA_FLOW, keep);
		if (luna_ctrl_flow_wanted())
			__set_bit(GPON_CTRL_FLOW, keep);
	}
	for (i = 0; i < LUNA_IDLE_TCONT_N; i++)
		if (luna_svc_gem[i])
			__set_bit(luna_svc_flow(i), keep);
	pi_packed_fill(PI_PON_SIDVALID, swc->classify_sid_num, 1, 0, keep);
	pi_packed_fill(PI_PON_SID2QID, swc->classify_sid_num, 7, swc->scratch_phys_qid & 0x7f, keep);

	/* (2) OMCI classify triple, in stock order (SID2QID -> SIDVALID -> OMCI_CFG). */
	pi_packed_set(PI_PON_SID2QID, GPON_OMCC_FLOW, 7, GPON_OMCC_PHYS_QID & 0x7f);
	pi_packed_set(PI_PON_SIDVALID, GPON_OMCC_FLOW, 1, 1);
	pi_field(PI_PON_OMCI_CFG, 6, 0, GPON_OMCC_FLOW);

	/* (2b) WAN data-GEM classify, re-asserted every modeset -- the all-SID loop
	 * above would otherwise wipe it, the same trap that hid the OMCC SID for ~30
	 * rounds. SID2QID is the data qid so the data US is reported to the OLT's DBA
	 * on the data Alloc; the legacy path rides the OMCC's T-CONT 16. */
	if (keep_data) {
		pi_packed_set(PI_PON_SID2QID, GPON_DATA_FLOW, 7,
			      luna_data_qid & 0x7f);
		pi_packed_set(PI_PON_SIDVALID, GPON_DATA_FLOW, 1, 1);
		if (luna_ctrl_flow_wanted()) {
			pi_packed_set(PI_PON_SID2QID, GPON_CTRL_FLOW, 7,
				      (luna_data_qid + 1) & 0x7f);
			pi_packed_set(PI_PON_SIDVALID, GPON_CTRL_FLOW, 1, 1);
		}
	}

	/* (3) PON-port + CPU-port RX_SPC: accept the sub-64B OMCI frame. Both the
	 * ports and the per-port stride are this chip's -- see SW_P_MISC_PORT(). */
	sw_field(SW_P_MISC_PORT(swc->sw, swc->sw->pon_port), 2, 2, 1);
	sw_field(SW_P_MISC_PORT(swc->sw, swc->sw->cpu_port), 2, 2, 1);

	/* (4) GMII re-latch: pulse GMII_RX_EN off->on so the US-NIC RX engine latches
	 * the now-complete SID classify table. This is the edge that was missing. */
	pi_wr(PI_IO_CMD_0_US, 0x90101050u);	/* GMII off */
	udelay(50);
	pi_wr(PI_IO_CMD_0_US, 0x90101070u);	/* GMII on -> rising edge latches classify */

	luna_log("ponmac_modeset_gpon: re-latched US-NIC SID classify\n");
}

/* The OMCC GEM Port-ID currently mapped to the management flow, or 0 before one
 * is. Read by the DS OMCI snoop so the core's data-GEM decision can refuse to
 * adopt the MANAGEMENT gem as the WAN one -- the refusal that would otherwise
 * point user traffic at the OMCC. */
static u16 gpon_omcc_gem_port;

static int gpon_install_omcc(u16 gem)
{
	int rc;

	/* the 12-bit G.984.3 wire width is the core's, once (gpon_gem_us.h):
	 * this site spelled it by hand, so a change to the field would have
	 * had to be made in two places to be made at all. */
	gpon_omcc_gem_port = gpon_gem_us_port_id(gem);

	/* Retire the owned data queue before a global table reset can erase its
	 * ownership evidence. Failed cleanup leaves Configure_Port-ID retryable. */
	rc = luna_data_retire();
	if (rc)
		return rc;
	rc = !luna_ds_cam_scrubbed ? gpon_ds_cam_clear_all() :
	     gpon_ds_cam_clean(GPON_DATA_FLOW) ?: gpon_ds_cam_clean(GPON_MCAST_FLOW);
	if (rc)
		return rc;
	luna_ds_cam_scrubbed = true;

	/* DS GEM-port CAM: map gem -> the OMCC flow, mark isOMCI. One indirect-CAM
	 * transaction through the shared gpon_gtc_ds_port_write() reading
	 * luna_gpon_chip; same addresses, values and access counts as the
	 * hand-spelled form, proven by gpon_regtable_diff_test. */
	rc = luna_port_cam_write(GPON_OMCC_FLOW, gem);
	if (rc < 0) {
		pr_err("luna-gpon: OMCC DS GEM install timeout\n");
		return rc;
	}
	gpon_wr(GPON_GTC_DS_TRAFFIC_CFG + GPON_OMCC_FLOW * DS_TRAFFIC_CFG_STRIDE,
		DS_TRAFFIC_IS_OMCI);

	/* DS OMCI PTI: tell the GTC how to detect the end of an OMCI GEM frame for
	 * reassembly. At reset this register is 0, so the GTC never recognises an OMCI
	 * frame boundary and drops every downstream OMCI frame. */
	gpon_wr(GPON_GTC_DS_OMCI_PTI, DS_OMCI_PTI_VAL);
	/* A live online stock ONU sets the ADJACENT DS-PTI registers to the same value
	 * -- GPON_GTC_DS_TDM_PTI and GPON_GTC_DS_ETH_PTI. Setting only the OMCI one
	 * produced NOTHING from the DS de-encap: reassembly needs all three. */
	gpon_wr(GPON_GTC_DS_TDM_PTI, DS_OMCI_PTI_VAL);	/* stock O5 = 0x11 */
	gpon_wr(GPON_GTC_DS_ETH_PTI, DS_OMCI_PTI_VAL);	/* stock O5 = 0x11 */

	/* GEM DS pass config: WITHOUT NON_MULTICAST_PASS the GTC drops every unicast downstream GEM
	 * frame BEFORE de-encapsulation. */
	gpon_wr(GPON_GEM_DS_MC_CFG, GEM_DS_MC_CFG_VAL);

	/* GEM-DS reassembly flush/forward timer. The RESET default has OMCI_TR_MODE=1
	 * and stock only FIELD-writes the assemble timer, preserving it; a full write
	 * of 0x10 CLEARS OMCI_TR_MODE, and with OMCI transparent mode off the DS GEM
	 * de-assembler does not pass OMCI frames at all. Field-write only. */
	gpon_field(GPON_GEM_DS_FRM_TIMEOUT, 8, 8, 1);	/* OMCI_TR_MODE = 1 (stock reset default) */
	gpon_field(GPON_GEM_DS_FRM_TIMEOUT, 4, 0, 16);	/* ASSM_TIMEOUT_FRM = 16 frames */

	/* US GEM-port map for the OMCC flow: stamp the OLT-assigned GEM Port-ID into
	 * GEM_US_PORT_MAP. */
	if (!gpon_gtc_us_gem_stamp(&gpon_io, &luna_gpon_chip.gtc,
				   GPON_OMCC_FLOW, gpon_gem_us_port_id(gem)))
		pr_err("luna-gpon: gpon_chip table declares no US port map -- OMCC gem %u not stamped\n",
		       gem);

	/* Re-assert PONIP_DBG_CTRL_US on every OMCC (re-)install: the initial pbo_init
	 * write sets DBG_IGNORE_TAG, but a DEACT/re-range cycle resets the US-NIC debug
	 * block and clears it. Without it the CPU tag is not stripped from US frames
	 * before GEM encapsulation, so the OMCI is malformed on every re-range. */
	pi_wr(PI_PONIP_DBG_CTRL_US, 0x00086000u);	/* stock (DBG_IGNORE_TAG=1) */

	/* PON-IP SID-valid + OMCI-SID, confirmed against live stock at O5. SID_Q_MAP_DS
	 * is 0 on stock: DS OMCI reaches the CPU purely via the GMAC CPU-tag trap, not
	 * a PBO queue, and our 2 MISROUTED the de-encapped OMCI away from the CPU. */
	pi_packed_set(PI_PON_SID2QID, GPON_OMCC_FLOW, 7, GPON_OMCC_PHYS_QID & 0x7f);
	pi_packed_set(PI_PON_SIDVALID, GPON_OMCC_FLOW, 1, 1);
	pi_field(PI_PON_OMCI_CFG, 6, 0, GPON_OMCC_FLOW);
	pi_packed_set(PI_PON_SID_Q_MAP_DS, GPON_OMCC_FLOW, 2, 0);
	/* Enrol THIS CHIP's OMCC SID in US counter-mask group 0: RX_SID_GOOD/BAD_CNT_US count ONLY
	 * mask-enrolled SIDs, while the UNGATED ingest counter is PKT_OK_CNT_US. */
	{
		u32 mask_w = PI_CNT_MASK_US_WORD(0, GPON_OMCC_FLOW);

		pi_wr(mask_w, pi_rd(mask_w) | BIT(GPON_OMCC_FLOW % 32));
	}

	/* Read the packed entries back through pi_packed_get, the mirror of
	 * pi_packed_set, to confirm SID2QID landed at the TRUE word: the old per-word
	 * math wrote the wrong one and this readback was blind to it. */
	luna_log("pi readback sid2qid[64]=%u sidvalid[64]=%u sidqmapds[64]=%u\n",
		pi_packed_get(PI_PON_SID2QID, GPON_OMCC_FLOW, 7),
		pi_packed_get(PI_PON_SIDVALID, GPON_OMCC_FLOW, 1),
		pi_packed_get(PI_PON_SID_Q_MAP_DS, GPON_OMCC_FLOW, 2));

	/* Arm the NIC OMCI trap so DS OMCC frames reach the CPU netdev, and hand the
	 * eth driver this board's ONU-SN so its ONU-G reply matches what was ranged. */
	rtl9602c_eth_set_omci_sid(GPON_OMCC_FLOW);
	rtl9602c_eth_set_omci_identity(gpon_sn_bytes);

	/* Stock-ordered GPON mode-set classify block plus GMII re-latch. The SID
	 * classify above is set AFTER gpon_pbo_init's boot GMII edge, so the edge must
	 * be re-pulsed or the US-NIC never latches the classification. */
	rtl9602c_ponmac_modeset_gpon(gpon_data_installed);

	/* GMII re-latch AFTER ALL US-NIC config is written (GEM port map, DBG_CTRL, SID2QID,
	 * SIDVALID, OMCI_CFG, scheduler) -- the working firmware's order. */
	pi_wr(PI_IO_CMD_0_US, 0x90101050u);	/* GMII RX OFF */
	pi_wr(PI_IO_CMD_0_US, 0x90101070u);	/* GMII RX ON -> re-latch */
	luna_log("re-pulsed GMII_RX_EN after OMCC install (io0_us=0x%08x)\n",
		pi_rd(PI_IO_CMD_0_US));

	/* Full US-feed FIFO re-arm at O5. */
	if (o5_feed_rearm)
		gpon_us_feed_rearm_light();

	/* Re-assert AUTO_PROC_SSTART at O5: the HW's per-grant SStart auto-processing
	 * that STARTS the US burst. Written once at init, but the ranging reset can
	 * clear this US-side register and leave the framer parked on grants. */
	if (o5_sstart && READ_ONCE(luna_activation_ready)) {
		gpon_wr(GPON_GTC_US_WRITE_PROTECT, GPON_US_WP_UNLOCK);
		gpon_field(GPON_GTC_US_PROC_MODE, 0, 0, 1);	/* US_PROC_MODE.AUTO_PROC_SSTART = 1 */
		gpon_wr(GPON_GTC_US_WRITE_PROTECT, GPON_US_WP_LOCK);
		luna_log("O5 re-asserted AUTO_PROC_SSTART (0x5200 bit0=%u)\n",
			gpon_rd(GPON_GTC_US_PROC_MODE) & 1u);
	}

	luna_log("OMCC installed gem=%u flow=%u (compl %d)\n",
		gem, GPON_OMCC_FLOW, rc);
	return 0;
}

/* Install the WAN data GEM (the OLT's wire gem-port-id) on GPON_DATA_FLOW as a BRIDGED, non-OMCI
 * datapath -- the clean-room nas0 equivalent. */
/* The activation timeline of this boot, ms since boot, 0 = not yet: the first O5,
 * the first OMCI request, the data GEM installed. Benchmarks read it from
 * /proc/gpon_timing; a re-range keeps the first values. */
static struct {
	u32 o5_ms, omci_ms, data_ms;
} luna_marks;

static void luna_mark(u32 *m)
{
	if (!*m)
		*m = luna_now_ms();
}

static void luna_omci_turnaround(u64 rx_ns);

/* Stop the FSM: its tick, then a PLOAM interrupt already draining. One that
 * starts later finds the tick disarmed and leaves the queue to it. */
static void luna_fsm_stop(void)
{
	timer_delete_sync(&gpon_fsm_timer);
	spin_lock_bh(&luna_fsm_lock);
	spin_unlock_bh(&luna_fsm_lock);
}

#define LUNA_OMCI_QUEUE_LEN 64u
#define LUNA_OMCI_POLL_BUDGET 8u
#define LUNA_OMCI_ALARM_TICKS 300u
struct luna_omci_frame {
	u8 msg[OMCI_LEN];
	u16 len;
};
static_assert(sizeof(struct luna_omci_frame) == 50);
static DEFINE_SPINLOCK(luna_omci_lock);
static struct {
	struct omci_onu *onu;
	void *cookie;
	int (*tx)(void *, const u8 *, unsigned int);
	void (*tx_fence)(void *);
	int (*uni_admin_set)(void *, unsigned int, bool);
	int (*uni_link_get)(void *, unsigned int, bool *, unsigned int *, bool *);
	struct luna_omci_frame queue[LUNA_OMCI_QUEUE_LEN];
	u64 rx_ns[LUNA_OMCI_QUEUE_LEN];		/* when each queued request arrived */
	struct gpon_lat turnaround;		/* request in -> response handed to TX */
	struct omci_data_binding binding;
	u16 head, count;
	u8 seed;
	u32 queued, overflow, closed, accepted, resets, tx_errors, tx_sent, oversize;
} luna_omci;
/* the provisioned OMCI identity, under luna_omci_lock (see onu_omci_id) */
static struct omci_identity luna_omci_id;
static bool luna_omci_id_set;
/* this unit's own stock T-CONT/queue/scheduler counts (see onu_capacity) */
static char *onu_capacity = "";
static bool luna_data_admitted;
static struct {
	struct gpon_data_armed armed;
	bool alloc_dirty, queue_dirty, gem_dirty, sid_dirty, stamp_dirty;
	int error;
} luna_data;

bool luna_gpon_data_ready(void)
{
	return READ_ONCE(luna_data_admitted) && READ_ONCE(luna_activation_ready);
}
EXPORT_SYMBOL(luna_gpon_data_ready);

/* The control flow exists only beside a dedicated data T-CONT: on the OMCC's queue
 * there is no second queue of ours to give it. */
static bool luna_ctrl_flow_wanted(void)
{
	return ctrl_queue && !luna_data.armed.rides_omcc && luna_data_qid != GPON_OMCC_PHYS_QID;
}

bool luna_gpon_ctrl_flow_ready(void)
{
	return READ_ONCE(gpon_data_installed) && luna_ctrl_flow_wanted();
}
EXPORT_SYMBOL(luna_gpon_ctrl_flow_ready);

/* Process-context NIC reset exclusion. The timer is the sole accepted-OMCI
 * and CAM/scheduler consumer; no model lock is held while waiting for it. */
void luna_gpon_nic_reset_begin(void)
{
	mutex_lock(&bosa_lock);
	if (luna_driver_ready)
		luna_fsm_stop();
	luna_data_suspend();
}
EXPORT_SYMBOL(luna_gpon_nic_reset_begin);

void luna_gpon_nic_reset_end(void)
{
	luna_resume_poll();
	mutex_unlock(&bosa_lock);
}
EXPORT_SYMBOL(luna_gpon_nic_reset_end);


/* The board's UNI panel, read from its own device tree. */
static u8 luna_uni_port[OMCI_UNI_MAX];
static u8 luna_uni_port_n;

/* The COMMON pending/apply owner for both Luna boards. */
static void luna_uni_apply_work_fn(struct work_struct *w);
static DECLARE_DELAYED_WORK(luna_uni_apply_work, luna_uni_apply_work_fn);

/* The enqueue gate. */
static bool luna_uni_closing;

static void luna_uni_apply_queue(unsigned long delay)
{
	unsigned long flags;

	spin_lock_irqsave(&luna_omci_lock, flags);
	/* AND NOT BEFORE THE DRIVER IS READY. */
	if (!luna_uni_closing && luna_driver_ready)
		schedule_delayed_work(&luna_uni_apply_work, delay);
	spin_unlock_irqrestore(&luna_omci_lock, flags);
}

/* bosa_lock IS THE LIFETIME OWNER, HELD ACROSS THE WHOLE APPLY. */
struct luna_uni_apply_ctx {
	struct omci_onu *onu;
	void *cookie;
	int (*set)(void *, unsigned int, bool);
};

static enum omci_uni_apply_rc luna_uni_apply_slot(void *sh, u8 slot, bool locked)
{
	struct luna_uni_apply_ctx *c = sh;

	if (!c->set || slot >= luna_uni_port_n) {
		pr_warn_once("luna-gpon: UNI slot %u has no %s; its administrative state is modelled and not applied\n",
			     slot, c->set ? "declared switch port" : "apply backend");
		return OMCI_UNI_NO_PORT;
	}
	return c->set(c->cookie, luna_uni_port[slot], locked) ?
		OMCI_UNI_TRANSIENT : OMCI_UNI_APPLIED;
}

static void luna_uni_apply_rearm(void *sh, u8 slot)
{
	struct luna_uni_apply_ctx *c = sh;
	unsigned long flags;

	spin_lock_irqsave(&luna_omci_lock, flags);
	omci_uni_mark_changed(&c->onu->pptp_eth_uni, slot);
	spin_unlock_irqrestore(&luna_omci_lock, flags);
}

static const struct omci_uni_apply_ops luna_uni_apply_ops = {
	.apply = luna_uni_apply_slot,
	.rearm = luna_uni_apply_rearm,
};

static void luna_uni_apply_work_fn(struct work_struct *w)
{
	int (*set)(void *, unsigned int, bool);
	u8 changed, admin[OMCI_UNI_MAX], n, i;
	struct luna_uni_apply_ctx ctx;
	struct omci_onu *onu;
	unsigned long flags;
	void *cookie;

	(void)w;
	mutex_lock(&bosa_lock);
	spin_lock_irqsave(&luna_omci_lock, flags);
	onu = luna_omci.onu;
	cookie = luna_omci.cookie;
	set = luna_omci.uni_admin_set;
	if (!onu) {
		spin_unlock_irqrestore(&luna_omci_lock, flags);
		mutex_unlock(&bosa_lock);
		return;		/* nothing consumed, so nothing is lost */
	}
	changed = omci_uni_take_changed(&onu->pptp_eth_uni);
	n = onu->pptp_eth_uni.n;
	for (i = 0; i < n && i < OMCI_UNI_MAX; i++)
		admin[i] = onu->pptp_eth_uni.admin[i];
	spin_unlock_irqrestore(&luna_omci_lock, flags);

	ctx.onu = onu;
	ctx.cookie = cookie;
	ctx.set = set;
	/* The WALK and the re-arm rule are G.988's and live in the core; this
	 * shell supplies only the port call and the lock the model is kept
	 * under.  RE-ARMED ON THE VERY MODEL THE SNAPSHOT CAME FROM: bosa_lock
	 * has kept it attached for the whole call. */
	if (omci_uni_apply_run(&luna_uni_apply_ops, &ctx, changed, n, admin))
		luna_uni_apply_queue(HZ);
	mutex_unlock(&bosa_lock);
}

void luna_uni_apply_kick(void)
{
	luna_uni_apply_queue(0);
}
EXPORT_SYMBOL(luna_uni_apply_kick);

/* Shut the gate.  Named, and here beside the gate rather than spelled inline in
 * the unload path, so the host differential executes the SHIPPING closure
 * instead of a copy of it. */
static void luna_uni_apply_close(void)
{
	unsigned long flags;

	spin_lock_irqsave(&luna_omci_lock, flags);
	luna_uni_closing = true;
	spin_unlock_irqrestore(&luna_omci_lock, flags);
}

#ifdef CONFIG_GPON_OMCI_DIAG
/* A TEMPORARY DIAGNOSTIC INGRESS, AND IT COMES BACK OUT AFTER THE MEASUREMENT. */
static u16 luna_uni_test_tci = 0xd100;

/* The inventory a board run needs to RESTORE what it found. */
static void luna_uni_test_show(void)
{
	u8 admin[OMCI_UNI_MAX] = { 0 }, port[OMCI_UNI_MAX] = { 0 };
	u16 inst[OMCI_UNI_MAX] = { 0 };
	u8 changed = 0, n = 0, port_n = 0, i;
	struct omci_onu *onu;
	unsigned long flags;

	mutex_lock(&bosa_lock);
	spin_lock_irqsave(&luna_omci_lock, flags);
	onu = luna_omci.onu;
	if (onu) {
		n = onu->pptp_eth_uni.n;
		changed = onu->pptp_eth_uni.changed;
		for (i = 0; i < n && i < OMCI_UNI_MAX; i++) {
			inst[i] = onu->pptp_eth_uni.inst[i];
			admin[i] = onu->pptp_eth_uni.admin[i];
		}
	}
	/* THE PORT MAP IS COPIED IN THE SAME CRITICAL SECTION as the */
	port_n = luna_uni_port_n;
	memcpy(port, luna_uni_port, sizeof(port));
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	mutex_unlock(&bosa_lock);

	pr_info("luna-gpon: uni_test SNAPSHOT attached %d slots %u pending %#x\n",
		onu ? 1 : 0, n, changed);
	for (i = 0; i < n && i < OMCI_UNI_MAX; i++)
		pr_info("luna-gpon: uni_test SNAPSHOT slot %u inst %#06x admin %u port %d pending %u\n",
			i, inst[i], admin[i],
			i < port_n ? (int)port[i] : -1,
			!!(changed & BIT(i)));
}

static int luna_uni_test_set(const char *val, const struct kernel_param *kp)
{
	u8 msg[OMCI_LEN];
	unsigned int inst, admin;
	unsigned long flags;
	bool declared = false;
	u16 tci;
	int rc;

	(void)kp;
	if (!strncmp(val, "show", 4)) {
		luna_uni_test_show();
		return 0;
	}
	if (sscanf(val, "%x %u", &inst, &admin) != 2 || inst > 0xffff || admin > 1)
		return -EINVAL;

	/* THE INSTANCE IS CHECKED AGAINST THE BOARD'S DECLARED PANEL.  A typo
	 *   would otherwise inject a Set for a UNI this board does not have, and
	 *   the run would measure nothing while looking like it measured. */
	spin_lock_irqsave(&luna_omci_lock, flags);
	if (luna_omci.onu)
		declared = omci_uni_slot(&luna_omci.onu->pptp_eth_uni, (u16)inst) >= 0;
	tci = ++luna_uni_test_tci;
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	if (!declared) {
		pr_err("luna-gpon: uni_test REFUSED: instance %#06x is not in this board's declared panel\n",
		       inst);
		return -ENODEV;
	}

	/* ME 11 attribute 5, administrative state: a UNIQUE tid per injection,
	 * AR=0 and AK=0 so no response is owed.  The octets are the core's. */
	omci_uni_admin_set_build(msg, tci, (u16)inst, (u8)admin);

	/* THE REQUEST IS ANNOUNCED BEFORE IT IS SUBMITTED.  The FSM timer can
	 *   consume it and the apply can complete on another CPU before a line
	 *   printed after the call reaches the log, and a reader would then see
	 *   the completion BEFORE the request it belongs to. */
	pr_info("luna-gpon: uni_test REQUEST tid %#06x ME 11 #%#06x administrative state %u\n",
		tci, inst, admin);
	rc = luna_omci_enqueue(luna_omci.cookie, msg, OMCI_LEN);
	pr_info("luna-gpon: uni_test ADMITTED tid %#06x rc %d\n", tci, rc);
	return rc;
}

static const struct kernel_param_ops luna_uni_test_ops = { .set = luna_uni_test_set };
module_param_cb(uni_test, &luna_uni_test_ops, NULL, 0200);
MODULE_PARM_DESC(uni_test, "TEMPORARY board diagnostic: write \"<instance-hex> <0|1>\" to inject a local ME 11 administrative-state Set through the real OMCI queue, or \"show\" to log the declared UNI inventory (instance, administrative state, switch port, pending) taken under the lifetime owner");
#endif /* CONFIG_GPON_OMCI_DIAG */

static const void *luna_of_prop(void *np, const char *name, int *len)
{
	*len = -1;
	return of_get_property(np, name, len);
}

static void luna_omci_declare_uni_panel(struct omci_onu *onu)
{
	struct device_node *np = of_find_node_by_path("/omci-uni");
	struct omci_panel_decl d;

	if (!np)
		return;
	omci_onu_declare_panel(onu, luna_of_prop, np, luna_uni_port,
			       ARRAY_SIZE(luna_uni_port), &luna_uni_port_n, &d);
	of_node_put(np);
	if (d.unis_why)
		pr_err("luna-gpon: /omci-uni REFUSED: %s -- keeping the single-UNI default\n",
		       d.unis_why);
	if (d.unis && !luna_uni_port_n)
		pr_warn("luna-gpon: /omci-uni has no usable ethernet-uni-ports (%d bytes for %d UNIs): the administrative state is modelled and NEVER APPLIED\n",
			d.ports_len, d.unis);
	if (d.part)
		pr_err("luna-gpon: /omci-uni %s REFUSED: %s -- that part keeps its default\n",
		       d.part, d.part_why);
}

/* The unit's own counts over the board's, under luna_omci_lock. */
static void luna_omci_unit_capacity(struct omci_onu *onu)
{
	const char *why = "";

	if (omci_onu_declare_unit_capacity(onu, onu_capacity, &why) ==
	    OMCI_UNI_DECL_BAD)
		pr_err("luna-gpon: onu_capacity '%s' REFUSED: %s -- the board's counts stay\n",
		       onu_capacity, why);
}

/* The WAN MAC as last set by the NIC, so a model attached later starts
 * with it. */
static u8 luna_omci_wan_mac[ETH_ALEN];
static bool luna_omci_wan_mac_set;

void luna_omci_set_wan_mac(const u8 *mac)
{
	unsigned long flags;

	spin_lock_irqsave(&luna_omci_lock, flags);
	memcpy(luna_omci_wan_mac, mac, ETH_ALEN);
	luna_omci_wan_mac_set = true;
	if (luna_omci.onu)
		omci_onu_set_wan_mac(luna_omci.onu, mac);
	spin_unlock_irqrestore(&luna_omci_lock, flags);
}
EXPORT_SYMBOL(luna_omci_set_wan_mac);

int luna_omci_attach(struct omci_onu *onu, void *cookie, u8 seed,
		    int (*tx)(void *, const u8 *, unsigned int),
		    void (*tx_fence)(void *),
		    int (*uni_admin_set)(void *, unsigned int, bool))
{
	unsigned long flags;
	int rc = 0;

	if (!onu || !cookie || !tx || !tx_fence)
		return -EINVAL;
	mutex_lock(&bosa_lock);
	spin_lock_irqsave(&luna_omci_lock, flags);
	if (luna_omci.onu) {
		rc = -EBUSY;
	} else {
		omci_onu_init(onu, gpon_sn_bytes, seed);
		if (luna_omci_id_set)
			onu->id = luna_omci_id;
		if (luna_omci_wan_mac_set)
			omci_onu_set_wan_mac(onu, luna_omci_wan_mac);
		luna_omci_declare_uni_panel(onu);
		luna_omci_unit_capacity(onu);
		luna_omci.onu = onu;
		luna_omci.cookie = cookie;
		luna_omci.tx = tx;
		luna_omci.tx_fence = tx_fence;
		luna_omci.uni_admin_set = uni_admin_set;
		luna_omci.seed = seed;
		luna_omci.head = luna_omci.count = 0;
		memset(&luna_omci.binding, 0, sizeof(luna_omci.binding));
	}
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	mutex_unlock(&bosa_lock);
	return rc;
}
EXPORT_SYMBOL(luna_omci_attach);

int luna_omci_uni_link_source(void *cookie,
			      int (*get)(void *, unsigned int, bool *, unsigned int *, bool *))
{
	unsigned long flags;
	int rc = -ENODEV;

	spin_lock_irqsave(&luna_omci_lock, flags);
	if (cookie && luna_omci.cookie == cookie) {
		luna_omci.uni_link_get = get;
		rc = 0;
	}
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	return rc;
}
EXPORT_SYMBOL(luna_omci_uni_link_source);

void luna_omci_detach(void *cookie)
{
	unsigned long flags;

	/* The only response/hardware consumer is this timer. Do not hold the
	 * model lock while waiting for it, or while taking the NIC TX lock. */
	mutex_lock(&bosa_lock);
	if (luna_driver_ready)
		luna_fsm_stop();
	spin_lock_irqsave(&luna_omci_lock, flags);
	if (luna_omci.cookie == cookie) {
		WRITE_ONCE(luna_data_admitted, false);
		luna_omci.onu = NULL;
		luna_omci.cookie = NULL;
		luna_omci.tx = NULL;
		luna_omci.tx_fence = NULL;
		luna_omci.uni_admin_set = NULL;
		luna_omci.uni_link_get = NULL;
		luna_omci.count = 0;
		memset(&luna_omci.binding, 0, sizeof(luna_omci.binding));
	}
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	luna_resume_poll();
	mutex_unlock(&bosa_lock);
}
EXPORT_SYMBOL(luna_omci_detach);

static void luna_omci_poll(void);
static void luna_data_reconcile(void);

/* A queued OMCI request is answered on arrival, in BH context, not at the next
 * FSM tick: the OLT sends its next request only after our answer, so a tick-paced
 * answer set its pace (20 ms per request, stock ~9 ms). The tick stays the
 * backstop; a stopped FSM answers nothing. */
static void luna_omci_work_fn(struct work_struct *work)
{
	unsigned int rounds = LUNA_OMCI_QUEUE_LEN;

	spin_lock(&luna_fsm_lock);
	while (rounds-- && timer_pending(&gpon_fsm_timer) &&
	       READ_ONCE(luna_activation_ready) && READ_ONCE(luna_omci.count)) {
		luna_omci_poll();
		luna_data_reconcile();
	}
	spin_unlock(&luna_fsm_lock);
}
static DECLARE_WORK(luna_omci_work, luna_omci_work_fn);

int luna_omci_enqueue(void *cookie, const u8 *msg, unsigned int len)
{
	struct luna_omci_frame *f;
	unsigned long flags;
	int rc = 0;

	if (!msg || len > 0xffffu)
		return -EINVAL;
	spin_lock_irqsave(&luna_omci_lock, flags);
	if (!luna_omci.onu || luna_omci.cookie != cookie ||
	    !READ_ONCE(luna_activation_ready)) {
		luna_omci.closed++;
		rc = -ESHUTDOWN;
	} else if (luna_omci.count == LUNA_OMCI_QUEUE_LEN) {
		luna_omci.overflow++;
		rc = -ENOSPC;
	} else {
		f = &luna_omci.queue[(luna_omci.head + luna_omci.count) % LUNA_OMCI_QUEUE_LEN];
		/* len is the bytes HELD: every reader of msg takes it as its bound */
		memset(f->msg, 0, sizeof(f->msg));
		f->len = min_t(unsigned int, len, sizeof(f->msg));
		memcpy(f->msg, msg, f->len);
		if (len > sizeof(f->msg))
			luna_omci.oversize++;
		luna_omci.rx_ns[f - luna_omci.queue] = ktime_get_ns();
		luna_omci.count++;
		luna_omci.queued++;
		luna_mark(&luna_marks.omci_ms);
	}
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	if (!rc)
		queue_work(system_bh_highpri_wq, &luna_omci_work);
	return rc;
}
EXPORT_SYMBOL(luna_omci_enqueue);

void luna_omci_set_sn(const u8 sn[8])
{
	unsigned long flags;

	if (!sn)
		return;
	spin_lock_irqsave(&luna_omci_lock, flags);
	if (luna_omci.onu)
		omci_onu_set_sn(luna_omci.onu, sn);
	spin_unlock_irqrestore(&luna_omci_lock, flags);
}
EXPORT_SYMBOL(luna_omci_set_sn);

void luna_omci_set_optical(u16 rx, u16 tx)
{
	unsigned long flags;

	spin_lock_irqsave(&luna_omci_lock, flags);
	if (luna_omci.onu)
		omci_onu_set_optical(luna_omci.onu, rx, tx);
	spin_unlock_irqrestore(&luna_omci_lock, flags);
}
EXPORT_SYMBOL(luna_omci_set_optical);

static void luna_omci_capture_own(const u8 *msg, int n);

static int luna_omci_send(const u8 *msg, int n)
{
	int ret;

	luna_mon_frame(GPON_MON_OMCI, 1, msg, n);
	ret = luna_omci.tx(luna_omci.cookie, msg, n);

	if (ret) {
		luna_omci.tx_errors++;
	} else {
		luna_omci.tx_sent++;
		luna_omci_capture_own(msg, n);
	}
	return ret;
}

/* The ANI-G self-test reading: taken by the optical worker, where the I2C may
 * sleep, and sent from the OMCI service, the one context that transmits. */
static struct gpon_optic_reading luna_selftest;
static bool luna_selftest_taken;

static bool luna_selftest_owed(void)
{
	unsigned long flags;
	bool owed;

	spin_lock_irqsave(&luna_omci_lock, flags);
	owed = luna_omci.onu && omci_onu_selftest_pending(luna_omci.onu) &&
	       !luna_selftest_taken;
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	return owed;
}

static void luna_selftest_hand_over(const struct gpon_optic_reading *v)
{
	unsigned long flags;

	spin_lock_irqsave(&luna_omci_lock, flags);
	luna_selftest = *v;
	luna_selftest_taken = true;
	spin_unlock_irqrestore(&luna_omci_lock, flags);
}

static void luna_omci_report_selftest(void)
{
	u8 msg[OMCI_LEN];
	unsigned long flags;
	int n = 0;

	spin_lock_irqsave(&luna_omci_lock, flags);
	if (luna_selftest_taken && luna_omci.onu)
		n = omci_onu_selftest_result(luna_omci.onu, &luna_selftest, msg);
	luna_selftest_taken = false;
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	if (n && luna_omci_send(msg, n))
		pr_warn_ratelimited("luna-gpon: ANI-G Test Result not sent (OMCI TX error)\n");
}

/* ME 11 #6/#7 follow the link each UNI's port runs, read by the Ethernet shell; an AVC when #6 moves. */
static void luna_omci_report_uni_link(void)
{
	u8 msg[OMCI_LEN], i;
	unsigned long flags;
	int n = 0, ret;

	spin_lock_irqsave(&luna_omci_lock, flags);
	if (luna_omci.onu && luna_omci.uni_link_get) {
		if (luna_uni_port_n < luna_omci.onu->pptp_eth_uni.n)
			pr_warn_once("luna-gpon: %u of %u UNIs have no declared switch port: their link COULD NOT ASK, reported disabled\n",
				     luna_omci.onu->pptp_eth_uni.n - luna_uni_port_n, luna_omci.onu->pptp_eth_uni.n);
		for (i = 0; i < luna_uni_port_n && i < luna_omci.onu->pptp_eth_uni.n; i++) {
			unsigned int mbps = 0;
			bool up = false, full = false;

			if (luna_omci.uni_link_get(luna_omci.cookie, luna_uni_port[i], &up, &mbps, &full))
				pr_warn_ratelimited("luna-gpon: UNI slot %u port %u: link COULD NOT ASK, its report kept\n",
						    i, luna_uni_port[i]);
			else
				omci_uni_link_set(luna_omci.onu, i, up, mbps, full);
		}
	}
	if (luna_omci.onu && READ_ONCE(luna_ploam.omcc_installed))
		n = omci_onu_uni_link_avc(luna_omci.onu, msg);
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	if (!n)
		return;
	ret = luna_omci_send(msg, n);
	if (ret) {
		pr_warn_ratelimited("luna-gpon: UNI link AVC not sent (OMCI TX error %d), retried\n", ret);
		return;
	}
	spin_lock_irqsave(&luna_omci_lock, flags);
	if (luna_omci.onu)
		omci_onu_uni_link_avc_sent(luna_omci.onu, msg);
	spin_unlock_irqrestore(&luna_omci_lock, flags);
}

/* Timer consumer serializes alarm TX with Get All Alarms resynchronization. */
static void luna_omci_report_alarm(void)
{
	u8 msg[OMCI_LEN];
	unsigned long flags;
	int n = 0, ret;

	spin_lock_irqsave(&luna_omci_lock, flags);
	if (luna_omci.onu && READ_ONCE(luna_ploam.omcc_installed))
		n = omci_onu_alarm_prepare(luna_omci.onu, msg);
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	if (!n)
		return;
	ret = luna_omci_send(msg, n);
	spin_lock_irqsave(&luna_omci_lock, flags);
	if (!ret)
		omci_onu_alarm_sent(luna_omci.onu, msg);
	spin_unlock_irqrestore(&luna_omci_lock, flags);
}

#if IS_ENABLED(CONFIG_RTL9602C_ETH) || IS_ENABLED(CONFIG_LUNA_ETH)	/* the Luna Ethernet shell is the only caller */
void luna_omci_rx_errors(u32 *bad_mic, u32 *runt)
{
	unsigned long flags;

	spin_lock_irqsave(&luna_omci_lock, flags);
	*bad_mic = luna_omci.onu ? luna_omci.onu->rx_bad_mic : 0;
	*runt = luna_omci.onu ? luna_omci.onu->rx_runt : 0;
	spin_unlock_irqrestore(&luna_omci_lock, flags);
}
EXPORT_SYMBOL(luna_omci_rx_errors);
#endif

/* Called only by the timer's existing AVC cadence. */
void luna_omci_report_oper_up(void)
{
	u8 msg[OMCI_LEN];
	unsigned long flags;
	int n = 0;

	spin_lock_irqsave(&luna_omci_lock, flags);
	if (luna_omci.onu && luna_gpon_data_ready())
		n = omci_onu_emit_veip_up_avc(luna_omci.onu, msg);
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	if (n > 0 && luna_omci_send(msg, n)) {
		/* The common GET projection reflects delivered operational state. */
		spin_lock_irqsave(&luna_omci_lock, flags);
		luna_omci.onu->avc_veip_up_sent = false;
		spin_unlock_irqrestore(&luna_omci_lock, flags);
	}
}
EXPORT_SYMBOL(luna_omci_report_oper_up);

static void luna_omci_identity_reset(const u8 sn[8])
{
	unsigned long flags;

	/* Caller has stopped the timer under bosa_lock before publishing the SN. */
	WRITE_ONCE(luna_data_admitted, false);
	spin_lock_irqsave(&luna_omci_lock, flags);
	luna_omci.count = luna_omci.head = 0;
	/* A published SN is an identity change on a model attach() already
	 * initialised, so the declared UNI panel is carried across. */
	if (luna_omci.onu)
		omci_onu_reinit(luna_omci.onu, sn, luna_omci.seed);
	memset(&luna_omci.binding, 0, sizeof(luna_omci.binding));
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	/* The reinit carries the panel and resets the administrative state, so
	 * whatever it unlocked is owed a physical turn. */
	luna_uni_apply_kick();
	gpon_ploam_data_alloc_reset(&luna_ploam);
	luna_data.armed.installed = false;
}



/* ⚠ DEFINED HERE BECAUSE IT IS USED HERE FIRST. */

static int gpon_avc_sent;	/* OMCI oper-state AVCs emitted this O5 (reset on re-range) */

/* EVERY ASSIGNED ALLOC ANSWERS ITS GRANTS. Entel's ZTE (2026-10-22) assigned
 * four data allocs, one per service, and deactivated the ONU ~37 s into every O5
 * while only the WAN's was bound: an alloc granted and never burst on is an ONU
 * fault to that OLT. An alloc this ONU carries no flow on goes to a T-CONT of
 * this pool, which answers its grants with idle GEM; the WAN's stays on
 * GPON_DATA_TCONT, and one alloc is never in two CAM entries. */

static void luna_svc_publish(const struct omci_vlan_service *svc, unsigned int n)
{
	unsigned int i, k, m = 0;

	for (k = 0; k < n; k++)
		for (i = 0; i < LUNA_IDLE_TCONT_N && m < LUNA_SVC_VIDS; i++)
			if (luna_svc_gem[i] && luna_svc_gem[i] == svc[k].gem_port)
				WRITE_ONCE(luna_svc_vid_flow[m++], (u32)svc[k].vid << 8 | luna_svc_flow(i));
	while (m < LUNA_SVC_VIDS)
		WRITE_ONCE(luna_svc_vid_flow[m++], 0);
}

static void luna_svc_teardown(unsigned int i)
{
	u8 tcont = LUNA_IDLE_TCONT_FIRST + i, flow = luna_svc_flow(i);
	unsigned int k;

	if (!luna_svc_gem[i])
		return;
	for (k = 0; k < LUNA_SVC_VIDS; k++)
		if ((READ_ONCE(luna_svc_vid_flow[k]) & 0xff) == flow)
			WRITE_ONCE(luna_svc_vid_flow[k], 0);
	pi_packed_set(PI_PON_SIDVALID, flow, 1, 0);
	gpon_gtc_us_gem_stamp(&gpon_io, &luna_gpon_chip.gtc, flow, 0);
	if (luna_cam_xact(LUNA_CAM_PORT, GPON_GTC_CAM_OP_CLEAN, flow, NULL, NULL))
		pr_warn("luna-gpon: service flow %u: DS GEM %u CAM clean failed\n", flow, luna_svc_gem[i]);
	else
		gpon_field(GPON_GTC_DS_TRAFFIC_CFG + flow * DS_TRAFFIC_CFG_STRIDE, 4, 0, 0);
	pi_packed_set(PI_PON_SCH_QMAP, tcont, swc->sch_qmap_bits, 0);
	luna_log("service GEM %u off T-CONT %u\n", luna_svc_gem[i], tcont);
	luna_svc_gem[i] = 0;
}

static void luna_svc_teardown_all(void)
{
	unsigned int i;

	for (i = 0; i < LUNA_IDLE_TCONT_N; i++)
		luna_svc_teardown(i);
}

/* The pool T-CONT already answers its alloc's grants with idle GEM; give it a queue, the service's GEM
 * both ways and a flow the WAN TX can pick by VID. The gem is recorded first: a half-done install is
 * still torn down. */
static int luna_svc_install(unsigned int i, u16 gem)
{
	u8 tcont = LUNA_IDLE_TCONT_FIRST + i, flow = luna_svc_flow(i), qid = luna_svc_qid(i);
	int rc;

	if (qid == GPON_OMCC_PHYS_QID || qid == swc->scratch_phys_qid || qid == luna_data_qid ||
	    qid == luna_data_qid + 1 || qid > 0x7f || flow >= swc->classify_sid_num) {
		pr_warn_ratelimited("luna-gpon: T-CONT %u: queue %u or flow %u is taken, GEM %u is not carried\n",
				    tcont, qid, flow, gem);
		return -EBUSY;
	}
	luna_svc_gem[i] = gem;
	rc = luna_queue_drain(qid);
	if (rc < 0)
		return rc;
	luna_queue_arm(qid);
	pi_packed_set(PI_PON_SCH_QMAP, tcont, swc->sch_qmap_bits, BIT(qid % swc->tcont_queue_max));
	if (!gpon_gtc_us_gem_stamp(&gpon_io, &luna_gpon_chip.gtc, flow, gpon_gem_us_port_id(gem)))
		return -ENODEV;
	rc = luna_port_cam_write(flow, gem);
	if (rc < 0)
		return rc;
	gpon_wr(GPON_GTC_DS_TRAFFIC_CFG + flow * DS_TRAFFIC_CFG_STRIDE, 0x2);
	pi_packed_set(PI_PON_SID2QID, flow, 7, qid);
	pi_packed_set(PI_PON_SIDVALID, flow, 1, 1);
	pi_packed_set(PI_PON_SID_Q_MAP_DS, flow, 2, 0);
	luna_us_classify_edge();
	if (pi_packed_get(PI_PON_SIDVALID, flow, 1) != 1 || pi_packed_get(PI_PON_SID2QID, flow, 7) != qid)
		return -EIO;
	luna_log("service GEM %u on T-CONT %u (alloc 0x%x) flow %u queue %u\n",
		 gem, tcont, luna_idle_alloc[i], flow, qid);
	return 0;
}

/* EVERY SERVICE THE OLT BRIDGED IS CARRIED (operator, 2026-10-23: Entel's VLAN 100, 300 and 3816
 * beside the WAN's 200). The WAN's GEM keeps the data T-CONT; the GEM of each other service rides the
 * pool T-CONT that holds its alloc. */
static void luna_services_sync(const struct omci_vlan_service *svc, unsigned int n)
{
	unsigned int i, k;

	for (i = 0; i < LUNA_IDLE_TCONT_N; i++) {
		u16 want = 0;
		int rc;

		for (k = 0; k < n && luna_idle_alloc[i] && !want; k++)
			if (svc[k].alloc_known && svc[k].alloc_id == luna_idle_alloc[i])
				want = svc[k].gem_port;
		if (luna_svc_gem[i] == want)
			continue;
		luna_svc_teardown(i);
		rc = want ? luna_svc_install(i, want) : 0;
		if (rc) {
			pr_warn_ratelimited("luna-gpon: service GEM %u on T-CONT %u failed (%d)\n",
					    want, LUNA_IDLE_TCONT_FIRST + i, rc);
			luna_svc_teardown(i);
		}
	}
	luna_svc_publish(svc, n);
}

#define LUNA_QID_RATE_MAX	0x3ffffu	/* 8 kbit/s granules; the unmetered PIR every queue resets to */

/* bytes/s -> a queue rate word: 8 kbit/s granules, stored n - 1 below the 1 and max sentinels. */
static u32 luna_qid_rate(u32 bytes_per_s, u32 none)
{
	u32 n;

	if (!bytes_per_s)
		return none;
	n = min_t(u32, bytes_per_s / 1000 + !!(bytes_per_s % 1000), LUNA_QID_RATE_MAX);
	return n == 1 || n == LUNA_QID_RATE_MAX ? n : n - 1;
}

/* ME 280 on the upstream queue that carries @gem; the downstream has no per-GEM meter here. */
static int luna_meter_set(void *sh, u16 gem, enum omci_meter_dir dir, const struct gpon_gem_td *td)
{
	unsigned int i;
	int qid = -ENOENT;

	(void)sh;
	if (dir != OMCI_METER_US)
		return td ? -EOPNOTSUPP : 0;
	if (gem == gpon_data_gem_port && luna_data.armed.installed)
		qid = luna_data.armed.rides_omcc ? -EBUSY : luna_data_qid;
	for (i = 0; qid == -ENOENT && i < LUNA_IDLE_TCONT_N; i++)
		if (luna_svc_gem[i] == gem)
			qid = luna_svc_qid(i);
	if (qid < 0)
		return td ? qid : 0;
	pi_field(PI_PON_QID_CIR_RATE + qid * PI_QID_RATE_STRIDE, 17, 0, luna_qid_rate(td ? td->cir : 0, 0));
	pi_field(PI_PON_QID_PIR_RATE + qid * PI_QID_RATE_STRIDE, 17, 0,
		 luna_qid_rate(td ? td->pir : 0, LUNA_QID_RATE_MAX));
	return 0;
}

static const struct omci_meter_ops luna_meter_ops = { .rate_set = luna_meter_set };

u8 luna_gpon_svc_flow(int vid)
{
	unsigned int i;
	u32 e;

	for (i = 0; vid > 0 && i < LUNA_SVC_VIDS; i++) {
		e = READ_ONCE(luna_svc_vid_flow[i]);
		if (e && e >> 8 == (u32)vid)
			return e & 0xff;
	}
	return 0;
}
EXPORT_SYMBOL(luna_gpon_svc_flow);

static void luna_idle_slot_free(unsigned int i)
{
	luna_svc_teardown(i);
	if (luna_cam_xact(LUNA_CAM_ALLOC, GPON_GTC_CAM_OP_CLEAN, LUNA_IDLE_TCONT_FIRST + i, NULL, NULL))
		return;
	pi_packed_set(PI_PON_TCONT_EN, LUNA_IDLE_TCONT_FIRST + i, 1, 0);
	luna_idle_alloc[i] = 0;
}

static void luna_idle_release(u16 alloc)
{
	unsigned int i;

	for (i = 0; i < LUNA_IDLE_TCONT_N; i++)
		if (alloc && luna_idle_alloc[i] == alloc)
			luna_idle_slot_free(i);
}

static bool luna_idle_holds(u16 alloc)
{
	unsigned int i;

	for (i = 0; i < LUNA_IDLE_TCONT_N; i++)
		if (luna_idle_alloc[i] == alloc)
			return true;
	return false;
}

static void luna_idle_tconts_sync(void)
{
	u16 omcc = gpon_omcc_alloc ? gpon_omcc_alloc : luna_ploam.onu_id;
	unsigned int i, w;

	for (i = 0; i < LUNA_IDLE_TCONT_N; i++) {
		u16 a = luna_idle_alloc[i];

		if (a && (a == omcc || a == luna_data_tcont_alloc ||
			  !gpon_ploam_data_alloc_known(&luna_ploam, a)))
			luna_idle_slot_free(i);
	}
	for (w = 0; w < ARRAY_SIZE(luna_ploam.data_alloc_assigned); w++) {
		u32 bits = luna_ploam.data_alloc_assigned[w];

		while (bits) {
			u16 a = (u16)(w * 32 + __ffs(bits));

			bits &= bits - 1;
			if (a == omcc || a == luna_data_tcont_alloc || luna_idle_holds(a))
				continue;
			for (i = 0; i < LUNA_IDLE_TCONT_N && luna_idle_alloc[i]; i++)
				;
			if (i == LUNA_IDLE_TCONT_N) {
				pr_warn_ratelimited("luna-gpon: alloc 0x%x granted, no idle T-CONT left to answer it\n", a);
				return;
			}
			if (luna_alloc_cam_write(LUNA_IDLE_TCONT_FIRST + i, a) < 0)
				return;
			pi_packed_set(PI_PON_TCONT_EN, LUNA_IDLE_TCONT_FIRST + i, 1, 1);
			luna_idle_alloc[i] = a;
		}
	}
}

/* THE ALLOC-ID -> T-CONT BIND BELONGS TO Assign_Alloc-ID. */
static void luna_data_tcont_from_assign(u16 alloc, bool assigned)
{
	enum gpon_gem_us_bind bind;

	if (!assigned || !data_tcont || luna_data_tcont_alloc) {
		luna_idle_tconts_sync();	/* the first data alloc takes the data T-CONT, the rest idle */
		return;
	}
	bind = gpon_gem_us_tcont_decide(alloc, luna_ploam.onu_id,
					READ_ONCE(luna_data.armed.alloc_bound));
	if (bind == GPON_GEM_US_BIND_TCONT) {
		gpon_install_tcont(GPON_DATA_TCONT, alloc);
		luna_idle_tconts_sync();
		return;
	}
	luna_log("Alloc 0x%x NOT bound to the data T-CONT: %s\n",
		alloc, gpon_gem_us_bind_name(bind));
}

/* THE OWNERSHIP CONSUMER OWNS THE BIND, AND THIS OP *IS* THE CONSUMER. */
static void luna_data_alloc_changed(void *sh, u16 alloc, bool assigned)
{
	(void)sh;
	gpon_ploam_data_alloc_note(&luna_ploam, alloc, assigned);
	luna_data_tcont_from_assign(alloc, assigned);
}

#ifdef CONFIG_GPON_OLT_DIAG
/* The far end's own conversation.  Written under luna_omci_lock (the lock that
 * already serializes this shell's OMCI path) and read one record at a time, so
 * /proc/oltcap never holds it across a whole dump. */
GPON_OLT_CAPTURE(luna_olt_prov, GPON_OLT_LEDGER_RECORDS);
GPON_OLT_CAPTURE(luna_olt_unknown, GPON_OLT_UNKNOWN_RECORDS);
GPON_OLT_CAPTURE(luna_olt_cap, GPON_OLT_RECORDS, .ledger = &luna_olt_prov,
			.unknown = &luna_olt_unknown, .described = omci_class_described,
			.absent_by_model = omci_absent_until_created);

static int olt_capture_show(struct seq_file *s, struct gpon_olt_capture *c,
			    spinlock_t *lock)
{
	char line[160];
	unsigned int i, n;
	unsigned long flags;

	spin_lock_irqsave(lock, flags);
	n = gpon_olt_capture_count(c);
	gpon_olt_diag_header(c, line, sizeof(line));
	spin_unlock_irqrestore(lock, flags);
	seq_printf(s, "%s\n", line);
	for (i = 0; i < n; i++) {
		/* zero-initialised so a NULL fetch can never leave an uninitialised
		 * record in scope; the loop breaks on it anyway. */
		struct gpon_olt_rec r = { 0 };
		const struct gpon_olt_rec *p;

		spin_lock_irqsave(lock, flags);
		p = gpon_olt_capture_at(c, i);
		if (p)
			r = *p;
		spin_unlock_irqrestore(lock, flags);
		if (!p)
			break;
		if (gpon_olt_diag_line(&r, line, sizeof(line)))
			seq_printf(s, "%s\n", line);
	}
	return 0;
}

static int oltcap_proc_show(struct seq_file *s, void *v)
{
	return olt_capture_show(s, &luna_olt_cap, &luna_omci_lock);
}

static int gpon_prov_proc_show(struct seq_file *s, void *v)
{
	return olt_capture_show(s, &luna_olt_prov, &luna_omci_lock);
}

static int gpon_unknown_proc_show(struct seq_file *s, void *v)
{
	return olt_capture_show(s, &luna_olt_unknown, &luna_omci_lock);
}

static int ploam_unknown_proc_show(struct seq_file *s, void *v)
{
	return olt_capture_show(s, &luna_ploam_unknown, &luna_ploam_cap_lock);
}

static int ploamcap_proc_show(struct seq_file *s, void *v)
{
	return olt_capture_show(s, &luna_ploam_cap, &luna_ploam_cap_lock);
}
#endif /* CONFIG_GPON_OLT_DIAG */

/* Every caller sends with luna_omci_lock released. */
static void luna_omci_capture_own(const u8 *msg, int n)
{
#ifdef CONFIG_GPON_OLT_DIAG
	unsigned long flags;

	spin_lock_irqsave(&luna_omci_lock, flags);
	gpon_olt_capture_own(&luna_olt_cap, div_u64(ktime_get_boottime_ns(), 1000),
			     (u8)luna_ploam.state, msg, n);
	spin_unlock_irqrestore(&luna_omci_lock, flags);
#endif
}

static void luna_omci_poll(void)
{
	unsigned int budget = LUNA_OMCI_POLL_BUDGET;

	while (budget--) {
		struct omci_accepted accepted;
		struct luna_omci_frame frame;
		u8 response[OMCI_LEN], owed[OMCI_LEN];
		unsigned long flags;
		u64 rx_ns;
		int n, m;

		spin_lock_irqsave(&luna_omci_lock, flags);
		if (!luna_omci.onu || !luna_omci.count) {
			spin_unlock_irqrestore(&luna_omci_lock, flags);
			break;
		}
		frame = luna_omci.queue[luna_omci.head];
		rx_ns = luna_omci.rx_ns[luna_omci.head];
		luna_omci.head = (luna_omci.head + 1) % LUNA_OMCI_QUEUE_LEN;
		luna_omci.count--;
		n = omci_onu_input_ex(luna_omci.onu, frame.msg, frame.len,
				      response, &accepted);
		m = omci_onu_owed_avc(luna_omci.onu, owed);
		WRITE_ONCE(luna_mcast_ds_control, omci_mcast_ds_tag_control(luna_omci.onu));
#ifdef CONFIG_GPON_OLT_DIAG
		/* The clock is read HERE and handed in: the core tier reads none,
		 * which is what makes a capture replay deterministically. */
		gpon_olt_capture_exchange(&luna_olt_cap,
					  div_u64(ktime_get_boottime_ns(), 1000),
					  (u8)luna_ploam.state,
					  frame.msg, frame.len,
					  n == OMCI_LEN ? response : NULL, n);
#endif
		if (accepted.kind != OMCI_ACCEPT_NONE) {
			luna_omci.accepted++;
			if (accepted.kind == OMCI_ACCEPT_RESET) {
				luna_omci.resets++;
				gpon_avc_sent = luna_ploam.avc_sent = 0;
			}
			omci_data_binding_snapshot(luna_omci.onu, gpon_omcc_gem_port,
					   GPON_MCAST_GEM, &luna_omci.binding);
		}
		spin_unlock_irqrestore(&luna_omci_lock, flags);
		luna_mon_frame(GPON_MON_OMCI, 0, frame.msg, frame.len);
		if (n > 0) {
			luna_omci_send(response, n);
			luna_omci_turnaround(rx_ns);
		}
		if (m && luna_omci_send(owed, m)) {
			pr_warn_ratelimited("luna-gpon: owed AVC not sent (OMCI TX error), retried after the next answer\n");
		} else if (m) {
			spin_lock_irqsave(&luna_omci_lock, flags);
			if (luna_omci.onu)
				omci_onu_owed_avc_sent(luna_omci.onu);
			spin_unlock_irqrestore(&luna_omci_lock, flags);
		}
#ifdef CONFIG_GPON_OMCI_DIAG
		/* Preserve the shared request/response trace at its new owner. The
		 * common predicate limits only bulk diagnostics, never acceptance. */
		if (!gpon_omci_is_bulk(frame.msg, frame.len) || net_ratelimit()) {
			char line[GPON_OMCI_DIAG_LINE_MAX];

			if (gpon_omci_diag_line(frame.msg, frame.len,
					       n == OMCI_LEN ? response : NULL, n,
					       line, sizeof(line)))
				luna_log("OMCI DS: %s\n", line);
		}
#endif
		/* An accepted mutation gets its hardware turn before another PDU can
		 * replace the snapshot. In particular Reset must not collapse into a
		 * following Create/Set that happens to recreate the same effective pair. */
		if (accepted.kind != OMCI_ACCEPT_NONE) {
			/* A Set the model accepted and a MIB Reset that unlocked every UNI owe the
			 * same physical turn, and an AR=0 request owes it too: the obligation is
			 * the acceptance, never the response. */
			luna_uni_apply_kick();
			break;
		}
	}
}

int gpon_install_data_gem(void)
{
	int rc;

	if (gpon_data_installed)
		return 0;
	if (!luna_ploam.omcc_installed)
		return -EAGAIN;

	/* DS GEM-port CAM: the OLT's gem -> the data flow, the same shared helper as
	 * the OMCC CAM. */
	luna_data.gem_dirty = true;
	rc = luna_port_cam_write(GPON_DATA_FLOW, gpon_data_gem_port);
	if (rc < 0) {
		pr_err("luna-gpon: DATA GEM DS install timeout\n");
		return rc;
	}
	/* DATA flow DS routing = 0x2 (BIT1). */
	gpon_wr(GPON_GTC_DS_TRAFFIC_CFG + GPON_DATA_FLOW * DS_TRAFFIC_CFG_STRIDE, 0x2);

	/* US GEM-port map: the data flow -> the OLT's gem, the gem-id stamped on US
	 * data frames. Same shared gpon_gtc_us_gem_stamp() as the OMCC stamp, and the
	 * 12-bit wire mask is gpon_gem_us_port_id(), the one spelling. */
	luna_data.stamp_dirty = reg_has(luna_gpon_chip.gtc.gem_us_port_map);
	if (!gpon_gtc_us_gem_stamp(&gpon_io, &luna_gpon_chip.gtc, GPON_DATA_FLOW,
				   gpon_gem_us_port_id(gpon_data_gem_port))) {
		pr_err("luna-gpon: gpon_chip table declares no US port map -- data gem %u not stamped\n",
		       gpon_data_gem_port);
		return -ENODEV;
	}

	/* The accepted binding selects either its dedicated data queue or the
	 * existing management queue when both identities share the same Alloc-ID.
	 * Never install a second T-CONT for the management allocation. */
	luna_data.sid_dirty = true;
	pi_packed_set(PI_PON_SID2QID, GPON_DATA_FLOW, 7, luna_data_qid & 0x7f);
	pi_packed_set(PI_PON_SIDVALID, GPON_DATA_FLOW, 1, 1);
	pi_packed_set(PI_PON_SID_Q_MAP_DS, GPON_DATA_FLOW, 2, 0);
	if (luna_ctrl_flow_wanted()) {
		if (!gpon_gtc_us_gem_stamp(&gpon_io, &luna_gpon_chip.gtc, GPON_CTRL_FLOW,
					   gpon_gem_us_port_id(gpon_data_gem_port)))
			return -ENODEV;
		pi_packed_set(PI_PON_SID2QID, GPON_CTRL_FLOW, 7, (luna_data_qid + 1) & 0x7f);
		pi_packed_set(PI_PON_SIDVALID, GPON_CTRL_FLOW, 1, 1);
		pi_packed_set(PI_PON_SID_Q_MAP_DS, GPON_CTRL_FLOW, 2, 0);
	}

	/* Multicast/broadcast GEM -> its own flow, BRIDGED and DS-only: broadcast DS such as the
	 * DHCP OFFER may ride this GEM rather than the unicast data GEM, and without a CAM entry
	 * the GTC drops it. */
	rc = luna_port_cam_write(GPON_MCAST_FLOW, GPON_MCAST_GEM);
	if (rc < 0) {
		pr_err("luna-gpon: MCAST GEM DS install timeout\n");
		return rc;
	}
	/* MCAST flow DS routing = 0x3 (BIT1|BIT0): BIT0 is the broadcast/flood
	 * variant, so DHCP-broadcast and ARP DS also drain to the NIC. */
	gpon_wr(GPON_GTC_DS_TRAFFIC_CFG + GPON_MCAST_FLOW * DS_TRAFFIC_CFG_STRIDE, 0x3);

	/* Data-flow SID classify commit -- the flow-1 US half-boot fix */
	{
		int tries;

		for (tries = 0; tries < 4; tries++) {
			/* (re)assert the flow-1 classify triple so a missed edge is re-armed */
			pi_packed_set(PI_PON_SID2QID, GPON_DATA_FLOW, 7,
				      luna_data_qid & 0x7f);
			pi_packed_set(PI_PON_SIDVALID, GPON_DATA_FLOW, 1, 1);
			if (luna_ctrl_flow_wanted()) {
				pi_packed_set(PI_PON_SID2QID, GPON_CTRL_FLOW, 7,
					      (luna_data_qid + 1) & 0x7f);
				pi_packed_set(PI_PON_SIDVALID, GPON_CTRL_FLOW, 1, 1);
			}

			luna_us_classify_edge();	/* the symmetric twin of the DS re-force below */

			/* The classify registers are not write-protected, they latch on the edge,
			 * so a correct readback is the definitive "committed" signal. */
			if (pi_packed_get(PI_PON_SIDVALID, GPON_DATA_FLOW, 1) == 1 &&
			    pi_packed_get(PI_PON_SID2QID, GPON_DATA_FLOW, 7) ==
				    (luna_data_qid & 0x7f))
				break;
			udelay(100);
		}
		if (tries == 4) {
			pr_err("luna-gpon: DATA GEM classify readback timeout\n");
			return -ETIMEDOUT;
		}
		luna_log("data-gem: flow-%u classify committed after %d edge(s)\n",
			GPON_DATA_FLOW, tries + 1);

		/* DS half of the same fix: the DS-NIC drain config and GMII edge were latched
		 * at boot, before this window and before the ifup GMAC0 power-cycle may have
		 * perturbed the DS-NIC<->GMAC0 MII. Re-force the link and re-pulse the DS
		 * edge here so DS delivery to the GMAC RX ring is deterministic every boot. */
		pi_wr(PI_MEDIA_STS_DS, 0x106e8400u);	/* re-force DS-NIC<->GMAC0 internal MII link UP */
		pi_wr(PI_IO_CMD_0_DS, 0x90081050u);	/* DS GMII_RX_EN OFF */
		udelay(50);
		pi_wr(PI_IO_CMD_0_DS, 0x90081070u);	/* ON -> re-latch DS drain config + link */
	}
	/* Keep the pending flow through modeset without publishing success early. */
	rtl9602c_ponmac_modeset_gpon(true);
	if (pi_packed_get(PI_PON_SIDVALID, GPON_DATA_FLOW, 1) != 1 ||
	    pi_packed_get(PI_PON_SID2QID, GPON_DATA_FLOW, 7) != (luna_data_qid & 0x7f))
		return -EIO;
	if (luna_ctrl_flow_wanted() &&
	    (pi_packed_get(PI_PON_SIDVALID, GPON_CTRL_FLOW, 1) != 1 ||
	     pi_packed_get(PI_PON_SID2QID, GPON_CTRL_FLOW, 7) != ((luna_data_qid + 1) & 0x7f)))
		return -EIO;
	gpon_data_installed = true;
	gpon_ploam_set_data_installed(&luna_ploam, true);
	luna_mark(&luna_marks.data_ms);

	luna_log("DATA GEM installed gem=%u flow=%u qid=%u sid2qid=%u sidvalid=%u\n",
		gpon_data_gem_port, GPON_DATA_FLOW, luna_data_qid,
		pi_packed_get(PI_PON_SID2QID, GPON_DATA_FLOW, 7),
		pi_packed_get(PI_PON_SIDVALID, GPON_DATA_FLOW, 1));
	return 0;
}

static void luna_omci_turnaround(u64 rx_ns)
{
	u64 us = div_u64(ktime_get_ns() - rx_ns, NSEC_PER_USEC);
	unsigned long flags;

	spin_lock_irqsave(&luna_omci_lock, flags);
	gpon_lat_add(&luna_omci.turnaround, (u32)min_t(u64, us, U32_MAX));
	spin_unlock_irqrestore(&luna_omci_lock, flags);
}

/* /proc/gpon_timing: this boot's activation timeline and the OMCI turnaround,
 * read by the suite's gpon_timing benchmark. */
struct gpon_vlan_census luna_vlan_census;
EXPORT_SYMBOL(luna_vlan_census);
u8 luna_mcast_ds_control;
EXPORT_SYMBOL(luna_mcast_ds_control);

static int gpon_vlan_proc_show(struct seq_file *s, void *v)
{
	static DEFINE_MUTEX(show_lock);
	static u64 prov[GPON_VLAN_WORDS];
	static char out[2048];
	unsigned long flags;

	mutex_lock(&show_lock);
	memset(prov, 0, sizeof(prov));
	spin_lock_irqsave(&luna_omci_lock, flags);
	if (luna_omci.onu)
		omci_vlan_provisioned(luna_omci.onu, prov);
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	gpon_vlan_census_render(&luna_vlan_census, prov, out, sizeof(out));
	seq_puts(s, out);
	mutex_unlock(&show_lock);
	return 0;
}

/* One root-only file of what the OLT provisioned: s->private is its omci_user_texts[] entry. */
static int gpon_user_text_show(struct seq_file *s, void *v)
{
	const struct omci_user_text *t = s->private;
	static DEFINE_MUTEX(show_lock);
	static char out[OMCI_USER_TEXT_MAX];
	unsigned long flags;

	mutex_lock(&show_lock);
	out[0] = 0;
	spin_lock_irqsave(&luna_omci_lock, flags);
	if (luna_omci.onu)
		t->fmt(luna_omci.onu, out, sizeof(out));
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	seq_puts(s, out);
	mutex_unlock(&show_lock);
	return 0;
}

static int luna_timing_show(struct seq_file *s, void *v)
{
	struct {
		struct gpon_lat lat;
		u32 out[GPON_LAT_RING];
	} *t = kmalloc(sizeof(*t), GFP_KERNEL);
	unsigned long flags;
	unsigned int i, n;

	if (!t)
		return -ENOMEM;
	spin_lock_irqsave(&luna_omci_lock, flags);
	t->lat = luna_omci.turnaround;
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	n = gpon_lat_samples(&t->lat, t->out);
	seq_printf(s, "fsm_tick_ms %u\no5_ms %u\nomci_first_ms %u\ndata_ms %u\n",
		   gpon_fsm_ticks > 1 ? (luna_now_ms() - luna_fsm_first_ms) / (gpon_fsm_ticks - 1) : 0,
		   luna_marks.o5_ms, luna_marks.omci_ms, luna_marks.data_ms);
	seq_printf(s, "ds_ploam irq=%u unsignalled=%u parked=%u\n", luna_ds_irqs, luna_ds_unsignalled,
		   luna_ds_parks);
	seq_printf(s, "omci_turnaround_us n=%u max=%u sum=%llu\nomci_turnaround_ring",
		   t->lat.n, t->lat.max_us, t->lat.sum_us);
	for (i = 0; i < n; i++)
		seq_printf(s, " %u", t->out[i]);
	seq_putc(s, '\n');
	kfree(t);
	return 0;
}

/* The OMCI identity stock's omci_app takes from the unit's MIB; gpon_provision
 * writes each one here before the serial, and a changed one re-registers at that
 * serial write (luna_omci_id_dirty).  luna_omci_id is what attach seeds a
 * model with; the charp only answers reads of the parameter. */
static char *onu_omci_id[OMCI_ID_FIELDS];

static int onu_omci_id_param_set(const char *val, const struct kernel_param *kp)
{
	enum omci_id_field f = (char **)kp->arg - onu_omci_id;
	struct omci_identity was;
	unsigned long flags;
	int ret;

	if (!omci_id_set_str(NULL, f, val))
		return -EINVAL;
	ret = param_set_charp(val, kp);
	if (ret)
		return ret;
	spin_lock_irqsave(&luna_omci_lock, flags);
	if (!luna_omci_id_set)
		omci_id_default(&luna_omci_id);
	was = luna_omci_id;
	luna_omci_id_set = true;
	omci_id_set_str(&luna_omci_id, f, val);
	if (memcmp(&was, &luna_omci_id, sizeof(was)))
		WRITE_ONCE(luna_omci_id_dirty, true);
	if (luna_omci.onu)
		luna_omci.onu->id = luna_omci_id;
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	return 0;
}
static const struct kernel_param_ops onu_omci_id_ops = {
	.set = onu_omci_id_param_set,
	.get = param_get_charp,
};
#define LUNA_OMCI_ID_PARAM(id, name, member, numeric)			\
	module_param_cb(onu_##name, &onu_omci_id_ops, &onu_omci_id[OMCI_ID_##id], 0644); \
	MODULE_PARM_DESC(onu_##name, "OMCI identity " #name			\
			 " (the unit's MIB value; unset = the build default)");
OMCI_ID_LIST(LUNA_OMCI_ID_PARAM)

/* Two units of one board may run stocks that announce different counts, so
 * the unit's own arrives here, pinned beside its serial in its boot
 * arguments: luna_gpon.onu_capacity=<T-CONTs>,<queues>,<schedulers>. */
static int onu_capacity_param_set(const char *val, const struct kernel_param *kp)
{
	unsigned long flags;
	const char *why;
	int ret;

	if (omci_onu_declare_unit_capacity(NULL, val, &why) == OMCI_UNI_DECL_BAD)
		return -EINVAL;
	ret = param_set_charp(val, kp);
	if (ret)
		return ret;
	spin_lock_irqsave(&luna_omci_lock, flags);
	if (luna_omci.onu)
		luna_omci_unit_capacity(luna_omci.onu);
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	return 0;
}
static const struct kernel_param_ops onu_capacity_ops = {
	.set = onu_capacity_param_set,
	.get = param_get_charp,
};
/* The same list as /proc/gpon's omci_id_fields line, without that dump's BOSA reads (boot path). */
static int omci_id_fields_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "%s\n", OMCI_ID_FIELDS_LINE + sizeof("omci_id_fields:"));
}

static const struct kernel_param_ops omci_id_fields_ops = { .get = omci_id_fields_get };
module_param_cb(omci_id_fields, &omci_id_fields_ops, NULL, 0444);
MODULE_PARM_DESC(omci_id_fields, "the OMCI identity fields this driver takes (onu_<name>), in list order");

module_param_cb(onu_capacity, &onu_capacity_ops, &onu_capacity, 0644);
MODULE_PARM_DESC(onu_capacity, "this unit's stock T-CONTs,priority queues,schedulers "
		 "(unset = the board's onu-capacity)");


/* Bind an OLT-assigned Alloc-ID to a T-CONT in the GTC alloc CAM. */
static int luna_queue_drain(u8 qid)
{
	int rc;

	rc = gpon_ind_poll(&pi_io, reg_make(PI_DRN_CMD), 1u, 10000,
			   pi_pause_1us);
	if (rc < 0)
		return rc;
	rc = gpon_ind_go(&pi_io, reg_make(PI_DRN_CMD),
			 (1u << 2) | ((qid & 0x7f) << 3) | (1u << 1),
			 1u, 10000, pi_pause_1us);
	return rc < 0 ? rc : 0;
}

/* A queue as stock arms it: PIR at its maximum, no CIR (STRICT uses PIR only), STRICT, and
 * weight 1 even so, because a zero-weight queue is skipped by the WFQ round. */
static void luna_queue_arm(u8 qid)
{
	pi_field(PI_PON_QID_PIR_RATE + qid * PI_QID_RATE_STRIDE, 17, 0, 0x3ffff);
	pi_field(PI_PON_QID_CIR_RATE + qid * PI_QID_RATE_STRIDE, 17, 0, 0);
	pi_packed_set(PI_PON_WFQ_TYPE, qid, 1, 0);
	pi_packed_set(PI_PON_WFQ_WEIGHT, qid, 10, 1);
}

/* The US classify table latches on the GMII_RX_EN edge, with the US-NIC<->GMAC0 internal-MII link
 * re-forced UP first: the ifup GMAC0 power-cycle can drop it, and the edge then latched ~50/50. */
static void luna_us_classify_edge(void)
{
	pi_wr(PI_MEDIA_STS_US, 0x106e8400u);
	pi_wr(PI_IO_CMD_0_US, 0x90101050u);	/* GMII RX OFF */
	udelay(50);
	pi_wr(PI_IO_CMD_0_US, 0x90101070u);	/* GMII RX ON -> latch */
}

static int gpon_install_tcont(u8 tcont, u16 alloc)
{
	int rc;

	if (tcont == GPON_OMCC_TCONT) {
		rc = luna_data_retire();
		if (rc)
			return rc;
	}

	/* The alloc CAM's own registers and 5-bit index mask come from luna_gpon_chip;
	 * the transaction is the same shared helper as the three DS GEM-port binds. */
	if (tcont == GPON_DATA_TCONT)
		luna_idle_release(alloc);
	rc = luna_alloc_cam_write(tcont, alloc);
	if (rc < 0) {
		pr_err("luna-gpon: T-CONT alloc bind timeout\n");
		return rc;
	}
	if (tcont == GPON_DATA_TCONT)
		luna_data_tcont_alloc = alloc;

	/* PON-MAC US scheduler activation. */
	{
		/* The queue comes from the PER-CHIP resolver, not a formula spelled here. */
		u8 qid = (tcont == GPON_OMCC_TCONT_ALT) ? swc->omcc_phys_qid
						       : luna_tcont_phys_qid(tcont);
		int drain_rc;
		u32 qmapped;

		pi_packed_set(PI_PON_TCONT_EN, tcont, 1, 1);	/* PON_TCONT_EN[tcont] (1b packed) */
		/* Drain out the physical queue BEFORE binding it into the schedule mask -- the half
		 * of the stock ponmac queue-add that was omitted. */
		/* Like stock, only a queue joining the T-CONT is drained: a re-bind after a
		 * teardown finds it still mapped, holding frames no grant will carry, and
		 * that drain never completes (V2801RGW 2026-12-05, every Assign refused). */
		qmapped = pi_packed_get(PI_PON_SCH_QMAP, tcont, swc->sch_qmap_bits);
		drain_rc = qmapped & 0x1 ? 0 : luna_queue_drain(qid);
		if (drain_rc < 0) {
			pr_err("luna-gpon: qid %u drain-out failed (%d)\n", qid, drain_rc);
			return drain_rc;
		}
		if (ctrl_queue && tcont == GPON_DATA_TCONT && !(qmapped & 0x2)) {
			drain_rc = luna_queue_drain(qid + 1);
			if (drain_rc < 0) {
				pr_err("luna-gpon: control qid %u drain-out failed (%d)\n",
				       qid + 1, drain_rc);
				return drain_rc;
			}
		}
		pi_packed_set(PI_PON_SCH_QMAP, tcont, swc->sch_qmap_bits,
			      ctrl_queue && tcont == GPON_DATA_TCONT ? 0x3 : 0x1);
						/* PON_SCH_QMAP[tcont] = logical-q0; the entry is 32b
						 * wide on the RTL9602C and 8b on the RTL9603CVD, so
						 * `base + tcont * 4` was a per-chip fact too. */
		luna_queue_arm(qid);
		if (ctrl_queue && tcont == GPON_DATA_TCONT)
			luna_queue_arm(qid + 1);
		/* Re-issue the OMCC classifier's SID-valid bit NOW, after the queue is fully armed
		 * (drained, T-CONT-enabled, in the schedule mask, rated). */
		if (qid == GPON_OMCC_PHYS_QID) {
			/* arm_ctx witness: sample the queue's arm state at the instant SIDVALID is
			 * re-issued. */
			u32 en   = pi_packed_get(PI_PON_TCONT_EN, tcont, 1);
			u32 qmap = pi_packed_get(PI_PON_SCH_QMAP, tcont, swc->sch_qmap_bits) & 0x3u;
			u32 pir  = pi_rd(PI_PON_QID_PIR_RATE + qid * PI_QID_RATE_STRIDE) & 0x3ffffu;

			if (en && qmap && pir)
				luna_log("SIDVALID[%u] arm_ctx OK (tcont_en=1 sch_qmap=%u pir=0x%x) -> re-issuing on armed queue\n",
					GPON_OMCC_FLOW, qmap, pir);
			else
				pr_warn("luna-gpon: SIDVALID[%u] re-issued with arm INCOMPLETE (tcont_en=%u sch_qmap=%u pir=0x%x) -> binding committed against un-armed queue\n",
					GPON_OMCC_FLOW, en, qmap, pir);

			/* Plain re-issue = 1, matching stock's queue_add tail: a same-value RMW is
			 * still a real strobe, because the HW re-commits on the write ORDER and not
			 * on a 0->1 edge. NO clear: a momentary 0 can drop an in-flight US burst. */
			pi_packed_set(PI_PON_SIDVALID, GPON_OMCC_FLOW, 1, 1);	/* re-issue = 1 (RMW strobe) */
		}
		/* PON_SCH_CTRL is NOT written here: PIR_DROP is cleared for rev-A in
		 * rtl9602c_datapath_tables_init(), and this board's own stock k0 binary
		 * confirms rev-A clears it "due to the tcont 16". */
	}

	/* The GMII re-latch used to be here, at Assign_ONU-ID time, but stock does the ponmac
	 * mode-set at driver init -- BEFORE any PLOAM -- while the GEM port map is written LATER at
	 * Configure_Port-ID. */

	luna_log("T-CONT %u <- alloc 0x%x bound (compl %d)\n",
		tcont, alloc, rc);
	return 0;
}

/* A failure leaves an ownership obligation, including an uncompleted CAM
 * request. Never erase that ledger merely because installed is false. */
static bool luna_data_dirty(void)
{
	return luna_data.alloc_dirty || luna_data.queue_dirty || luna_data.gem_dirty ||
	       luna_data.sid_dirty || luna_data.stamp_dirty;
}

void luna_data_suspend(void)
{
	WRITE_ONCE(luna_data_admitted, false);
	luna_data.armed.installed = false;
	gpon_data_installed = false;
	gpon_ploam_set_data_installed(&luna_ploam, false);
}

static int luna_data_retire(void)
{
	u32 qmap;
	int rc;

	luna_data_suspend();
	/* A producer that already passed the WAN gate finishes publishing before
	 * hardware withdrawal. Already-owned descriptors are not claimed drained
	 * by this CPU fence; the selected dedicated PON queue is drained below. */
	if (luna_omci.tx_fence)
		luna_omci.tx_fence(luna_omci.cookie);
	if (luna_data.sid_dirty) {
		pi_packed_set(PI_PON_SIDVALID, GPON_DATA_FLOW, 1, 0);
		pi_packed_set(PI_PON_SIDVALID, GPON_CTRL_FLOW, 1, 0);
		if (pi_packed_get(PI_PON_SIDVALID, GPON_DATA_FLOW, 1) ||
		    pi_packed_get(PI_PON_SIDVALID, GPON_CTRL_FLOW, 1))
			return -EIO;
		luna_data.sid_dirty = false;
	}
	if (luna_data.stamp_dirty) {
		if (!gpon_gtc_us_gem_stamp(&gpon_io, &luna_gpon_chip.gtc, GPON_DATA_FLOW, 0) ||
		    !gpon_gtc_us_gem_stamp(&gpon_io, &luna_gpon_chip.gtc, GPON_CTRL_FLOW, 0))
			return -ENODEV;
		if (gpon_rd(reg_at(luna_gpon_chip.gtc.gem_us_port_map) +
			    GPON_DATA_FLOW * luna_gpon_chip.gtc.gem_us_port_stride) & 0xfff)
			return -EIO;
		luna_data.stamp_dirty = false;
	}
	if (luna_data.queue_dirty) {
		/* Only a dedicated data T-CONT is owned here. Never drain the OMCC. */
		if (luna_data.armed.rides_omcc || luna_data_qid == GPON_OMCC_PHYS_QID)
			return -EINVAL;
		qmap = pi_packed_get(PI_PON_SCH_QMAP, GPON_DATA_TCONT, swc->sch_qmap_bits);
		/* This owner has the data queue and the control queue next to it. An
		 * unexpected member is not ours to strand by cleaning the allocation. */
		if (qmap & ~(BIT(luna_data_qid % swc->tcont_queue_max) |
			     BIT((luna_data_qid + 1) % swc->tcont_queue_max)))
			return -EBUSY;
		rc = luna_queue_drain(luna_data_qid);
		if (!rc && (qmap & BIT((luna_data_qid + 1) % swc->tcont_queue_max)))
			rc = luna_queue_drain(luna_data_qid + 1);
		if (rc)
			return rc;
		qmap &= ~(BIT(luna_data_qid % swc->tcont_queue_max) |
			  BIT((luna_data_qid + 1) % swc->tcont_queue_max));
		pi_packed_set(PI_PON_SCH_QMAP, GPON_DATA_TCONT, swc->sch_qmap_bits, qmap);
		if (pi_packed_get(PI_PON_SCH_QMAP, GPON_DATA_TCONT, swc->sch_qmap_bits) != qmap)
			return -EIO;
		if (!qmap) {
			pi_packed_set(PI_PON_TCONT_EN, GPON_DATA_TCONT, 1, 0);
			if (pi_packed_get(PI_PON_TCONT_EN, GPON_DATA_TCONT, 1))
				return -EIO;
		}
		luna_data.queue_dirty = false;
	}
	if (luna_data.gem_dirty) {
		rc = luna_cam_xact(LUNA_CAM_PORT, GPON_GTC_CAM_OP_CLEAN, GPON_DATA_FLOW, NULL, NULL);
		if (rc)
			return rc;
		/* Own stock clears these five traffic bits after CAM completion. */
		gpon_field(GPON_GTC_DS_TRAFFIC_CFG + GPON_DATA_FLOW * DS_TRAFFIC_CFG_STRIDE, 4, 0, 0);
		if (gpon_rd(GPON_GTC_DS_TRAFFIC_CFG + GPON_DATA_FLOW * DS_TRAFFIC_CFG_STRIDE) & 0x1f)
			return -EIO;
		luna_data.gem_dirty = false;
	}
	if (luna_data.alloc_dirty) {
		if (luna_data.armed.rides_omcc)
			return -EINVAL;
		rc = luna_cam_xact(LUNA_CAM_ALLOC, GPON_GTC_CAM_OP_CLEAN, GPON_DATA_TCONT, NULL, NULL);
		if (rc)
			return rc;
		luna_data.alloc_dirty = false;
		luna_data_tcont_alloc = 0;
	}
	memset(&luna_data.armed, 0, sizeof(luna_data.armed));
	gpon_data_tcont_installed = false;
	luna_ploam.data_tcont_installed = false;
	return 0;
}

#ifdef CONFIG_GPON_GEM_DIAG
/* The FAMILY's half of CONFIG_GPON_GEM_DIAG. */
static void luna_gem_diag_report(const struct gpon_data_armed *armed,
				 const struct gpon_data_want *want,
				 const struct omci_data_binding *binding)
{
	/* Single caller, and luna_data_reconcile is not re-entered: the FSM poll
	 * that calls it is the one context this driver runs it from. */
	static char last[200];
	char line[200];
	int n;

	n = scnprintf(line, sizeof(line),
		      "ploam-auth=%u omci-gem-present=%u omci-alloc-written=%u | ",
		      gpon_ploam_data_alloc_known(&luna_ploam, binding->alloc_id) ? 1u : 0u,
		      binding->gem_present ? 1u : 0u,
		      binding->alloc_known ? 1u : 0u);
	n += gpon_gem_diag_line(armed, want, line + n, sizeof(line) - n);
	if (n <= 0 || !strcmp(line, last))
		return;
	strscpy(last, line, sizeof(last));
	luna_log("%s\n", line);
}
#endif /* CONFIG_GPON_GEM_DIAG */

static void luna_data_reconcile(void)
{
	struct omci_data_binding binding;
	struct omci_vlan_service svc[LUNA_SVC_VIDS];
	unsigned int nsvc = 0;
	static struct gpon_data_settle settle;
	struct gpon_data_armed visible = luna_data.armed;
	struct gpon_data_want want = { 0 };
	enum gpon_data_plan plan;
	unsigned long flags;
	bool alloc_by_omci = false;
	int rc = 0;

	spin_lock_irqsave(&luna_omci_lock, flags);
	if (luna_omci.onu) {
		omci_data_binding_snapshot(luna_omci.onu, gpon_omcc_gem_port,
					   GPON_MCAST_GEM, &luna_omci.binding);
		alloc_by_omci = omci_farend_alloc_by_omci(luna_omci.onu);
		nsvc = omci_vlan_services(luna_omci.onu, gpon_omcc_gem_port, GPON_MCAST_GEM,
					  svc, ARRAY_SIZE(svc));
	}
	binding = luna_omci.binding;
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	want.omcc_alloc = gpon_omcc_alloc ? gpon_omcc_alloc : luna_ploam.onu_id;
	want.omcc_up = READ_ONCE(luna_activation_ready) &&
		luna_ploam.state == GPON_O5_OPERATION && luna_ploam.omcc_installed;
	want.gem = binding.gem_present ? binding.gem_port : 0;
	want.alloc = binding.alloc_id;
	want.alloc_known = binding.gem_present && binding.alloc_known &&
		(want.alloc == want.omcc_alloc || alloc_by_omci ||
		 gpon_ploam_data_alloc_known(&luna_ploam, want.alloc));
	/* Presence here includes submitted-but-uncertain hardware ownership, not
	 * a false claim that the original CAM installation completed. */
	if (luna_data_dirty())
		visible.alloc_bound = true;
	want.unsettled = binding.provisional &&
			 !gpon_data_settled(&settle, &want, gpon_fsm_ticks, LUNA_DATA_SETTLE_TICKS);
	plan = gpon_data_plan_decide(&visible, &want);
#ifdef CONFIG_GPON_GEM_DIAG
	luna_gem_diag_report(&visible, &want, &binding);
#endif
	if (plan == GPON_DATA_TEARDOWN || plan == GPON_DATA_REPLACE ||
	    (luna_data_dirty() && !luna_data.armed.installed)) {
		rc = luna_data_retire();
		goto out; /* Replacement gets a fresh poll; at most one heavy attempt. */
	}
	if (plan == GPON_DATA_KEEP) {
		WRITE_ONCE(luna_data_admitted, want.omcc_up);
		goto out;
	}
	if (plan != GPON_DATA_INSTALL || !data_gem_en) {
		WRITE_ONCE(luna_data_admitted, false);
		goto out;
	}
	luna_data.armed.alloc = want.alloc;
	luna_data.armed.gem = want.gem;
	luna_data.armed.rides_omcc =
		gpon_gem_us_tcont_decide(want.alloc, want.omcc_alloc, false) ==
		GPON_GEM_US_BIND_IS_OMCC;
	luna_data_qid = luna_data.armed.rides_omcc ? GPON_OMCC_PHYS_QID :
		luna_tcont_phys_qid(GPON_DATA_TCONT);
	if (!luna_data.armed.rides_omcc) {
		/* Set obligations BEFORE the first write: a timeout can mean submitted. */
		luna_data.alloc_dirty = luna_data.queue_dirty = true;
		rc = gpon_install_tcont(GPON_DATA_TCONT, want.alloc);
		if (rc)
			goto out;
	}
	luna_data.armed.alloc_bound = true;
	gpon_data_gem_port = want.gem;
	gpon_data_gem_solicited = true;
	rc = gpon_install_data_gem();
	if (!rc) {
		luna_data.armed.installed = true;
		gpon_data_alloc = want.alloc;
		gpon_data_tcont_installed = !luna_data.armed.rides_omcc;
		luna_ploam.data_alloc = want.alloc;
		luna_ploam.data_tcont_installed = gpon_data_tcont_installed;
		WRITE_ONCE(luna_data_admitted, true);
	}
out:
	if (rc && rc != luna_data.error)
		pr_warn("luna-gpon: data reconciliation failed rc=%d; ownership retained\n", rc);
	luna_data.error = rc;
	if (want.omcc_up) {
		luna_idle_tconts_sync();
		luna_services_sync(svc, nsvc);
		omci_meters_apply(&luna_meter, svc, nsvc);
	}
}

static void luna_omci_service(void)
{
	luna_omci_poll();
	luna_data_reconcile();
	luna_omci_report_selftest();
	if (!(luna_ploam.ticks % LUNA_OMCI_ALARM_TICKS)) {
		luna_omci_report_alarm();
		luna_omci_report_uni_link();
	}
}

/* THE OLT'S VLAN SERVICE MODEL REACHES THIS FAMILY -- and what it can do
 * with it is REPORTED rather than claimed.
 *
 * The core models the whole of ME 171: it decodes each row, DECIDES it into a
 * filter+treatment, and hands it to a family through `struct gpon_vlan_ops`,
 * counting four outcomes. Measured 2026-09-16: NO family filled that table and
 * NOBODY called the walker, so the entire model -- decode, decide, emit -- was
 * dead code, and the service the OLT provisions reached nothing at all. That is
 * the same shape as `rtk_tr142.ko`, which is precisely this translation on the
 * vendor side, and the same shape as `pf_rg`'s missing half.
 *
 * ⚠⚠ `rule_install` REFUSES, ON PURPOSE, AND THAT IS NOT A STUB. No Luna VLAN
 * rule encoding has been MEASURED for these shapes: writing one from the switch
 * VLAN tables because they look close would put an unmeasured rule on a WAN that
 * works today, which is the defect this tree calls a value the author supplied
 * where a human had to register one. A refusal is a THIRD answer and the ledger
 * keeps it apart from "nobody was listening": `failed` means the family was
 * asked and said no, `no_installer` means nothing was there to ask.
 *
 * ⇒ what this buys NOW is the measurement that was missing: the OLT's rows, per
 * instance, with the shapes it actually asks for. The next increment implements
 * those shapes and not a generic VLAN engine.
 */
static int luna_vlan_rule_install(void *ctx, const struct gpon_vlan_rule *r)
{
	(void)ctx; (void)r;
	return -EOPNOTSUPP;	/* asked, and refused -- see the note above */
}

static int luna_vlan_rule_remove(void *ctx, const struct gpon_vlan_rule *r)
{
	(void)ctx; (void)r;
	return -EOPNOTSUPP;
}

static const struct gpon_vlan_ops luna_vlan_ops = {
	.rule_install	= luna_vlan_rule_install,
	.rule_remove	= luna_vlan_rule_remove,
};

/* Walk every ME 171 the OLT provisioned and render what came back.  It installs
 * nothing (see above), so reading this file cannot move the data path. */
static void luna_vlan_service_show(struct seq_file *s)
{
	struct gpon_vlan_commit_result tot = { 0 }, one;
	struct gpon_vlan_inst_attrs a = { 0 };
	struct omci_onu *onu;
	unsigned long flags;
	unsigned int i, insts = 0;

	spin_lock_irqsave(&luna_omci_lock, flags);
	onu = luna_omci.onu;
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	if (!onu) {
		seq_puts(s, "vlan_service: no ONU attached -- could not ask\n");
		return;
	}
	/* ⚠ WALK THE MODEL'S OWN SLOTS. The first cut invented an accessor
	 * (`gpon_ext_vlan_inst`) that does not exist -- the record carries its
	 * own `inst` and `used`, so reading it is the honest enumeration. */
	for (i = 0; i < GPON_EXT_VLAN_MAX; i++) {
		u16 inst = onu->vlan.ext[i].inst;

		if (!onu->vlan.ext[i].used ||
		    !gpon_ext_vlan_nrow(&onu->vlan, inst))
			continue;
		insts++;
		gpon_vlan_commit_inst(&onu->vlan, &luna_vlan_ops, NULL, inst,
				      &a, &one);
		tot.installed += one.installed;
		tot.failed += one.failed;
		tot.no_installer += one.no_installer;
		tot.undecided += one.undecided;
	}
	seq_printf(s,
		   "vlan_service: me171_inst=%u rows{installed=%u refused=%u no_installer=%u undecided=%u} attr_owed=%u\n",
		   insts, tot.installed, tot.failed, tot.no_installer,
		   tot.undecided, onu->vlan.attr_owed);
	seq_puts(s,
		 "vlan_service: refused = this family was ASKED and said no (no Luna rule encoding is measured for these shapes); undecided = the CORE could not represent the row\n");
}

static void luna_omci_seq_show(struct seq_file *s)
{
	char resp[320] = "", far[96];
	unsigned long flags;
	u32 queued, count, overflow, closed, accepted, resets, tx_errors, oversize;

	spin_lock_irqsave(&luna_omci_lock, flags);
	if (luna_omci.onu) {
		omci_resp_fmt(luna_omci.onu, READ_ONCE(luna_activation_ready),
			      READ_ONCE(luna_omci.tx_sent), READ_ONCE(luna_omci.tx_errors),
			      resp, sizeof(resp));
	}
	omci_farend_fmt(luna_omci.onu, far, sizeof(far));
	queued = luna_omci.queued;
	count = luna_omci.count;
	overflow = luna_omci.overflow;
	closed = luna_omci.closed;
	oversize = luna_omci.oversize;
	accepted = luna_omci.accepted;
	resets = luna_omci.resets;
	tx_errors = READ_ONCE(luna_omci.tx_errors);
	spin_unlock_irqrestore(&luna_omci_lock, flags);
	seq_puts(s, resp);
	seq_puts(s, far);
	seq_printf(s, "omci_queue: queued=%u pending=%u overflow=%u closed=%u accepted=%u resets=%u tx_errors=%u oversize=%u\n",
		   queued, count, overflow, closed, accepted, resets, tx_errors, oversize);
	luna_vlan_service_show(s);
	seq_printf(s, "data_owner: admitted=%u installed=%u alloc_bound=%u alloc=%u gem=%u qid=%u error=%d\n",
		   luna_gpon_data_ready(), READ_ONCE(luna_data.armed.installed),
		   READ_ONCE(luna_data.armed.alloc_bound), READ_ONCE(luna_data.armed.alloc),
		   READ_ONCE(luna_data.armed.gem), READ_ONCE(luna_data_qid), READ_ONCE(luna_data.error));
}



/* Several upstream-config registers (US_CFG, US_LASER, MIN_DELAY) sit behind a write-protect gate:
 * a write only takes effect while the protect register holds the unlock magic. */
static void gpon_wr_us_protected(u32 off, u32 val)
{
	gpon_wr(GPON_GTC_US_WRITE_PROTECT, GPON_US_WP_UNLOCK);
	gpon_wr(off, val);
	gpon_wr(GPON_GTC_US_WRITE_PROTECT, GPON_US_WP_LOCK);
}

/* Program the upstream burst-mode overhead (PLOu preamble + delimiter) the OLT asks for in its
 * Upstream_Overhead PLOAM. */
static void gpon_apply_boh(bool ranged)
{
	u8 oh[GPON_BOH_LEN];
	u8 guard = gpon_boh_guard, t3 = ranged ? gpon_boh_t3ranged : gpon_boh_t3pre;
	u8 rep, i, boh_len, size;
	unsigned int want;

	/* Exact port of the stock burst-overhead build. */
	if (guard > 32)
		guard = 32;
	rep = guard / 8;			/* boh_repeat = whole guard bytes (fill index) */

	/* WIDEN BEFORE CLAMPING. */
	want = t3 ? (unsigned int)rep + t3 + 3 : GPON_BOH_LEN;
	if (want > GPON_BOH_MAX_LEN) {
		/* The value came off the wire and the hardware field cannot hold
		 * it, so it is a RANGE finding, not support work: report it with
		 * the guard and t3 that produced it, then clamp. */
		u8 dmp[2] = { guard, t3 };

		gpon_unsup_report("boh_len", GPON_UNSUP_RANGE, want,
				  "at-most-252", dmp, sizeof(dmp));
		want = GPON_BOH_MAX_LEN;
	}
	boh_len = (u8)want;		/* total burst-overhead length */
	size = (boh_len > GPON_BOH_LEN) ? GPON_BOH_LEN : boh_len;	/* stored bytes (<=12) */
	if (size < 4)				/* need room for >=1 fill + 3 delimiter */
		size = 4;

	memset(oh, 0xaa, sizeof oh);
	for (i = 0; i < rep && i < (u8)(size - 3); i++)
		oh[i] = 0xaa;			/* guard bytes */
	for (; i < (u8)(size - 3); i++)
		oh[i] = gpon_boh_ptn;		/* Type-3 preamble fill (= bursthead[rep]) */
	oh[size - 3] = gpon_boh_delim[0];	/* delimiter at the TRUE end of the burst */
	oh[size - 2] = gpon_boh_delim[1];
	oh[size - 1] = gpon_boh_delim[2];

	/* BOH_REPEAT is NOT guard/8: it is the stored-byte index of the LAST preamble byte before
	 * the delimiter, (size - 4). */
	gpon_wr(GPON_GTC_US_BOH_CFG,
		(((size - 4) & 0xf) << 8) | (boh_len & 0xff));	/* REPEAT=size-4, LENGTH=full */
	for (i = 0; i < size; i++)
		gpon_wr(GPON_GTC_US_BOH_DATA + i * 4, oh[i]);

	luna_log("BOH %s guard=%u rep=%u boh_repeat=%u ptn=0x%02x delim=%02x%02x%02x t3=%u boh_len=%u size=%u oh=%*phN\n",
		ranged ? "ranged" : "prerng", guard, rep, (size - 4) & 0xf, gpon_boh_ptn,
		gpon_boh_delim[0], gpon_boh_delim[1], gpon_boh_delim[2],
		t3, boh_len, size, size, oh);
}

/* Upstream equalization delay. */
static void gpon_set_eqd(u32 value)
{
	u32 min_delay1 = (gpon_rd(GPON_GTC_US_MIN_DELAY) >> 7) & 0x1ff;
	u32 eqd1  = value + min_delay1 * 128;
	/* The CORE's constant, not a second spelling of it: this arithmetic and
	 * gpon_ploam.c's set_eqd() must divide by the same number or the A/B
	 * switch between them would range the ONU differently. */
	u32 multi = eqd1 / GPON_PLOAM_EQD_FRAME_LEN;
	u32 intra = eqd1 - multi * GPON_PLOAM_EQD_FRAME_LEN;

	gpon_wr(GPON_GTC_US_EQD,
		((multi & GPON_EQD_MF_MASK) << GPON_EQD_MF_SHIFT) |
		(intra & GPON_EQD_INFRAME_MASK));
}

static u32 gpon_o5_entry_tick;
static bool gpon_vlan_lan_open;

/* Re-lock the TX CMU PLL at O3 entry. */
static void gpon_txpll_relock(void)
{
	if (!serdes_txpll_relock)
		return;
	if (sw_rd(SDS_ANA_COM_REG27) & SDS_CMU_EN) {
		sw_field(SDS_ANA_COM_REG27, 10, 10, 0);		/* CMU enable -> 0      */
		udelay(100);
		sw_field(SDS_ANA_COM_REG27, 10, 10, 1);		/* -> 1 (re-acquire)    */
		udelay(100);
	}
	sw_field(WSDS_DIG_1D, 14, 14, 0);			/* FIFO r/w ptr re-sync */
	sw_field(WSDS_DIG_1D, 14, 14, 1);
	luna_log("TX-PLL relock (CMU re-toggle + FIFO re-sync) at O3 entry\n");
}

/* The ACTION is lifted for the core's ops; the POLICY stays: the core decides
 * WHEN to reseat the CDR and when to arm the key switch, while whether this
 * board should skip a reseat after a healthy O5 is this shell's rule. */
static void gpon_cdr_reseat(void)
{
	/* Re-seat US-TX SerDes interface reset-B (softirq-safe, TX-only; the locked
	 * DS RX framer is undisturbed) so the next re-range starts from a fresh
	 * serializer lock instead of the prior marginal one. */
	sw_field(WSDS_DIG_1D, 16, 16, 0);
	udelay(500);
	sw_field(WSDS_DIG_1D, 16, 16, 1);
}

static void gpon_aes_arm_switch(u32 fc)
{
	gpon_wr(0x3014, fc);	/* AES_KEY_SWITCH_TIME[29:0] */
}


/* The REGISTER CLUSTER alone, and the split is the core's CONTRACT: gpon_ploam.h says of the
 * o5_rearm_burst op "re-apply the US packed-burst register cluster. */
static void gpon_o5_rearm_burst_regs(void)
{
	if (!READ_ONCE(luna_activation_ready))
		return;
	/* Re-apply the O5 packed-burst gate cluster on EVERY O5 entry, not just at
	 * __init: a re-range performs a GMAC/SDS reset that can clear these US-side
	 * registers ("isolated tolerates, packed exposes"). US-side only. */
	if (!o5_rearm_burst_gate)
		return;
	gpon_wr_us_protected(0x5188, gtune->us_optic_sd_th);	/* US_OPTIC_SD_TH, per chip */
	gpon_field(0x526c, 0, 0, 1);			/* US_PWR_SAV_MODE */
	if (gtune->us_pwr_sav_dg_tx_opt)
		gpon_field(0x526c, 16, 16, 1);		/* DG_TX_OPT, per chip */
	gpon_wr(GPON_GEM_US_PWR_SAV_CFG, (0x10u << 16) | 0x100u);	/* GEM_US_PWR_SAV_CFG */
	gpon_wr(GPON_GEM_US_EOB_MERGE, 0x00000028u);			/* GEM_US_EOB_MERGE */
}

/* The cluster PLUS the auto-No_message keepalive re-arm: what THIS driver's own
 * FSM has always done on an O5 entry, unchanged.  The core FSM must NOT reach
 * this one -- it sends its own No_message. */

static void gpon_below_o5(void)
{
	luna_data_suspend();
	gpon_rerange_start_j = jiffies ? jiffies : 1;	/* start the outage timer */
	gpon_o5_entry_tick = 0;
	/* VLAN_FILTER stays cleared so LAN management survives the WAN-down/re-range;
	 * the OLT re-config on resume tolerates it. */
}

static void gpon_fsm_set_state(u8 st)
{
	u8 prev = gpon_fsm_state;

	/* gpon_hold: keep the FSM parked at O1 — refuse every advance past O1 so the
	 * GPON never ranges/deactivates and the shared switch datapath stops churning,
	 * leaving br-lan + the WiFi AP stable for LAN+WiFi access. (GPON/WAN off.) */
	if ((!READ_ONCE(luna_activation_ready) || gpon_hold) && st > 1)
		return;
	/* The HW ONU_STATE field uses our 1-based numbers (O1..O5 = 1..5) and
	 * gates the GTC's auto-SN/ranging transmitter.  Written BEFORE any
	 * print: the console is synchronous, and a GTC left at O4 behind the
	 * ranged flush answered the OLT's O5 grants as ranging requests (field
	 * X111W, production OLT, 2026-10-02). */
	gpon_field(GPON_GTC_DS_ONU_ID_STATUS, 3, 0, st);
	if (gpon_fsm_state != st)
		luna_log("ONU state O%u -> O%u\n", gpon_fsm_state, st);
	if (prev == 5 && st != 5)
		o5loss_note();
	else if (st == 5 && prev != 5)
		o5loss_arm();
	if (prev != st)
		gpon_los_run = 0;	/* fresh LOS debounce window on every transition */
	gpon_fsm_state = st;

	/* Hybrid LAN/VLAN bookkeeping: mark O5 entry; on any drop below O5, re-arm VLAN
	 * filtering for the next config and reset the LAN-open timer. */
	if (st == 5 && prev != 5) {
		/* Re-range completion diagnostic: if we had dropped below O5 (fiber LOS, deact,
		 * watchdog), this O5 re-entry closes the outage. */
		if (gpon_rerange_start_j) {
			gpon_rerange_cnt++;
			gpon_last_outage_ms = jiffies_to_msecs(jiffies - gpon_rerange_start_j);
			gpon_rerange_start_j = 0;
			if (!gpon_rerange_last_log_j ||
			    time_after(jiffies, gpon_rerange_last_log_j + msecs_to_jiffies(2000))) {
				luna_log("re-range #%u -> O5 (outage ~%u ms); data-GEM re-install pending\n",
					gpon_rerange_cnt, gpon_last_outage_ms);
				gpon_rerange_last_log_j = jiffies;
			}
		}
		gpon_o5_entry_tick = gpon_fsm_ticks ? gpon_fsm_ticks : 1;
		luna_mark(&luna_marks.o5_ms);
		gpon_avc_sent = 0;	/* re-report oper-up to the OLT each online */
		/* Re-apply the O5 packed-burst gate cluster + re-arm the HW auto- No_message
		 * keepalive on EVERY O5 entry, not just at __init. */
	}
	gpon_led_pon_set(st);
}

/* Process-context worker for the stock SerDes CDR-reset (invert SDS_ANA_COM_REG12 bit15, hold 10
 * ms, restore). */
static void gpon_cdr_reset_worker(struct work_struct *w)
{
	if (!READ_ONCE(luna_activation_ready))
		return;
	u32 cdr;

	if (!serdes_cdr_reset)
		return;
	/* The DS GTC runs on the recovered clock: while the CDR is reset, neither the
	 * GPON interrupt nor the tick (luna_fsm_lock) may read it. */
	if (luna_gpon_irq)
		disable_irq(luna_gpon_irq);
	spin_lock_bh(&luna_fsm_lock);
	cdr = sw_rd(SDS_ANA_COM_REG12);
	sw_wr(SDS_ANA_COM_REG12, cdr ^ BIT(15));
	mdelay(10);
	sw_wr(SDS_ANA_COM_REG12, cdr);
	spin_unlock_bh(&luna_fsm_lock);
	if (luna_gpon_irq)
		enable_irq(luna_gpon_irq);
	/* the computed address, for the reason given at the other call site */
	luna_log("re-range serdesCdr_reset pulse (COM_REG12 @ 0x%05x bit15), restored=0x%08x\n",
		SDS_ANA_COM_REG12, cdr);
}

/* THIS FSM IS THE DUPLICATE. */
static void luna_op_ploam_tx(void *sh, u8 queue, const u8 m[GPON_PLOAM_US_LEN])
{
	(void)sh;			/* single-instance driver: state is file-scope */
	gpon_send_cpu_ploam(queue, m);
}

static void luna_op_arm_dying_gasp(void *sh, const u8 m[GPON_PLOAM_US_LEN])
{
	(void)sh;
	gpon_send_cpu_ploam(PLM_US_QUEUE_DYING_GASP, m);
}

static void luna_op_boh_write(void *sh, u32 cfg_word, const u8 *oh, u8 size)
{
	u8 i;

	(void)sh;
	/* The write half of gpon_apply_boh(): the core composed cfg_word and the
	 * overhead bytes, so only the registers are left here. */
	gpon_wr(GPON_GTC_US_BOH_CFG, cfg_word);
	for (i = 0; i < size; i++)
		gpon_wr(GPON_GTC_US_BOH_DATA + i * 4, oh[i]);
}

static u32 luna_op_get_min_delay(void *sh)
{
	(void)sh;
	return (gpon_rd(GPON_GTC_US_MIN_DELAY) >> 7) & 0x1ff;	/* MIN_DELAY1 */
}

static void luna_op_set_eqd(void *sh, u32 multiframe, u32 intraframe)
{
	(void)sh;
	gpon_wr(GPON_GTC_US_EQD,
		((multiframe & GPON_EQD_MF_MASK) << GPON_EQD_MF_SHIFT) |
		(intraframe & GPON_EQD_INFRAME_MASK));
}

static void luna_op_us_ploam_flush(void *sh)
{
	(void)sh;
	/* PLM_FLUSH_BUF is edge-triggered, 0 THEN 1, read-modify-write because
	 * CRC_GEN_EN|ONUID_OVRD share the word. */
	gpon_field(GPON_GTC_US_PLOAM_CFG, 4, 4, 0);
	gpon_field(GPON_GTC_US_PLOAM_CFG, 4, 4, 1);
}

static void luna_op_set_hw_state(void *sh, enum gpon_ostate st)
{
	(void)sh;
	gpon_fsm_set_state((u8)st);
}

static void luna_op_set_hw_onu_id(void *sh, u8 onu_id)
{
	(void)sh;
	/* BOTH registers. The ONU-ID lives in two places on this GTC */
	gpon_field(GPON_GTC_DS_ONU_ID_STATUS, 15, 8, onu_id);
	gpon_field(GPON_GTC_US_ONU_ID, 15, 8, onu_id);
}

static void luna_op_on_below_o5(void *sh)
{
	(void)sh;
	gpon_below_o5();
}

static void luna_op_o5_rearm_burst(void *sh)
{
	(void)sh;
	/* The CLUSTER ONLY: gpon_ploam.h's contract ends with "the core emits the
	 * No_message that follows it", and it does. Wiring this op to
	 * gpon_o5_rearm_burst(), which sends one too, put TWO No_messages on the
	 * wire per O5 entry. The native FSM keeps the pair. */
	gpon_o5_rearm_burst_regs();
}

static void luna_op_install_data_gem(void *sh, u16 gem)
{
	(void)sh;
	(void)gem; /* Reconciliation below owns the accepted model and hardware. */
}

static void luna_op_cdr_reseat(void *sh)
{
	(void)sh;
	/* BOTH halves: the interface reset-B re-strobe does not re-lock the serializer CDR, the 10
	 * ms invert/hold/restore pulse does, and that pulse cannot run in softirq. */
	gpon_cdr_reseat();
	schedule_work(&gpon_cdr_reset_work);
}

static void luna_op_aes_arm_switch(void *sh, u32 superframe)
{
	(void)sh;
	gpon_aes_arm_switch(superframe);
}

static void luna_op_rng(void *sh, u8 *out, unsigned int len)
{
	(void)sh;
	/* The core wants a randomness SOURCE and this shell already uses the
	 * kernel's; gpon_send_key() reaches the same generator. */
	get_random_bytes(out, len);
}

static void luna_op_omci_report_oper_up(void *sh)
{
	(void)sh;
	/* Already an EXPORT_SYMBOL'd cross-module call this driver makes: the
	 * Ethernet driver owns the OMCI shell that reports the VEIP AVC. */
	rtl9602c_eth_omci_report_oper_up();
}

static int luna_op_ds_bip_errors(void *sh, u32 *count)
{
	(void)sh;
	*count = gpon_rd(GPON_GTC_DS_MISC_CNTR_BIP_ERR_BLK);	/* REI is its one reader */
	return 0;
}

static void luna_op_analog_relock(void *sh)
{
	(void)sh;
	gpon_txpll_relock();
	WRITE_ONCE(luna_laser_restrobe_owed, 1);
}

static void luna_op_o3_feed_reset(void *sh)
{
	(void)sh;
	/* The same body the native O3 branch runs, and it must be: this op is reached
	 * from gpon_ploam_ds() on the FSM timer, while gpon_us_feed_rearm() is the
	 * PROCESS-CONTEXT variant that reaches __get_free_pages(GFP_KERNEL). */
	gpon_o3_feed_unpark();
}

static void luna_op_aes_stage_key(void *sh, const u8 key[16])
{
	(void)sh;
	gpon_aes_stage_key(key);
}

static int luna_op_install_omcc(void *sh, u16 gem)
{
	(void)sh;
	return gpon_install_omcc(gem);
}

static int luna_op_install_tcont(void *sh, u8 tcont, u16 alloc)
{
	(void)sh;
	/* Park the unused CAM entries FIRST, so the entry about to be written is the only one that
	 * can match this Alloc-ID */
	if (alloc_cam_park && tcont == GPON_OMCC_TCONT) {
		int rc = gpon_alloc_cam_clear_others(GPON_OMCC_TCONT);

		if (rc)
			return rc;
	}
	return gpon_install_tcont(tcont, alloc);
}

/* `trace` is the one op left NULL-able: gpon_ploam.h calls it "NEVER load-bearing, NULL is always
 * legal" and the core null-checks it. */
static struct gpon_ploam_cfg luna_ploam_cfg_live __maybe_unused;

static const struct gpon_ploam_cfg luna_ploam_cfg __maybe_unused = {
	.hold			= false,	/* set from gpon_hold at init */
	.cdr_reseat_on_reactivate = true,	/* from cdr_reseat_on_reactivate */
	.o5_rearm_burst_gate	= true,		/* from o5_rearm_burst_gate */
	.o3_feed_reset		= false,	/* from o3_feed_reset */
	.data_gem_en		= true,		/* from data_gem_en */
	.omcc_alt_bind		= false,	/* from omcc_alt_bind */
	/* The STATIC default only: 0 means "use the LIVE ONU-ID", which is the rule.
	 * The live copy below carries gpon_omcc_alloc, a module_param the native FSM
	 * honours -- nothing copied it here, so with core_fsm=1 the SAME knob was
	 * silently ignored while core_fsm=0 obeyed it (ploam_fsm_diff_test W3). */
	.omcc_alloc_override	= 0,
	.omcc_tcont		= GPON_OMCC_TCONT,	/* 16 on Luna */
	.omcc_tcont_alt		= GPON_OMCC_TCONT_ALT,	/* 1, only when alt_bind */
	.data_tcont		= GPON_DATA_TCONT,	/* 8 on Luna */
};

static const char *o5loss_ev_name(int ev, char *b, size_t n)
{
	if (ev < 0)
		return "none";
	if (gpon_ploam_ev_name(ev))
		return gpon_ploam_ev_name(ev);
	scnprintf(b, n, "ev%d", ev);
	return b;
}

static void o5loss_save(struct work_struct *w)
{
	static char text[256];
	char at[24], nm[12];
	struct o5loss_rec r;
	unsigned long flags;
	u32 losses, saved;

	spin_lock_irqsave(&o5loss.lock, flags);
	r = o5loss.lost;
	losses = o5loss.losses;
	saved = o5loss.saved;
	spin_unlock_irqrestore(&o5loss.lock, flags);
	o5loss_utc(at, sizeof(at), r.at);
	scnprintf(text, sizeof(text), "event=gpon-o5-lost\nlosses=%u not_recorded_before=%u\n"
		  "at=%s uptime=%us o5_held=%us\nlast_core_event=%s a=%u b=%u %us_before unknown_ploam_in_o5=%u\n",
		  losses, losses - saved - 1, at, r.up_s, r.held_s, o5loss_ev_name(r.ev, nm, sizeof(nm)),
		  r.a, r.b, r.ev_age_s, r.unknown);
	luna_log("%s", text);
	spin_lock_irqsave(&o5loss.lock, flags);
	o5loss.saved = losses;
	o5loss.saved_j = jiffies;
	spin_unlock_irqrestore(&o5loss.lock, flags);
}

/* The instrument must be REMOVABLE, because it is a SUSPECT. */
#ifdef CONFIG_GPON_PLOAM_DIAG
static bool core_trace = true;
module_param(core_trace, bool, 0644);
MODULE_PARM_DESC(core_trace, "1=the core FSM's events are printed (default; needed to diagnose it). 0=silent, for measuring whether the printing itself perturbs activation");
#else
static const bool core_trace;
#endif

/* FAMILY half of the core's gpon_ploam_diag: read THIS silicon's counters and print the
 * core-formatted line. */
static unsigned long luna_poll_prev_jiffies;
static u32 luna_poll_gap_ms;	/* start of this poll - start of the previous, ms */
static u8 luna_rx_burst_idx;	/* DS PLOAMs this poll dequeued before the current one */

/* FAMILY half of the core's gpon_bwcap_diag. */
static struct gpon_bwcap_diag luna_bwcap;
static bool luna_bwcap_armed;

/* The longest window the 8-bit CAP_FRAME_NUM allows: 255 frames = 32 ms, longer than the poll
 * period, so the harvest (which re-arms) always comes first and no frame between two polls goes
 * uncaptured. */
#define LUNA_BWCAP_FRAMES	0xffu
#define LUNA_BWCAP_RAW_N	6	/* raw entries shown per point */

static u32 luna_bwcap_raw[2 * LUNA_BWCAP_RAW_N];	/* the first VALID entries since the last point */
static unsigned int luna_bwcap_raw_n;

static void luna_bwcap_arm(void)
{
	gpon_wr(GPON_BWMAP_CTRL, 0);
	gpon_wr(GPON_BWMAP_CTRL, GPON_BWMAP_CAP_CLR | LUNA_BWCAP_FRAMES);
	gpon_wr(GPON_BWMAP_CTRL, GPON_BWMAP_CAP_EN | LUNA_BWCAP_FRAMES);
}

/* DEBUG (CONFIG_GPON_PLOAM_DIAG): the first N ticks of every O5, one line per
 * tick -- what the upstream did with the grants the GTC accepted. Built for an
 * OLT we cannot see: "grants accepted, nothing sent" (2026-09-30, production
 * OLT). gpon_rd only: pi_rd hangs this context. */
static uint o5_window_ticks;
module_param(o5_window_ticks, uint, 0644);
MODULE_PARM_DESC(o5_window_ticks, "DEBUG: log the upstream every FSM tick for the first N ticks of each O5 (0 = off)");

static void luna_bwcap_arm(void);

static void luna_o5_window_sample(void)
{
	unsigned int i, n = 0, pl = 0;
	u32 first0 = 0, first1 = 0;

	for (i = 0; i < GPON_BWMAP_ENTRIES; i++) {
		u32 w0 = gpon_rd(BWMAP_DATA(2 * i));

		if (!(w0 & GPON_BWMAP_ENT_VALID))
			continue;
		if (!n++) {
			first0 = w0;
			first1 = gpon_rd(BWMAP_DATA(2 * i + 1));
		}
		if (w0 & GPON_BWMAP_ENT_PLOAMU)
			pl++;
	}
	luna_bwcap_arm();
	luna_log("o5win +%u ticks grants=%u ploamu=%u first=%08x/%08x | us_intr dlt=%x sts=%x | ploam_ind=%03x cpu_tx=%08x auto_tx=%08x | gem_byte=%u dbru=%u idle16=%u | eqd=%08x boh=%03x sstart=%u\n",
		gpon_fsm_ticks - gpon_o5_entry_tick, n, pl,
		first0, first1,
		gpon_rd(GPON_GTC_US_INTR_DLT), gpon_rd(GPON_GTC_US_INTR_STS),
		gpon_rd(GPON_GTC_US_PLOAM_IND) & 0x7ffu,
		gpon_us_misc_cnt(2), gpon_us_misc_cnt(3),
		gpon_us_misc_cnt(4), gpon_us_misc_cnt(1), gpon_rd(TCONT_IDLE_STAT(16)),
		gpon_rd(GPON_GTC_US_EQD), gpon_rd(GPON_GTC_US_BOH_CFG) & 0xfffu,
		gpon_rd(GPON_GTC_US_PROC_MODE) & 1u);
}

/* Empty the capture into the accumulator.  Does not re-arm. */
static void luna_bwcap_harvest(void)
{
	unsigned int i, found = 0;

	if (gpon_rd(GPON_BWMAP_STS) & GPON_BWMAP_CAP_OVERFL)
		luna_bwcap.overfl++;
	for (i = 0; i < GPON_BWMAP_ENTRIES; i++) {
		u32 w0 = gpon_rd(BWMAP_DATA(2 * i));
		u32 w1 = gpon_rd(BWMAP_DATA(2 * i + 1));
		u8 tc = w0 & GPON_BWMAP_ENT_TCONT_MASK;

		if (!(w0 & GPON_BWMAP_ENT_VALID))
			continue;
		found++;
		if (luna_bwcap_raw_n < LUNA_BWCAP_RAW_N) {
			luna_bwcap_raw[2 * luna_bwcap_raw_n] = w0;
			luna_bwcap_raw[2 * luna_bwcap_raw_n + 1] = w1;
			luna_bwcap_raw_n++;
		}
		luna_bwcap.entries++;
		luna_bwcap.tconts |= BIT(tc);
		if (!(w0 & GPON_BWMAP_ENT_PLOAMU))
			continue;
		luna_bwcap.ploamu++;
		if (tc == GPON_OMCC_TCONT) {
			luna_bwcap.omcc_ploamu++;
			luna_bwcap.last_raw0 = w0;
			luna_bwcap.last_raw1 = w1;
		}
	}
	luna_bwcap.harvests++;
	if (found)
		luna_bwcap.nonempty++;
	luna_bwcap.valid = GPON_BWCAP_HAS;
}

/* Called once per FSM poll, before the DS-PLOAM drain. */
static void luna_bwcap_poll(void)
{
	if (!IS_ENABLED(CONFIG_GPON_PLOAM_DIAG))
		return;
	if (gpon_fsm_state >= 5) {
		luna_bwcap_armed = false;	/* re-armed (with CLR) on the next activation */
		return;
	}
	if (luna_bwcap_armed)
		luna_bwcap_harvest();
	luna_bwcap_arm();
	luna_bwcap_armed = true;
}

static void luna_ploam_diag(enum gpon_ploam_diag_point p)
{
	struct gpon_ploam_diag d;
	char line[256];
	u32 cpu, auto_;

	if (!IS_ENABLED(CONFIG_GPON_PLOAM_DIAG))
		return;
	d.valid      = GPON_PDIAG_HAS_ALL;
	d.ploam_acpt = gpon_rd(GPON_GTC_DS_MISC_CNTR_PLOAM_ACPT);
	d.bwm_acpt   = gpon_bwm_acpt_since(&gpon_bwm_acpt_diag_last);
	d.bwm_fail   = gpon_rd(GPON_GTC_DS_MISC_CNTR_BWM_FAIL);
	d.bwm_inv    = gpon_rd(GPON_GTC_DS_MISC_CNTR_BWM_INV);
	/* US-GTC misc PM: idx 2 = PLOAM_CPU_TX, idx 3 = PLOAM_AUTO_TX. */
	cpu   = gpon_us_misc_cnt(2);
	auto_ = gpon_us_misc_cnt(3);
	d.us_ploam_tx = (cpu & 0xffff) + (cpu >> 16) + (auto_ & 0xffff) + (auto_ >> 16);
	d.us_sn_tx    = auto_ >> 16;
	d.us_onu_id  = (gpon_rd(GPON_GTC_US_ONU_ID) >> GPON_GTC_US_ONU_ID_SHIFT) & GPON_ONU_ID_MASK;
	d.ds_onu_id  = (gpon_rd(GPON_GTC_DS_ONU_ID_STATUS) >> GPON_ONU_ID_SHIFT) & GPON_ONU_ID_MASK;
	d.poll_gap_ms = luna_poll_gap_ms;
	d.rx_burst_idx = luna_rx_burst_idx;
	{
		u32 act = gpon_rd(GPON_GTC_DS_MISC_CNTR_ACTIVE);

		d.sn_req  = GPON_GTC_DS_ACTIVE_SN_REQ(act);
		d.rng_req = GPON_GTC_DS_ACTIVE_RNG_REQ(act);
	}
	gpon_ploam_diag_format(line, sizeof(line), p,
			       luna_now_ms(), gpon_fsm_state, &d);
	luna_log("%s\n", line);
	/* The accepted-grant capture since the previous point: empty the engine into
	 * the accumulator, report, then start the next window. */
	if (luna_bwcap_armed) {
		luna_bwcap_harvest();
		luna_bwcap_arm();
	}
	gpon_bwcap_diag_format(line, sizeof(line), p,
			       luna_now_ms(), gpon_fsm_state,
			       luna_bwcap_armed ? &luna_bwcap : NULL);
	luna_log("%s\n", line);
	if (luna_bwcap_raw_n) {
		/* The first entries since the last point, raw and family-specific, so a
		 * human can tell twelve real grants from one entry read twelve times. */
		unsigned int i;
		int pos = 0;

		for (i = 0; i < luna_bwcap_raw_n && pos < (int)sizeof(line) - 20; i++)
			pos += scnprintf(line + pos, sizeof(line) - pos, " %08x/%08x",
					 luna_bwcap_raw[2 * i], luna_bwcap_raw[2 * i + 1]);
		luna_log("bwcap-raw %s first%u=%s\n",
			gpon_ploam_diag_point_name(p), luna_bwcap_raw_n, line);
	}
	memset(&luna_bwcap, 0, sizeof(luna_bwcap));
	luna_bwcap_raw_n = 0;
}

static void luna_op_trace(void *sh, enum gpon_ploam_ev ev, u32 a, u32 b)
{
	const char *nm = NULL;
	enum gpon_ploam_diag_point p = gpon_ploam_diag_point_of(ev);

	(void)sh;
	if (p != GPON_PDIAG_NONE)	/* the core FSM path: the WHEN is the core's event */
		luna_ploam_diag(p);
	if (ev != GPON_PLOAM_EV_STATE && gpon_ploam_ev_is_decisive(ev))
		o5loss_event(ev, a, b);
	if (!core_trace)
		return;
	if (!gpon_ploam_ev_is_decisive(ev) && !trace)
		return;
	nm = gpon_ploam_ev_name(ev);
	if (nm)
		luna_log("core %s a=%u b=%u\n", nm, a, b);
	else
		luna_log("core ev%u a=%u b=%u (no name in this shell -- the core gained an event)\n",
			(unsigned int)ev, a, b);
}

/* What the PLOAM core does not handle: the rate-limited report, and the whole
 * message kept per type so it can be read and replayed. */
static void luna_op_unsupported(void *sh, const char *kind, int cls, u32 val,
				const char *want, const u8 *data, unsigned int len)
{
	unsigned long flags;
#ifdef CONFIG_GPON_OLT_DIAG
	struct gpon_olt_rec r = { 0 };
#endif

	gpon_unsup_report(kind, cls, val, want, data, len);
	spin_lock_irqsave(&o5loss.lock, flags);
	o5loss.now.unknown++;
	spin_unlock_irqrestore(&o5loss.lock, flags);
#ifdef CONFIG_GPON_OLT_DIAG
	if (!data || !len)
		return;
	r.t_us = div_u64(luna_ds_rx_ns ? luna_ds_rx_ns : ktime_get_boottime_ns(), 1000);
	r.ostate = (u8)luna_ploam.state;
	r.dir = GPON_OLT_DS;
	r.len = len > GPON_OLT_PDU ? GPON_OLT_PDU : (u8)len;
	memcpy(r.pdu, data, r.len);
	spin_lock_irqsave(&luna_ploam_cap_lock, flags);
	r.seq = luna_ploam_cap.seq;
	gpon_olt_ploam_unknown_note(&luna_ploam_unknown, &r);
	spin_unlock_irqrestore(&luna_ploam_cap_lock, flags);
#endif
}

static const struct gpon_ploam_ops luna_ploam_ops __maybe_unused = {
	.ploam_tx	= luna_op_ploam_tx,
	.boh_write	= luna_op_boh_write,
	.get_min_delay	= luna_op_get_min_delay,
	.set_eqd	= luna_op_set_eqd,
	.us_ploam_flush	= luna_op_us_ploam_flush,
	.set_hw_state	= luna_op_set_hw_state,
	.set_hw_onu_id	= luna_op_set_hw_onu_id,
	.on_below_o5	= luna_op_on_below_o5,
	.o5_rearm_burst	= luna_op_o5_rearm_burst,
	.install_data_gem = luna_op_install_data_gem,
	.cdr_reseat	= luna_op_cdr_reseat,
	.aes_arm_switch	= luna_op_aes_arm_switch,
	.rng		= luna_op_rng,
	.omci_report_oper_up = luna_op_omci_report_oper_up,
	.ds_bip_errors = luna_op_ds_bip_errors,
	.analog_relock	= luna_op_analog_relock,
	.o3_feed_reset	= luna_op_o3_feed_reset,
	.aes_stage_key	= luna_op_aes_stage_key,
	.install_omcc	= luna_op_install_omcc,
	.install_tcont	= luna_op_install_tcont,
	.data_alloc_changed = luna_data_alloc_changed,
	.arm_dying_gasp	= luna_op_arm_dying_gasp,
	.trace		= luna_op_trace,
	.unsupported	= luna_op_unsupported,
};

static void gpon_fsm_handle(const u8 *m)
{
	u8 onu_id = m[0], type = m[1];
	const u8 *d = &m[2];		/* 10 data octets */

	/* Surface any DS PLOAM that is not the repetitive broadcast acquisition
	 * traffic, so activation progress is visible. */
	gpon_last_ds_type = type;
	if (trace && !gpon_ploam_ds_repetitive(type))
		luna_log("DS PLOAM onu_id=0x%02x type=0x%02x d=%*phN\n",
				    onu_id, type, 8, d);

	/* Say which FSM is dispatching, once, so a boot log is never ambiguous about its own
	 * subject. */
	{
		static bool said;

		if (!said) {
			said = true;
			luna_log("PLOAM dispatch = COMMON core gpon_ploam.c\n");
		}
	}

	if (!READ_ONCE(luna_activation_ready))
		return;

	/* Ticks x 10, NOT the wall clock, and the more accurate clock is the wrong one here. */
	if (!gpon_ploam_ds_repetitive(type))
		luna_ploam_capture(GPON_OLT_DS, m, GPON_PLOAM_DS_LEN);
	gpon_ploam_ds(&luna_ploam, m, GPON_PLOAM_DS_LEN,
		      luna_now_ms());
}

/* Has the WAN netdev received NOTHING? */
static bool gpon_wan_rx_silent(void)
{
	u32 n = rtl9602c_eth_wan_rx_count();

	return n != GPON_OMCI_RX_UNAVAIL && n == 0;
}

/* Apply identity cleanup while US is inhibited, before any rearm. The timer
 * also consumes early parameter changes through this same existing logic. */
static void gpon_apply_identity_change(void)
{
	gpon_ploam_sn_changed(&luna_ploam, luna_now_ms());
}

static bool luna_vlan_filter_ok;

#if IS_ENABLED(CONFIG_RTL9602C_ETH)	/* the RTL9602C Ethernet driver is the only caller */
/* The Ethernet driver's VLAN table carries the CPU's extension ports and a PON VLAN of its
 * own: the LAN then stays open WITH the filter, and the filter keeps WAN broadcasts off it. */
void luna_gpon_vlan_filter_ok(bool ok)
{
	WRITE_ONCE(luna_vlan_filter_ok, ok);
}
EXPORT_SYMBOL(luna_gpon_vlan_filter_ok);
#endif

/* Ahead of the activation gate: a board whose activation never becomes ready kept
 * VLAN_FILTER on and its LAN dark (X100DG, 2026-10-01). */
static void luna_lan_keep_open_poll(void)
{
	sw_field(SW_VLAN_CTRL, 0, 0, READ_ONCE(luna_vlan_filter_ok));	/* LAN open, every state */
	if (!gpon_vlan_lan_open) {
		gpon_vlan_lan_open = true;
		luna_log("LAN access open (VLAN_FILTER %d)\n",
			 READ_ONCE(luna_vlan_filter_ok));
	}
}

static bool ploam_irq = true;
module_param(ploam_irq, bool, 0644);
MODULE_PARM_DESC(ploam_irq, "answer a downstream PLOAM from its interrupt (default 1); 0 leaves it to the FSM tick, an A/B of the answer time");

static atomic64_t luna_ds_arrival_ns;	/* the oldest unread PLOAM's interrupt, 0 = none */
static u64 luna_ds_carry_ns;		/* the arrival of PLOAMs a full drain left queued */
#define GPON_FRAME_NS	125000u		/* one PLOAMd per downstream frame: queued PLOAMs are this far apart */
static bool luna_ds_waited;		/* the tick already gave a silent PLOAM one period */
/* Far above the drains one tick needs, far below a level event looping through
 * the drain (V2801RGW: 165k/s). */
#define LUNA_GPON_IRQ_TICK_BUDGET	64u
static unsigned int luna_ds_irq_burst;	/* drains the line came back from since the last tick */
static bool luna_gpon_irq_parked;	/* the line is off until the next tick */

/* Hand every queued downstream PLOAM to the core, timed from its interrupt; the
 * k-th of one drain landed no earlier than k frames after it. The tick gives an
 * unannounced PLOAM one period for its interrupt, then counts it unsignalled and
 * times it from this read. Under luna_fsm_lock. */
static void luna_ds_ploam_drain(bool from_irq)
{
	u64 arrival;
	int guard = 0;

	if (gpon_rd(GPON_GTC_DS_PLOAM_IND) & GPON_DS_PLM_BUF_EMPTY) {
		if (from_irq)
			atomic64_set(&luna_ds_arrival_ns, 0);	/* another GTC event's */
		luna_ds_waited = false;
		return;
	}
	arrival = luna_ds_carry_ns ?: (u64)atomic64_xchg(&luna_ds_arrival_ns, 0);
	if (!arrival && luna_gpon_irq) {
		if (from_irq)
			return;		/* its own interrupt is latched behind this one */
		if (!luna_ds_waited && !READ_ONCE(luna_gpon_irq_parked)) {	/* off: none will come */
			luna_ds_waited = true;
			return;
		}
	}
	if (!arrival) {
		luna_ds_unsignalled++;
		arrival = ktime_get_boottime_ns();
	}
	luna_ds_carry_ns = 0;
	luna_ds_waited = false;
	while (!(gpon_rd(GPON_GTC_DS_PLOAM_IND) & GPON_DS_PLM_BUF_EMPTY)) {
		u8 m[13];

		luna_ds_rx_ns = arrival + (u64)guard * GPON_FRAME_NS;
		if (guard++ == 16) {
			luna_ds_carry_ns = luna_ds_rx_ns;
			break;
		}
		/* The word-unpack is the core's (gpon_gtc_ploam.h, x86-proven); this shell
		 * contributes the accessor and the per-SoC offset. The DEQ below advances
		 * the queue even on a refusal: the queue discipline is this loop's. */
		luna_rx_burst_idx = (u8)(guard - 1);	/* 0 = the first this drain */
		if (gpon_gtc_ds_ploam_read(&gpon_io,
					   reg_make(GPON_GTC_DS_PLOAM_MSG), m))
			gpon_fsm_handle(m);
		gpon_ds_rx++;					/* DS-lock liveness */
		gpon_wr(GPON_GTC_DS_PLOAM_IND, GPON_DS_PLM_DEQ);	/* advance */
	}
	luna_ds_rx_ns = 0;
}

/* The line comes back after its drain; with nobody to drain, or past the tick's
 * budget, it stays off until the tick. */
static void luna_ds_ploam_work_fn(struct work_struct *work)
{
	bool live;

	spin_lock(&luna_fsm_lock);
	live = READ_ONCE(ploam_irq) && timer_pending(&gpon_fsm_timer);
	if (live)
		luna_ds_ploam_drain(true);
	if (live && ++luna_ds_irq_burst <= LUNA_GPON_IRQ_TICK_BUDGET) {
		enable_irq(luna_gpon_irq);
	} else {
		WRITE_ONCE(luna_gpon_irq_parked, true);
		luna_ds_parks++;
	}
	spin_unlock(&luna_fsm_lock);
}
static DECLARE_WORK(luna_ds_ploam_work, luna_ds_ploam_work_fn);

/* The drain runs in BH context, on this interrupt's exit: a PREEMPT_NONE kernel
 * left an interrupt thread 16 ms behind a kernel path (X100DG). The latch is
 * cleared before the event, so a PLOAM landing meanwhile raises it again; the
 * line is off until the drain, as a queued PLOAM keeps its event raised. */
static irqreturn_t luna_gpon_irq_handler(int irq, void *data)
{
	u32 events;

	if (!(gpon_rd(GPON_GTC_DS_PLOAM_IND) & GPON_DS_PLM_BUF_EMPTY))
		atomic64_cmpxchg(&luna_ds_arrival_ns, 0, ktime_get_boottime_ns());
	luna_ds_irqs++;
	sw_wr(SW_INTR_IMS, SW_INTR_GPON);
	events = gpon_rd(GPON_GTC_DS_INTR_DLT);		/* read-clear */
	if (!events)
		return IRQ_NONE;
	disable_irq_nosync(irq);
	queue_work(system_bh_highpri_wq, &luna_ds_ploam_work);
	return IRQ_HANDLED;
}

/* At the end of every tick, under luna_fsm_lock: a new budget, a parked line back on. */
static void luna_gpon_irq_unpark(void)
{
	luna_ds_irq_burst = 0;
	if (READ_ONCE(luna_gpon_irq_parked)) {
		WRITE_ONCE(luna_gpon_irq_parked, false);
		enable_irq(luna_gpon_irq);
	}
}

static void luna_gpon_irq_request(void)
{
	int ret;

	if (!luna_gpon_irq) {
		pr_info("luna-gpon: no GPON interrupt in the device tree: downstream PLOAM waits for the FSM tick\n");
		return;
	}
	ret = request_irq(luna_gpon_irq, luna_gpon_irq_handler, 0, "luna-gpon", NULL);
	if (ret) {
		pr_warn("luna-gpon: GPON interrupt %d refused (%d): downstream PLOAM waits for the FSM tick\n",
			luna_gpon_irq, ret);
		luna_gpon_irq = 0;
		return;
	}
	gpon_wr(GPON_INTR_MASK, GPON_INTR_GTC_DS);
	sw_wr(SW_INTR_IMS, SW_INTR_GPON);
	sw_field(SW_INTR_IMR, 10, 10, 1);
}

static void gpon_fsm_poll(struct timer_list *t)
{
	spin_lock(&luna_fsm_lock);
	gpon_fsm_ticks++;
	if (!luna_fsm_first_ms)
		luna_fsm_first_ms = luna_now_ms();
	spin_lock(&luna_pwd_lock);
	if (luna_pwd_dirty) {
		gpon_ploam_set_password(&luna_ploam, luna_pwd);
		luna_pwd_dirty = false;
	}
	spin_unlock(&luna_pwd_lock);
	{
		unsigned long now = jiffies;

		luna_poll_gap_ms = luna_poll_prev_jiffies ?
			jiffies_to_msecs(now - luna_poll_prev_jiffies) : 0;
		luna_poll_prev_jiffies = now;
	}
	luna_bwcap_poll();
	luna_lan_keep_open_poll();
	if (!READ_ONCE(luna_activation_ready))
		goto drain_downstream;
	/* The PERIODIC half of the FSM is the core's, as the downstream dispatch is. */
	gpon_ploam_tick(&luna_ploam);
	WRITE_ONCE(luna_health_los,
		   !!(gpon_rd(GPON_GTC_DS_LOS_CFG_STS) & GPON_OPTIC_LOS_SIG));
	gpon_led_los_set(READ_ONCE(luna_health_los));
	/* The serial was (re)provisioned after ranging began. Drop to O1 and re-offer
	 * the new Serial_Number. */
	gpon_apply_identity_change();
drain_downstream:
	luna_ds_ploam_drain(false);
	if (!READ_ONCE(luna_activation_ready))
		goto next_poll;
	/* Both provisioning follow-ups are one core poll: the WAN data GEM once the OLT has issued
	 * its ME268 GEM-CTP Create. */
	gpon_ploam_poll_provision(&luna_ploam, luna_now_ms());
	luna_omci_service();

	/* feed_rekick: per-tick self-terminating US-feed FIFO re-arm. The one-shot
	 * O5-entry re-arm is re-parked by later SerDes resets before the OLT's first
	 * grant, so pages stage in PON-IP SRAM but never build a DRAM descriptor and
	 * the framer emits nothing. Auto-stops once gemus_omcc advances. */
	if (feed_rekick && gpon_fsm_state == 5 && luna_ploam.omcc_installed) {
		u32 dsc = pi_rd(PI_PON_DSC_STS_US);

		if ((dsc & 0x1fffu) > 0 && ((dsc >> 16) & 0x1fffu) == 0 &&
		    gpon_rd(GEM_US_STAT(GPON_OMCC_FLOW)) == 0)
			gpon_us_feed_rearm_light();
	}

	/* us_intr_svc: ack the upstream GPON interrupt deltas the known-good unit
	 * services on every GTC_US event. The reads clear the sticky latch; if the
	 * fetch FSM was back-pressuring on it, the payload framer unstalls. */
	if (us_intr_svc && gpon_fsm_state == 5 && luna_ploam.omcc_installed) {
		u32 gtcus_dlt = gpon_rd(GPON_GTC_US_INTR_DLT);	/* read-to-clear GTC_US delta */
		u32 gemus_dlt = gpon_rd(GPON_GEM_US_INTR_DLT);	/* read-to-clear GEM_US delta */

		(void)gpon_rd(GPON_GTC_US_INTR_STS);			/* GTC_US_INTR_STS */
		(void)gpon_rd(GPON_GEM_US_INTR_STS);			/* GEM_US_INTR_STS */
		if (gtcus_dlt || gemus_dlt)
			gpon_us_intr_svc_cnt++;
	}

	/* O5 provisioning watchdog. */
	gpon_ploam_poll_watchdog(&luna_ploam, gpon_wan_rx_silent(),
				 luna_now_ms());
	if (!(luna_ploam.ticks % 100))
		gpon_ploam_poll_grants(&luna_ploam, gpon_bwm_acpt_since(&gpon_bwm_acpt_watch_last),
				       luna_now_ms());

	if (atomic_read(&pon_rerange_req)) {
		unsigned int s = atomic_xchg(&pon_rerange_req, 0);
		u8 was = gpon_fsm_state;

		if (gpon_ploam_rerange(&luna_ploam, s * 1000, luna_now_ms()))
			luna_log("pon_rerange: O%u left, O1 held %u s\n", was, s);
		else
			luna_log("pon_rerange: refused at O%u, nothing to leave\n", was);
	}

	/* Autonomous downstream-LOS recovery (fiber pull). */
	if (los_rerange_ticks && gpon_fsm_state >= 2) {
		bool optic_los = !!(gpon_rd(GPON_GTC_DS_LOS_CFG_STS) & GPON_OPTIC_LOS_SIG);
		/* A chip with no declared SDS_FIB_STATUS has no second witness, and an
		 * absent witness may not be manufactured into one. */
		bool sds_dark  = SDS_FIB_STATUS &&
				 !(sw_rd(SDS_FIB_STATUS) & SDS_FIB_SDS_SDET);

		/* Real DS-light loss = the GTC optical-LOS AND the SoC SerDes signal-detect both
		 * gone. */
		gpon_ploam_poll_los(&luna_ploam, optic_los, sds_dark,
				    luna_now_ms());
	}

	if (IS_ENABLED(CONFIG_GPON_PLOAM_DIAG) && o5_window_ticks &&
	    gpon_fsm_state == 5 && gpon_o5_entry_tick &&
	    gpon_fsm_ticks - gpon_o5_entry_tick < o5_window_ticks)
		luna_o5_window_sample();
	if (trace && gpon_fsm_state == 5 && (gpon_fsm_ticks % 150) == 0)
		/* rxsid/ustx/dirty were REMOVED from this fast O5 print: pi_rd in this
		 * context reproducibly HANGS the poll right after OMCC install (two boots
		 * identical). It is an indirect polled PON-IP access, unsafe here unlike
		 * sw_rd/gpon_rd; read those counters through /proc instead. */
		luna_log("O5 t=%u last=0x%02x onu=%u hwst=%u eqd=0x%08x | dsrx_omcc=%u pirx=%u omcirx=%d | ploam_cpu=%u gem_byte=%u gemus_omcc=%u idle16=%u idle8=%u\n",
			gpon_fsm_ticks, gpon_last_ds_type, luna_ploam.onu_id,
			gpon_rd(GPON_GTC_DS_ONU_ID_STATUS) & 0xf, gpon_rd(GPON_GTC_US_EQD),
			gpon_gem_ds_rx_cnt(GPON_OMCC_FLOW), sw_rd(OMCI_RX_PKT_CNT),
			gpon_omci_rx_cnt(),
			gpon_us_misc_cnt(2), gpon_us_misc_cnt(4),
			gpon_rd(GEM_US_STAT(GPON_OMCC_FLOW)), gpon_rd(TCONT_IDLE_STAT(16)),
			gpon_rd(TCONT_IDLE_STAT(GPON_DATA_TCONT)));
	/* US-OMCI egress stall localizer, SAFE reads only (no pi_rd, no cross-driver accessor --
	 * both were the suspected hang sources). */
	if (trace && gpon_fsm_state == 5 && (gpon_fsm_ticks % 150) == 0) {
		/* OLT-independent US-OMCI datapath self-test: inject synthetic OMCI frames
		 * through OUR TX path, so the rxsid read below reflects whether our
		 * steering reaches the US-NIC with no dependency on the OLT. ONE inject per
		 * tick: a burst parks the GMAC TX fetch engine. */
		rtl9602c_eth_omci_selftest();
		/* rxsid = RX_SID_GOOD_CNT_US[0..4]; group [4] is the OMCC SID. Non-zero
		 * means the US OMCI frame DOES reach the US-NIC classifier, so the stall
		 * is downstream at the queue/scheduler; zero with ustx=0 means it never
		 * reaches the US-NIC at all. pi_rd is safe in this context. */
		luna_log("USDIAG t=%u ustx=%u pirx=%u usdrop=%u uscrc=%u | rxsid=%u/%u/%u/%u/%u\n",
			gpon_fsm_ticks, sw_rd(OMCI_TX_PKT_CNT), sw_rd(OMCI_RX_PKT_CNT),
			sw_rd(OMCI_DROP_PKT_CNT), sw_rd(OMCI_CRC_ERROR_PKT_CNT),
			(u32)pi_rd(PI_RX_SID_GOOD_CNT_US),
			(u32)pi_rd(PI_RX_SID_GOOD_CNT_US + 1 * PI_SID_CNT_GROUP_STRIDE),
			(u32)pi_rd(PI_RX_SID_GOOD_CNT_US + 2 * PI_SID_CNT_GROUP_STRIDE),
			(u32)pi_rd(PI_RX_SID_GOOD_CNT_US + 3 * PI_SID_CNT_GROUP_STRIDE),
			(u32)pi_rd(PI_RX_SID_GOOD_CNT_US + 4 * PI_SID_CNT_GROUP_STRIDE));
	}
	/* DS-pipeline stage probe: A=de-encap, B=PBO high-queue, C=DS SRAM,
	 * D=PON-IP->NIC. The first zero along A->D is the stall stage. */
	if (gem_gate_open && gpon_fsm_state == 5 && (gpon_fsm_ticks % 100) == 0) {
		/* De-encap count per flow: localizes whether OMCI de-encaps ANYWHERE (a
		 * mapping issue) or nowhere (the OLT is not sending OMCI). */
		pr_emerg("DSPIPE deenc f64=%u f3=%u f2=%u f1=%u f0=%u | nonidle=%u idle=%u los=%u hec=%u | sram=%u q0=%u rxok=%u\n",
			 gpon_gem_flow_cnt(GPON_OMCC_FLOW, 0), gpon_gem_flow_cnt(3, 0),
			 gpon_gem_flow_cnt(2, 0), gpon_gem_flow_cnt(1, 0),
			 gpon_gem_flow_cnt(0, 0),
			 gpon_rd(GPON_GTC_DS_MISC_CNTR_GEM_NON_IDLE), gpon_rd(GPON_GTC_DS_MISC_CNTR_GEM_IDLE), gpon_rd(GPON_GTC_DS_MISC_CNTR_GEM_LOS),
			 gpon_rd(GPON_GTC_DS_MISC_CNTR_HEC_CORRECT),
			 pi_rd(PI_PON_DSC_USAGE_DS) & 0x1fff,
			 pi_rd(PI_PON_DS_PBO_PAGE_Q0) & 0x1fff,
			 pi_rd(PI_PKT_OK_CNT_DS) & 0xffff);
	}
	/* Periodic SerDes-TX re-sync while UN-RANGED. The upstream-burst serializer
	 * lock is non-deterministic, so re-pulse the TX-interface reset-B
	 * (WSDS_DIG_1D[16]) ~every 2 s to keep re-attempting a lock onto the framer
	 * burst data. TX-interface only, so the locked RX framer is undisturbed. */
	if (unranged_reseat && gpon_fsm_state >= 3 && luna_ploam.onu_id == 0xff &&
	    (gpon_fsm_ticks % 200) == 0) {
		gpon_cdr_reseat();
		gpon_sds_synced++;
	}
	/* While unregistered in O3, re-offer our Serial_Number_ONU ~twice a second
	 * (the OLT grants SN windows intermittently). */
	gpon_ploam_poll_sn_reoffer(&luna_ploam, luna_now_ms());
	/* Periodic O5 upstream-PLOAM keepalive. */
	gpon_ploam_poll_keepalive(&luna_ploam, luna_now_ms());
	gpon_ploam_poll_rei(&luna_ploam, luna_now_ms());

	/* Runtime DS-CDR-wedge recovery -- the stock link-state-check this driver was missing. */
	if (cdr_stuck_recover) {
		static int cdr_pending;
		u32 sts = gpon_rd(GPON_GTC_DS_INTR_STS);

		gpon_gtc_ds_sts_last = sts;
		if (cdr_pending) {
			sw_field(SDS_REG0, 1, 1, 1);		/* SP_SDS_EN_RX -> 1 */
			cdr_pending = 0;
			if (gpon_rd(GPON_GTC_DS_INTR_STS) != GTC_DS_CDR_STUCK)
				gpon_cdr_stuck_fixed++;
		} else if (sts == GTC_DS_CDR_STUCK) {
			if (gpon_cdr_stuck_tries < GPON_CDR_STUCK_MAX ||
			    (gpon_fsm_ticks % GPON_CDR_STUCK_SLOW_TICKS) == 0) {
				sw_field(SDS_REG0, 1, 1, 0);	/* SP_SDS_EN_RX -> 0 */
				cdr_pending = 1;
				gpon_cdr_stuck_tries++;
				gpon_cdr_stuck_count++;
				pr_warn_ratelimited("luna-gpon: DS CDR wedged (GTC_DS_STS=0x%08x); SP_SDS_EN_RX re-acquire #%u\n",
						    sts, gpon_cdr_stuck_count);
			}
		} else {
			gpon_cdr_stuck_tries = 0;	/* healthy -> fresh fast budget */
		}
	}

	/* Periodic DS multiframe/BWmap ESD-recover (stock gpon_esdRecover_expire, ~5 s). */
	if (gpon_esd_recover && gpon_fsm_state >= 3) {
		static unsigned long esd_last_j;
		static bool esd_init;
		static u32 esd_relocks;

		if (!esd_init) {
			esd_last_j = jiffies;
			esd_init = true;
		} else if (time_after(jiffies,
				      esd_last_j + msecs_to_jiffies(GPON_ESD_INTERVAL_MS))) {
			u32 sts = gpon_rd(GPON_GTC_DS_INTR_STS);

			esd_last_j = jiffies;
			if (!(sts & GTC_DS_STS_LOF)) {		/* framer byte-locked */
				u32 v = gpon_rd(GPON_GTC_DS_MISC_CNTR_LOM);
				u32 fail = ((v >> 16) & 0xffff) + (v & 0xffff);

				if (fail > GPON_ESD_THRESHOLD) {
					esd_relocks++;
					pr_warn_ratelimited("luna-gpon: ESD-recover: DS PLEND/LOM fail=%u byte-locked at O%u (BWmap mis-phased) -> RX-CDR re-lock #%u\n",
							    fail, gpon_fsm_state, esd_relocks);
					schedule_work(&gpon_cdr_reset_work);
				}
			}
		}
	}


next_poll:
	/* Re-armed under the lock (see the BH drain). The wheel fires an expiry one jiffy
	 * late, so `- 1` makes the tick the period every *_ticks constant counts in. */
	if (!READ_ONCE(luna_stopping))
		mod_timer(&gpon_fsm_timer, jiffies + GPON_FSM_TICK_JIFFIES - 1);
	if (luna_gpon_irq)
		luna_gpon_irq_unpark();
	spin_unlock(&luna_fsm_lock);
}

/* Stock's omitted LDO init step, byte-exact. */
static void __init rtl9602c_sc_ldo_init(void)
{
	u32 fdca, t130 = sw_rd(THERMAL_CTRL_0);

	if (!sc_ldo_init)
		return;
	sw_wr(SC_CMD, 0x0001fdcau);		/* SC read cmd: reg 0xfdca */
	udelay(1000);
	fdca = sw_rd(SC_DATA);
	pr_info("luna-gpon: sc_ldo_init BEFORE: 0xfdca=0x%08x THERMAL(0x130)=0x%08x (stock 0x130=0x00ec0005)\n",
		fdca, t130);
	sw_wr(SC_IND_WD, fdca & ~0xcu);		/* clear DRAM-LDO bits 2,3 (stock mask ~0xC) */
	udelay(1000);
	sw_wr(SC_CMD, 0x0003fdcau);		/* SC write commit */
	sw_wr(SC_CMD, 0x0001fdcau);		/* re-issue read (stock reads back for log) */
	udelay(1000);
	(void)sw_rd(SC_DATA);
	sw_wr(THERMAL_CTRL_0, sw_rd(THERMAL_CTRL_0) | 0x00800000u);			/* THERMAL: set bit23 */
	sw_wr(THERMAL_CTRL_0, (sw_rd(THERMAL_CTRL_0) & 0xff80ffffu) | 0x006c0000u);	/* preserve low-16 */
	sw_wr(THERMAL_CTRL_2_9602C, sw_rd(THERMAL_CTRL_2_9602C) | BIT(16));	/* the meter on, as stock */
	pr_info("luna-gpon: sc_ldo_init AFTER: 0x130=0x%08x\n", sw_rd(THERMAL_CTRL_0));
}

/* The laser's enable pins are SoC GPIOs on some boards, and the driver that NEEDS the laser owns
 * them. */
static struct gpio_desc *laser_tx_dis;	/* from DT; NULL = this board has none */
static struct gpio_desc *laser_tx_pwr;
/* Board pad routing: IO_GPIO_EN w0 w1, GPIO dir/data ABCD, dir/data EFGH. A board
 * that declares none keeps its bootloader's pads (the X100DG's I2C bus 1, 2026-10-01). */
static u32 board_gpio_pads[6];
static bool board_gpio_pads_set;
/* Cached operational state only: reading the full dump consumes PM counters. */
static int luna_health_show(struct seq_file *s, void *v)
{
	bool active;

	mutex_lock(&bosa_lock);
	active = luna_driver_ready && luna_activation_ready && !luna_stopping;
	seq_printf(s, "driver_ready: %u\nactivation_ready: %u\ninit_error: %d\n"
		   "onu_state: %u\nlos: %d\noptics_backend: %s\no5_lost: %u\n",
		   luna_driver_ready && !luna_stopping, active,
		   luna_optical_init_error, READ_ONCE(gpon_fsm_state),
		   active ? READ_ONCE(luna_health_los) : -1,
		   optics_self_managed ? "self-managed" : bosa_regs_live() ? "RTL8290B" :
		   bosa_gn_identified ? "GN25L95" : bosa_ux_identified ? "UX3320" : "unknown",
		   READ_ONCE(o5loss.losses));
	mutex_unlock(&bosa_lock);
	return 0;
}

void gpon_optical_work_fn(struct work_struct *w)
{
	static unsigned long optical_next;
	static u32 o5_seen;
	static int settle_left = -1;	/* polls left for the APC to settle; -1: not waiting */
	u32 o5 = READ_ONCE(gpon_o5_entry_tick);

	if (o5 != o5_seen) {
		o5_seen = o5;
		if (o5) {	/* the OLT reads ANI-G once in service: measure once the laser settled */
			optical_next = jiffies;
			apc_bias_prev = -1;
			settle_left = optical_poll && bosa_regs_live() ? 30 : -1;	/* only the RTL8290B reads its APC */
		}
	}
	mutex_lock(&bosa_lock);
	if (luna_driver_ready && !luna_stopping) {
		if (bosa_regs_live() && !laser_off && !skip_bosa) {
			if (bosa_laser_up && xchg(&luna_laser_restrobe_owed, 0))
				luna_laser_restrobe();
			if (bosa_laser_up)
				bosa_laser_maint();
			if (bosa_laser_up && laser_fsu_polls > 0)
				luna_laser_fsu_poll();
		}
		if (bosa_laser_up)
			luna_laser_ibim_poll(bosa_regs_live() && !laser_off && !skip_bosa &&
					     READ_ONCE(gpon_fsm_state) == 5);
		if (optical_poll && (bosa_regs_live() || bosa_cal_ready || optics_self_managed) &&
		    time_after_eq(jiffies, optical_next)) {
			if (settle_left > 0 && !luna_apc_settled()) {
				settle_left--;
				optical_next = jiffies + msecs_to_jiffies(1000);
			} else {
				if (!settle_left)
					luna_log("APC bias still moving after 30 s: ANI-G cached unsettled\n");
				settle_left = -1;
				if (gpon_optical_cache_poll())
					rtl9602c_eth_omci_set_optical(anig_rx_level, anig_tx_level);
				optical_next = jiffies + msecs_to_jiffies(60000);
			}
		}
		if (luna_selftest_owed()) {
			/* while the laser settles, the last settled reading answers */
			if (settle_left <= 0 && (!luna_optic_last_at ||
			    time_after(jiffies, luna_optic_last_at + msecs_to_jiffies(60000))))
				luna_optic_read_now();
			luna_selftest_hand_over(&luna_optic_last);
		}
	}
	mutex_unlock(&bosa_lock);
	if (!READ_ONCE(luna_stopping))
		schedule_delayed_work(&gpon_optical_work, msecs_to_jiffies(50));
}

/* An absent property is a board without that pin; any other error is fatal. */
static struct gpio_desc *__init luna_laser_gpio_get(struct device_node *np,
						    const char *con_id, int *err)
{
	struct gpio_desc *d;

	d = fwnode_gpiod_get_index(of_fwnode_handle(np), con_id, 0, GPIOD_ASIS, con_id);
	if (!IS_ERR(d))
		return d;
	if (PTR_ERR(d) != -ENOENT) {
		pr_err("luna-gpon: /pon-optics %s-gpios: %pe\n", con_id, d);
		*err = PTR_ERR(d);
	}
	return NULL;
}

static void luna_laser_gpio_put(void)
{
	gpiod_put(laser_tx_dis);
	gpiod_put(laser_tx_pwr);
	laser_tx_dis = laser_tx_pwr = NULL;
}

static int __init luna_laser_gpio_from_dt(void)
{
	struct device_node *np = of_find_node_by_path("/pon-optics");
	int err = 0;
	u32 v;

	if (!np)
		return 0;
	laser_tx_dis = luna_laser_gpio_get(np, "tx-disable", &err);
	laser_tx_pwr = luna_laser_gpio_get(np, "tx-power", &err);
	board_gpio_pads_set = !of_property_read_u32_array(np, "realtek,gpio-pads",
							   board_gpio_pads, 6);
	optics_self_managed = of_property_read_bool(np, "realtek,optics-self-managed");
	if (!of_property_read_u32(np, "realtek,i2c-bus", &v)) {
		if (v <= 1)
			bosa_i2c_bus = v;
		else
			pr_err("luna-gpon: /pon-optics realtek,i2c-bus=%u: this die has buses 0 and 1 -- keeping 0\n", v);
	}
	of_node_put(np);
	pr_info("luna-gpon: /pon-optics: tx-disable=%s tx-power=%s i2c-bus=%u gpio-pads=%s optics=%s\n",
		laser_tx_dis ? "gpio" : "none", laser_tx_pwr ? "gpio" : "none", bosa_i2c_bus,
		board_gpio_pads_set ? "declared" : "none (bootloader's kept)",
		optics_self_managed ? "self-managed" : "host-calibrated");
	if (err)
		luna_laser_gpio_put();
	return err;
}

/* The PHYSICAL level, whatever the DT polarity says; the GPIO driver sets the
 * level before the direction, so TX_DISABLE never glitches. Read back. */
static int luna_gpio_drive(struct gpio_desc *pin, bool high, const char *what)
{
	int ret;

	if (!pin)
		return 0; /* Boards without this GPIO keep their existing mechanism. */
	ret = gpiod_direction_output_raw(pin, high);
	if (!ret && (gpiod_get_raw_value(pin) != high || gpiod_get_direction(pin) != 0 /* output */))
		ret = -EIO;
	if (ret)
		pr_err("luna-gpon: %s GPIO level %u failed: %d\n", what, high, ret);
	return ret;
}

static void luna_resume_poll(void)
{
	if (luna_driver_ready && !luna_stopping && !timer_pending(&gpon_fsm_timer))
		mod_timer(&gpon_fsm_timer, jiffies + msecs_to_jiffies(50));
}

/* Process context under bosa_lock. Timer callbacks never acquire this mutex. */
static int luna_quiesce_locked(void)
{
	WRITE_ONCE(luna_activation_ready, false);
	if (luna_driver_ready) {
		luna_fsm_stop();
		cancel_work_sync(&gpon_cdr_reset_work);
	}
	WRITE_ONCE(luna_health_los, -1);
	gpon_wr_us_protected(GPON_GTC_US_CFG, GPON_US_CFG_BEN_POLAR);	/* disarmed, BEN kept inactive */
	gpon_wr(GPON_GTC_US_PLOAM_CFG, 0);
	gpon_wr(GPON_GTC_US_PLOAM_IND, 0);
	gpon_wr(GPON_GTC_US_WRITE_PROTECT, GPON_US_WP_UNLOCK);
	gpon_field(GPON_GTC_US_PROC_MODE, 0, 0, 0);
	gpon_wr(GPON_GTC_US_WRITE_PROTECT, GPON_US_WP_LOCK);
	pi_field(PI_PONIP_CTL_US, 0, 0, 0);
	return luna_gpio_drive(laser_tx_dis, true, "TX_DISABLE inhibit");
}

static int luna_activate_locked(bool identity_changed)
{
	struct gpon_range_request request = {
		.identity_defined = gpon_sn_is_set(gpon_sn_bytes),
		.identity_changed = identity_changed,
		.ranging_now = luna_activation_ready,
		.activation_wanted = !gpon_hold,
		.laser_wanted = !laser_off && !skip_bosa,
	};
	struct gpon_range_action action;
	u8 nomsg[12];
	int ret;

	gpon_range_plan(&request, &action);
	if (!action.program) {
		if (action.quiesce) {
			ret = luna_quiesce_locked();
			if (ret)
				return ret;
		}
		return action.result;
	}
	ret = luna_quiesce_locked();
	if (ret)
		goto fail;
	ret = luna_gpio_drive(laser_tx_pwr, false, "laser TX power");
	if (ret)
		goto fail;
	if (bosa_regs_live()) {
		/* Preserve the positive RTL8290B boot path. GN never arms its servo. */
		ret = bosa_laser_up ? 0 : -ENODEV;
	} else if (optics_self_managed) {
		ret = 0;	/* declared by the board: the module calibrates itself */
	} else {
		ret = luna_gn_calibrate_locked();
	}
	if (ret)
		goto fail;
	gpon_apply_identity_change();
	/* US remains disabled while the checked physical inhibit is released. The
	 * timer is stopped until the complete arming sequence has finished. */
	ret = luna_gpio_drive(laser_tx_dis, false, "TX_DISABLE release");
	if (ret)
		goto fail;
	WRITE_ONCE(luna_activation_ready, true);
	gpon_wr_us_protected(GPON_GTC_US_CFG,
		GPON_US_CFG_VAL | (force_laser ? BIT(15) : 0));
	gpon_wr(GPON_GTC_US_PLOAM_CFG,
		GPON_US_PLM_CRC_GEN_EN | GPON_US_PLM_ONUID_OVRD);
	gpon_wr(GPON_GTC_US_WRITE_PROTECT, GPON_US_WP_UNLOCK);
	gpon_field(GPON_GTC_US_PROC_MODE, 0, 0, 1);
	gpon_wr(GPON_GTC_US_WRITE_PROTECT, GPON_US_WP_LOCK);
	memset(nomsg, 0xaa, sizeof(nomsg));
	nomsg[0] = 0xff;
	nomsg[1] = 0x04;
	gpon_send_cpu_ploam(PLM_US_QUEUE_NOMSG, nomsg);
	if (datapath_rearm)
		gpon_us_feed_rearm();
	bosa_cal_error = 0;
	luna_optical_init_error = 0;
	return 0;
fail:
	/* Reached only after an optical operation, never an identity/hold refusal. */
	luna_optical_init_error = ret;
	bosa_cal_error = ret;
	/* A release failure can leave the pin at an uncertain level. Re-inhibit,
	 * preserving the original error and reporting an independent inhibit error. */
	if (luna_quiesce_locked())
		pr_err("luna-gpon: optical activation failed and TX inhibit readback failed\n");
	return ret;
}

static int __init rtl9602c_gpon_init(void)
{
	u32 ver, rst, test;
	const char *missing;
	unsigned int i;
	int ret;

	/* The op table is checked BEFORE any hardware is touched. */
	missing = gpon_ploam_ops_missing(&luna_ploam_ops);
	if (missing) {
		pr_err("luna-gpon: realtek-luna's struct gpon_ploam_ops leaves the MANDATORY op ->%s NULL -- refusing to probe (nothing has been touched)\n",
		       missing);
		return -EINVAL;
	}

	/* The BOARD decides, before any register is touched: its device tree
	 * must carry an enabled realtek,luna-gpon node. A board whose PON wiring
	 * is unproven disables it, and nothing here keys a laser on a shared PON. */
	{
		struct device_node *np = of_find_compatible_node(NULL, NULL,
								 "realtek,luna-gpon");
		bool declared = np != NULL;
		bool on = declared && of_device_is_available(np);

		if (on) {
			luna_pbo_regions_from_dt(np);
			luna_gpon_irq = irq_of_parse_and_map(np, 0);
		}
		/* the board may forbid the laser outright: receive only, nothing
		 * transmitted into a shared PON, whatever the command line says */
		if (on && of_property_read_bool(np, "realtek,laser-off")) {
			laser_off = true;
			pr_info("luna-gpon: this board's device tree forbids the laser (realtek,laser-off): receive only\n");
		}
		of_node_put(np);
		if (!on) {
			pr_info("luna-gpon: this board's device tree %s the GPON (realtek,luna-gpon) -- nothing touched\n",
				declared ? "disables" : "does not declare");
			return -ENODEV;
		}
	}

	gpon_base = ioremap(GPON_PHYS_BASE, GPON_REG_SIZE);
	if (!gpon_base) {
		pr_err("luna-gpon: ioremap 0x%08x failed\n", GPON_PHYS_BASE);
		return -ENOMEM;
	}
	swcore_base = ioremap(SWCORE_PHYS_BASE, SWCORE_REG_SIZE);
	if (!swcore_base) {
		pr_err("luna-gpon: ioremap 0x%08x failed\n", SWCORE_PHYS_BASE);
		iounmap(gpon_base);
		return -ENOMEM;
	}

	/* Detect the chip from the DT root compatible. */
	is_9607c = of_machine_is_compatible("realtek,rtl9607c");
	/* The THIRD chip. */
	is_9603cvd = of_machine_is_compatible("realtek,rtl9603cvd");

	/* Select this chip's SWCORE offsets BEFORE the first sw_rd/sw_wr of any
	 * chip-selected register (the BOSA I2C pad-mux below is the first). */
	swc = is_9607c ? &gpon_swc_9607c
	    : is_9603cvd ? &gpon_swc_9603cvd : &gpon_swc_9602c;
	gtune = is_9603cvd ? &luna_gtc_tune_9603cvd : &luna_gtc_tune_9602c;
	if (swc->classify_sid_num > LUNA_CLASSIFY_SID_MAX) {
		pr_err("luna-gpon: %s classifies %u SIDs, past LUNA_CLASSIFY_SID_MAX %u\n",
		       swc->chip, swc->classify_sid_num, LUNA_CLASSIFY_SID_MAX);
		ret = -EINVAL;
		goto fail_maps;
	}
	ret = luna_laser_gpio_from_dt();
	if (ret)
		goto fail_maps;
	luna_led_map_from_dt();
	ret = luna_gpio_drive(laser_tx_dis, true, "TX_DISABLE inhibit");
	if (ret)
		goto fail_maps;
	pr_info("luna-gpon: SWCORE map = %s (io_mode_en=0x%05x i2c_en_bus0=%u oem_en=%u gpio_en=0x%05x fib_status=0x%05x sds_reg0=0x%05x)\n",
		swc->chip, swc->io_mode_en, swc->io_i2c_en_bus0, swc->io_oem_en,
		swc->io_gpio_en, swc->sds_fib_status, swc->sds_reg0);

	/* IO_MODE_EN.OEM_EN routes the optical front-end pads -- TX_DISABLE, the optical TX
	 * signal-detect and the BOSA RX signal-detect -- to the GPON block. */
	if (!is_9607c && !is_9603cvd) {
		u32 before = sw_rd(SOC_IO_MODE_EN);

		sw_field(SOC_IO_MODE_EN, swc->io_oem_en, swc->io_oem_en, 1);
		pr_info("luna-gpon: OEM_EN (optical pads) bit%u: io_mode_en 0x%08x -> 0x%08x\n",
			swc->io_oem_en, before, sw_rd(SOC_IO_MODE_EN));
	}

	if (is_9607c) {
		u32 model = r960_phys_rd(LUNA_MODEL_NAME_INFO);
		int rev = luna_rtl9607c_rev(model);

		if (rev < 0)
			pr_err("luna-gpon: MODEL_NAME_INFO 0x%08x names no RTL9607C: SerDes table for rev C\n",
			       model);
		else
			rtl9607c_rev = rev;
		/* No skip_bosa: the optic varies per board (unit 2: GN25L95/UX3320), the GN
		 * probe at activation refuses any other part. */
		/* Enable the switch-internal SMI master so the PHY-10 proxy can reach
		 * the I2C-indirect hole (0xB0-0xD8) for the optical-module DDM read. */
		iowrite32(ioread32(swcore_base + SW_IO_MODE_EN_9607C) | SW_MDX_M_EN,
			  swcore_base + SW_IO_MODE_EN_9607C);
		(void)ioread32(swcore_base + SW_IO_MODE_EN_9607C);
		pr_info("luna-gpon: RTL9607C rev %c (MODEL_NAME_INFO 0x%08x), SMI proxy on\n",
			'A' + rtl9607c_rev - LUNA_REV_A, model);
	}

	/* Power up the PON packet-datapath IP domain (see SOC_IP_ENABLE_PHYS). */
	{
		void __iomem *ipen = ioremap(SOC_IP_ENABLE_PHYS, 4);

		if (ipen) {
			u32 mask = SOC_IP_EN_PON;

			/* The 9603CVD sets bit 25 unconditionally, not just the 9607C. */
			if (is_9607c || is_9603cvd)
				mask |= SOC_IP_EN_PONPBO;	/* PON-IP window / packet datapath */
			writel(readl(ipen) | mask, ipen);
			(void)readl(ipen);		/* post the write */
			iounmap(ipen);
		}
	}

	/* PON-IP datapath window — only reachable now the IP-enable bit is set. */
	ponip_base = ioremap(PONIP_PHYS_BASE, PONIP_REG_SIZE);
	if (!ponip_base) {
		pr_err("luna-gpon: ioremap 0x%08x failed\n", PONIP_PHYS_BASE);
		iounmap(swcore_base);
		iounmap(gpon_base);
		return -ENOMEM;
	}

	ver  = gpon_rd(GPON_VERSION) & GPON_VER_ID_MASK;
	rst  = gpon_rd(GPON_RESET);
	test = gpon_rd(GPON_TEST);

	pr_info("luna-gpon: MAC @0x%08x ver=0x%02x reset=0x%08x test=0x%08x\n",
		GPON_PHYS_BASE, ver, rst, test);

	/* Self-test the register window with the GPON_TEST scratch register, then
	 * restore the power-on value. */
	gpon_wr(GPON_TEST, 0xa5a5a5a5u);
	if (gpon_rd(GPON_TEST) == 0xa5a5a5a5u)
		pr_info("luna-gpon: register R/W OK (scratch verified)\n");
	else
		pr_warn("luna-gpon: scratch R/W failed — MAC may be gated\n");
	gpon_wr(GPON_TEST, GPON_TEST_SCRATCH);

	/* The GPIO pad routing is Board C's, and its register MOVED. */
	if (board_gpio_pads_set && SOC_IO_GPIO_EN) {
		sw_wr(SOC_IO_GPIO_EN, board_gpio_pads[0]);
		sw_wr(SOC_IO_GPIO_EN + 4, board_gpio_pads[1]);
		{
			void __iomem *gpio = ioremap(GPIO_PHYS_BASE, GPIO_REG_SIZE);

			if (gpio) {
				iowrite32(board_gpio_pads[2], gpio + GPIO_DIR_ABCD);
				iowrite32(board_gpio_pads[3], gpio + GPIO_DATA_ABCD);
				iowrite32(board_gpio_pads[4], gpio + GPIO_DIR_EFGH);
				iowrite32(board_gpio_pads[5], gpio + GPIO_DATA_EFGH);
				(void)ioread32(gpio + GPIO_DIR_ABCD);	/* post writes */
				iounmap(gpio);
			}
		}
		pr_info("luna-gpon: GPIO pads set (gpio_en0=0x%08x gpio_en1=0x%08x)\n",
			sw_rd(SOC_IO_GPIO_EN), sw_rd(SOC_IO_GPIO_EN + 4));
	} else if (is_9603cvd && gpio_pad_9603cvd) {
		/* The 9603CVD's OWN pad recipe, from its OWN board. */
		void __iomem *gpio = ioremap(GPIO_PHYS_BASE, GPIO_REG_SIZE);

		sw_wr(SOC_IO_GPIO_EN, 0x00008014u);	/* 0x3c on this chip */
		if (gpio) {
			iowrite32(0x00008014u, gpio + 0x08);
			iowrite32(0x0000c000u, gpio + 0x30);
			(void)ioread32(gpio + 0x08);	/* post the writes */
			iounmap(gpio);
		}
		pr_info("luna-gpon: GPIO optical-SD pad recipe APPLIED (%s, from its own stock in O5): io_gpio_en=0x%08x\n",
			swc->chip, sw_rd(SOC_IO_GPIO_EN));
	} else {
		pr_info("luna-gpon: GPIO optical-SD pad recipe skipped (%s: %s)\n",
			swc->chip,
			is_9603cvd ? "recipe exists but gpio_pad_9603cvd=0"
				   : "this board declares no realtek,gpio-pads");
	}

	/* The panel-LED block is Board C's and is gated off on the 9603CVD at both funnels
	 * (gpon_led_init + gpon_led_force). */
	if (!is_9607c)
		gpon_led_init();

	/* Bring up the PON SerDes so the MAC core gets its clock, then confirm the MAC completed
	 * reset. */
	{
		const char *via;
		int sret;

		/* The SECOND writer of the GPIO pad array: this function writes the 9602C's
		 * SC-indirect engine at 0x3c/0x40/0x44. */
		if (!is_9607c && !is_9603cvd)
			rtl9602c_sc_ldo_init();	/* 9602C SC-indirect LDO/thermal — different registers on 9603CVD/9607C */
		else if (is_9603cvd)
			pr_info("luna-gpon: sc_ldo_init skipped (%s: 0x3c/0x40/0x44 are IO_GPIO_EN here, not SC_IND_*)\n",
				swc->chip);
		/* CROSS-SUBSYSTEM ORDER (bosa_before_serdes): stage the external BOSA RX
		 * analog and settle BEFORE the SoC SerDes bring-up, matching stock, so the
		 * CMU locks against a settled front-end. The duplicate bosa_probe() and
		 * bosa_rx_enable() below are skipped when this runs. */
		if (bosa_before_serdes && !skip_bosa) {
			mutex_lock(&bosa_lock);
			bosa_probe();
			if (bosa_regs_live())
				bosa_rx_enable();
			mutex_unlock(&bosa_lock);
			if (bosa_settle_ms)
				mdelay(bosa_settle_ms);
			pr_info("luna-gpon: BOSA RX up + %ums settle BEFORE SerDes (stock order)\n",
				bosa_settle_ms);
		}
		/* Clean-room family lib. RTL9607C = c7 SerDes of the measured rev;
		 * RTL9602C = rev-A. Same ops for both (same SWCORE base; the lib never
		 * touches the 9607C I2C-indirect decode hole). */
		if (is_9607c)
			sret = luna_ponmac_mode_set(LUNA_CHIP_9607C, rtl9607c_rev,
						       LUNA_SUBTYPE_NONE,
						       &rtl9602c_r960_ops);
		else if (is_9603cvd)
			/* rev/subtype are ignored by this chip's path -- one SerDes
			 * variant for every rev (luna_ponmac.c:786). */
			sret = luna_ponmac_mode_set(LUNA_CHIP_9603CVD, LUNA_REV_A,
						       LUNA_SUBTYPE_NONE,
						       &rtl9602c_r960_ops);
		else
			sret = luna_ponmac_mode_set(LUNA_CHIP_9602C, LUNA_REV_A,
						       LUNA_SUBTYPE_NONE,
						       &rtl9602c_r960_ops);
		via = is_9607c ? "family-lib 9607C"
		    : is_9603cvd ? "family-lib 9603CVD" : "family-lib 9602C";
		/* Stability fallback if the 9602C analog is not ready: run the same recipe
		 * once more. Never on the 9603CVD/9607C, whose paths have no such retry. */
		if (sret && !is_9607c && !is_9603cvd) {
			pr_warn("luna-gpon: SerDes not ready (0x%08x) -> second bring-up\n",
				sw_rd(FIB_EXT_REG21));
			sret = luna_ponmac_mode_set(LUNA_CHIP_9602C, LUNA_REV_A,
						    LUNA_SUBTYPE_NONE, &rtl9602c_r960_ops);
			via = "family-lib 9602C, second run";
		}

		if (sret)
			pr_warn("luna-gpon: SerDes analog-ready not seen (%s, FIB_EXT_REG21=0x%08x)\n",
				via, sw_rd(FIB_EXT_REG21));
		else
			pr_info("luna-gpon: PON SerDes up (%s, analog ready)\n", via);
		/* Stock powers the laser driver as the LAST step of its PON-MAC
		 * mode set, i.e. right here, once the SerDes is up. */
		ret = luna_gpio_drive(laser_tx_pwr, false, "laser TX power");
		if (ret)
			goto fail_maps;

		/*
		 * RTL9607C signal-detect probe: does forcing FIB_REG16 FRC_SD/SEL_RX_SD make
		 * SDS_SDET assert? Splits SoC-side SD gating from no light at the RX pins.
		 */
		if (is_9607c) {
			const struct luna_ops *o = &rtl9602c_r960_ops;
			u32 s0 = o->rd(0x1b00028cu);
			u32 r0 = o->rd(0x1b040c40u);
			u32 s1, s2;

			o->wr(0x1b040c40u, r0 | (1u << 10));		/* FRC_SD */
			mdelay(5);
			s1 = o->rd(0x1b00028cu);
			o->wr(0x1b040c40u, r0 | (1u << 10) | (1u << 2));	/* + SEL_RX_SD */
			mdelay(5);
			s2 = o->rd(0x1b00028cu);
			o->wr(0x1b040c40u, r0);				/* restore */
			pr_info("luna-gpon: M3-SDprobe base_sts=0x%08x reg16=0x%08x | +frc_sd=0x%08x | +sel_rx_sd=0x%08x (SDS_SDET=bit17)\n",
				s0, r0, s1, s2);
			mutex_lock(&bosa_lock);
			ddm_probe_9607c();
			i2c_scan_9607c();
			mutex_unlock(&bosa_lock);
		}
	}

	/* Probe the external RTL8290B BOSA over I2C (read-only chip-ID check): the optical RX
	 * signal-detect comes from this chip, so this validates the I2C transport before the
	 * RX-enable writes. */
	mutex_lock(&bosa_lock);
	if (!bosa_before_serdes)		/* else already probed before the SerDes */
		bosa_probe();

	/* skip_bosa (warm boot): leave the externally-powered BOSA in whatever state it is in and
	 * run only the SoC side. */
	if (skip_bosa || !bosa_regs_live()) {
		pr_info("luna-gpon: RTL boot programming skipped; GN awaits per-unit calibration\n");
		goto skip_bosa_init;
	}

	/*
	 * Power on the BOSA optical receiver (clears its RX power-down), which is
	 * what makes the real optical signal-detect assert. Before the MAC reset.
	 */
	if (!bosa_before_serdes)		/* else already RX-enabled before the SerDes */
		bosa_rx_enable();

	/* Measure the MPD dark reference while the laser is still off, for the live
	 * TX-power DDM (bosa_tx_power_cdbm). Forces TX off ~200ms; must precede
	 * bosa_tx_enable and never run at O5. */
	if (!laser_off)
		bosa_vmpd_dark_calibrate();

	/* The transmitter starts when this unit's parameter block arrives
	 * (laser_param, after the PON TX clock runs): no unit's numbers before. */
	if (!laser_off)
		pr_info("luna-gpon: laser off until this unit's RTL8290B parameter block arrives (laser_param)\n");

skip_bosa_init:
	mutex_unlock(&bosa_lock);
	/* Configure the PON-IP packet datapath so the MAC has somewhere to land
	 * downstream frames before it is reset. */
	gpon_pbo_init();
	pr_info("luna-gpon: PON-IP datapath configured (ctl_us=0x%08x ctl_ds=0x%08x)\n",
		pi_rd(PI_PONIP_CTL_US), pi_rd(PI_PONIP_CTL_DS));

	/* With the SerDes clock present, soft-reset the GPON MAC so its RST_DONE
	 * handshake completes and the GTC banks come out of reset. */
	gpon_wr(GPON_RESET, GPON_SOFT_RST);
	gpon_wr(GPON_RESET, 0);
	if (gpon_wait_rst_done())
		pr_warn("luna-gpon: RST_DONE not seen (reset=0x%08x)\n",
			gpon_rd(GPON_RESET));
	else
		pr_info("luna-gpon: MAC reset done, ONU state O%u\n",
			gpon_rd(GPON_GTC_DS_ONU_ID_STATUS) & GPON_ONU_STATE_MASK);
	luna_ds_cam_scrubbed = !gpon_ds_cam_clear_all();
	if (!luna_ds_cam_scrubbed)
		pr_warn("luna-gpon: DS GEM-port CAM not cleared after the reset: the first Configure_Port-ID clears it\n");
	if (gpon_ds_mc_filter_clear())
		pr_warn("luna-gpon: the boot goes on with stale DS multicast filter entries: a group one matches never reaches the LAN\n");

	/* Optical loss-of-signal monitoring, inverted polarity. The downstream framer
	 * gates on OPTIC_LOS_SIG; until the input is enabled with the correct
	 * polarity that status reads "loss" even with real light, holding the FSM at
	 * O1. A working (O5) unit runs this register at 0x03. */
	gpon_field(GPON_GTC_DS_LOS_CFG_STS, 0, 0, 1);	/* OPTIC_LOS_EN = 1     */
	gpon_field(GPON_GTC_DS_LOS_CFG_STS, 1, 1, 1);	/* OPTIC_LOS_POLAR = 1  */
	pr_info("luna-gpon: optical-LOS monitor enabled (los_cfg=0x%08x)\n",
		gpon_rd(GPON_GTC_DS_LOS_CFG_STS));

	if (omci_meter_init(&luna_meter, &luna_meter_ops, NULL))
		pr_err("luna-gpon: the OMCI core refused the meter table, ME 280 is not applied\n");
	proc_create_single("gpon", 0444, NULL, gpon_proc_show);
	proc_create_single("gpon_vlan", 0444, NULL, gpon_vlan_proc_show);
	for (i = 0; i < OMCI_USER_TEXTS; i++)
		if (!proc_create_single_data(omci_user_texts[i].name, 0400, NULL, gpon_user_text_show,
					     (void *)&omci_user_texts[i]))
			pr_err("luna-gpon: /proc/%s could not be created\n", omci_user_texts[i].name);
	proc_create_single("gpon_log", 0444, NULL, luna_log_show);
	proc_create_single("gpon_timing", 0444, NULL, luna_timing_show);
	luna_mon_register();
	proc_create_single("bosadump", 0444, NULL, bosadump_proc_show);
	proc_create_single("pidump", 0444, NULL, pidump_proc_show);
	proc_create_single("swdump", 0444, NULL, swdump_proc_show);
#ifdef CONFIG_GPON_OLT_DIAG
	proc_create_single("oltcap", 0444, NULL, oltcap_proc_show);
	proc_create_single("gpon_prov", 0444, NULL, gpon_prov_proc_show);
	proc_create_single("gpon_unknown", 0444, NULL, gpon_unknown_proc_show);
	proc_create_single("ploam_unknown", 0444, NULL, ploam_unknown_proc_show);
	proc_create_single("ploamcap", 0444, NULL, ploamcap_proc_show);
#endif

	/* Upstream burst CONFIG + laser-enable timing. */
	/* Only the burst-enable polarity now (the rest waits for activation): with
	 * 0 here BEN idled ACTIVE until activation, and a board that cannot reach
	 * activation kept its laser on -- the V2801RGW jammed GPON2 in O1. */
	gpon_wr_us_protected(GPON_GTC_US_CFG, GPON_US_CFG_BEN_POLAR);
	pr_info("luna-gpon: US_CFG burst-enable polarity set at init: 0x%08x\n",
		gpon_rd(GPON_GTC_US_CFG));
	if (force_laser)
		pr_info("luna-gpon: force_laser=1 -> US_CFG.FS_LON set (CW diagnostic)\n");
	/* US GEM-header PTI vector (not write-protected). Reset is 0, so every US GEM
	 * frame would carry PTI=000 even on end-of-fragment, and some OLTs only
	 * accept OMCI with NON_END_FRAG=0 and END_FRAG=1. Stock's vector (0,1,0,1)
	 * is 0x00001010, with FS_GEM_IDLE[31]=0 keeping auto-idle. */
	gpon_wr(GPON_GEM_US_PTI_CFG, force_idle ? 0x80001010u : 0x00001010u);	/* FS_GEM_IDLE(bit31)=force_idle: bisection diag (stock=0) */
	gpon_wr_us_protected(GPON_GTC_US_LASER, gtune->us_laser);	/* per chip: 0x2028 / 0x1820 */

	/* The laser bias is loaded LOW for acquisition (see bosa_apc_calibrate): the DS-RX killer
	 * is the IDLE-emission LEVEL, i.e. */
	gpon_field(GPON_GTC_DS_ONU_ID_STATUS, 15, 8, 0xff);	/* DS ONU-ID = broadcast */
	gpon_field(GPON_GTC_US_ONU_ID, 15, 8, 0xff);		/* US ONU-ID = broadcast */
	/* DS_CFG's FEC detection threshold, asserted deliberately (2026-09-08): the
	 * bootloader left this board at FEC_DET_THRSH=1 while its own stock rests at
	 * 0, and the vendor sets it from configuration in its init path. Not a BWmap
	 * acceptance gate -- all four of those already matched. */
	gpon_field(0x1014, 3, 1, 0);				/* DS_CFG FEC_DET_THRSH = 0 (stock) */
	gpon_field(0x1014, 11, 11, 0);				/* DS_CFG BWM_NO_FLT = 0 (stock). The
								 * bring-up =1 "accept all grants" left bwm_acpt=0
								 * against stock's 130k+, i.e. it broke the BWMAP
								 * parser rather than relaxing it. */
	gpon_wr(GPON_GTC_US_PLOAM_CFG, 0);
	gpon_wr(GPON_GTC_US_WRITE_PROTECT, GPON_US_WP_UNLOCK);
	gpon_field(GPON_GTC_US_PROC_MODE, 0, 0, 0);
	gpon_wr(GPON_GTC_US_WRITE_PROTECT, GPON_US_WP_LOCK);
	gpon_field(GPON_GTC_DS_PLOAM_CFG, 9, 9, 1);		/* DS PLOAM BC_ACCEPT */
	gpon_field(GPON_GTC_DS_PLOAM_CFG, 8, 8, 1);		/* DS PLOAM ONUID_FILTER ON:
		* every Assign_ONU-ID this OLT sends is BROADCAST, so BC_ACC_EN already
		* delivers it. What the filter buys is real -- this bench puts two ONUs on
		* one splitter, and with it off we also accepted the other unit's PLOAMs.
		* Stock reads GPON_GTC_DS_PLOAM_CFG = 0x70b with the bit SET. */
	/* (6) DS_INTR_MASK = 0x070f, the O5 operating value: LOS/LOF/FEC/LOM (b0-3)
	 * plus SN_REQ(b8) / RNG_REQ(b9) / PLM_BUF(b10), which gate the GTC's
	 * upstream serial-number, ranging and PLOAM-buffer event handling. The MAC
	 * reset clears the register, so it must be re-set here. */
	gpon_wr(GPON_GTC_DS_INTR_MASK, 0x070f);

	/* Upstream burst TIMING. */
	gpon_wr_us_protected(GPON_GTC_US_MIN_DELAY, 0x9132);
	/* An __init caller of the equalization-delay computation, through the core's
	 * gpon_ploam_set_eqd(). Do NOT satisfy it by copying the arithmetic back in
	 * here -- that fork is what killed gpon_proto.c. */
	gpon_set_eqd(0);			/* pre-ranging EqD = 290*128 = 0x9100 */

	/* O5 grant-burst optical config -- the "Laser out"/LOAi wall (2026-06-13). */
	gpon_wr_us_protected(0x5188, gtune->us_optic_sd_th);	/* US_OPTIC_SD_TH: per chip (9602C live 0x00504bfa, 9603CVD live 0x00a07fff) */
	gpon_field(0x526c, 0, 0, 1);			/* US_PWR_SAV_MODE.PWR_SAV_MODE = 1 (live stock = 1) */
	if (gtune->us_pwr_sav_dg_tx_opt)
		gpon_field(0x526c, 16, 16, 1);		/* DG_TX_OPT: 9603CVD live 0x00010001 */
	gpon_wr(GPON_GEM_US_PWR_SAV_CFG, (0x10u << 16) | 0x100u);	/* GEM_US_PWR_SAV_CFG = 0x00100100 (live stock) */
	gpon_wr(GPON_GEM_US_EOB_MERGE, 0x00000028u);			/* GEM_US_EOB_MERGE = 0x28 (live stock; mine omitted) */

	/* Default upstream burst overhead (G.984.3): 0xAA preamble run plus the standard
	 * 0xAB,0x59,0x83 delimiter. */
	gpon_apply_boh(false);

	/* US-FEED RE-ARM (stock dataPath_reset arm order): pbo_init ran early and the
	 * MAC/GTC bring-up above parked the US-feed FSM. Re-arm it now, the last
	 * datapath step before the FSM ranges. */
	if (datapath_rearm)
		gpon_us_feed_rearm();

	/* The SDS upstream-TX serializer registers are deliberately NOT forced here. */
	gpon_parse_sn(onu_sn);

	/* Bring the core's FSM object up alongside ours */
	luna_ploam_cfg_live = luna_ploam_cfg;
	luna_ploam_cfg_live.hold = gpon_hold;
	luna_ploam_cfg_live.cdr_reseat_on_reactivate = cdr_reseat_on_reactivate;
	luna_ploam_cfg_live.o5_rearm_burst_gate = o5_rearm_burst_gate;
	luna_ploam_cfg_live.o3_feed_reset = o3_feed_reset;
	luna_ploam_cfg_live.data_gem_en = data_gem_en;
	luna_ploam_cfg_live.omcc_alt_bind = omcc_alt_bind;
	/* The OMCC Alloc-ID override: the native FSM reads gpon_omcc_alloc directly,
	 * so the core must get the same value or the two FSMs bind the OMCC T-CONT
	 * to different allocs under one module parameter. */
	luna_ploam_cfg_live.omcc_alloc_override = gpon_omcc_alloc;
	/* The three tick tunables. */
	luna_ploam_cfg_live.trace = trace;
	luna_ploam_cfg_live.los_rerange_ticks = los_rerange_ticks;
	luna_ploam_cfg_live.o4_ranging_timeout_ticks = o4_ranging_timeout_ticks;
	luna_ploam_cfg_live.o5_provision_watchdog_ticks = o5_provision_watchdog_ticks;
	luna_ploam_cfg_live.o5_ungranted_ticks = o5_ungranted_ticks;
	luna_ploam_cfg_live.o5_ploam_keepalive_ticks = o5_ploam_keepalive_ticks;
	/* The fourth, the same omission again: the core read early_dwell_report_ticks
	 * and nothing gave it a value, so the O1 diagnostic was compiled in and MUTE.
	 * ONU-test-case/dead_knob_guard.py catches this shape. */
	luna_ploam_cfg_live.early_dwell_report_ticks = early_dwell_report_ticks;
	/* The core hands back the name of any mandatory op still missing and REFUSES a
	 * half-wired table (GPON_MUST_CHECK). The check at the top of this function
	 * has already proved it complete, so this makes a FUTURE divergence a
	 * refusal instead of a warning. */
	missing = gpon_ploam_init(&luna_ploam, &luna_ploam_ops,
				  &luna_ploam_cfg_live, NULL, gpon_sn_bytes);
	if (missing) {
		pr_err("luna-gpon: gpon_ploam_init refused: mandatory op ->%s is NULL\n",
		       missing);
		return -EINVAL;
	}
	spin_lock_bh(&luna_pwd_lock);
	if (gpon_ploam_password_parse(onu_password, luna_pwd))
		pr_warn("luna-gpon: onu_password '%s' is not a G.984.3 password; sending an empty one\n",
			onu_password);
	gpon_ploam_set_password(&luna_ploam, luna_pwd);
	luna_pwd_dirty = false;
	spin_unlock_bh(&luna_pwd_lock);
	if (gpon_sn_is_set(gpon_sn_bytes))
		pr_info("luna-gpon: PLOAM FSM start, SN '%s' = %*phN\n",
			onu_sn, 8, gpon_sn_bytes);
	else
		pr_info("luna-gpon: PLOAM FSM start with NO serial provisioned -- parked at O1 until onu_sn is written\n");
	INIT_WORK(&gpon_cdr_reset_work, gpon_cdr_reset_worker);
	INIT_DELAYED_WORK(&gpon_optical_work, gpon_optical_work_fn);

	timer_setup(&gpon_fsm_timer, gpon_fsm_poll, 0);
	mutex_lock(&bosa_lock);
	luna_driver_ready = true;
	bosa_cal_error = luna_activate_locked(false);
	if (bosa_cal_error)
		pr_info("luna-gpon: upstream inhibited, activation pending: %d\n", bosa_cal_error);
	luna_resume_poll();
	mutex_unlock(&bosa_lock);
	luna_gpon_irq_request();
	luna_health_proc = proc_create_single("gpon_health", 0444, NULL, luna_health_show);
	if (!luna_health_proc)
		pr_warn("luna-gpon: cannot expose cached health status\n");
	schedule_delayed_work(&gpon_optical_work, msecs_to_jiffies(50));
	return 0;
fail_maps:
	luna_laser_gpio_put();
	if (ponip_base) {
		iounmap(ponip_base);
		ponip_base = NULL;
	}
	iounmap(swcore_base);
	swcore_base = NULL;
	iounmap(gpon_base);
	gpon_base = NULL;
	return ret;
}

static void __exit rtl9602c_gpon_exit(void)
{
	unsigned int i;

	/* Before any unmap: a class device outliving its register window is a
	 * write through a stale ioremap the moment someone echoes to it. */
	gpon_led_sysfs_exit();
	mutex_lock(&bosa_lock);
	luna_stopping = true;
	if (luna_quiesce_locked())
		pr_err("luna-gpon: TX inhibit failed during unload\n");
	luna_driver_ready = false;
	/* Close the UNI enqueue gate before anything is cancelled, so a
	 * producer that is already running cannot re-arm behind the cancel. */
	luna_uni_apply_close();
	mutex_unlock(&bosa_lock);
	luna_fsm_stop();
	cancel_work_sync(&gpon_cdr_reset_work);	/* it masks the line, so before free_irq */
	if (luna_gpon_irq) {
		sw_field(SW_INTR_IMR, 10, 10, 0);
		free_irq(luna_gpon_irq, NULL);
		cancel_work_sync(&luna_ds_ploam_work);
	}
	cancel_work_sync(&luna_omci_work);	/* no enqueue since luna_activation_ready fell */
	cancel_delayed_work_sync(&gpon_optical_work);
	/* OUTSIDE bosa_lock, and after the producers: the worker holds that
	 * mutex for its whole apply, so cancelling under it would deadlock. */
	cancel_delayed_work_sync(&luna_uni_apply_work);
	cancel_delayed_work_sync(&o5loss_work);
	proc_remove(luna_health_proc);
	luna_health_proc = NULL;
	remove_proc_entry("gpon_vlan", NULL);
	for (i = 0; i < OMCI_USER_TEXTS; i++)
		remove_proc_entry(omci_user_texts[i].name, NULL);
	remove_proc_entry("gpon", NULL);
	remove_proc_entry("gpon_log", NULL);
	remove_proc_entry("gpon_timing", NULL);
	luna_mon_unregister();
	remove_proc_entry("bosadump", NULL);
	remove_proc_entry("pidump", NULL);
	remove_proc_entry("swdump", NULL);
#ifdef CONFIG_GPON_OLT_DIAG
	remove_proc_entry("oltcap", NULL);
	remove_proc_entry("gpon_prov", NULL);
	remove_proc_entry("gpon_unknown", NULL);
	remove_proc_entry("ploam_unknown", NULL);
	remove_proc_entry("ploamcap", NULL);
#endif
	if (ponip_base)
		iounmap(ponip_base);
	if (swcore_base)
		iounmap(swcore_base);
	if (gpon_base)
		iounmap(gpon_base);
	luna_laser_gpio_put();
}

module_init(rtl9602c_gpon_init);
module_exit(rtl9602c_gpon_exit);

MODULE_DESCRIPTION("Realtek RTL9602C GPON MAC foundation driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE("rtkbosa_k.bin");
