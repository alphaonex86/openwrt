// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: FAMILY -- the optical front end: the RTL8290B BOSA and the SFF-8472 module, probed, calibrated and read for DDM. */

#include "luna_gpon_priv.h"

/* RTL8290B BOSA state captured at probe for /proc display (-1 = not read). */
static bool bosa_not_8290b;		/* set by bosa_probe() on a positive mismatch */
/* from DT: the optical module runs its own laser driver and APC, so arming
 * needs no host calibration (neither RTL8290B nor GN25L95) */
bool optics_self_managed;
int bosa_id_num __ro_after_init = -1;
int bosa_id_vid __ro_after_init = -1;
int bosa_w41 __ro_after_init = -1;
int bosa_ctrl2 __ro_after_init = -1;
int bosa_status2 __ro_after_init = -1;

/* Does this board HAVE an RTL8290B register interface to read? */
bool bosa_regs_live(void)
{
	return IS_ENABLED(CONFIG_GPON_OPTIC_RTL8290B) && bosa_id_num == 0x8290 && !bosa_not_8290b;
}

/* Does the module answer the standard SFF-8472 A2h monitor instead (V2801RGW)? */
static bool bosa_reads_a2h(void)
{
	return bosa_gn_identified || bosa_ux_identified || bosa_not_8290b || optics_self_managed;
}

/* Read one 8-bit register from an I2C slave via the SoC hardware I2C master on bus 0. */
#define I2C_XACT_SETTLE_US	600u
/* ⚠ THE NACK IS LATCHED ACROSS THE WHOLE TRANSACTION, not read off the last sample -- because the
 * VENDOR'S OWN routine latches it, and that is the only thing established here. */
static int i2c_wait_done(u32 ind_cmd, u32 *cmd_out)
{
	bool nacked = false;
	int i;

	/* sleep through the transfer: a 50 kHz read is ~0.8 ms, and spinning it
	 * cost ~3% CPU on the 50 ms laser-maintenance loop */
	usleep_range(I2C_XACT_SETTLE_US, I2C_XACT_SETTLE_US + 100);
	for (i = 0; i < I2C_BUSY_POLL_MAX; i++) {
		u32 cmd = sw_rd(ind_cmd);

		if (cmd_out)
			*cmd_out = cmd;
		nacked |= !!(cmd & I2C_CMD_NACK);
		if (!(cmd & (I2C_CMD_EN | I2C_CMD_BUSY)))
			return nacked ? -EIO : 0;
		udelay(10);
	}
	return -ETIMEDOUT;
}

int bosa_i2c_read8(u8 slave, u8 reg)
{
	u32 cfg, pad_off = SOC_IO_MODE_EN;	/* per-chip: gpon_swc_map */
	u32 bus_off = bosa_i2c_bus * I2C_BUS_STRIDE;
	u32 i2c_pad = IO_I2C_EN_BUS0 + bosa_i2c_bus;
	u32 cfg_off = I2C_CONFIG0 + bus_off;
	u32 ind_adr = I2C_IND_ADR + bus_off;
	u32 ind_cmd = I2C_IND_CMD + bus_off;
	u32 ind_rd  = I2C_IND_RD + bus_off;
	int ret;

	lockdep_assert_held(&bosa_lock);

	/* Route I2C bus 0 to its pads. I2C_EN is a 2-bit field (one bit per bus)
	 * whose position MOVES: [14:13] on the 9602C/9607C, [12:11] on the
	 * 9603CVD. Writing bit 13 on a 9603CVD hits SLIC_ISI_EN, not I2C. */
	sw_field(pad_off, i2c_pad, i2c_pad, 1);

	/* CONFIG: slave addr, 8-bit reg-addr + 8-bit data, the existing divider. Preserve the
	 * electrical bits (open-drain / mode / delays) already programmed. */
	cfg = sw_rd(cfg_off);
	cfg &= ~((((1u << 7) - 1) << I2C_CFG_DEV_ID_LSB) |
		 (0x3u << I2C_CFG_AW_LSB) | (0x3u << I2C_CFG_DW_LSB) |
		 (0x3ffu << I2C_CFG_CLKDIV_LSB));
	cfg |= ((u32)(slave & 0x7f) << I2C_CFG_DEV_ID_LSB) |
	       (I2C_CLKDIV_50K << I2C_CFG_CLKDIV_LSB);
	sw_wr(cfg_off, cfg);

	sw_wr(ind_adr, reg);
	sw_wr(ind_cmd, I2C_CMD_EN);			/* RW_EN=0 -> read */

	ret = i2c_wait_done(ind_cmd, NULL);
	if (!ret)
		ret = (int)(sw_rd(ind_rd) & 0xff);

	/* Reconnect the shared optical-SD pad so optic_los stays live (see
	 * bosa_i2c_restore_pad). */
	if (bosa_i2c_restore_pad)
		sw_field(pad_off, i2c_pad, i2c_pad, 0);
	return ret;
}

/* RTL9607C optical-module probe (M3 diagnostic): read the SFF-8472 module over I2C (through the SMI
 * proxy) to answer "is downstream light reaching the module?". */
void ddm_probe_9607c(void)
{
	u32 direct, proxy;
	int v0, v1, i, lane;
	u16 rxpwr;
	char vendor[17];

	/* SerDes-lane scan: SDS_FIB_STATUS is a 3-lane array (0x28c, stride 0x20).
	 * Look for signal-detect on ANY lane in case the optical RX is not lane 0. */
	for (lane = 0; lane < 3; lane++) {
		u32 fs = ioread32(swcore_base + 0x28cu + lane * 0x20u);

		pr_info("luna-gpon: SCAN sds_lane%d fib_sts=0x%08x sdet=%u link_ok=%u fib100=%u\n",
			lane, fs, !!(fs & BIT(17)), !!(fs & BIT(4)), !!(fs & BIT(2)));
	}

	direct = ioread32(swcore_base + SDS_CFG);	/* SDS_CFG: directly mapped */
	proxy  = sw_proxy_rd(SDS_CFG);
	pr_info("luna-gpon: DDM proxy self-test SDS_CFG direct=0x%x proxy=0x%x %s\n",
		direct, proxy, direct == proxy ? "OK" : "PROXY-BROKEN");

	{
		int raw[16];

		for (i = 0; i < 16; i++)
			raw[i] = bosa_i2c_read8(0x50, 20 + i);
		bosa_sff_text(vendor, raw, 16);	/* sanitize: luna_gpon_logic.c */
	}
	pr_info("luna-gpon: DDM A0(0x50) vendor='%s'\n", vendor);

	v0 = bosa_i2c_read8(0x51, 104);
	v1 = bosa_i2c_read8(0x51, 105);
	if (v0 < 0 || v1 < 0) {
		pr_info("luna-gpon: DDM A2(0x51) rx_power read failed (v0=%d v1=%d) — module/i2c not responding\n",
			v0, v1);
		return;
	}
	rxpwr = ((u16)v0 << 8) | (u16)v1;
	pr_info("luna-gpon: DDM A2 rx_power raw=0x%04x = %u.%u uW (light %s)\n",
		rxpwr, rxpwr / 10, rxpwr % 10, rxpwr ? "PRESENT" : "ABSENT");
}

/* Read one byte from (bus, slave, reg); *cmd_out = raw I2C_IND_CMD (NACK bit3). */
static int i2c_rd_bus(int bus, u8 slave, u8 reg, u32 *cmd_out)
{
	/* Per-bus stride off the chip's OWN indirect block. */
	u32 cfg_off = I2C_CONFIG0 + bus * I2C_BUS_STRIDE;
	u32 ind_adr = I2C_IND_ADR + bus * I2C_BUS_STRIDE;
	u32 ind_cmd = I2C_IND_CMD + bus * I2C_BUS_STRIDE;
	u32 ind_rd  = I2C_IND_RD  + bus * I2C_BUS_STRIDE;
	int ret;
	u32 cfg, cmd = 0;

	sw_field(SOC_IO_MODE_EN, IO_I2C_EN_BUS0 + bus, IO_I2C_EN_BUS0 + bus, 1);
	cfg = sw_rd(cfg_off);
	cfg &= ~((((1u << 7) - 1) << I2C_CFG_DEV_ID_LSB) |
		 (0x3u << I2C_CFG_AW_LSB) | (0x3u << I2C_CFG_DW_LSB) |
		 (0x3ffu << I2C_CFG_CLKDIV_LSB));
	cfg |= ((u32)(slave & 0x7f) << I2C_CFG_DEV_ID_LSB) |
	       (I2C_CLKDIV_50K << I2C_CFG_CLKDIV_LSB);
	sw_wr(cfg_off, cfg);
	sw_wr(ind_adr, reg);
	sw_wr(ind_cmd, I2C_CMD_EN);				/* read */
	ret = i2c_wait_done(ind_cmd, &cmd);
	if (!ret)
		ret = (int)(sw_rd(ind_rd) & 0xff);
	if (cmd_out)
		*cmd_out = cmd;
	return ret;
}

/* Scan both i2c buses for the common optical-module slaves. */
void i2c_scan_9607c(void)
{
	/* 0x50 and 0x51 are the SFF-8472 standard addresses: page 0 / slave 0x50 is the A0
	 * identification page and page 1 / slave 0x51 the A2 diagnostics page. */
	static const u8 slaves[] = {
		0x50,	/* SFF-8472 A0 identification page */
		0x51,	/* SFF-8472 A2 diagnostics page (DDM) */
		0x54,	/* vendor page -- the analog/APC "W" registers on Board C */
	};
	int bus;
	unsigned int k;

	/* WAS `k < 3`, a hand-written bound beside a three-entry array. It could
	 * only ever drift one way: add a slave and the scan silently keeps probing
	 * three. ARRAY_SIZE cannot. (k is unsigned because ARRAY_SIZE is size_t.) */
	for (bus = 0; bus < 2; bus++)
		for (k = 0; k < ARRAY_SIZE(slaves); k++) {
			u32 cmd = 0;
			int b = i2c_rd_bus(bus, slaves[k], 0, &cmd);

			pr_info("luna-gpon: SCAN i2c bus%d slave0x%02x reg0=%d cmd=0x%08x %s\n",
				bus, slaves[k], b, cmd,
				(cmd & I2C_CMD_NACK) ? "NACK(no-dev)" :
				(cmd & I2C_CMD_BUSY) ? "BUSY(timeout)" : "ACK");
		}
}

/* Probe the external RTL8290B "Europa" BOSA over I2C by reading its chip ID (NUM=0x8290,
 * VID=0x0001). */
int bosa_read_reg(u16 reg)
{
	return bosa_i2c_read8(bosa_slave_for(reg), reg & 0xff);
}

/* Read a big-endian 16-bit value from two consecutive BOSA registers. */
static int bosa_read16(u16 reg_hi)
{
	int h = bosa_read_reg(reg_hi);
	int l = bosa_read_reg(reg_hi + 1);

	if (h < 0 || l < 0)
		return -1;
	return ((h & 0xff) << 8) | (l & 0xff);
}

/* Median of three optical samples, taken under the caller's group mutex.
 * Returns -1 only if every sample failed. */
int bosa_read16_median(u16 reg_hi)
{
	u32 v[3];
	unsigned int n = 0;
	int i;

	for (i = 0; i < 3; i++) {
		int r = bosa_read16(reg_hi);

		if (r >= 0)
			v[n++] = (u32)r;
	}
	if (n == 0)
		return -1;
	/* selection rule (sort + upper median): luna_gpon_logic.c */
	return (int)bosa_median_u32(v, n);
}

/* ANI-G (ME 263) live optical levels */
s16 anig_rx_level = (s16)0xeedc;		/* #10 Optical signal level (DS RX) */
s16 anig_tx_level = (s16)0x04d7;		/* #14 Transmit optical level (TX)  */

/* The module's own SFF-8472 A2h monitor, decoded. -> enum gpon_ddm_status */
static int bosa_a2h_read(struct gpon_ddm_a2h *d)
{
	u8 raw[GPON_DDM_A2H_LEN];
	int i, err = 0;

	for (i = 0; i < GPON_DDM_A2H_LEN; i++) {
		int b = bosa_i2c_read8(0x51, GPON_DDM_A2H_BASE + i);

		err |= b < 0;
		raw[i] = b < 0 ? 0 : b & 0xff;
	}
	return gpon_ddm_a2h_decode(raw, err, d);
}

static void bosa_seq_uw10(struct seq_file *s, u16 uw10)
{
	if (uw10)
		seq_printf(s, "%d", gpon_ddm_uw10_to_cdbm(uw10));
	else
		seq_puts(s, "-inf");
}

/* A module without RTL8290B registers is read the standard way, in the Cortina
 * shell's /proc format: every level beside the raw block it came from. */
void bosa_a2h_show(struct seq_file *s)
{
	struct gpon_ddm_a2h d;
	unsigned int i;

	if (bosa_a2h_read(&d) != GPON_DDM_OK) {
		seq_printf(s, "optic_ddm      = %s\n", gpon_ddm_status_str(d.status));
		return;
	}
	seq_printf(s, "optic_ddm      = live (SFF-8472 A2h 0x%02x-0x%02x)\n",
		   GPON_DDM_A2H_BASE, GPON_DDM_A2H_BASE + GPON_DDM_A2H_LEN - 1);
	seq_printf(s, "optic_rx_raw: 0x%04x optic_rx_cdbm: ", d.rx_pwr);
	bosa_seq_uw10(s, d.rx_pwr);
	seq_printf(s, " optic_tx_raw: 0x%04x\n", d.tx_pwr);
	seq_printf(s, "optic_env:   temp_dc=%d bias_ua=%u tx_cdbm=",
		   gpon_ddm_temp_dc(d.temp), gpon_ddm_bias_ua(d.bias));
	bosa_seq_uw10(s, d.tx_pwr);
	seq_printf(s, " vcc_mv=%u\n", gpon_ddm_vcc_mv(d.vcc));
	seq_printf(s, "optic_ddm_raw: %02x..%02x =",
		   GPON_DDM_A2H_BASE, GPON_DDM_A2H_BASE + GPON_DDM_A2H_LEN - 1);
	for (i = 0; i < GPON_DDM_A2H_LEN; i++)
		seq_printf(s, " %02x", d.raw[i]);
	seq_putc(s, '\n');
}

/* One process worker owns the 50 ms RTL servo and the separate 60 s DDM. */
struct delayed_work gpon_optical_work;

/* Write one 8-bit register to an I2C slave via the SoC HW I2C master (bus 0). */
static int bosa_i2c_write_raw(u8 slave, u8 reg, u8 val)
{
	u32 cfg, bus_off = bosa_i2c_bus * I2C_BUS_STRIDE;
	int ret;


	lockdep_assert_held(&bosa_lock);

	sw_field(SOC_IO_MODE_EN, IO_I2C_EN_BUS0 + bosa_i2c_bus, IO_I2C_EN_BUS0 + bosa_i2c_bus, 1);

	cfg = sw_rd(I2C_CONFIG0 + bus_off);
	cfg &= ~((((1u << 7) - 1) << I2C_CFG_DEV_ID_LSB) |
		 (0x3u << I2C_CFG_AW_LSB) | (0x3u << I2C_CFG_DW_LSB) |
		 (0x3ffu << I2C_CFG_CLKDIV_LSB));
	cfg |= ((u32)(slave & 0x7f) << I2C_CFG_DEV_ID_LSB) |
	       (I2C_CLKDIV_50K << I2C_CFG_CLKDIV_LSB);
	sw_wr(I2C_CONFIG0 + bus_off, cfg);

	sw_wr(I2C_IND_ADR + bus_off, reg);
	sw_wr(I2C_IND_WD + bus_off, val);
	sw_wr(I2C_IND_CMD + bus_off, I2C_CMD_EN | I2C_CMD_RW_WR);

	ret = i2c_wait_done(I2C_IND_CMD + bus_off, NULL);

	/* Reconnect the shared optical-SD pad so optic_los stays live (see
	 * bosa_i2c_restore_pad). */
	if (bosa_i2c_restore_pad)
		sw_field(SOC_IO_MODE_EN, IO_I2C_EN_BUS0 + bosa_i2c_bus,
			 IO_I2C_EN_BUS0 + bosa_i2c_bus, 0);
	return ret;
}

static int bosa_i2c_write8(u8 slave, u8 reg, u8 val)
{
	/* Refuse to write RTL8290B registers into a module that is not one. */
	if (bosa_not_8290b || bosa_id_num != 0x8290) {
		pr_warn_once("luna-gpon: BOSA writes REFUSED -- no POSITIVE RTL8290B identification (chip id=0x%04x, want 0x8290%s); reg 0x%02x@0x%02x not written. A part-name string in the module's EEPROM is not evidence that its register interface exists.\n",
			     bosa_id_num,
			     bosa_not_8290b ? ", and SFF-8472 says it is another part" : "",
			     reg, slave);
		return -ENODEV;
	}

	return bosa_i2c_write_raw(slave, reg, val);
}

static int luna_gn_rd(void *ctx, u8 slave, u8 reg, u8 *val)
{
	int ret = bosa_i2c_read8(slave, reg);

	(void)ctx;
	if (ret < 0)
		return ret;
	*val = ret;
	return 0;
}

static int luna_gn_wr(void *ctx, u8 slave, u8 reg, u8 val)
{
	(void)ctx;
	return bosa_i2c_write_raw(slave, reg, val);
}

/* Caller holds bosa_lock across the entire paged probe and calibration. */
int luna_gn_calibrate_locked(void)
{
	const struct firmware *fw;
	struct gn_op *ops;
	u8 notes[UX_PROBE_NOTES];	/* the larger of the two probes */
	struct gn_io io = { .rd = luna_gn_rd, .wr = luna_gn_wr,
		.notes = notes, .notes_max = ARRAY_SIZE(notes) };
	struct gn_fail fail = { 0 };
	int ret, n;

	if (bosa_regs_live() ||
	    !(IS_ENABLED(CONFIG_GPON_OPTIC_GN25L95) || IS_ENABLED(CONFIG_GPON_OPTIC_UX3320)))
		return -ENODEV;
	if (bosa_cal_ready)
		return 0;
	ret = request_firmware_direct(&fw, "rtkbosa_k.bin", NULL);
	if (ret)
		return ret;
	if (fw->size != GN_CAL_LEN) {
		ret = -EINVAL;
		goto release;
	}
	/* 7200 bytes exceeds the safe budget of the MIPS 8 KiB kernel stack. */
	ops = kcalloc(GN_OPS_MAX, sizeof(*ops), GFP_KERNEL);
	if (!ops) {
		ret = -ENOMEM;
		goto release;
	}
	if (IS_ENABLED(CONFIG_GPON_OPTIC_GN25L95) && !bosa_gn_identified && !bosa_ux_identified) {
		n = gn25l95_probe_ops(ops, GN_OPS_MAX);
		ret = n < 0 ? n : gn25l95_cal_apply(ops, n, &io, &fail);
		if (ret == -EIO && fail.mask && !fail.err)
			ret = -ENODEV;	/* it answers, but not as a GN25L95 */
		else if (ret)
			goto free;
		else if (io.notes_n != GN_PROBE_NOTES || gn25l95_is_gn28l9x(notes)) {
			ret = -ENODEV;	/* positively another Semtech part */
			goto free;
		} else	/* an on-board part: its identity outlives a partial calibration */
			bosa_gn_identified = true;
	}
	if (bosa_gn_identified) {
		io.notes = NULL;
		io.notes_max = 0;
		n = gn25l95_cal_ops(fw->data, fw->size, &gn_variant_g24w,
				      ops, GN_OPS_MAX);
		ret = n < 0 ? n : gn25l95_cal_apply(ops, n, &io, &fail);
		if (!ret)
			bosa_cal_ready = true;
		goto free;
	}
	if (!IS_ENABLED(CONFIG_GPON_OPTIC_UX3320)) {
		pr_err("luna-gpon: not a GN25L95, and UX3320 support is not built (CONFIG_GPON_OPTIC_UX3320): nothing written\n");
		ret = -ENODEV;
		goto free;
	}
	io.notes = notes;
	io.notes_max = UX_PROBE_NOTES;
	io.notes_n = 0;
	n = ux3320_probe_ops(ops, GN_OPS_MAX);
	ret = n < 0 ? n : gn25l95_cal_apply(ops, n, &io, &fail);
	if (ret)
		goto free;
	if (io.notes_n != UX_PROBE_NOTES ||
	    (!bosa_ux_identified && !ux3320_identified(notes, fw->data, fw->size))) {
		pr_err("luna-gpon: neither GN25L95 nor a blank UX3320 (table 3 0x8c/0x87/0x9d/0xf0 = %4ph): nothing written\n",
		       notes);
		ret = -ENODEV;
		goto free;
	}
	bosa_ux_identified = true;
	io.notes = NULL;
	io.notes_max = 0;
	n = ux3320_cal_ops(fw->data, fw->size, true, ops, GN_OPS_MAX);
	ret = n < 0 ? n : gn25l95_cal_apply(ops, n, &io, &fail);
	if (!ret) {
		bosa_cal_ready = true;
		pr_info("luna-gpon: UX3320 calibrated from this unit's file (%d ops)\n", n);
	}
free:
	if (ret)
		pr_err("luna-gpon: BOSA calibration refused: err=%d op=%u reg=0x%02x got=0x%02x\n",
		       ret, fail.op, fail.reg, fail.got);
	kfree(ops);
release:
	release_firmware(fw);
	return ret;
}

int bosa_write_reg(u16 reg, u8 val)
{
	return bosa_i2c_write8(bosa_slave_for(reg), reg & 0xff, val);
}

/* Single-bit read-modify-write of a BOSA register. */
/* Masked field read-modify-write: val is the field value, placed at the mask's
 * low bit. */
static void bosa_set_field(u16 reg, u8 mask, u8 val)
{
	int r = bosa_read_reg(reg);
	u8 shift;

	if (r < 0 || !mask)
		return;
	shift = __ffs(mask);
	bosa_write_reg(reg, (r & ~mask) | ((val << shift) & mask));
}

/* One bit is a one-bit FIELD.  Every caller passes bit 0..7, so the mask fits
 * the u8 bosa_set_field takes, and (r & ~m) | ((set << bit) & m) computes the
 * same bytes the open-coded or/and-not did -- checked over all 97 call sites
 * before this became a wrapper (2026-09-04). */
static void bosa_set_bit(u16 reg, u8 bit, int set)
{
	bosa_set_field(reg, (u8)(1u << bit), set ? 1 : 0);
}

/* Read a masked field, right-justified. Returns 0 on I2C error. */
u8 bosa_get_field(u16 reg, u8 mask)
{
	int r = bosa_read_reg(reg);

	if (r < 0 || !mask)
		return 0;
	return (r & mask) >> __ffs(mask);
}

/* RTL8290B optical DDM: raw ADC -> calibrated dBm / temp / Vcc / bias. */

/* Per-board optical calibration (struct bosa_optical_cal: declared in luna_gpon_logic.h, where the
 * RX/TX/temperature conversion logic that consumes it now lives). */
static struct bosa_optical_cal bosa_cal = {
	.rx_vthr = 521509, .rx_r1 = 33000, .rx_r2 = 6200,
	.rx_poly_b = 8374, .rx_poly_c = 265, .temp_off = 20,
	.tx_slope = 2022, .tx_offset = 0,
};

/* The provisioning hands THIS unit's coefficients (rtk_factory optical_cal) over
 * the compiled ones above; a zero threshold, RX slope or TX slope is no calibration. */
static int optic_cal_set(const char *val, const struct kernel_param *kp)
{
	bool signed_ok = kp->arg == &bosa_cal.rx_poly_c || kp->arg == &bosa_cal.tx_offset;
	int v;

	if (kstrtoint(val, 0, &v) || (!signed_ok && v <= 0))
		return -EINVAL;
	mutex_lock(&bosa_lock);
	*(s32 *)kp->arg = v;
	mutex_unlock(&bosa_lock);
	return 0;
}

static const struct kernel_param_ops optic_cal_ops = {
	.set = optic_cal_set,
	.get = param_get_int,
};
module_param_cb(optic_rx_vthr, &optic_cal_ops, &bosa_cal.rx_vthr, 0644);
module_param_cb(optic_rx_b, &optic_cal_ops, &bosa_cal.rx_poly_b, 0644);
module_param_cb(optic_rx_c, &optic_cal_ops, &bosa_cal.rx_poly_c, 0644);
module_param_cb(optic_tx_slope, &optic_cal_ops, &bosa_cal.tx_slope, 0644);
module_param_cb(optic_tx_offset, &optic_cal_ops, &bosa_cal.tx_offset, 0644);
module_param_named(optic_temp_off, bosa_cal.temp_off, short, 0644);
MODULE_PARM_DESC(optic_rx_vthr, "this unit's RSSI dark threshold, uV (rtl8290b.data rssi_v0)");


/* 24-bit big-endian read of three consecutive BOSA analog-page registers. */
u32 bosa_read24(u16 reg_hi)
{
	int a = bosa_read_reg(reg_hi);
	int b = bosa_read_reg(reg_hi + 1);
	int c = bosa_read_reg(reg_hi + 2);

	if (a < 0 || b < 0 || c < 0)
		return 0;
	return ((u32)(a & 0xff) << 16) | ((u32)(b & 0xff) << 8) | (u32)(c & 0xff);
}

/* Sample the sigma-delta ADC at a mux/gain byte: select the channel on reg
 * 0x212, kick the conversion, settle, then return the 24-bit code from
 * 0x30E-0x310 (stock rtl8290b_sdadc_code_get; RSSI uses gain bytes 0x82/0xC2). */
static u32 bosa_sdadc_read(u8 mux)
{
	u32 v;

	bosa_write_reg(0x212, mux);	/* channel/gain select, latch (bit3) clear */
	msleep(10);			/* ADC settle (stock: schedule_timeout(1)) */
	bosa_set_bit(0x212, 3, 1);	/* latch/convert trigger */
	v = bosa_read24(0x30E);
	bosa_set_bit(0x212, 3, 0);	/* ALWAYS release: a stuck bit3 freezes the
					 * result bank (0x302-0x316, temperature too) */
	return v;
}

/* Ratiometric RSSI voltage (micro-volts), re-expressed from rtl8290b_rssiVoltage_get. */
u32 bosa_rssi_uv(void)
{
	u32 rssi   = bosa_sdadc_read(0xC2);	/* single in-range gain (0xC2) */
	u32 ref_lo = bosa_read24(0x314);	/* low reference tap (HW: 2.9M < RSSI) */
	u32 ref_hi = bosa_read24(0x305);	/* high reference tap (HW: 13.8M > RSSI) */
	u32 span   = (ref_hi > ref_lo) ? (ref_hi - ref_lo) : 1;
	u32 da     = (rssi > ref_lo) ? rssi - ref_lo : 0;

	/* ratiometric fraction in 1/10000 (0.221 -> 2210). The reference taps track
	 * the ADC gain/offset drift, so this is bench-stable where a raw single tap
	 * (0x311) is not. Averaging the two gain ranges was WRONG (they scale
	 * differently); one in-range gain is stable. */
	return (u32)div64_u64((u64)da * 10000, span);
}

/* Faithful RX power code (0.1uW): the shell samples the SD-ADC and the two reference taps */
u32 bosa_rx_code(void)
{
	BOSA_8290B_ONLY(BOSA_RX_CODE_NA);
	u32 rssi   = bosa_sdadc_read(0xC2);	/* single in-range gain */
	u32 tap_lo = bosa_read24(0x314);
	u32 tap_hi = bosa_read24(0x305);

	return bosa_rx_code_calc(rssi, tap_lo, tap_hi, &bosa_cal);
}

/* Median of 3 RX code reads -- de-noises the read-to-read variation (stock
 * medians 60; 3 is enough for a diagnostic and keeps the /proc read cheap).
 * Selection rule shared with bosa_read16_median (bosa_median_u32): NA == 0
 * sorts to the bottom, so one glitched sample is discarded. */
static u32 bosa_rx_code_median(void)
{
	u32 v[3];

	v[0] = bosa_rx_code();
	v[1] = bosa_rx_code();
	v[2] = bosa_rx_code();
	return bosa_median_u32(v, 3);
}

/* Public on-demand RX optical power in centi-dBm (for /proc + ubus + ANI-G). */
s32 bosa_rx_power_sff8472_cdbm(void)
{
	int hi = bosa_i2c_read8(0x51, 104);
	int lo = bosa_i2c_read8(0x51, 105);
	u32 uw;

	if (hi < 0 || lo < 0)
		return BOSA_RX_CDBM_NA;
	uw = ((u32)(hi & 0xff) << 8) | (u32)(lo & 0xff);
	if (uw == 0 || uw == 0xffffu)
		return BOSA_RX_CDBM_NA;
	return bosa_code_to_cdbm(uw);
}

s32 bosa_rx_power_cdbm(void)
{
	u32 code;

	/* A module that is not an RTL8290B has no RTL8290B analog RSSI chain to
	 * read -- the "registers" that chain samples are bytes of its identity
	 * EEPROM. Ask it the standard way instead. */
	if (bosa_gn_identified || bosa_ux_identified || bosa_not_8290b)
		return bosa_rx_power_sff8472_cdbm();
	if (!bosa_regs_live())
		return BOSA_RX_CDBM_NA;

	code = bosa_rx_code_median();
	return code == BOSA_RX_CODE_NA ? BOSA_RX_CDBM_NA : bosa_code_to_cdbm(code);
}

/* Module temperature in deci-degC. Kelvin code from the temp ADC
 * (0x302[7:0]<<1 | 0x303[7], 233..383 K = -40..+110 C) minus the per-board
 * Kelvin trim (stock rtl8290b_temperature_get; stock stores SFF-8472 1/256 C). */
s32 bosa_temp_dc(void)
{
	int a[14], b[14], i;

	BOSA_8290B_ONLY(INT_MIN);
	/* 14 back-to-back samples of the free-running Kelvin ADC (stock rtl8290b_temperature_get) */
	for (i = 0; i < 14; i++) {
		a[i] = bosa_read_reg(0x302);
		b[i] = bosa_read_reg(0x303);
		if (a[i] < 0 || b[i] < 0)
			return INT_MIN;
	}
	return bosa_temp_dc_calc(a, b, bosa_cal.temp_off);
}

/* Laser bias current in micro-amps. 12-bit monitor code (0x321[7:0]<<4 |
 * 0x322[3:0]), full-scale ~100 mA at code 8192 (stock A2 word is 2 uA/LSB). */
u32 bosa_bias_ua(void)
{
	int h, l;

	BOSA_8290B_ONLY(0);
	h = bosa_read_reg(0x321);
	l = bosa_read_reg(0x322);
	return bosa_bias_ua_calc(h, l);
}

/* ===== Live TX optical power (europa_drv update_ddmi_tx_power chain) ===== The laser
 * monitor-photodiode (MPD) on SD-ADC channel 2. */

s32 bosa_vmpd_dark = INT_MIN;	/* MPD dark reference (mV); INT_MIN = not calibrated */
u32 bosa_tx_dbg_code;		/* last MPD raw code + taps (optic_txchain diag) */
s32 bosa_tx_dbg_hi;
s32 bosa_tx_dbg_zero;

/* One MPD voltage (mV) via SD-ADC ch2, ratiometric vs the reference taps.
 * tap_hi = 0x3B3 (live read) or 0x30B (dark cal). INT_MIN on ADC/tap error.
 * Reads code + taps while the latch (0x212 bit3) is held, then releases it. */
s32 bosa_vmpd_mv(u16 tap_hi)
{
	u32 code;
	s32 hi, zero;

	BOSA_8290B_ONLY(INT_MIN);
	bosa_set_bit(0x24A, 1, 0);		/* power up the ch2 (MPD) ADC */
	bosa_write_reg(0x212, 0x62);		/* ch2 select, latch (bit3) clear */
	msleep(10);				/* settle (stock: 1 jiffy @ HZ=100) */
	bosa_set_bit(0x212, 3, 1);		/* convert trigger */
	code = bosa_read24(0x30E) >> 2;
	bosa_set_bit(0x24A, 1, 1);		/* power down the ch2 ADC */
	hi   = (s32)(bosa_read24(tap_hi) >> 2);	/* ref tap (latched); positive 24-bit, plain >>2 */
	zero = (s32)(bosa_read24(0x314) >> 2);	/* zero tap */
	bosa_set_bit(0x212, 3, 0);		/* release the latch (after the taps) */
	bosa_tx_dbg_code = code;
	bosa_tx_dbg_hi = hi;
	bosa_tx_dbg_zero = zero;
	/* validity (dead-bus shape) + ratiometric mV: luna_gpon_logic.c */
	return bosa_vmpd_mv_calc(code, hi, zero);
}

/* One-time dark (laser-off) MPD calibration. MUST run at BOSA init BEFORE the
 * laser is enabled (forces TX off for ~200 ms); never at O5. */
void bosa_vmpd_dark_calibrate(void)
{
	int save = bosa_read_reg(0x230), i, n = 0;
	s32 sum = 0, v;

	if (save < 0)
		return;
	bosa_write_reg(0x230, (save | 0xc0) & 0xff);	/* force TX off (bits 7:6) */
	bosa_set_field(0x24B, 0x0c, 3);			/* MPD mux = 3 (dark-cal path); set_field shifts by __ffs */
	for (i = 0; i < 20; i++) {
		v = bosa_vmpd_mv(0x30B);		/* dark-cal reference tap */
		if (v != INT_MIN) {
			sum += v;
			n++;
		}
	}
	bosa_set_field(0x24B, 0x0c, 2);			/* MPD mux = 2 (live) */
	bosa_write_reg(0x230, save);			/* restore TX state */
	bosa_set_bit(0x24A, 1, 1);
	if (n)
		bosa_vmpd_dark = sum / n;
	/* NO SAMPLES, NO NUMBER. */
	if (n == 0)
		pr_warn("luna-gpon: BOSA MPD dark cal NOT MEASURED (0/20 samples) -- no value is reported\n");
	else
		pr_info("luna-gpon: BOSA MPD dark cal = %d mV (%d/20 samples)\n",
			bosa_vmpd_dark, n);
}

/* Live TX optical power in centi-dBm. 10-sample mean of the range/bias-classified
 * MPD power code -> per-board 0.1uW word -> log. INT_MIN until the dark cal ran. */
s32 bosa_tx_power_cdbm(void)
{
	u64 sum = 0;
	u32 word;
	int i, n = 0;

	BOSA_8290B_ONLY(INT_MIN);
	if (bosa_vmpd_dark == INT_MIN)
		return INT_MIN;
	for (i = 0; i < 10; i++) {
		s32 vmpd;
		int iavg, range;

		bosa_set_field(0x24B, 0x0c, 2);		/* MPD mux = 2 (live/operational node) */
		vmpd = bosa_vmpd_mv(0x3B3);
		if (vmpd == INT_MIN)
			continue;
		iavg  = bosa_read_reg(0x23A) & 0xff;
		range = (bosa_read_reg(0x246) >> 6) & 3;
		/* voltage->code, bias class, range shift: luna_gpon_logic.c */
		sum  += bosa_tx_sample_contrib(vmpd, bosa_vmpd_dark, iavg, range);
		n++;
	}
	if (!n)
		return INT_MIN;
	/* word(0.1uW) = (avg*slope*10)>>8 + (offset*10>>5); slope=2022, offset=0 here. */
	word = bosa_tx_word_calc(sum, n, bosa_cal.tx_slope, bosa_cal.tx_offset);
	return bosa_code_to_cdbm(word);
}

/* One ANI-G self-test reading (the OLT's `show ont-optical`), in the units the
 * OMCI core takes. What this module cannot produce stays out of @v->have. */
static void luna_selftest_read(struct gpon_optic_reading *v)
{
	struct gpon_ddm_a2h d;
	s32 t;
	u32 bias;

	memset(v, 0, sizeof(*v));
	if (bosa_reads_a2h()) {
		if (bosa_a2h_read(&d) == GPON_DDM_OK)
			gpon_optic_from_a2h(v, &d);
		return;
	}
	if (!bosa_regs_live())
		return;
	v->rx_cdbm = bosa_rx_power_cdbm();
	if (v->rx_cdbm != BOSA_RX_CDBM_NA)
		v->have |= GPON_OPTIC_RX;
	v->tx_cdbm = bosa_tx_power_cdbm();
	if (v->tx_cdbm != INT_MIN)
		v->have |= GPON_OPTIC_TX;
	t = bosa_temp_dc();
	if (t != INT_MIN) {
		v->temp_256 = (s16)(t * 256 / 10);
		v->have |= GPON_OPTIC_TEMP;
	}
	bias = bosa_bias_ua();		/* 0 = a failed read (bosa_bias_ua_calc) */
	if (bias) {
		v->bias_2ua = bias / 2;
		v->have |= GPON_OPTIC_BIAS;
	}
}

/* The last optic reading and its jiffies (0 = none): the ANI-G self-test answers
 * from it at once, as a stock ONU answers from its monitor (Entel ZTE 2026-10-29:
 * ours took 0.8-1.9 s reading live). */
struct gpon_optic_reading luna_optic_last;
unsigned long luna_optic_last_at;

void luna_optic_read_now(void)
{
	struct gpon_optic_reading prev = luna_optic_last;

	luna_selftest_read(&luna_optic_last);
	/* The MPD sees the laser only inside a burst: a read that fell between bursts
	 * keeps the last TX level, as ANI-G does: stock's Test Result always carries TX
	 * (lab X100DG 2026-11-26: 2 reads in 6 had no MPD sample). */
	if (!(luna_optic_last.have & GPON_OPTIC_TX) && (prev.have & GPON_OPTIC_TX)) {
		luna_optic_last.tx_cdbm = prev.tx_cdbm;
		luna_optic_last.have |= GPON_OPTIC_TX;
	}
	luna_optic_last_at = jiffies ?: 1;
}

/* Has the laser's APC loop settled? The bias readback (0x321) is unchanged over one poll (1 s). The ANI-G
 * cache was filled at O5 entry from the loop's start code: the OLT read 19.7 mA / +5.3 dBm for a converged
 * 13.7 mA / +2.6 dBm (lab X111W, 5 cold boots, 2026-11-17). A module that manages its own laser is settled. */
int apc_bias_prev = -1;

bool luna_apc_settled(void)
{
	int bias, prev = apc_bias_prev;

	if (!bosa_regs_live())
		return true;
	bias = bosa_read_reg(0x321);
	apc_bias_prev = bias;
	return bias >= 0 && bias == prev;
}

/* Measure the module and refresh the ANI-G level cache, from process work at a
 * slow cadence (never from the GET path); a level not measured keeps the previous one. */
bool gpon_optical_cache_poll(void)
{
	const struct gpon_optic_reading *v = &luna_optic_last;
	const u8 both = GPON_OPTIC_RX | GPON_OPTIC_TX;

	luna_optic_read_now();
	/* a module's zero power word is no measurement: both levels stay (G24W) */
	if (bosa_reads_a2h() && (v->have & both) != both)
		return false;
	if (v->have & GPON_OPTIC_RX)
		anig_rx_level = gpon_ddm_cdbm_to_anig(v->rx_cdbm);
	if (v->have & GPON_OPTIC_TX)
		anig_tx_level = gpon_ddm_cdbm_to_anig(v->tx_cdbm);
	return v->have & both;
}

/* Power up the RTL8290B optical receiver so its signal-detect asserts. */
static const struct { u16 reg; u8 val; } bosa_rx_golden[] __initconst = {
	{ 0x204, 0x8e },	/* W4  booster/SS clock         */
	{ 0x223, 0x08 },	/* W35 RX DAC low               */
	{ 0x224, 0xba },	/* W36 RX DAC high              */
	{ 0x226, 0xd2 },	/* W38 RX mode/swing            */
	{ 0x227, 0xa7 },	/* W39 RX-LOS reference DAC     */
	{ 0x228, 0x63 },	/* W40 RX bias                  */
	{ 0x229, 0x2b },	/* W41 RX power (RXI_PWDN_L=0)  */
	{ 0x22a, 0xe4 },	/* W42 RX gain/impedance        */
	{ 0x22b, 0x00 },	/* W43 RX hysteresis            */
	{ 0x231, 0xac },	/* W49 RX/TX path config        */
	{ 0x254, 0x4d },	/* CONTROL2 (SD/LOS pin ctrl)   */
	{ 0x264, 0x43 },	/* APD bias DAC (operating value) */
	{ 0x269, 0x08 },	/* RX_TH LOS assert threshold   */
	{ 0x26a, 0x10 },	/* RX_DE_TH LOS de-assert       */
};

/* The receiver bring-up as a SEQUENCE, not as a resting snapshot. */
static bool bosa_rx_seq;
module_param(bosa_rx_seq, bool, 0644);
MODULE_PARM_DESC(bosa_rx_seq,
	"1 = bring the BOSA receiver up with stock's ORDERED rtl8290b_rx_init sequence instead of the bosa_rx_golden resting snapshot (default 0 = the snapshot, which is what the X111W is known to reach O5 with)");

static void __init bosa_rx_init_seq(void)
{
	/* analog front end: LDO, output polarity/swing, offset cancel */
	bosa_set_field(BOSA_REG_W41, 0x30, 2);
	bosa_set_bit(0x22a, 3, 0);
	bosa_set_field(0x22a, 0x07, 4);
	bosa_set_field(BOSA_REG_W41, 0xc0, 0);
	bosa_set_bit(BOSA_REG_W41, 3, 0);
	bosa_set_bit(0x27b, 2, 0);
	bosa_set_bit(0x22b, 7, 0);

	/* the LOS detector, held in reset while it is configured */
	bosa_set_bit(0x224, 1, 0);		/* rxlosResetb   */
	bosa_set_bit(0x224, 0, 0);		/* rxlosClkMode  */
	bosa_set_field(0x226, 0xc0, 3);
	bosa_set_field(0x226, 0x07, 0);		/* rxlosHystSel  */
	bosa_set_bit(0x226, 3, 0);		/* rxlosRangSel  */
	bosa_set_bit(0x226, 5, 0);		/* rxlosInputSel */
	bosa_set_field(0x227, 0x7f, 0);		/* rxlosRefDac -- stock ZEROES the
						 * comparator threshold; the
						 * snapshot carries 0x27 */
	bosa_set_field(0x228, 0xc0, 0);		/* rxlosChopperFreq */
	bosa_set_field(0x228, 0x30, 0);		/* rxlosSampleSel   */
	bosa_set_bit(BOSA_REG_W41, 0, 0);		/* rxlosChopperEn   */
	bosa_set_bit(BOSA_REG_W41, 2, 0);		/* rxlosLaMagComp   */
	bosa_set_bit(BOSA_REG_W41, 1, 0);		/* rxlosBufAutozero */
	bosa_set_bit(0x231, 1, 0);		/* rxlosTestMode    */
	bosa_set_bit(0x231, 0, 0);		/* rxlosAssertSel   */
	bosa_set_field(0x257, 0xc0, 0);		/* rxlosDebounceSel */
	bosa_set_bit(0x27b, 0, 0);		/* rxlosDebounceOpt */
	bosa_set_bit(0x27b, 1, 0);
	bosa_set_bit(0x27b, 3, 1);		/* rxlosSquelch     */
	bosa_set_bit(0x25e, 0, 0);		/* rxlosPolarity    */

	/* 0x256 txsdFaultTimer is skipped on purpose -- see the note above */

	/* pin control: SD out on, LOS pin off */
	bosa_set_bit(BOSA_REG_CONTROL2, 7, 1);		/* txSdPinEn  */
	bosa_set_bit(0x3c1, 7, 1);
	bosa_set_bit(0x3c1, 5, 1);
	bosa_set_field(BOSA_REG_CONTROL2, 0x03, 0);		/* txdisCtrl  */
	bosa_set_bit(BOSA_REG_CONTROL2, 6, 0);		/* rxlosPinEn */
	bosa_set_bit(0x281, 0, 1);
	bosa_set_bit(0x257, 0, 0);
	bosa_set_bit(0x27b, 4, 1);

	/* THE TAIL IS WHOLE REGISTERS AND IT SUPERSEDES BITS SET ABOVE.
	 * 0x224 carries rxlosClkMode and rxlosResetb, so writing 0xbc here is
	 * what actually decides them -- a port that replicated only the field
	 * list would leave this register holding something else entirely. */
	bosa_write_reg(0x223, 0x08);
	bosa_write_reg(0x224, 0xbc);
	bosa_write_reg(0x264, 0x43);
}

void __init bosa_rx_enable(void)
{
	int i, sdet;

	/* Apply the RX operating point to the BOSA: stock's ordered sequence, or
	 * the resting snapshot.  Exactly one of them, so the A/B compares two
	 * bring-ups and not a bring-up layered on another. */
	if (bosa_rx_seq) {
		bosa_rx_init_seq();
	} else {
		for (i = 0; i < ARRAY_SIZE(bosa_rx_golden); i++)
			bosa_write_reg(bosa_rx_golden[i].reg,
				       bosa_rx_golden[i].val);
	}
	mdelay(50);					/* RX amp + SD comparator settle */

	/* Re-read so /proc shows the post-config state. */
	bosa_w41     = bosa_read_reg(BOSA_REG_W41);
	bosa_ctrl2   = bosa_read_reg(BOSA_REG_CONTROL2);
	bosa_status2 = bosa_read_reg(BOSA_REG_STATUS2);
	sdet = !!(sw_rd(SDS_FIB_STATUS) & SDS_FIB_SDS_SDET);
	/* "APPLIED" MUST MEAN APPLIED. */
	if (bosa_not_8290b || bosa_id_num != 0x8290) {
		pr_warn("luna-gpon: BOSA RX config NOT APPLIED -- writes refused, no positive RTL8290B id (chip id=0x%04x); the values below are READ-BACKS of a module that is not one\n",
			bosa_id_num);
	}
	pr_info("luna-gpon: BOSA RX config %s: w4=0x%02x w41=0x%02x ctrl2=0x%02x status2=0x%02x apd=0x%02x w39=0x%02x sds_sdet=%d\n",
		(bosa_not_8290b || bosa_id_num != 0x8290) ? "read back (NOT applied)"
							  : "applied",
		bosa_read_reg(BOSA_REG_W4) & 0xff, bosa_w41 & 0xff,
		bosa_ctrl2 & 0xff, bosa_status2 & 0xff,
		bosa_read_reg(0x264) & 0xff, bosa_read_reg(0x227) & 0xff, sdet);
}

/* Upstream-laser (TX) operating point -- the values a registered unit runs on this BOSA. */
static const struct { u16 reg; u8 val; } bosa_tx_golden[] = {
	{ BOSA_W(46), 0xb0 },	/* TX bias power + APC clocks  */
	{ BOSA_W(54), 0x19 },	/* laser BIAS DAC high          */
	{ BOSA_W(55), 0x67 },	/* laser MOD DAC high           */
	{ BOSA_W(56), 0x22 },	/* BIAS/MOD DAC low bits        */
	{ BOSA_W(57), 0x2d },	/* APCDIG bias DAC power        */
	{ BOSA_W(53), 0xcf },	/* TX/APC fault detection       */
	{ BOSA_W(60), 0x03 },	/* TIA power config             */
	{ BOSA_W(88), 0xf2 },	/* W88 DSR TX APC set-point         */
	{ BOSA_W(80), 0xe9 },	/* W80 TX backup/state             */
	{ BOSA_W(48), 0x0e },	/* TX_ENMODE (enable, last)    */
};

/* BOSA full register image -- the values a registered unit runs. */
static const struct { u16 reg; u8 val; } bosa_init_golden[] = {
	/* page 0 (I2C slave 0x50): SFF-8472 A0 identification-page */
	{BOSA_A0(0),0x02}, {BOSA_A0(1),0x04}, {BOSA_A0(2),0x0b}, {BOSA_A0(3),0xff},
	{BOSA_A0(4),0xff}, {BOSA_A0(5),0xff}, {BOSA_A0(6),0xff}, {BOSA_A0(7),0xff},
	{BOSA_A0(8),0xff}, {BOSA_A0(9),0xff}, {BOSA_A0(10),0xff}, {BOSA_A0(11),0x03},
	{BOSA_A0(12),0x0c}, {BOSA_A0(13),0x00}, {BOSA_A0(14),0x14}, {BOSA_A0(15),0xc8},
	{BOSA_A0(16),0x00}, {BOSA_A0(17),0x00}, {BOSA_A0(18),0x00}, {BOSA_A0(19),0x00},
	/* bytes 20..35, vendor name: "REALTEK         " */
	{BOSA_A0(20),'R'}, {BOSA_A0(21),'E'}, {BOSA_A0(22),'A'}, {BOSA_A0(23),'L'},
	{BOSA_A0(24),'T'}, {BOSA_A0(25),'E'}, {BOSA_A0(26),'K'}, {BOSA_A0(27),' '},
	{BOSA_A0(28),' '}, {BOSA_A0(29),' '}, {BOSA_A0(30),' '}, {BOSA_A0(31),' '},
	{BOSA_A0(32),' '}, {BOSA_A0(33),' '}, {BOSA_A0(34),' '}, {BOSA_A0(35),' '},
	/* bytes 36..39: reserved + vendor OUI, zero */
	{BOSA_A0(36),0x00}, {BOSA_A0(37),0x00}, {BOSA_A0(38),0x00}, {BOSA_A0(39),0x00},
	/* bytes 40..55, vendor part number: "RTL8290         " */
	{BOSA_A0(40),'R'}, {BOSA_A0(41),'T'}, {BOSA_A0(42),'L'}, {BOSA_A0(43),'8'},
	{BOSA_A0(44),'2'}, {BOSA_A0(45),'9'}, {BOSA_A0(46),'0'}, {BOSA_A0(47),' '},
	{BOSA_A0(48),' '}, {BOSA_A0(49),' '}, {BOSA_A0(50),' '}, {BOSA_A0(51),' '},
	{BOSA_A0(52),' '}, {BOSA_A0(53),' '}, {BOSA_A0(54),' '}, {BOSA_A0(55),' '},
	/* bytes 56..59, vendor rev: "0001" */
	{BOSA_A0(56),'0'}, {BOSA_A0(57),'0'}, {BOSA_A0(58),'0'}, {BOSA_A0(59),'1'},
	/* bytes 60..67: wavelength, CC_BASE position (0xff, checksum not
	 * maintained), options */
	{BOSA_A0(60),0x05},	/* wavelength 0x051e = 1310 nm (hi byte; lo is next) */
	{BOSA_A0(61),0x1e}, {BOSA_A0(62),0x00}, {BOSA_A0(63),0xff}, {BOSA_A0(64),0x00},
	{BOSA_A0(65),0x20}, {BOSA_A0(66),0x00}, {BOSA_A0(67),0x00},
	/* bytes 68..83, vendor serial-number field: holds mangled placeholder
	 * text, kept byte-exact: vendorpxrtn'mber */
	{BOSA_A0(68),'v'}, {BOSA_A0(69),'e'}, {BOSA_A0(70),'n'}, {BOSA_A0(71),'d'},
	{BOSA_A0(72),'o'}, {BOSA_A0(73),'r'}, {BOSA_A0(74),'p'}, {BOSA_A0(75),'x'},
	{BOSA_A0(76),'r'}, {BOSA_A0(77),'t'}, {BOSA_A0(78),'n'}, {BOSA_A0(79),'"'},
	{BOSA_A0(80),'m'}, {BOSA_A0(81),'b'}, {BOSA_A0(82),'e'}, {BOSA_A0(83),'r'},
	/* bytes 84..91, date code: "20140123" (2014-01-23) */
	{BOSA_A0(84),'2'}, {BOSA_A0(85),'0'}, {BOSA_A0(86),'1'}, {BOSA_A0(87),'4'},
	{BOSA_A0(88),'0'}, {BOSA_A0(89),'1'}, {BOSA_A0(90),'2'}, {BOSA_A0(91),'3'},
	/* bytes 92..94: DDM type=0x68, enhanced options=0x80, SFF-8472
	 * compliance=0x02 */
	{BOSA_A0(92),0x68}, {BOSA_A0(93),0x80}, {BOSA_A0(94),0x02},
	/* bytes 95..255: 0xff filler (unprogrammed EEPROM area, incl. the byte-95
	 * checksum position); the lone non-0xff bytes are broken out, as captured */
	{BOSA_A0(95),0xff}, {BOSA_A0(96),0xff}, {BOSA_A0(97),0xff}, {BOSA_A0(98),0xff},
	{BOSA_A0(99),0xff}, {BOSA_A0(100),0xff}, {BOSA_A0(101),0xff}, {BOSA_A0(102),0xff},
	{BOSA_A0(103),0xff}, {BOSA_A0(104),0xff}, {BOSA_A0(105),0xff}, {BOSA_A0(106),0xff},
	{BOSA_A0(107),0xff}, {BOSA_A0(108),0xff}, {BOSA_A0(109),0xff}, {BOSA_A0(110),0xff},
	{BOSA_A0(111),0xff}, {BOSA_A0(112),0xff}, {BOSA_A0(113),0xff}, {BOSA_A0(114),0xff},
	{BOSA_A0(115),0xff}, {BOSA_A0(116),0xff}, {BOSA_A0(117),0xff}, {BOSA_A0(118),0xff},
	{BOSA_A0(119),0xff}, {BOSA_A0(120),0xff}, {BOSA_A0(121),0xff}, {BOSA_A0(122),0xff},
	{BOSA_A0(123),0xff}, {BOSA_A0(124),0xff}, {BOSA_A0(125),0xff}, {BOSA_A0(126),0xff},
	{BOSA_A0(127),0xff}, {BOSA_A0(128),0xff},
	{BOSA_A0(129),0x10},	/* lone non-0xff byte, as captured */
	{BOSA_A0(130),0xff}, {BOSA_A0(131),0xff}, {BOSA_A0(132),0xff}, {BOSA_A0(133),0xff},
	{BOSA_A0(134),0xff},
	{BOSA_A0(135),0xfd},	/* lone non-0xff byte, as captured */
	{BOSA_A0(136),0xff}, {BOSA_A0(137),0xff},
	{BOSA_A0(138),0x54},	/* lone non-0xff byte, as captured */
	{BOSA_A0(139),0xff}, {BOSA_A0(140),0xff}, {BOSA_A0(141),0xff}, {BOSA_A0(142),0xff},
	{BOSA_A0(143),0xff}, {BOSA_A0(144),0xff}, {BOSA_A0(145),0xff}, {BOSA_A0(146),0xff},
	{BOSA_A0(147),0xff}, {BOSA_A0(148),0xff}, {BOSA_A0(149),0xff}, {BOSA_A0(150),0xff},
	{BOSA_A0(151),0xff}, {BOSA_A0(152),0xff}, {BOSA_A0(153),0xff}, {BOSA_A0(154),0xff},
	{BOSA_A0(155),0xff}, {BOSA_A0(156),0xff}, {BOSA_A0(157),0xff}, {BOSA_A0(158),0xff},
	{BOSA_A0(159),0xff}, {BOSA_A0(160),0xff}, {BOSA_A0(161),0xff}, {BOSA_A0(162),0xff},
	{BOSA_A0(163),0xff}, {BOSA_A0(164),0xff}, {BOSA_A0(165),0xff}, {BOSA_A0(166),0xff},
	{BOSA_A0(167),0xff}, {BOSA_A0(168),0xff}, {BOSA_A0(169),0xff}, {BOSA_A0(170),0xff},
	{BOSA_A0(171),0xff}, {BOSA_A0(172),0xff}, {BOSA_A0(173),0xff}, {BOSA_A0(174),0xff},
	{BOSA_A0(175),0xfd},	/* lone non-0xff byte, as captured */
	{BOSA_A0(176),0xff}, {BOSA_A0(177),0xff},
	{BOSA_A0(178),0x78},	/* lone non-0xff byte, as captured */
	{BOSA_A0(179),0xff}, {BOSA_A0(180),0xff},
	{BOSA_A0(181),0x4f},	/* lone non-0xff byte, as captured */
	{BOSA_A0(182),0xff}, {BOSA_A0(183),0xff}, {BOSA_A0(184),0xff}, {BOSA_A0(185),0xff},
	{BOSA_A0(186),0xff}, {BOSA_A0(187),0xff}, {BOSA_A0(188),0xff}, {BOSA_A0(189),0xff},
	{BOSA_A0(190),0xff}, {BOSA_A0(191),0xff}, {BOSA_A0(192),0xff}, {BOSA_A0(193),0xff},
	{BOSA_A0(194),0xff}, {BOSA_A0(195),0xff}, {BOSA_A0(196),0xff}, {BOSA_A0(197),0xff},
	{BOSA_A0(198),0xff}, {BOSA_A0(199),0xff}, {BOSA_A0(200),0xff}, {BOSA_A0(201),0xff},
	{BOSA_A0(202),0xff}, {BOSA_A0(203),0xff}, {BOSA_A0(204),0xff}, {BOSA_A0(205),0xff},
	{BOSA_A0(206),0xff}, {BOSA_A0(207),0xff}, {BOSA_A0(208),0xff}, {BOSA_A0(209),0xff},
	{BOSA_A0(210),0xff}, {BOSA_A0(211),0xff},
	{BOSA_A0(212),0x0c},	/* lone non-0xff byte, as captured */
	{BOSA_A0(213),0xff}, {BOSA_A0(214),0xff}, {BOSA_A0(215),0xff}, {BOSA_A0(216),0xff},
	{BOSA_A0(217),0xff}, {BOSA_A0(218),0xff}, {BOSA_A0(219),0xff}, {BOSA_A0(220),0xff},
	{BOSA_A0(221),0xff}, {BOSA_A0(222),0xff}, {BOSA_A0(223),0xff}, {BOSA_A0(224),0xff},
	{BOSA_A0(225),0xff}, {BOSA_A0(226),0xff}, {BOSA_A0(227),0xff}, {BOSA_A0(228),0xff},
	{BOSA_A0(229),0xff}, {BOSA_A0(230),0xff}, {BOSA_A0(231),0xff}, {BOSA_A0(232),0xff},
	{BOSA_A0(233),0xff}, {BOSA_A0(234),0xff}, {BOSA_A0(235),0xff}, {BOSA_A0(236),0xff},
	{BOSA_A0(237),0xff}, {BOSA_A0(238),0xff}, {BOSA_A0(239),0xff}, {BOSA_A0(240),0xff},
	{BOSA_A0(241),0xff}, {BOSA_A0(242),0xff}, {BOSA_A0(243),0xff},
	{BOSA_A0(244),0x6d},	/* lone non-0xff byte, as captured */
	{BOSA_A0(245),0xff},
	{BOSA_A0(246),0xfc},	/* lone non-0xff byte, as captured */
	{BOSA_A0(247),0xff}, {BOSA_A0(248),0xff}, {BOSA_A0(249),0xff},
	{BOSA_A0(250),0x70},	/* lone non-0xff byte, as captured */
	{BOSA_A0(251),0xff}, {BOSA_A0(252),0xff}, {BOSA_A0(253),0xff}, {BOSA_A0(254),0xff},
	{BOSA_A0(255),0xff},
	/* page 1 (I2C slave 0x51): SFF-8472 A2 diagnostics-page image */
	{BOSA_A2(0),0x7f}, {BOSA_A2(1),0xff}, {BOSA_A2(2),0xff}, {BOSA_A2(3),0xff},
	{BOSA_A2(4),0x7f}, {BOSA_A2(5),0xff}, {BOSA_A2(6),0xff}, {BOSA_A2(7),0xff},
	{BOSA_A2(8),0x8e}, {BOSA_A2(9),0x94}, {BOSA_A2(10),0x6d}, {BOSA_A2(11),0x60},
	{BOSA_A2(12),0x8c}, {BOSA_A2(13),0xa0}, {BOSA_A2(14),0x75}, {BOSA_A2(15),0x30},
	{BOSA_A2(16),0x75}, {BOSA_A2(17),0x30}, {BOSA_A2(18),0x05}, {BOSA_A2(19),0xdc},
	{BOSA_A2(20),0x61}, {BOSA_A2(21),0xa8}, {BOSA_A2(22),0x07}, {BOSA_A2(23),0xd0},
	{BOSA_A2(24),0x00}, {BOSA_A2(25),0x00}, {BOSA_A2(26),0x0f}, {BOSA_A2(27),0x8d},
	{BOSA_A2(28),0x00}, {BOSA_A2(29),0x0a}, {BOSA_A2(30),0x0c}, {BOSA_A2(31),0x5a},
	{BOSA_A2(32),0x00}, {BOSA_A2(33),0x0c}, {BOSA_A2(34),0x00}, {BOSA_A2(35),0x00},
	{BOSA_A2(36),0x00}, {BOSA_A2(37),0x00}, {BOSA_A2(38),0x00}, {BOSA_A2(39),0x00},
	/* A2 bytes 40..55: zero */
	{BOSA_A2(40),0x00}, {BOSA_A2(41),0x00}, {BOSA_A2(42),0x00}, {BOSA_A2(43),0x00},
	{BOSA_A2(44),0x00}, {BOSA_A2(45),0x00}, {BOSA_A2(46),0x00}, {BOSA_A2(47),0x00},
	{BOSA_A2(48),0x00}, {BOSA_A2(49),0x00}, {BOSA_A2(50),0x00}, {BOSA_A2(51),0x00},
	{BOSA_A2(52),0x00}, {BOSA_A2(53),0x00}, {BOSA_A2(54),0x00}, {BOSA_A2(55),0x00},
	/* A2 bytes 56..91, calibration-constant region: mostly zero; the
	 * 0x01,0x00 pairs are unity slopes, plus one 0x3f80 */
	{BOSA_A2(56),0x00}, {BOSA_A2(57),0x00}, {BOSA_A2(58),0x00}, {BOSA_A2(59),0x00},
	{BOSA_A2(60),0x00}, {BOSA_A2(61),0x00}, {BOSA_A2(62),0x3f}, {BOSA_A2(63),0x80},
	{BOSA_A2(64),0x00}, {BOSA_A2(65),0x00}, {BOSA_A2(66),0x00}, {BOSA_A2(67),0x00},
	{BOSA_A2(68),0x00}, {BOSA_A2(69),0x00}, {BOSA_A2(70),0x01}, {BOSA_A2(71),0x00},
	{BOSA_A2(72),0x00}, {BOSA_A2(73),0x00}, {BOSA_A2(74),0x01}, {BOSA_A2(75),0x00},
	{BOSA_A2(76),0x00}, {BOSA_A2(77),0x00}, {BOSA_A2(78),0x01}, {BOSA_A2(79),0x00},
	{BOSA_A2(80),0x00}, {BOSA_A2(81),0x00}, {BOSA_A2(82),0x01}, {BOSA_A2(83),0x00},
	{BOSA_A2(84),0x00}, {BOSA_A2(85),0x00}, {BOSA_A2(86),0x00}, {BOSA_A2(87),0x00},
	{BOSA_A2(88),0x00}, {BOSA_A2(89),0xff}, {BOSA_A2(90),0xff}, {BOSA_A2(91),0xff},
	/* A2 bytes 92..95: 0xff (incl. the byte-95 CC_DMI checksum position, not
	 * maintained) */
	{BOSA_A2(92),0xff}, {BOSA_A2(93),0xff}, {BOSA_A2(94),0xff}, {BOSA_A2(95),0xff},
	/* A2 bytes 96..105 (temperature, Vcc, bias, TX and RX power) are not written: nothing on this chip
	 * refreshes them (a lab capture stayed there for days, rx -16.4 dBm against a live -23.6) */
	{BOSA_A2(106),0xff}, {BOSA_A2(107),0x00}, {BOSA_A2(108),0x00},
	{BOSA_A2(109),0x00}, {BOSA_A2(110),0xff}, {BOSA_A2(111),0x00}, {BOSA_A2(112),0x03},
	{BOSA_A2(113),0xc0}, {BOSA_A2(114),0x00}, {BOSA_A2(115),0x00}, {BOSA_A2(116),0x03},
	{BOSA_A2(117),0xc0}, {BOSA_A2(118),0x00}, {BOSA_A2(119),0x00},
	/* A2 bytes 120..127: zero */
	{BOSA_A2(120),0x00}, {BOSA_A2(121),0x00}, {BOSA_A2(122),0x00}, {BOSA_A2(123),0x00},
	{BOSA_A2(124),0x00}, {BOSA_A2(125),0x00}, {BOSA_A2(126),0x00}, {BOSA_A2(127),0x00},
	/* A2 bytes 128..255, page upper half (user/vendor area): opaque content,
	 * captured as-is; nothing in this driver reads it */
	{BOSA_A2(128),0x73}, {BOSA_A2(129),0x11}, {BOSA_A2(130),0x7d}, {BOSA_A2(131),0x39},
	{BOSA_A2(132),0x6d}, {BOSA_A2(133),0xdb}, {BOSA_A2(134),0xf9}, {BOSA_A2(135),0x54},
	{BOSA_A2(136),0xc3}, {BOSA_A2(137),0xc0}, {BOSA_A2(138),0x59}, {BOSA_A2(139),0x1a},
	{BOSA_A2(140),0x4b}, {BOSA_A2(141),0xe3}, {BOSA_A2(142),0xfb}, {BOSA_A2(143),0x94},
	{BOSA_A2(144),0x0c}, {BOSA_A2(145),0xa4}, {BOSA_A2(146),0x16}, {BOSA_A2(147),0xca},
	{BOSA_A2(148),0xf0}, {BOSA_A2(149),0x51}, {BOSA_A2(150),0xc1}, {BOSA_A2(151),0xe4},
	{BOSA_A2(152),0x08}, {BOSA_A2(153),0x09}, {BOSA_A2(154),0x6d}, {BOSA_A2(155),0x43},
	{BOSA_A2(156),0xe0}, {BOSA_A2(157),0x63}, {BOSA_A2(158),0x65}, {BOSA_A2(159),0x1d},
	{BOSA_A2(160),0x89}, {BOSA_A2(161),0x53}, {BOSA_A2(162),0x54}, {BOSA_A2(163),0x23},
	{BOSA_A2(164),0x7b}, {BOSA_A2(165),0xe5}, {BOSA_A2(166),0xda}, {BOSA_A2(167),0x2e},
	{BOSA_A2(168),0x7c}, {BOSA_A2(169),0xf5}, {BOSA_A2(170),0x7c}, {BOSA_A2(171),0xe7},
	{BOSA_A2(172),0xce}, {BOSA_A2(173),0x2b}, {BOSA_A2(174),0xd1}, {BOSA_A2(175),0x76},
	{BOSA_A2(176),0xf8}, {BOSA_A2(177),0xdc}, {BOSA_A2(178),0x72}, {BOSA_A2(179),0x92},
	{BOSA_A2(180),0x94}, {BOSA_A2(181),0x34}, {BOSA_A2(182),0x69}, {BOSA_A2(183),0x48},
	{BOSA_A2(184),0x85}, {BOSA_A2(185),0xff}, {BOSA_A2(186),0x30}, {BOSA_A2(187),0x0c},
	{BOSA_A2(188),0x23}, {BOSA_A2(189),0xdd}, {BOSA_A2(190),0x3c}, {BOSA_A2(191),0xdc},
	{BOSA_A2(192),0x53}, {BOSA_A2(193),0xd3}, {BOSA_A2(194),0x5d}, {BOSA_A2(195),0x5c},
	{BOSA_A2(196),0xc4}, {BOSA_A2(197),0xef}, {BOSA_A2(198),0xdb}, {BOSA_A2(199),0xe5},
	{BOSA_A2(200),0xc8}, {BOSA_A2(201),0xff}, {BOSA_A2(202),0xdb}, {BOSA_A2(203),0x52},
	{BOSA_A2(204),0x22}, {BOSA_A2(205),0x27}, {BOSA_A2(206),0xfd}, {BOSA_A2(207),0x37},
	{BOSA_A2(208),0x3b}, {BOSA_A2(209),0x33}, {BOSA_A2(210),0xc3}, {BOSA_A2(211),0x91},
	{BOSA_A2(212),0xa2}, {BOSA_A2(213),0x01}, {BOSA_A2(214),0xbd}, {BOSA_A2(215),0x7c},
	{BOSA_A2(216),0x4e}, {BOSA_A2(217),0xe6}, {BOSA_A2(218),0x0d}, {BOSA_A2(219),0x2d},
	{BOSA_A2(220),0x2e}, {BOSA_A2(221),0x94}, {BOSA_A2(222),0xa0}, {BOSA_A2(223),0xeb},
	{BOSA_A2(224),0xd9}, {BOSA_A2(225),0x31}, {BOSA_A2(226),0x39}, {BOSA_A2(227),0x91},
	{BOSA_A2(228),0x68}, {BOSA_A2(229),0xf6}, {BOSA_A2(230),0x7b}, {BOSA_A2(231),0x4b},
	{BOSA_A2(232),0x67}, {BOSA_A2(233),0xf4}, {BOSA_A2(234),0xc7}, {BOSA_A2(235),0x36},
	{BOSA_A2(236),0xfd}, {BOSA_A2(237),0x4d}, {BOSA_A2(238),0x86}, {BOSA_A2(239),0x76},
	{BOSA_A2(240),0x36}, {BOSA_A2(241),0x2c}, {BOSA_A2(242),0xf3}, {BOSA_A2(243),0x2e},
	{BOSA_A2(244),0x3c}, {BOSA_A2(245),0xbd}, {BOSA_A2(246),0xb5}, {BOSA_A2(247),0x01},
	{BOSA_A2(248),0x37}, {BOSA_A2(249),0x11}, {BOSA_A2(250),0x04}, {BOSA_A2(251),0x7b},
	{BOSA_A2(252),0x9d}, {BOSA_A2(253),0x01}, {BOSA_A2(254),0x99}, {BOSA_A2(255),0x3a},
	/* page 2 (I2C slave 0x54): analog/APC "W" registers ---- Wn = */
	{BOSA_W(0),0x02}, {BOSA_W(1),0x89}, {BOSA_W(2),0xa1}, {BOSA_W(3),0xfe},
	{BOSA_REG_W4,0x8e},	/* EN_L booster */
	{BOSA_W(5),0xb2}, {BOSA_W(6),0x9b}, {BOSA_W(7),0x90}, {BOSA_W(8),0x00},
	{BOSA_W(9),0x49}, {BOSA_W(10),0x9f}, {BOSA_W(11),0xff}, {BOSA_W(12),0x23},
	{BOSA_W(13),0x04}, {BOSA_W(14),0x78}, {BOSA_W(15),0x7f}, {BOSA_W(16),0xff},
	{BOSA_W(17),0x00},
	{BOSA_W(18),0x82},	/* DDM mux: channel/gain select (bosa_read_dd) */
	{BOSA_W(19),0x05}, {BOSA_W(20),0x00}, {BOSA_W(21),0x00}, {BOSA_W(22),0x01},
	{BOSA_W(23),0xf6}, {BOSA_W(24),0xce}, {BOSA_W(25),0x90}, {BOSA_W(26),0xc0},
	{BOSA_W(27),0x00}, {BOSA_W(28),0x00}, {BOSA_W(29),0x38}, {BOSA_W(30),0x24},
	{BOSA_W(31),0x40}, {BOSA_W(32),0x40}, {BOSA_W(33),0x00}, {BOSA_W(34),0x01},
	{BOSA_W(35),0x08},	/* RX config (RX bring-up also writes 0x08) */
	{BOSA_W(36),0xba},	/* RX config (RX bring-up writes 0xbc; image holds 0xba) */
	{BOSA_W(37),0x1e}, {BOSA_W(38),0xd2},
	{BOSA_W(39),0xa7},	/* "w39" of the RX status log */
	{BOSA_W(40),0x63},
	{BOSA_REG_W41,0x2b},	/* RXI_PWDN_L */
	{BOSA_W(42),0xe4}, {BOSA_W(43),0x00}, {BOSA_W(44),0xe0}, {BOSA_W(45),0x01},
	{BOSA_W(46),0xb0},	/* TX bias power + APC clocks (= bosa_tx_golden) */
	{BOSA_W(47),0x44},
	{BOSA_W(48),0x0e},	/* TX_ENMODE (= bosa_tx_golden) */
	{BOSA_W(49),0xac}, {BOSA_W(50),0x01}, {BOSA_W(51),0x08}, {BOSA_W(52),0x80},
	{BOSA_W(53),0xcf},	/* TX/APC fault detection (= bosa_tx_golden) */
	{BOSA_W(54),0x19},	/* laser BIAS DAC high (= bosa_tx_golden) */
	{BOSA_W(55),0x67},	/* laser MOD DAC high (= bosa_tx_golden) */
	{BOSA_W(56),0x22},	/* BIAS/MOD DAC low bits (= bosa_tx_golden) */
	{BOSA_W(57),0x2d},	/* APCDIG bias DAC power (= bosa_tx_golden) */
	{BOSA_W(58),0x62},	/* IAVG -- the start-up sets it from the unit's block */
	{BOSA_W(59),0xcf},	/* ER | APC/ERC timers -- the start-up sets it */
	{BOSA_W(60),0x03},	/* TIA power config (= bosa_tx_golden) */
	{BOSA_W(61),0xa2},	/* laser-on delay | settle -- the start-up sets it */
	{BOSA_W(62),0xfc}, {BOSA_W(63),0xfd}, {BOSA_W(64),0x02}, {BOSA_W(65),0x57},
	{BOSA_W(66),0xd0},
	{BOSA_W(67),0x80},	/* bit7 = APC hardware-servo enable */
	{BOSA_W(68),0x00}, {BOSA_W(69),0x00},
	{BOSA_W(70),0x3f},	/* bias-range bits [7:6] (read by the DDM path) */
	{BOSA_W(71),0xcc}, {BOSA_W(72),0x4d}, {BOSA_W(73),0x2a}, {BOSA_W(74),0x22},
	{BOSA_W(75),0x89}, {BOSA_W(76),0x85},
	{BOSA_REG_W77,BOSA_W77_BIAS_MAX_EN | BOSA_W77_MOD_MAX_EN | BOSA_W77_MOD_MAX_LOADIN},
	{BOSA_W(78),0x80}, {BOSA_W(79),0x3f}, {BOSA_REG_MAGIC_CODE,0x00}, {BOSA_REG_SW_VERSION,0x00},
	{BOSA_PAGE2(0x52),0x00}, {BOSA_REG_CONTROL1,0x00},
	{BOSA_REG_CONTROL2,0x4d},	/* TX_POW_CTL/ENLD_L/LOS_PIN_TRI */
	{BOSA_REG_CONTROL3,0x30},	/* CONTROL3: bit1 = fault-release strobe (re-arm path) */
	{BOSA_PAGE2(0x56),0x00}, {BOSA_PAGE2(0x57),0xf4}, {BOSA_REG_SW_INT_CODE,0x00}, {BOSA_REG_INT_MASK1,0xfe},
	{BOSA_PAGE2(0x5a),0xff}, {BOSA_PAGE2(0x5b),0x01}, {BOSA_PAGE2(0x5c),0x00}, {BOSA_PAGE2(0x5d),0xff},
	{BOSA_PAGE2(0x5e),0x00}, {BOSA_PAGE2(0x5f),0x02}, {BOSA_REG_FAULT_INHIBIT,0x00}, {BOSA_REG_FAULT_INHIBIT2,0x03},
	{BOSA_REG_SW_FAULT_INHIBIT1,0xff}, {BOSA_REG_SW_FAULT_INHIBIT2,0x07},
	{BOSA_REG_DAC_HB,0x43},	/* APD control (RX log "apd"; RX bring-up writes it too) */
	{BOSA_REG_DAC_LB,0x00}, {BOSA_REG_EXT_RSSI_LOW_TH,0xa0}, {BOSA_REG_EXT_RSSI_HIGH_TH,0xc0}, {BOSA_PAGE2(0x68),0x00},
	{BOSA_REG_RX_TH,0x08}, {BOSA_PAGE2(0x6a),0x10}, {BOSA_PAGE2(0x6b),0xe0}, {BOSA_PAGE2(0x6c),0xe0},
	{BOSA_PAGE2(0x6d),0xe0}, {BOSA_PAGE2(0x6e),0xff}, {BOSA_PAGE2(0x6f),0xf4}, {BOSA_PAGE2(0x70),0x84},
	{BOSA_PAGE2(0x71),0x82}, {BOSA_PAGE2(0x72),0x50}, {BOSA_REG_READY_DELAY,0x00}, {BOSA_REG_DDMI_W_LCT,0xff},
	{BOSA_REG_DDMI_W_HCT,0x00}, {BOSA_REG_DEBUG_CTL,0x10}, {BOSA_REG_DEBUG_SL1,0x00}, {BOSA_REG_DEBUG_SL2,0x00},
	{BOSA_REG_IMPD_TH_ORI,0xff}, {BOSA_PAGE2(0x7a),0x00}, {BOSA_PAGE2(0x7b),0x08},
	{BOSA_W(80),0xe9},	/* W80 TX backup/state (= bosa_tx_golden) */
	{BOSA_W(81),0x00}, {BOSA_W(82),0x00}, {BOSA_W(83),0x00}, {BOSA_W(84),0x00},
	{BOSA_W(85),0x01}, {BOSA_W(86),0x00}, {BOSA_W(87),0x88},
	{BOSA_W(88),0xf2},	/* W88 DSR TX APC set-point (= bosa_tx_golden) */
	{BOSA_PAGE2(0x85),0x00}, {BOSA_PAGE2(0x86),0x00}, {BOSA_PAGE2(0x87),0x08}, {BOSA_PAGE2(0x88),0x00},
	{BOSA_PAGE2(0x89),0x00}, {BOSA_PAGE2(0x8a),0x00}, {BOSA_PAGE2(0x8b),0x00}, {BOSA_PAGE2(0x8c),0x00},
	{BOSA_PAGE2(0x8d),0x00}, {BOSA_PAGE2(0x8e),0x00}, {BOSA_PAGE2(0x8f),0x00}, {BOSA_PAGE2(0x90),0x00},
	{BOSA_PAGE2(0x91),0x00}, {BOSA_PAGE2(0x92),0x08}, {BOSA_PAGE2(0x93),0x00}, {BOSA_PAGE2(0x94),0x00},
	{BOSA_PAGE2(0x95),0x00}, {BOSA_PAGE2(0x96),0x00}, {BOSA_PAGE2(0x97),0x00}, {BOSA_PAGE2(0x98),0x00},
	{BOSA_PAGE2(0x99),0x00}, {BOSA_PAGE2(0x9a),0x00}, {BOSA_PAGE2(0x9b),0x00}, {BOSA_PAGE2(0x9c),0x00},
	{BOSA_PAGE2(0x9d),0x00}, {BOSA_PAGE2(0x9e),0x00}, {BOSA_PAGE2(0x9f),0x00}, {BOSA_PAGE2(0xa0),0x00},
	{BOSA_PAGE2(0xa1),0x00}, {BOSA_PAGE2(0xa2),0x00}, {BOSA_PAGE2(0xa3),0x00}, {BOSA_PAGE2(0xa4),0x00},
	{BOSA_PAGE2(0xa5),0x00}, {BOSA_PAGE2(0xa6),0x00}, {BOSA_PAGE2(0xa7),0x08}, {BOSA_PAGE2(0xa8),0x00},
	{BOSA_PAGE2(0xa9),0x00}, {BOSA_PAGE2(0xaa),0x00}, {BOSA_PAGE2(0xab),0x00}, {BOSA_PAGE2(0xac),0x00},
	{BOSA_PAGE2(0xad),0x00}, {BOSA_PAGE2(0xae),0x00}, {BOSA_PAGE2(0xaf),0x08}, {BOSA_PAGE2(0xb0),0x00},
	{BOSA_PAGE2(0xb1),0x00}, {BOSA_PAGE2(0xb2),0x00}, {BOSA_PAGE2(0xb3),0x00}, {BOSA_PAGE2(0xb4),0x00},
	{BOSA_PAGE2(0xb5),0x00}, {BOSA_PAGE2(0xb6),0x00}, {BOSA_PAGE2(0xb7),0xca}, {BOSA_PAGE2(0xb8),0x00},
	{BOSA_PAGE2(0xb9),0x00}, {BOSA_PAGE2(0xba),0x00}, {BOSA_PAGE2(0xbb),0x00}, {BOSA_PAGE2(0xbc),0x00},
	{BOSA_PAGE2(0xbd),0x00}, {BOSA_PAGE2(0xbe),0x00}, {BOSA_PAGE2(0xbf),0x00}, {BOSA_PAGE2(0xc0),0x00},
	{BOSA_PAGE2(0xc1),0xfc}, {BOSA_PAGE2(0xc2),0x00}, {BOSA_PAGE2(0xc3),0x00}, {BOSA_PAGE2(0xc4),0x00},
	{BOSA_PAGE2(0xc5),0x02}, {BOSA_PAGE2(0xc6),0x00}, {BOSA_PAGE2(0xc7),0xe3}, {BOSA_PAGE2(0xc8),0x00},
	{BOSA_PAGE2(0xc9),0x00}, {BOSA_PAGE2(0xca),0x00}, {BOSA_PAGE2(0xcb),0x00}, {BOSA_PAGE2(0xcc),0x00},
	{BOSA_PAGE2(0xcd),0x00}, {BOSA_PAGE2(0xce),0x00}, {BOSA_PAGE2(0xcf),0x00}, {BOSA_PAGE2(0xd0),0x00},
	{BOSA_PAGE2(0xd1),0x00}, {BOSA_PAGE2(0xd2),0x00}, {BOSA_PAGE2(0xd3),0x00}, {BOSA_PAGE2(0xd4),0x00},
	{BOSA_PAGE2(0xd5),0x00}, {BOSA_PAGE2(0xd6),0x00}, {BOSA_PAGE2(0xd7),0x00}, {BOSA_PAGE2(0xd8),0x00},
	{BOSA_PAGE2(0xd9),0x00}, {BOSA_PAGE2(0xda),0x00}, {BOSA_PAGE2(0xdb),0x00}, {BOSA_PAGE2(0xdc),0x00},
	{BOSA_PAGE2(0xdd),0x00}, {BOSA_PAGE2(0xde),0x00}, {BOSA_PAGE2(0xdf),0x00}, {BOSA_PAGE2(0xe0),0x00},
	{BOSA_PAGE2(0xe1),0x00}, {BOSA_PAGE2(0xe2),0x00}, {BOSA_PAGE2(0xe3),0x00}, {BOSA_PAGE2(0xe4),0x00},
	{BOSA_PAGE2(0xe5),0x00}, {BOSA_PAGE2(0xe6),0x00}, {BOSA_PAGE2(0xe7),0x00}, {BOSA_PAGE2(0xe8),0x00},
	{BOSA_PAGE2(0xe9),0x00}, {BOSA_PAGE2(0xea),0x00}, {BOSA_PAGE2(0xeb),0x08}, {BOSA_PAGE2(0xec),0x00},
	{BOSA_PAGE2(0xed),0x00}, {BOSA_PAGE2(0xee),0x00}, {BOSA_PAGE2(0xef),0x00}, {BOSA_PAGE2(0xf0),0x00},
	{BOSA_PAGE2(0xf1),0x00}, {BOSA_PAGE2(0xf2),0x00}, {BOSA_PAGE2(0xf3),0x08}, {BOSA_PAGE2(0xf4),0x00},
	{BOSA_PAGE2(0xf5),0x00}, {BOSA_PAGE2(0xf6),0x00}, {BOSA_PAGE2(0xf7),0x00}, {BOSA_PAGE2(0xf8),0x00},
	{BOSA_PAGE2(0xf9),0x00}, {BOSA_PAGE2(0xfa),0x00}, {BOSA_PAGE2(0xfb),0x00}, {BOSA_PAGE2(0xfc),0x00},
	{BOSA_PAGE2(0xfd),0x00}, {BOSA_PAGE2(0xfe),0x08}, {BOSA_PAGE2(0xff),0x00},
	/* ---- page 3 (I2C slave 0x55): MCU control/status page ---- */
	{BOSA_R(0),0xd6}, {BOSA_R(1),0xca},
	{BOSA_R(2),0xa9},	/* ADC readout hi (polled by bosa_read_dd) */
	{BOSA_R(3),0x08},	/* ADC readout lo */
	{BOSA_R(4),0xc4}, {BOSA_R(5),0xe4}, {BOSA_R(6),0x78}, {BOSA_R(7),0x70},
	{BOSA_R(8),0xe5}, {BOSA_R(9),0xcd}, {BOSA_R(10),0xf8},
	/* 0x30b..0x325 not written: live MCU/APC-servo state sits here (R29
	 * 0x31d OFFK latch, R30 0x31e, ADC capture 0x320..0x322) -- left to the
	 * MCU */
	{BOSA_R(38),0x00}, {BOSA_R(39),0x00}, {BOSA_R(40),0x00}, {BOSA_R(41),0x08},
	{BOSA_R(42),0x00}, {BOSA_R(43),0x00}, {BOSA_R(44),0x00}, {BOSA_R(45),0x00},
	{BOSA_R(46),0x00}, {BOSA_R(47),0x00}, {BOSA_R(48),0x00}, {BOSA_R(49),0x00},
	{BOSA_R(50),0x00}, {BOSA_R(51),0x00}, {BOSA_R(52),0x00}, {BOSA_R(53),0x00},
	{BOSA_R(54),0x00}, {BOSA_R(55),0x00}, {BOSA_R(56),0x00}, {BOSA_R(57),0x00},
	{BOSA_R(58),0x00}, {BOSA_R(59),0x02}, {BOSA_R(60),0x00}, {BOSA_R(61),0x09},
	{BOSA_R(62),0x00}, {BOSA_R(63),0x00}, {BOSA_R(64),0x00}, {BOSA_R(65),0x00},
	{BOSA_R(66),0x00}, {BOSA_R(67),0x00}, {BOSA_R(68),0x00}, {BOSA_R(69),0x00},
	{BOSA_R(70),0x00}, {BOSA_R(71),0x00}, {BOSA_R(72),0x00}, {BOSA_R(73),0x00},
	{BOSA_R(74),0x00}, {BOSA_R(75),0x00}, {BOSA_R(76),0x00}, {BOSA_R(77),0x00},
	{BOSA_R(78),0x00}, {BOSA_R(79),0x00}, {BOSA_R(80),0x00}, {BOSA_R(81),0x00},
	{BOSA_R(82),0x00}, {BOSA_R(83),0x00}, {BOSA_R(84),0x00}, {BOSA_R(85),0x00},
	{BOSA_R(86),0x00}, {BOSA_R(87),0x00}, {BOSA_R(88),0x00}, {BOSA_R(89),0x00},
	{BOSA_R(90),0x00}, {BOSA_R(91),0x00}, {BOSA_R(92),0x00}, {BOSA_R(93),0x00},
	{BOSA_R(94),0x00}, {BOSA_R(95),0x00}, {BOSA_R(96),0x00}, {BOSA_R(97),0x00},
	{BOSA_R(98),0x00}, {BOSA_R(99),0x00}, {BOSA_R(100),0x00}, {BOSA_R(101),0x00},
	{BOSA_R(102),0x00}, {BOSA_R(103),0x00}, {BOSA_R(104),0x00}, {BOSA_R(105),0x00},
	{BOSA_R(106),0x00}, {BOSA_R(107),0x00}, {BOSA_R(108),0x00}, {BOSA_R(109),0x00},
	{BOSA_R(110),0x00}, {BOSA_R(111),0x00}, {BOSA_R(112),0x00}, {BOSA_R(113),0x00},
	{BOSA_R(114),0x00}, {BOSA_R(115),0x00}, {BOSA_R(116),0x00}, {BOSA_R(117),0x00},
	{BOSA_R(118),0x00}, {BOSA_R(119),0x00}, {BOSA_R(120),0x00}, {BOSA_R(121),0x00},
	{BOSA_R(122),0x00}, {BOSA_R(123),0x00}, {BOSA_R(124),0x00}, {BOSA_R(125),0x00},
	{BOSA_R(126),0x00}, {BOSA_R(127),0x00}, {BOSA_R(128),0x01}, {BOSA_R(129),0x01},
	{BOSA_R(130),0x04},	/* st1: read back once this image loads (cksum_err = bit5) */
	/* 0x383..0x38a not written: live status the runtime polls (status2
	 * 0x383, fault-service 0x389) */
	{BOSA_R(139),0x00}, {BOSA_R(140),0x00}, {BOSA_R(141),0x21}, {BOSA_R(142),0x00},
	{BOSA_R(143),0x00},
	{BOSA_REG_NUM,0x82},	/* BOSA_REG_NUM hi -- the image restores the chip id 0x8290 */
	{BOSA_REG_NUM + 1,0x90},	/* BOSA_REG_NUM lo */
	{BOSA_R(146),0x00}, {BOSA_R(147),0x00},
	{BOSA_REG_VID,0x01},	/* BOSA_REG_VID (0x0001) */
	{BOSA_R(149),0x00}, {BOSA_R(150),0x00}, {BOSA_R(151),0x00}, {BOSA_R(152),0x00},
	{BOSA_R(153),0x00},	/* bit0 = TOTAL_CHIP_RESET, left clear */
	{BOSA_R(154),0x00}, {BOSA_R(155),0x15}, {BOSA_R(156),0x00}, {BOSA_R(157),0x00},
	{BOSA_R(158),0x00},
	/* 0x39f (REG_LENGTH) intentionally not written */
	{BOSA_R(160),0x00}, {BOSA_R(161),0x00}, {BOSA_R(162),0x00}, {BOSA_R(163),0x02},
	{BOSA_R(164),0x00}, {BOSA_R(165),0x00}, {BOSA_R(166),0x00}, {BOSA_R(167),0x00},
	{BOSA_R(168),0x00}, {BOSA_R(169),0x00}, {BOSA_R(170),0x00}, {BOSA_R(171),0x00},
	{BOSA_R(172),0x00}, {BOSA_R(173),0x00}, {BOSA_R(174),0x00}, {BOSA_R(175),0x00},
	{BOSA_R(176),0x00}, {BOSA_R(177),0x00}, {BOSA_R(178),0x00}, {BOSA_R(179),0xb6},
	{BOSA_R(180),0x58}, {BOSA_R(181),0xf8}, {BOSA_R(182),0x01}, {BOSA_R(183),0x00},
	{BOSA_R(184),0x00}, {BOSA_R(185),0x00}, {BOSA_R(186),0x00}, {BOSA_R(187),0x00},
	{BOSA_R(188),0x00}, {BOSA_R(189),0x00}, {BOSA_R(190),0x00}, {BOSA_R(191),0x00},
	{BOSA_R(192),0x01}, {BOSA_R(193),0xa0}, {BOSA_R(194),0xac}, {BOSA_R(195),0x40},
	{BOSA_R(196),0x30}, {BOSA_R(197),0x00}, {BOSA_R(198),0x00}, {BOSA_R(199),0x00},
	{BOSA_R(200),0x00}, {BOSA_R(201),0x00}, {BOSA_R(202),0x00}, {BOSA_R(203),0x00},
	{BOSA_R(204),0x00}, {BOSA_R(205),0x14}, {BOSA_R(206),0x00}, {BOSA_R(207),0x00},
	{BOSA_R(208),0x00}, {BOSA_R(209),0x00}, {BOSA_R(210),0x00}, {BOSA_R(211),0x00},
	{BOSA_R(212),0x00}, {BOSA_R(213),0x00}, {BOSA_R(214),0x00}, {BOSA_R(215),0x00},
	{BOSA_R(216),0x00}, {BOSA_R(217),0x00}, {BOSA_R(218),0x00}, {BOSA_R(219),0x00},
	{BOSA_R(220),0x00}, {BOSA_R(221),0x00}, {BOSA_R(222),0x00}, {BOSA_R(223),0x00},
	{BOSA_R(224),0x00}, {BOSA_R(225),0x00}, {BOSA_R(226),0x00}, {BOSA_R(227),0x00},
	{BOSA_R(228),0x00}, {BOSA_R(229),0x00}, {BOSA_R(230),0x00}, {BOSA_R(231),0x00},
	{BOSA_R(232),0x44}, {BOSA_R(233),0x00}, {BOSA_R(234),0x00}, {BOSA_R(235),0x00},
	{BOSA_R(236),0x00}, {BOSA_R(237),0x00}, {BOSA_R(238),0x00}, {BOSA_R(239),0x00},
	{BOSA_R(240),0x00}, {BOSA_R(241),0x08}, {BOSA_R(242),0x00}, {BOSA_R(243),0x00},
	{BOSA_R(244),0x00}, {BOSA_R(245),0x00}, {BOSA_R(246),0x00}, {BOSA_R(247),0x00},
	{BOSA_R(248),0x00}, {BOSA_R(249),0x00}, {BOSA_R(250),0x00}, {BOSA_R(251),0x00},
	{BOSA_R(252),0x00}, {BOSA_R(253),0x00}, {BOSA_R(254),0x00}, {BOSA_R(255),0x00},
};

/* -> the number of refused writes (the caller refuses the laser on any). */
static unsigned int bosa_tx_enable(void)
{
	unsigned int failed = 0;
	int i;

	/* Load the A4 register image (0x200-BOSA_W(80)) + base/control */
	for (i = 0; i < ARRAY_SIZE(bosa_init_golden); i++)
		failed += bosa_write_reg(bosa_init_golden[i].reg, bosa_init_golden[i].val) != 0;
	mdelay(2);
	pr_info("luna-gpon: A4 image loaded: st1=0x%02x(cksum_err=%d) st2=0x%02x\n",
		bosa_read_reg(0x382) & 0xff,
		!!(bosa_read_reg(0x382) & 0x20), bosa_read_reg(0x383) & 0xff);

	for (i = 0; i < ARRAY_SIZE(bosa_tx_golden); i++)
		failed += bosa_write_reg(bosa_tx_golden[i].reg, bosa_tx_golden[i].val) != 0;
	mdelay(10);
	pr_info("luna-gpon: BOSA TX/laser config %s (bias=0x%02x mod=0x%02x w46=0x%02x w48=0x%02x)\n",
		(bosa_not_8290b || bosa_id_num != 0x8290) ? "NOT APPLIED (writes refused)"
							  : "applied",
		bosa_read_reg(0x236) & 0xff, bosa_read_reg(0x237) & 0xff,
		bosa_read_reg(0x22e) & 0xff, bosa_read_reg(0x230) & 0xff);
	if (failed)
		pr_err("luna-gpon: BOSA register image: %u of %zu writes refused\n", failed,
		       ARRAY_SIZE(bosa_init_golden) + ARRAY_SIZE(bosa_tx_golden));
	return failed;
}

/* Set once the cold ignition has run, so the periodic fault-service (driven from
 * the GPON FSM timer) only touches the laser after DIGITAL_POWER_ON. */
int bosa_laser_up;
int luna_laser_restrobe_owed;	/* each O3 entry */

/* Re-issue the 0x23d strobe over the DAC codes the shadow registers hold now,
 * the shape that recovered a post-O5-deactivation "Laser out" (sec 337). Caller
 * holds bosa_lock. */
void luna_laser_restrobe(void)
{
	int bias = bosa_read_reg(0x236), mod = bosa_read_reg(0x237);
	int lo = bosa_read_reg(0x238), ctl = bosa_read_reg(0x23d);
	struct { u16 reg; int val; } seq[] = {
		{ 0x23d, ctl & ~0x80 }, { 0x236, bias }, { 0x238, lo }, { 0x23d, ctl | 0x80 },
		{ 0x23d, ctl & ~0x80 }, { 0x237, mod }, { 0x238, lo }, { 0x23d, ctl | 0x80 },
	};
	unsigned int i, failed = 0;

	if (bias < 0 || mod < 0 || lo < 0 || ctl < 0) {
		luna_log("laser re-strobe skipped: DAC shadow unreadable (0x236=%d 0x237=%d 0x238=%d 0x23d=%d)\n",
			 bias, mod, lo, ctl);
		return;
	}
	for (i = 0; i < ARRAY_SIZE(seq); i++)
		failed += bosa_write_reg(seq[i].reg, seq[i].val) != 0;
	if (failed)
		luna_log("laser re-strobe: %u/%zu BOSA writes failed\n", failed, ARRAY_SIZE(seq));
}

/* Once the start-up ran the FSU, the worker (50 ms) asks the MCU whether it
 * settled (0x24d=0xb0, then 0x31d[5:2] all set) and then stops it as stock's
 * steady state holds it (0x20e b7=0, 0x27c b4=0), within LASER_FSU_POLLS. */
#define LASER_FSU_POLLS	200
int laser_fsu_polls;	/* > 0: FSU running, polls left */
int laser_fsu_latched;

void luna_laser_fsu_poll(void)
{
	int r = bosa_write_reg(BOSA_REG_W77, 0xb0);

	r = r ? r : bosa_read_reg(BOSA_REG_R29);
	if (r >= 0 && (r & 0x3c) == 0x3c) {
		int fsu = bosa_read_reg(0x20e), ctl = bosa_read_reg(BOSA_W(80));

		laser_fsu_polls = 0;
		r = fsu < 0 ? fsu : ctl < 0 ? ctl : bosa_write_reg(0x20e, fsu & 0x7f);
		r = r ? r : bosa_write_reg(BOSA_W(80), ctl & ~0x10);
		laser_fsu_latched = !r;
		luna_log("laser FSU settled (0x31d[5:2]=0xf): stop %s (%d)\n", r ? "FAILED" : "done", r);
		return;
	}
	if (r < 0)
		luna_log("laser FSU poll: BOSA access failed (%d)\n", r);
	if (!--laser_fsu_polls)
		luna_log("laser FSU NOT settled after %d polls (last 0x31d=%d): left running\n",
			 LASER_FSU_POLLS, r);
}

/* The laser start-up, run once per boot when the provisioning hands this unit's
 * parameter block (rtl8290b_startup_logic.h) to laser_param: the register image,
 * then the start-up the block drives. Until then, or when it is refused, the
 * laser stays off and activation refuses (luna_activate_locked). */
static u8 laser_block[RTL8290B_PARAM_LEN];
struct rtl8290b_startup_res laser_startup_res = { .err = -ENODATA };

static int luna_su_rd(void *ctx, u16 reg, u8 *val)
{
	int r = bosa_read_reg(reg);

	(void)ctx;
	if (r < 0)
		return r;
	*val = r;
	return 0;
}

static int luna_su_wr(void *ctx, u16 reg, u8 val)
{
	(void)ctx;
	return bosa_write_reg(reg, val);
}

static void luna_su_delay(void *ctx, unsigned int us)
{
	(void)ctx;
	usleep_range(us, us + us / 8);
}

static const struct rtl8290b_io luna_su_io = {
	.rd = luna_su_rd, .wr = luna_su_wr, .delay_us = luna_su_delay,
};

static int laser_param_set(const char *val, const struct kernel_param *kp)
{
	struct rtl8290b_startup_res *res = &laser_startup_res;
	size_t n = strcspn(val, "\n");
	int ret;

	(void)kp;
	if (n != 2 * RTL8290B_PARAM_LEN || hex2bin(laser_block, val, RTL8290B_PARAM_LEN)) {
		pr_err("luna-gpon: laser_param refused: want %u hex bytes, got %zu chars; laser stays off\n",
		       RTL8290B_PARAM_LEN, n);
		return -EINVAL;
	}
	mutex_lock(&bosa_lock);
	if (!bosa_regs_live() || skip_bosa || laser_off) {
		ret = -ENODEV;
		goto out;
	}
	if (bosa_laser_up) {
		ret = -EBUSY;	/* one start-up per boot: never re-run under a live laser */
		goto out;
	}
	/* The whole block is checked before the first write; a refusal or a bus
	 * failure leaves bosa_laser_up 0, so activation refuses and TX_DISABLE holds. */
	ret = rtl8290b_startup(NULL, laser_block, RTL8290B_PARAM_LEN, res);
	if (!ret && bosa_tx_enable())
		ret = res->err = -EIO;
	if (!ret)
		ret = rtl8290b_startup(&luna_su_io, laser_block, RTL8290B_PARAM_LEN, res);
	if (ret) {
		pr_err("luna-gpon: laser start-up refused: err=%d param=0x%02x reg=0x%03x bus %u/%u failed; laser off\n",
		       ret, res->param, res->reg, res->failed, res->accesses);
		goto out;
	}
	bosa_laser_up = 1;
	laser_fsu_polls = res->fsu_on ? LASER_FSU_POLLS : 0;
	pr_info("luna-gpon: laser start-up from this unit's block: iavg=0x%02x loop=%u 0x31d=%*phN bus %u/0 failed\n",
		laser_block[0x1a], rtl8290b_loop_mode_of(bosa_get_field(0x27c, 0xff)),
		RTL8290B_STARTUP_WALKS, res->r29, res->accesses);
out:
	mutex_unlock(&bosa_lock);
	return ret;
}

static int laser_param_get(char *buf, const struct kernel_param *kp)
{
	const struct rtl8290b_startup_res *res = &laser_startup_res;

	(void)kp;
	return sysfs_emit(buf, "err=%d param=0x%02x reg=0x%03x accesses=%u failed=%u up=%d\n",
			  res->err, res->param, res->reg, res->accesses, res->failed, bosa_laser_up);
}

static const struct kernel_param_ops laser_param_ops = {
	.set = laser_param_set,
	.get = laser_param_get,
};
module_param_cb(laser_param, &laser_param_ops, NULL, 0644);
MODULE_PARM_DESC(laser_param, "this unit's RTL8290B parameter block, 150 bytes of rtl8290b.data at 1400 as hex: runs the laser start-up once");

/* The in-service bias/modulation re-centring from the same block, polled by the
 * optical worker under bosa_lock; outside O5 it is disarmed. */
struct rtl8290b_ibim laser_ibim;

void luna_laser_ibim_poll(bool in_o5)
{
	int was = laser_ibim.err;

	BOSA_8290B_ONLY();
	rtl8290b_ibim_poll(&luna_su_io, laser_block, RTL8290B_PARAM_LEN, &laser_ibim,
			   jiffies_to_msecs(jiffies), in_o5);
	if (laser_ibim.err != was)
		luna_log("laser re-centring: err=%d (was %d) reg=0x%03x bias=%u mod=%u uA, bus %u/%u failed\n",
			 laser_ibim.err, was, laser_ibim.reg, laser_ibim.bias_ua, laser_ibim.mod_ua,
			 laser_ibim.failed, laser_ibim.accesses);
}
static u32 bosa_maint_faults;		/* recovery attempts (see the print below) */
#define BOSA_MAINT_NONE		0xffffffffu
static u32 bosa_maint_last = BOSA_MAINT_NONE;	/* last (0x383,0x389,R30) printed */
static u32 bosa_maint_since;		/* fault count when that state began */
static u32 bosa_stat_ticks;		/* heartbeat counter for the live status log */

/* Laser fault re-arm -- the BOSA "light re-arm" path for a recoverable fault: TX power control and
 * laser-diode VDD on in CONTROL2, then pulse CONTROL3 bit1 (UNDER_RX_OVER_POWER_RELEASE) 1 -> 500
 * us -> 0 */
static void bosa_fault_rearm(void)
{
	bosa_set_bit(BOSA_REG_CONTROL2, 2, 1);		/* CONTROL2 TX_POW_CTL: re-enable TX drv */
	bosa_set_bit(BOSA_REG_CONTROL2, 3, 1);		/* CONTROL2 ENLD_L: re-enable laser-diode */
	bosa_set_bit(0x255, 1, 1);		/* CONTROL3 release strobe: assert */
	udelay(500);				/* 500us release-strobe settle */
	bosa_set_bit(0x255, 1, 0);		/* de-assert: 1->500us->0 clears latch */
	bosa_set_field(BOSA_REG_CONTROL2, 0x80, 0x00);	/* clear soft TX-disable (bit7) -> emit */
}

/* One laser-maintenance pass: poll the BOSA INT/fault status every ~50 ms and re-arm on a
 * recoverable fault. */
void bosa_laser_maint(void)
{
	int s2 = bosa_read_reg(0x383);
	int fs = bosa_read_reg(0x389);

	if (s2 < 0 || fs < 0)
		return;				/* I2C glitch — retry next tick */

	/* Live laser-state heartbeat (~every 2.5s) — bring-up visibility into whether
	 * the laser actually emits (mpd != 0) and holds bias once the FSM is in O3 and
	 * bursting upstream. EN_L = W4/0x204 bit4 (laser booster output enable). */
	if (trace && (bosa_stat_ticks++ % 50) == 0)
		luna_log("laser stat: 0x383=0x%02x 0x389=0x%02x R30=0x%02x bias=0x%02x mod=0x%02x mpd=%02x/%02x EN_L=%d state=O%u\n",
			s2 & 0xff, fs & 0xff, bosa_read_reg(0x31e) & 0xff,
			bosa_read_reg(0x236) & 0xff, bosa_read_reg(0x237) & 0xff,
			bosa_read_reg(0x320) & 0xff, bosa_read_reg(0x321) & 0xff,
			!!(bosa_read_reg(0x204) & 0x10), gpon_fsm_state);

	if (s2 & BIT(5))
		return;				/* STATUS_2 b5 DEBUG_MODE — BOSA wedged, don't poke */
	if (!(fs & 0xd1))
		return;				/* healthy: react only to genuine 0x389 TX-kill,
					 * not the benign aggregate 0x383 b4 (always set in
					 * the B-flow; re-arming on it tips the BOSA into
					 * DEBUG_MODE). */

	/*
	 * PRINT ON CHANGE, NOT EVERY 32nd TIME -- the count-based limit that was here
	 * is MEASURED to be useless. On the G24W 2026-08-31 this line came out every
	 * 3.22 s for 21 HOURS, so the fault path fires ~10 times a second and
	 * one-in-32 still floods. The cost was the WHOLE log: `dmesg | wc -l` was
	 * 1542 and the grep count for this message was ALSO 1542, with its oldest
	 * entry at t=72138 s on a board up 77087 s -- boot, probe, every other driver
	 * and whatever the GPON stack said about WHY the laser was faulting had all
	 * been evicted by the report of the fault.
	 * On-change loses nothing: every one of those 1542 lines was identical, so
	 * the new form emits ONE line for that whole run and carries the suppressed
	 * count -- strictly more informative than the flood it replaces.
	 */
	{
		u32 r30 = bosa_read_reg(0x31e) & 0xff;
		u32 now = ((s2 & 0xff) << 16) | ((fs & 0xff) << 8) | r30;

		bosa_maint_faults++;
		if (now != bosa_maint_last) {
			luna_log("laser maint re-arm (0x383=0x%02x 0x389=0x%02x R30=0x%02x)%s\n",
				s2 & 0xff, fs & 0xff, r30,
				bosa_maint_last == BOSA_MAINT_NONE ? "" :
				" [state changed]");
			if (bosa_maint_last != BOSA_MAINT_NONE)
				luna_log("... the previous laser-maint state held for %u re-arm(s)\n",
					bosa_maint_faults - bosa_maint_since);
			bosa_maint_last = now;
			bosa_maint_since = bosa_maint_faults;
		}
	}
	bosa_fault_rearm();
}

void __init bosa_probe(void)
{
	int hb  = bosa_read_reg(BOSA_REG_NUM);
	int lb  = bosa_read_reg(BOSA_REG_NUM + 1);
	int vid = bosa_read_reg(BOSA_REG_VID);
	/* A SILENT RTL8290B REGISTER MAP IS NOT A SILENT BUS, AND THIS USED TO RETURN HERE
	 * (repaired 2026-09-12). */
	bool id_answered = (hb >= 0 && lb >= 0 && vid >= 0);

	if (id_answered) {
		bosa_id_num = (hb << 8) | lb;
		bosa_id_vid = vid;

		/* Read the RX-path registers (read-only): RX power-down, SD-pin tristate, and the
		 * live RX loss-of-signal status. */
		bosa_w41     = bosa_read_reg(BOSA_REG_W41);
		bosa_ctrl2   = bosa_read_reg(BOSA_REG_CONTROL2);
		bosa_status2 = bosa_read_reg(BOSA_REG_STATUS2);
	} else {
		pr_warn("luna-gpon: the RTL8290B register map did not answer (hb=%d lb=%d vid=%d; -EIO is %d). That is the EXPECTED result for a module that is not an RTL8290B, so on its own it identifies NOTHING -- asking SFF-8472 at slave 0x50 what this module IS.\n",
			hb, lb, vid, -EIO);
	}

	/* An "UNEXPECTED" id used to be logged and then ignored. */
	if (bosa_id_num != 0x8290) {
		int ident = bosa_i2c_read8(0x50, 0);
		int extid = bosa_i2c_read8(0x50, 1);
		int conn  = bosa_i2c_read8(0x50, 2);
		int br    = bosa_i2c_read8(0x50, 12);
		int raw[16];
		char vend[17];
		char part[17];
		int k;

		for (k = 0; k < 16; k++)
			raw[k] = bosa_i2c_read8(0x50, 20 + k);
		bosa_sff_text(vend, raw, 16);
		for (k = 0; k < 16; k++)
			raw[k] = bosa_i2c_read8(0x50, 40 + k);
		bosa_sff_text(part, raw, 16);
		/* Three-outcome identity decision, hoisted: the module's own NAME outranks the mere
		 * presence of an SFF-8472 page (the inversion that cost the G24W days. */
		if (ident < 0 && !id_answered) {
			pr_warn("luna-gpon: BOSA identity probes FAILED: RTL8290B map silent AND SFF-8472 A0 at slave 0x50 silent (ident=%d). ⚠ A2 (slave 0x51) WAS NOT ASKED, and that is where a Semtech GN2xL9x answers -- so this is NOT evidence the I2C bus is down and must not be read as such.\n",
				ident);
			goto id_done;
		}

		switch (bosa_module_classify(ident, extid, vend, part)) {
		case BOSA_MODULE_NAMED_OURS:
			pr_info("luna-gpon: optical module identifies itself as vendor='%s' part='%s' -- RTL8290B register path stays ENABLED (the SFF-8472 page says WHAT it is; merely HAVING one never meant it was foreign)\n",
				vend, part);
			break;
		case BOSA_MODULE_FOREIGN:
			bosa_not_8290b = true;
			pr_warn("luna-gpon: optical module is NOT an RTL8290B -- SFF-8472 A0 ident=0x%02x extid=0x%02x connector=0x%02x br=%d00MBd vendor='%s'. RTL8290B register writes are now REFUSED; DDM must come from A2 (slave 0x51) bytes 104/105, not the analog banks.\n",
				ident, extid, conn, br, vend);
			break;
		case BOSA_MODULE_COULD_NOT_TELL:
		default:
			pr_warn("luna-gpon: BOSA id 0x%04x is not 0x8290 and SFF-8472 A0 did not identify it either (ident=%d) -- leaving the RTL8290B path enabled; this is 'could not tell', not 'it is an 8290B'\n",
				bosa_id_num, ident);
			break;
		}
	}

id_done:
	/* AN UNREAD REGISTER IS NOT A REGISTER READING 0xff. When the map never
	 * answered, `bosa_w41`/`ctrl2`/`status2` still hold their -1 sentinels, and
	 * masking those with 0xff would print rxpwdn=1 los_tri=1 rx_los=1 -- three
	 * confident bits about an RX path nobody sampled. Say COULD NOT ASK. */
	if (!id_answered) {
		pr_info("luna-gpon: BOSA identity NOT ESTABLISHED -- the RTL8290B map is silent, so num/vid and the w41/ctrl2/status2 RX bits were never read and are NOT reported. RTL8290B register writes stay REFUSED.\n");
		return;
	}
	pr_info("luna-gpon: BOSA RTL8290B num=0x%04x vid=0x%02x %s | w41=0x%02x(rxpwdn=%d) ctrl2=0x%02x(los_tri=%d) status2=0x%02x(rx_los=%d)\n",
		bosa_id_num, bosa_id_vid,
		(bosa_id_num == 0x8290) ? "detected" : "UNEXPECTED",
		bosa_w41 & 0xff, (bosa_w41 >> 4) & 1,
		bosa_ctrl2 & 0xff, (bosa_ctrl2 >> 6) & 1,
		bosa_status2 & 0xff, (bosa_status2 >> 2) & 1);
	if (bosa_id_num == 0x8290 && !IS_ENABLED(CONFIG_GPON_OPTIC_RTL8290B))
		pr_err("luna-gpon: an RTL8290B answers, but its support is not built (CONFIG_GPON_OPTIC_RTL8290B): nothing written, laser stays off\n");
}
