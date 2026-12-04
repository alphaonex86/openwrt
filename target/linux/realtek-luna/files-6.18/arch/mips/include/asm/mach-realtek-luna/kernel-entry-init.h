/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: FAMILY */
/* Stop the boot loader's GMAC0 RX DMA before .bss, which may cover its ring, is cleared; keep IO_CMD/IO_CMD1. */
	.macro	kernel_entry_setup
	li	t0, 0xb8000600			/* SOC_IP_SEL: IPSEL_GMAC0 off = no DMA */
	lw	t1, 0(t0)
	andi	t1, t1, 0x2
	beqz	t1, 1f
	 nop
	li	t0, 0xb8013434			/* GMAC0 R_IO_CMD, R_IO_CMD1 at +4 */
	lw	t1, 0(t0)
	lw	t2, 4(t0)
	PTR_LA	t3, luna_gmac_entry_io_cmd
	sw	t1, 0(t3)
	sw	t2, 4(t3)
	sw	zero, 0(t0)
	sw	zero, 4(t0)
1:
	.endm
	.macro	smp_slave_setup
	.endm
