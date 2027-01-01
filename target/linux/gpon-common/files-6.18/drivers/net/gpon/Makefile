# SPDX-License-Identifier: GPL-2.0-only
# drivers/net/gpon: the GPON protocol core common to every target (MIPS-BE, ARM64-LE, x86 host tests).
# Core tier only: no MMIO, clock, lock, allocator or device pointer ("THE THREE TIERS" in gpon_common.h).
# A .c here is either built below or listed as `# gpon-pending: <name>.o -- <reason>` (build_wiring_guard.py W4).

# -O2 beats the kernel-wide -Os (the last -O wins); build_wiring_guard.py W3.o2 matches this line literally.
ccflags-y += -O2

obj-y += gpon_ddm.o
obj-y += gpon_sn.o
obj-y += gpon_hwaddr.o
obj-y += gpon_range_gate.o
obj-y += gpon_gem_us.o
obj-y += gpon_omci_core.o
obj-y += gpon_omci_me.o
obj-y += gpon_omci_trace.o

# Protocol diagnostics, one CONFIG_GPON_*_DIAG each (cost and default in Kconfig).
obj-$(CONFIG_GPON_PLOAM_DIAG) += gpon_ploam_diag.o
obj-$(CONFIG_GPON_OMCI_DIAG) += gpon_omci_diag.o
obj-$(CONFIG_GPON_GEM_DIAG) += gpon_gem_diag.o
obj-$(CONFIG_GPON_OLT_DIAG) += gpon_olt_diag.o

# What an ONU shell shows of its control plane: /proc/gpon_log, /proc/gpon_timing, gponmon0.
obj-$(CONFIG_GPON_ONU_LOG) += gpon_log.o gpon_mon.o gpon_timing.o

# G.984.3 PLOAM activation FSM (O1..O7).
obj-y += gpon_ploam.o

# The spent recovery budget's policy, for every watch.
obj-y += gpon_watch_spent.o
CFLAGS_gpon_watch_spent.o += -I$(srctree)/drivers/net/flowcore

# A bring-up expressed as data, and its interpreter (delays are injected ops).
obj-$(CONFIG_GPON_REGSEQ) += gpon_regseq.o

# The OLT role: only an OLT target selects it.
obj-$(CONFIG_GPON_OLT_ROLE) += gpon_olt_ploam.o
obj-$(CONFIG_GPON_OLT_ROLE) += gpon_olt_omci.o
obj-$(CONFIG_GPON_OLT_ROLE) += gpon_olt_hgu.o
obj-$(CONFIG_GPON_OLT_ROLE) += gpon_olt_platform.o
obj-$(CONFIG_GPON_OLT_ROLE) += gpon_olt_port.o
obj-$(CONFIG_GPON_OLT_ROLE) += gpon_olt_upgrade.o
obj-$(CONFIG_GPON_OLT_MAC) += gpon_olt_mac.o
obj-$(CONFIG_GPON_OLT_MAC) += gpon_olt_pon.o
obj-$(CONFIG_GPON_OLT_NODE) += gpon_olt_node.o gpon_olt_node_net.o gpon_olt_pon.o
obj-$(CONFIG_RTL8277C_NODE) += rtl8277c_node.o rtl8277c_node_boot.o
obj-$(CONFIG_GPON_OLT_ZTE) += gpon_olt_zte.o
obj-$(CONFIG_ZX279200) += zx279200.o
CFLAGS_zx279200.o += -I$(srctree)/drivers/net/flowcore
CFLAGS_gpon_olt_pon.o += -I$(srctree)/drivers/net/flowcore
CFLAGS_gpon_olt_node_net.o += -I$(srctree)/drivers/net/flowcore

# Flow offload (uses Linux's flow-offload API, so gated: a board with no engine carries none of it).
obj-$(CONFIG_GPON_FLOW_OFFLOAD) += gpon_flow.o
obj-$(CONFIG_GPON_FLOW_OFFLOAD) += gpon_flow_offload.o
obj-$(CONFIG_GPON_FLOW_DIAG) += gpon_flow_diag.o

# The router edge read from the live kernel, built only for a driver that calls it.
obj-$(CONFIG_GPON_EDGE) += gpon_edge.o
# gpon0 over a data GEM port the CPU sees as frames (a MAC whose accelerator is not ported yet).
obj-$(CONFIG_GPON_SOFT_WAN) += gpon_soft_wan.o
obj-$(CONFIG_GPON_OPTICS_I2C) += gpon_optics_i2c.o
