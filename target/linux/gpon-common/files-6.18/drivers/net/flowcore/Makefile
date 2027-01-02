# SPDX-License-Identifier: GPL-2.0-only
# drivers/net/flowcore: the hardware-decoupled half of flow offload and the hoisted pure logic,
# each object gated on the same symbol as the shell it serves (no foreign code in an image).
obj-y += flowcore_hash.o
obj-$(CONFIG_LAN_LOOP) += lan_loop.o

# cg_sn_parse wraps the core's gpon_sn_parse().
ccflags-y += -I$(srctree)/drivers/net/gpon
obj-$(CONFIG_CORTINA_GPON) += cortina_gpon_logic.o
obj-$(CONFIG_CORTINA_NI) += cortina_ni_rx_logic.o cortina_ni_tx_logic.o
obj-$(CONFIG_CORTINA_NI_FLOWOFFLOAD) += cortina_ni_flowoffload_logic.o \
	cortina_l3fe_logic.o cortina_l3fe_tunnel_logic.o flow_tunnel.o
# the RTL8277C socket flower offload (CRC, way-pick); FLOWOFFLOAD excludes that SoC
obj-$(CONFIG_CORTINA_NI_RTL8277C) += cortina_ni_flowoffload_logic.o
obj-$(CONFIG_LUNA_GPON) += luna_gpon_logic.o
obj-$(CONFIG_GPON_OPTIC_RTL8290B) += rtl8290b_cal_logic.o rtl8290b_startup_logic.o
obj-$(CONFIG_RTL9602C_ETH) += rtl9602c_l34_logic.o
# Under BOTH Luna Ethernet gates: taroko sets only RTL9602C_ETH, interaptiv only LUNA_ETH.
obj-$(CONFIG_RTL9602C_ETH) += luna_gmac_logic.o
obj-$(CONFIG_LUNA_ETH) += luna_gmac_logic.o
obj-$(CONFIG_LUNA_ETH) += luna_flow_logic.o

# BOSA calibration sequences and their shared executor, per declared optic part.
obj-$(CONFIG_GPON_OPTIC_GN25L95) += gn25l95_cal_logic.o
obj-$(CONFIG_GPON_OPTIC_UX3320) += gn25l95_cal_logic.o ux3320_cal_logic.o

# The OMCI VLAN model's install half, gated on each family's GPON symbol (the OMCI side calls it).
obj-$(CONFIG_CORTINA_GPON) += cortina_vlan_install.o
