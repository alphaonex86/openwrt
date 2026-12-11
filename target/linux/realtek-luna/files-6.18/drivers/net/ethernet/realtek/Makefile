# SPDX-License-Identifier: GPL-2.0-only
#
# Makefile for the Realtek network device drivers.
#
# realtek-luna: Linux 6.18's file plus the Luna GPON/ETH wiring (a browsable overlay, not a patch).
# The shared GPON core and hoisted-logic headers resolve through $(srctree) (same spelling as cortina).
ccflags-y += -I$(srctree)/drivers/net/gpon
ccflags-y += -I$(srctree)/drivers/net/flowcore
ccflags-y += -I$(srctree)/drivers/net/ponvirt


# OMCI capacities come from CONFIG_LUNA_GPON in the common header: the NIC and the responder share one ABI.
obj-$(CONFIG_RTL9602C_ETH) += rtl9602c_eth.o luna_gmac_inherit.o
obj-$(CONFIG_LUNA_GPON) += luna-gpon.o luna_ponmac.o
# one module (luna_gpon bootargs keep their name), split by responsibility
luna-gpon-y := luna_gpon.o luna_gpon_led.o luna_gpon_optic.o luna_gpon_datapath.o
obj-$(CONFIG_LUNA_ETH) += luna_eth_switch.o luna_gmac_inherit.o
obj-$(CONFIG_LUNA_ETH_MIB) += luna_eth_mib.o
obj-$(CONFIG_LUNA_LOOP) += luna_loop.o
# The datapath hot path keeps -O2 under the -Os kernel.
CFLAGS_rtl9602c_eth.o += -O2
CFLAGS_luna_gpon.o += -O2
CFLAGS_luna_gpon_led.o += -O2
CFLAGS_luna_gpon_optic.o += -O2
CFLAGS_luna_gpon_datapath.o += -O2
CFLAGS_luna_eth_switch.o += -O2
CFLAGS_luna_ponmac.o += -O2
obj-$(CONFIG_8139CP) += 8139cp.o
obj-$(CONFIG_8139TOO) += 8139too.o
obj-$(CONFIG_ATP) += atp.o
r8169-y += r8169_main.o r8169_firmware.o r8169_phy_config.o
r8169-$(CONFIG_R8169_LEDS) += r8169_leds.o
obj-$(CONFIG_R8169) += r8169.o
obj-$(CONFIG_RTASE) += rtase/
