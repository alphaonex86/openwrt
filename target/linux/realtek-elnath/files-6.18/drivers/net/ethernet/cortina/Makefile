# SPDX-License-Identifier: GPL-2.0
# Makefile for the Cortina Gemini network device drivers.

# The shared GPON core and hoisted-logic headers resolve through $(srctree) (same spelling as luna).
ccflags-y += -I$(srctree)/drivers/net/gpon
ccflags-y += -I$(srctree)/drivers/net/flowcore

obj-$(CONFIG_GEMINI_ETHERNET) += gemini.o
obj-$(CONFIG_CORTINA_NI) += cortina_ni.o
cortina_ni-y := cortina-ni.o cortina-ni-tx.o cortina-ni-rx.o cortina-ni-ethtool.o \
	cortina-ni-leds.o cortina-ni-qmmon.o
cortina_ni-$(CONFIG_CORTINA_NI_XFI) += cortina-ni-xfi.o
cortina_ni-$(CONFIG_CORTINA_NI_RTL8277C) += cortina-ni-te.o cortina-ni-l2flow.o cortina-ni-mirror.o
# L3FE main-hash flow engine (nf_flow_table HW offload backend)
cortina_ni-$(CONFIG_CORTINA_NI_FLOWOFFLOAD) += cortina-ni-flowoffload.o \
	cortina-l3fe.o cortina-l3fe-aging.o cortina-l3fe-tunnel.o
cortina_ni-$(CONFIG_CORTINA_NI_PTP) += cortina-ni-ptp.o
obj-$(CONFIG_CORTINA_GPON) += cortina_gpon.o
cortina_gpon-y := cortina-gpon.o cortina-gpon-bosa.o
cortina_ni-$(CONFIG_CORTINA_NI_RTL8277C) += cortina-ni-gphy.o
