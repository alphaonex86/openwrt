# SPDX-License-Identifier: GPL-2.0-only

ARCH:=aarch64
SUBTARGET:=rtl8277c
BOARD:=realtek-elnath
BOARDNAME:=Realtek RTL8277C Cortex-A55
KERNELNAME:=Image dtbs
FEATURES+=olt

define Target/Description
	Build firmware images for the Realtek RTL8277C ("Taurus") GPON OLT SoC: four ARM Cortex-A55 (aarch64) on
	the same Cortina-Access core and peripherals as the RTL9607F, GICv3, SPI-NAND. Its vendor U-Boot boots a
	FIT (lzma kernel + DTB) from a UBI bank; ours takes the bank the unit does not boot.
endef
