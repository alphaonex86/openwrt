# SPDX-License-Identifier: GPL-2.0-only
#
# Per-board image definitions for the rtl8277c subtarget.

define Device/hsgq_g01
  DEVICE_VENDOR := HSGQ
  DEVICE_MODEL := G01
  DEVICE_DTS := rtl8277c_g01
  DEVICE_DTS_DIR := $(DTS_DIR)/realtek-elnath
  SOC := rtl8277c
  # the stock FIT's kernel load address
  KERNEL_LOADADDR := 0x00000000
  # a bank of the vendor's UBI: ubi_k0/k1 6200k, ubi_r0/r1 25668k; check-size fails the BUILD
  KERNEL_SIZE := 6200k
  IMAGE_SIZE := 25668k
  IMAGES := kernel.bin rootfs.bin sysupgrade.bin
  IMAGE/kernel.bin := append-kernel | check-size $$(KERNEL_SIZE)
  IMAGE/rootfs.bin := append-rootfs | check-size
  # the same UBI bank pair as the X400AXF: lib/upgrade/platform.sh updates the running bank in place
  IMAGE/sysupgrade.bin := sysupgrade-tar | append-metadata
endef
TARGET_DEVICES += hsgq_g01
