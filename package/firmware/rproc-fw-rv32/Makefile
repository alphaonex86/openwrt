#
# SPDX-License-Identifier: GPL-2.0-only
#
# Our own bare-metal firmware for RV32 cores run by remoteproc; one image per SoC (its RAM window, its name).
# Its compiler is the host package rv32-elf-gcc.
#
include $(TOPDIR)/rules.mk
include $(INCLUDE_DIR)/kernel.mk

PKG_NAME:=rproc-fw-rv32
PKG_RELEASE:=1
PKG_LICENSE:=GPL-2.0-only
PKG_BUILD_DEPENDS:=rv32-elf-gcc/host
PKG_FILE_DEPENDS:=$(TOPDIR)/package/firmware/rv32-elf-gcc

include $(INCLUDE_DIR)/package.mk

RV_CROSS:=$(STAGING_DIR_HOSTPKG)/riscv32-elf/bin/riscv32-unknown-elf-

define Package/cortina-pe-fw
  SECTION:=firmware
  CATEGORY:=Firmware
  TITLE:=RTL9607F packet-engine firmware (WiFi offload)
  DEPENDS:=@(TARGET_realtek_elnath_rtl9607f||TARGET_realtek_elnath_virt)
endef

# RTL9607F packet engine: PE address 0 = the start of its 0x80000-byte DRAM carve-out. CSR 0x7c3 holds one
# attribute nibble per 512 MiB region (8 = uncached): stock's 0x81881111 with region 0 uncached, since the host
# reads the status and trace there and this firmware does no cache maintenance (lab, 2026-12-17).
CORTINA_PE:=FW=cortina-pe RAM_SIZE=0x80000 MEM_ATTR_CSR=0x7c3 MEM_ATTR=0x81881118 \
	APP_OBJS="rtl9607f_wfo_pe0.o wfo_rx.o rpmsg.o cortina_ni_tx_logic.o" \
	APP_DIRS="$(LINUX_DIR)/drivers/net/ethernet/cortina $(LINUX_DIR)/drivers/net/flowcore" \
	RTW89_TXRX=$(LINUX_DIR)/drivers/net/wireless/realtek/rtw89/txrx.h
# PE1, the WiFi downlink: code and data in its own memories (a DRAM read costs it 130 ticks, theirs 9), at the
# aliases CSR 0x7c1 opens (0x216, stock's word); DRAM keeps the rings and status the host reads.
# The image ends below 0x10000: the QM's buffers (firmware-cfg) and drain rings follow in the same carve-out.
CORTINA_PE1:=FW=cortina-pe1 RAM_SIZE=0x10000 MEM_ATTR_CSR=0x7c3 MEM_ATTR=0x81881118 \
	ILM=0x907e0000,0x10000 DLM=0x90800000,0x1c000 LOCAL_MEM_CSR=0x7c1 LOCAL_MEM_ON=0x216 \
	APP_OBJS="rtl9607f_wifi_tx.o rtl9607f_wifi_ring.o rpmsg.o" \
	APP_DIRS="$(LINUX_DIR)/drivers/net/ethernet/cortina"

define Build/Prepare
	mkdir -p $(PKG_BUILD_DIR)
	$(CP) ./src/* $(PKG_BUILD_DIR)/
endef

define Build/Compile
	$(MAKE) -C $(PKG_BUILD_DIR) $(CORTINA_PE) \
		CROSS=$(RV_CROSS) \
		ABI_DIR=$(LINUX_DIR)/include/linux/remoteproc
	$(MAKE) -C $(PKG_BUILD_DIR) $(CORTINA_PE1) \
		CROSS=$(RV_CROSS) \
		ABI_DIR=$(LINUX_DIR)/include/linux/remoteproc
endef

define Package/cortina-pe-fw/install
	$(INSTALL_DIR) $(1)/lib/firmware
	$(INSTALL_DATA) $(PKG_BUILD_DIR)/cortina-pe.elf $(PKG_BUILD_DIR)/cortina-pe1.elf $(1)/lib/firmware/
	$(INSTALL_DIR) $(1)/etc/init.d
	$(INSTALL_BIN) ./files/cortina-pe.init $(1)/etc/init.d/cortina-pe
endef

$(eval $(call BuildPackage,cortina-pe-fw))
