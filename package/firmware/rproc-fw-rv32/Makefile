#
# SPDX-License-Identifier: GPL-2.0-only
#
# Our own bare-metal firmware for RV32 cores run by remoteproc; one image per SoC (its RAM window, its name).
#
include $(TOPDIR)/rules.mk
include $(INCLUDE_DIR)/kernel.mk

PKG_NAME:=rproc-fw-rv32
PKG_RELEASE:=1
PKG_LICENSE:=GPL-2.0-only

include $(INCLUDE_DIR)/package.mk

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

define Build/Prepare
	mkdir -p $(PKG_BUILD_DIR)
	$(CP) ./src/* $(PKG_BUILD_DIR)/
endef

define Build/Compile
	$(MAKE) -C $(PKG_BUILD_DIR) $(CORTINA_PE) \
		CROSS=$(STAGING_DIR_HOST)/riscv32-elf/bin/riscv32-unknown-elf- \
		ABI_DIR=$(LINUX_DIR)/include/linux/remoteproc
endef

define Package/cortina-pe-fw/install
	$(INSTALL_DIR) $(1)/lib/firmware
	$(INSTALL_DATA) $(PKG_BUILD_DIR)/cortina-pe.elf $(1)/lib/firmware/
endef

$(eval $(call BuildPackage,cortina-pe-fw))
