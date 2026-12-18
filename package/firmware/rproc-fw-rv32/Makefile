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

# RTL9607F packet engine: PE address 0 = the start of its 0x80000-byte DRAM carve-out
CORTINA_PE:=FW=cortina-pe RAM_SIZE=0x80000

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
