#
# SPDX-License-Identifier: GPL-2.0-only
#
# Our own bare-metal firmware for RV32 cores run by remoteproc; one image per SoC (its RAM window, its name).
# Its compiler, a bare-metal riscv32-unknown-elf binutils + GCC (C only, no libc), is this package's own host
# build: PKG_BUILD_DEPENDS builds it on demand in any tree, and a target without the package never builds it.
#
include $(TOPDIR)/rules.mk
include $(INCLUDE_DIR)/kernel.mk

PKG_NAME:=rproc-fw-rv32
PKG_RELEASE:=1
PKG_LICENSE:=GPL-2.0-only

GCC_VERSION:=14.3.0
BINUTILS_VERSION:=2.44
PKG_SOURCE:=gcc-$(GCC_VERSION).tar.xz
PKG_SOURCE_URL:=@GNU/gcc/gcc-$(GCC_VERSION)
PKG_HASH:=e0dc77297625631ac8e50fa92fffefe899a4eb702592da5c32ef04e2293aca3a
PKG_BUILD_DEPENDS:=rproc-fw-rv32/host

HOST_BUILD_PARALLEL:=1
PATCH_DIR:=$(TOPDIR)/toolchain/gcc/patches-$(word 1,$(subst ., ,$(GCC_VERSION))).x
HOST_BUILD_DIR:=$(BUILD_DIR_HOST)/riscv32-elf/gcc-$(GCC_VERSION)

include $(INCLUDE_DIR)/host-build.mk
include $(INCLUDE_DIR)/package.mk

define Download/binutils
  FILE:=binutils-$(BINUTILS_VERSION).tar.xz
  URL:=@GNU/binutils
  HASH:=ce2017e059d63e67ddb9240e9d4ec49c2893605035cd60e92ad53177f4377237
endef
$(eval $(call Download,binutils))

RV_TARGET:=riscv32-unknown-elf
RV_PREFIX:=$(STAGING_DIR_HOSTPKG)/riscv32-elf
RV_CROSS:=$(RV_PREFIX)/bin/$(RV_TARGET)-
RV_ARCH:=--with-arch=rv32imc_zicsr_zifencei --with-abi=ilp32

define Host/Prepare
	$(call Host/Prepare/Default)
	$(TAR) -C $(HOST_BUILD_DIR) -xJf $(DL_DIR)/binutils-$(BINUTILS_VERSION).tar.xz
endef

define Host/Configure
	mkdir -p $(HOST_BUILD_DIR)/b-binutils $(HOST_BUILD_DIR)/b-gcc
	cd $(HOST_BUILD_DIR)/b-binutils && ../binutils-$(BINUTILS_VERSION)/configure \
		--prefix=$(RV_PREFIX) --target=$(RV_TARGET) $(RV_ARCH) \
		--disable-nls --disable-werror --disable-gdb --disable-sim --disable-gprofng --without-zstd
endef

define Host/Compile
	+$(MAKE) $(HOST_JOBS) -C $(HOST_BUILD_DIR)/b-binutils
	$(MAKE) -C $(HOST_BUILD_DIR)/b-binutils install
	cd $(HOST_BUILD_DIR)/b-gcc && PATH=$(RV_PREFIX)/bin:$(PATH) ../configure \
		--prefix=$(RV_PREFIX) --target=$(RV_TARGET) $(RV_ARCH) --disable-multilib \
		--enable-languages=c --without-headers --with-newlib --disable-shared --disable-threads \
		--disable-libssp --disable-libgomp --disable-libquadmath --disable-libatomic --disable-nls \
		--with-gmp=$(STAGING_DIR_HOST) --with-mpfr=$(STAGING_DIR_HOST) --with-mpc=$(STAGING_DIR_HOST)
	+PATH=$(RV_PREFIX)/bin:$(PATH) $(MAKE) $(HOST_JOBS) -C $(HOST_BUILD_DIR)/b-gcc all-gcc all-target-libgcc
endef

define Host/Install
	PATH=$(RV_PREFIX)/bin:$(PATH) $(MAKE) -C $(HOST_BUILD_DIR)/b-gcc install-gcc install-target-libgcc
endef

define Host/Clean
	rm -rf $(RV_PREFIX)
	$(call Host/Clean/Default)
endef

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
		CROSS=$(RV_CROSS) \
		ABI_DIR=$(LINUX_DIR)/include/linux/remoteproc
endef

define Package/cortina-pe-fw/install
	$(INSTALL_DIR) $(1)/lib/firmware
	$(INSTALL_DATA) $(PKG_BUILD_DIR)/cortina-pe.elf $(1)/lib/firmware/
	$(INSTALL_DIR) $(1)/etc/init.d
	$(INSTALL_BIN) ./files/cortina-pe.init $(1)/etc/init.d/cortina-pe
endef

$(eval $(call HostBuild))
$(eval $(call BuildPackage,cortina-pe-fw))
