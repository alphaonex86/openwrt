#
# SPDX-License-Identifier: GPL-2.0-only
#
# Bare-metal riscv32-unknown-elf binutils + GCC (C only, no libc), built on demand for rproc-fw-rv32.
# Apart from the firmware: a host build restarts when any file of its package directory changes.
#
include $(TOPDIR)/rules.mk

PKG_NAME:=rv32-elf-gcc
PKG_RELEASE:=1
PKG_LICENSE:=GPL-3.0-or-later
PKG_HOST_ONLY:=1

GCC_VERSION:=14.3.0
BINUTILS_VERSION:=2.44
PKG_SOURCE:=gcc-$(GCC_VERSION).tar.xz
PKG_SOURCE_URL:=@GNU/gcc/gcc-$(GCC_VERSION)
PKG_HASH:=e0dc77297625631ac8e50fa92fffefe899a4eb702592da5c32ef04e2293aca3a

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

define Package/rv32-elf-gcc
  SECTION:=devel
  CATEGORY:=Development
  TITLE:=Bare-metal RV32 cross compiler
  BUILDONLY:=1
endef

$(eval $(call HostBuild))
$(eval $(call BuildPackage,rv32-elf-gcc))
