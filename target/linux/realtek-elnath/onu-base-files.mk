# SPDX-License-Identifier: GPL-2.0-or-later
# The files an ONU subtarget of this target ships: the GPON ONU common ones + this target's ONU ones.
include $(TOPDIR)/target/linux/gpon-common/base-files.mk
ELNATH_ONU_FILES := $(TOPDIR)/target/linux/realtek-elnath/onu-base-files
PKG_FILE_DEPENDS += $(ELNATH_ONU_FILES)/

define Package/base-files/install-target
	$(CP) $(GPON_BASE_FILES)/. $(1)/
	$(CP) $(ELNATH_ONU_FILES)/. $(1)/
endef
