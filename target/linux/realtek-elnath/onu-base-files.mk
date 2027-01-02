# SPDX-License-Identifier: GPL-2.0-or-later
# The files an ONU subtarget of this target ships: the GPON ONU common ones + this target's ONU ones.
include $(TOPDIR)/target/linux/gpon-common/base-files.mk
ELNATH_ONU_FILES := $(TOPDIR)/target/linux/realtek-elnath/onu-base-files
# the LAN bridge setting eth_ipmr_watch.h needs, one file for both families that route multicast in hardware
ELNATH_LAN_MCAST := $(TOPDIR)/target/linux/realtek-luna/base-files/etc/hotplug.d/iface/30-onu-lan-mcast
PKG_FILE_DEPENDS += $(ELNATH_ONU_FILES)/ $(ELNATH_LAN_MCAST)

define Package/base-files/install-target
	$(CP) $(GPON_BASE_FILES)/. $(1)/
	$(CP) $(ELNATH_ONU_FILES)/. $(1)/
	$(INSTALL_DIR) $(1)/etc/hotplug.d/iface
	$(CP) $(ELNATH_LAN_MCAST) $(1)/etc/hotplug.d/iface/
endef
