#
# Clean-room OpenWrt package: per-board GPON ONU provisioning.
# SPDX-License-Identifier: GPL-2.0-or-later
#
include $(TOPDIR)/rules.mk

PKG_NAME:=gpon-provision
PKG_VERSION:=1
PKG_RELEASE:=1
PKG_LICENSE:=GPL-2.0-or-later
PKG_MAINTAINER:=Confiared <brule.herman@confiared.com>

include $(INCLUDE_DIR)/package.mk

define Package/gpon-provision
  SECTION:=utils
  CATEGORY:=Utilities
  TITLE:=Per-board GPON ONU provisioning (MAC/SN from factory partition)
  DEPENDS:=+zlib +PACKAGE_ppp:pppoe-discovery +GPON_PROVISION_TR142:onu-cwmp
endef

define Package/gpon-provision/config
config GPON_PROVISION_TR142
	bool "TR-142: the ACS the OLT provisions over OMCI (G.988 ME 340) handed to the TR-069 CPE"
	depends on PACKAGE_gpon-provision
	default y
endef

define Package/gpon-provision/description
  Reads this unit's factory (HW_SETTING) and SW config blocks from the Realtek
  apmib config MTD partition and applies the per-board MAC to the netdev plus the
  GPON identity (SN/LOID/PLOAM/OMCI-OLT-mode) at early boot. One identical
  firmware image serves an entire fleet; each board self-provisions from its own
  flash. The factory partition is only ever read here, never rewritten.
endef

define Build/Prepare
	mkdir -p $(PKG_BUILD_DIR)
	$(CP) ./src/* $(PKG_BUILD_DIR)/
endef

define Build/Compile
	$(TARGET_CC) $(TARGET_CFLAGS) $(TARGET_LDFLAGS) \
		-o $(PKG_BUILD_DIR)/rtk_factory $(PKG_BUILD_DIR)/rtk_factory.c -lz
	$(TARGET_CC) $(TARGET_CFLAGS) $(TARGET_LDFLAGS) \
		-o $(PKG_BUILD_DIR)/gpon-capture $(PKG_BUILD_DIR)/gpon_capture.c
endef

define Package/gpon-provision/install
	$(INSTALL_DIR) $(1)/usr/sbin
	$(INSTALL_BIN) $(PKG_BUILD_DIR)/rtk_factory $(1)/usr/sbin/rtk_factory
	$(INSTALL_BIN) $(PKG_BUILD_DIR)/gpon-capture $(1)/usr/sbin/gpon-capture
	$(INSTALL_BIN) ./files/gpon-omci-view $(1)/usr/sbin/gpon-omci-view
	$(INSTALL_BIN) ./files/gpon-wan-discover $(1)/usr/sbin/gpon-wan-discover
	$(if $(CONFIG_GPON_PROVISION_TR142),$(INSTALL_BIN) ./files/gpon-acs $(1)/usr/sbin/gpon-acs)
	$(INSTALL_BIN) ./files/gpon-wifi $(1)/usr/sbin/gpon-wifi
	$(INSTALL_BIN) ./files/gpon-reset $(1)/usr/sbin/gpon-reset
	$(INSTALL_BIN) ./files/gpon-ppp $(1)/usr/sbin/gpon-ppp
	$(INSTALL_BIN) ./files/gpon-bundle $(1)/usr/sbin/gpon-bundle
	$(INSTALL_BIN) ./files/gpon-vlan-check $(1)/usr/sbin/gpon-vlan-check
	$(INSTALL_DIR) $(1)/etc/hotplug.d/iface
	$(INSTALL_DATA) ./files/gpon-wan.hotplug $(1)/etc/hotplug.d/iface/90-gpon-wan
	$(INSTALL_DIR) $(1)/etc/init.d
	$(INSTALL_BIN) ./files/gpon_provision.init $(1)/etc/init.d/gpon_provision
	$(INSTALL_BIN) ./files/gpon_wan_auto.init $(1)/etc/init.d/gpon_wan_auto
	$(INSTALL_BIN) ./files/gpon_vlan_watch.init $(1)/etc/init.d/gpon_vlan_watch
	$(INSTALL_BIN) ./files/gpon_capture.init $(1)/etc/init.d/gpon_capture
	$(INSTALL_DIR) $(1)/etc/config
	$(INSTALL_CONF) ./files/gpon.config $(1)/etc/config/gpon
endef

$(eval $(call BuildPackage,gpon-provision))
