#
# A TR-069 (CWMP) CPE answering from a data model file (an ISP's own, else the unit's native TR-098 one). Off
# with cwmp.tr.tr069 0 (an ISP profile that needs no TR-069); each data model is its own option, on by default. Off
# unless /etc/config/cwmp enables it: the OLT over OMCI (gpon-acs) or the WAN's DHCP option 43 does.
# SPDX-License-Identifier: GPL-2.0-or-later
#
include $(TOPDIR)/rules.mk

PKG_NAME:=onu-cwmp
PKG_VERSION:=1
PKG_RELEASE:=1
PKG_LICENSE:=GPL-2.0-or-later
PKG_MAINTAINER:=Confiared <brule.herman@confiared.com>

include $(INCLUDE_DIR)/package.mk

define Package/onu-cwmp
  SECTION:=net
  CATEGORY:=Network
  TITLE:=TR-069 CPE answering from a data model file
endef

define Package/onu-cwmp/config
config ONU_CWMP_TR098
	bool "TR-098 data model (InternetGatewayDevice): the unit's native model and live rows"
	depends on PACKAGE_onu-cwmp
	default y

config ONU_CWMP_TR181
	bool "TR-181 data model (Device.WiFi): radios, access points and their clients"
	depends on PACKAGE_onu-cwmp
	default y
endef

define Package/onu-cwmp/conffiles
/etc/config/cwmp
/etc/cwmp/
endef

define Build/Prepare
	mkdir -p $(PKG_BUILD_DIR)
	$(CP) ./src/* $(PKG_BUILD_DIR)/
endef

define Build/Compile
	$(TARGET_CC) $(TARGET_CFLAGS) $(TARGET_LDFLAGS) -o $(PKG_BUILD_DIR)/onu-cwmp \
		$(PKG_BUILD_DIR)/cwmp.c $(PKG_BUILD_DIR)/cwmp_core.c $(PKG_BUILD_DIR)/md5.c
endef

define Package/onu-cwmp/install
	$(INSTALL_DIR) $(1)/usr/sbin $(1)/usr/libexec $(1)/etc/init.d $(1)/etc/config $(1)/etc/udhcpc.user.d
	$(INSTALL_BIN) $(PKG_BUILD_DIR)/onu-cwmp $(1)/usr/sbin/onu-cwmp
	$(INSTALL_BIN) ./files/onu-cwmp-firmware $(1)/usr/libexec/onu-cwmp-firmware
	$(INSTALL_BIN) ./files/onu-cwmp-live $(1)/usr/libexec/onu-cwmp-live
	$(INSTALL_DATA) ./files/onu-cwmp-acs.udhcpc $(1)/etc/udhcpc.user.d/onu-cwmp-acs
	$(INSTALL_DIR) $(1)/etc/uci-defaults
	$(INSTALL_DATA) ./files/onu-cwmp.uci-defaults $(1)/etc/uci-defaults/90-onu-cwmp-dhcp
	$(INSTALL_BIN) ./files/onu-cwmp.init $(1)/etc/init.d/onu-cwmp
	$(INSTALL_CONF) ./files/cwmp.config $(1)/etc/config/cwmp
	sed -i -e 's/@TR098@/$(if $(CONFIG_ONU_CWMP_TR098),1,0)/' -e 's/@TR181@/$(if $(CONFIG_ONU_CWMP_TR181),1,0)/' \
		$(1)/etc/config/cwmp
endef

$(eval $(call BuildPackage,onu-cwmp))
