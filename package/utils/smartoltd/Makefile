#
# Clean-room OpenWrt package: the OLT's SmartOLT management, a ZTE C320 personality served by the OLT itself.
# SPDX-License-Identifier: GPL-2.0-or-later
#
include $(TOPDIR)/rules.mk

PKG_NAME:=smartoltd
PKG_VERSION:=1
PKG_RELEASE:=1
PKG_LICENSE:=GPL-2.0-or-later
PKG_CONFIG_DEPENDS:=CONFIG_PACKAGE_libtacplus
PKG_MAINTAINER:=Confiared <brule.herman@confiared.com>

include $(INCLUDE_DIR)/package.mk

define Package/smartoltd
  SECTION:=utils
  CATEGORY:=Utilities
  TITLE:=SmartOLT management (C320 Telnet CLI + SNMP v2c) served by the OLT
  DEPENDS:=+libjson-c +PACKAGE_libtacplus:libtacplus
endef

define Package/smartoltd/description
  Answers SmartOLT as a ZTE C320 would: Telnet CLI on 2333 and SNMP v2c on 2161 of the LAN address,
  from the C320 identity file and the OLT's ONU table (ubus olt onus, the source of its LuCI too).
  Its host oracle is dev/olt-personality/smartolt_oracle.py.
endef

define Package/smartoltd/conffiles
/etc/smartoltd/startup-config
endef

define Build/Compile
	$(TARGET_CC) $(TARGET_CFLAGS) $(TARGET_LDFLAGS) -std=gnu11 -Wall -Wextra -Werror \
		$(if $(CONFIG_PACKAGE_libtacplus),-DHAVE_TACPLUS) \
		-o $(PKG_BUILD_DIR)/smartoltd $(PKG_BUILD_DIR)/smartoltd.c -ljson-c -lm \
		$(if $(CONFIG_PACKAGE_libtacplus),-ltacplus)
endef

define Package/smartoltd/install
	$(INSTALL_DIR) $(1)/usr/sbin $(1)/etc/init.d $(1)/usr/share/smartoltd
	$(INSTALL_BIN) $(PKG_BUILD_DIR)/smartoltd $(1)/usr/sbin/smartoltd
	$(INSTALL_BIN) ./files/smartoltd.init $(1)/etc/init.d/smartoltd
	$(INSTALL_DATA) ./files/c320.json $(1)/usr/share/smartoltd/c320.json
endef

$(eval $(call BuildPackage,smartoltd))
