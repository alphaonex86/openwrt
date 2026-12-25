#
# Clean-room LuCI app: the OLT's ONU pages.
# SPDX-License-Identifier: GPL-2.0-or-later
#
include $(TOPDIR)/rules.mk

PKG_NAME:=luci-app-olt
PKG_VERSION:=1
PKG_RELEASE:=1
PKG_LICENSE:=GPL-2.0-or-later
PKG_MAINTAINER:=Confiared <brule.herman@confiared.com>

include $(INCLUDE_DIR)/package.mk

define Package/luci-app-olt
  SECTION:=luci
  CATEGORY:=LuCI
  SUBMENU:=3. Applications
  TITLE:=OLT pages: the ONU list, each ONU's view, the switch, the management ACL and accounts
  DEPENDS:=+luci-base +rpcd +kmod-bonding +kmod-sched-core +kmod-sched-flower +kmod-sched-act-vlan +kmod-sched-act-police +ip-bridge +ustp +firewall4 +olt-admin
  PKGARCH:=all
endef

define Package/luci-app-olt/description
  The OLT's ONU list and per-ONU view, read from its ubus backend `olt`:
  the one source its SmartOLT management reads too.
endef

define Package/luci-app-olt/conffiles
/etc/config/olt
/etc/olt/rx_baseline
/etc/olt/wifi_keys
/etc/olt/hgu
endef

define Build/Compile
endef

define Package/luci-app-olt/install
	$(INSTALL_DIR) $(1)/www/luci-static/resources/view/olt
	$(INSTALL_DATA) ./htdocs/luci-static/resources/view/olt/onus.js $(1)/www/luci-static/resources/view/olt/onus.js
	$(INSTALL_DATA) ./htdocs/luci-static/resources/view/olt/switch.js $(1)/www/luci-static/resources/view/olt/switch.js
	$(INSTALL_DATA) ./htdocs/luci-static/resources/view/olt/access.js $(1)/www/luci-static/resources/view/olt/access.js
	$(INSTALL_DATA) ./htdocs/luci-static/resources/view/olt/admin.js $(1)/www/luci-static/resources/view/olt/admin.js
	$(INSTALL_DIR) $(1)/usr/libexec/rpcd
	$(INSTALL_BIN) ./root/usr/libexec/rpcd/olt $(1)/usr/libexec/rpcd/olt
	$(INSTALL_DIR) $(1)/lib/functions $(1)/usr/sbin $(1)/etc/init.d
	$(INSTALL_DATA) ./root/lib/functions/olt.sh $(1)/lib/functions/olt.sh
	$(INSTALL_DATA) ./root/lib/functions/olt_switch.sh $(1)/lib/functions/olt_switch.sh
	$(INSTALL_DATA) ./root/lib/functions/olt_acl.sh $(1)/lib/functions/olt_acl.sh
	$(INSTALL_BIN) ./root/usr/sbin/olt-alarms $(1)/usr/sbin/olt-alarms
	$(INSTALL_BIN) ./root/etc/init.d/olt-alarms $(1)/etc/init.d/olt-alarms
	$(INSTALL_BIN) ./root/usr/sbin/olt-fdbwatch $(1)/usr/sbin/olt-fdbwatch
	$(INSTALL_BIN) ./root/etc/init.d/olt-fdbwatch $(1)/etc/init.d/olt-fdbwatch
	$(INSTALL_BIN) ./root/etc/init.d/olt-port $(1)/etc/init.d/olt-port
	$(INSTALL_DIR) $(1)/etc/uci-defaults
	$(INSTALL_BIN) ./root/etc/uci-defaults/90-olt-statistics $(1)/etc/uci-defaults/90-olt-statistics
	$(INSTALL_DIR) $(1)/etc/config
	$(INSTALL_CONF) ./root/etc/config/olt $(1)/etc/config/olt
	$(INSTALL_DIR) $(1)/usr/share/luci/menu.d
	$(INSTALL_DATA) ./root/usr/share/luci/menu.d/luci-app-olt.json $(1)/usr/share/luci/menu.d/luci-app-olt.json
	$(INSTALL_DIR) $(1)/usr/share/rpcd/acl.d
	$(INSTALL_DATA) ./root/usr/share/rpcd/acl.d/luci-app-olt.json $(1)/usr/share/rpcd/acl.d/luci-app-olt.json
endef

$(eval $(call BuildPackage,luci-app-olt))
