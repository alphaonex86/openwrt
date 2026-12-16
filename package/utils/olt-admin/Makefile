# SPDX-License-Identifier: GPL-2.0-or-later
include $(TOPDIR)/rules.mk

PKG_NAME:=olt-admin
PKG_VERSION:=1
PKG_RELEASE:=1
PKG_LICENSE:=GPL-2.0-or-later
PKG_MAINTAINER:=Confiared <brule.herman@confiared.com>

include $(INCLUDE_DIR)/package.mk

define Package/olt-admin
  SECTION:=admin
  CATEGORY:=Administration
  TITLE:=OLT management accounts, operation log and USB stick (ubus olt-admin)
  DEPENDS:=+rpcd +uhttpd +jsonfilter
  PKGARCH:=all
endef

define Package/olt-admin/description
  ubus olt-admin: management users with a level (admin, operator, guest) as rpcd
  logins, the operation log of every change, and configuration backup, restore and
  image upgrade from a USB stick through sysupgrade.
endef

define Build/Compile
endef

define Package/olt-admin/install
	$(INSTALL_DIR) $(1)/usr/libexec/rpcd $(1)/lib/functions $(1)/usr/share/rpcd/acl.d
	$(INSTALL_BIN) ./files/olt-admin $(1)/usr/libexec/rpcd/olt-admin
	$(INSTALL_DATA) ./files/olt_oplog.sh $(1)/lib/functions/olt_oplog.sh
	$(INSTALL_DATA) ./files/olt-admin.acl.json $(1)/usr/share/rpcd/acl.d/olt-admin.json
endef

$(eval $(call BuildPackage,olt-admin))
