# SPDX-License-Identifier: GPL-2.0-only
include $(TOPDIR)/rules.mk

PKG_NAME:=tacplus
PKG_RELEASE:=1
PKG_LICENSE:=GPL-2.0-only

include $(INCLUDE_DIR)/package.mk

define Package/libtacplus
  SECTION:=libs
  CATEGORY:=Libraries
  TITLE:=Management login AAA: TACACS+ (RFC 8907) and the login retry lockout
  DEPENDS:=+libubox
endef

define Package/libtacplus/description
 Authenticates SSH (dropbear), web (rpcd, LuCI) and CLI (smartoltd) logins
 against TACACS+ servers (PAP or ASCII), authorizes the session and each CLI
 command, accounts START/STOP; mode tacplus, tacplus-local or local in
 /etc/config/tacplus. Locks a user out after repeated failed logins.
 Selecting it builds dropbear and rpcd with it.
endef

define Package/libtacplus/conffiles
/etc/config/tacplus
endef

define Build/Compile
	$(TARGET_CC) $(TARGET_CPPFLAGS) $(TARGET_CFLAGS) -Wall -Wextra -Werror -fPIC -shared \
		-Wl,-soname,libtacplus.so -o $(PKG_BUILD_DIR)/libtacplus.so $(PKG_BUILD_DIR)/tacplus.c $(PKG_BUILD_DIR)/login_guard.c \
		$(TARGET_LDFLAGS) -lubox
endef

define Build/InstallDev
	$(INSTALL_DIR) $(1)/usr/include $(1)/usr/lib
	$(CP) $(PKG_BUILD_DIR)/tacplus.h $(1)/usr/include/
	$(CP) $(PKG_BUILD_DIR)/libtacplus.so $(1)/usr/lib/
endef

define Package/libtacplus/install
	$(INSTALL_DIR) $(1)/usr/lib $(1)/etc/config $(1)/etc/init.d
	$(CP) $(PKG_BUILD_DIR)/libtacplus.so $(1)/usr/lib/
	$(INSTALL_CONF) ./files/tacplus.config $(1)/etc/config/tacplus
	$(INSTALL_BIN) ./files/tacplus.init $(1)/etc/init.d/tacplus
endef

$(eval $(call BuildPackage,libtacplus))
