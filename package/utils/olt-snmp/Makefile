#
# The OLT's bridge, ports and chassis on SNMP: net-snmp pass_persist glue.
# SPDX-License-Identifier: GPL-2.0-or-later
#
include $(TOPDIR)/rules.mk

PKG_NAME:=olt-snmp
PKG_VERSION:=1
PKG_RELEASE:=1
PKG_LICENSE:=GPL-2.0-or-later
PKG_MAINTAINER:=Confiared <brule.herman@confiared.com>

include $(INCLUDE_DIR)/package.mk

define Package/olt-snmp
  SECTION:=net
  CATEGORY:=Network
  TITLE:=OLT bridge/port/entity and HSGQ private MIBs for net-snmp
  DEPENDS:=+snmpd-ssl +snmp-utils-ssl +ucode +ucode-mod-fs +ucode-mod-rtnl +ucode-mod-ubus +ucode-mod-uci +ucode-mod-log +curl
  PKGARCH:=all
endef

define Package/olt-snmp/description
  BRIDGE-MIB, Q-BRIDGE-MIB FDB and port VLANs, EtherLike dot3StatsTable,
  ENTITY-MIB entPhysicalTable and the IF-MIB ifAdminStatus SET, read from
  the kernel bridge and netdevs and served through snmpd pass_persist; the
  HSGQ private MIB (ONU, optics, MAC, users, system) from ubus olt, and the
  olt-alarms events as HSGQ traps to the snmpd sinks; the sysConfig
  configuration backup and restore over FTP or TFTP (curl).
endef

define Build/Compile
endef

define Package/olt-snmp/install
	$(INSTALL_DIR) $(1)/usr/share/ucode $(1)/usr/libexec $(1)/etc/uci-defaults
	$(INSTALL_DATA) ./files/olt_snmp.uc $(1)/usr/share/ucode/olt_snmp.uc
	$(INSTALL_BIN) ./files/olt-snmp $(1)/usr/libexec/olt-snmp
	$(INSTALL_BIN) ./files/olt-config-transfer $(1)/usr/libexec/olt-config-transfer
	$(INSTALL_BIN) ./files/olt-snmp.defaults $(1)/etc/uci-defaults/90-olt-snmp
endef

$(eval $(call BuildPackage,olt-snmp))
