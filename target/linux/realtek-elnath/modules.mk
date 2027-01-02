# SPDX-License-Identifier: GPL-2.0-only

RTW89_DIR := $(LINUX_DIR)/drivers/net/wireless/realtek/rtw89

# The RTL9607F boards' radios (8852CE 5 GHz, 8192XB 2.4 GHz) as modules: their calibration
# request is answered by procd hotplug, which a built-in probe runs before.
define KernelPackage/rtw89-elnath
  SUBMENU:=Wireless Drivers
  TITLE:=Realtek rtw89 8852CE + 8192XB (RTL9607F boards)
  DEPENDS:=@TARGET_realtek_elnath_rtl9607f +kmod-nf-flow
  KCONFIG:=CONFIG_RTW89 CONFIG_RTW89_CORE CONFIG_RTW89_PCI \
	CONFIG_RTW89_8852C CONFIG_RTW89_8852CE CONFIG_RTW89_8192XB CONFIG_RTW89_8192XBE
  FILES:=$(RTW89_DIR)/rtw89_core.ko $(RTW89_DIR)/rtw89_pci.ko \
	$(RTW89_DIR)/rtw89_8852c.ko $(RTW89_DIR)/rtw89_8852ce.ko \
	$(RTW89_DIR)/rtw89_8192xb.ko $(RTW89_DIR)/rtw89_8192xbe.ko
  AUTOLOAD:=$(call AutoProbe,rtw89_8852ce rtw89_8192xbe)
endef

define KernelPackage/rtw89-elnath/install
	$(INSTALL_DIR) $(1)/lib/firmware/rtw89
	$(INSTALL_DATA) $(LINUX_DIR)/firmware/rtw89/rtw8852c_fw-2.bin \
		$(LINUX_DIR)/firmware/rtw89/rtw8192xb_fw-2.bin $(1)/lib/firmware/rtw89/
endef

$(eval $(call KernelPackage,rtw89-elnath))
