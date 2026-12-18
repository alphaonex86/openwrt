# SPDX-License-Identifier: GPL-2.0-or-later
# A unit's MAC identity: six lowercase octets, unicast, and none of the
# addresses every unit of this family carries (Realtek's LAN and WLAN defaults).

ONU_MAC_PLACEHOLDERS="00:00:00:00:00:00 00:e0:4c:86:70:01 00:e0:4c:07:68:02"

unit_mac_valid() {
	case "$1" in
	??:??:??:??:??:??) ;;
	*) return 1 ;;
	esac
	case "$1" in
	?[13579bdf]:*) return 1 ;;
	esac
	case " $ONU_MAC_PLACEHOLDERS " in
	*" $1 "*) return 1 ;;
	esac
	return 0
}

# A `<module>.mac=` boot parameter (a flasher's per-unit pin), lowercased; the
# module is matched, not spelled: rtl960x_eth, rtl9602c_eth and luna_eth all exist.
cmdline_mac() {
	sed -n 's/.*[ \t][A-Za-z0-9_]\{1,\}\.mac=\([0-9A-Fa-f:]\{17\}\).*/\1/p' \
		"${ONU_CMDLINE:-/proc/cmdline}" 2>/dev/null | tr 'A-F' 'a-f'
}

# One key of this unit's own identity volume (UBI "onu_identity", key=value lines),
# written once by the installer on a unit with no factory partition whose
# bootloader passes no boot parameter (operator, 2026-11-04). Empty when absent.
unit_identity() {
	local v
	v=$(unit_volume onu_identity) || return 0
	sed -n "s/^$1=//p" "$v" 2>/dev/null | head -n 1
}

# This unit's laser-driver calibration into $1: UBI "onu_calibration", its own stock
# copy installed where stock keeps it in a filesystem we do not mount (2026-11-04).
unit_calibration() {
	local v
	v=$(unit_volume onu_calibration) || { echo "no onu_calibration volume" >&2; return 1; }
	head -c 1024 "$v" > "$1"
}

# The device node of this unit's UBI volume named $1; returns 1 when there is none.
unit_volume() {
	local d
	for d in "${ONU_UBI_CLASS:-/sys/class/ubi}"/ubi*_*; do
		[ "$(cat "$d/name" 2>/dev/null)" = "$1" ] || continue
		echo "${ONU_DEV:-/dev}/${d##*/}"
		return 0
	done
	return 1
}

# One field of this unit's factory config into FACTORY_VALUE: the vendor config UBI volume
# when the unit has one (Cortina ubi_Config), else the factory config partition (Luna).
# Returns 0 with it, 1 when the unit has none, 3 when the store stayed unreadable: "no
# value" and "read failed" are two answers, so a failed read is asked again.
factory_get() {
	local try=1 rc
	while :; do
		if unit_volume ubi_Config > /dev/null; then
			FACTORY_VALUE=$(config_volume_get "$1")
		else
			FACTORY_VALUE=$(${ONU_RTK_FACTORY:-/usr/sbin/rtk_factory} -p config "$1" 2>/dev/null)
		fi
		rc=$?
		case "$rc" in 0|1) return "$rc" ;; esac
		[ "$try" -lt "${ONU_FACTORY_TRIES:-5}" ] || return 3
		try=$((try + 1))
		sleep 1
	done
}

# Runs "$@" with the vendor config UBI volume mounted read-only at $CONFIG_DIR; returns its
# status, 3 when the volume does not mount. The volume is never written.
config_volume_with() {
	local rc
	CONFIG_DIR=$(mktemp -d "${TMPDIR:-/tmp}/.onu_config.XXXXXX") || return 3
	if mount -t ubifs -o ro "$(unit_volume ubi_Config)" "$CONFIG_DIR" 2>/dev/null; then
		"$@"
		rc=$?
		umount "$CONFIG_DIR" || rc=3
	else
		rc=3
	fi
	rmdir "$CONFIG_DIR"
	return "$rc"
}

# CONFIG_VALUE = key $2 of $CONFIG_DIR/$1 (empty when absent); 3 when the file is unreadable.
config_value() {
	[ -r "$CONFIG_DIR/$1" ] || return 3
	CONFIG_VALUE=$(sed -n "s/.*Name=\"$2\"[^V]*Value=\"\([^\"]*\)\".*/\1/p" "$CONFIG_DIR/$1" | head -n 1)
}

# One rtk_factory verb from the vendor config UBI volume (Cortina: its XML MIB in a UBIFS,
# the hardware half in config_hs.xml); the stock AP is the 2.4 GHz radio's, MIB radio 1.
# Prints the value; returns 1 when the unit has none, 3 when the volume does not mount.
config_volume_get() {
	local file=config_hs.xml key v
	case "$1" in
	mac) key=ELAN_MAC_ADDR ;;
	sn) key=GPON_SN ;;
	wlan_ssid) key=DEFAULT_WLAN_SSID ;;
	wlan_psk) key=DEFAULT_WLAN_WPAKEY ;;
	customer_wlan_ssid) file=config.xml key=WLAN1_SSID ;;
	customer_wlan_psk) file=config.xml key=WLAN1_WPA_PSK ;;
	*) return 1 ;;
	esac
	config_volume_with config_value "$file" "$key" || return 3
	v=$CONFIG_VALUE
	[ -n "$v" ] || return 1
	case "$1:$v" in
	mac:[0-9a-fA-F][0-9a-fA-F][0-9a-fA-F][0-9a-fA-F][0-9a-fA-F][0-9a-fA-F][0-9a-fA-F][0-9a-fA-F][0-9a-fA-F][0-9a-fA-F][0-9a-fA-F][0-9a-fA-F])
		v=$(echo "$v" | sed 's/../&:/g; s/:$//') ;;
	esac
	printf '%s\n' "$v"
}

# This unit's WiFi calibration for vendor radio $1 (its PCIe controller) into file $2: an
# rtw89 efuse overlay (rtk_factory wlan_cal). 1 when the unit has none, 3 when unreadable.
unit_wifi_cal() {
	unit_volume ubi_Config > /dev/null || return 1
	config_volume_with wifi_cal_from_config "$1" "$2"
}

wifi_cal_from_config() {
	${ONU_RTK_FACTORY:-/usr/sbin/rtk_factory} wlan_cal "$CONFIG_DIR/config_hs.xml" "$1" "$2"
}

# This unit's LABEL WiFi pair into WIFI_SSID/WIFI_PSK (operator 2026-10-16): the factory
# default when it names this unit (its SSID carries the MAC's last 4 hex digits of $1),
# else the stock AP while untouched (it names this unit AND keeps the factory key); a
# vendor's bare default ("HS", "FTTH") or a pair a customer chose never is. Both empty
# when the unit has none. Returns 3 with WIFI_UNREAD=<field> when a store stayed
# unreadable. The key is never logged.
unit_wifi_label() {
	local tail fpsk s p
	tail=$(printf '%s' "$1" | tr -d ':' | tr 'a-f' 'A-F' | cut -c9-12)
	WIFI_SSID= WIFI_PSK= WIFI_UNREAD=
	wifi_pair wlan_ssid wlan_psk || return 3
	fpsk=$p
	if wifi_is_label "factory default"; then
		WIFI_SSID=$s WIFI_PSK=$p
		return 0
	fi
	wifi_pair customer_wlan_ssid customer_wlan_psk || return 3
	[ -n "$fpsk" ] && [ "$p" = "$fpsk" ] && wifi_is_label "stock AP" && WIFI_SSID=$s WIFI_PSK=$p
	return 0
}

wifi_pair() {
	factory_get "$1" || [ $? = 1 ] || { WIFI_UNREAD=$1; return 1; }
	s=$FACTORY_VALUE
	factory_get "$2" || [ $? = 1 ] || { WIFI_UNREAD=$2; return 1; }
	p=$FACTORY_VALUE
}

wifi_is_label() {
	case "$s$p" in *\'*) return 1 ;; esac
	[ -n "$s" ] && [ "${#p}" -ge 8 ] || return 1
	case "$(printf '%s' "$s" | tr 'a-f' 'A-F')" in *"$tail"*) return 0 ;; esac
	logger -t onu-wifi "$1 SSID '$s' does not name this unit (no $tail): not served"
	return 1
}

# This unit's MAC in the operator's order (2026-10-01): its factory config
# partition, else a boot parameter a flasher pinned, else its identity volume,
# else none -- nothing is invented, and never eth0's current address (without a
# pin, the driver's random). Sets UNIT_MAC and UNIT_MAC_SRC, and UNIT_MAC_UNREAD
# when the partition could not be read; returns 1 when no source has one.
unit_mac() {
	UNIT_MAC_UNREAD=
	factory_get mac || [ $? = 1 ] || UNIT_MAC_UNREAD=1
	UNIT_MAC=$(echo "$FACTORY_VALUE" | tr 'A-F' 'a-f')
	UNIT_MAC_SRC="this unit's factory config partition"
	unit_mac_valid "$UNIT_MAC" && return 0
	UNIT_MAC=$(cmdline_mac)
	UNIT_MAC_SRC="the mac= boot parameter"
	unit_mac_valid "$UNIT_MAC" && return 0
	UNIT_MAC=$(unit_identity mac | tr 'A-F' 'a-f')
	UNIT_MAC_SRC="this unit's onu_identity volume"
	unit_mac_valid "$UNIT_MAC" && return 0
	UNIT_MAC= UNIT_MAC_SRC=
	return 1
}

# The software version the OLT reads (OMCI SW-image), operator 2026-09-30:
# OWRT-<short commit> of the build in /etc/build-id, "+" for a dirty tree.
owrt_version() {
	local id rest
	read -r id rest < "${ONU_BUILD_ID:-/etc/build-id}" || return 1
	case "$id" in
	*-dirty) id=${id%-dirty}; rest=+ ;;
	*) rest= ;;
	esac
	case "$id" in
	[0-9a-f][0-9a-f][0-9a-f][0-9a-f][0-9a-f][0-9a-f][0-9a-f]*) ;;
	*) return 1 ;;
	esac
	echo "OWRT-$(echo "$id" | cut -c1-7)$rest"
}

# The OMCI identity fields the GPON driver takes, read from the driver itself (the
# core's OMCI_ID_LIST): a field added there needs nothing in any script. Luna's own
# parameter first: its /proc/gpon is a diagnostic dump (1.1 s of BOSA reads on the X111W).
omci_id_fields() {
	local p=${ONU_OMCI_FIELDS:-/sys/module/luna_gpon/parameters/omci_id_fields}
	[ -r "$p" ] && cat "$p" && return 0
	sed -n 's/^omci_id_fields: //p' "${GPON_PROC:-/proc/gpon}" 2>/dev/null
}

# One field to every PON MAC that runs: the onu_<name> parameter of Luna's and of
# a VM's virtual one (both on a VM of a Luna board), else the "id <name> <value>"
# line of Cortina's /proc/gpon. Fails when any write was refused.
omci_id_write() {
	local dir wrote= rc=0
	for dir in ${ONU_OMCI_ID_DIR:-/sys/module/luna_gpon/parameters /sys/module/ponvirt/parameters}; do
		[ -w "$dir/onu_$1" ] || continue
		wrote=1
		printf '%s' "$2" > "$dir/onu_$1" || rc=1
	done
	[ -n "$wrote" ] || echo "id $1${2:+ $2}" > "${GPON_PROC:-/proc/gpon}" || rc=1
	return $rc
}

# Every field the driver lists, LuCI/UCI first, else `$1 <name>` (the unit's own
# MIB value), the software version ours. Prints what it could not apply; an
# empty value keeps the driver's build default.
omci_id_apply() {
	local mib="$1" names name val
	names=$(omci_id_fields)
	[ -n "$names" ] || { echo "the driver lists no OMCI identity field: the build default stands"; return 1; }
	for name in $names; do
		val=$(uci -q get "gpon.identity.$name")
		case "$name" in
		sw_ver1|sw_ver2) [ -n "$val" ] || val=$(owrt_version 2>/dev/null) ;;
		farend) ;;	# empty = the driver detects it; written even empty, so clearing works
		wan_vlan) [ -n "$val" ] || val=$(uci -q get network.wan.device |
			sed -n 's/^[^.]*\.\([0-9]\{1,4\}\)$/\1/p')
			[ -n "$val" ] || val=0 ;;	# the WAN's VID picks its data GEM; 0 = the first
		*) [ -n "$val" ] || val=$("$mib" "$name") ;;
		esac
		[ -n "$val" ] || [ "$name" = farend ] || continue
		omci_id_write "$name" "$val" 2>/dev/null || echo "the driver refused OMCI $name '$val'"
	done
	return 0
}

# The serial this unit ranges with: the operator's under source=manual (a clone),
# else the factory one ($1).
gpon_serial() {
	local sn
	if [ "$(uci -q get gpon.identity.source)" = manual ] &&
		sn=$(uci -q get gpon.identity.sn) && [ -n "$sn" ]; then
		printf '%s' "$sn"
	else
		printf '%s' "$1"
	fi
}

# The PLOAM password stock sends: LuCI/UCI first, else the MIB's $2 when the MIB holds
# the key ($1 = 1; an empty one is sent as ten zero octets, as stock does). Returns 1
# when neither holds one: the driver keeps its default.
gpon_ploam_password() {
	local pw
	pw=$(uci -q get gpon.identity.ploam_passwd)
	[ -n "$pw" ] || { [ "$1" = 1 ] || return 1; pw=$2; }
	printf '%s' "$pw"
}
