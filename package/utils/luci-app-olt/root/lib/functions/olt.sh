# SPDX-License-Identifier: GPL-2.0-or-later
# The OLT PON MAC's ONU table: one "onu <id> <key> <value>..." line per ONU (keys: OLT-MANAGEMENT.md).
OLT_TABLE=${OLT_TABLE:-/proc/ponvirt_olt}
OLT_ALARMS=${OLT_ALARMS:-/var/run/olt/alarms}
OLT_PON_DEV=${OLT_PON_DEV:-pon0}
# the PON ports are UCI config pon sections (pon1, pon2...), each with its PON MAC table and bridge port (options
# table, dev); pon1 defaults to the two above
OLT_TABLE0=$OLT_TABLE OLT_PON_DEV0=$OLT_PON_DEV
OLT_BASELINE=${OLT_BASELINE:-/etc/olt/rx_baseline}
OLT_WIFI_KEYS=${OLT_WIFI_KEYS:-/etc/olt/wifi_keys}	# "<sn> <band> <key>", root only: a key is never read back
OLT_PORT_KEYS="max_distance_km auth vlan laser fec_ds onu_isolation"

# olt_ports: the PON ports, pon1 first
olt_ports() {
	echo pon1
	uci -q show olt | sed -n 's/^olt\.\([A-Za-z0-9_]*\)=pon$/\1/p' | grep -vx pon1
}

# olt_use_port <port>: points OLT_TABLE and OLT_PON_DEV at one PON port; not a port: non-zero
olt_use_port() {
	[ "$1" = pon1 ] || [ "$(uci -q get "olt.$1")" = pon ] || return 1
	OLT_TABLE=$(uci -q get "olt.$1.table") || OLT_TABLE=$OLT_TABLE0
	OLT_PON_DEV=$(uci -q get "olt.$1.dev") || OLT_PON_DEV=$OLT_PON_DEV0
}

# olt_port_apply <key> <value>: one setting of the port olt_use_port chose to the PON MAC or the kernel bridge; refused: non-zero, why on stderr
olt_port_apply() {
	case "$1" in
	auth)
		case "$2" in
		auto) set -- auth 1 ;;
		manual) set -- auth 0 ;;
		*) echo "auth: auto or manual, not '$2'" >&2; return 1 ;;
		esac
		;;
	onu_isolation)
		case "$2" in 0|1) ;; *) echo "onu_isolation: 0 or 1, not '$2'" >&2; return 1 ;; esac
		# every ONU of the port is behind the one bridge port: they reach each other only by hairpin
		echo $((1 - $2)) 2>/dev/null > "/sys/class/net/$OLT_PON_DEV/brport/hairpin_mode" || {
			echo "onu_isolation: $OLT_PON_DEV is not a bridge port" >&2
			return 1
		}
		return 0
		;;
	max_distance_km|vlan|laser|fec_ds) ;;
	*) echo "'$1' is not a PON port setting" >&2; return 1 ;;
	esac
	echo "set $1 $2" 2>/dev/null > "$OLT_TABLE" || {
		echo "$1 $2: refused by the PON MAC (unknown value, or a control it lacks: see the kernel log)" >&2
		return 1
	}
}

# olt_onu_apply <sn> <vlan>: authorizes the serial on its C-VLAN (0: none) in the PON MAC
olt_onu_apply() {
	echo "add $1 $2" 2>/dev/null > "$OLT_TABLE" || {
		echo "add $1 vlan $2: refused by the PON MAC (a serial not 4 letters + 8 hex digits, a VLAN over 4094, or no free ONU-ID)" >&2
		return 1
	}
}

# olt_onu_wifi <sn> <band> <enabled> <key> <ssid> | olt_onu_wifi <sn> <band> clear: the main SSID of band 0 (2.4 GHz)
# or 1 (5 GHz) of an ONU, WPA2-PSK, sent over OMCI; clear leaves the band to the ONU
olt_onu_wifi() {
	local line="wifi $1 $2 $3"
	[ "$3" = clear ] || line="$line $4 $5"
	echo "$line" 2>/dev/null > "$OLT_TABLE" || {
		echo "wifi $1 band $2: refused by the PON MAC (band 0 or 1, a key of 8..24 characters without spaces, an SSID of 1..24 printable characters, a serial it heard)" >&2
		return 1
	}
}

# olt_wifi_key <sn> <band>: the stored key, else nothing
olt_wifi_key() {
	[ -r "$OLT_WIFI_KEYS" ] && sed -n "s/^$1 $2 //p" "$OLT_WIFI_KEYS"
}

# olt_onu_delete <sn>: withdraws the serial's authorization; it falls back to the autofind table
olt_onu_delete() {
	echo "delete $1" 2>/dev/null > "$OLT_TABLE" || {
		echo "delete $1: the PON MAC never heard this serial" >&2
		return 1
	}
}
