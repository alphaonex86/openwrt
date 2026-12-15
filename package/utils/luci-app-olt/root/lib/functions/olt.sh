# SPDX-License-Identifier: GPL-2.0-or-later
# The OLT PON MAC's ONU table: one "onu <id> <key> <value>..." line per ONU (keys: OLT-MANAGEMENT.md).
OLT_TABLE=${OLT_TABLE:-/proc/ponvirt_olt}
OLT_ALARMS=${OLT_ALARMS:-/var/run/olt/alarms}
OLT_PON_DEV=${OLT_PON_DEV:-pon0}
# the PON ports are UCI config pon sections (pon1, pon2...), each with its PON MAC table and bridge port (options
# table, dev); pon1 defaults to the two above
OLT_TABLE0=$OLT_TABLE OLT_PON_DEV0=$OLT_PON_DEV
# an ONU's onu_rx baseline: a forced ONU's (UCI config onu) on flash, an auto ONU's in RAM, relearned after a reboot
OLT_BASELINE=${OLT_BASELINE:-/etc/olt/rx_baseline}
OLT_BASELINE_RUN=${OLT_BASELINE_RUN:-/var/run/olt/rx_baseline}
OLT_WIFI_KEYS=${OLT_WIFI_KEYS:-/etc/olt/wifi_keys}	# "<sn> <band> <key>", root only: a key is never read back
OLT_PORT_KEYS="max_distance_km auth vlan laser fec_ds onu_isolation uplink_vlan line_profile"

# Flash is written only for a FORCED setting (an operator override): an auto ONU's state lives in RAM, and a call that
# changes nothing writes nothing.
# olt_uci_keep <config.section> <type> [<option>=<value>...]: saved and committed only when something differs
olt_uci_keep() {
	local sec=$1 type=$2 kv changed=
	shift 2
	[ "$(uci -q get "$sec")" = "$type" ] || { uci set "$sec=$type" || return 1; changed=1; }
	for kv; do
		[ "$(uci -q get "$sec.${kv%%=*}")" = "${kv#*=}" ] && continue
		uci set "$sec.$kv" || return 1
		changed=1
	done
	[ -z "$changed" ] || uci commit "${sec%%.*}"
}

# olt_uci_drop <config.section> [<option>...]: the options (none: the section) deleted and committed, only those present
olt_uci_drop() {
	local sec=$1 name changed=
	shift
	[ $# -gt 0 ] || set -- ""
	for name; do
		uci -q get "$sec${name:+.$name}" >/dev/null || continue
		uci delete "$sec${name:+.$name}" || return 1
		changed=1
	done
	[ -z "$changed" ] || uci commit "${sec%%.*}"
}

# olt_file_drop <file> <sn>: the serial's lines removed, the file rewritten only when it holds one
olt_file_drop() {
	[ -f "$1" ] && grep -q "^$2 " "$1" || return 0
	sed -i "/^$2 /d" "$1"
}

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
	uplink_vlan)
		olt_uplink_apply "$2"
		return
		;;
	line_profile)
		# the auto-add template: the profile's p-bit and upstream limit for the next ONU auth auto adds
		set -- $(olt_line_profile "$2")
		[ $# = 2 ] || return 1	# why: on stderr
		echo "set pbit $1" 2>/dev/null > "$OLT_TABLE" && echo "set us_mbps $2" 2>/dev/null > "$OLT_TABLE" || {
			echo "line_profile: p-bit $1, $2 Mbit/s refused by the PON MAC" >&2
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

# olt_uplink_vids: the C-VLANs of the port's ONUs (its table, the added ones in UCI) and its auto-add VLAN, sorted
olt_uplink_vids() {
	{
		sed -n 's/^onu .* vlan \([0-9]*\) .*/\1/p; s/^pon .* vlan \([0-9]*\) .*/\1/p' "$OLT_TABLE"
		uci -q show olt | sed -n "s/^olt\.onu_[^.]*\.vlan='\{0,1\}\([0-9]*\)'\{0,1\}$/\1/p"
	} | grep -vx 0 | sort -n -u | tr '\n' ' '
}

# olt_uplink_apply <transparent|filtered>: what the uplink receives of the port's ONUs, by the kernel bridge (netifd):
# transparent: no VLAN filtering, every C-VLAN passes tagged as the ONU sent it; filtered: VLAN filtering on, only the
# ONUs' C-VLANs (olt_uplink_vids) pass, tagged, on every port of the bridge. Rewritten and reloaded only on a change.
olt_uplink_apply() {
	local br sec vid dev want have name
	case "$1" in transparent|filtered) ;; *) echo "uplink_vlan: transparent or filtered, not '$1'" >&2; return 1 ;; esac
	br=$(readlink "/sys/class/net/$OLT_PON_DEV/master") || { echo "uplink_vlan: $OLT_PON_DEV is not a bridge port" >&2; return 1; }
	br=${br##*/}
	sec=$(uci -X -q show network | sed -n "s/^network\.\([^.]*\)\.name='$br'$/\1/p" | head -1)
	[ -n "$sec" ] || { echo "uplink_vlan: no UCI network device section names $br" >&2; return 1; }
	want=0
	[ "$1" = filtered ] && want="1 $(olt_uplink_vids)"
	have=$(uci -q get "network.$sec.vlan_filtering") || have=0
	[ "$have" = 1 ] && have="1 $(uci -X -q show network | sed -n "s/^network\.olt_${sec}_v\([0-9]*\)=bridge-vlan$/\1/p" | sort -n | tr '\n' ' ')"
	[ "$want" = "$have" ] && return 0
	for name in $(uci -X -q show network | sed -n "s/^network\.\(olt_${sec}_v[0-9]*\)=bridge-vlan$/\1/p"); do
		uci delete "network.$name"
	done
	uci set "network.$sec.vlan_filtering=${want%% *}"
	for vid in ${want#?}; do
		uci set "network.olt_${sec}_v$vid=bridge-vlan" && uci set "network.olt_${sec}_v$vid.device=$br" &&
			uci set "network.olt_${sec}_v$vid.vlan=$vid" || { echo "uplink_vlan: VLAN $vid not written" >&2; return 1; }
		for dev in /sys/class/net/$br/brif/*; do
			uci add_list "network.olt_${sec}_v$vid.ports=${dev##*/}:t"
		done
	done
	uci commit network && ubus call network reload || { echo "uplink_vlan: netifd refused the bridge change" >&2; return 1; }
}

# olt_onu_apply <sn> <vlan>: authorizes the serial on its C-VLAN (0: none) in the PON MAC; a filtered uplink admits it
olt_onu_apply() {
	echo "add $1 $2" 2>/dev/null > "$OLT_TABLE" || {
		echo "add $1 vlan $2: refused by the PON MAC (a serial not 4 letters + 8 hex digits, a VLAN over 4094, or no free ONU-ID)" >&2
		return 1
	}
	[ "$(cat "/sys/class/net/$OLT_PON_DEV/brport/bridge/bridge/vlan_filtering" 2>/dev/null)" = 1 ] || return 0
	olt_uplink_apply filtered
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

# olt_line_profile <id>: "<pbit> <us_mbps>" of UCI config line_profile 'lp_<id>' (us_mbps 0: no limit); profile 1
# exists without a section: p-bit 0, no limit. Unknown: non-zero, why on stderr
olt_line_profile() {
	local pbit us
	case "$1" in ''|*[!0-9]*) echo "line profile '$1': a number" >&2; return 1 ;; esac
	if [ "$(uci -q get "olt.lp_$1")" = line_profile ]; then
		pbit=$(uci -q get "olt.lp_$1.pbit") || pbit=0
		us=$(uci -q get "olt.lp_$1.us_mbps") || us=0
	elif [ "$1" = 1 ]; then
		pbit=0 us=0
	else
		echo "no line profile $1 (UCI config line_profile 'lp_$1')" >&2
		return 1
	fi
	echo "$pbit $us"
}

# olt_onu_line <sn> <id>: the line profile's p-bit and upstream limit to an added ONU (a change re-provisions it)
olt_onu_line() {
	local v
	v=$(olt_line_profile "$2") || return 1
	echo "line $1 $v" 2>/dev/null > "$OLT_TABLE" || {
		echo "line $1 profile $2 ($v): refused by the PON MAC (a serial it never heard, a p-bit over 7, over 1244 Mbit/s)" >&2
		return 1
	}
}

# olt_line_reapply <id>: a changed line profile to every added ONU and every port template using it (absent: 1)
olt_line_reapply() {
	local sec sn port lp e err=
	for sec in $(uci -q show olt | sed -n 's/^olt\.\(onu_[A-Za-z0-9]*\)=onu$/\1/p'); do
		lp=$(uci -q get "olt.$sec.line_profile") || lp=1
		[ "$lp" = "$1" ] || continue
		sn=$(uci -q get "olt.$sec.sn")
		port=$(uci -q get "olt.$sec.port") || port=pon1
		e="$port is not a PON port"
		olt_use_port "$port" && e=$(olt_onu_line "$sn" "$1" 2>&1) || err="$err${err:+; }$sn: $e"
	done
	for port in $(olt_ports); do
		lp=$(uci -q get "olt.$port.line_profile") || lp=1
		[ "$lp" = "$1" ] && olt_use_port "$port" || continue
		e=$(olt_port_apply line_profile "$1" 2>&1) || err="$err${err:+; }$port: $e"
	done
	[ -z "$err" ] || { echo "$err" >&2; return 1; }
}

# olt_onu_cmd <reboot|disable|enable> <sn>: an OMCI Reboot of the online ONU, or Disable_Serial_Number holding it in
# O7 (disable) until enable; refused: non-zero, why on stderr
olt_onu_cmd() {
	echo "$1 $2" 2>/dev/null > "$OLT_TABLE" || {
		case "$1" in
		reboot) echo "reboot $2: refused by the PON MAC (a serial it never heard, or an ONU not online)" >&2 ;;
		*) echo "$1 $2: refused by the PON MAC (a serial it never heard)" >&2 ;;
		esac
		return 1
	}
}

# olt_onu_delete <sn>: withdraws the serial's authorization (a disabled one enabled first); it falls back to the
# autofind table
olt_onu_delete() {
	olt_onu_cmd enable "$1" 2>/dev/null
	echo "delete $1" 2>/dev/null > "$OLT_TABLE" || {
		echo "delete $1: the PON MAC never heard this serial" >&2
		return 1
	}
}
