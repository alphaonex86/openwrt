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
OLT_HGU=${OLT_HGU:-/etc/olt/hgu}	# "<sn> <item> <key>=<value>...": the routing ONUs' settings, root only, passwords in it
OLT_HGU_NODE=${OLT_HGU_NODE:-/proc/gpon_olt_hgu}	# where they go on an OLT whose PON is a node
OLT_UPGRADE=${OLT_UPGRADE:-/proc/gpon_olt_upgrade}	# every PON MAC's ONU image downloads (gpon_olt_upgrade.h)
OLT_ONU_IMAGE=${OLT_ONU_IMAGE:-/tmp/olt_onu_image}	# where an ONU image is uploaded, in RAM (its rpcd ACL)
OLT_PORT_KEYS="max_distance_km auth vlan laser fec_ds onu_isolation uplink_vlan line_profile service_profile mac_ageing mac_learn_limit"
OLT_TC_STATE=${OLT_TC_STATE:-/var/run/olt/tc}	# "<dev> <ingress|egress> <pref>": the tc filters olt_l2_apply owns
OLT_FDB_STATE=${OLT_FDB_STATE:-/var/run/olt/fdb}	# "<mac> <dev> <vlan>": the static FDB entries olt_l2_apply owns
OLT_TC_PREF=32768	# our filters from here up, before bridger's (0xbb00): a rewrite or a drop comes first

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
	mac_ageing|mac_learn_limit)
		olt_bridge_apply "$1" "$2"
		return
		;;
	line_profile|service_profile)
		olt_profile_template "${1%_profile}" "$2"
		return
		;;
	max_distance_km|vlan|laser|fec_ds) ;;
	*) echo "'$1' is not a PON port setting" >&2; return 1 ;;
	esac
	echo "set $1 $2" 2>/dev/null > "$OLT_TABLE" || {
		echo "$1 $2: refused by the PON MAC (unknown value, or a control it lacks: see the kernel log)" >&2
		return 1
	}
}

# olt_bridge: the bridge holding the PON port olt_use_port chose
olt_bridge() {
	local br
	br=$(readlink "/sys/class/net/$OLT_PON_DEV/master") || { echo "$OLT_PON_DEV is not a bridge port" >&2; return 1; }
	echo "${br##*/}"
}

# olt_bridge_apply <mac_ageing|mac_learn_limit> <value>: the MAC table of the PON port's bridge (every port of it):
# ageing in s (10..1000000), the learnt-entry limit (0: none; static entries do not count)
olt_bridge_apply() {
	local br
	case "$2" in ''|*[!0-9]*) echo "$1: a number, not '$2'" >&2; return 1 ;; esac
	br=$(olt_bridge) || return 1
	case "$1" in
	mac_ageing)
		[ "$2" -ge 10 ] && [ "$2" -le 1000000 ] || { echo "mac_ageing: 10 to 1000000 s, not $2" >&2; return 1; }
		echo $(($2 * 100)) 2>/dev/null > "/sys/class/net/$br/bridge/ageing_time" ||
			{ echo "mac_ageing: $br refused ageing_time" >&2; return 1; }
		;;
	mac_learn_limit)
		ip link set dev "$br" type bridge fdb_max_learned "$2" ||
			{ echo "mac_learn_limit: $br refused fdb_max_learned (an ip without it: ip-tiny or ip-full)" >&2; return 1; }
		;;
	*) echo "'$1' is not a bridge setting" >&2; return 1 ;;
	esac
}

# Service ports, UCI config service_port 'spt_<id>': the C-VLAN (vlan) one uplink bridge port (dev) carries as svlan:
# mode translate (the tag rewritten C <-> S) or qinq (an 802.1ad S tag pushed over the C one, popped on the way in).
# The bridge stays in C-VLANs: the rewrite is a tc flower + act_vlan pair on dev, egress and ingress.
# olt_service_port_check <dev> <vlan> <mode> <svlan>: a valid service port, else non-zero, why on stderr
olt_service_port_check() {
	local v
	case "$3" in translate|qinq) ;; *) echo "mode: translate or qinq, not '$3'" >&2; return 1 ;; esac
	for v in "$2" "$4"; do
		case "$v" in ''|*[!0-9]*) echo "VLAN '$v': 1 to 4094" >&2; return 1 ;; esac
		[ "$v" -ge 1 ] && [ "$v" -le 4094 ] || { echo "VLAN $v: 1 to 4094" >&2; return 1; }
	done
	[ -d "/sys/class/net/$1/brport" ] || { echo "dev '$1': not a bridge port" >&2; return 1; }
}

# MAC entries, UCI config mac 'mac_<12 hex digits>': mac, action static (pinned on port dev, optional vlan) or blackhole
# (dropped on every port of the PON ports' bridges, as source or destination).
# olt_mac_check <mac> <static|blackhole> [<dev> [<vlan>]]: a valid entry, else non-zero, why on stderr
olt_mac_check() {
	echo "$1" | grep -q -i '^[0-9a-f]\{2\}\(:[0-9a-f]\{2\}\)\{5\}$' || { echo "mac: aa:bb:cc:dd:ee:ff, not '$1'" >&2; return 1; }
	case "$2" in
	blackhole) return 0 ;;
	static) ;;
	*) echo "action: static or blackhole, not '$2'" >&2; return 1 ;;
	esac
	[ -d "/sys/class/net/$3/brport" ] || { echo "dev '$3': not a bridge port" >&2; return 1; }
	case "${4:-0}" in *[!0-9]*) echo "vlan '$4': 0 (none) to 4094" >&2; return 1 ;; esac
	[ "${4:-0}" -le 4094 ] || { echo "vlan $4: 0 (none) to 4094" >&2; return 1; }
	[ "${4:-0}" = 0 ] || [ "$(cat "/sys/class/net/$3/brport/bridge/bridge/vlan_filtering" 2>/dev/null)" = 1 ] ||
		{ echo "vlan $4: the bridge of $3 has no VLAN filtering (uplink_vlan filtered): no VLAN on its entries" >&2; return 1; }
}

# olt_sections <type>: the UCI olt sections of that type
olt_sections() {
	uci -q show olt | sed -n "s/^olt\.\([A-Za-z0-9_]*\)=$1$/\1/p"
}

# olt_l2_rules: "<dev> <ingress|egress> <protocol> <flower match and action>", one tc filter per line: each blackhole
# MAC dropped on every port of the PON ports' bridges, then each service port's VLAN rewrite (continue: the bridge's
# own filters, bridger's, still run)
olt_l2_rules() {
	local sec port br dev mac vid mode svid brs= bad=
	for port in $(olt_ports); do
		olt_use_port "$port" && br=$(olt_bridge 2>/dev/null) || continue
		case " $brs " in *" $br "*) ;; *) brs="$brs $br" ;; esac
	done
	for sec in $(olt_sections mac); do
		[ "$(uci -q get "olt.$sec.action")" = blackhole ] || continue
		mac=$(uci -q get "olt.$sec.mac")
		for br in $brs; do
			for dev in /sys/class/net/$br/brif/*; do
				echo "${dev##*/} ingress all src_mac $mac action drop"
				echo "${dev##*/} ingress all dst_mac $mac action drop"
			done
		done
	done
	for sec in $(olt_sections service_port); do
		dev=$(uci -q get "olt.$sec.dev") vid=$(uci -q get "olt.$sec.vlan")
		mode=$(uci -q get "olt.$sec.mode") svid=$(uci -q get "olt.$sec.svlan")
		olt_service_port_check "$dev" "$vid" "$mode" "$svid" 2>/dev/null || {
			echo "$sec: $(olt_service_port_check "$dev" "$vid" "$mode" "$svid" 2>&1)" >&2
			bad=1
			continue
		}
		case "$mode" in
		translate)
			echo "$dev egress 802.1Q vlan_id $vid action vlan modify id $svid continue"
			echo "$dev ingress 802.1Q vlan_id $svid action vlan modify id $vid continue"
			;;
		qinq)
			echo "$dev egress 802.1Q vlan_id $vid action vlan push id $svid protocol 802.1ad continue"
			echo "$dev ingress 802.1ad vlan_id $svid vlan_ethtype 802.1Q cvlan_id $vid action vlan pop continue"
			;;
		esac
	done
	[ -z "$bad" ]
}

# olt_l2_apply: the service ports, blackhole and static MAC entries of UCI to tc and the bridges' FDB; what it set
# before is removed first (OLT_TC_STATE, OLT_FDB_STATE). Any refusal: non-zero, every why on stderr
olt_l2_apply() {
	local rules dev dir pref proto rest sec mac vid err=
	rules=$(olt_l2_rules) || err=1
	mkdir -p "${OLT_TC_STATE%/*}" "${OLT_FDB_STATE%/*}" || return 1
	[ -f "$OLT_TC_STATE" ] && while read -r dev dir pref; do
		[ -e "/sys/class/net/$dev" ] || continue	# the netdev is gone, its filters with it
		tc filter del dev "$dev" "$dir" pref "$pref" || { echo "tc: $dev $dir pref $pref not removed" >&2; err=1; }
	done < "$OLT_TC_STATE"
	[ -f "$OLT_FDB_STATE" ] && while read -r mac dev vid; do
		[ -e "/sys/class/net/$dev" ] || continue
		bridge fdb del "$mac" dev "$dev" master $([ "$vid" = 0 ] || echo vlan "$vid") ||
			{ echo "fdb: $mac on $dev not removed" >&2; err=1; }
	done < "$OLT_FDB_STATE"
	: > "$OLT_TC_STATE" && : > "$OLT_FDB_STATE" || return 1
	pref=$OLT_TC_PREF
	while read -r dev dir proto rest; do
		[ -n "$dev" ] || continue
		tc qdisc show dev "$dev" | grep -q clsact || tc qdisc add dev "$dev" clsact ||
			{ echo "tc: no clsact on $dev" >&2; err=1; continue; }
		tc filter add dev "$dev" "$dir" pref "$pref" protocol "$proto" flower $rest ||
			{ echo "tc: $dev $dir $proto $rest refused" >&2; err=1; continue; }
		echo "$dev $dir $pref" >> "$OLT_TC_STATE"
		pref=$((pref + 1))
	done <<EOF
$rules
EOF
	for sec in $(olt_sections mac); do
		[ "$(uci -q get "olt.$sec.action")" = static ] || continue
		mac=$(uci -q get "olt.$sec.mac") dev=$(uci -q get "olt.$sec.dev") vid=$(uci -q get "olt.$sec.vlan") || vid=0
		bridge fdb replace "$mac" dev "$dev" master static $([ "$vid" = 0 ] || echo vlan "$vid") ||
			{ echo "fdb: static $mac on $dev refused" >&2; err=1; continue; }
		echo "$mac $dev $vid" >> "$OLT_FDB_STATE"
	done
	[ -z "$err" ]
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

# olt_hgu_table: the kernel file that takes and shows a routing ONU's settings; a PON node's ONU table takes none
olt_hgu_table() {
	[ -e "$OLT_HGU_NODE" ] && echo "$OLT_HGU_NODE" || echo "$OLT_TABLE"
}

# olt_onu_hgu <sn> <item> clear|"<key>=<value>...": one setting of a routing ONU (OLT-MANAGEMENT.md), sent over OMCI
olt_onu_hgu() {
	printf '%s\n' "hgu $1 $2 $3" 2>/dev/null > "$(olt_hgu_table)" || {
		echo "$2 of $1: refused (a key or value it does not know, one missing for this mode, a LAN port or VLAN of another WAN, or a serial never heard)" >&2
		return 1
	}
}

# olt_hgu_kept <sn> <item>: the stored setting, else nothing
olt_hgu_kept() {
	[ -r "$OLT_HGU" ] && sed -n "s/^$1 $2 //p" "$OLT_HGU"
}

# olt_hgu_keep <sn> <item> clear|"<key>=<value>...": stored for the next boot, the file rewritten only on a change
olt_hgu_keep() {
	local new=$3
	[ "$new" = clear ] && new=
	[ "$(olt_hgu_kept "$1" "$2")" = "$new" ] && return 0
	(
		umask 077
		mkdir -p "${OLT_HGU%/*}" || exit 1
		{ [ -r "$OLT_HGU" ] && grep -v "^$1 $2 " "$OLT_HGU"; [ -z "$new" ] || printf '%s\n' "$1 $2 $new"; } > "$OLT_HGU.new" &&
			mv "$OLT_HGU.new" "$OLT_HGU"
	)
}

# olt_hgu_apply: every stored setting to the kernel, which sends only what an ONU does not have; why on stderr
olt_hgu_apply() {
	local sn item settings port err=
	[ -r "$OLT_HGU" ] || return 0
	while read -r sn item settings; do
		port=$(uci -q get "olt.onu_$sn.port") || port=pon1
		olt_use_port "$port" && olt_onu_hgu "$sn" "$item" "$settings" || err=1
	done < "$OLT_HGU"
	[ -z "$err" ]
}

# olt_wifi_key <sn> <band>: the stored key, else nothing
olt_wifi_key() {
	[ -r "$OLT_WIFI_KEYS" ] && sed -n "s/^$1 $2 //p" "$OLT_WIFI_KEYS"
}

# Profiles, UCI config <kind>_profile '<prefix>_<id>': line (lp_: pbit, us_mbps, cir_mbps, cbs, pbs, gems) and service (sp_: uni,
# mac_limit, uni_mac_limit). Profile 1 of each
# kind exists without a section; an option absent takes its default. ONUs and ports name theirs by option
# <kind>_profile (absent: 1).
# olt_profile_def <kind>: "<uci type> <section prefix> <kernel verb> <option>..."
olt_profile_def() {
	case "$1" in
	line) echo "line_profile lp line pbit us_mbps cir_mbps cbs pbs gems" ;;
	service) echo "service_profile sp service uni mac_limit uni_mac_limit" ;;
	*) echo "'$1' is not a profile kind: line or service" >&2; return 1 ;;
	esac
}

# olt_profile_check <option> <value>: a valid value, else non-zero, why on stderr
olt_profile_check() {
	case "$1:$2" in
	pbit:[0-7]|uni:tag|uni:transparent|gems:none) return 0 ;;
	gems:*[!0-9a-f/,]*|gems:) ;;
	gems:*) return 0 ;;	# the PON MAC checks the rest
	us_mbps:*[!0-9]*|us_mbps:|cir_mbps:*[!0-9]*|cir_mbps:) ;;
	us_mbps:*|cir_mbps:*) [ "$2" -le 1244 ] && return 0 ;;
	cbs:*[!0-9]*|cbs:|pbs:*[!0-9]*|pbs:) ;;
	cbs:*|pbs:*) [ "$2" -le 999999 ] && return 0 ;;
	mac_limit:*[!0-9]*|mac_limit:|uni_mac_limit:*[!0-9]*|uni_mac_limit:) ;;
	mac_limit:*|uni_mac_limit:*) [ "$2" -le 255 ] && return 0 ;;
	esac
	case "$1" in
	pbit) echo "pbit: 0 to 7, not '$2'" >&2 ;;
	us_mbps) echo "us_mbps: 0 (no limit) to 1244, not '$2'" >&2 ;;
	cir_mbps) echo "cir_mbps: the committed upstream rate, 0 to us_mbps, not '$2'" >&2 ;;
	cbs|pbs) echo "$1: a burst in bytes, 0 to 999999 (none without us_mbps), not '$2'" >&2 ;;
	uni) echo "uni: tag (the ONU tags with its C-VLAN) or transparent (the subscriber tags), not '$2'" >&2 ;;
	mac_limit) echo "mac_limit: 0 (no limit) to 255 MAC addresses the ONU learns, not '$2'" >&2 ;;
	uni_mac_limit) echo "uni_mac_limit: 0 (no limit) to 255 MAC addresses each Ethernet UNI learns, not '$2'" >&2 ;;
	gems) echo "gems: none, or <T-CONT 0..3>/<VLAN>/<p-bits hex>/<Mbit/s>[/<CIR Mbit/s>/<CBS>/<PBS>][,...] (the GEM ports beyond the service's), not '$2'" >&2 ;;
	esac
	return 1
}

# olt_profile <kind> <id>: the profile's option values, in olt_profile_def order (absent: gems none, uni tag, any other 0).
# Unknown: non-zero, why on stderr
olt_profile() {
	local def sec opt v out=
	def=$(olt_profile_def "$1") || return 1
	set -- "$2" $def
	case "$1" in ''|*[!0-9]*) echo "profile '$1': a number" >&2; return 1 ;; esac
	sec=olt.$3_$1
	[ "$(uci -q get "$sec")" = "$2" ] || [ "$1" = 1 ] || { echo "no $2 $1 (UCI config $2 '$3_$1')" >&2; return 1; }
	shift 4
	for opt; do
		v=$(uci -q get "$sec.$opt") || case "$opt" in uni) v=tag ;; gems) v=none ;; *) v=0 ;; esac
		out="$out${out:+ }$v"
	done
	echo "$out"
}

# olt_onu_profile <kind> <sn> <id>: the profile's values to an added ONU (a change re-provisions it)
olt_onu_profile() {
	local v verb gems=
	v=$(olt_profile "$1" "$3") || return 1
	[ "$1" = line ] && { gems=${v##* }; v=${v% *}; }	# gems is its own kernel verb
	set -- "$1" "$2" "$3" $(olt_profile_def "$1")
	verb=$6
	echo "$verb $2 $v" 2>/dev/null > "$OLT_TABLE" || {
		echo "$verb $2 profile $3 ($v): refused by the PON MAC (a serial it never heard, or a value out of range)" >&2
		return 1
	}
	[ -z "$gems" ] || echo "gems $2 $gems" 2>/dev/null > "$OLT_TABLE" || {
		echo "gems $2 profile $3 ($gems): refused by the PON MAC (two GEM ports of one VLAN sharing a p-bit, the service GEM left no p-bit, VLAN 0 beside others, more than 4 T-CONTs or 8 GEM ports)" >&2
		return 1
	}
}

# olt_profile_template <kind> <id>: the port's auto-add template (olt_use_port) takes the profile for the next ONU
# auth auto adds
olt_profile_template() {
	local v
	v=$(olt_profile "$1" "$2") || return 1
	set -- $1 $v
	case "$1" in
	line) echo "set pbit $2" 2>/dev/null > "$OLT_TABLE" && echo "set us_cbs 0" 2>/dev/null > "$OLT_TABLE" &&
		echo "set us_pbs 0" 2>/dev/null > "$OLT_TABLE" && echo "set us_cir_mbps 0" 2>/dev/null > "$OLT_TABLE" &&
		echo "set us_mbps $3" 2>/dev/null > "$OLT_TABLE" && echo "set us_cir_mbps $4" 2>/dev/null > "$OLT_TABLE" &&
		echo "set us_cbs $5" 2>/dev/null > "$OLT_TABLE" && echo "set us_pbs $6" 2>/dev/null > "$OLT_TABLE" &&
		echo "gems auto $7" 2>/dev/null > "$OLT_TABLE" ;;
	service) [ "$2" = transparent ] && v=1 || v=0
		echo "set uni_transparent $v" 2>/dev/null > "$OLT_TABLE" && echo "set mac_limit $3" 2>/dev/null > "$OLT_TABLE" &&
		echo "set uni_mac_limit $4" 2>/dev/null > "$OLT_TABLE" ;;
	esac || { echo "$1 profile: auto-add template refused by the PON MAC" >&2; return 1; }
}

# olt_profile_reapply <kind> <id>: a changed profile to every added ONU and every port template using it
olt_profile_reapply() {
	local sec sn port id e err=
	for sec in $(uci -q show olt | sed -n 's/^olt\.\(onu_[A-Za-z0-9]*\)=onu$/\1/p'); do
		id=$(uci -q get "olt.$sec.$1_profile") || id=1
		[ "$id" = "$2" ] || continue
		sn=$(uci -q get "olt.$sec.sn")
		port=$(uci -q get "olt.$sec.port") || port=pon1
		e="$port is not a PON port"
		olt_use_port "$port" && e=$(olt_onu_profile "$1" "$sn" "$2" 2>&1) || err="$err${err:+; }$sn: $e"
	done
	for port in $(olt_ports); do
		id=$(uci -q get "olt.$port.$1_profile") || id=1
		[ "$id" = "$2" ] && olt_use_port "$port" || continue
		e=$(olt_profile_template "$1" "$2" 2>&1) || err="$err${err:+; }$port: $e"
	done
	[ -z "$err" ] || { echo "$err" >&2; return 1; }
}

# olt_profile_users <kind> <id>: the UCI sections (ONUs, ports) naming it
olt_profile_users() {
	uci -q show olt | sed -n "s/^olt\.\([^.]*\)\.$1_profile='\{0,1\}$2'\{0,1\}$/\1/p"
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

# olt_onu_upgrade <sn> <file>: starts the image's OMCI download to the online ONU, which then activates and commits it.
# <file> is an upload ($OLT_ONU_IMAGE*), always removed: the PON MAC driver keeps its own copy. Refused: non-zero, why on stderr
olt_onu_upgrade() {
	local err=
	case "${2#"$OLT_ONU_IMAGE"}" in "$2"|*/*) echo "file: only an upload $OLT_ONU_IMAGE*" >&2; return 1 ;; esac
	[ -f "$2" ] && [ ! -L "$2" ] || { echo "$2: no such upload" >&2; return 1; }
	case "$1" in ''|*[!A-Za-z0-9]*) err="sn: letters and digits only" ;; esac
	if [ -n "$err" ]; then
		:
	elif [ ! -e "$OLT_UPGRADE" ]; then
		err="no PON MAC here can upgrade an ONU"
	elif ! grep -q "^sn $1 " "$OLT_UPGRADE"; then
		err="the PON MAC never heard this serial"
	elif ! grep -q "^sn $1 online 1 " "$OLT_UPGRADE"; then
		err="the ONU is not online"
	else
		err=$(echo "$1 $2" 2>&1 >"$OLT_UPGRADE") && err= || err="refused by the PON MAC: ${err##*: }"
		case "$err" in *busy) err="$err (one image at a time)" ;; esac
	fi
	rm -f "$2" || err="${err:+$err; }$2 not removed"
	[ -z "$err" ] || { echo "upgrade $1: $err" >&2; return 1; }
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

# the switch (VLAN table, port VLANs and isolation, lags, RSTP, mirror) and the uplink VLAN mode
. "${OLT_SWITCH_SH:-/lib/functions/olt_switch.sh}"
# the management ACL (firewall4)
. "${OLT_ACL_SH:-/lib/functions/olt_acl.sh}"
