# SPDX-License-Identifier: GPL-2.0-or-later
# The OLT's Ethernet switch: the kernel bridge holding the PON port, set from UCI olt sections (OLT-MANAGEMENT.md):
#   vlan <any>      vid, name: the VLAN table; 1 is the default VLAN, untagged on every port whose pvid is 1
#   port <netdev>   one bridge port (a socket, a PON port, a lag): pvid (1), untagged, tagged (VIDs), isolate (0|1)
#   lag <netdev>    link aggregation: ports (of the bridge), mode (lacp|static), hash (layer2|layer2+3|layer3+4)
#   stp stp         enabled (0|1), priority, hello_time, max_age, forward_delay: RSTP by ustpd
#   mirror mirror   dest, ingress, egress: dest gets a copy of what these ports receive / send
# netifd keeps what survives a reboot (bridge-vlan sections, bonding devices, STP); the isolation flags, VLAN 1 on the
# ports leaving it and the mirror are runtime, applied again by /etc/init.d/olt-port when the bridge comes up.
OLT_MIRROR_STATE=${OLT_MIRROR_STATE:-/var/run/olt/mirror}	# "<dev> <ingress|egress> <dest>": the mirror filters ours
OLT_SWITCH_LOCK=${OLT_SWITCH_LOCK:-/var/lock/olt_switch.lock}	# rpcd's commit and olt-port's reload apply one at a time
OLT_MIRROR_PREF=32767	# before olt_l2_apply's filters: a frame is mirrored before a drop
OLT_BR_OPTS="ports vlan_filtering stp stp_proto priority hello_time max_age forward_delay"	# ours in the bridge section

olt_in() {
	local w=$1 x
	shift
	for x; do [ "$x" = "$w" ] && return 0; done
	return 1
}

olt_num_in() {	# <value> <min> <max>
	case "$1" in ''|*[!0-9]*) return 1 ;; esac
	[ "$1" -ge "$2" ] && [ "$1" -le "$3" ]
}

# olt_switch_bridge: the switch's bridge: the PON port's, else network.lan's (the Ethernet ports switch with no PON port up)
olt_switch_bridge() {
	local br
	olt_bridge 2>/dev/null && return 0
	br=$(uci -q get network.lan.device) && [ -d "/sys/class/net/$br/bridge" ] && { echo "$br"; return 0; }
	echo "no switch bridge: $OLT_PON_DEV is not a bridge port and network.lan's device is not a bridge" >&2
	return 1
}

olt_uplink_mode() {
	uci -q get olt.pon1.uplink_vlan || echo transparent
}

# olt_uplink_vids: the C-VLANs of the port's ONUs (its table, the added ones in UCI) and its auto-add VLAN, sorted
olt_uplink_vids() {
	{
		[ ! -e "$OLT_TABLE" ] || sed -n 's/^onu .* vlan \([0-9]*\) .*/\1/p; s/^pon .* vlan \([0-9]*\) .*/\1/p' "$OLT_TABLE"
		uci -q show olt | sed -n "s/^olt\.onu_[^.]*\.vlan='\{0,1\}\([0-9]*\)'\{0,1\}$/\1/p"
	} | grep -vx 0 | sort -n -u | tr '\n' ' '
}

# olt_uplink_apply <transparent|filtered>: what the uplink receives of the port's ONUs: transparent, no VLAN filtering,
# every C-VLAN passes as the ONU sent it; filtered, only the ONUs' C-VLANs (olt_uplink_vids) pass, tagged on every port
# without a VLAN setting of its own, and the switch's VLAN table on the ports that have one
olt_uplink_apply() {
	olt_switch_apply "$1"
}

# olt_switch_section <br>: the UCI network device section of the bridge
olt_switch_section() {
	local sec
	sec=$(uci -X -q show network | sed -n "s/^network\.\([^.]*\)\.name='$1'$/\1/p" | head -1)
	[ -n "$sec" ] || { echo "switch: no UCI network device section names $1" >&2; return 1; }
	echo "$sec"
}

# olt_switch_base <sec>: the bridge's ports as the board declared them, our lags expanded back to their members
olt_switch_base() {
	local p
	for p in $(uci -q get "network.$1.ports"); do
		if [ "$(uci -q get "network.olt_lag_$p")" = device ]; then uci -q get "network.olt_lag_$p.ports"; else echo "$p"; fi
	done
}

olt_switch_lagged() {
	local s
	for s in $(olt_sections lag); do uci -q get "olt.$s.ports"; done
}

# olt_switch_members <br>: the bridge ports once the lags are applied: its ports outside a lag, then each lag
olt_switch_members() {
	local p lagged lags
	lagged=$(olt_switch_lagged) lags=$(olt_sections lag)
	for p in /sys/class/net/$1/brif/*; do
		[ -e "$p" ] || continue
		olt_in "${p##*/}" $lagged $lags || echo "${p##*/}"
	done
	echo $lags
}

# olt_switch_check <mode> <sec>: every switch setting valid, or non-zero with each fault on stderr
olt_switch_check() {
	local mode=$1 sec=$2 s v table= err= base seen= u t o
	for s in $(olt_sections vlan); do
		v=$(uci -q get "olt.$s.vid")
		olt_num_in "$v" 2 4094 || { echo "vlan $s: vid 2..4094 (1 is the default VLAN), not '$v'" >&2; err=1; continue; }
		olt_in "$v" $table && { echo "vlan $s: VLAN $v is already in the table" >&2; err=1; }
		table="$table $v"
	done
	for s in $(olt_sections port); do
		v=$(uci -q get "olt.$s.pvid") || v=1
		u=$(uci -q get "olt.$s.untagged") t=$(uci -q get "olt.$s.tagged")
		[ "$mode" = filtered ] || [ "$v$u$t" = 1 ] || { echo "port $s: a VLAN setting needs uplink_vlan filtered" >&2; err=1; }
		[ "$v" = 1 ] || olt_in "$v" $table || { echo "port $s: pvid $v is not in the VLAN table" >&2; err=1; }
		for o in $u $t; do
			olt_in "$o" $table || { echo "port $s: VLAN $o is not in the VLAN table" >&2; err=1; }
		done
		for o in $t; do
			olt_in "$o" $v $u && { echo "port $s: VLAN $o both tagged and untagged" >&2; err=1; }
		done
		case "$(uci -q get "olt.$s.isolate")" in ''|0|1) ;; *) echo "port $s: isolate 0 or 1" >&2; err=1 ;; esac
	done
	base=$(olt_switch_base "$sec")
	for s in $(olt_sections lag); do
		case "$s" in [a-z]*) ;; *) echo "lag $s: a netdev name starting with a letter" >&2; err=1 ;; esac
		[ ${#s} -le 15 ] || { echo "lag $s: 15 characters at most" >&2; err=1; }
		[ ! -e "/sys/class/net/$s" ] || [ -e "/sys/class/net/$s/bonding" ] ||
			{ echo "lag $s: already a netdev that is not a lag" >&2; err=1; }
		v=$(uci -q get "olt.$s.ports")
		[ -n "$v" ] || { echo "lag $s: no ports" >&2; err=1; }
		for o in $v; do
			olt_in "$o" $base || { echo "lag $s: $o is not a port of the bridge" >&2; err=1; }
			olt_in "$o" $seen && { echo "lag $s: $o is already in a lag" >&2; err=1; }
			seen="$seen $o"
		done
		case "$(uci -q get "olt.$s.mode")" in ''|lacp|static) ;; *) echo "lag $s: mode lacp or static" >&2; err=1 ;; esac
		case "$(uci -q get "olt.$s.hash")" in ''|layer2|layer2+3|layer3+4) ;;
		*) echo "lag $s: hash layer2, layer2+3 or layer3+4" >&2; err=1 ;; esac
	done
	case "$(uci -q get olt.stp.enabled)" in ''|0|1) ;; *) echo "stp: enabled 0 or 1" >&2; err=1 ;; esac
	for o in "priority 0 61440" "hello_time 1 10" "max_age 6 40" "forward_delay 4 30"; do
		set -- $o
		v=$(uci -q get "olt.stp.$1") || continue
		olt_num_in "$v" "$2" "$3" || { echo "stp: $1 $2..$3, not '$v'" >&2; err=1; }
	done
	v=$(uci -q get olt.stp.priority) && olt_num_in "$v" 0 61440 && [ $((v % 4096)) != 0 ] &&
		{ echo "stp: priority a multiple of 4096" >&2; err=1; }
	v=$(uci -q get olt.mirror.dest) && {
		[ -e "/sys/class/net/$v" ] || { echo "mirror: dest $v is not a netdev" >&2; err=1; }
		for o in $(uci -q get olt.mirror.ingress) $(uci -q get olt.mirror.egress); do
			[ "$o" != "$v" ] || { echo "mirror: $v is both the dest and a source" >&2; err=1; }
			[ -e "/sys/class/net/$o" ] || { echo "mirror: source $o is not a netdev" >&2; err=1; }
		done
	}
	[ -z "$err" ]
}

# olt_switch_render <mode> <br> <sec>: the network UCI olt_switch_apply owns, one "network.<section>[.<option>]=<value>"
# line each, a list's items space-separated
olt_switch_render() {
	local mode=$1 br=$2 sec=$3 s p v f lagged ports= members onu vids list pvid u t
	lagged=$(olt_switch_lagged)
	for p in $(olt_switch_base "$sec"); do olt_in "$p" $lagged || ports="$ports $p"; done
	echo "network.$sec.ports=$(echo $ports $(olt_sections lag))"
	for s in $(olt_sections lag); do
		case "$(uci -q get "olt.$s.mode")" in static) v=balance-xor ;; *) v=802.3ad ;; esac
		echo "network.olt_lag_$s=device"
		echo "network.olt_lag_$s.type=bonding"
		echo "network.olt_lag_$s.name=$s"
		echo "network.olt_lag_$s.ports=$(echo $(uci -q get "olt.$s.ports"))"
		echo "network.olt_lag_$s.policy=$v"
		echo "network.olt_lag_$s.xmit_hash_policy=$(uci -q get "olt.$s.hash" || echo layer2)"
		echo "network.olt_lag_$s.use_carrier=1"
	done
	if [ "$(uci -q get olt.stp.enabled)" = 1 ]; then
		echo "network.$sec.stp=1"
		echo "network.$sec.stp_proto=rstp"
		for s in priority hello_time max_age forward_delay; do
			v=$(uci -q get "olt.stp.$s") && echo "network.$sec.$s=$v"
		done
	fi
	[ "$mode" = filtered ] || { echo "network.$sec.vlan_filtering=0"; return 0; }
	echo "network.$sec.vlan_filtering=1"
	members=$(olt_switch_members "$br") onu=$(olt_uplink_vids)
	vids=$(for s in $(olt_sections port); do uci -q get "olt.$s.pvid"; uci -q get "olt.$s.untagged"; uci -q get "olt.$s.tagged"; done)
	for v in $(echo $onu $vids | tr ' ' '\n' | grep -vx 1 | sort -n -u); do
		list=
		for p in $members; do
			pvid=$(uci -q get "olt.$p.pvid") u=$(uci -q get "olt.$p.untagged") t=$(uci -q get "olt.$p.tagged")
			if [ -n "$pvid$u$t" ]; then
				pvid=${pvid:-1}
				if [ "$v" = "$pvid" ]; then f='u*'; elif olt_in "$v" $u; then f=u; elif olt_in "$v" $t; then f=t; else continue; fi
			else
				olt_in "$v" $onu || continue
				f=t
			fi
			list="$list $p:$f"
		done
		[ -n "$list" ] || continue
		echo "network.olt_${sec}_v$v=bridge-vlan"
		echo "network.olt_${sec}_v$v.device=$br"
		echo "network.olt_${sec}_v$v.vlan=$v"
		echo "network.olt_${sec}_v$v.ports=${list# }"
	done
}

# olt_switch_actual <sec>: the same lines as UCI holds them now
olt_switch_actual() {
	uci -X -q show network | sed "s/'//g" |
		grep -E "^network\.(olt_$1_v[0-9]+|olt_lag_[A-Za-z0-9_]+)[.=]|^network\.$1\.($(echo $OLT_BR_OPTS | tr ' ' '|'))="
}

# olt_uci_set <lines> <list options>: "<config>.<section>[.<option>]=<value>" lines to UCI (uncommitted), each section
# created before its options, an option named in <list options> one add_list per word; the caller reads the result back
olt_uci_set() {
	local key value item
	set -f
	while IFS='=' read -r key value; do
		case "$key" in
		'') ;;
		*.*.*) if olt_in "${key##*.}" $2; then
				for item in $value; do uci add_list "$key=$item" || break 2; done
			else uci set "$key=$value" || break; fi ;;
		*) uci set "$key=$value" || break ;;
		esac
	done <<EOF
$(echo "$1" | grep -E '^[^.=]+\.[^.=]+=')
$(echo "$1" | grep -vE '^[^.=]+\.[^.=]+=')
EOF
	set +f
}

# olt_switch_write <sec> <want> <have>: our network sections and options replaced by <want>, committed
olt_switch_write() {
	local sec=$1 o
	for o in $(echo "$3" | sed -n 's/^network\.\(olt_[^.=]*\)=.*/\1/p'); do
		uci delete "network.$o" || { echo "switch: network.$o not removed" >&2; return 1; }
	done
	for o in $OLT_BR_OPTS; do uci -q delete "network.$sec.$o"; done
	olt_uci_set "$2" ports
	[ "$(olt_switch_actual "$sec" | sort)" = "$2" ] || { echo "switch: network UCI refused the change" >&2; return 1; }
	uci commit network
}

# olt_switch_settle <br>: waits (10 s at most) for netifd to make the bridge's ports what olt_switch_members expects
olt_switch_settle() {
	local n=0 want have
	want=$(olt_switch_members "$1" | tr ' ' '\n' | grep . | sort | tr '\n' ' ')
	while [ $n -lt 10 ]; do
		have=$(ls "/sys/class/net/$1/brif" 2>/dev/null | sort | tr '\n' ' ')
		[ "$have" = "$want" ] && return 0
		sleep 1
		n=$((n + 1))
	done
	echo "switch: $1 holds '$have', not '$want' after 10 s" >&2
	return 1
}

# olt_switch_runtime <mode> <br>: what netifd does not keep: each port's isolation flag, VLAN 1 off the ports whose pvid
# is another and back on the others, the mirror
olt_switch_runtime() {
	local mode=$1 br=$2 p want err= d
	for d in /sys/class/net/$br/brif/*; do
		[ -e "$d" ] || continue
		p=${d##*/}
		want=$(uci -q get "olt.$p.isolate") || want=0
		[ "$(cat "$d/isolated" 2>/dev/null)" = "$want" ] || echo "$want" 2>/dev/null > "$d/isolated" ||
			{ echo "isolate: $p refused" >&2; err=1; }
		[ "$mode" = filtered ] || continue
		want=$(uci -q get "olt.$p.pvid") || want=1
		if [ "$want" = 1 ]; then
			bridge vlan add dev "$p" vid 1 pvid untagged || { echo "vlan: $p refused VLAN 1" >&2; err=1; }
		elif bridge vlan show dev "$p" | grep -qE '[[:space:]]1([[:space:]]|$)'; then
			bridge vlan del dev "$p" vid 1 || { echo "vlan: $p kept VLAN 1" >&2; err=1; }
		fi
	done
	olt_mirror_apply || err=1
	[ -z "$err" ]
}

# olt_mirror_apply: the mirror (UCI olt.mirror) as tc matchall + mirred filters, rewritten only on a change
olt_mirror_apply() {
	local want= have= dest p dir dev err=
	mkdir -p "${OLT_MIRROR_STATE%/*}" || return 1
	if dest=$(uci -q get olt.mirror.dest); then
		for p in $(uci -q get olt.mirror.ingress); do want="$want$p ingress $dest "; done
		for p in $(uci -q get olt.mirror.egress); do want="$want$p egress $dest "; done
	fi
	[ -f "$OLT_MIRROR_STATE" ] && have=$(tr '\n' ' ' < "$OLT_MIRROR_STATE")
	[ "$want" = "$have" ] && return 0
	[ -f "$OLT_MIRROR_STATE" ] && while read -r dev dir dest; do
		[ -e "/sys/class/net/$dev" ] || continue
		tc filter del dev "$dev" "$dir" pref "$OLT_MIRROR_PREF" || { echo "mirror: $dev $dir not removed" >&2; err=1; }
	done < "$OLT_MIRROR_STATE"
	: > "$OLT_MIRROR_STATE" || return 1
	set -- $want
	while [ $# -ge 3 ]; do
		dev=$1 dir=$2 dest=$3
		shift 3
		tc qdisc show dev "$dev" | grep -q clsact || tc qdisc add dev "$dev" clsact ||
			{ echo "mirror: no clsact on $dev" >&2; err=1; continue; }
		tc filter add dev "$dev" "$dir" pref "$OLT_MIRROR_PREF" matchall action mirred egress mirror dev "$dest" ||
			{ echo "mirror: $dev $dir to $dest refused" >&2; err=1; continue; }
		echo "$dev $dir $dest" >> "$OLT_MIRROR_STATE"
	done
	[ -z "$err" ]
}

# olt_locked <function> [<arg>...]: runs it holding the lock that serialises rpcd's commits and olt-port's reloads
olt_locked() {
	{ flock 9 || { echo "no lock $OLT_SWITCH_LOCK" >&2; return 1; }; "$@"; } 9>"$OLT_SWITCH_LOCK"
}

# olt_switch_apply [<transparent|filtered>]: the switch settings and the uplink's VLAN mode (default: UCI's) to the
# bridge; netifd reloaded only on a change; refused: non-zero, each fault on stderr
olt_switch_apply() {
	olt_locked olt_switch_apply_locked "$@"
}

# olt_switch_apply_locked: olt_switch_apply's work, the lock held
olt_switch_apply_locked() {
	local mode=${1:-$(olt_uplink_mode)} br sec want p
	case "$mode" in transparent|filtered) ;; *) echo "uplink_vlan: transparent or filtered, not '$mode'" >&2; return 1 ;; esac
	br=$(olt_switch_bridge) || return 1
	sec=$(olt_switch_section "$br") || return 1
	olt_switch_check "$mode" "$sec" || return 1
	want=$(olt_switch_render "$mode" "$br" "$sec" | sort)
	if [ "$want" != "$(olt_switch_actual "$sec" | sort)" ]; then
		olt_switch_write "$sec" "$want" "$(olt_switch_actual "$sec")" || return 1
		# netifd builds a bond before it drops its members from the bridge: they leave it first
		for p in $(olt_switch_lagged); do
			[ ! -e "/sys/class/net/$br/brif/$p" ] || ip link set "$p" nomaster ||
				{ echo "switch: $p not released from $br for its lag" >&2; return 1; }
		done
		ubus call network reload || { echo "switch: netifd refused the bridge change" >&2; return 1; }
		olt_switch_settle "$br" || return 1
	fi
	olt_switch_runtime "$mode" "$br"
}

# olt_mac_flush [<port>] [<vid>]: the learnt MAC entries of the bridge (of one port, of one VLAN) removed
olt_mac_flush() {
	local br
	br=$(olt_switch_bridge) || return 1
	[ -z "$1" ] || [ -e "/sys/class/net/$br/brif/$1" ] || { echo "mac_flush: $1 is not a port of $br" >&2; return 1; }
	[ -z "$2" ] || olt_num_in "$2" 1 4094 || { echo "mac_flush: VLAN 1..4094, not '$2'" >&2; return 1; }
	bridge fdb flush dev "$br" ${1:+brport "$1"} ${2:+vlan "$2"} dynamic || { echo "mac_flush: $br refused" >&2; return 1; }
}
