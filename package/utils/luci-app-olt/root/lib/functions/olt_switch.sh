# SPDX-License-Identifier: GPL-2.0-or-later
# The OLT's Ethernet switch: the kernel bridge holding the PON port, set from UCI olt sections (OLT-MANAGEMENT.md):
#   vlan <any>      vid, name: the VLAN table; 1 is the default VLAN, untagged on every port whose pvid is 1
#   port <netdev>   one bridge port (a socket, a PON port, a lag): pvid (1), untagged, tagged (VIDs), isolate (0|1)
#   lag <netdev>    link aggregation: ports (of the bridge), mode (lacp|static), hash (layer2|layer2+3|layer3+4)
#   stp stp         enabled (0|1), priority, hello_time, max_age, forward_delay: RSTP by ustpd
#   mirror mirror   dest, ingress, egress: dest gets a copy of what these ports receive / send
#   port <netdev>   also: storm_broadcast, storm_multicast (IPv4/IPv6 group MACs), storm_unicast (unknown MACs, only a
#                   socket whose hardware limits them) in storm_unit kbps (16..) or pps; the G01's sockets boot with
#                   stock's hardware limits on broadcast and unknown unicast until one is set;
#                   storm_ifg (0|1: the 20-byte preamble + gap counted); mac_limit (dynamic MACs, then the port is locked),
#                   mac_auth (0|1: locked, only its static MACs pass), mac_flapping (0|1: a MAC moving to/from it is
#                   logged by olt-fdbwatch); prio (0..7: the 802.1p of its untagged frames, filtered); igmp_router (0|1: static multicast router port), igmp_fast_leave (0|1)
#   port <netdev>   also: rate_ingress, rate_egress (64..10240000 kbit/s of all it receives / sends), refused by a port
#                   whose hardware has no limiter
#   protocol_vlan <any>  port, ethertype (0x0600..0xffff), vid, prio (0..7): the port's untagged frames of that type in vid
#   igmp igmp       snooping, querier (0|1), aging, last_member_interval (s), last_member_count, unknown (flood|drop)
#   mdb <any>       group (IPv4/IPv6 multicast address), port, vid: a static group member
# netifd keeps what survives a reboot (bridge-vlan sections, bonding devices, STP); the isolation flags, VLAN 1 on the
# ports leaving it, the mirror, the port rates, the storm/protocol VLAN filters, the port locks and the IGMP timers are runtime, applied again by /etc/init.d/olt-port when the bridge comes up.
OLT_MIRROR_STATE=${OLT_MIRROR_STATE:-/var/run/olt/mirror}	# "<dev> <ingress|egress> <dest>": the mirror filters ours
OLT_RATE_STATE=${OLT_RATE_STATE:-/var/run/olt/rate}	# "<dev> <ingress|egress> <kbit/s>": the rate filters ours
OLT_SWITCH_LOCK=${OLT_SWITCH_LOCK:-/var/lock/olt_switch.lock}	# rpcd's commit and olt-port's reload apply one at a time
OLT_PORT_TC_STATE=${OLT_PORT_TC_STATE:-/var/run/olt/port_tc}	# "<dev> <pref> <protocol> <flower...>": olt_port_tc_apply's
OLT_MDB_STATE=${OLT_MDB_STATE:-/var/run/olt/mdb}	# "<port> <group> <vid>": the static groups olt_igmp_runtime added
OLT_RATE_PREF=32698	# in the port's hardware, the CPU's filters never see it
OLT_MIRROR_PREF=32699	# first: a frame is mirrored before a storm drop or a protocol VLAN
OLT_PORT_PREF=32700	# storm control and protocol VLANs up to 32767, before olt_l2_apply's (OLT_TC_PREF) and bridger's
OLT_BR_OPTS="ports vlan_filtering stp stp_proto priority hello_time max_age forward_delay igmp_snooping multicast_querier"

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
	olt_port_ctl_check "$mode" "$table" || err=1
	[ -z "$err" ]
}

# olt_port_ctl_check <mode> <VLAN table>: the storm, MAC, IGMP and protocol VLAN settings valid, or non-zero with each
# fault on stderr
olt_port_ctl_check() {
	local mode=$1 table=$2 s v o p e seen= err=
	for s in $(olt_sections port); do
		for o in storm_broadcast storm_multicast storm_unicast; do
			v=$(uci -q get "olt.$s.$o") || continue
			olt_num_in "$v" 1 100000000 || { echo "port $s: $o 1..100000000, not '$v'" >&2; err=1; continue; }
			[ "$(uci -q get "olt.$s.storm_unit")" = pps ] || [ "$v" -ge 16 ] ||
				{ echo "port $s: $o 16 kbit/s at least" >&2; err=1; }
		done
		case "$(uci -q get "olt.$s.storm_unit")" in ''|kbps|pps) ;; *) echo "port $s: storm_unit kbps or pps" >&2; err=1 ;; esac
		for o in rate_ingress rate_egress; do
			v=$(uci -q get "olt.$s.$o") || continue
			olt_num_in "$v" 64 10240000 || { echo "port $s: $o 64..10240000 kbit/s, not '$v'" >&2; err=1; }
		done
		for o in storm_ifg mac_auth mac_flapping igmp_router igmp_fast_leave; do
			case "$(uci -q get "olt.$s.$o")" in ''|0|1) ;; *) echo "port $s: $o 0 or 1" >&2; err=1 ;; esac
		done
		v=$(uci -q get "olt.$s.prio") && { olt_num_in "$v" 0 7 && [ "$mode" = filtered ] ||
			{ echo "port $s: prio 0..7, with uplink_vlan filtered" >&2; err=1; }; }
		v=$(uci -q get "olt.$s.mac_limit") && { olt_num_in "$v" 1 65535 || { echo "port $s: mac_limit 1..65535, not '$v'" >&2; err=1; }; }
		[ -n "$v" ] && [ "$(uci -q get "olt.$s.mac_auth")" = 1 ] && { echo "port $s: mac_limit or mac_auth, not both" >&2; err=1; }
	done
	for s in $(olt_sections protocol_vlan); do
		p=$(uci -q get "olt.$s.port") e=$(uci -q get "olt.$s.ethertype") v=$(uci -q get "olt.$s.vid")
		[ "$mode" = filtered ] || { echo "protocol_vlan $s: needs uplink_vlan filtered" >&2; err=1; }
		case "$e" in 0x[0-9a-fA-F][0-9a-fA-F][0-9a-fA-F]|0x[0-9a-fA-F][0-9a-fA-F][0-9a-fA-F][0-9a-fA-F]) ;; *) e=0 ;; esac
		if [ $((e)) -lt 1536 ] || olt_in "$((e))" 33024 34984 37120; then
			echo "protocol_vlan $s: ethertype 0x0600..0xffff in hex, not a VLAN tag, not '$(uci -q get "olt.$s.ethertype")'" >&2; err=1
		fi
		olt_in "$v" $(uci -q get "olt.$p.pvid") $(uci -q get "olt.$p.untagged") $(uci -q get "olt.$p.tagged") ||
			{ echo "protocol_vlan $s: VLAN '$v' is not one of port '$p''s VLANs" >&2; err=1; }
		olt_in "$p/$((e))" $seen && { echo "protocol_vlan $s: port $p already maps $e" >&2; err=1; }
		seen="$seen $p/$((e))"
		v=$(uci -q get "olt.$s.prio") && { olt_num_in "$v" 0 7 || { echo "protocol_vlan $s: prio 0..7" >&2; err=1; }; }
	done
	for o in "aging 1 3000" "last_member_interval 1 25" "last_member_count 1 10"; do
		set -- $o
		v=$(uci -q get "olt.igmp.$1") || continue
		olt_num_in "$v" "$2" "$3" || { echo "igmp: $1 $2..$3, not '$v'" >&2; err=1; }
	done
	for o in snooping querier; do
		case "$(uci -q get "olt.igmp.$o")" in ''|0|1) ;; *) echo "igmp: $o 0 or 1" >&2; err=1 ;; esac
	done
	case "$(uci -q get olt.igmp.unknown)" in ''|flood|drop) ;; *) echo "igmp: unknown flood or drop" >&2; err=1 ;; esac
	for s in $(olt_sections mdb); do
		[ "$(uci -q get olt.igmp.snooping)" = 1 ] || { echo "mdb $s: a static group needs igmp snooping 1" >&2; err=1; }
		case "$(uci -q get "olt.$s.group")" in
		22[4-9].*|23[0-9].*|[fF][fF]*:*) ;;
		*) echo "mdb $s: group an IPv4 or IPv6 multicast address, not '$(uci -q get "olt.$s.group")'" >&2; err=1 ;;
		esac
		v=$(uci -q get "olt.$s.vid") && { [ "$mode" = filtered ] && olt_in "$v" 1 $table ||
			{ echo "mdb $s: vid needs uplink_vlan filtered and a VLAN of the table" >&2; err=1; }; }
	done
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
	for s in snooping querier; do
		[ "$(uci -q get "olt.igmp.$s")" = 1 ] || continue
		[ "$s" = snooping ] && echo "network.$sec.igmp_snooping=1" || echo "network.$sec.multicast_querier=1"
	done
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
# is another and back on the others, the mirror, the port rates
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
	olt_rate_apply || err=1
	olt_port_tc_apply "$mode" "$br" || err=1
	olt_igmp_runtime "$br" || err=1
	for d in /sys/class/net/$br/brif/*; do
		[ ! -e "$d" ] || olt_port_lock "$br" "${d##*/}" || err=1
	done
	[ -z "$err" ]
}

# olt_port_tc_rules <mode> <br>: "<dev> <protocol> <flower match and action>", one ingress filter per line: each
# protocol VLAN (a tag pushed on an untagged frame of that type), then each port's storm policers (a frame over the
# rate dropped, else on to the next filters). The socket's hardware takes the broadcast and unknown unicast ones first;
# only the lookup of the hardware knows an unknown MAC at ingress, so that one is skip_sw. The multicast ones act on the
# CPU: their mark keeps a policed stream out of the hardware (eth_mc_offload.h), which would skip the policer.
olt_port_tc_rules() {
	local mode=$1 br=$2 s p v d unit rate police pv=
	[ "$mode" = filtered ] && for s in $(olt_sections protocol_vlan); do
		p=$(uci -q get "olt.$s.port") v=$(uci -q get "olt.$s.prio") || v=0
		[ -e "/sys/class/net/$br/brif/$p" ] || continue
		echo "$p $(uci -q get "olt.$s.ethertype") action vlan push id $(uci -q get "olt.$s.vid") priority $v pipe action gact continue"
	done
	for d in /sys/class/net/$br/brif/*; do
		[ -e "$d" ] || continue
		p=${d##*/}
		v=$(uci -q get "olt.$p.prio") && [ "$mode" = filtered ] && pv="$pv
$p all num_of_vlans 0 action vlan push id $(uci -q get "olt.$p.pvid" || echo 1) priority $v pipe action gact continue"
		unit=$(uci -q get "olt.$p.storm_unit") || unit=kbps
		for s in broadcast multicast unicast; do
			rate=$(uci -q get "olt.$p.storm_$s") || continue
			if [ "$unit" = pps ]; then
				police="pkts_rate $rate pkts_burst $((rate / 10 > 8 ? rate / 10 : 8))"	# 100 ms of the rate
			else
				police="rate ${rate}kbit burst $((rate * 125 / 10 > 3200 ? rate * 125 / 10 : 3200))"
				[ "$(uci -q get "olt.$p.storm_ifg")" = 1 ] && police="$police overhead 20"
			fi
			police="action police $police conform-exceed drop/continue"
			case "$s" in
			broadcast) echo "$p all dst_mac ff:ff:ff:ff:ff:ff $police" ;;
			unicast) echo "$p all l2_miss 1 dst_mac 00:00:00:00:00:00/01:00:00:00:00:00 skip_sw $police" ;;
			multicast)
				police="${police%continue}pipe action skbedit mark 1 continue"
				echo "$p all dst_mac 01:00:5e:00:00:00/25 $police"
				echo "$p all dst_mac 33:33:00:00:00:00/16 $police"
				;;
			esac
		done
	done
	[ -z "$pv" ] || echo "${pv#?}"	# last: a protocol VLAN already tagged its frames
}

# olt_port_tc_apply <mode> <br>: olt_port_tc_rules on the ports' ingress, rewritten only on a change
olt_port_tc_apply() {
	local want have dev pref proto rest err=
	mkdir -p "${OLT_PORT_TC_STATE%/*}" || return 1
	want=$(olt_port_tc_rules "$1" "$2")
	[ -f "$OLT_PORT_TC_STATE" ] && have=$(cut -d' ' -f1,3- "$OLT_PORT_TC_STATE")
	[ "$want" = "$have" ] && return 0
	[ -f "$OLT_PORT_TC_STATE" ] && while read -r dev pref rest; do
		[ -e "/sys/class/net/$dev" ] || continue
		tc filter del dev "$dev" ingress pref "$pref" || { echo "port tc: $dev pref $pref not removed" >&2; err=1; }
	done < "$OLT_PORT_TC_STATE"
	: > "$OLT_PORT_TC_STATE" || return 1
	pref=$OLT_PORT_PREF
	while read -r dev proto rest; do
		[ -n "$dev" ] || continue
		[ "$pref" -lt "$OLT_TC_PREF" ] || { echo "port tc: more than $((OLT_TC_PREF - OLT_PORT_PREF)) filters" >&2; err=1; break; }
		tc qdisc show dev "$dev" | grep -q clsact || tc qdisc add dev "$dev" clsact ||
			{ echo "port tc: no clsact on $dev" >&2; err=1; continue; }
		tc filter add dev "$dev" ingress pref "$pref" protocol "$proto" flower $rest ||
			{ echo "port tc: $dev $proto $rest refused" >&2; err=1; continue; }
		echo "$dev $pref $proto $rest" >> "$OLT_PORT_TC_STATE"
		pref=$((pref + 1))
	done <<EOF
$want
EOF
	[ -z "$err" ]
}

# olt_sysfs_set <file> <value>: written only when it differs
olt_sysfs_set() {
	[ "$(cat "$1" 2>/dev/null)" = "$2" ] || echo "$2" 2>/dev/null > "$1" || { echo "sysfs: $1 refused $2" >&2; return 1; }
}

# olt_igmp_runtime <br>: the snooping timers (kernel defaults when unset), each port's router/fast-leave flags and
# unknown-multicast flooding, the static groups (OLT_MDB_STATE: what it added before removed first)
olt_igmp_runtime() {
	local br=$1 b=/sys/class/net/$1/bridge d p v g s err=
	v=$(uci -q get olt.igmp.aging) && v=$((v * 100)) || v=26000
	olt_sysfs_set "$b/multicast_membership_interval" "$v" || err=1
	v=$(uci -q get olt.igmp.last_member_interval) && v=$((v * 100)) || v=100
	olt_sysfs_set "$b/multicast_last_member_interval" "$v" || err=1
	v=$(uci -q get olt.igmp.last_member_count) || v=2
	olt_sysfs_set "$b/multicast_last_member_count" "$v" || err=1
	for d in /sys/class/net/$br/brif/*; do
		[ -e "$d" ] || continue
		p=${d##*/}
		[ "$(uci -q get "olt.$p.igmp_router")" = 1 ] && v=2 || v=1
		olt_sysfs_set "$d/multicast_router" "$v" || err=1
		v=$(uci -q get "olt.$p.igmp_fast_leave") || v=0
		olt_sysfs_set "$d/multicast_fast_leave" "$v" || err=1
		[ "$(uci -q get olt.igmp.unknown)" = drop ] && v=off || v=on
		bridge -d link show dev "$p" | grep -q "mcast_flood $v" || bridge link set dev "$p" mcast_flood "$v" ||
			{ echo "igmp: $p refused mcast_flood $v" >&2; err=1; }
	done
	mkdir -p "${OLT_MDB_STATE%/*}" || return 1
	[ -f "$OLT_MDB_STATE" ] && while read -r p g v; do
		[ -e "/sys/class/net/$p" ] || continue
		bridge mdb del dev "$br" port "$p" grp "$g" $([ "$v" = 0 ] || echo vid "$v") 2>/dev/null
	done < "$OLT_MDB_STATE"
	: > "$OLT_MDB_STATE" || return 1
	for s in $(olt_sections mdb); do
		p=$(uci -q get "olt.$s.port") g=$(uci -q get "olt.$s.group") v=$(uci -q get "olt.$s.vid") || v=0
		bridge mdb replace dev "$br" port "$p" grp "$g" permanent $([ "$v" = 0 ] || echo vid "$v") ||
			{ echo "mdb $s: $g on $p refused" >&2; err=1; continue; }
		echo "$p $g $v" >> "$OLT_MDB_STATE"
	done
	[ -z "$err" ]
}

# olt_port_lock <br> <port>: the port locked (a frame from a MAC it has not learnt nor holds static is dropped) when
# mac_auth is on or its dynamic MACs reached mac_limit, unlocked otherwise; olt-fdbwatch runs it on each FDB event
olt_port_lock() {
	local br=$1 p=$2 want=off lim n
	if [ "$(uci -q get "olt.$p.mac_auth")" = 1 ]; then
		want=on
	elif lim=$(uci -q get "olt.$p.mac_limit"); then
		n=$(bridge fdb show br "$br" brport "$p" | grep -cvE ' (permanent|static)( |$)')
		[ "$n" -lt "$lim" ] || want=on
	fi
	bridge -d link show dev "$p" | grep -q "locked $want" && return 0
	bridge link set dev "$p" locked "$want" || { echo "mac limit: $p refused locked $want" >&2; return 1; }
}

# olt_mirror_add <dev> <ingress|egress> <dest>: by the switch when it can (a flow it forwards never reaches the CPU), else
# by the CPU
olt_mirror_add() {
	tc filter add dev "$1" "$2" pref "$OLT_MIRROR_PREF" matchall skip_sw action mirred egress mirror dev "$3" 2>/dev/null ||
		tc filter add dev "$1" "$2" pref "$OLT_MIRROR_PREF" matchall action mirred egress mirror dev "$3"
}

# olt_rate_add <dev> <ingress|egress> <kbit/s>: by the port's hardware only (a flow it forwards never reaches the CPU)
olt_rate_add() {
	tc filter add dev "$1" "$2" pref "$OLT_RATE_PREF" matchall skip_sw action police rate "${3}kbit" burst 64k conform-exceed drop
}

# olt_matchall_apply <mirror|rate> <state file> <pref> <"dev direction argument "...>: these filters, each added by
# olt_<mirror|rate>_add, in place of the ones the state file lists; rewritten only on a change
olt_matchall_apply() {
	local what=$1 state=$2 pref=$3 want=$4 have= dev dir arg err=
	mkdir -p "${state%/*}" || return 1
	[ -f "$state" ] && have=$(tr '\n' ' ' < "$state")
	[ "$want" = "$have" ] && return 0
	[ -f "$state" ] && while read -r dev dir arg; do
		[ -e "/sys/class/net/$dev" ] || continue
		tc filter del dev "$dev" "$dir" pref "$pref" || { echo "$what: $dev $dir not removed" >&2; err=1; }
	done < "$state"
	: > "$state" || return 1
	set -- $want
	while [ $# -ge 3 ]; do
		dev=$1 dir=$2 arg=$3
		shift 3
		tc qdisc show dev "$dev" | grep -q clsact || tc qdisc add dev "$dev" clsact ||
			{ echo "$what: no clsact on $dev" >&2; err=1; continue; }
		"olt_${what}_add" "$dev" "$dir" "$arg" || { echo "$what: $dev $dir $arg refused" >&2; err=1; continue; }
		echo "$dev $dir $arg" >> "$state"
	done
	[ -z "$err" ]
}

# olt_mirror_apply: the mirror (UCI olt.mirror) as tc matchall + mirred filters
olt_mirror_apply() {
	local want= dest p
	if dest=$(uci -q get olt.mirror.dest); then
		for p in $(uci -q get olt.mirror.ingress); do want="$want$p ingress $dest "; done
		for p in $(uci -q get olt.mirror.egress); do want="$want$p egress $dest "; done
	fi
	olt_matchall_apply mirror "$OLT_MIRROR_STATE" "$OLT_MIRROR_PREF" "$want"
}

# olt_rate_apply: the ports' rates (UCI olt.<port>.rate_ingress, rate_egress) as tc matchall + police filters
olt_rate_apply() {
	local want= p dir v
	for p in $(olt_sections port); do
		for dir in ingress egress; do
			v=$(uci -q get "olt.$p.rate_$dir") && want="$want$p $dir $v "
		done
	done
	olt_matchall_apply rate "$OLT_RATE_STATE" "$OLT_RATE_PREF" "$want"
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

# olt_optics: one line "<name> <temperature C> <supply V> <bias mA> <tx dBm> <rx dBm>" per SFP module with digital
# diagnostics, read from the kernel sfp driver's hwmon (- for a value it does not give); OLT_SYS stands for /sys
olt_optics() {
	local h
	for h in ${OLT_SYS:-/sys}/class/hwmon/hwmon*; do
		case "$(cat "$h/name" 2>/dev/null)" in sfp*) ;; *) continue ;; esac
		for f in temp1_input in0_input curr1_input power1_input power2_input; do cat "$h/$f" 2>/dev/null || echo -; done |
			awk -v n="$(cat "$h/name")" '
			function dbm(uw) { return uw == "-" ? "-" : uw > 0 ? sprintf("%.2f", 10 * log(uw / 1000) / log(10)) : "-40.00" }
			{ v[NR] = $1 }
			END {
				printf "%s %s %s %s %s %s\n", n, v[1] == "-" ? "-" : sprintf("%.1f", v[1] / 1000),
					v[2] == "-" ? "-" : sprintf("%.2f", v[2] / 1000), v[3] == "-" ? "-" : sprintf("%.1f", v[3]),
					dbm(v[4]), dbm(v[5])
			}'
	done
}
