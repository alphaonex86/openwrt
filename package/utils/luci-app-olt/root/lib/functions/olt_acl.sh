# SPDX-License-Identifier: GPL-2.0-or-later
# The management ACL (stock: the CLI's IPv4 and IPv6 access-class): UCI olt "config mgmt_acl '<service>'" with
# "list allow '<IPv4 or IPv6 address[/prefix]>'" as firewall4 rules: the listed hosts accepted, any other refused; a
# service without an allow entry stays open. Sourced by olt.sh; docs/reference/network/OLT-MANAGEMENT.md
OLT_ACL_SERVICES="ssh telnet web snmp"

# olt_acl_service <service>: "<proto> <port>...": telnet = busybox telnetd + smartoltd's CLI, snmp = snmpd + smartoltd's agent
olt_acl_service() {
	case "$1" in
	ssh) echo "tcp 22" ;;
	telnet) echo "tcp 23 2333" ;;
	web) echo "tcp 80 443" ;;
	snmp) echo "udp 161 2161" ;;
	*) echo "service: $OLT_ACL_SERVICES, not '$1'" >&2; return 1 ;;
	esac
}

olt_acl_v4() {
	local IFS=. o
	case "$1" in ''|*[!0-9.]*|.*|*.|*..*) return 1 ;; esac
	set -- $1
	[ $# = 4 ] || return 1
	for o; do [ ${#o} -le 3 ] && [ "$o" -le 255 ] || return 1; done
}

olt_acl_v6() {
	local g n
	case "$1" in ''|*[!0-9A-Fa-f:]*|*:::*|*::*::*|:[!:]*|*[!:]:) return 1 ;; esac
	n=$(printf %s "$1" | tr -cd : | wc -c)
	[ "$n" -ge 2 ] && [ "$n" -le 7 ] || return 1
	case "$1" in *::*) ;; *) [ "$n" = 7 ] || return 1 ;; esac
	for g in $(echo "$1" | tr : ' '); do [ ${#g} -le 4 ] || return 1; done
}

# olt_acl_family <address[/prefix]>: 4 or 6; anything else refused
olt_acl_family() {
	local f max
	if olt_acl_v4 "${1%%/*}"; then f=4 max=32; elif olt_acl_v6 "${1%%/*}"; then f=6 max=128; else
		echo "allow: an IPv4 or IPv6 address[/prefix], not '$1'" >&2
		return 1
	fi
	case "$1" in */*) olt_num_in "${1#*/}" 0 $max || { echo "allow: '$1': a prefix of 0..$max" >&2; return 1; } ;; esac
	echo $f
}

olt_acl_rule() {	# <section suffix> <name> <proto> <ports> <target>
	echo "firewall.olt_acl_$1=rule"
	echo "firewall.olt_acl_$1.name=olt acl $2"
	echo "firewall.olt_acl_$1.src=*"
	echo "firewall.olt_acl_$1.proto=$3"
	echo "firewall.olt_acl_$1.dest_port=$4"
	echo "firewall.olt_acl_$1.target=$5"
}

# olt_acl_render: the firewall UCI lines the ACL wants: per restricted service, its IPv4 and IPv6 allow rules, then its
# refusal (rules with src '*' and no dest: fw4's input chain, in this order, after its established/related accept)
olt_acl_render() {
	local svc a f list proto ports v4 v6
	for svc in $OLT_ACL_SERVICES; do
		[ "$(uci -q get "olt.$svc")" = mgmt_acl ] || continue
		v4= v6=
		for a in $(uci -q get "olt.$svc.allow"); do
			f=$(olt_acl_family "$a") || return 1
			if [ "$f" = 4 ]; then v4="$v4 $a"; else v6="$v6 $a"; fi
		done
		[ -n "$v4$v6" ] || continue
		set -- $(olt_acl_service "$svc")
		proto=$1
		shift
		ports=$*
		for f in 4 6; do
			eval "list=\$v$f"
			[ -n "$list" ] || continue
			olt_acl_rule "${svc}_v$f" "$svc from its IPv$f allow list" "$proto" "$ports" ACCEPT
			echo "firewall.olt_acl_${svc}_v$f.family=ipv$f"
			echo "firewall.olt_acl_${svc}_v$f.src_ip=$(echo $list)"
		done
		olt_acl_rule "${svc}_refuse" "$svc from any other host" "$proto" "$ports" REJECT
	done
}

# olt_acl_actual: the same lines as UCI firewall holds them now
olt_acl_actual() {
	uci -X -q show firewall | sed "s/'//g" | grep -E '^firewall\.olt_acl_[A-Za-z0-9_]+[.=]'
}

# olt_acl_live <want>: each wanted rule in the running ruleset (fw4 names it "!fw4: <name>" in chain input)
olt_acl_live() {
	local live
	live=$(nft list chain inet fw4 input 2>&1) || { echo "acl: no fw4 input chain: $live" >&2; return 1; }
	echo "$1" | sed -n 's/^firewall\.olt_acl_[^.]*\.name=//p' | while read -r name; do
		echo "$live" | grep -qF "\"!fw4: $name\"" || { echo "acl: rule '$name' is not in the running ruleset" >&2; exit 1; }
	done
}

olt_acl_apply_locked() {
	local want have s
	want=$(olt_acl_render) || return 1
	have=$(olt_acl_actual)
	[ "$(echo "$want" | sort)" = "$(echo "$have" | sort)" ] && return 0
	for s in $(echo "$have" | sed -n 's/^firewall\.\(olt_acl_[^.=]*\)=.*/\1/p'); do
		uci delete "firewall.$s" || { echo "acl: firewall.$s not removed" >&2; return 1; }
	done
	olt_uci_set "$want" "src_ip dest_port"
	[ "$(olt_acl_actual | sort)" = "$(echo "$want" | sort)" ] || { echo "acl: firewall UCI refused the change" >&2; return 1; }
	uci commit firewall || return 1
	fw4 -q reload || { echo "acl: firewall4 refused the rules" >&2; return 1; }
	olt_acl_live "$want"
}

# olt_acl_apply: the ACL to firewall4, reloaded only on a change; refused: non-zero, the fault on stderr
olt_acl_apply() {
	olt_locked olt_acl_apply_locked
}
