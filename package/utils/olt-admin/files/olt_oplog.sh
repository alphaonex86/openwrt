# SPDX-License-Identifier: GPL-2.0-or-later
# The management operation log (stock op_log: user, source, action, time) of an rpcd plugin that calls olt_oplog_call
# (ubus olt, olt-admin): every method its rpcd ACL (OLT_ACL_DIR) grants as a write goes to syslog, and to OLT_OPLOG on
# flash unless it succeeded and changed nothing; at most OLT_OPLOG_MAX lines, the older half dropped when full. Once a
# write call failed or was killed, every one goes to flash until the reboot. A call killed before its end (rpcd: 30 s) is
# put on flash by the next call, a read too; an OLT that goes down first loses it.
OLT_OPLOG=${OLT_OPLOG:-/etc/olt/oplog}
OLT_OPLOG_MAX=${OLT_OPLOG_MAX:-2000}
OLT_ACL_DIR=${OLT_ACL_DIR:-/usr/share/rpcd/acl.d}
OLT_CONFIG_DIR=${OLT_CONFIG_DIR:-/etc/config}
OLT_OPLOG_FAILED=${OLT_OPLOG_FAILED:-/var/run/olt/oplog_failed}	# present: a write call failed or was killed since the boot
OLT_OPLOG_PENDING=${OLT_OPLOG_PENDING:-/var/run/olt/oplog_pending}	# a file per running write call: its line, empty when already on flash

# olt_oplog_flash "<epoch> <user> <source> <action>"
olt_oplog_flash() {
	local n
	mkdir -p "${OLT_OPLOG%/*}" && echo "$1" >> "$OLT_OPLOG" || {
		logger -t olt-oplog -p authpriv.err "cannot write $OLT_OPLOG"
		return 1
	}
	n=$(wc -l < "$OLT_OPLOG")
	[ "$n" -lt "$OLT_OPLOG_MAX" ] && return 0
	tail -n $((OLT_OPLOG_MAX / 2)) "$OLT_OPLOG" > "$OLT_OPLOG.new" && mv "$OLT_OPLOG.new" "$OLT_OPLOG" ||
		logger -t olt-oplog -p authpriv.err "cannot halve $OLT_OPLOG"
}

# olt_oplog_state: the kept settings: a checksum of every file of /etc/config and /etc/olt but the log itself
olt_oplog_state() {
	find "$OLT_CONFIG_DIR" "${OLT_OPLOG%/*}" -type f ! -path "$OLT_OPLOG*" 2>/dev/null | sort | xargs md5sum 2>/dev/null
}

# olt_oplog_told <method> <json input>: the kept settings tell whether the call changed something; not so for a reboot, a
# flush, an upgrade, a withdrawn ONU (an auto one is in no file) or a password (the same one hashes the same)
olt_oplog_told() {
	[ -z "$(echo "$2" | jsonfilter -e '@.password' 2>/dev/null)" ] || return 1
	case "$1" in
	onu_delete) return 1 ;;
	*_set|*_delete|onu_add|onu_activate) return 0 ;;
	*) return 1 ;;
	esac
}

olt_oplog_fail() {
	mkdir -p "${OLT_OPLOG_FAILED%/*}" && touch "$OLT_OPLOG_FAILED" ||
		logger -t olt-oplog -p authpriv.err "cannot write $OLT_OPLOG_FAILED"
}

# olt_oplog_changed: at the plugin's exit, the call on flash unless it succeeded and the kept settings are the same. A
# failed call may have left the live state apart from the kept settings: any later write call, unchanged or not, may
# change it back, so they all go to flash
olt_oplog_changed() {
	local error
	json_get_var error error
	[ -z "$error" ] || olt_oplog_fail
	if [ -n "$oplog_line" ]; then
		[ ! -e "$OLT_OPLOG_FAILED" ] && [ -n "$oplog_before" ] && [ "$(olt_oplog_state)" = "$oplog_before" ] ||
			olt_oplog_flash "$oplog_line"
	fi
	rm -f "$oplog_pending"
}

# olt_oplog_process <pid>: "<pid>.<start time>", which a later process of the same pid does not share; dead: nothing
olt_oplog_process() {
	local pid=$1 stat
	{ read -r stat < "/proc/$pid/stat"; } 2>/dev/null || return 1
	set -- ${stat##*") "}
	echo "$pid.${20}"
}

# olt_oplog_killed: the calls that died before olt_oplog_changed: on flash, and a failure
olt_oplog_killed() {
	local f name line
	for f in "$OLT_OPLOG_PENDING"/*; do
		name=${f##*/}
		[ -f "$f" ] && [ "$(olt_oplog_process "${name%.*}")" != "$name" ] || continue
		line=$(cat "$f" 2>/dev/null) || continue	# it ended just now
		olt_oplog_fail
		[ -z "$line" ] || olt_oplog_flash "$line" || continue
		rm -f "$f"
	done
}

# olt_oplog_call <ubus object> <method> <json input>: logs the call when an ACL grants <method> of <object> as a write,
# called before it runs, naming the caller from the rpcd session ubus adds for a web call; no session is the local CLI
# (ssh shell, smartoltd)
olt_oplog_call() {
	local object=$1 method=$2 input=$3 sid user=- source=cli args f m write=
	olt_oplog_killed
	for f in "$OLT_ACL_DIR"/*.json; do
		for m in $(jsonfilter -i "$f" -e "@[*].write.ubus['$object'][*]" 2>/dev/null); do
			[ "$m" = "$method" ] && write=1
		done
	done
	[ -n "$write" ] || return 0
	sid=$(echo "$input" | jsonfilter -e '@.ubus_rpc_session' 2>/dev/null)
	if [ -n "$sid" ]; then
		source=web
		user=$(ubus call session get "{\"ubus_rpc_session\":\"$sid\",\"keys\":[\"username\"]}" 2>/dev/null |
			jsonfilter -e '@.values.username' 2>/dev/null)
		[ -n "$user" ] || user=-
	fi
	args=$(echo "$input" | sed 's/, *"ubus_rpc_session": *"[0-9a-f]*"//; s/"ubus_rpc_session": *"[0-9a-f]*", *//; s/"ubus_rpc_session": *"[0-9a-f]*"//; s/"password": *"\(\\.\|[^"\\]\)*"/"password": "***"/')
	logger -t olt-oplog -p authpriv.notice -- "$user ($source): $method $args"
	oplog_line="$(date +%s) $user $source $method $args"
	olt_oplog_told "$method" "$input" || { olt_oplog_flash "$oplog_line"; oplog_line=; }
	oplog_pending=$OLT_OPLOG_PENDING/$(olt_oplog_process $$)
	mkdir -p "$OLT_OPLOG_PENDING" && printf '%s\n' "$oplog_line" > "$oplog_pending" || {
		logger -t olt-oplog -p authpriv.err "cannot write $oplog_pending"
		[ -z "$oplog_line" ] || olt_oplog_flash "$oplog_line"
		oplog_line=
	}
	oplog_before=$(olt_oplog_state)
	trap olt_oplog_changed EXIT
}
