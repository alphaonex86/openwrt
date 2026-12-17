# SPDX-License-Identifier: GPL-2.0-or-later
# The management operation log (stock op_log: user, source, action, time): every change made through an rpcd plugin that
# calls olt_oplog_call (ubus olt, olt-admin), to syslog and to OLT_OPLOG on flash, at most OLT_OPLOG_MAX lines, the older
# half dropped when full. A change is a method its rpcd ACL (OLT_ACL_DIR) grants as a write.
OLT_OPLOG=${OLT_OPLOG:-/etc/olt/oplog}
OLT_OPLOG_MAX=${OLT_OPLOG_MAX:-2000}
OLT_ACL_DIR=${OLT_ACL_DIR:-/usr/share/rpcd/acl.d}

# olt_oplog <user> <source> <action...>: one line "<epoch> <user> <source> <action>"
olt_oplog() {
	local user=$1 source=$2 n
	shift 2
	logger -t olt-oplog -p authpriv.notice "$user ($source): $*"
	mkdir -p "${OLT_OPLOG%/*}" && echo "$(date +%s) $user $source $*" >> "$OLT_OPLOG" || {
		logger -t olt-oplog -p authpriv.err "cannot write $OLT_OPLOG"
		return 1
	}
	n=$(wc -l < "$OLT_OPLOG")
	[ "$n" -lt "$OLT_OPLOG_MAX" ] && return 0
	tail -n $((OLT_OPLOG_MAX / 2)) "$OLT_OPLOG" > "$OLT_OPLOG.new" && mv "$OLT_OPLOG.new" "$OLT_OPLOG" ||
		logger -t olt-oplog -p authpriv.err "cannot halve $OLT_OPLOG"
}

# olt_oplog_call <ubus object> <method> <json input>: logs the call when an ACL grants <method> of <object> as a write,
# naming the caller from the rpcd session ubus adds for a web call; no session is the local CLI (ssh shell, smartoltd)
olt_oplog_call() {
	local object=$1 method=$2 input=$3 sid user=- source=cli args f m write=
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
	args=$(echo "$input" | sed 's/, *"ubus_rpc_session": *"[0-9a-f]*"//; s/"ubus_rpc_session": *"[0-9a-f]*", *//; s/"ubus_rpc_session": *"[0-9a-f]*"//; s/"password": *"[^"]*"/"password": "***"/')
	olt_oplog "$user" "$source" "$method $args"
}
