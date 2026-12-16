# SPDX-License-Identifier: GPL-2.0-or-later
# The management operation log (stock op_log: user, source, action, time): every change made through ubus olt-admin, to
# syslog and to OLT_OPLOG on flash, at most OLT_OPLOG_MAX lines, the older half dropped when full.
OLT_OPLOG=${OLT_OPLOG:-/etc/olt/oplog}
OLT_OPLOG_MAX=${OLT_OPLOG_MAX:-2000}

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

# olt_oplog_call <method> <json input>: the caller from the rpcd session ubus adds for a web call; no session is the
# local CLI (ssh shell, smartoltd)
olt_oplog_call() {
	local method=$1 input=$2 sid user=- source=cli args
	sid=$(echo "$input" | jsonfilter -e '@.ubus_rpc_session' 2>/dev/null)
	if [ -n "$sid" ]; then
		source=web
		user=$(ubus call session get "{\"ubus_rpc_session\":\"$sid\",\"keys\":[\"username\"]}" 2>/dev/null |
			jsonfilter -e '@.values.username' 2>/dev/null)
		[ -n "$user" ] || user=-
	fi
	args=$(echo "$input" | sed 's/"ubus_rpc_session": *"[0-9a-f]*",* *//; s/"password": *"[^"]*"/"password": "***"/')
	olt_oplog "$user" "$source" "$method $args"
}
