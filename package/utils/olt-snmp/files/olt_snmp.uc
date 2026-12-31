// SPDX-License-Identifier: GPL-2.0-or-later
// The OLT's bridge and ports as SNMP rows for net-snmp's pass_persist: BRIDGE-MIB (RFC 4188), Q-BRIDGE-MIB (RFC 4363)
// FDB and port VLANs, EtherLike-MIB (RFC 3635) dot3StatsTable, ENTITY-MIB (RFC 6933) entPhysicalTable and IF-MIB
// ifAdminStatus with its SET, the HSGQ private MIB (50224.3) and its alarm traps. PURE: facts in (read by /usr/libexec/olt-snmp), rows out. A value the kernel does not
// give is absent, never 0.
'use strict';

export const ROOTS = {
	bridge: '1.3.6.1.2.1.17',
	dot3: '1.3.6.1.2.1.10.7.2',
	entity: '1.3.6.1.2.1.47.1.1.1',
	ifadmin: '1.3.6.1.2.1.2.2.1.7',
	hsgq: '1.3.6.1.4.1.50224.3',	// the HSGQ private MIB, recovered from the G01's stock snmpd (OLT-MANAGEMENT.md)
};

export function arcs(oid) {
	return map(split(ltrim(oid, '.'), '.'), (a) => int(a));
}

export function oid_cmp(x, y) {
	for (let i = 0; i < length(x) && i < length(y); i++)
		if (x[i] != y[i])
			return x[i] < y[i] ? -1 : 1;
	return length(x) - length(y);
}

function mac_octets(mac) {
	return join(' ', split(mac, ':'));
}

function mac_arcs(mac) {
	return map(split(mac, ':'), (h) => int(h, 16));
}

// FDB status: learned(3), self(4: the bridge's own address), mgmt(5: a static entry)
function fdb_status(e) {
	return e.local ? 4 : (e.static ? 5 : 3);
}

function bridge_rows(f, add) {
	const b = f.bridge;
	if (!b)
		return;
	const at = (sub, type, value) => add([1, 3, 6, 1, 2, 1, 17, ...sub], type, value);
	at([1, 1, 0], 'octet', mac_octets(b.mac));
	at([1, 2, 0], 'integer', length(b.ports));
	at([1, 3, 0], 'integer', 2);	// transparent-only
	for (let p in b.ports) {
		at([1, 4, 1, 1, p.no], 'integer', p.no);
		at([1, 4, 1, 2, p.no], 'integer', p.ifindex);
	}
	at([2, 1, 0], 'integer', 3);	// ieee8021d
	at([2, 2, 0], 'integer', b.priority);
	at([4, 2, 0], 'integer', b.ageing_s);
	const port_of = {};
	for (let p in b.ports)
		port_of[p.name] = p.no;
	const seen = {};
	for (let e in f.fdb) {
		const port = port_of[e.dev] ?? 0;
		if (!seen[e.mac]) {
			seen[e.mac] = true;
			at([4, 3, 1, 1, ...mac_arcs(e.mac)], 'octet', mac_octets(e.mac));
			at([4, 3, 1, 2, ...mac_arcs(e.mac)], 'integer', port);
			at([4, 3, 1, 3, ...mac_arcs(e.mac)], 'integer', fdb_status(e));
		}
		if (e.vlan > 0) {
			at([7, 1, 2, 2, 1, 2, e.vlan, ...mac_arcs(e.mac)], 'integer', port);
			at([7, 1, 2, 2, 1, 3, e.vlan, ...mac_arcs(e.mac)], 'integer', fdb_status(e));
		}
	}
	for (let p in b.ports) {
		if (p.pvid)
			at([7, 1, 4, 5, 1, 1, p.no], 'gauge', p.pvid);
		// admitAll(1), admitOnlyVlanTagged(2): a filtering bridge drops untagged frames on a port without a PVID
		at([7, 1, 4, 5, 1, 2, p.no], 'integer', b.vlan_filtering && !p.pvid ? 2 : 1);
		at([7, 1, 4, 5, 1, 3, p.no], 'integer', b.vlan_filtering ? 1 : 2);
	}
}

const DUPLEX = { unknown: 1, half: 2, full: 3 };

function dot3_rows(f, add) {
	for (let i in f.ifaces) {
		if (!i.ether)
			continue;
		const at = (col, type, value) => value != null && add([1, 3, 6, 1, 2, 1, 10, 7, 2, 1, col, i.ifindex], type, value);
		at(1, 'integer', i.ifindex);
		at(2, 'counter', i.rx_frame_errors);
		at(3, 'counter', i.rx_crc_errors);
		at(11, 'counter', i.tx_carrier_errors);
		at(16, 'integer', DUPLEX[i.duplex] ?? 1);
	}
}

function entity_rows(f, add) {
	const at = (col, index, type, value) => value != null && add([1, 3, 6, 1, 2, 1, 47, 1, 1, 1, 1, col, index], type, value);
	const c = f.chassis;
	at(2, 1, 'string', c.model);
	at(3, 1, 'objectid', '.0.0');
	at(4, 1, 'integer', 0);
	at(5, 1, 'integer', 3);	// chassis
	at(6, 1, 'integer', -1);
	at(7, 1, 'string', c.hostname);
	at(10, 1, 'string', c.software);
	at(12, 1, 'string', c.vendor);
	at(13, 1, 'string', c.model);
	at(16, 1, 'integer', 2);
	let pos = 0;
	for (let i in f.ifaces) {
		if (!i.ether)
			continue;
		const n = 1 + ++pos;
		at(2, n, 'string', i.name);
		at(3, n, 'objectid', '.0.0');
		at(4, n, 'integer', 1);
		at(5, n, 'integer', 10);	// port
		at(6, n, 'integer', pos);
		at(7, n, 'string', i.name);
		at(16, n, 'integer', 2);
	}
}

function ifadmin_rows(f, add) {
	for (let i in f.ifaces)
		add([1, 3, 6, 1, 2, 1, 2, 2, 1, 7, i.ifindex], 'integer', i.up ? 1 : 2);
}

const HSGQ = [1, 3, 6, 1, 4, 1, 50224, 3];
const SYSINFO = { reset: 12, cpu: 17, memory: 18, save: 25 };	// sysInfo 50224.3.1.1.<n>.0
// sysConfig 50224.3.1.7.<group>.<n>.0: the configuration transfer server, FTP (group 1: user, password, server, file,
// action) and TFTP (group 2: server, file, action); an action SET 1 fetches the file and restores it, 2 sends a backup
const SYSCONFIG = { '1.1': 'ftp_user', '1.2': 'ftp_password', '1.3': 'ftp_server', '1.4': 'ftp_file', '2.1': 'tftp_server',
	'2.2': 'tftp_file' };
const SYSCONFIG_ACTION = { '1.5': 'ftp', '2.3': 'tftp' };
const ONU_INFO = [12, 2, 1], PORT_OPTICAL = [2, 4, 1], MAC_TABLE = [13, 1, 1], USER_TABLE = [1, 5, 1, 1];
// gpononuInfoTable writable columns -> what a SET changes
const ONU_SET = { '2': 'name', '3': 'state', '24': 'line_profile', '25': 'service_profile', '26': 'reset' };

function pon_no(port) {
	return int(substr(port ?? 'pon1', 3)) || 1;
}

// the stock index: slot << 24 | port << 16 | pon << 8 | ONU-ID, slot 1 and port 0
export function onu_index(o) {
	return 1 << 24 | pon_no(o.port) << 8 | o.id;
}

function stamp(epoch) {
	return epoch ? strftime('%Y-%m-%d %H:%M:%S', epoch) : null;
}

function hundredths(v) {
	if (v == null)
		return null;
	const x = +v * 100;
	return int(x < 0 ? x - 0.5 : x + 0.5);	// rounded half away from zero
}

function hsgq_rows(f, add) {
	const at = (sub, type, value) => value != null && add([...HSGQ, ...sub], type, value);
	at([1, 1, SYSINFO.reset, 0], 'integer', 0);
	at([1, 1, SYSINFO.cpu, 0], 'integer', f.cpu);
	at([1, 1, SYSINFO.memory, 0], 'integer', f.memory);
	at([1, 1, SYSINFO.save, 0], 'integer', 0);
	for (let k in SYSCONFIG)	// the password is write-only
		at([1, 7, ...map(split(k, '.'), (x) => int(x)), 0], 'string', SYSCONFIG[k] == 'ftp_password' ? '' : f.sysconfig?.[SYSCONFIG[k]] ?? '');
	for (let k in SYSCONFIG_ACTION)
		at([1, 7, ...map(split(k, '.'), (x) => int(x)), 0], 'integer', 0);
	for (let i = 0; i < length(f.users); i++)
		at([...USER_TABLE, 2, i + 1], 'string', f.users[i]);
	// state: inactive(0), active(1), disable(2); run state: initial(0), online(1), offline(2); auth: SN(0)
	for (let o in f.onus) {
		const col = (c, type, value) => at([...ONU_INFO, c, onu_index(o)], type, value);
		col(2, 'string', o.name);
		col(3, 'integer', o.active === false ? 2 : 1);
		col(4, 'integer', o.online ? 1 : 2);
		col(7, 'integer', 0);
		col(8, 'string', o.vendor);
		col(9, 'string', o.equipment_id);
		col(10, 'string', o.omcc_version);
		col(11, 'string', o.version);
		col(13, 'string', o.sw_active);
		col(14, 'string', o.sw_standby);
		col(15, 'string', o.sn);
		col(19, 'integer', o.distance_m);
		col(20, 'string', stamp(o.last_up));
		col(21, 'string', stamp(o.last_down));
		col(22, 'string', o.last_down_cause);
		col(23, 'timeticks', o.online && o.uptime_s != null ? o.uptime_s * 100 : null);
		col(24, 'integer', o.line_profile);
		col(25, 'integer', o.service_profile);
		col(26, 'integer', 0);
	}
	// oltPortOpticalTable: index 1 << 24 | port << 8, PON ports first; values in hundredths (dBm, C, V, mA)
	for (let p in f.ports) {
		const n = pon_no(p.port), name = sprintf('PON%02d', n);
		const col = (c, type, value) => at([...PORT_OPTICAL, c, 1 << 24 | n << 8], type, value);
		col(2, 'string', name);
		col(3, 'string', p.desc ?? name);
		col(5, 'integer', p.transceiver ? 2 : null);	// undetected(1), detected(2): an unread EEPROM says neither
		col(6, 'string', p.transceiver);
		col(8, 'integer', hundredths(p.temp_c));
		col(9, 'integer', hundredths(p.voltage_v));
		col(10, 'integer', hundredths(p.bias_ma));
		col(11, 'integer', hundredths(p.tx_dbm));
		col(12, 'integer', hundredths(p.rx_dbm));
	}
	// macAddressTable: index the MAC (implied length), its bridge port and learned(3) or self(4, port 0)
	const port_of = {};
	for (let p in f.bridge?.ports ?? [])
		port_of[p.name] = p.no;
	const seen = {};
	for (let e in f.fdb) {
		if (seen[e.mac])
			continue;
		seen[e.mac] = true;
		at([...MAC_TABLE, 2, ...mac_arcs(e.mac)], 'integer', e.local ? 0 : (port_of[e.dev] ?? 0));
		at([...MAC_TABLE, 3, ...mac_arcs(e.mac)], 'integer', e.local ? 4 : 3);
	}
}

const BUILDERS = { bridge: bridge_rows, dot3: dot3_rows, entity: entity_rows, ifadmin: ifadmin_rows, hsgq: hsgq_rows };

// alarm traps: the stock's one notification 50224.3.4.1.1 (send_v2trap), varbinds 50224.3.4.1.<1..8>.0: alarm id,
// location (class << 24 | slot << 16 | pon << 8 | ONU-ID, ONU class 4), level (0 critical, 1 alarm, 2 clear), type
// (4 communication, 5 threshold), ONU serial, description, value, 2. Ids from the stock libalarmdisplay ONU table.
const TRAP_OID = '.1.3.6.1.4.1.50224.3.4.1.1';
const ALARMS = {	// olt-alarms name -> [raise id, clear id, type, raise text, clear text]
	los: [0x3003, 0x3004, 4, 'ONU link down', 'ONU link up'],
	out_of_range: [0x3003, 0x3004, 4, 'ONU link down', 'ONU link up'],
	onu_rx_low: [0x302c, 0x3034, 5, 'RX Power Low Alarm', 'RX Power Low Alarm Recovery'],
	onu_rx_high: [0x302b, 0x3033, 5, 'RX Power High Alarm', 'RX Power High Alarm Recovery'],
	onu_tx_low: [0x302a, 0x3036, 5, 'TX Power Low Alarm', 'TX Power Low Alarm Recovery'],
	onu_tx_high: [0x3029, 0x3035, 5, 'TX Power High Alarm', 'TX Power High Alarm Recovery'],
	olt_rx_low: [0x3056, 0x3056, 4, 'PON RSSI ONU low', 'PON RSSI ONU low'],
	olt_rx_high: [0x3057, 0x3057, 4, 'PON RSSI ONU high', 'PON RSSI ONU high'],
};

// one olt-alarms event -> the snmptrap varbind arguments, or null for an alarm the stock MIB has no id for
export function trap_varbinds(state, onu, alarm, value, sn) {
	const a = ALARMS[alarm], clear = state == 'clear';
	if (!a || !match(onu, /^[0-9]+$/))
		return null;
	const vb = (n, type, v) => [`${TRAP_OID}.${n}.0`, type, '' + v];
	const v = match(value ?? '', /^-?[0-9.]+$/) ? hundredths(value) : 0;
	return [
		...vb(1, 'i', clear ? a[1] : a[0]),
		...vb(2, 'i', 4 << 24 | 1 << 8 | int(onu)),
		...vb(3, 'i', clear ? 2 : 1),
		...vb(4, 'i', a[2]),
		...vb(5, 's', sn ?? ''),
		...vb(6, 's', clear ? a[4] : a[3]),
		...vb(7, 'i', v),
		...vb(8, 'i', 2),
	];
}

// the snmpd UCI sinks -> one {to, argv} snmptrap command each (v1 by RFC 3584: enterprise 50224.3.4.1, specific 1)
export function trap_commands(sinks, community, varbinds) {
	const out = [];
	for (let s in sinks) {
		if (!s.host)
			continue;
		const to = s.host + (s.port ? ':' + s.port : ''), c = s.community ?? community ?? 'public';
		if (s.kind == 'trapsink')
			push(out, { to, argv: ['snmptrap', '-v', '1', '-c', c, to, '.1.3.6.1.4.1.50224.3.4.1', '', '6', '1', '',
				...varbinds] });
		else
			push(out, { to, argv: ['snmptrap', '-v', '2c', ...(s.kind == 'informsink' ? ['-Ci'] : []), '-c', c, to, '',
				TRAP_OID, ...varbinds] });
	}
	return out;
}

// -> the rows of one root, sorted by OID: [{oid: [arcs], type, value}]
export function build(root, f) {
	const rows = [];
	BUILDERS[root](f, (oid, type, value) => push(rows, { oid, type, value: '' + value }));
	return sort(rows, (x, y) => oid_cmp(x.oid, y.oid));
}

// -> the row a get (exact) or getnext (first after) answers, null when none
export function find(rows, cmd, oid) {
	const want = arcs(oid);
	for (let r in rows) {
		const c = oid_cmp(r.oid, want);
		if ((cmd == 'get' && c == 0) || (cmd == 'getnext' && c > 0))
			return r;
	}
	return null;
}

// a sysConfig SET -> {uci, value} | {transfer, dir}, or the pass_persist error word
function sysconfig_set(f, sub, type, value) {
	const k = sub[2] + '.' + sub[3];
	if (SYSCONFIG[k])
		return type != 'string' ? 'wrong-type' : length(value) > 127 ? 'wrong-length' : { uci: SYSCONFIG[k], value };
	const proto = SYSCONFIG_ACTION[k];
	if (!proto)
		return 'not-writable';
	if (type != 'integer')
		return 'wrong-type';
	const v = int(value);
	if (v != 1 && v != 2)
		return 'wrong-value';
	const s = f.sysconfig ?? {};
	if (!s[proto + '_server'] || (v == 1 && !s[proto + '_file']) || (proto == 'ftp' && !s.ftp_user))
		return 'inconsistent-value';
	return { transfer: proto, dir: v == 1 ? 'get' : 'put' };
}

// an HSGQ SET -> {reboot} | {saved} | {ubus, args} | a sysConfig request to apply, or the pass_persist error word
function hsgq_set(f, a, type, value) {
	const sub = slice(a, length(HSGQ));
	if (oid_cmp(slice(a, 0, length(HSGQ)), HSGQ) != 0)
		return 'not-writable';
	if (oid_cmp(sub, [1, 1, SYSINFO.reset, 0]) == 0 || oid_cmp(sub, [1, 1, SYSINFO.save, 0]) == 0) {
		if (type != 'integer')
			return 'wrong-type';
		// saveConfigure: every write here is already committed to UCI (flash)
		return sub[2] == SYSINFO.reset ? { reboot: true } : { saved: true };
	}
	if (length(sub) == 5 && sub[0] == 1 && sub[1] == 7 && sub[4] == 0)
		return sysconfig_set(f, sub, type, value);
	const what = length(sub) == 5 && oid_cmp(slice(sub, 0, 3), ONU_INFO) == 0 ? ONU_SET['' + sub[3]] : null;
	if (!what)
		return 'not-writable';
	if (type != (what == 'name' ? 'string' : 'integer'))
		return 'wrong-type';
	let onu = null;
	for (let o in f.onus)
		if (onu_index(o) == sub[4])
			onu = o;
	if (!onu?.sn)
		return 'no-creation';
	const key = { port: onu.port, sn: onu.sn };
	if (what == 'reset')
		return { ubus: 'onu_reboot', args: key };
	if (what == 'state')
		return { ubus: 'onu_activate', args: { ...key, active: int(value) != 0 } };
	if (what == 'name')
		return length(value) <= 64 ? { ubus: 'onu_set', args: { ...key, name: value } } : 'wrong-length';
	const v = int(value);
	return v >= 1 ? { ubus: 'onu_set', args: { ...key, [what]: v } } : 'wrong-value';
}

// a SET -> {dev, up} | an HSGQ action to apply, or the pass_persist error word
export function set_request(root, f, oid, type, value) {
	if (root == 'hsgq')
		return hsgq_set(f, arcs(oid), type, value);
	if (root != 'ifadmin')
		return 'not-writable';
	const a = arcs(oid), base = arcs(ROOTS.ifadmin);
	if (length(a) != length(base) + 1 || oid_cmp(slice(a, 0, length(base)), base) != 0)
		return 'not-writable';
	if (type != 'integer')
		return 'wrong-type';
	const v = int(value);
	if (v != 1 && v != 2)
		return 'wrong-value';
	for (let i in f.ifaces)
		if (i.ifindex == a[length(base)])
			return { dev: i.name, up: v == 1 };
	return 'no-creation';
}
