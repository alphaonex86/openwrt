// SPDX-License-Identifier: GPL-2.0-or-later
// The OLT's bridge and ports as SNMP rows for net-snmp's pass_persist: BRIDGE-MIB (RFC 4188), Q-BRIDGE-MIB (RFC 4363)
// FDB and port VLANs, EtherLike-MIB (RFC 3635) dot3StatsTable, ENTITY-MIB (RFC 6933) entPhysicalTable and IF-MIB
// ifAdminStatus with its SET. PURE: facts in (read by /usr/libexec/olt-snmp), rows out. A value the kernel does not
// give is absent, never 0.
'use strict';

export const ROOTS = {
	bridge: '1.3.6.1.2.1.17',
	dot3: '1.3.6.1.2.1.10.7.2',
	entity: '1.3.6.1.2.1.47.1.1.1',
	ifadmin: '1.3.6.1.2.1.2.2.1.7',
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

const BUILDERS = { bridge: bridge_rows, dot3: dot3_rows, entity: entity_rows, ifadmin: ifadmin_rows };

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

// a SET -> {dev, up} to apply, or the pass_persist error word
export function set_request(root, f, oid, type, value) {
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
