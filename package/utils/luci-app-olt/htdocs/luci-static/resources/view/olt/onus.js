'use strict';
'require view';
'require rpc';
'require ui';
'require poll';

/* The ONU list, and each ONU's view, from ubus `olt` (the source the SmartOLT management reads too). */
var callOnus = rpc.declare({ object: 'olt', method: 'onus' });
var callOnu = rpc.declare({ object: 'olt', method: 'onu', params: [ 'port', 'id' ] });
var callAlarms = rpc.declare({ object: 'olt', method: 'alarms' });
var callPorts = rpc.declare({ object: 'olt', method: 'ports' });
var callPort = rpc.declare({ object: 'olt', method: 'port', params: [ 'port' ] });
var callPortSet = rpc.declare({ object: 'olt', method: 'port_set', params: [ 'port', 'key', 'value' ] });
var callAutofind = rpc.declare({ object: 'olt', method: 'autofind' });
var callOnuAdd = rpc.declare({ object: 'olt', method: 'onu_add',
	params: [ 'sn', 'vlan', 'name', 'nap', 'line_profile', 'service_profile' ] });
var callProfiles = rpc.declare({ object: 'olt', method: 'profiles', params: [ 'kind' ] });
var callProfileSet = rpc.declare({ object: 'olt', method: 'profile_set', params: [ 'kind', 'id', 'name', 'pbit', 'us_mbps', 'cir_mbps', 'cbs', 'pbs', 'uni', 'mac_limit', 'uni_mac_limit', 'gems' ] });
var callProfileDelete = rpc.declare({ object: 'olt', method: 'profile_delete', params: [ 'kind', 'id' ] });
var callServicePorts = rpc.declare({ object: 'olt', method: 'service_ports' });
var callServicePortSet = rpc.declare({ object: 'olt', method: 'service_port_set', params: [ 'id', 'name', 'dev', 'vlan', 'mode', 'svlan' ] });
var callServicePortDelete = rpc.declare({ object: 'olt', method: 'service_port_delete', params: [ 'id' ] });
var callMacTable = rpc.declare({ object: 'olt', method: 'mac_table' });
var callMacSet = rpc.declare({ object: 'olt', method: 'mac_set', params: [ 'mac', 'action', 'dev', 'vlan' ] });
var callOnuUpgrade = rpc.declare({ object: 'olt', method: 'onu_upgrade', params: [ 'sn', 'file' ] });
var callOnuUpgradeStatus = rpc.declare({ object: 'olt', method: 'onu_upgrade_status' });
var callMacDelete = rpc.declare({ object: 'olt', method: 'mac_delete', params: [ 'mac' ] });
var callOnuDelete = rpc.declare({ object: 'olt', method: 'onu_delete', params: [ 'sn' ] });
var callOnuReboot = rpc.declare({ object: 'olt', method: 'onu_reboot', params: [ 'sn' ] });
var callOnuActivate = rpc.declare({ object: 'olt', method: 'onu_activate', params: [ 'sn', 'active' ] });
var callOnuHgu = rpc.declare({ object: 'olt', method: 'onu_hgu', params: [ 'port', 'sn' ] });
var callOnuHguSet = rpc.declare({ object: 'olt', method: 'onu_hgu_set', params: [ 'port', 'sn', 'item', 'settings', 'password' ] });
var callOnuWifiSet = rpc.declare({ object: 'olt', method: 'onu_wifi_set', params: [ 'sn', 'band', 'ssid', 'key', 'enabled' ] });

/* the PON port settings (OLT-MANAGEMENT.md): key, label, the values offered as [ value, label ] */
var ONOFF = [ [ '1', _('Enable') ], [ '0', _('Disable') ] ];
var SETTINGS = [
	[ 'max_distance_km', _('Max logic distance (km)'), [ [ '20', '20' ], [ '40', '40' ], [ '60', '60' ] ] ],
	[ 'auth', _('ONU authorization'), [ [ 'auto', _('Automatic') ], [ 'manual', _('Manual') ] ] ],
	[ 'vlan', _('Auto-add C-VLAN (0: none)'), null ],
	[ 'line_profile', _('Auto-add line profile'), null ],
	[ 'service_profile', _('Auto-add service profile'), null ],
	[ 'laser', _('Laser'), ONOFF ],
	[ 'fec_ds', _('Downstream FEC'), ONOFF ],
	[ 'onu_isolation', _('ONU isolation'), ONOFF ],
	[ 'uplink_vlan', _('Uplink VLAN'), [ [ 'transparent', _('Transparent: every C-VLAN reaches the uplink tagged as the ONU sent it') ],
		[ 'filtered', _('Filtered: only the ONUs\' C-VLANs reach the uplink, tagged') ] ] ],
	[ 'mac_ageing', _('MAC ageing (s, the bridge\'s)'), null ],
	[ 'mac_learn_limit', _('MAC learning limit (the bridge\'s, 0: none)'), null ]
];
var LISTED = 12;	/* the list's columns: FIELDS up to the OLT RX */

var FIELDS = [
	[ 'port', _('PON port') ], [ 'id', _('ONU ID') ], [ 'sn', _('Serial number') ], [ 'name', _('Name') ], [ 'nap', _('NAP') ], [ 'link', _('Link') ], [ 'phase', _('OMCI phase') ],
	[ 'online', _('Online') ], [ 'distance_m', _('Distance (m)') ], [ 'uptime_s', _('Uptime') ],
	[ 'onu_rx_dbm', _('ONU RX (dBm)') ], [ 'olt_rx_dbm', _('OLT RX (dBm)') ], [ 'onu_tx_dbm', _('ONU TX (dBm)') ],
	[ 'vlan', _('C-VLAN') ], [ 'line_profile', _('Line profile') ], [ 'pbit', _('P-bit') ],
	[ 'us_mbps', _('Upstream limit (Mbit/s, 0: none)') ], [ 'us_cir_mbps', _('Committed upstream rate (Mbit/s)') ],
	[ 'us_cbs', _('Committed burst (bytes)') ], [ 'us_pbs', _('Peak burst (bytes)') ], [ 'service_profile', _('Service profile') ],
	[ 'uni', _('UNI VLAN (tag: the ONU tags, transparent: the subscriber tags)') ], [ 'mac_limit', _('MAC limit (0: none)') ], [ 'uni_mac_limit', _('MAC limit per UNI (0: none)') ], [ 'gem', _('GEM port') ], [ 'alloc', _('Alloc-ID') ], [ 'vendor', _('Vendor') ], [ 'version', _('Hardware version (ONU-G)') ],
	[ 'sw_active', _('Main software version') ], [ 'sw_standby', _('Standby software version') ],
	[ 'sw_committed', _('Committed image') ], [ 'omcc_version', _('OMCC version') ],
	[ 'equipment_id', _('Equipment ID') ], [ 'last_up', _('Last up') ], [ 'last_down', _('Last down') ],
	[ 'last_down_cause', _('Last down cause') ], [ 'ups', _('Times up') ], [ 'losses', _('Times lost') ],
	[ 'omci_tx', _('OMCI sent') ], [ 'omci_rx', _('OMCI received') ], [ 'fail', _('Last failure') ],
	[ 'rtd', _('Round trip (bits)') ], [ 'eqd', _('Equalisation delay (bits)') ]
];

function text(key, value) {
	if (value == null)
		return '-';
	if (key == 'online')
		return value ? _('yes') : _('no');
	if (key == 'uptime_s')
		return '%t'.format(value);
	if (key == 'last_up' || key == 'last_down')
		return new Date(value * 1000).toLocaleString();
	return String(value);
}

/* the tabs of one ONU: [ tab, title, FIELDS keys ] */
var TABS = [
	[ 'status', _('Status'), [ 'id', 'sn', 'name', 'nap', 'link', 'phase', 'online', 'uptime_s', 'last_up', 'last_down',
		'last_down_cause', 'ups', 'losses', 'vendor', 'equipment_id', 'version', 'sw_active', 'sw_standby', 'sw_committed',
		'omcc_version', 'omci_tx', 'omci_rx', 'fail' ] ],
	[ 'optics', _('Optics'), [ 'onu_rx_dbm', 'onu_tx_dbm', 'olt_rx_dbm', 'distance_m', 'rtd', 'eqd' ] ],
	[ 'ports', _('Ports'), [] ],
	[ 'wan', _('WAN / VLAN'), [ 'vlan', 'line_profile', 'pbit', 'us_mbps', 'us_cir_mbps', 'us_cbs', 'us_pbs', 'service_profile', 'uni', 'gem', 'alloc' ] ],
	[ 'wifi', _('WiFi'), [] ],
	[ 'devices', _('Devices'), [] ]
];

function label(key) {
	var f = FIELDS.filter(function(f) { return f[0] == key; })[0];
	return f ? f[1] : key;
}

function kvTable(onu, keys) {
	return E('table', { 'class': 'table' }, keys.map(function(k) {
		return E('tr', { 'class': 'tr' }, [ E('td', { 'class': 'td left', 'width': '33%' }, label(k)),
			E('td', { 'class': 'td left' }, text(k, onu[k])) ]);
	}));
}

function rowsTable(titles, rows, empty) {
	var t = E('table', { 'class': 'table' }, E('tr', { 'class': 'tr table-titles' },
		titles.map(function(h) { return E('th', { 'class': 'th' }, h); })));
	cbi_update_table(t, rows, E('em', {}, empty));
	return t;
}

/* the ONU's WiFi clients drawn as LuCI's Network > Wireless associated stations: its badges, icons and thresholds */
function signalBadge(dbm, noise) {
	var q = Math.min((dbm + 110) / 70 * 100, 100);
	var icon = q < 0 ? 'none' : q == 0 ? '000-000' : q < 25 ? '000-025' : q < 50 ? '025-050' : q < 75 ? '050-075' : '075-100';
	return E('div', { 'class': 'ifacebadge', 'title': noise ? '%s: %d %s / %s: %d %s / %s: %d %s'.format(_('Signal'), dbm, _('dBm'),
		_('Noise'), noise, _('dBm'), _('SNR'), dbm - noise, _('dBm')) : '%s %d %s'.format(_('Signal'), dbm, _('dBm')) }, [
		E('img', { 'src': L.resource('icons/signal-%s.svg').format(icon) }),
		E('span', {}, ' ' + (noise ? '%d/%d\xa0%s' : '%d\xa0%s').format(dbm, noise || _('dBm'), _('dBm')))
	]);
}

/* the generation people know from the link's standard (HT 4, VHT 5, HE 6, EHT 7), the IEEE name small after it */
var WIFI_GEN = { 'n': 4, 'ac': 5, 'ax': 6, 'be': 7 };
function standardCell(std) {
	if (!std)
		return '-';
	return E('span', {}, [ WIFI_GEN[std] ? 'WiFi\xa0%d'.format(WIFI_GEN[std]) : std, E('br'), E('small', {}, '(802.11%s)'.format(std)) ]);
}

function rateLine(kbps) {
	return kbps != null ? '%s\xa0%s'.format(kbps / 1000, _('Mbit/s')) : '-';
}

function stationRow(c) {
	return [
		E('span', { 'class': 'ifacebadge' }, [ E('img', { 'src': L.resource('icons/wifi.svg') }),
			E('span', {}, [ ' %s'.format(c.ssid || '?'), c.ifname ? E('br') : '', c.ifname ? E('small', {}, '(%s)'.format(c.ifname)) : '' ]) ]),
		c.mac,
		c.signal != null ? signalBadge(c.signal, c.noise) : '-',
		E('span', {}, [ E('span', {}, rateLine(c.rx_kbps)), E('br'), E('span', {}, rateLine(c.tx_kbps)) ]),
		c.channel || '-',
		standardCell(c.standard)
	];
}

function num(v) {
	return v != null && v !== '' && !isNaN(+v) ? +v : null;
}

var BANDS = [ '2.4 GHz', '5 GHz' ];

/* the main SSID of each band the OLT manages (OMCI), editable; the key is write-only */
function wifiTab(onu) {
	var wifi = onu.wifi || [], clients = [];
	var rows = BANDS.map(function(name, band) {
		var w = wifi.filter(function(x) { return x.band == band; })[0];
		(w && w.clients || []).forEach(function(c) {
			clients.push({ ssid: w.ssid, mac: c.mac, signal: c.signal_dbm, rx_kbps: c.rx_mbps != null ? c.rx_mbps * 1000 : null,
				tx_kbps: c.tx_mbps != null ? c.tx_mbps * 1000 : null });
		});
		return [ name, w ? w.ssid : E('em', {}, _('as the ONU has it')), w ? (w.enabled ? _('yes') : _('no')) : '-',
			w ? w.state + (w.why ? ' (' + w.why + ')' : '') : '-',
			E('button', { 'class': 'btn cbi-button-action', 'click': function() { editWifi(onu, band, w); } }, _('Edit')) ];
	});
	var bandTable = rowsTable([ _('Band'), _('SSID'), _('Enabled'), _('Sent to the ONU'), '' ], rows, '');
	var stations = rowsTable([ _('Network'), _('MAC address'), _('Signal / Noise'), _('RX Rate / TX Rate'),
		_('Channel'), _('WiFi standard') ], clients.map(stationRow),
		_('The ONU reports no WiFi client list over OMCI: its devices are in the Devices tab'));
	/* OMCI has no client list: the ONU's TR-098 AssociatedDevice rows and TR-181 Device.WiFi beside them, as its ACS
	   keeps them; TR-069 has no station disconnect, so no Disconnect column */
	if (onu.acs)
		fetch(onu.acs + '/api/onu/' + encodeURIComponent(onu.sn)).then(function(r) {
			return r.ok ? r.json() : Promise.reject(new Error('ACS HTTP ' + r.status));
		}).then(function(acs) {
			/* a band row only for a radio the ONU reports (TR-181 Radio.SupportedFrequencyBands) */
			var have = [].concat.apply([], (acs.radios || []).map(function(r) { return r.bands; }));
			if (have.length)
				cbi_update_table(bandTable, rows.filter(function(r, band) { return have.indexOf(BANDS[band].replace(' ', '')) >= 0; }), '');
			(acs.wifi || []).forEach(function(w) {
				(w.clients || []).forEach(function(c) {
					clients.push({ ssid: w.ssid, ifname: w.ifname, mac: c.mac,
						signal: num(c.signal), noise: num(w.radio_noise), rx_kbps: num(c.rx_kbps), tx_kbps: num(c.tx_kbps),
						channel: w.radio_channel || w.channel, standard: c.standard });
				});
			});
			cbi_update_table(stations, clients.map(stationRow),
				E('em', {}, _('The ONU reports no WiFi client list over OMCI: its devices are in the Devices tab')));
		}).catch(function(e) { console.warn('ONU %s: no client list from its ACS: %s'.format(onu.sn, e)); });
	return E('div', {}, [
		bandTable,
		E('h4', {}, _('Associated Stations')),
		stations,
		onu.acs ? E('p', {}, E('a', { 'href': onu.acs + '/onu/' + encodeURIComponent(onu.sn), 'target': '_blank' },
			_('Its WiFi clients as the ONU tells its ACS (TR-069)'))) : ''
	]);
}

function editWifi(onu, band, w) {
	var ssid = E('input', { 'class': 'cbi-input-text', 'maxlength': 24, 'value': w ? w.ssid : '' });
	var key = E('input', { 'class': 'cbi-input-password', 'type': 'password', 'maxlength': 24,
		'placeholder': w ? _('unchanged') : _('8 to 24 characters') });
	var on = E('input', { 'type': 'checkbox', 'checked': !w || w.enabled ? '' : null });
	var row = function(title, input) {
		return E('tr', { 'class': 'tr' }, [ E('td', { 'class': 'td left', 'width': '33%' }, title), E('td', { 'class': 'td left' }, input) ]);
	};
	ui.showModal(_('ONU %s WiFi %s').format(onu.sn, BANDS[band]), [
		E('table', { 'class': 'table' }, [ row(_('SSID'), ssid), row(_('Key (WPA2)'), key), row(_('Enabled'), on) ]),
		E('div', { 'class': 'right' }, [
			E('button', { 'class': 'btn', 'click': ui.hideModal }, _('Cancel')),
			E('button', { 'class': 'btn cbi-button-remove', 'click': function() {
				callOnuWifiSet(onu.sn, band, '', '', false).then(notify);
			} }, _('Leave to the ONU')),
			E('button', { 'class': 'btn cbi-button-positive', 'click': function() {
				callOnuWifiSet(onu.sn, band, ssid.value, key.value, on.checked).then(notify);
			} }, _('Save'))
		])
	]);
}

/* a routing ONU's own settings, sent over OMCI (OLT-MANAGEMENT.md): the keys of each kind of item */
var HGU_PASSWORD = [ 'password', _('Password (empty: unchanged)'), 'password' ];
var HGU_FIELDS = {
	wan: [ [ 'type', _('Service: internet, tr069, voice, other, internet_tr069, voice_internet, voice_tr069, voice_internet_tr069') ],
		[ 'mode', _('Mode: dhcp, pppoe, static, bridge') ], [ 'vlan', _('VLAN (empty: untagged)') ], [ 'pri', _('802.1p priority') ],
		[ 'mtu', _('MTU') ], [ 'ports', _('LAN ports and SSIDs (bit mask: LAN1 = 1, LAN2 = 2, first 2.4 GHz SSID = 16, first 5 GHz SSID = 256)') ],
		[ 'proto', _('IP version: ipv4, ipv6, both') ], [ 'ip', _('IPv4 address') ], [ 'mask', _('IPv4 mask') ],
		[ 'gw', _('IPv4 gateway') ], [ 'dns', _('IPv4 DNS (two at most, comma)') ], [ 'user', _('PPPoE user') ], HGU_PASSWORD,
		[ 'auth', _('PPPoE authentication: auto, chap, pap') ], [ 'service', _('PPPoE service name') ],
		[ 'ip6', _('IPv6 mode: auto, dhcpv6, static') ], [ 'addr6', _('IPv6 address') ], [ 'prefix6', _('IPv6 prefix length') ],
		[ 'gw6', _('IPv6 gateway') ], [ 'dns6', _('IPv6 DNS (two at most, comma)') ], [ 'igmp', _('IGMP') ],
		[ 'mvlan', _('Multicast VLAN') ] ],
	acl: [ [ 'telnet', _('Telnet port from the WAN (0: refused)') ], [ 'http', _('HTTP port from the WAN (0: refused)') ],
		[ 'https', _('HTTPS port from the WAN (0: refused)') ], [ 'icmp', _('Ping from the WAN (0 or 1)') ] ],
	lan: [ [ 'ip', _('LAN address') ], [ 'mask', _('LAN mask') ], [ 'dhcp', _('DHCP: off, server, relay') ],
		[ 'start', _('First address') ], [ 'end', _('Last address') ], [ 'gw', _('Gateway') ], [ 'dns', _('DNS') ],
		[ 'lease', _('Lease (s)') ], [ 'domain', _('Domain') ], [ 'relay', _('DHCP relay server') ] ],
	user: [ [ 'name', _('User name') ], HGU_PASSWORD ],
	admin: [ [ 'name', _('User name') ], HGU_PASSWORD ]
};

function editHgu(onu, item, settings) {
	var fields = HGU_FIELDS[item.replace(/[0-9]$/, '')], values = {};
	settings.split(' ').forEach(function(s) {
		var i = s.indexOf('=');
		values[s.substring(0, i)] = s.substring(i + 1);
	});
	formModal(_('ONU %s: %s').format(onu.sn, item), fields, values, function(v) {
		callOnuHguSet(onu.port, onu.sn, item, fields.filter(function(f) { return f[0] != 'password' && v(f[0]) !== ''; })
			.map(function(f) { return f[0] + '=' + v(f[0]); }).join(' '),
			fields.indexOf(HGU_PASSWORD) < 0 ? '' : v('password')).then(notify);
	});
}

function hguTable(onu) {
	var items = {};
	((onu.hgu && onu.hgu.items) || []).forEach(function(i) { items[i.item] = i; });
	return rowsTable([ _('Router setting'), _('Value'), _('On the ONU'), '' ],
		[ 'wan0', 'wan1', 'wan2', 'wan3', 'wan4', 'wan5', 'wan6', 'wan7', 'lan', 'acl', 'user', 'admin' ].map(function(name) {
			var i = items[name];
			return [ name, i ? i.settings : _('left to the ONU'),
				i ? i.state + (i.why ? ' (%s, ME %d, %d)'.format(i.why, i.me, i.result) : '') + (i.got ? ': ' + i.got : '') : '-', E('div', {}, [
				E('button', { 'class': 'btn cbi-button-edit', 'click': function() { editHgu(onu, name, i ? i.settings : ''); } }, _('Edit')),
				i ? E('button', { 'class': 'btn cbi-button-remove', 'click': function() {
					callOnuHguSet(onu.port, onu.sn, name, '', '').then(notify);
				} }, _('Leave to the ONU')) : '' ]) ];
		}));
}

function tabContent(onu, tab, alarms) {
	switch (tab[0]) {
	case 'optics':
		return E('div', {}, [ kvTable(onu, tab[2]), renderAlarms((alarms || []).filter(function(a) { return a.onu == onu.id; })) ]);
	case 'ports':
		return rowsTable([ _('Port'), _('Enabled'), _('Link'), _('Speed') ], (onu.unis || []).map(function(u, i) {
			return [ 'LAN%d (ME %d)'.format(i + 1, u.me), u.enabled == null ? '-' : u.enabled ? _('yes') : _('no'),
				u.up == null ? '-' : u.up ? _('up') : _('down'),
				u.speed_mbps ? '%d Mbit/s %s'.format(u.speed_mbps, u.duplex) : '-' ];
		}), _('This ONU reported no Ethernet port'));
	case 'wan':
		return E('div', {}, [ kvTable(onu, tab[2]),
			rowsTable([ _('GEM port'), _('Alloc-ID'), _('T-CONT'), _('C-VLAN'), _('P-bits'), _('Upstream limit'),
				_('Committed rate'), _('CBS / PBS (bytes)') ],
				(onu.gems || []).map(function(g) {
					return [ g.gem, g.alloc, g.tcont, g.vlan, g.pbits, g.us_mbps ? '%d Mbit/s'.format(g.us_mbps) : '-',
						g.us_cir_mbps ? '%d Mbit/s'.format(g.us_cir_mbps) : '-',
						g.us_mbps ? '%d / %d'.format(g.us_cbs, g.us_pbs) : '-' ];
				}), _('No GEM port beyond the service\'s')), hguTable(onu) ]);
	case 'wifi':
		return wifiTab(onu);
	case 'devices':
		return rowsTable([ _('MAC address'), _('Last seen') ], (onu.devices || []).map(function(d) {
			return [ d.mac, _('%ds ago').format(d.age_s) ];
		}), _('No device heard behind this ONU in the last 5 minutes'));
	default:
		return kvTable(onu, tab[2]);
	}
}

function showOnu(port, id) {
	return Promise.all([ callOnu(port, id), callAlarms() ]).then(function(r) {
		return r[0].error ? r : callOnuHgu(port, r[0].sn).then(function(hgu) {
			r[0].port = port;
			r[0].hgu = hgu;
			return r;
		});
	}).then(function(r) {
		var onu = r[0], tabs;
		if (onu.error) {
			ui.showModal(_('ONU %d').format(id), [ E('p', {}, onu.error),
				E('div', { 'class': 'right' }, E('button', { 'class': 'btn', 'click': ui.hideModal }, _('Close'))) ]);
			return;
		}
		tabs = E('div', {}, TABS.map(function(t) {
			return E('div', { 'data-tab': t[0], 'data-tab-title': t[1] }, tabContent(onu, t, r[1].alarms));
		}));
		ui.showModal(_('ONU %d').format(id) + (onu.name ? ' - ' + onu.name : ''), [
			tabs,
			E('div', { 'class': 'right' }, [
				E('button', { 'class': 'btn cbi-button-action', 'click': function() { editOnu(onu); } }, _('Edit')),
				E('button', { 'class': 'btn cbi-button-action', 'click': function() { rebootOnu(onu.sn); } }, _('Reboot')),
				E('button', { 'class': 'btn cbi-button-action', 'click': function() { activateOnu(onu.sn, onu.link == 'disabled'); } },
					onu.link == 'disabled' ? _('Enable') : _('Disable')),
				E('button', { 'class': 'btn cbi-button-remove', 'click': function() { deleteOnu(onu.sn); } }, _('Delete')),
				E('button', { 'class': 'btn', 'click': ui.hideModal }, _('Close'))
			])
		]);
		ui.tabs.initTabGroup(tabs.childNodes);
	});
}

function notify(r) {
	if (r.error)
		ui.addNotification(null, E('p', {}, r.error), 'danger');
	ui.hideModal();
}

/* onu_add, for a serial of the autofind table or one already added: its C-VLAN and the operator's tags */
function editOnu(onu) {
	var input = function(key, value) {
		return E('input', { 'class': 'cbi-input-text', 'name': key, 'value': value == null ? '' : String(value) });
	};
	var fields = [ [ 'vlan', _('C-VLAN (empty: the port\'s auto-add VLAN)') ],
		[ 'line_profile', _('Line profile (empty: the port\'s auto-add one)') ],
		[ 'service_profile', _('Service profile (empty: the port\'s auto-add one)') ], [ 'name', _('Name') ],
		[ 'nap', _('NAP / splitter') ] ];
	var box = E('table', { 'class': 'table' }, fields.map(function(f) {
		return E('tr', { 'class': 'tr' }, [ E('td', { 'class': 'td left', 'width': '33%' }, f[1]),
			E('td', { 'class': 'td left' }, input(f[0], onu[f[0]])) ]);
	}));
	ui.showModal(_('ONU %s').format(onu.sn), [ box, E('div', { 'class': 'right' }, [
		E('button', { 'class': 'btn', 'click': ui.hideModal }, _('Cancel')),
		E('button', { 'class': 'btn cbi-button-positive', 'click': function() {
			var v = function(k) { return box.querySelector('[name="' + k + '"]').value.trim(); };
			callOnuAdd(onu.sn, v('vlan') === '' ? null : +v('vlan'), v('name'), v('nap'),
				v('line_profile') === '' ? null : +v('line_profile'),
				v('service_profile') === '' ? null : +v('service_profile')).then(notify);
		} }, _('Save'))
	]) ]);
}

function rebootOnu(sn) {
	if (confirm(_('Reboot %s? Its customers lose service until it is back online.').format(sn)))
		callOnuReboot(sn).then(notify);
}

/* disable holds the ONU off the PON (O7) until enabled; kept across a reboot of the OLT */
function activateOnu(sn, active) {
	if (active || confirm(_('Disable %s? It stays off the PON until enabled.').format(sn)))
		callOnuActivate(sn, active).then(notify);
}

function deleteOnu(sn) {
	if (confirm(_('Withdraw the authorization of %s? It goes back to the autofind table.').format(sn)))
		callOnuDelete(sn).then(notify);
}

/* serials heard and not authorized */
function renderAutofind(found) {
	var list = (found && found.autofind) || [];
	if (!list.length)
		return E('p', {}, _('No unauthorized ONU heard'));
	return E('table', { 'class': 'table' }, list.map(function(a) {
		return E('tr', { 'class': 'tr' }, [ E('td', { 'class': 'td left' }, a.sn),
			E('td', { 'class': 'td right' }, E('button', { 'class': 'btn cbi-button-add', 'click': function() {
				editOnu({ sn: a.sn });
			} }, _('Add'))) ]);
	}));
}

/* one row per PON port, like the G01's PON list; its settings open in a modal */
function renderPorts(ports) {
	return rowsTable([ _('PON port'), _('Wire'), _('Laser'), _('ONUs online / total'), _('Weakest OLT RX (dBm)'),
		_('Frames up / down / dropped'), '' ], (ports || []).map(function(p) {
		if (p.error)
			return [ p.port, E('em', {}, p.error), '-', '-', '-', '-', '' ];
		return [ p.port, p.wire || '-', p.laser == null ? '-' : (p.laser ? _('on') : _('off')),
			'%d / %d'.format(p.online || 0, p.onus || 0), p.worst_olt_rx_dbm || '-',
			'%d / %d / %d'.format(p.us_frames || 0, p.ds_frames || 0, p.dropped || 0),
			E('button', { 'class': 'btn cbi-button-edit', 'click': function() { editPort(p.port); } }, _('Edit')) ];
	}), _('No PON port'));
}

/* one select per setting, applied on change; a control this PON MAC lacks is said so, never offered */
function editPort(name) {
	var body = E('div', {}, E('em', { 'class': 'spinning' }, _('Loading')));
	var refresh = function() {
		return callPort(name).then(function(port) { body.replaceChildren(portSettings(name, port, refresh)); });
	};
	ui.showModal(_('PON port %s').format(name), [ body,
		E('div', { 'class': 'right' }, E('button', { 'class': 'btn', 'click': ui.hideModal }, _('Close'))) ]);
	refresh();
}

function portSettings(name, port, refresh) {
	if (port.error)
		return E('p', { 'class': 'alert-message warning' }, port.error);
	var set = function(key, value) {
		return callPortSet(name, key, value).then(function(r) {
			if (r.error)
				ui.addNotification(null, E('p', {}, r.error), 'danger');
			return refresh();
		});
	};
	return E('table', { 'class': 'table' }, SETTINGS.map(function(s) {
		var cur = port[s[0]], cell;
		if (cur == null)
			cell = E('em', {}, _('not available on this PON MAC'));
		else if (!s[2])
			cell = E('input', { 'class': 'cbi-input-text', 'value': String(cur), 'change': function(ev) {
				set(s[0], ev.target.value.trim());
			} });
		else
			cell = E('select', { 'class': 'cbi-input-select', 'change': function(ev) {
				set(s[0], ev.target.value);
			} }, s[2].map(function(v) {
				var o = E('option', { 'value': v[0] }, v[1]);
				o.selected = String(cur) == v[0];
				return o;
			}));
		return E('tr', { 'class': 'tr' }, [ E('td', { 'class': 'td left', 'width': '33%' }, s[1]), E('td', { 'class': 'td left' }, cell) ]);
	}).concat([ E('tr', { 'class': 'tr' }, [ E('td', { 'class': 'td left' }, _('Optics values')),
		E('td', { 'class': 'td left' }, port.optics || '-') ]) ]));
}

/* the profiles of each kind: one row each, edited in a modal; a change re-provisions the ONUs on it */
var PROFILES = {
	line: [ _('Line profiles'), [ [ 'pbit', _('P-bit (0..7)') ], [ 'us_mbps', _('Upstream limit (Mbit/s, 0: none)') ],
		[ 'cir_mbps', _('Committed upstream rate (Mbit/s, up to the limit)') ], [ 'cbs', _('Committed burst (bytes)') ],
		[ 'pbs', _('Peak burst (bytes)') ],
		[ 'gems', _('Other GEM ports: none, or T-CONT/VLAN/p-bits (hex)/Mbit/s[/CIR Mbit/s/CBS/PBS], comma separated') ] ] ],
	service: [ _('Service profiles'), [ [ 'uni', _('UNI VLAN: tag (the ONU tags) or transparent (the subscriber tags)') ],
		[ 'mac_limit', _('MAC addresses the ONU learns (0: no limit)') ],
		[ 'uni_mac_limit', _('MAC addresses each Ethernet UNI learns (0: no limit)') ] ] ]
};

function renderProfiles(kind, r) {
	var opts = PROFILES[kind][1];
	if (r && r.error)
		return E('p', { 'class': 'alert-message warning' }, r.error);
	return E('div', {}, [ rowsTable([ _('ID'), _('Name') ].concat(opts.map(function(o) { return o[1]; }), [ _('ONUs'), '' ]),
		((r && r.profiles) || []).map(function(p) {
			return [ p.id, p.name || '-' ].concat(opts.map(function(o) { return p[o[0]]; }), [ p.onus, E('div', {}, [
				E('button', { 'class': 'btn cbi-button-edit', 'click': function() { editProfile(kind, p); } }, _('Edit')),
				p.id == 1 ? '' : E('button', { 'class': 'btn cbi-button-remove', 'click': function() {
					callProfileDelete(kind, p.id).then(notify);
				} }, _('Delete')) ]) ]);
		}), _('No profile')),
		E('button', { 'class': 'btn cbi-button-add', 'click': function() { editProfile(kind, {}); } }, _('Add profile')) ]);
}

function editProfile(kind, p) {
	var fields = [ [ 'id', _('ID') ], [ 'name', _('Name') ] ].concat(PROFILES[kind][1]);
	var box = E('table', { 'class': 'table' }, fields.map(function(f) {
		var attrs = { 'class': 'cbi-input-text', 'name': f[0], 'value': p[f[0]] == null ? '' : String(p[f[0]]) };
		if (f[0] == 'id' && p.id != null)
			attrs.readonly = true;
		return E('tr', { 'class': 'tr' }, [ E('td', { 'class': 'td left', 'width': '33%' }, f[1]),
			E('td', { 'class': 'td left' }, E('input', attrs)) ]);
	}));
	ui.showModal(PROFILES[kind][0], [ box, E('div', { 'class': 'right' }, [
		E('button', { 'class': 'btn', 'click': ui.hideModal }, _('Cancel')),
		E('button', { 'class': 'btn cbi-button-positive', 'click': function() {
			var v = function(k) { var i = box.querySelector('[name="' + k + '"]'); return i ? i.value.trim() : ''; };
			var n = function(k) { return v(k) === '' ? null : +v(k); };
			callProfileSet(kind, +v('id'), v('name'), n('pbit'), n('us_mbps'), n('cir_mbps'), n('cbs'), n('pbs'),
				v('uni') || null, n('mac_limit'), n('uni_mac_limit'), v('gems') || null).then(notify);
		} }, _('Save'))
	]) ]);
}

/* a modal of text inputs, fields [ key, label, input type ]; save gets a reader of them */
function formModal(title, fields, values, save) {
	var box = E('table', { 'class': 'table' }, fields.map(function(f) {
		return E('tr', { 'class': 'tr' }, [ E('td', { 'class': 'td left', 'width': '33%' }, f[1]),
			E('td', { 'class': 'td left' }, E('input', { 'class': 'cbi-input-text', 'type': f[2] || 'text', 'name': f[0],
				'value': values[f[0]] == null ? '' : String(values[f[0]]) })) ]);
	}));
	ui.showModal(title, [ box, E('div', { 'class': 'right' }, [
		E('button', { 'class': 'btn', 'click': ui.hideModal }, _('Cancel')),
		E('button', { 'class': 'btn cbi-button-positive', 'click': function() {
			save(function(k) { return box.querySelector('[name="' + k + '"]').value.trim(); });
		} }, _('Save'))
	]) ]);
}

/* service ports: the C-VLAN an uplink port carries as an S-VLAN, translated or stacked (QinQ) */
var SPORT_FIELDS = [ [ 'id', _('ID') ], [ 'name', _('Name') ], [ 'dev', _('Uplink port') ], [ 'vlan', _('C-VLAN') ],
	[ 'mode', _('Mode: translate or qinq') ], [ 'svlan', _('S-VLAN (uplink side)') ] ];

function renderServicePorts(r) {
	if (r && r.error)
		return E('p', { 'class': 'alert-message warning' }, r.error);
	var title = _('Service port');
	var edit = function(p) {
		formModal(title, SPORT_FIELDS, p, function(v) {
			callServicePortSet(+v('id'), v('name'), v('dev'), +v('vlan'), v('mode'), +v('svlan')).then(notify);
		});
	};
	return E('div', {}, [ rowsTable(SPORT_FIELDS.map(function(f) { return f[1]; }).concat([ '' ]),
		((r && r.service_ports) || []).map(function(p) {
			return SPORT_FIELDS.map(function(f) { return p[f[0]] == null ? '-' : p[f[0]]; }).concat([ E('div', {}, [
				E('button', { 'class': 'btn cbi-button-edit', 'click': function() { edit(p); } }, _('Edit')),
				E('button', { 'class': 'btn cbi-button-remove', 'click': function() { callServicePortDelete(p.id).then(notify); } },
					_('Delete')) ]) ]);
		}), _('No service port')),
		E('p', {}, _('Uplink ports: %s').format(((r && r.devs) || []).join(', ') || '-')),
		E('button', { 'class': 'btn cbi-button-add', 'click': function() { edit({ mode: 'translate' }); } }, _('Add service port')) ]);
}

/* the MAC table: static and blackhole entries (kept), then the bridge's FDB as the kernel holds it */
var MAC_FIELDS = [ [ 'mac', _('MAC') ], [ 'action', _('Action: static or blackhole') ], [ 'dev', _('Port (static)') ],
	[ 'vlan', _('VLAN (static, 0: none)') ] ];

function renderMacTable(r) {
	if (r && r.error)
		return E('p', { 'class': 'alert-message warning' }, r.error);
	var edit = function(m) {
		formModal(_('MAC entry'), MAC_FIELDS, m, function(v) {
			callMacSet(v('mac'), v('action'), v('dev'), v('vlan') === '' ? 0 : +v('vlan')).then(notify);
		});
	};
	return E('div', {}, [ rowsTable(MAC_FIELDS.map(function(f) { return f[1]; }).concat([ '' ]),
		((r && r.entries) || []).map(function(m) {
			return MAC_FIELDS.map(function(f) { return m[f[0]] == null ? '-' : m[f[0]]; }).concat([ E('div', {}, [
				E('button', { 'class': 'btn cbi-button-edit', 'click': function() { edit(m); } }, _('Edit')),
				E('button', { 'class': 'btn cbi-button-remove', 'click': function() { callMacDelete(m.mac).then(notify); } },
					_('Delete')) ]) ]);
		}), _('No MAC entry')),
		E('button', { 'class': 'btn cbi-button-add', 'click': function() { edit({ action: 'static' }); } }, _('Add MAC entry')),
		E('h4', {}, _('Bridge %s FDB').format((r && r.bridge) || '-')),
		rowsTable([ _('MAC'), _('Port'), _('VLAN'), _('State') ], ((r && r.fdb) || []).map(function(f) {
			return [ f.mac, f.dev, f.vlan == null ? '-' : f.vlan, f.state ];
		}), _('Empty')) ]);
}

/* each ONU's firmware: an image uploaded to the OLT's RAM, sent to the ONU over OMCI, activated and committed */
var ONU_IMAGE = '/tmp/olt_onu_image';
var UPGRADE_STATE = { none: '-', due: _('Starting'), sending: _('Sending'), activated: _('Restarting on the new image'),
	done: _('Done'), failed: _('Failed') };

function upgradeOnu(sn, ev) {
	return ui.uploadFile(ONU_IMAGE, ev.target).then(function() {
		return callOnuUpgrade(sn, ONU_IMAGE);
	}).then(notify, function(e) { ui.addNotification(null, E('p', {}, e.message), 'danger'); });
}

function renderUpgrades(r) {
	if (r && r.error)
		return E('p', { 'class': 'alert-message warning' }, r.error);
	return rowsTable([ _('Serial number'), _('Online'), _('State'), _('Progress'), _('Failure'), '' ],
		((r && r.onus) || []).map(function(o) {
			var busy = [ 'due', 'sending', 'activated' ].indexOf(o.state) >= 0;
			return [ o.sn, text('online', o.online), UPGRADE_STATE[o.state] || o.state, o.progress == null ? '-' : o.progress + ' %',
				o.state == 'failed' ? '%s: %s (%d)'.format(o.step, o.why, o.result) : '-',
				E('button', { 'class': 'btn cbi-button-action', 'disabled': (busy || !o.online) ? '' : null,
					'click': ui.createHandlerFn(this, upgradeOnu, o.sn) }, _('Upgrade')) ];
		}), _('No ONU'));
}

/* the standing alarms of olt-alarms, one line each */
function renderAlarms(alarms) {
	if (!alarms || !alarms.length)
		return E('p', {}, _('No alarm'));
	return E('ul', { 'class': 'alert-message warning' }, alarms.map(function(a) {
		return E('li', {}, _('%s: %s %s since %s').format(a.nap != null ? _('NAP %s').format(a.nap) : _('ONU %d').format(a.onu), a.alarm, a.value,
			new Date(a.since * 1000).toLocaleString()));
	}));
}

function render(data, alarms, found) {
	if (data.error)
		return E('p', { 'class': 'alert-message warning' }, data.error);
	var onus = data.onus || [];
	var rows = onus.map(function(onu) {
		return FIELDS.slice(0, LISTED).map(function(f) { return text(f[0], onu[f[0]]); }).concat([
			E('button', { 'class': 'btn cbi-button', 'click': ui.createHandlerFn(this, showOnu, onu.port, onu.id) }, _('View'))
		]);
	});
	var table = E('table', { 'class': 'table' }, [
		E('tr', { 'class': 'tr table-titles' }, FIELDS.slice(0, LISTED).map(function(f) {
			return E('th', { 'class': 'th' }, f[1]);
		}).concat([ E('th', { 'class': 'th' }) ]))
	]);
	cbi_update_table(table, rows, E('em', {}, _('No ONU on the PON port')));
	return E('div', {}, [
		E('h3', {}, _('Alarms')), renderAlarms(alarms && alarms.alarms),
		table,
		E('h3', {}, _('Autofind')), renderAutofind(found)
	]);
}

return view.extend({
	load: function() {
		return Promise.all([ callOnus(), callAlarms(), callPorts(), callAutofind(), callProfiles('line'), callProfiles('service'),
			callServicePorts(), callMacTable(), callOnuUpgradeStatus() ]);
	},

	render: function(data) {
		var box = E('div', {}, render(data[0], data[1], data[3]));
		var portBox = E('div', {}, renderPorts(data[2].ports));
		var lineBox = E('div', {}, renderProfiles('line', data[4]));
		var serviceBox = E('div', {}, renderProfiles('service', data[5]));
		var sportBox = E('div', {}, renderServicePorts(data[6]));
		var macBox = E('div', {}, renderMacTable(data[7]));
		var upgradeBox = E('div', {}, renderUpgrades(data[8]));
		poll.add(function() {
			return Promise.all([ callOnus(), callAlarms(), callAutofind(), callPorts(), callProfiles('line'),
				callProfiles('service'), callServicePorts(), callMacTable(), callOnuUpgradeStatus() ]).then(function(fresh) {
				box.replaceChildren(render(fresh[0], fresh[1], fresh[2]));
				portBox.replaceChildren(renderPorts(fresh[3].ports));
				lineBox.replaceChildren(renderProfiles('line', fresh[4]));
				serviceBox.replaceChildren(renderProfiles('service', fresh[5]));
				sportBox.replaceChildren(renderServicePorts(fresh[6]));
				macBox.replaceChildren(renderMacTable(fresh[7]));
				upgradeBox.replaceChildren(renderUpgrades(fresh[8]));
			});
		}, 5);
		return E('div', { 'class': 'cbi-map' }, [ E('h2', {}, _('PON ports')), portBox, E('h2', {}, PROFILES.line[0]), lineBox,
			E('h2', {}, PROFILES.service[0]), serviceBox, E('h2', {}, _('Service ports')), sportBox,
			E('h2', {}, _('MAC table')), macBox, E('h2', {}, _('ONUs')), box, E('h2', {}, _('ONU firmware')), upgradeBox ]);
	},

	handleSave: null,
	handleSaveApply: null,
	handleReset: null
});