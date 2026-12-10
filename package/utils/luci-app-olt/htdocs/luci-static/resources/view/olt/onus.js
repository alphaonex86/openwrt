'use strict';
'require view';
'require rpc';
'require ui';
'require poll';

/* The ONU list, and each ONU's view, from ubus `olt` (the source the SmartOLT management reads too). */
var callOnus = rpc.declare({ object: 'olt', method: 'onus' });
var callOnu = rpc.declare({ object: 'olt', method: 'onu', params: [ 'id' ] });
var callAlarms = rpc.declare({ object: 'olt', method: 'alarms' });
var callPort = rpc.declare({ object: 'olt', method: 'port' });
var callPortSet = rpc.declare({ object: 'olt', method: 'port_set', params: [ 'key', 'value' ] });

/* the PON port settings (OLT-MANAGEMENT.md): key, label, the values offered */
var SETTINGS = [
	[ 'max_distance_km', _('Max logic distance (km)'), [ '20', '40', '60' ] ],
	[ 'auth', _('ONU authorization'), [ 'auto', 'manual' ] ],
	[ 'laser', _('Laser'), [ '1', '0' ] ],
	[ 'fec_ds', _('Downstream FEC'), [ '1', '0' ] ],
	[ 'onu_isolation', _('ONU isolation'), [ '1', '0' ] ]
];
var LISTED = 9;	/* the list's columns: FIELDS up to the OLT RX */

var FIELDS = [
	[ 'id', _('ONU ID') ], [ 'sn', _('Serial number') ], [ 'link', _('Link') ], [ 'phase', _('OMCI phase') ],
	[ 'online', _('Online') ], [ 'distance_m', _('Distance (m)') ], [ 'uptime_s', _('Uptime') ],
	[ 'onu_rx_dbm', _('ONU RX (dBm)') ], [ 'olt_rx_dbm', _('OLT RX (dBm)') ], [ 'onu_tx_dbm', _('ONU TX (dBm)') ],
	[ 'gem', _('GEM port') ], [ 'alloc', _('Alloc-ID') ], [ 'vendor', _('Vendor') ], [ 'version', _('Version') ],
	[ 'equipment_id', _('Equipment ID') ], [ 'last_up', _('Last up') ], [ 'last_down', _('Last down') ],
	[ 'last_down_cause', _('Last down cause') ], [ 'ups', _('Times up') ], [ 'losses', _('Times lost') ],
	[ 'omci_tx', _('OMCI sent') ], [ 'omci_rx', _('OMCI received') ], [ 'fail', _('Last failure') ]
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

function showOnu(id) {
	return callOnu(id).then(function(onu) {
		ui.showModal(_('ONU %d').format(id), [
			onu.error ? E('p', {}, onu.error) : E('table', { 'class': 'table' }, FIELDS.map(function(f) {
				return E('tr', { 'class': 'tr' }, [
					E('td', { 'class': 'td left', 'width': '33%' }, f[1]),
					E('td', { 'class': 'td left' }, text(f[0], onu[f[0]]))
				]);
			})),
			E('div', { 'class': 'right' }, E('button', { 'class': 'btn', 'click': ui.hideModal }, _('Close')))
		]);
	});
}

function setPort(box, key, value) {
	return callPortSet(key, value).then(function(r) {
		if (r.error)
			ui.addNotification(null, E('p', {}, r.error), 'danger');
		return callPort();
	}).then(function(port) {
		box.replaceChildren(renderPort(box, port));
	});
}

/* one select per setting; a control this PON MAC lacks is said so, never offered */
function renderPort(box, port) {
	if (port.error)
		return E('p', { 'class': 'alert-message warning' }, port.error);
	return E('table', { 'class': 'table' }, SETTINGS.map(function(s) {
		var cur = port[s[0]], cell;
		if (cur == null)
			cell = E('em', {}, _('not available on this PON MAC'));
		else
			cell = E('select', { 'class': 'cbi-input-select', 'change': function(ev) {
				setPort(box, s[0], ev.target.value);
			} }, s[2].map(function(v) {
				var o = E('option', { 'value': v }, v);
				o.selected = String(cur) == v;
				return o;
			}));
		return E('tr', { 'class': 'tr' }, [ E('td', { 'class': 'td left', 'width': '33%' }, s[1]), E('td', { 'class': 'td left' }, cell) ]);
	}).concat([ E('tr', { 'class': 'tr' }, [ E('td', { 'class': 'td left' }, _('Optics values')),
		E('td', { 'class': 'td left' }, port.optics || '-') ]) ]));
}

/* the standing alarms of olt-alarms, one line each */
function renderAlarms(alarms) {
	if (!alarms || !alarms.length)
		return E('p', {}, _('No alarm'));
	return E('ul', { 'class': 'alert-message warning' }, alarms.map(function(a) {
		return E('li', {}, _('ONU %d: %s %s since %s').format(a.onu, a.alarm, a.value,
			new Date(a.since * 1000).toLocaleString()));
	}));
}

function render(data, alarms) {
	if (data.error)
		return E('p', { 'class': 'alert-message warning' }, data.error);
	var port = data.port || {}, onus = data.onus || [];
	var rows = onus.map(function(onu) {
		return FIELDS.slice(0, LISTED).map(function(f) { return text(f[0], onu[f[0]]); }).concat([
			E('button', { 'class': 'btn cbi-button', 'click': ui.createHandlerFn(this, showOnu, onu.id) }, _('View'))
		]);
	});
	var table = E('table', { 'class': 'table' }, [
		E('tr', { 'class': 'tr table-titles' }, FIELDS.slice(0, LISTED).map(function(f) {
			return E('th', { 'class': 'th' }, f[1]);
		}).concat([ E('th', { 'class': 'th' }) ]))
	]);
	cbi_update_table(table, rows, E('em', {}, _('No ONU on the PON port')));
	return E('div', {}, [
		E('p', {}, _('PON port on %s: %d ONU(s), %d online; frames up %d, down %d, dropped %d').format(
			port.wire || '?', onus.length, onus.filter(function(o) { return o.online; }).length,
			port.us_frames || 0, port.ds_frames || 0, port.dropped || 0)),
		E('h3', {}, _('Alarms')), renderAlarms(alarms && alarms.alarms),
		table
	]);
}

return view.extend({
	load: function() {
		return Promise.all([ callOnus(), callAlarms(), callPort() ]);
	},

	render: function(data) {
		var box = E('div', {}, render(data[0], data[1]));
		var portBox = E('div', {});
		portBox.appendChild(renderPort(portBox, data[2]));
		poll.add(function() {
			return Promise.all([ callOnus(), callAlarms() ]).then(function(fresh) {
				box.replaceChildren(render(fresh[0], fresh[1]));
			});
		}, 5);
		return E('div', { 'class': 'cbi-map' }, [ E('h2', {}, _('PON port')), portBox, E('h2', {}, _('ONUs')), box ]);
	},

	handleSave: null,
	handleSaveApply: null,
	handleReset: null
});
