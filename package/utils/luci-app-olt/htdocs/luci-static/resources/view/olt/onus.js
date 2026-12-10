'use strict';
'require view';
'require rpc';
'require ui';
'require poll';

/* The ONU list, and each ONU's view, from ubus `olt` (the source the SmartOLT management reads too). */
var callOnus = rpc.declare({ object: 'olt', method: 'onus' });
var callOnu = rpc.declare({ object: 'olt', method: 'onu', params: [ 'id' ] });

var FIELDS = [
	[ 'id', _('ONU ID') ], [ 'sn', _('Serial number') ], [ 'link', _('Link') ], [ 'phase', _('OMCI phase') ],
	[ 'online', _('Online') ], [ 'gem', _('GEM port') ], [ 'alloc', _('Alloc-ID') ],
	[ 'omci_tx', _('OMCI sent') ], [ 'omci_rx', _('OMCI received') ], [ 'fail', _('Last failure') ]
];

function text(key, value) {
	if (key == 'online')
		return value ? _('yes') : _('no');
	return (value == null) ? '-' : String(value);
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

function render(data) {
	if (data.error)
		return E('p', { 'class': 'alert-message warning' }, data.error);
	var port = data.port || {}, onus = data.onus || [];
	var rows = onus.map(function(onu) {
		return FIELDS.slice(0, 7).map(function(f) { return text(f[0], onu[f[0]]); }).concat([
			E('button', { 'class': 'btn cbi-button', 'click': ui.createHandlerFn(this, showOnu, onu.id) }, _('View'))
		]);
	});
	var table = E('table', { 'class': 'table' }, [
		E('tr', { 'class': 'tr table-titles' }, FIELDS.slice(0, 7).map(function(f) {
			return E('th', { 'class': 'th' }, f[1]);
		}).concat([ E('th', { 'class': 'th' }) ]))
	]);
	cbi_update_table(table, rows, E('em', {}, _('No ONU on the PON port')));
	return E('div', {}, [
		E('p', {}, _('PON port on %s: %d ONU(s), %d online; frames up %d, down %d, dropped %d').format(
			port.wire || '?', onus.length, onus.filter(function(o) { return o.online; }).length,
			port.us_frames || 0, port.ds_frames || 0, port.dropped || 0)),
		table
	]);
}

return view.extend({
	load: function() {
		return callOnus();
	},

	render: function(data) {
		var box = E('div', {}, render(data));
		poll.add(function() {
			return callOnus().then(function(fresh) {
				box.replaceChildren(render(fresh));
			});
		}, 5);
		return E('div', { 'class': 'cbi-map' }, [ E('h2', {}, _('ONUs')), box ]);
	},

	handleSave: null,
	handleSaveApply: null,
	handleReset: null
});
