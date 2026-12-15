'use strict';
'require view';
'require form';
'require rpc';
'require ui';

/* The OLT's switch: the VLAN table, port VLANs and isolation, lags, RSTP, the mirror. Saved to UCI olt and applied by
   /etc/init.d/olt-port (olt_switch.sh), the settings ubus olt switch_set writes too; a refused setting is logged. */
var callSwitch = rpc.declare({ object: 'olt', method: 'switch' });
var callMacFlush = rpc.declare({ object: 'olt', method: 'mac_flush', params: [ 'dev', 'vlan' ] });

function vidList(o) {
	o.datatype = 'range(2,4094)';
	return o;
}

return view.extend({
	load: function() {
		return callSwitch();
	},

	render: function(sw) {
		var ports = (sw.ports || []).map(function(p) { return p.dev; });
		var m, s, o;

		m = new form.Map('olt', _('Switch'),
			_('Port VLANs need the PON port setting "uplink VLAN" filtered; VLAN 1 is the default VLAN, untagged on every port whose PVID is 1.'));

		s = m.section(form.TypedSection, 'vlan', _('VLAN table'));
		s.anonymous = true;
		s.addremove = true;
		o = s.option(form.Value, 'vid', _('VLAN ID'));
		o.datatype = 'range(2,4094)';
		o.rmempty = false;
		s.option(form.Value, 'name', _('Name'));

		s = m.section(form.TypedSection, 'port', _('Ports'), _('Section name: the port (%s).').format(ports.join(', ')));
		s.addremove = true;
		o = s.option(form.Value, 'pvid', _('PVID (untagged in)'));
		o.datatype = 'range(1,4094)';
		o.placeholder = '1';
		vidList(s.option(form.DynamicList, 'untagged', _('Untagged VLANs')));
		vidList(s.option(form.DynamicList, 'tagged', _('Tagged VLANs')));
		s.option(form.Flag, 'isolate', _('Isolated'), _('Reaches only the ports that are not isolated'));

		s = m.section(form.TypedSection, 'lag', _('Link aggregation'), _('Section name: the new port (a netdev name).'));
		s.addremove = true;
		o = s.option(form.MultiValue, 'ports', _('Members'));
		ports.forEach(function(p) { o.value(p); });
		o.rmempty = false;
		o = s.option(form.ListValue, 'mode', _('Mode'));
		o.value('lacp', _('LACP (802.3ad)'));
		o.value('static', _('Static'));
		o = s.option(form.ListValue, 'hash', _('Load balance'));
		o.value('layer2', _('MAC'));
		o.value('layer2+3', _('MAC + IP'));
		o.value('layer3+4', _('IP + port'));

		s = m.section(form.NamedSection, 'stp', 'stp', _('RSTP'));
		s.addremove = true;
		s.option(form.Flag, 'enabled', _('Enabled'));
		o = s.option(form.Value, 'priority', _('Bridge priority'));
		o.datatype = 'and(range(0,61440),uinteger)';
		o.placeholder = '32768';
		o.validate = function(id, v) { return (v === '' || +v % 4096 == 0) ? true : _('A multiple of 4096'); };
		o = s.option(form.Value, 'hello_time', _('Hello time (s)'));
		o.datatype = 'range(1,10)';
		o = s.option(form.Value, 'max_age', _('Max age (s)'));
		o.datatype = 'range(6,40)';
		o = s.option(form.Value, 'forward_delay', _('Forward delay (s)'));
		o.datatype = 'range(4,30)';

		s = m.section(form.NamedSection, 'mirror', 'mirror', _('Port mirroring'));
		s.addremove = true;
		o = s.option(form.ListValue, 'dest', _('Monitor port'));
		ports.forEach(function(p) { o.value(p); });
		o = s.option(form.MultiValue, 'ingress', _('Mirror what they receive'));
		ports.forEach(function(p) { o.value(p); });
		o = s.option(form.MultiValue, 'egress', _('Mirror what they send'));
		ports.forEach(function(p) { o.value(p); });

		return m.render().then(function(node) {
			var table = E('table', { 'class': 'table' }, [
				E('tr', { 'class': 'tr table-titles' }, [ _('Port'), _('PVID'), _('Untagged'), _('Tagged'), _('Isolated'),
					_('RSTP state'), '' ].map(function(t) { return E('th', { 'class': 'th' }, t); }))
			]);
			(sw.ports || []).forEach(function(p) {
				table.appendChild(E('tr', { 'class': 'tr' }, [ p.dev, p.pvid, (p.untagged || []).join(' '),
					(p.tagged || []).join(' '), p.isolate ? _('yes') : _('no'), p.stp_state,
					E('button', { 'class': 'btn cbi-button', 'click': ui.createHandlerFn(this, function() {
						return callMacFlush(p.dev, 0).then(function(r) {
							ui.addNotification(null, E('p', r.error ? r.error : _('MAC entries learnt on %s flushed').format(p.dev)),
								r.error ? 'danger' : 'info');
						});
					}) }, _('Flush MACs'))
				].map(function(c) { return E('td', { 'class': 'td' }, c); })));
			});
			node.insertBefore(E('div', { 'class': 'cbi-section' }, [ E('h3', _('Bridge ports now')), table ]), node.firstChild.nextSibling);
			return node;
		});
	}
});
