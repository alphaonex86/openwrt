'use strict';
'require view';
'require form';
'require rpc';
'require ui';

/* The OLT's management accounts (stock web user management, AAA, operation log, USB stick) on ubus olt-admin and
   UCI tacplus: users with a level, TACACS+ and the login lockout, the log of every change, and the stick's backup,
   restore and image upgrade. */
var callUsers = rpc.declare({ object: 'olt-admin', method: 'users', expect: { users: [] } });
var callUserSet = rpc.declare({ object: 'olt-admin', method: 'user_set', params: [ 'name', 'password', 'level' ] });
var callUserDelete = rpc.declare({ object: 'olt-admin', method: 'user_delete', params: [ 'name' ] });
var callOplog = rpc.declare({ object: 'olt-admin', method: 'oplog', expect: { oplog: [] } });
var callUsb = rpc.declare({ object: 'olt-admin', method: 'usb' });
var callUsbBackup = rpc.declare({ object: 'olt-admin', method: 'usb_backup' });
var callUsbRestore = rpc.declare({ object: 'olt-admin', method: 'usb_restore', params: [ 'file' ] });
var callUsbUpgrade = rpc.declare({ object: 'olt-admin', method: 'usb_upgrade', params: [ 'file' ] });

var LEVELS = [ 'admin', 'operator', 'guest' ];

function done(reply) {
	if (reply && reply.error)
		ui.addNotification(null, E('p', reply.error), 'danger');
	else
		window.location.reload();
}

function act(call, args, confirmText) {
	if (confirmText && !confirm(confirmText))
		return;
	return call.apply(null, args).then(done, function(e) { ui.addNotification(null, E('p', e.message), 'danger'); });
}

return view.extend({
	load: function() {
		return Promise.all([ callUsers(), callOplog(), callUsb().catch(function() { return {}; }) ]);
	},

	renderUsers: function(users) {
		var rows = users.map(function(u) {
			return [ u.name, u.level, E('button', { 'class': 'btn cbi-button-remove',
				'click': ui.createHandlerFn(this, act, callUserDelete, [ u.name ], _('Delete %s?').format(u.name)) },
				_('Delete')) ];
		});
		var name = E('input', { 'type': 'text', 'placeholder': _('name') });
		var pass = E('input', { 'type': 'password', 'placeholder': _('password (empty: unchanged)') });
		var level = E('select', {}, LEVELS.map(function(l) { return E('option', { 'value': l }, l); }));
		var table = E('table', { 'class': 'table' }, [
			E('tr', { 'class': 'tr table-titles' }, [ E('th', { 'class': 'th' }, _('User')),
				E('th', { 'class': 'th' }, _('Level')), E('th', { 'class': 'th' }) ]) ]);
		cbi_update_table(table, rows, E('em', _('No user')));
		return E('div', { 'class': 'cbi-section' }, [ E('h3', _('Users')), table,
			E('div', {}, [ name, ' ', pass, ' ', level, ' ', E('button', { 'class': 'btn cbi-button-apply',
				'click': ui.createHandlerFn(this, function() {
					return act(callUserSet, [ name.value, pass.value || null, level.value ]);
				}) }, _('Add or change')) ]) ]);
	},

	renderOplog: function(log) {
		var table = E('table', { 'class': 'table' }, [
			E('tr', { 'class': 'tr table-titles' }, [ _('Time'), _('User'), _('Source'), _('Change') ].map(function(t) {
				return E('th', { 'class': 'th' }, t); })) ]);
		cbi_update_table(table, log.slice().reverse().map(function(e) {
			return [ new Date(e.time * 1000).toLocaleString(), e.user, e.source, e.action ];
		}), E('em', _('No change logged')));
		return E('div', { 'class': 'cbi-section' }, [ E('h3', _('Operation log')), table ]);
	},

	renderUsb: function(usb) {
		if (!usb || !usb.device)
			return E('div', { 'class': 'cbi-section' }, [ E('h3', _('USB stick')),
				E('em', usb && usb.error ? usb.error : _('No USB stick')) ]);
		var table = E('table', { 'class': 'table' }, [
			E('tr', { 'class': 'tr table-titles' }, [ _('File'), _('Size'), '' ].map(function(t) {
				return E('th', { 'class': 'th' }, t); })) ]);
		cbi_update_table(table, (usb.files || []).map(function(f) {
			return [ f.name, '%1024mB'.format(f.size), E('div', {}, [
				E('button', { 'class': 'btn cbi-button-action', 'click': ui.createHandlerFn(this, act, callUsbRestore,
					[ f.name ], _('Restore the configuration from %s?').format(f.name)) }, _('Restore')), ' ',
				E('button', { 'class': 'btn cbi-button-negative', 'click': ui.createHandlerFn(this, act, callUsbUpgrade,
					[ f.name ], _('Flash %s and reboot?').format(f.name)) }, _('Upgrade')) ]) ];
		}), E('em', _('Empty stick')));
		return E('div', { 'class': 'cbi-section' }, [ E('h3', _('USB stick %s').format(usb.device)), table,
			E('button', { 'class': 'btn cbi-button-apply', 'click': ui.createHandlerFn(this, act, callUsbBackup, []) },
				_('Back up the configuration to the stick')) ]);
	},

	render: function(data) {
		var m = new form.Map('tacplus', _('Management accounts'),
			_('Logins to SSH and the web: local users below, TACACS+ servers, and the lockout after failed logins.'));
		var s = m.section(form.NamedSection, 'global', 'tacplus', _('Authentication (AAA)'));
		var o = s.option(form.ListValue, 'mode', _('Mode'));
		o.value('local', _('Local users only'));
		o.value('tacplus', _('TACACS+ servers only'));
		o.value('tacplus-local', _('TACACS+, local users when no server answers'));
		o = s.option(form.ListValue, 'authen_type', _('TACACS+ login type'));
		o.value('ascii', 'ASCII');
		o.value('pap', 'PAP');
		o = s.option(form.Value, 'timeout', _('Server timeout (s)'));
		o.datatype = 'range(1,60)';
		s.option(form.Flag, 'authorization', _('Session authorization by the server'));
		s.option(form.Flag, 'accounting', _('Session accounting (START/STOP)'));
		o = s.option(form.Value, 'login_retry', _('Failed logins before lockout'), _('0: never'));
		o.datatype = 'uinteger';
		o = s.option(form.Value, 'lockout', _('Lockout (s)'));
		o.datatype = 'uinteger';
		s = m.section(form.TableSection, 'server', _('TACACS+ servers'), _('Asked in order'));
		s.addremove = true;
		s.anonymous = true;
		o = s.option(form.Value, 'host', _('Host'));
		o.datatype = 'host';
		o = s.option(form.Value, 'port', _('Port'));
		o.datatype = 'port';
		o.placeholder = '49';
		o = s.option(form.Value, 'secret', _('Shared secret'));
		o.password = true;

		return m.render().then(L.bind(function(node) {
			return E([], [ node, this.renderUsers(data[0]), this.renderOplog(data[1]), this.renderUsb(data[2]) ]);
		}, this));
	}
});
