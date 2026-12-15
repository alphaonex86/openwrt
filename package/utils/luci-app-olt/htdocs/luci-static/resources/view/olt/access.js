'use strict';
'require view';
'require form';

/* The management ACL: per service, the hosts (IPv4 or IPv6, address or prefix) allowed; any other is refused. Saved to
   UCI olt and applied as firewall4 rules by /etc/init.d/olt-port (olt_acl.sh), as ubus olt acl_set does. */
var SERVICES = [
	[ 'ssh', _('SSH (TCP 22)') ],
	[ 'telnet', _('Telnet and the OLT CLI (TCP 23, 2333)') ],
	[ 'web', _('Web (TCP 80, 443)') ],
	[ 'snmp', _('SNMP (UDP 161, 2161)') ]
];

return view.extend({
	render: function() {
		var m = new form.Map('olt', _('Management access'),
			_('A service with no allowed host stays open to every host; with one, only the listed hosts reach it.'));

		SERVICES.forEach(function(svc) {
			var s = m.section(form.NamedSection, svc[0], 'mgmt_acl', svc[1]);
			s.addremove = true;
			var o = s.option(form.DynamicList, 'allow', _('Allowed hosts'), _('IPv4 or IPv6 address or prefix'));
			o.datatype = 'ipaddr';
		});

		return m.render();
	}
});
