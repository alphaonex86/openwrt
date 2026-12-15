/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* TACACS+ client (RFC 8907): authenticates a login for dropbear and rpcd. */
#ifndef TACPLUS_H
#define TACPLUS_H

#define TACPLUS_CONF "/var/etc/tacplus.conf"

enum tacplus_verdict {
	TACPLUS_PASS,	/* a server accepted the login */
	TACPLUS_FAIL,	/* a server refused it, or no server answered in mode tacplus */
	TACPLUS_LOCAL,	/* TACACS+ is off, or no server answered in mode tacplus-local: check the local password */
};

/* Asks the servers of @conf (TACPLUS_CONF, written by /etc/init.d/tacplus) in order; @port names the service
 * ("ssh", "http"), @remote the client's address (may be NULL). */
enum tacplus_verdict tacplus_login(const char *conf, const char *user, const char *password, const char *port,
				   const char *remote);

#endif
