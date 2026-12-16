/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* The management login AAA of dropbear, rpcd and smartoltd: TACACS+ (RFC 8907) authentication, authorization and
 * accounting, and the login retry lockout. */
#ifndef TACPLUS_H
#define TACPLUS_H

#define TACPLUS_CONF "/var/etc/tacplus.conf"
#ifndef LOGIN_GUARD_DIR
#define LOGIN_GUARD_DIR "/var/run/login_guard"	/* tmpfs: a reboot clears every lock */
#endif

enum tacplus_verdict {
	TACPLUS_PASS,	/* a server accepted the login */
	TACPLUS_FAIL,	/* a server refused it, no server answered in mode tacplus, or the user is locked out */
	TACPLUS_LOCAL,	/* TACACS+ is off, or no server answered in mode tacplus-local: check the local password */
};

/* Asks the servers of @conf (TACPLUS_CONF, written by /etc/init.d/tacplus) in order; @port names the service
 * ("ssh", "http", "telnet"), @remote the client's address (may be NULL). */
enum tacplus_verdict tacplus_login(const char *conf, const char *user, const char *password, const char *port,
				   const char *remote);

/* Authorization of the session of a user TACACS+ authenticated: TACPLUS_LOCAL when authorization is off. */
enum tacplus_verdict tacplus_authorize(const char *conf, const char *user, const char *port, const char *remote);

/* The accounting START (@stop 0) or STOP record of a session, the same @task_id for both; 0 when a server took it
 * or accounting is off, -1 when none did. */
int tacplus_account(const char *conf, const char *user, const char *port, const char *remote, int stop,
		    unsigned task_id, long elapsed_s);

/* 1 while @user is locked out; every login front end reports its final outcome to login_guard_result. */
int login_guard_locked(const char *conf, const char *user);
void login_guard_result(const char *conf, const char *user, int ok, const char *service, const char *remote);

#endif
