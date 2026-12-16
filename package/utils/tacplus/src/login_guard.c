// SPDX-License-Identifier: GPL-2.0-only
/* TIER: CORE */
/* Login retry lockout for every management login (dropbear, rpcd, smartoltd): a user's login_retry consecutive
 * failures lock it for lockout seconds (stock: 4 and 60 s); a success clears its count. One file per user in
 * LOGIN_GUARD_DIR (tmpfs), times on CLOCK_BOOTTIME so every process of this boot agrees. */
#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <syslog.h>
#include <time.h>

#include "tacplus.h"

#define NAME_MAX_LEN 64

static long long boot_s(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_BOOTTIME, &ts);
	return ts.tv_sec;
}

static void read_limits(const char *conf, int *retry, int *lockout)
{
	char line[256], key[32];
	int v;
	FILE *f = fopen(conf, "r");

	*retry = 4;
	*lockout = 60;
	if (!f)
		return;
	while (fgets(line, sizeof(line), f))
		if (sscanf(line, "%31s %d", key, &v) == 2 && v >= 0) {
			if (!strcmp(key, "login_retry"))
				*retry = v;
			else if (!strcmp(key, "lockout"))
				*lockout = v;
		}
	fclose(f);
}

/* the user's state file, 0 when the name cannot name a file (such a name is not tracked) */
static int state_path(const char *user, char *path, size_t n)
{
	size_t i, len = strlen(user);

	if (!len || len > NAME_MAX_LEN || user[0] == '.')
		return 0;
	for (i = 0; i < len; i++)
		if (!isalnum((unsigned char)user[i]) && !strchr("._@-", user[i]))
			return 0;
	snprintf(path, n, "%s/%s", LOGIN_GUARD_DIR, user);
	return 1;
}

static void read_state(const char *path, int *fails, long long *until)
{
	FILE *f = fopen(path, "r");

	*fails = 0;
	*until = 0;
	if (!f)
		return;
	if (fscanf(f, "%d %lld", fails, until) != 2)
		*fails = 0, *until = 0;
	fclose(f);
}

static void write_state(const char *path, int fails, long long until)
{
	char tmp[256];
	FILE *f;

	if (mkdir(LOGIN_GUARD_DIR, 0700) && errno != EEXIST) {
		syslog(LOG_AUTH | LOG_ERR, "login guard: %s: %m", LOGIN_GUARD_DIR);
		return;
	}
	snprintf(tmp, sizeof(tmp), "%s.new", path);
	f = fopen(tmp, "w");
	if (!f || fprintf(f, "%d %lld\n", fails, until) < 0 || fclose(f) || rename(tmp, path))
		syslog(LOG_AUTH | LOG_ERR, "login guard: %s: %m", path);
}

int login_guard_locked(const char *conf, const char *user)
{
	char path[256];
	int fails, retry, lockout;
	long long until;

	read_limits(conf, &retry, &lockout);
	if (!retry || !state_path(user, path, sizeof(path)))
		return 0;
	read_state(path, &fails, &until);
	if (until <= boot_s())
		return 0;
	syslog(LOG_AUTH | LOG_WARNING, "login guard: '%s' locked for %lld s more", user, until - boot_s());
	return 1;
}

void login_guard_result(const char *conf, const char *user, int ok, const char *service, const char *remote)
{
	char path[256];
	int fails, retry, lockout;
	long long until;

	read_limits(conf, &retry, &lockout);
	if (!retry || !state_path(user, path, sizeof(path)))
		return;
	read_state(path, &fails, &until);
	if (ok) {
		if (fails)
			write_state(path, 0, 0);
		return;
	}
	if (until > boot_s())
		return;		/* already locked: the lock runs from its start */
	fails = until ? 1 : fails + 1;	/* a lock that ran out starts a new count */
	until = 0;
	if (fails >= retry) {
		until = boot_s() + lockout;
		syslog(LOG_AUTH | LOG_WARNING, "login guard: '%s' locked %d s after %d failed logins (%s from %s)", user,
		       lockout, fails, service, remote ? remote : "-");
	}
	write_state(path, fails, until);
}
