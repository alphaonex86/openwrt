/* SPDX-License-Identifier: GPL-2.0-or-later */
/* TIER: CORE, not in the STRICT subset */
/*
 * gpon_olt_upgrade.h -- one ONU software image download at a time (gpon_olt_omci.c), asked and followed by serial in
 * /proc/gpon_olt_upgrade whatever the OLT's PON driver is. Write "<SN> <absolute file>": the file is read into RAM
 * before the write returns, the caller may delete it then. Read, one line per ONU:
 * "sn <SN> online <0|1> state <none|due|sending|activated|done|failed> sent <bytes> len <bytes> step <name> why <name>
 * result <n>".
 */
#ifndef GPON_OLT_UPGRADE_H
#define GPON_OLT_UPGRADE_H

#include "gpon_olt_omci.h"

struct gpon_olt_upgrade_onu {
	u8 sn[8];
	bool online;
	struct gpon_olt_fwdl dl;
};

/* What a PON driver answers, taking its own lock; process context. */
struct gpon_olt_upgrade_ops {
	/* gpon_olt_omci_download() on @sn's engine; -ENOENT: not one of this driver's ONUs */
	int (*start)(void *sh, const u8 sn[8], const u8 *image, u32 len);
	/* -> 1 with ONU slot @slot copied, 0 for an empty slot, -1 past the last */
	int (*onu)(void *sh, unsigned int slot, struct gpon_olt_upgrade_onu *onu);
};

struct gpon_olt_upgrade {
	const struct gpon_olt_upgrade_ops *ops;
	void *sh;
	struct gpon_olt_upgrade *next;
};

/* @u the driver's until gpon_olt_upgrade_del(). -> 0 or -errno: this driver's ONUs cannot be upgraded */
int gpon_olt_upgrade_add(struct gpon_olt_upgrade *u, const struct gpon_olt_upgrade_ops *ops, void *sh);
/* Once the driver's engines no longer run: an image they were reading is freed. */
void gpon_olt_upgrade_del(struct gpon_olt_upgrade *u);

#endif /* GPON_OLT_UPGRADE_H */
