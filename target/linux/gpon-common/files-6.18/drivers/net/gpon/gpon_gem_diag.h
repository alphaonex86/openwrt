/* SPDX-License-Identifier: GPL-2.0-or-later */
/* TIER: CORE, strict host-buildable subset. */
#ifndef GPON_GEM_DIAG_H
#define GPON_GEM_DIAG_H

#include <linux/types.h>
#include "gpon_data_plan.h"

/* Render ONE line describing the data path right now. */
int gpon_gem_diag_line(const struct gpon_data_armed *armed,
		       const struct gpon_data_want *want,
		       char *out, size_t sz);

/* The multicast flow's downstream facts; a negative cam or filter_hits is a failed read's rc. */
struct gpon_gem_mc_diag {
	u8 flow;
	int cam;		/* BIT(16) hit | gem[11:0] */
	u32 tcfg, mc_cfg;
	int filter_hits;
	u32 filter_depth;
	u64 rx_total;		/* summed over every clear-on-read read */
};

int gpon_gem_diag_mc_line(const struct gpon_gem_mc_diag *d, char *out, size_t sz);

/* -> how many of a CAM's depth entries read() finds HIT, or read()'s first error. */
int gpon_gem_diag_cam_hits(int (*read)(u32 idx, bool *hit), u32 depth);

#endif /* GPON_GEM_DIAG_H */
