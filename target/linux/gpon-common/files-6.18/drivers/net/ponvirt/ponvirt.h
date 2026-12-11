/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* ponvirt.h -- what a board's own Ethernet shell hands the virtual PON MAC of its VM (ponvirt.c). */
#ifndef PONVIRT_H
#define PONVIRT_H

#include <linux/types.h>

/* The reader of one UNI switch port's link (up, Mbit/s, full duplex) for ME 11 #6/#7; NULL @get withdraws it. */
#if IS_ENABLED(CONFIG_PON_VIRT)
void ponvirt_uni_link_source(void *cookie, int (*get)(void *, unsigned int, bool *, unsigned int *, bool *));
#else
static inline void ponvirt_uni_link_source(void *cookie,
					   int (*get)(void *, unsigned int, bool *, unsigned int *, bool *)) { }
#endif

#endif /* PONVIRT_H */
