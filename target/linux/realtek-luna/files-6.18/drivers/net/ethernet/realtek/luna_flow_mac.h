/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: FAMILY */
#ifndef _LUNA_FLOW_MAC_H
#define _LUNA_FLOW_MAC_H

#include <linux/string.h>
#include "luna_l2_access.h"
#include "luna_l34_acc.h"
#include "eth_arp_rows.h"

#define LUNA_FLOW_MAC_COUNT 256
#define LUNA_FLOW_TABLE_MAC 10

struct luna_flow_mac_layout {
	const struct luna_l2_layout *l2;
	struct eth_l2_row row;
};

static const struct luna_flow_mac_layout luna_flow_mac_rtl9603cvd = {
	.l2 = &luna_l2_rtl9603cvd,
	.row = { .port = 66, .port_w = 3, .valid = 78, .arp = 74, .statik = 61, .age = 69, .age_w = 3 },
};

struct luna_flow_mac_entry {
	u32 key[3];
	u16 users, l2_index;
	bool ready, pinned, original_pin;
};

struct luna_flow_mac_table {
	void __iomem *sw;
	const struct luna_l34_acc *acc;
	const struct luna_flow_mac_layout *layout;
	struct luna_flow_mac_entry entry[LUNA_FLOW_MAC_COUNT];
};

struct luna_flow_mac_ref {
	u8 index;
	bool owned;
};

static inline void luna_flow_l2_key(u32 *w, const u8 *mac)
{
	w[0] = ((u32)mac[2] << 24) | ((u32)mac[3] << 16) | ((u32)mac[4] << 8) | mac[5];
	w[1] = ((u32)mac[0] << 8) | mac[1];
	w[2] = 0;
}

static inline bool luna_flow_mac_same_key(const u32 *a, const u32 *b)
{
	if (a[0] != b[0] || ((a[1] ^ b[1]) & 0x5000ffff))
		return false;
	if (a[1] & (1u << 30))
		return !((a[1] ^ b[1]) & 0x0fff0000);
	return !((a[1] ^ b[1]) & (1u << 31)) && !((a[2] ^ b[2]) & 1);
}

static inline int luna_flow_mac_put(struct luna_flow_mac_table *t,
				    struct luna_flow_mac_ref *ref)
{
	struct luna_flow_mac_entry *m;
	u32 words[3], zero = 0;
	int ret;

	if (!t || !ref || !t->layout)
		return -EINVAL;
	if (!ref->owned)
		return 0;
	m = &t->entry[ref->index];
	if (!m->users)
		return -EINVAL;
	if (m->users > 1) {
		m->users--;
		ref->owned = false;
		return 0;
	}
	m->ready = false;
	ret = luna_l34_tbl_op(t->sw, t->acc, LUNA_FLOW_TABLE_MAC,
			      ref->index, &zero, 1, true);
	if (ret)
		return ret;
	if (m->pinned && !m->original_pin) {
		memcpy(words, m->key, sizeof(words));
		ret = luna_l2_access(t->sw, t->layout->l2, m->l2_index,
				     words, true, false);
		if (ret < 0 && ret != -ENOENT)
			return ret;
		if (ret >= 0 && luna_flow_mac_same_key(words, m->key) &&
		    eth_row_get(words, t->layout->row.valid, 1)) {
			eth_row_set(words, t->layout->row.arp, 1, 0);
			ret = luna_l2_access(t->sw, t->layout->l2, m->l2_index,
					     words, false, true);
			if (ret < 0)
				return ret;
		}
	}
	memset(m, 0, sizeof(*m));
	ref->owned = false;
	return 0;
}

/* @static_ports: a row there only when static, the form luna_flow_l2_take gives a host behind the CPU port */
static inline int luna_flow_mac_get(struct luna_flow_mac_table *t,
				    struct luna_flow_mac_ref *ref,
				    const u8 *mac, u32 allowed_ports, u32 static_ports)
{
	struct luna_flow_mac_entry *m;
	u32 words[3] = { 0 }, index;
	int ret, free_slot = -1;
	unsigned int i;

	if (!t || !ref || !mac || !t->layout)
		return -EINVAL;
	if (ref->owned)
		return -EALREADY;
	luna_flow_l2_key(words, mac);
	ret = luna_l2_access(t->sw, t->layout->l2, 0, words, true, false);
	if (ret < 0)
		return ret;
	index = ret;
	if (!eth_row_get(words, t->layout->row.valid, 1))
		return -ENOENT;
	if (!eth_l2_row_target(&t->layout->row, words, allowed_ports, static_ports))
		return -EOPNOTSUPP;
	for (i = 0; i < LUNA_FLOW_MAC_COUNT; i++) {
		m = &t->entry[i];
		if (!m->users) {
			if (free_slot < 0)
				free_slot = i;
			continue;
		}
		if (!luna_flow_mac_same_key(words, m->key))
			continue;
		if (!m->ready || m->l2_index != index ||
		    !eth_row_get(words, t->layout->row.arp, 1))
			return -EAGAIN;
		if (m->users == 0xffff)
			return -ENOSPC;
		m->users++;
		ref->index = i;
		ref->owned = true;
		return 0;
	}
	if (free_slot < 0)
		return -ENOSPC;
	m = &t->entry[free_slot];
	memcpy(m->key, words, sizeof(words));
	m->users = 1;
	m->l2_index = index;
	ref->index = free_slot;
	ref->owned = true;
	m->original_pin = eth_row_get(words, t->layout->row.arp, 1);
	m->pinned = true;
	if (!m->original_pin) {
		eth_row_set(words, t->layout->row.arp, 1, 1);
		ret = luna_l2_access(t->sw, t->layout->l2, index, words, false, true);
		if (ret < 0)
			return ret;
		m->l2_index = ret;
	}
	index = m->l2_index;
	ret = luna_l34_tbl_op(t->sw, t->acc, LUNA_FLOW_TABLE_MAC,
			      ref->index, &index, 1, true);
	if (!ret)
		m->ready = true;
	return ret;
}

/* The eth_l2_own_hw hooks (eth_arp_rows.h) on the L2 table, ctx = the table: the row of a host behind the CPU port. */
static inline int luna_flow_l2_read(void *ctx, const u8 *mac, u32 *w)
{
	struct luna_flow_mac_table *t = ctx;
	int ret;

	luna_flow_l2_key(w, mac);
	ret = luna_l2_access(t->sw, t->layout->l2, 0, w, true, false);
	if (ret == -ENOENT)
		return 0;
	return ret < 0 ? ret : (int)eth_row_get(w, t->layout->row.valid, 1);
}

/* The row as found (an ARP pin kept), made static on @port -> its index. */
static inline int luna_flow_l2_take(void *ctx, const u8 *mac, u8 port)
{
	struct luna_flow_mac_table *t = ctx;
	u32 w[3];
	int ret;

	if (port >> t->layout->row.port_w)
		return -EINVAL;
	ret = luna_flow_l2_read(t, mac, w);
	if (ret < 0)
		return ret;
	if (!ret)
		luna_flow_l2_key(w, mac);
	eth_l2_row_pin(&t->layout->row, w, port);
	return luna_l2_access(t->sw, t->layout->l2, 0, w, false, true);
}

/* @w NULL: delete (the key alone, not valid). */
static inline int luna_flow_l2_put(void *ctx, const u8 *mac, const u32 *w)
{
	struct luna_flow_mac_table *t = ctx;
	u32 d[3];
	int ret;

	if (w)
		memcpy(d, w, sizeof(d));
	else
		luna_flow_l2_key(d, mac);
	ret = luna_l2_access(t->sw, t->layout->l2, 0, d, false, true);
	return ret < 0 && ret != -ENOENT ? ret : 0;
}

static inline bool luna_flow_l2_ours(void *ctx, const u32 *w)
{
	struct luna_flow_mac_table *t = ctx;

	return eth_l2_row_ours(&t->layout->row, w);
}

/* -> true: a flow's MAC entry still names @mac (it holds the row's ARP pin). */
static inline bool luna_flow_mac_named(const struct luna_flow_mac_table *t, const u8 *mac)
{
	u32 key[3];
	unsigned int i;

	luna_flow_l2_key(key, mac);
	for (i = 0; i < LUNA_FLOW_MAC_COUNT; i++)
		if (t->entry[i].users && t->entry[i].key[0] == key[0] && (t->entry[i].key[1] & 0xffff) == key[1])
			return true;
	return false;
}

#endif
