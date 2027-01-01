/* SPDX-License-Identifier: GPL-2.0-or-later */
/* TIER: CORE */
/*
 * gpon_olt_port.h -- one PON port of an OLT, the glue every OLT PON MAC shares: activation (gpon_olt_pon), one
 * OMCI engine per ONU started and stopped with its link, zero-touch authorization, and which ONU a GEM port
 * belongs to.  A PON MAC (virtual or silicon) feeds it the upstream and carries its downstream through the ops;
 * slot k serves ONU-ID k + 1, its T-CONT alloc_base + ONU-ID and its data GEM port gem_base + ONU-ID.
 *
 * TIER: CORE.  No MMIO, lock, allocator, sleep or clock: the shell owns the engines' memory and the time.
 */
#ifndef GPON_OLT_PORT_H
#define GPON_OLT_PORT_H

#include <linux/types.h>

#include "gpon_olt_omci.h"
#include "gpon_olt_upgrade.h"
#include "gpon_olt_ploam.h"

#define GPON_OLT_GRANT_MS	100

struct gpon_olt_port_ops {
	void (*ds_ploam)(void *sh, const u8 msg[GPON_OLT_PLOAM_DS_LEN]);
	void (*sn_grant)(void *sh);
	void (*ranging_grant)(void *sh, u8 onu_id);
	/* optional: one BWmap grant to a ranged ONU the link still holds, each GPON_OLT_GRANT_MS */
	void (*grant)(void *sh, u8 onu_id);
	int (*ds_omci)(void *sh, u16 gem_port, const u8 *pdu, unsigned int len);
	/* optional: a link change or an OMCI phase change, for the shell's log */
	void (*event)(void *sh, u8 onu_id, const char *what, const char *detail);
	/* optional: the downstream laser on or off; NULL: this MAC cannot switch it */
	int (*laser)(void *sh, bool on);
	/* optional: G.984.3 downstream FEC on or off; NULL: this MAC cannot */
	int (*fec_ds)(void *sh, bool on);
	gpon_unsup_fn unsupported;
};

struct gpon_olt_port {
	const struct gpon_olt_port_ops *ops;
	void *sh;
	struct gpon_olt_pon pon;
	struct gpon_olt_omci *eng;	/* n_eng engines, slot k = ONU-ID k + 1 */
	unsigned int n_eng;
	char command[GPON_OLT_HGU_LINE];	/* the line gpon_olt_port_command() reads, off its stack */
	struct gpon_olt_profile tmpl;	/* the service every ONU gets; its alloc_id and gem_port are the bases */
	bool zero_touch;		/* authorize every serial heard (the operator's production flow) */
	u8 max_distance_km;		/* the equalisation target's distance */
	bool laser;
	bool fec_ds;
	bool optics_modelled;		/* the shell computes olt_rx from a model, it measures nothing */
	u8 phase_seen[GPON_OLT_PON_ONUS];
	u32 readback_seen[GPON_OLT_PON_ONUS];	/* each engine's readback_diff last reported */
	u32 grant_ms;
};

/* -> NULL, or the op or argument it refuses. */
const char *gpon_olt_port_init(struct gpon_olt_port *port, const struct gpon_olt_port_ops *ops, void *sh,
			       struct gpon_olt_omci *eng, unsigned int n_eng,
			       const struct gpon_olt_profile *tmpl, bool zero_touch);
/* -> the ONU-ID given to @sn, or a negative errno. */
int gpon_olt_port_authorize(struct gpon_olt_port *port, const u8 sn[8], const u8 *password);
void gpon_olt_port_us_ploam(struct gpon_olt_port *port, const u8 *m, unsigned int len, u32 now_ms);
void gpon_olt_port_ranging_burst(struct gpon_olt_port *port, u8 onu_id, u32 rtd, u32 now_ms);
/* the PON MAC measured @onu_id's upstream burst at @cdbm (0.01 dBm) */
void gpon_olt_port_olt_rx(struct gpon_olt_port *port, u8 onu_id, s16 cdbm);
void gpon_olt_port_us_omci(struct gpon_olt_port *port, u16 gem_port, const u8 *pdu, unsigned int len,
			   u32 now_ms);
void gpon_olt_port_tick(struct gpon_olt_port *port, u32 now_ms);
/* -> the slot whose data GEM port is @gem_port and whose ONU is in service, or -1. */
int gpon_olt_port_slot_of_gem(const struct gpon_olt_port *port, u16 gem_port);
bool gpon_olt_port_online(const struct gpon_olt_port *port, unsigned int slot);
/* One PON port setting (OLT-MANAGEMENT.md): max_distance_km 20|40|60, auth 0 (manual) | 1 (auto), laser 0|1,
 * fec_ds 0|1, vlan 0..4094 (the auto-add VLAN). -> 0, -EINVAL for a key or value it does not know, -EOPNOTSUPP for a control this MAC lacks. */
int gpon_olt_port_set(struct gpon_olt_port *port, const char *key, unsigned int value);
/* Authorizes @sn on @vlan (0: none) -> its ONU-ID, or -errno; an ONU already provisioned on another VLAN is
 * deactivated to be provisioned again. */
int gpon_olt_port_add(struct gpon_olt_port *port, const u8 sn[8], u16 vlan, u32 now_ms);
/* Withdraws @sn's authorization (deactivating it): it goes back to the autofind table. -> 0, -ENOENT */
int gpon_olt_port_delete(struct gpon_olt_port *port, const u8 sn[8], u32 now_ms);
/* One text line written to the PON MAC's table file: "set <key> <value>", "add <SN> <vlan>", "delete <SN>"
 * -> 0 or -errno. */
int gpon_olt_port_command(struct gpon_olt_port *port, const char *line, size_t len, u32 now_ms);
/* -> the length of the port's settings line "pon <key> <value>...\n" ("-": a control this MAC lacks), cut to @size. */
int gpon_olt_port_settings_show(const struct gpon_olt_port *port, char *buf, size_t size);
/* -> the length of @slot's line in an OLT PON MAC's ONU table (one format for every MAC, newline included),
 * 0 for a slot never heard; the line is cut to @size. Its fields: docs/reference/network/OLT-MANAGEMENT.md. */
#define GPON_OLT_SHOW_LEN	GPON_OLT_HGU_LINE
#define GPON_OLT_MBPS		125000u	/* bytes/s in one Mbit/s: a line profile's upstream limit */
#define GPON_OLT_US_MBPS_MAX	1244	/* G.984 upstream line rate */
#define GPON_OLT_BURST_MAX	999999	/* bytes: a committed or peak burst (ME 280 #3, #4) */
#define GPON_OLT_COMMAND_LEN	GPON_OLT_HGU_LINE	/* one written line */
int gpon_olt_port_show(const struct gpon_olt_port *port, unsigned int slot, u32 now_ms, char *buf, size_t size);

/* -> the length of @slot's Ethernet UNI lines "uni <onu> <inst> admin <a> oper <o> config <c>\n" (G.988 9.5.1 attributes
 * 5, 6, 7 from the OLT's MIB copy, kept current by the ONU's AVCs; -1: not reported), cut to @size. */
int gpon_olt_port_uni_show(const struct gpon_olt_port *port, unsigned int slot, char *buf, size_t size);
/* "wifi <onu> <band> enabled <0|1> state <check|pending> why <why> ssid <ssid>" per band the OLT manages; never the key */
int gpon_olt_port_wifi_show(const struct gpon_olt_port *port, unsigned int slot, char *buf, size_t size);
/* the ONU's @k-th setting of gpon_olt_omci_hgu_show(), empty when it is not set; @k < GPON_OLT_HGU_ITEMS */
int gpon_olt_port_hgu_show(const struct gpon_olt_port *port, unsigned int slot, unsigned int k, char *buf, size_t size);
/* every line above of @slot, one per call from *@next = 0, what every ONU table prints -> its length, 0: no more */
int gpon_olt_port_lines(const struct gpon_olt_port *port, unsigned int slot, unsigned int *next, u32 now_ms, char *buf,
			size_t size);
/* "gem <onu> <gem> alloc <alloc> tcont <t> vlan <v> pbits <hex> us_mbps <m> us_cir_mbps <c> us_cbs <b> us_pbs <b>" per GEM
 * port beyond the service's */
int gpon_olt_port_gem_show(const struct gpon_olt_port *port, unsigned int slot, char *buf, size_t size);

/* -> the GEM port @slot's downstream Ethernet frame @eth (@len bytes) goes on: the GEM of its 802.1Q VID and PCP, else
 * the service's */
u16 gpon_olt_port_ds_gem(const struct gpon_olt_port *port, unsigned int slot, const u8 *eth, unsigned int len);

/* gpon_olt_upgrade_ops on one port: a software image to @sn's ONU, and @slot's ONU for its state (-1 past the last) */
int gpon_olt_port_download(struct gpon_olt_port *port, const u8 sn[8], const u8 *image, u32 len);
int gpon_olt_port_download_onu(const struct gpon_olt_port *port, unsigned int slot, struct gpon_olt_upgrade_onu *onu);

static inline u16 gpon_olt_port_gem(const struct gpon_olt_port *port, unsigned int slot)
{
	return (u16)(port->tmpl.gem_port + gpon_olt_onu_id(slot));
}

#endif /* GPON_OLT_PORT_H */
