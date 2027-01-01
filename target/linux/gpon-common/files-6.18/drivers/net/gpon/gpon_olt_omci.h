/* SPDX-License-Identifier: GPL-2.0-or-later */
/* TIER: CORE */
/*
 * gpon_olt_omci.h -- the OLT role of G.988 OMCI: one engine per ONU that
 * resets, identifies, uploads and provisions the ONU's MIB for one bridged
 * service (plus an optional TR-069 server push), and checks every answer:
 * result codes, attributes read back after each Set, the MIB data sync
 * counter, and the service graph in a fresh upload of the ONU's own MIB.
 *
 * TIER: CORE.  It builds and parses with the ONU role's ME table
 * (omci_me_attr_size) and frame primitives (omci_finalize, omci_mic_ok);
 * no MMIO, lock, allocator, sleep or clock: time is an input.
 */
#ifndef GPON_OLT_OMCI_H
#define GPON_OLT_OMCI_H

#include <linux/types.h>

#include "gpon_common.h"
#include "gpon_olt_hgu.h"
#include "gpon_olt_ploam.h"	/* GPON_OLT_TCONTS */

#define GPON_OLT_OMCI_LEN	48
#define GPON_OLT_MIB_ATTRS	8192
#define GPON_OLT_MIB_POOL	65536
#define GPON_OLT_UPLOAD_MAX	2048
#define GPON_OLT_STEPS		224
#define GPON_OLT_UNIS		8
#define GPON_OLT_ALARMS		32
#define GPON_OLT_TABLE_MAX	256
#define GPON_OLT_PART_LEN	25
#define GPON_OLT_URL_LEN	(15 * GPON_OLT_PART_LEN)

enum gpon_olt_phase {
	GPON_OLT_PH_IDLE,
	GPON_OLT_PH_RESET,
	GPON_OLT_PH_IDENTITY,
	GPON_OLT_PH_UPLOAD,
	GPON_OLT_PH_ALARMS,
	GPON_OLT_PH_PROVISION,
	GPON_OLT_PH_VERIFY,
	GPON_OLT_PH_ACS,
	GPON_OLT_PH_ONLINE,
	GPON_OLT_PH_FAILED,
};

enum gpon_olt_why {
	GPON_OLT_WHY_NONE,
	GPON_OLT_WHY_TIMEOUT,		/* every retry went unanswered */
	GPON_OLT_WHY_RESULT,		/* result code other than 0 */
	GPON_OLT_WHY_ECHO,		/* the answer names another type/class/instance */
	GPON_OLT_WHY_READBACK,		/* a Get after a Set returned other bytes */
	GPON_OLT_WHY_MASK,		/* a Get answered another attribute mask */
	GPON_OLT_WHY_MDS,		/* MIB data sync is not the count of changes */
	GPON_OLT_WHY_SERIAL,		/* ONU-G serial is not the PLOAM serial */
	GPON_OLT_WHY_LOID,		/* ONU-G logical ONU ID / password refused */
	GPON_OLT_WHY_UPLOAD_SIZE,	/* MIB upload announced 0 or too many rows */
	GPON_OLT_WHY_MIB_FULL,		/* the OLT's copy of the MIB is full */
	GPON_OLT_WHY_NO_TCONT,		/* no free T-CONT in the upload */
	GPON_OLT_WHY_NO_UNI,		/* no PPTP Ethernet UNI and no VEIP */
	GPON_OLT_WHY_GRAPH,		/* the re-uploaded MIB lacks the service */
	GPON_OLT_WHY_TABLE,		/* a table read back lacks the row set */
	GPON_OLT_WHY_PLAN,		/* the provisioning plan could not be built */
	GPON_OLT_WHY_NO_TR069,		/* no TR-069 management server ME */
	GPON_OLT_WHY_NO_WIFI,		/* no WiFi ME for the band in the upload */
	GPON_OLT_WHY_NO_SPARE,		/* no software image is both inactive and uncommitted: none may be written */
};

enum gpon_olt_check {
	GPON_OLT_CHECK_NONE,		/* not asked */
	GPON_OLT_CHECK_PASS,
	GPON_OLT_CHECK_FAIL,
	GPON_OLT_CHECK_COULD_NOT_ASK,
};

struct gpon_olt_fail {
	u8 why;
	u8 mt;
	u8 attr;
	u16 class_id;
	u16 inst;
	u32 want;
	u32 got;
};

#define GPON_OLT_WIFI_BANDS	2	/* 2.4 GHz, 5 GHz */
#define GPON_OLT_WIFI_LEN	24	/* an SSID or a key, as the WiFi MEs hold it */

/* The main SSID of one band; an empty ssid leaves the band as the ONU has it. */
struct gpon_olt_wifi {
	char ssid[GPON_OLT_WIFI_LEN + 1];
	char key[GPON_OLT_WIFI_LEN + 1];	/* WPA2-PSK, write-only: never shown or logged */
	bool enabled;
};

#define GPON_OLT_GEMS		8	/* one ONU's GEM ports: the service GEM and 7 more */

/* A line profile's GEM port beyond the service GEM: it rides the T-CONT of @alloc_id and carries the frames of
 * C-VLAN @vlan (0: every VLAN, then the only VLAN group) whose p-bit n has bit n set in @pbits; the service GEM
 * carries the p-bits of its own VLAN no other GEM takes.  GEMs of one VLAN share one ANI bridge port, through an
 * 802.1p mapper (ME 130) when there are several. */
struct gpon_olt_gem {
	u16 gem_port;
	u16 alloc_id;
	u8 tcont;		/* the port's word: 0 the service T-CONT, 1..GPON_OLT_TCONTS - 1 another (sets alloc_id) */
	u16 vlan;
	u8 pbits;
	u32 us_pir;		/* bytes/s on its own ME 280; 0: none */
	u32 us_cir;		/* the same ME 280's committed rate (bytes/s, <= us_pir) and bursts (bytes) */
	u32 us_cbs;
	u32 us_pbs;
};

struct gpon_olt_profile {
	u8 sn[8];			/* zero: not checked */
	u16 alloc_id;
	u16 gem_port;
	u16 vlan;			/* 0: transparent, no VLAN filter */
	u8 pbit;
	u16 gem_payload;
	u32 us_pir;			/* bytes/s on an ME 280 named by ME 268 #5; 0: none */
	u32 us_cir;			/* that ME 280's committed rate (bytes/s, <= us_pir) and bursts (bytes) */
	u32 us_cbs;
	u32 us_pbs;
	bool uni_transparent;		/* the UNIs pass the subscriber's own tags: no tagging row (service profile) */
	u8 mac_limit;			/* ME 45 #9 MAC learning depth of the ONU's bridge, 0: no limit (service profile) */
	u8 uni_mac_limit;		/* ME 47 #13 the same per Ethernet UNI bridge port (service profile) */
	u8 ngem;			/* GEMs in gem[] (line profile) */
	struct gpon_olt_gem gem[GPON_OLT_GEMS - 1];
	char loid[25];
	char loid_password[13];
	bool check_loid;
	char acs_url[GPON_OLT_URL_LEN + 1];	/* empty: no TR-069 push */
	char acs_user[GPON_OLT_PART_LEN + 1];
	char acs_password[GPON_OLT_PART_LEN + 1];
	u16 acs_tag;			/* 0xffff: untagged */
	u32 timeout_ms;
	u8 retries;
	bool mic_lenient;		/* count a bad MIC instead of dropping */
	u32 audit_ms;			/* 0: no periodic MIB data sync audit */
	u32 optics_ms;			/* 0: the ONU's optical levels (ANI-G #10, #14) are read once */
	struct gpon_olt_wifi wifi[GPON_OLT_WIFI_BANDS];
};

/* An ONU software image download (G.988 A.2.24-28, I.3): one image to the ONU's ME 7 instance that is neither active
 * nor committed, activated, and committed once the ONU is back on it. */
#define GPON_OLT_FWDL_SECTION	31	/* image bytes per Download section (baseline) */
#define GPON_OLT_FWDL_WINDOW	16	/* sections per window: a PON node link queues 32 messages for all its ONUs */
#define GPON_OLT_FWDL_BUSY_MAX	120	/* "device busy" answers, and an End unanswered: asked again each timeout_ms */
#define GPON_OLT_FWDL_BOOT_MS	600000	/* activation to the ONU back on the new image */

enum gpon_olt_fwdl_state {
	GPON_OLT_FWDL_NONE, GPON_OLT_FWDL_DUE, GPON_OLT_FWDL_SENDING, GPON_OLT_FWDL_ACTIVATED, GPON_OLT_FWDL_DONE,
	GPON_OLT_FWDL_FAIL,
};

struct gpon_olt_fwdl {
	const u8 *image;	/* the shell's: not NULL while the engine reads it */
	u32 len;
	u32 sent;		/* bytes the ONU acknowledged */
	u32 crc;		/* CRC-32 (I.363.5) of those bytes, not yet complemented */
	u32 win_len;		/* bytes of the window in flight */
	u32 deadline;		/* Activate sent: back on the new image by then */
	u32 starts;		/* the engine's starts at the activation: a later one is the ONU's return */
	u16 inst;		/* the ME 7 instance written */
	u8 window;		/* sections per window, as the ONU accepted */
	u8 state;		/* enum gpon_olt_fwdl_state */
	u8 busy;
	u8 win_tries;
	struct gpon_olt_fail fail;
};

struct gpon_olt_omci_ops {
	int (*omci_tx)(void *sh, u8 onu_id, const u8 *pdu, unsigned int len);
	gpon_unsup_fn unsupported;
};

struct gpon_olt_attr {
	u16 class_id;
	u16 inst;
	u16 off;
	u8 attr;		/* 0x80 | n: the undecoded rest of a row from attr n */
	u8 len;
};

struct gpon_olt_alarm {
	u16 class_id;
	u16 inst;
	u8 bitmap[28];
};

struct gpon_olt_step {
	u8 mt;			/* 0: a local action, named by inst */
	u8 phase;
	u8 flags;
	u8 blen;
	u16 class_id;
	u16 inst;
	u8 body[32];		/* message contents, octets 8..39 */
	u8 size[16];		/* a Set's attribute sizes, attr n at n - 1 */
};

struct gpon_olt_omci {
	const struct gpon_olt_omci_ops *ops;
	void *sh;
	u8 onu_id;
	struct gpon_olt_profile prof;
	u8 phase;

	u8 req[GPON_OLT_OMCI_LEN];
	bool pending;
	u16 next_tci;
	u32 sent_ms;
	u8 tries;

	struct gpon_olt_step step[GPON_OLT_STEPS];
	u16 nsteps;
	u16 cur;
	u8 sub;
	u16 sub_i;
	u16 sub_n;
	u16 rb_left;
	u16 rb_chunk;
	u8 table[GPON_OLT_TABLE_MAX];
	u16 table_len;

	struct gpon_olt_attr mib[GPON_OLT_MIB_ATTRS];
	u16 nmib;
	u32 pool_used;
	u8 pool[GPON_OLT_MIB_POOL];

	u16 tcont[GPON_OLT_TCONTS];	/* T-CONT instance per distinct Alloc-ID, the service's first */
	u16 pq_us[GPON_OLT_TCONTS];	/* its upstream priority queue, 0: none found */
	u8 ntcont;
	u16 uni[GPON_OLT_UNIS];
	u8 nuni;
	bool has_veip;
	u16 veip;
	bool has_tr069;
	u16 tr069;
	u16 ani_port;

	u16 confirm_class;	/* the last upload value a Get was asked to confirm */
	u16 confirm_inst;
	u8 confirm_attr;
	u16 graph_seen;		/* this walk of the service graph: values the ONU contradicts, met so far */
	u16 graph_kept;		/* this provisioning: contradicted values a Get confirmed, kept in service */
	u8 mds;
	bool mib_synced;
	bool configured;
	bool online;
	u8 acs;			/* enum gpon_olt_check */
	u8 table_check;		/* enum gpon_olt_check */
	struct gpon_olt_fail fail;
	struct gpon_olt_fail acs_fail;
	struct gpon_olt_fail table_fail;
	u8 wifi;		/* enum gpon_olt_check */
	bool wifi_due;		/* the profile's WiFi is sent once the ONU is online */
	struct gpon_olt_fail wifi_fail;
	struct {
		struct gpon_olt_hgu_conf conf;
		u16 due;	/* items to send once the ONU is online and idle; every provisioning sends all again */
		u16 on_onu[3];	/* ME 248, 249, 65350: the WANs whose one the ONU accepted from us, the only ones we delete */
		u8 sending;	/* the item in flight + 1, 0: none */
		u8 check[GPON_OLT_HGU_ITEMS];	/* enum gpon_olt_check */
		struct gpon_olt_fail fail[GPON_OLT_HGU_ITEMS];
	} hgu;
	u8 reboot;		/* enum gpon_olt_check: the last OMCI Reboot asked */
	bool reboot_due;	/* asked, sent once the ONU is online and idle */
	struct gpon_olt_fwdl fwdl;

	struct gpon_olt_alarm alarm[GPON_OLT_ALARMS];
	u8 nalarm;
	u8 alarm_seq;
	bool alarm_resync;
	u32 audit_at;
	u32 optics_at;
	u32 optional_miss;	/* optional Gets the ONU did not answer */

	u32 tx;
	u32 rx;
	u32 retries;
	u32 stale;
	u32 bad_mic;
	u32 runt;
	u32 autonomous;
	u32 avc;
	u32 alarm_rx;
	u32 alarm_gap;
	u32 unknown;
	u32 upload_rows;
	u32 upload_opaque;
	u32 upload_suspect;
	u32 upload_disagree;
	u32 readback_diff;	/* values read back otherwise than provisioned, and refused optional steps */
	struct gpon_olt_fail readback_last;	/* the last of them: class, instance, attribute, want, got */
	u32 resyncs;
	u32 starts;
};

void gpon_olt_profile_default(struct gpon_olt_profile *p);
void gpon_olt_omci_init(struct gpon_olt_omci *o,
			const struct gpon_olt_omci_ops *ops, void *sh,
			u8 onu_id, const struct gpon_olt_profile *prof);
void gpon_olt_omci_start(struct gpon_olt_omci *o, u32 now_ms);
void gpon_olt_omci_stop(struct gpon_olt_omci *o);
void gpon_olt_omci_rx(struct gpon_olt_omci *o, const u8 *pdu,
		      unsigned int len, u32 now_ms);
void gpon_olt_omci_tick(struct gpon_olt_omci *o, u32 now_ms);
bool gpon_olt_omci_next_ms(const struct gpon_olt_omci *o, u32 *at);
const u8 *gpon_olt_mib_get(const struct gpon_olt_omci *o, u16 class_id,
			   u16 inst, u8 attr, u8 *len);

/* -> the ONU's first ANI-G instance in its uploaded MIB, -1 when it reported none. */
int gpon_olt_omci_anig(const struct gpon_olt_omci *o);

/* Downloads @image (@len bytes, kept by the shell while fwdl.image is set) to the online ONU's spare software image,
 * activates it and commits it once the ONU is back on it; fwdl tells how far. -> 0, -ENOTCONN (not online), -EBUSY (one
 * running), -EINVAL (empty). Which image is spare is read from the ONU first: none, and fwdl fails with "no-spare-image" */
int gpon_olt_omci_download(struct gpon_olt_omci *o, const u8 *image, u32 len);
/* A shell that gives a rebooted ONU a new engine hands it @from, before gpon_olt_omci_start(): the commit is still owed. */
void gpon_olt_omci_download_inherit(struct gpon_olt_omci *o, const struct gpon_olt_fwdl *from);
/* An activated ONU that never came back fails; a shell with no engine for it calls this. */
void gpon_olt_fwdl_expire(struct gpon_olt_fwdl *d, u32 now_ms);
const char *gpon_olt_fwdl_name(unsigned int state);

/* Set band @band's WiFi in the profile; an online ONU gets it at its next tick. */
void gpon_olt_omci_wifi(struct gpon_olt_omci *o, unsigned int band, const struct gpon_olt_wifi *w);
/* One setting of the routing ONU (gpon_olt_hgu_parse() reads @args); an online ONU gets it at its next idle tick,
 * nothing when it has it already -> the item or -EINVAL */
int gpon_olt_omci_hgu(struct gpon_olt_omci *o, char *args);
/* the settings a shell keeps for this ONU (NULL: none), sent by the next provisioning or gpon_olt_omci_hgu_ask() */
void gpon_olt_omci_hgu_load(struct gpon_olt_omci *o, const struct gpon_olt_hgu_conf *c);
void gpon_olt_omci_hgu_ask(struct gpon_olt_omci *o, unsigned int item, bool changed);
/* the item's line: "hgu <onu> <item> state <check|pending> why <why> me <class> result <code> <key>=<value>...", what the WAN
 * got " got_status=<ME 249 #3> got_ip= got_mask= got_gw=", "\n", never a password -> its length, 0: not set */
int gpon_olt_omci_hgu_show(const struct gpon_olt_omci *o, unsigned int onu, unsigned int item, char *buf, size_t size);
/* An OMCI Reboot (ONU-G, unconditional) to an online ONU; not online: false, nothing asked */
bool gpon_olt_omci_reboot(struct gpon_olt_omci *o);

/* -&gt; NULL when @p's GEMs make one service graph (distinct GEM ports, at most GPON_OLT_TCONTS Alloc-IDs, each VLAN
 * group's p-bits disjoint, a VLAN-0 group alone), else what is wrong */
const char *gpon_olt_gems_check(const struct gpon_olt_profile *p);

const char *gpon_olt_phase_name(unsigned int phase);
const char *gpon_olt_why_name(unsigned int why);
const char *gpon_olt_check_name(unsigned int check);

#endif /* GPON_OLT_OMCI_H */
