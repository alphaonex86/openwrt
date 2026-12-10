// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: FAMILY -- the front-panel PON/LOS lamps: the board's DT map, forced from the GPON state, and /sys/class/leds. */

#include "luna_gpon_priv.h"

/* Front-panel PON/LOS LEDs. */
static bool gpon_leds = true;
module_param(gpon_leds, bool, 0644);
MODULE_PARM_DESC(gpon_leds, "drive the front-panel PON/LOS LEDs from GPON state (default on)");

static u32 gpon_led_pon_val = ~0u;	/* last value written (forces first update) */
static u32 gpon_led_los_val = ~0u;

/* The panel map is the BOARD's, from its DT gpon node: realtek,pon-led,
 * realtek,los-led and realtek,port-leds = <index type>... (hardware link/
 * activity). A board that declares nothing gets no lamp driven: the X111W's
 * indices on another board drove pins the panel does not use (V2801RGW,
 * 2026-10-07). What the lamps SAY is the same on every ONU (below). */
static u32 led_pon_idx = LED_IDX_NONE;
static u32 led_los_idx = LED_IDX_NONE;
static u32 led_ports[8];
static int led_nports;

void __init luna_led_map_from_dt(void)
{
	struct device_node *np = of_find_node_by_path("/gpon");
	int n;

	if (!np)
		return;
	of_property_read_u32(np, "realtek,pon-led", &led_pon_idx);
	of_property_read_u32(np, "realtek,los-led", &led_los_idx);
	n = of_property_count_u32_elems(np, "realtek,port-leds");
	if (n > 0 && n % 2 == 0 && n <= (int)ARRAY_SIZE(led_ports) &&
	    !of_property_read_u32_array(np, "realtek,port-leds", led_ports, n))
		led_nports = n / 2;
	else if (n > 0)
		pr_err("luna-gpon: realtek,port-leds holds %d cells, not <index type> pairs (max %zu) -- no port LED driven\n",
		       n, ARRAY_SIZE(led_ports) / 2);
	of_node_put(np);
}

static bool gpon_led_valid(unsigned int idx)
{
	return swc->led && idx < swc->led->indices;
}

static u32 gpon_led_force_reg(unsigned int idx)
{
	return swc->led->force_value + idx / 16 * 4;
}

/* Drive one LED index's 2-bit parallel force value (0=off 1=on 2=blink). */
static void gpon_led_force(unsigned int idx, u32 val)
{
	if (!gpon_led_valid(idx))
		return;
	sw_field(gpon_led_force_reg(idx), idx % 16 * 2 + 1, idx % 16 * 2, val);
}

static u32 gpon_led_force_get(unsigned int idx)
{
	return (sw_rd(gpon_led_force_reg(idx)) >> (idx % 16 * 2)) & 3;
}

/* Parallel output and pad output for one index. */
static void gpon_led_enable(unsigned int idx)
{
	sw_field(swc->led->para_en, idx + 1, idx + 1, 1);
	sw_field(swc->led->pad_en, idx, idx, 1);
}

/* Claim one index as a CPU-forced PON-typed lamp, the word stock writes. */
static void gpon_led_claim(unsigned int idx)
{
	sw_wr(LED_DATA_CFG(idx), swc->led->pon_type << 16 | BIT(swc->led->cpu_force_bit));
	gpon_led_enable(idx);
}

/* Configure one LED index as a hardware-auto port-link/activity LED: the switch
 * lights it directly from the port's link state + traffic, no CPU involvement,
 * so plug/unplug is reflected with zero software. CPU_FORCE_MOD stays 0. */
static void gpon_led_port(unsigned int idx, u32 type)
{
	sw_wr(LED_DATA_CFG(idx), (type << 16) | swc->led->link_act);
	gpon_led_enable(idx);
}

/* One panel language on every ONU, so a field technician reads any unit alike
 * (operator, 2026-10-07): PON green solid at O5 and blinking in every other
 * state, no fibre included -- stock's own table turns it off at O1; LOS red
 * blinking while the downstream light is lost. Both blink at one rate: the
 * 9603CVD has a single force-blink period. */
void gpon_led_pon_set(u8 st)
{
	u32 v = st == 5 ? LED_FORCE_ON : LED_FORCE_BLINK;

	if (!gpon_leds || v == gpon_led_pon_val)
		return;
	gpon_led_force(led_pon_idx, v);
	gpon_led_pon_val = v;
}

void gpon_led_los_set(bool los)
{
	u32 v = los ? LED_FORCE_BLINK : LED_FORCE_OFF;

	if (!gpon_leds || v == gpon_led_los_val)
		return;
	gpon_led_force(led_los_idx, v);
	gpon_led_los_val = v;
}

/* ---- the STANDARD interface: /sys/class/leds ----------------------------
 *
 * The panel was already driven (gpon_led_force/_claim/_port above) and the
 * lamps were reachable from NOWHERE outside this file, so every led_* suite
 * case blocked on "this image exposes no front-panel LED instrument" -- true
 * about /sys/class/leds and misleading about the port. This registers the two
 * lamps the CPU actually FORCES, so their brightness is the truth and not a
 * guess; the driver keeps driving them from GPON state and a userspace write
 * is an override the next state change takes back.
 *
 * ⚠ THE LINK LAMPS (FE/GE) ARE DELIBERATELY NOT REGISTERED. They are
 * hardware-auto: the switch lights them from its own port link+activity and
 * CPU_FORCE_MOD stays 0, so their force field reads 0 while the lamp is LIT.
 * Publishing that as brightness=0 would be a counter that reads healthy while
 * describing something else -- the exact defect this tree keeps paying for.
 * Reporting them honestly means reading the PORT's link state, which lives in
 * the Ethernet driver; that is owed work, not a thing to fake here. */
struct luna_panel_led {
	struct led_classdev cdev;
	unsigned int idx;
	bool registered;
};

static struct luna_panel_led luna_panel_leds[] = {
	{ .cdev = { .name = "green:pon", .max_brightness = 1 } },
	{ .cdev = { .name = "red:los",   .max_brightness = 1 } },
};

static void luna_panel_led_set(struct led_classdev *c, enum led_brightness b)
{
	struct luna_panel_led *l = container_of(c, struct luna_panel_led, cdev);

	gpon_led_force(l->idx, b ? LED_FORCE_ON : LED_FORCE_OFF);
}

static enum led_brightness luna_panel_led_get(struct led_classdev *c)
{
	struct luna_panel_led *l = container_of(c, struct luna_panel_led, cdev);
	/* ⚠ SWCORE, not the PON IP. The first cut read this with pi_packed_get(),
	 * whose pi_rd() addresses a DIFFERENT BLOCK -- it would have returned a
	 * confident brightness for a register that is not this lamp's. */
	return gpon_led_force_get(l->idx) == LED_FORCE_OFF ? LED_OFF : LED_FULL;
}

static void gpon_led_sysfs_init(void)
{
	unsigned int i;
	int rc;

	luna_panel_leds[0].idx = led_pon_idx;
	luna_panel_leds[1].idx = led_los_idx;
	for (i = 0; i < ARRAY_SIZE(luna_panel_leds); i++) {
		if (!gpon_led_valid(luna_panel_leds[i].idx))
			continue;
		luna_panel_leds[i].cdev.brightness_set = luna_panel_led_set;
		luna_panel_leds[i].cdev.brightness_get = luna_panel_led_get;
		rc = led_classdev_register(NULL, &luna_panel_leds[i].cdev);
		if (rc) {
			pr_warn("luna-gpon: LED %s not exposed at /sys/class/leds (%d)\n",
				luna_panel_leds[i].cdev.name, rc);
			continue;
		}
		luna_panel_leds[i].registered = true;
	}
}

void gpon_led_sysfs_exit(void)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(luna_panel_leds); i++) {
		if (luna_panel_leds[i].registered) {
			led_classdev_unregister(&luna_panel_leds[i].cdev);
			luna_panel_leds[i].registered = false;
		}
	}
}

/* Put the controller in parallel mode and claim the board's indices. Only the
 * indices the board declares are touched, so any other panel LED keeps its
 * power-on configuration. Every board has at least PON and LOS: a die with no
 * table or a board with no map is an error, never a quiet panel. */
void gpon_led_init(void)
{
	const struct luna_led_regs *r = swc->led;
	int i;

	if (!gpon_leds)
		return;
	if (!r) {
		pr_err("luna-gpon: panel LEDs not driven (%s: no LED-controller table for this die)\n",
		       swc->chip);
		return;
	}
	if (!gpon_led_valid(led_pon_idx) || !gpon_led_valid(led_los_idx)) {
		pr_err("luna-gpon: panel LEDs not driven (%s: the DT gpon node declares no valid PON/LOS lamp)\n",
		       swc->chip);
		return;
	}
	sw_wr(r->para_en, sw_rd(r->para_en) & ~r->seri_para);
	sw_wr(r->pad_en, sw_rd(r->pad_en) & ~r->seri_pad);
	sw_field(LED_MODE_SEL, 0, 0, 0);			/* parallel output   */
	sw_field(r->blink_rate, r->blink_lsb + 2, r->blink_lsb, LED_BLINK_512MS);
	gpon_led_claim(led_pon_idx);
	gpon_led_claim(led_los_idx);
	gpon_led_force(led_pon_idx, LED_FORCE_BLINK);	/* not yet O5 */
	gpon_led_force(led_los_idx, LED_FORCE_OFF);
	gpon_led_pon_val = LED_FORCE_BLINK;
	gpon_led_los_val = LED_FORCE_OFF;

	/* Ethernet port-link LEDs, hardware-auto: the switch lights each from its
	 * OWN port's link + activity, no CPU. */
	for (i = 0; i < led_nports; i++)
		if (gpon_led_valid(led_ports[2 * i]))
			gpon_led_port(led_ports[2 * i], led_ports[2 * i + 1]);

	pr_info("luna-gpon: panel LEDs init (%s: PON idx%u / LOS idx%u force-mode; %d port LED(s) link-auto)\n",
		swc->chip, led_pon_idx, led_los_idx, led_nports);

	/* Only now: the class devices describe lamps this function just claimed,
	 * so a die that returned early above exposes NOTHING rather than a node
	 * whose brightness nobody drives. */
	gpon_led_sysfs_init();
}
