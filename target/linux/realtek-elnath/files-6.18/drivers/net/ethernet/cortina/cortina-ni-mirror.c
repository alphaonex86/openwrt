// SPDX-License-Identifier: GPL-2.0
/* TIER: FAMILY */
/* RTL8277C port mirroring (eth_port_ops mirror, a tc matchall + mirred): one session of the NE's mirror engine per
 * mirrored port and direction. It copies in the switch, so a flow the main hash forwards is mirrored too. */
#include <linux/bitfield.h>
#include <linux/rtnetlink.h>

#include "cortina-ni.h"

static u32 ca_mire_rule(unsigned int port, bool egress)
{
	return egress ? FIELD_PREP(CA_MIRE_MODE, CA_MIRE_BY_LDPID) | FIELD_PREP(CA_MIRE_LDPID, port) :
			FIELD_PREP(CA_MIRE_MODE, CA_MIRE_BY_LSPID) | FIELD_PREP(CA_MIRE_LSPID, port);
}

int cortina_ni_mirror(void *owner, unsigned int port, bool egress, unsigned int dest, bool on)
{
	struct cortina_ni *ni = owner;
	void __iomem *ne = ni->win[CA_NI_WIN_NI];
	u32 rule = ca_mire_rule(port, egress), want = on ? 0 : rule;
	unsigned int s;

	ASSERT_RTNL();	/* the tc path: rtnl serialises the sessions, their registers are the only state */
	for (s = 0; s < CA_MIRE_SESSIONS; s++)
		if (readl(ne + CA_MIRE_RULE(s)) == want)
			break;
	if (s == CA_MIRE_SESSIONS)
		return on ? -ENOSPC : -ENOENT;
	if (on)		/* where to first: the rule arms the session; the other fields keep their reset value, as stock */
		writel((readl(ne + CA_MIRE_ACT(s)) & ~CA_MIRE_TO_LDPID) | FIELD_PREP(CA_MIRE_TO_LDPID, dest),
		       ne + CA_MIRE_ACT(s));
	writel(on ? rule : 0, ne + CA_MIRE_RULE(s));
	return 0;
}
