/* SPDX-License-Identifier: GPL-2.0-only */
/* TIER: CORE */
/* eth_gphy_fw.h -- the firmware file of an internal PHY's microcontroller: an 8-byte magic, a big-endian record
 * count, then big-endian u16 pairs (address or register, value). A malformed file gives no record at all: half a
 * program is worse than none.
 */
#ifndef _ETH_GPHY_FW_H
#define _ETH_GPHY_FW_H

#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/string.h>
#include <linux/types.h>

#define ETH_GPHY_FW_HDR	10

struct eth_gphy_fw {
	const struct firmware *file;
	const u8 *pairs;
	unsigned int n;		/* 0: nothing to write */
};

static inline u16 eth_gphy_fw_word(const struct eth_gphy_fw *f, unsigned int pair, unsigned int half)
{
	const u8 *b = f->pairs + 4 * pair + 2 * half;

	return (u16)((u16)b[0] << 8 | b[1]);
}

/* Logged when it fails; release with eth_gphy_fw_put either way. */
static inline int eth_gphy_fw_get(struct device *dev, const char *name, const char *magic, struct eth_gphy_fw *f)
{
	int ret = request_firmware(&f->file, name, dev);
	unsigned int n;

	f->pairs = NULL;
	f->n = 0;
	if (ret) {
		f->file = NULL;
		dev_err(dev, "gphy: %s not loaded (%d): the internal PHYs run without it\n", name, ret);
		return ret;
	}
	n = f->file->size < ETH_GPHY_FW_HDR || memcmp(f->file->data, magic, 8) ? 0 :
	    (unsigned int)f->file->data[8] << 8 | f->file->data[9];
	if (!n || f->file->size != ETH_GPHY_FW_HDR + 4u * n) {
		dev_err(dev, "gphy: %s malformed (%zu bytes, %u record(s)): refused whole\n", name, f->file->size, n);
		return -EINVAL;
	}
	f->pairs = f->file->data + ETH_GPHY_FW_HDR;
	f->n = n;
	return 0;
}

static inline void eth_gphy_fw_put(struct eth_gphy_fw *f)
{
	release_firmware(f->file);
	f->file = NULL;
}
#endif
