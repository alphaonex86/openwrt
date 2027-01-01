// SPDX-License-Identifier: GPL-2.0-or-later
/* TIER: CORE, not in the STRICT subset */
/* gpon_olt_upgrade.c -- see gpon_olt_upgrade.h. */
#include <linux/errno.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/kernel_read_file.h>
#include <linux/mutex.h>
#include <linux/printk.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include "gpon_olt_upgrade.h"
#include "gpon_omci_core.h"
#include "gpon_sn.h"

#define PROC_NAME	"gpon_olt_upgrade"
#define LINE_LEN	160	/* a serial and a file path */
#define HELD_MS		1000	/* while an image is held: is its engine done with it */

static DEFINE_MUTEX(lock);	/* the drivers and the image */
static struct gpon_olt_upgrade *drivers;
static void *image;

static bool image_in_use(void)
{
	struct gpon_olt_upgrade_onu onu;
	struct gpon_olt_upgrade *u;
	unsigned int slot;
	int got;

	for (u = drivers; u; u = u->next)
		for (slot = 0; (got = u->ops->onu(u->sh, slot, &onu)) >= 0; slot++)
			if (got && onu.dl.image && onu.dl.image == image)
				return true;
	return false;
}

static void image_put(void)
{
	if (!image || image_in_use())
		return;
	vfree(image);
	image = NULL;
}

static void image_work_fn(struct work_struct *w);
static DECLARE_DELAYED_WORK(image_work, image_work_fn);

static void image_work_fn(struct work_struct *w)
{
	(void)w;
	mutex_lock(&lock);
	image_put();
	if (image)
		schedule_delayed_work(&image_work, msecs_to_jiffies(HELD_MS));
	mutex_unlock(&lock);
}

static int upgrade(const u8 sn[8], const char *file)
{
	struct gpon_olt_upgrade *u;
	ssize_t len;
	int rc = -ENOENT;

	image_put();
	if (image)
		return -EBUSY;
	len = kernel_read_file_from_path(file, 0, &image, INT_MAX, NULL, READING_FIRMWARE);
	if (len < 0) {
		image = NULL;
		return (int)len;
	}
	for (u = drivers; u && rc == -ENOENT; u = u->next)
		rc = u->ops->start(u->sh, sn, image, (u32)len);
	if (rc)
		image_put();
	else
		schedule_delayed_work(&image_work, msecs_to_jiffies(HELD_MS));
	return rc;
}

static ssize_t upgrade_write(struct file *f, const char __user *ubuf, size_t len, loff_t *off)
{
	char line[LINE_LEN], *file;
	u8 sn[8];
	int rc;

	(void)f;
	(void)off;
	if (len >= sizeof(line))
		return -EINVAL;
	if (copy_from_user(line, ubuf, len))
		return -EFAULT;
	line[len] = 0;
	line[strcspn(line, "\n")] = 0;
	file = strchr(line, ' ');
	if (!file || file[1] != '/')
		return -EINVAL;
	*file++ = 0;
	if (gpon_sn_parse(line, sn))
		return -EINVAL;
	mutex_lock(&lock);
	rc = upgrade(sn, file);
	mutex_unlock(&lock);
	pr_info(PROC_NAME ": ONU %s from %s: %s (%d)\n", line, file, rc ? "refused" : "started", rc);
	return rc ? rc : (ssize_t)len;
}

static const char *step_name(u8 mt)
{
	static const char *const names[] = { "start", "section", "end", "activate", "commit" };

	if (mt == OMCI_MT_GET)
		return "read";
	return mt >= OMCI_MT_START_SW_DL && mt <= OMCI_MT_COMMIT_SW ? names[mt - OMCI_MT_START_SW_DL] : "-";
}

static int upgrade_show(struct seq_file *m, void *v)
{
	struct gpon_olt_upgrade_onu onu;
	struct gpon_olt_upgrade *u;
	char sn[GPON_SN_TEXT_SIZE];
	unsigned int slot;
	int got;

	(void)v;
	mutex_lock(&lock);
	for (u = drivers; u; u = u->next)
		for (slot = 0; (got = u->ops->onu(u->sh, slot, &onu)) >= 0; slot++) {
			if (!got)
				continue;
			gpon_sn_format(onu.sn, sn);
			seq_printf(m, "sn %s online %d state %s sent %u len %u step %s why %s result %u\n", sn, onu.online,
				   gpon_olt_fwdl_name(onu.dl.state), onu.dl.sent, onu.dl.len, step_name(onu.dl.fail.mt),
				   gpon_olt_why_name(onu.dl.fail.why), onu.dl.fail.got);
		}
	mutex_unlock(&lock);
	return 0;
}

static int upgrade_open(struct inode *inode, struct file *f)
{
	(void)inode;
	return single_open(f, upgrade_show, NULL);
}

static const struct proc_ops upgrade_proc_ops = {
	.proc_open = upgrade_open, .proc_read = seq_read, .proc_lseek = seq_lseek, .proc_release = single_release,
	.proc_write = upgrade_write,
};

int gpon_olt_upgrade_add(struct gpon_olt_upgrade *u, const struct gpon_olt_upgrade_ops *ops, void *sh)
{
	int rc = 0;

	mutex_lock(&lock);
	if (!drivers && !proc_create_data(PROC_NAME, 0600, NULL, &upgrade_proc_ops, NULL)) {
		pr_err(PROC_NAME ": /proc/" PROC_NAME " not created, no ONU can be upgraded\n");
		rc = -ENOMEM;
	} else {
		u->ops = ops;
		u->sh = sh;
		u->next = drivers;
		drivers = u;
	}
	mutex_unlock(&lock);
	return rc;
}

void gpon_olt_upgrade_del(struct gpon_olt_upgrade *u)
{
	struct gpon_olt_upgrade **at;
	bool last;

	mutex_lock(&lock);
	for (at = &drivers; *at && *at != u; at = &(*at)->next)
		;
	last = *at && !u->next && at == &drivers;
	if (*at)
		*at = u->next;
	image_put();	/* what this driver read is no longer in use */
	mutex_unlock(&lock);
	if (last)
		remove_proc_entry(PROC_NAME, NULL);
}
