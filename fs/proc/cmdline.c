// SPDX-License-Identifier: GPL-2.0
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include "internal.h"

#define ANDROID_FORCE_NORMAL_BOOT " androidboot.force_normal_boot=1"

/*
 * An A/B bootloader that predates recovery-as-boot asks for a normal boot
 * with skip_initramfs: tell the Android first stage init so, unless the
 * command line states the boot mode itself.
 */
static bool cmdline_append_force_normal_boot(void)
{
	return IS_ENABLED(CONFIG_PROC_CMDLINE_APPEND_ANDROID_FORCE_NORMAL_BOOT) &&
	       strstr(saved_command_line, "skip_initramfs") &&
	       !strstr(saved_command_line, "androidboot.force_normal_boot=");
}

static int cmdline_proc_show(struct seq_file *m, void *v)
{
	seq_puts(m, saved_command_line);
	if (cmdline_append_force_normal_boot())
		seq_puts(m, ANDROID_FORCE_NORMAL_BOOT);
	seq_putc(m, '\n');
	return 0;
}

static int __init proc_cmdline_init(void)
{
	struct proc_dir_entry *pde;

	pde = proc_create_single("cmdline", 0, NULL, cmdline_proc_show);
	pde_make_permanent(pde);
	pde->size = saved_command_line_len + 1;
	/* Android reads no more than the size of the file */
	if (cmdline_append_force_normal_boot())
		pde->size += strlen(ANDROID_FORCE_NORMAL_BOOT);
	return 0;
}
fs_initcall(proc_cmdline_init);
