/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_ADBD_NOOP_H
#define _LINUX_ADBD_NOOP_H

#include <linux/sched.h>
#include <linux/string.h>

/*
 * Development-only escape hatch: an initramfs-launched adbd keeps uid 0 even
 * though the Android user build asks minijail to drop to AID_SHELL.  The hook
 * is compiled only when CONFIG_ADBD_ROOT_NOOP is enabled and applies only to
 * the process named "adbd"; it must never be enabled in production kernels.
 */
#ifdef CONFIG_ADBD_ROOT_NOOP
static inline bool adbd_noop_priv_change(void)
{
	return !strcmp(current->comm, "adbd");
}
#else
static inline bool adbd_noop_priv_change(void)
{
	return false;
}
#endif

#endif /* _LINUX_ADBD_NOOP_H */