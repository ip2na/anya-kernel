/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_UNAME_SPOOF_H
#define _LINUX_UNAME_SPOOF_H

#include <linux/types.h>

#ifdef CONFIG_UNAME_SPOOF
/*
 * Kalau proses pemanggil (atau parent sampai 3 level) termasuk target,
 * timpa release/version di buffer userspace. Return 0 atau -EFAULT.
 */
int uname_spoof_apply(char __user *release, char __user *version);
#else
static inline int uname_spoof_apply(char __user *release, char __user *version)
{
	return 0;
}
#endif

#endif /* _LINUX_UNAME_SPOOF_H */
