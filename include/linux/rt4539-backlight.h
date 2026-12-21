/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_RT4539_BACKLIGHT_H
#define _LINUX_RT4539_BACKLIGHT_H

#if IS_ENABLED(CONFIG_BACKLIGHT_RT4539)
void rt4539_reinit(void);
#else
static inline void rt4539_reinit(void)
{
}
#endif

#endif /* _LINUX_RT4539_BACKLIGHT_H */
