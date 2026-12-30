/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Vendor smcinvoke compatibility layer interface.
 *
 * The legacy /dev/smcinvoke ioctl ABI lives in smcinvoke_compat.c; generic
 * qcomtee code only knows these narrow lifecycle hooks and object helpers.
 */
#ifndef QCOMTEE_COMPAT_H
#define QCOMTEE_COMPAT_H

struct dma_buf;
struct qcomtee;
struct qcomtee_object;

extern struct qcomtee *qcomtee_global;

#ifdef CONFIG_QCOMTEE_SMCINVOKE_COMPAT
int qcomtee_smcinvoke_register(void);
void qcomtee_smcinvoke_unregister(void);
struct qcomtee_object *qcomtee_mem_object_from_dma_buf(struct dma_buf *dma_buf);
struct dma_buf *qcomtee_mem_object_dma_buf(struct qcomtee_object *object);
#else
static inline int qcomtee_smcinvoke_register(void)
{
	return 0;
}

static inline void qcomtee_smcinvoke_unregister(void)
{
}
#endif

#endif /* QCOMTEE_COMPAT_H */
