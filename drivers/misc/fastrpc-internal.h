/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Internal FastRPC core interfaces shared between fastrpc-core.c and
 * fastrpc-ylp.c.  Both objects are linked into the single fastrpc module.
 */
#ifndef _FASTRPC_INTERNAL_H
#define _FASTRPC_INTERNAL_H

#include <linux/compiler.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/stddef.h>
#include <linux/types.h>

struct device;
struct fastrpc_user;
struct dma_buf;
struct dma_buf_attachment;
struct sg_table;

struct fastrpc_map {
	struct list_head node;
	struct fastrpc_user *fl;
	int fd;
	struct dma_buf *buf;
	struct sg_table *table;
	struct dma_buf_attachment *attach;
	dma_addr_t dma_addr;
	u64 size;
	void *va;
	u64 len;
	u64 raddr;
	u32 attr;
	u32 flags;
	struct kref refcount;
};

int fastrpc_invoke(struct fastrpc_user *fl, char __user *argp);
int fastrpc_map_create(struct fastrpc_user *fl, int fd, u64 len, u32 attr,
		       struct fastrpc_map **ppmap, bool take_ref, int mflags);
void fastrpc_map_put(struct fastrpc_map *map);
int fastrpc_req_map_dsp(struct fastrpc_user *fl, u64 phys, u64 size,
			u32 flag, u64 vaddrin, u64 *raddr);
int fastrpc_req_munmap_dsp(struct fastrpc_user *fl, u64 raddr, u64 size);
struct device *fastrpc_user_dev(struct fastrpc_user *fl);

#endif /* _FASTRPC_INTERNAL_H */
