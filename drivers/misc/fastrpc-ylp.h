/* SPDX-License-Identifier: GPL-2.0 */
/*
 * YLP-W00 vendor userspace ABI compatibility for Qualcomm FastRPC.
 *
 * The vendor daemon and libraries use an extended ioctl wrapper and a
 * dma-buf backed legacy mmap path that are not part of the upstream ioctl
 * ABI.  Keep these compatibility entry points separate from the common
 * FastRPC transport, channel and DMA-buf lifetime code.
 */
#ifndef _FASTRPC_YLP_H
#define _FASTRPC_YLP_H

#include <linux/compiler.h>
#include <linux/types.h>

struct fastrpc_user;
struct fastrpc_req_mmap;

#define FASTRPC_IOCTL_VENDOR_INVOKE2	0xc038520c

int fastrpc_ylp_vendor_invoke2(struct fastrpc_user *fl, char __user *argp);
int fastrpc_ylp_req_mmap(struct fastrpc_user *fl,
			 struct fastrpc_req_mmap *req, char __user *argp);

#endif /* _FASTRPC_YLP_H */
