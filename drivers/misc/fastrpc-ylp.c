// SPDX-License-Identifier: GPL-2.0
/*
 * YLP-W00 vendor userspace ABI compatibility for Qualcomm FastRPC.
 */

#include <linux/compat.h>
#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/uaccess.h>
#include <linux/util_macros.h>
#include <uapi/misc/fastrpc.h>

#include "fastrpc-internal.h"
#include "fastrpc-ylp.h"

/*
 * Vendor fastrpc libraries use a 56-byte control wrapper for extended
 * invocations: req=2 carries a 72-byte invoke record whose first 16 bytes are
 * the standard fastrpc_invoke (handle, sc, args).  Upstream only exposes the
 * 32-byte SET_OPTION ABI for ioctl 12 (0xc020520c), so without this compat
 * entry the vendor domain invoke path returns -ENOTTY and cdsprpcd restarts in
 * a tight loop.  Translate the basic invoke record and ignore the extended
 * priority/metadata tail.
 */
struct fastrpc_ioctl_vendor_invoke2 {
	__u32 req;
	__u32 reserved;
	__u64 data;
	__u32 len;
	__u32 reserved2[9];
};

int fastrpc_ylp_vendor_invoke2(struct fastrpc_user *fl, char __user *argp)
{
	struct fastrpc_ioctl_vendor_invoke2 ctrl;
	char __user *data;
	int i;

	if (copy_from_user(&ctrl, argp, sizeof(ctrl)))
		return -EFAULT;

	if (ctrl.req != 2)
		return -ENOTTY;
	if (ctrl.reserved)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(ctrl.reserved2); i++) {
		if (ctrl.reserved2[i])
			return -EINVAL;
	}

	if (ctrl.len < sizeof(struct fastrpc_invoke) ||
	    ctrl.len > PAGE_SIZE || !ctrl.data)
		return -EINVAL;

	if (in_compat_syscall()) {
		if (upper_32_bits(ctrl.data))
			return -EINVAL;
		data = compat_ptr((compat_uptr_t)ctrl.data);
	} else {
		data = u64_to_user_ptr(ctrl.data);
	}

	return fastrpc_invoke(fl, data);
}

/*
 * YLP vendor rpcmem/DMA-BUF heap users map an fd-backed buffer through the
 * legacy FASTRPC_IOCTL_MMAP request carrying a vaddrin.  Import the dma-buf
 * and map its SMMU IOVA on the DSP; raw user pages without an fd remain
 * unsupported.
 */
static int fastrpc_ylp_req_map_create(struct fastrpc_user *fl,
				      struct fastrpc_req_mmap req,
				      char __user *argp)
{
	struct fastrpc_map *map = NULL;
	struct device *dev = fastrpc_user_dev(fl);
	u64 raddr = 0;
	int err;

	if (req.fd < 0 || !req.size) {
		dev_err(dev, "invalid map request: fd=%d size=0x%llx\n",
			req.fd, req.size);
		return -EINVAL;
	}

	err = fastrpc_map_create(fl, req.fd, req.size, 0, &map, true, 0);
	if (err) {
		dev_err(dev, "failed to map buffer, fd = %d\n", req.fd);
		return err;
	}

	err = fastrpc_req_map_dsp(fl, map->dma_addr, map->len, req.flags,
				  req.vaddrin, &raddr);
	if (err)
		goto err_invoke;

	map->raddr = raddr;
	req.vaddrout = raddr;
	dev_dbg(dev, "mmap OK: fd=%d raddr=0x%09llx [len 0x%08llx]\n",
		req.fd, raddr, map->len);

	if (copy_to_user((void __user *)argp, &req, sizeof(req))) {
		err = -EFAULT;
		fastrpc_req_munmap_dsp(fl, map->raddr, map->len);
		goto err_invoke;
	}

	return 0;

err_invoke:
	fastrpc_map_put(map);

	return err;
}

int fastrpc_ylp_req_mmap(struct fastrpc_user *fl,
			 struct fastrpc_req_mmap *req, char __user *argp)
{
	if (req->vaddrin && req->fd < 0) {
		dev_err(fastrpc_user_dev(fl),
			"adding user allocated pages is not supported\n");
		return -EINVAL;
	}

	return fastrpc_ylp_req_map_create(fl, *req, argp);
}
