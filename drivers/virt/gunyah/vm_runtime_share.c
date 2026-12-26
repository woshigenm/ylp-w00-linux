// SPDX-License-Identifier: GPL-2.0-only

#define pr_fmt(fmt) "gunyah_vm_mgr: " fmt

#include <linux/list.h>
#include <linux/mm.h>
#include <linux/slab.h>
#include <uapi/linux/gunyah.h>

#include "rsc_mgr.h"
#include "vm_mgr.h"

struct gunyah_runtime_parcel {
	struct list_head list;
	struct gunyah_rm_mem_parcel parcel;
	struct page **pages;
	unsigned long npages;
	u64 guest_phys_addr;
};

static void gunyah_runtime_parcel_free(struct gunyah_runtime_parcel *rp)
{
	unpin_user_pages(rp->pages, rp->npages);
	kvfree(rp->pages);
	kvfree(rp->parcel.mem_entries);
	kfree(rp->parcel.acl_entries);
	kfree(rp);
}

static u8 gunyah_runtime_acl_perms(u32 flags)
{
	u8 perms = 0;

	if (flags & GUNYAH_MEM_ALLOW_READ)
		perms |= GUNYAH_RM_ACL_R;
	if (flags & GUNYAH_MEM_ALLOW_WRITE)
		perms |= GUNYAH_RM_ACL_W;
	if (flags & GUNYAH_MEM_ALLOW_EXEC)
		perms |= GUNYAH_RM_ACL_X;
	return perms;
}

int gunyah_vm_runtime_share(struct gunyah_vm *ghvm, struct gunyah_runtime_share *req)
{
	struct gunyah_runtime_parcel *rp;
	struct gunyah_rm_mem_entry *entry;
	unsigned long i, entries = 0;
	u16 host_vmid;
	int pinned, ret;

	if (!req->size || !PAGE_ALIGNED(req->size) ||
	    !PAGE_ALIGNED(req->userspace_addr) ||
	    !PAGE_ALIGNED(req->guest_phys_addr))
		return -EINVAL;
	if (!(req->flags & GUNYAH_MEM_ALLOW_RWX) || (req->flags & ~GUNYAH_MEM_ALLOW_RWX))
		return -EINVAL;
	if (ghvm->mm_s != current->mm)
		return -EPERM;

	ret = gunyah_rm_get_vmid(ghvm->rm, &host_vmid);
	if (ret)
		return ret;

	rp = kzalloc(sizeof(*rp), GFP_KERNEL_ACCOUNT);
	if (!rp)
		return -ENOMEM;

	rp->npages = req->size >> PAGE_SHIFT;
	rp->guest_phys_addr = req->guest_phys_addr;
	rp->pages = kvcalloc(rp->npages, sizeof(*rp->pages), GFP_KERNEL_ACCOUNT);
	rp->parcel.mem_entries = kvcalloc(rp->npages, sizeof(*rp->parcel.mem_entries),
					  GFP_KERNEL_ACCOUNT);
	rp->parcel.acl_entries = kcalloc(2, sizeof(*rp->parcel.acl_entries), GFP_KERNEL_ACCOUNT);
	if (!rp->pages || !rp->parcel.mem_entries || !rp->parcel.acl_entries) {
		ret = -ENOMEM;
		goto free;
	}

	pinned = pin_user_pages_fast(req->userspace_addr, rp->npages,
				     FOLL_LONGTERM | FOLL_WRITE, rp->pages);
	if (pinned < 0) {
		ret = pinned;
		goto free;
	}
	if (pinned != rp->npages) {
		unpin_user_pages(rp->pages, pinned);
		ret = -EFAULT;
		goto free;
	}

	for (i = 0; i < rp->npages; i++) {
		phys_addr_t pa = page_to_phys(rp->pages[i]);

		entry = &rp->parcel.mem_entries[entries ? entries - 1 : 0];
		if (entries &&
		    le64_to_cpu(entry->phys_addr) + le64_to_cpu(entry->size) == pa) {
			entry->size = cpu_to_le64(le64_to_cpu(entry->size) + PAGE_SIZE);
			continue;
		}
		entry = &rp->parcel.mem_entries[entries++];
		entry->phys_addr = cpu_to_le64(pa);
		entry->size = cpu_to_le64(PAGE_SIZE);
	}

	rp->parcel.n_mem_entries = entries;
	rp->parcel.mem_type = GUNYAH_RM_MEM_TYPE_NORMAL;
	rp->parcel.n_acl_entries = 2;
	rp->parcel.acl_entries[0].vmid = cpu_to_le16(ghvm->vmid);
	rp->parcel.acl_entries[0].perms = gunyah_runtime_acl_perms(req->flags);
	rp->parcel.acl_entries[1].vmid = cpu_to_le16(host_vmid);
	rp->parcel.acl_entries[1].perms = GUNYAH_RM_ACL_R | GUNYAH_RM_ACL_W | GUNYAH_RM_ACL_X;
	rp->parcel.mem_handle = GUNYAH_MEM_HANDLE_INVAL;

	ret = gunyah_rm_mem_share(ghvm->rm, &rp->parcel);
	if (ret) {
		unpin_user_pages(rp->pages, rp->npages);
		goto free;
	}

	req->handle = rp->parcel.mem_handle;
	dev_info(ghvm->parent, "VM %u: runtime share gpa %#llx size %#llx entries %lu -> handle %u\n",
		 ghvm->vmid, req->guest_phys_addr, req->size, entries, req->handle);

	mutex_lock(&ghvm->runtime_shares_lock);
	list_add_tail(&rp->list, &ghvm->runtime_shares);
	mutex_unlock(&ghvm->runtime_shares_lock);
	return 0;

free:
	kvfree(rp->pages);
	kvfree(rp->parcel.mem_entries);
	kfree(rp->parcel.acl_entries);
	kfree(rp);
	return ret;
}

void gunyah_vm_reclaim_runtime_shares(struct gunyah_vm *ghvm)
{
	struct gunyah_runtime_parcel *rp, *tmp;
	int ret;

	mutex_lock(&ghvm->runtime_shares_lock);
	list_for_each_entry_safe(rp, tmp, &ghvm->runtime_shares, list) {
		ret = gunyah_rm_mem_reclaim(ghvm->rm, &rp->parcel);
		list_del(&rp->list);
		if (ret) {
			dev_warn(ghvm->parent,
				 "VM %u: runtime share handle %u not reclaimed (%d); leaving %lu pages pinned\n",
				 ghvm->vmid, rp->parcel.mem_handle, ret, rp->npages);
			continue;
		}
		gunyah_runtime_parcel_free(rp);
	}
	mutex_unlock(&ghvm->runtime_shares_lock);
}
