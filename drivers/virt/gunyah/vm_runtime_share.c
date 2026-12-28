// SPDX-License-Identifier: GPL-2.0-only

#define pr_fmt(fmt) "gunyah_vm_mgr: " fmt

#include <linux/atomic.h>
#include <linux/bits.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/overflow.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/sort.h>
#include <linux/uaccess.h>

#include <uapi/linux/gunyah.h>

#include "rsc_mgr.h"
#include "vm_mgr.h"

/*
 * Runtime SHARE parcels are stored on the VM and reclaimed either explicitly
 * through GHSM_UNSHARE_BLOB or when the VM is released. Keep the user-visible
 * label in @label for lookup; namespace the RM parcel label so runtime shares
 * cannot collide with boot memory-region labels (crosvm uses MemSlots there).
 */
#define GUNYAH_RUNTIME_LABEL_NS	BIT(31)

static bool gunyah_runtime_require_large_page;
module_param_named(require_large_page, gunyah_runtime_require_large_page,
		   bool, 0644);
MODULE_PARM_DESC(require_large_page,
		 "Reject runtime SHARE mem entries not aligned to 2MiB (default: 0)");

static int gunyah_fault_unshare_defer;
module_param_named(fault_unshare_defer, gunyah_fault_unshare_defer, int, 0644);
MODULE_PARM_DESC(fault_unshare_defer,
		 "Fault-inject MEM_INUSE unshare deferrals for the next N runtime unshares (0=off)");

struct gunyah_runtime_parcel {
	struct list_head list;
	struct gunyah_rm_mem_parcel parcel;
	struct page **pages;
	unsigned long npages;
	u64 guest_phys_addr;
	u32 label;
	bool has_label;
	bool deferred;
	bool live_accounted;
	bool locked_vm;
	u32 defer_count;
	struct mm_struct *mm;
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attachment;
	struct sg_table *sgt;
};

struct gunyah_runtime_stats {
	atomic64_t live_parcels;
	atomic64_t live_pages;
	atomic64_t shares_ok;
	atomic64_t shares_gup;
	atomic64_t shares_dmabuf;
	atomic64_t shares_fail;
	atomic64_t shares_uncertain;
	atomic64_t unshare_ok;
	atomic64_t unshare_deferred;
	atomic64_t unshare_uncertain;
	atomic64_t release_ok;
	atomic64_t release_retried;
	atomic64_t release_fail;
	atomic64_t release_uncertain;
	atomic64_t deferred_parcels;
	atomic64_t uncertain_held;
	atomic64_t uncertain_pages;
	atomic64_t fault_defer_injected;
};

static struct gunyah_runtime_stats gunyah_runtime_stats;

static struct miscdevice gunyah_share_dev;
static bool gunyah_share_registered;

static void gunyah_runtime_free_parcel_buffers(struct gunyah_runtime_parcel *rp)
{
	kvfree(rp->pages);
	kvfree(rp->parcel.mem_entries);
	kfree(rp->parcel.acl_entries);
	kfree(rp);
}

static void gunyah_runtime_account_live(struct gunyah_runtime_parcel *rp)
{
	rp->live_accounted = true;
	atomic64_inc(&gunyah_runtime_stats.live_parcels);
	atomic64_add(rp->npages, &gunyah_runtime_stats.live_pages);
}

static void gunyah_runtime_unaccount_live(struct gunyah_runtime_parcel *rp)
{
	if (!rp->live_accounted)
		return;
	rp->live_accounted = false;
	atomic64_dec(&gunyah_runtime_stats.live_parcels);
	atomic64_sub(rp->npages, &gunyah_runtime_stats.live_pages);
}

static void gunyah_runtime_mark_deferred(struct gunyah_runtime_parcel *rp)
{
	if (!rp->deferred) {
		rp->deferred = true;
		atomic64_inc(&gunyah_runtime_stats.deferred_parcels);
	}
	rp->defer_count++;
	atomic64_inc(&gunyah_runtime_stats.unshare_deferred);
}

static void gunyah_runtime_clear_deferred(struct gunyah_runtime_parcel *rp)
{
	if (rp->deferred) {
		rp->deferred = false;
		atomic64_dec(&gunyah_runtime_stats.deferred_parcels);
	}
}

static bool gunyah_runtime_take_fault_unshare_defer(void)
{
	int cur = READ_ONCE(gunyah_fault_unshare_defer);

	while (cur > 0) {
		int prev = cmpxchg(&gunyah_fault_unshare_defer, cur, cur - 1);

		if (prev == cur) {
			atomic64_inc(&gunyah_runtime_stats.fault_defer_injected);
			return true;
		}
		cur = prev;
	}
	return false;
}

static void gunyah_runtime_parcel_free(struct gunyah_runtime_parcel *rp)
{
	gunyah_runtime_unaccount_live(rp);
	if (rp->locked_vm) {
		account_locked_vm(rp->mm, rp->npages, false);
		rp->locked_vm = false;
	}
	if (rp->dmabuf) {
		if (rp->sgt) {
			dma_buf_unmap_sgt_unlocked(rp->attachment, rp->sgt,
						   DMA_BIDIRECTIONAL);
			rp->sgt = NULL;
		}
		if (rp->attachment) {
			dma_buf_detach(rp->dmabuf, rp->attachment);
			rp->attachment = NULL;
		}
		dma_buf_put(rp->dmabuf);
		rp->dmabuf = NULL;
	} else if (rp->pages) {
		unpin_user_pages(rp->pages, rp->npages);
	}
	gunyah_runtime_free_parcel_buffers(rp);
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

static int gunyah_runtime_validate_flags(u32 flags)
{
	if (!(flags & GUNYAH_MEM_ALLOW_RWX) ||
	    (flags & ~GUNYAH_MEM_ALLOW_RWX))
		return -EINVAL;
	return 0;
}

struct gunyah_runtime_range {
	u64 phys;
	u64 size;
};

static int gunyah_runtime_range_cmp(const void *a, const void *b)
{
	const struct gunyah_runtime_range *ra = a;
	const struct gunyah_runtime_range *rb = b;

	if (ra->phys != rb->phys)
		return ra->phys < rb->phys ? -1 : 1;
	return 0;
}

static int gunyah_runtime_validate_parcel(struct gunyah_rm_mem_parcel *parcel)
{
	struct gunyah_runtime_range *ranges;
	struct gunyah_rm_mem_entry *entry;
	size_t i;
	int ret = 0;

	if (!parcel->n_mem_entries || !parcel->mem_entries) {
		pr_err_ratelimited("runtime SHARE: empty mem_entries\n");
		return -EINVAL;
	}

	for (i = 0; i < parcel->n_mem_entries; i++) {
		u64 phys = le64_to_cpu(parcel->mem_entries[i].phys_addr);
		u64 size = le64_to_cpu(parcel->mem_entries[i].size);

		if (!size || !IS_ALIGNED(phys, PAGE_SIZE) ||
		    !IS_ALIGNED(size, PAGE_SIZE)) {
			pr_err_ratelimited("runtime SHARE: bad mem_entry[%zu] phys=%#llx size=%#llx\n",
					   i, phys, size);
			return -EINVAL;
		}
		if (phys + size < phys) {
			pr_err_ratelimited("runtime SHARE: mem_entry[%zu] phys=%#llx size=%#llx wraps\n",
					   i, phys, size);
			return -EOVERFLOW;
		}
		if (gunyah_runtime_require_large_page &&
		    (!IS_ALIGNED(phys, SZ_2M) || !IS_ALIGNED(size, SZ_2M))) {
			pr_err_ratelimited("runtime SHARE: mem_entry[%zu] phys=%#llx size=%#llx is not 2MiB aligned\n",
					   i, phys, size);
			return -EINVAL;
		}
	}

	if (parcel->n_mem_entries == 1)
		return 0;

	ranges = kvmalloc_array(parcel->n_mem_entries, sizeof(*ranges),
				GFP_KERNEL_ACCOUNT);
	if (!ranges)
		return -ENOMEM;

	for (i = 0; i < parcel->n_mem_entries; i++) {
		entry = &parcel->mem_entries[i];
		ranges[i].phys = le64_to_cpu(entry->phys_addr);
		ranges[i].size = le64_to_cpu(entry->size);
	}
	sort(ranges, parcel->n_mem_entries, sizeof(*ranges),
	     gunyah_runtime_range_cmp, NULL);

	for (i = 1; i < parcel->n_mem_entries; i++) {
		u64 prev_end = ranges[i - 1].phys + ranges[i - 1].size;

		if (ranges[i].phys < prev_end) {
			pr_err_ratelimited("runtime SHARE: overlap entries %#llx size %#llx and %#llx size %#llx\n",
					   ranges[i - 1].phys,
					   ranges[i - 1].size,
					   ranges[i].phys,
					   ranges[i].size);
			ret = -EINVAL;
			break;
		}
	}
	kvfree(ranges);
	return ret;
}

static struct gunyah_runtime_parcel *
gunyah_runtime_build_gup(u64 uaddr, u64 size, u64 guest_phys_addr, u32 label,
			 bool has_label, u32 flags)
{
	struct gunyah_runtime_parcel *rp;
	struct gunyah_rm_mem_entry *entry;
	unsigned long i, entries = 0, npages;
	unsigned int gup_flags = FOLL_LONGTERM;
	long pinned;
	int ret;

	if (!size || !PAGE_ALIGNED(size) || !PAGE_ALIGNED(uaddr) ||
	    size > ULONG_MAX - uaddr)
		return ERR_PTR(-EINVAL);
	npages = size >> PAGE_SHIFT;
	if (npages > INT_MAX || npages > totalram_pages())
		return ERR_PTR(-EINVAL);

	rp = kzalloc_obj(*rp, GFP_KERNEL_ACCOUNT);
	if (!rp)
		return ERR_PTR(-ENOMEM);

	INIT_LIST_HEAD(&rp->list);
	rp->npages = size >> PAGE_SHIFT;
	rp->guest_phys_addr = guest_phys_addr;
	rp->label = label;
	rp->has_label = has_label;

	rp->pages = kvcalloc(rp->npages, sizeof(*rp->pages), GFP_KERNEL_ACCOUNT);
	rp->parcel.mem_entries = kvcalloc(rp->npages,
					  sizeof(*rp->parcel.mem_entries),
					  GFP_KERNEL_ACCOUNT);
	if (!rp->pages || !rp->parcel.mem_entries) {
		ret = -ENOMEM;
		goto free_arrays;
	}

	if (flags & GUNYAH_MEM_ALLOW_WRITE)
		gup_flags |= FOLL_WRITE;

	pinned = pin_user_pages_fast(uaddr, rp->npages, gup_flags, rp->pages);
	if (pinned < 0) {
		ret = pinned;
		goto free_arrays;
	}
	if (pinned != rp->npages) {
		unpin_user_pages(rp->pages, pinned);
		ret = -EFAULT;
		goto free_arrays;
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
	gunyah_runtime_account_live(rp);
	return rp;

free_arrays:
	gunyah_runtime_free_parcel_buffers(rp);
	return ERR_PTR(ret);
}

static struct gunyah_runtime_parcel *
gunyah_runtime_build_dmabuf(int dmabuf_fd, u64 offset, u64 size,
			    u64 guest_phys_addr, u32 label, bool has_label)
{
	struct gunyah_runtime_parcel *rp;
	struct gunyah_rm_mem_entry *entries;
	struct dma_buf_attachment *attachment;
	struct dma_buf *dmabuf;
	struct scatterlist *sg;
	struct sg_table *sgt;
	size_t n_entries = 0;
	u64 skip, remain;
	unsigned int i;
	int ret;

	dmabuf = dma_buf_get(dmabuf_fd);
	if (IS_ERR(dmabuf)) {
		ret = PTR_ERR(dmabuf);
		/* Tell userspace that an ordinary fd should use GHSM_SHARE_BLOB. */
		return ERR_PTR(ret == -EINVAL ? -ENOTTY : ret);
	}
	if (offset > dmabuf->size || size > dmabuf->size - offset) {
		dma_buf_put(dmabuf);
		return ERR_PTR(-EINVAL);
	}

	attachment = dma_buf_attach(dmabuf, gunyah_share_dev.this_device);
	if (IS_ERR(attachment)) {
		ret = PTR_ERR(attachment);
		dma_buf_put(dmabuf);
		return ERR_PTR(ret);
	}

	rp = kzalloc_obj(*rp, GFP_KERNEL_ACCOUNT);
	if (!rp) {
		ret = -ENOMEM;
		goto err_detach;
	}
	INIT_LIST_HEAD(&rp->list);
	rp->npages = size >> PAGE_SHIFT;
	rp->guest_phys_addr = guest_phys_addr;
	rp->label = label;
	rp->has_label = has_label;
	rp->dmabuf = dmabuf;
	rp->attachment = attachment;

	sgt = dma_buf_map_sgt_unlocked(attachment, DMA_BIDIRECTIONAL);
	if (IS_ERR_OR_NULL(sgt)) {
		ret = sgt ? PTR_ERR(sgt) : -EINVAL;
		gunyah_runtime_parcel_free(rp);
		return ERR_PTR(ret);
	}
	rp->sgt = sgt;
	if (!sgt->nents) {
		ret = -EINVAL;
		goto err_free_rp;
	}

	entries = kvcalloc(sgt->nents, sizeof(*entries), GFP_KERNEL_ACCOUNT);
	if (!entries) {
		ret = -ENOMEM;
		goto err_free_rp;
	}
	rp->parcel.mem_entries = entries;

	skip = offset;
	remain = size;
	for_each_sgtable_dma_sg(sgt, sg, i) {
		u64 phys, take, len, phys_end;

		if (!remain)
			break;
		len = sg_dma_len(sg);
		phys = sg_dma_address(sg);
		if (skip >= len) {
			skip -= len;
			continue;
		}
		phys += skip;
		take = min_t(u64, len - skip, remain);
		if (!IS_ALIGNED(phys, PAGE_SIZE) || !IS_ALIGNED(take, PAGE_SIZE) ||
		    check_add_overflow(phys, take, &phys_end) ||
		    !take || !pfn_valid(PHYS_PFN(phys)) ||
		    !pfn_valid(PHYS_PFN(phys_end - 1))) {
			pr_err("runtime SHARE_DMABUF label=%u: invalid SG phys=%#llx len=%#llx\n",
			       label, phys, take);
			ret = -EINVAL;
			goto err_free_rp;
		}
		if (n_entries &&
		    le64_to_cpu(entries[n_entries - 1].phys_addr) +
		    le64_to_cpu(entries[n_entries - 1].size) == phys) {
			entries[n_entries - 1].size = cpu_to_le64(
				le64_to_cpu(entries[n_entries - 1].size) + take);
		} else {
			entries[n_entries].phys_addr = cpu_to_le64(phys);
			entries[n_entries].size = cpu_to_le64(take);
			n_entries++;
		}
		remain -= take;
		skip = 0;
	}
	if (remain || !n_entries) {
		pr_err("runtime SHARE_DMABUF label=%u: sg-table short by %#llx bytes\n",
		       label, remain);
		ret = -EINVAL;
		goto err_free_rp;
	}
	rp->parcel.n_mem_entries = n_entries;
	gunyah_runtime_account_live(rp);
	return rp;

err_free_rp:
	gunyah_runtime_parcel_free(rp);
	return ERR_PTR(ret);

err_detach:
	dma_buf_detach(dmabuf, attachment);
	dma_buf_put(dmabuf);
	return ERR_PTR(ret);
}

static int gunyah_runtime_submit_share(struct gunyah_vm *ghvm,
				       struct gunyah_runtime_parcel *rp,
				       u32 flags)
{
	struct gunyah_rm_mem_acl_entry *acl;
	u16 host_vmid;
	int attempts, ret, tries;

	ret = gunyah_rm_get_vmid(ghvm->rm, &host_vmid);
	if (ret)
		return ret;

	acl = kcalloc(2, sizeof(*acl), GFP_KERNEL_ACCOUNT);
	if (!acl)
		return -ENOMEM;

	acl[0].vmid = cpu_to_le16(ghvm->vmid);
	acl[0].perms = gunyah_runtime_acl_perms(flags);
	acl[1].vmid = cpu_to_le16(host_vmid);
	acl[1].perms = GUNYAH_RM_ACL_R | GUNYAH_RM_ACL_W | GUNYAH_RM_ACL_X;

	rp->parcel.mem_type = GUNYAH_RM_MEM_TYPE_NORMAL;
	rp->parcel.n_acl_entries = 2;
	rp->parcel.acl_entries = acl;
	rp->parcel.mem_handle = GUNYAH_MEM_HANDLE_INVAL;
	rp->parcel.label = (rp->has_label ? rp->label : 0) |
			   GUNYAH_RUNTIME_LABEL_NS;

	/*
	 * RM can transiently reject a share while a just-reclaimed parcel is
	 * still settling; retry a few times as the out-of-tree module did.
	 * An uncertain SCM/RM rollback is terminal: retrying could duplicate
	 * a half-rolled-back share, so report it to the caller immediately.
	 */
	for (attempts = 0, tries = 0; tries < 8; tries++) {
		attempts++;
		ret = gunyah_rm_mem_share(ghvm->rm, &rp->parcel);
		if (!ret || ret == GUNYAH_RM_ERR_UNCERTAIN)
			break;
		usleep_range(500, 1500);
	}
	if (ret) {
		if (ret != GUNYAH_RM_ERR_UNCERTAIN)
			pr_warn_ratelimited("VM %u: runtime share label %u entries %zu failed after %d attempts: %d\n",
					    ghvm->vmid, rp->label,
					    rp->parcel.n_mem_entries,
					    attempts, ret);
		return ret;
	}
	if (tries)
		pr_info("VM %u: runtime share label %u succeeded after %d retries\n",
			ghvm->vmid, rp->label, tries);
	return 0;
}

static struct gunyah_runtime_parcel *
gunyah_runtime_find(struct gunyah_vm *ghvm, u32 label)
{
	struct gunyah_runtime_parcel *rp;

	list_for_each_entry(rp, &ghvm->runtime_shares, list)
		if (rp->has_label && rp->label == label)
			return rp;
	return NULL;
}

/*
 * An uncertain share/reclaim result means RM or SCM may still own the pages
 * (or, for DMA-BUF, the attachment may still back a live mapping).  Notify
 * the pool so it moves the folios to ERROR_HOLD, and deliberately keep the
 * pins/attachment (and @rp itself) alive instead of unpinning or detaching.
 * This leaks the accounting permanently, which is the safe choice until the
 * device is rebooted.
 */
static void gunyah_runtime_hold_uncertain(struct gunyah_vm *ghvm,
					  struct gunyah_runtime_parcel *rp,
					  int err)
{
	gunyah_runtime_clear_deferred(rp);
	atomic64_inc(&gunyah_runtime_stats.uncertain_held);
	atomic64_add(rp->npages, &gunyah_runtime_stats.uncertain_pages);
	gunyah_mem_pool_notify_parcel(&rp->parcel, ghvm->vmid, false, err);
	if (rp->dmabuf)
		dev_err(ghvm->parent,
			"VM %u: runtime SHARE_DMABUF label %u ownership uncertain (%d); keeping %lu pages and DMA-BUF attached\n",
			ghvm->vmid, rp->label, err, rp->npages);
	else
		dev_err(ghvm->parent,
			"VM %u: runtime share label %u ownership uncertain (%d); keeping %lu pages pinned\n",
			ghvm->vmid, rp->label, err, rp->npages);
}

static int gunyah_runtime_share_common(struct gunyah_vm *ghvm,
				       struct gunyah_runtime_parcel *rp,
				       u32 flags, u32 *handle)
{
	int ret;

	ret = gunyah_runtime_validate_parcel(&rp->parcel);
	if (ret) {
		atomic64_inc(&gunyah_runtime_stats.shares_fail);
		gunyah_runtime_parcel_free(rp);
		return ret;
	}

	ret = gunyah_runtime_submit_share(ghvm, rp, flags);
	if (ret) {
		if (ret == GUNYAH_RM_ERR_UNCERTAIN) {
			atomic64_inc(&gunyah_runtime_stats.shares_uncertain);
			gunyah_runtime_hold_uncertain(ghvm, rp, ret);
		} else {
			atomic64_inc(&gunyah_runtime_stats.shares_fail);
			gunyah_mem_pool_notify_parcel(&rp->parcel, ghvm->vmid,
						      false, 0);
			gunyah_runtime_parcel_free(rp);
		}
		return ret;
	}
	if (rp->dmabuf)
		atomic64_inc(&gunyah_runtime_stats.shares_dmabuf);
	else
		atomic64_inc(&gunyah_runtime_stats.shares_gup);
	atomic64_inc(&gunyah_runtime_stats.shares_ok);
	gunyah_mem_pool_notify_parcel(&rp->parcel, ghvm->vmid, true, 0);

	*handle = rp->parcel.mem_handle;
	if (rp->has_label)
		dev_info(ghvm->parent,
			 "VM %u: runtime %s label %u gpa %#llx size %#llx entries %zu -> handle %u\n",
			 ghvm->vmid,
			 rp->dmabuf ? "SHARE_DMABUF" : "share (labeled)",
			 rp->label, rp->guest_phys_addr,
			 (u64)rp->npages << PAGE_SHIFT,
			 rp->parcel.n_mem_entries, *handle);
	else
		dev_info(ghvm->parent,
			 "VM %u: runtime share gpa %#llx size %#llx entries %zu -> handle %u\n",
			 ghvm->vmid, rp->guest_phys_addr,
			 (u64)rp->npages << PAGE_SHIFT,
			 rp->parcel.n_mem_entries, *handle);

	list_add_tail(&rp->list, &ghvm->runtime_shares);
	return 0;
}

static int gunyah_runtime_share_gup(struct gunyah_vm *ghvm, u32 label,
				    bool has_label, u64 uaddr, u64 size,
				    u64 guest_phys_addr, u32 flags, u32 *handle)
{
	struct gunyah_runtime_parcel *rp;
	int ret;

	if (!size || !PAGE_ALIGNED(size) || !PAGE_ALIGNED(uaddr))
		return -EINVAL;
	ret = gunyah_runtime_validate_flags(flags);
	if (ret)
		return ret;

	mutex_lock(&ghvm->runtime_shares_lock);
	if (has_label && gunyah_runtime_find(ghvm, label)) {
		ret = -EBUSY;
		goto unlock;
	}

	rp = gunyah_runtime_build_gup(uaddr, size, guest_phys_addr, label,
				      has_label, flags);
	if (IS_ERR(rp)) {
		ret = PTR_ERR(rp);
		goto unlock;
	}
	ret = account_locked_vm(ghvm->mm_s, rp->npages, true);
	if (ret) {
		gunyah_runtime_parcel_free(rp);
		goto unlock;
	}
	rp->mm = ghvm->mm_s;
	rp->locked_vm = true;
	ret = gunyah_runtime_share_common(ghvm, rp, flags, handle);

unlock:
	mutex_unlock(&ghvm->runtime_shares_lock);
	return ret;
}

static int gunyah_runtime_share_dmabuf(struct gunyah_vm *ghvm, u32 label,
				       int dmabuf_fd, u64 offset, u64 size,
				       u64 guest_phys_addr, u32 flags, u32 *handle)
{
	struct gunyah_runtime_parcel *rp;
	int ret;

	if (!size || !PAGE_ALIGNED(size) || !PAGE_ALIGNED(offset))
		return -EINVAL;
	ret = gunyah_runtime_validate_flags(flags);
	if (ret)
		return ret;

	mutex_lock(&ghvm->runtime_shares_lock);
	if (gunyah_runtime_find(ghvm, label)) {
		ret = -EBUSY;
		goto unlock;
	}

	rp = gunyah_runtime_build_dmabuf(dmabuf_fd, offset, size,
					 guest_phys_addr, label, true);
	if (IS_ERR(rp)) {
		ret = PTR_ERR(rp);
		goto unlock;
	}
	ret = gunyah_runtime_share_common(ghvm, rp, flags, handle);

unlock:
	mutex_unlock(&ghvm->runtime_shares_lock);
	return ret;
}

static int gunyah_runtime_unshare(struct gunyah_vm *ghvm, u32 label)
{
	struct gunyah_runtime_parcel *rp;
	int ret;

	mutex_lock(&ghvm->runtime_shares_lock);
	rp = gunyah_runtime_find(ghvm, label);
	if (!rp) {
		ret = -ENOENT;
		goto unlock;
	}

	/*
	 * Test hook: force the recoverable MEM_INUSE deferral path without
	 * disturbing a live RM parcel.  The parcel stays on the VM list and
	 * the real RM reclaim happens at VM release, exactly like a genuine
	 * RM rejection, so #14's no-ERROR_HOLD deferral path can be verified.
	 */
	if (gunyah_runtime_take_fault_unshare_defer()) {
		ret = -EINVAL;
		gunyah_runtime_mark_deferred(rp);
		dev_warn(ghvm->parent,
			 "VM %u: runtime share label %u fault-injected deferral (%d), defer_count %u\n",
			 ghvm->vmid, label, ret, rp->defer_count);
		goto unlock;
	}

	ret = gunyah_rm_mem_reclaim(ghvm->rm, &rp->parcel);
	if (ret) {
		if (ret == GUNYAH_RM_ERR_UNCERTAIN) {
			/*
			 * RM released the handle but SCM ownership could not be
			 * returned to the host.  Retrying MEM_RECLAIM on the stale
			 * handle is wrong: drop it from the table and keep the
			 * pins/attachment held as ERROR_HOLD until reboot.
			 */
			list_del_init(&rp->list);
			atomic64_inc(&gunyah_runtime_stats.unshare_uncertain);
			mutex_unlock(&ghvm->runtime_shares_lock);
			gunyah_runtime_hold_uncertain(ghvm, rp, ret);
			return ret;
		}
		/*
		 * RM rejected the reclaim; keep the parcel on the VM so it stays
		 * visible and is retried when the VM is released, after the RM
		 * resets the guest. Do not notify the pool as released yet:
		 * ylp_hp_folio_released(err != 0) would park the slot in
		 * ERROR_HOLD, which a later successful retry with err=0 cannot
		 * clear. Keep SHARED/LENT until the real reclaim succeeds.
		 */
		gunyah_runtime_mark_deferred(rp);
		dev_warn(ghvm->parent,
			 "VM %u: runtime share label %u not reclaimed (%d); deferring (count %u)\n",
			 ghvm->vmid, label, ret, rp->defer_count);
		goto unlock;
	}
	gunyah_runtime_clear_deferred(rp);
	atomic64_inc(&gunyah_runtime_stats.unshare_ok);
	gunyah_mem_pool_notify_parcel(&rp->parcel, ghvm->vmid, false, 0);
	list_del_init(&rp->list);
	mutex_unlock(&ghvm->runtime_shares_lock);

	dev_info(ghvm->parent, "VM %u: runtime unshare label %u reclaimed\n",
		 ghvm->vmid, label);
	gunyah_runtime_parcel_free(rp);
	return 0;

unlock:
	mutex_unlock(&ghvm->runtime_shares_lock);
	return ret;
}

int gunyah_vm_runtime_share(struct gunyah_vm *ghvm, struct gunyah_runtime_share *req)
{
	if (!req->size || !PAGE_ALIGNED(req->size) ||
	    !PAGE_ALIGNED(req->userspace_addr) ||
	    !PAGE_ALIGNED(req->guest_phys_addr))
		return -EINVAL;
	if (gunyah_runtime_validate_flags(req->flags))
		return -EINVAL;
	if (ghvm->mm_s != current->mm)
		return -EPERM;

	return gunyah_runtime_share_gup(ghvm, 0, false, req->userspace_addr,
					req->size, req->guest_phys_addr,
					req->flags, &req->handle);
}

void gunyah_vm_reclaim_runtime_shares(struct gunyah_vm *ghvm)
{
	struct gunyah_runtime_parcel *rp, *tmp;
	int ret, tries;

	mutex_lock(&ghvm->runtime_shares_lock);
	list_for_each_entry_safe(rp, tmp, &ghvm->runtime_shares, list) {
		for (tries = 0; tries < 3; tries++) {
			ret = gunyah_rm_mem_reclaim(ghvm->rm, &rp->parcel);
			if (!ret || ret == GUNYAH_RM_ERR_UNCERTAIN)
				break;
			if (tries < 2) {
				atomic64_inc(&gunyah_runtime_stats.release_retried);
				usleep_range(1000, 2000);
			}
		}
		list_del(&rp->list);
		if (ret) {
			gunyah_runtime_clear_deferred(rp);
			gunyah_mem_pool_notify_parcel(&rp->parcel, ghvm->vmid,
						      false, ret);
			if (ret == GUNYAH_RM_ERR_UNCERTAIN) {
				atomic64_inc(&gunyah_runtime_stats.release_uncertain);
				atomic64_inc(&gunyah_runtime_stats.uncertain_held);
				atomic64_add(rp->npages,
					     &gunyah_runtime_stats.uncertain_pages);
				dev_err(ghvm->parent,
					"VM %u: share %u uncertain (%d); keeping %lu pins\n",
					ghvm->vmid, rp->parcel.mem_handle, ret,
					rp->npages);
			} else {
				atomic64_inc(&gunyah_runtime_stats.release_fail);
				dev_warn(ghvm->parent,
					 "VM %u: share %u not reclaimed (%d); leaving %lu pins\n",
					 ghvm->vmid, rp->parcel.mem_handle, ret,
					 rp->npages);
			}
			continue;
		}
		if (rp->defer_count)
			dev_info(ghvm->parent,
				 "VM %u: runtime share label %u reclaimed at VM release after %u deferrals\n",
				 ghvm->vmid, rp->label, rp->defer_count);
		gunyah_runtime_clear_deferred(rp);
		atomic64_inc(&gunyah_runtime_stats.release_ok);
		gunyah_mem_pool_notify_parcel(&rp->parcel, ghvm->vmid, false, 0);
		gunyah_runtime_parcel_free(rp);
	}
	mutex_unlock(&ghvm->runtime_shares_lock);
}

static long gunyah_share_ioctl(struct file *filp, unsigned int cmd,
			       unsigned long arg)
{
	void __user *argp = (void __user *)arg;
	struct file *vm_file;
	struct gunyah_vm *ghvm;
	long ret;

	switch (cmd) {
	case GHSM_SHARE_BLOB: {
		struct ghsm_share_blob blob;
		u32 handle = 0;

		if (copy_from_user(&blob, argp, sizeof(blob)))
			return -EFAULT;
		if (blob.flags & ~GUNYAH_MEM_ALLOW_RWX)
			return -EINVAL;
		ghvm = gunyah_vm_from_fd(blob.vm_fd, &vm_file);
		if (IS_ERR(ghvm))
			return PTR_ERR(ghvm);
		if (ghvm->mm_s != current->mm) {
			fput(vm_file);
			return -EPERM;
		}
		down_read(&ghvm->status_lock);
		if (ghvm->vm_status != GUNYAH_RM_VM_STATUS_RUNNING) {
			up_read(&ghvm->status_lock);
			fput(vm_file);
			return -EBUSY;
		}
		ret = gunyah_runtime_share_gup(ghvm, blob.label, true,
					       blob.userspace_addr,
					       blob.memory_size,
					       blob.guest_phys_addr,
					       blob.flags, &handle);
		up_read(&ghvm->status_lock);
		fput(vm_file);
		if (ret)
			return ret;
		blob.mem_handle = handle;
		if (copy_to_user(argp, &blob, sizeof(blob)))
			return -EFAULT;
		return 0;
	}
	case GHSM_SHARE_DMABUF: {
		struct ghsm_share_dmabuf dmabuf;
		u32 handle = 0;

		if (copy_from_user(&dmabuf, argp, sizeof(dmabuf)))
			return -EFAULT;
		if (dmabuf.reserved || (dmabuf.flags & ~GUNYAH_MEM_ALLOW_RWX))
			return -EINVAL;
		ghvm = gunyah_vm_from_fd(dmabuf.vm_fd, &vm_file);
		if (IS_ERR(ghvm))
			return PTR_ERR(ghvm);
		if (ghvm->mm_s != current->mm) {
			fput(vm_file);
			return -EPERM;
		}
		down_read(&ghvm->status_lock);
		if (ghvm->vm_status != GUNYAH_RM_VM_STATUS_RUNNING) {
			up_read(&ghvm->status_lock);
			fput(vm_file);
			return -EBUSY;
		}
		ret = gunyah_runtime_share_dmabuf(ghvm, dmabuf.label,
						  dmabuf.dmabuf_fd,
						  dmabuf.dmabuf_offset,
						  dmabuf.memory_size,
						  dmabuf.guest_phys_addr,
						  dmabuf.flags, &handle);
		up_read(&ghvm->status_lock);
		fput(vm_file);
		if (ret)
			return ret;
		dmabuf.mem_handle = handle;
		if (copy_to_user(argp, &dmabuf, sizeof(dmabuf)))
			return -EFAULT;
		return 0;
	}
	case GHSM_UNSHARE_BLOB: {
		struct ghsm_unshare_blob unshare;

		if (copy_from_user(&unshare, argp, sizeof(unshare)))
			return -EFAULT;
		ghvm = gunyah_vm_from_fd(unshare.vm_fd, &vm_file);
		if (IS_ERR(ghvm))
			return PTR_ERR(ghvm);
		if (ghvm->mm_s != current->mm) {
			fput(vm_file);
			return -EPERM;
		}
		ret = gunyah_runtime_unshare(ghvm, unshare.label);
		fput(vm_file);
		return ret;
	}
	default:
		return -ENOTTY;
	}
}

static const struct file_operations gunyah_share_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = gunyah_share_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.llseek = noop_llseek,
};

static int gunyah_runtime_stats_get(char *buffer,
				    const struct kernel_param *kp)
{
	return scnprintf(buffer, PAGE_SIZE,
		"live_parcels=%lld live_pages=%lld\n"
		"shares_ok=%lld shares_gup=%lld shares_dmabuf=%lld shares_fail=%lld shares_uncertain=%lld\n"
		"unshare_ok=%lld unshare_deferred=%lld unshare_uncertain=%lld\n"
		"release_ok=%lld release_retried=%lld release_fail=%lld release_uncertain=%lld\n"
		"deferred_parcels=%lld uncertain_held=%lld uncertain_pages=%lld\n"
		"fault_unshare_defer_remaining=%d fault_defer_injected=%lld\n",
		(long long)atomic64_read(&gunyah_runtime_stats.live_parcels),
		(long long)atomic64_read(&gunyah_runtime_stats.live_pages),
		(long long)atomic64_read(&gunyah_runtime_stats.shares_ok),
		(long long)atomic64_read(&gunyah_runtime_stats.shares_gup),
		(long long)atomic64_read(&gunyah_runtime_stats.shares_dmabuf),
		(long long)atomic64_read(&gunyah_runtime_stats.shares_fail),
		(long long)atomic64_read(&gunyah_runtime_stats.shares_uncertain),
		(long long)atomic64_read(&gunyah_runtime_stats.unshare_ok),
		(long long)atomic64_read(&gunyah_runtime_stats.unshare_deferred),
		(long long)atomic64_read(&gunyah_runtime_stats.unshare_uncertain),
		(long long)atomic64_read(&gunyah_runtime_stats.release_ok),
		(long long)atomic64_read(&gunyah_runtime_stats.release_retried),
		(long long)atomic64_read(&gunyah_runtime_stats.release_fail),
		(long long)atomic64_read(&gunyah_runtime_stats.release_uncertain),
		(long long)atomic64_read(&gunyah_runtime_stats.deferred_parcels),
		(long long)atomic64_read(&gunyah_runtime_stats.uncertain_held),
		(long long)atomic64_read(&gunyah_runtime_stats.uncertain_pages),
		READ_ONCE(gunyah_fault_unshare_defer),
		(long long)atomic64_read(&gunyah_runtime_stats.fault_defer_injected));
}

static const struct kernel_param_ops gunyah_runtime_stats_ops = {
	.get = gunyah_runtime_stats_get,
};
module_param_cb(runtime_stats, &gunyah_runtime_stats_ops, NULL, 0444);
MODULE_PARM_DESC(runtime_stats,
		 "Runtime SHARE parcel/unshare/deferral counters and fault-injection state");

int gunyah_vm_runtime_share_init(void)
{
	struct miscdevice *dev = &gunyah_share_dev;
	int ret;

	if (gunyah_share_registered)
		return 0;

	dev->minor = MISC_DYNAMIC_MINOR;
	dev->name = "gunyah_share";
	dev->fops = &gunyah_share_fops;
	dev->mode = 0600;

	ret = misc_register(dev);
	if (ret)
		return ret;

	ret = dma_coerce_mask_and_coherent(dev->this_device,
					   DMA_BIT_MASK(64));
	if (ret) {
		misc_deregister(dev);
		return ret;
	}
	gunyah_share_registered = true;
	pr_info("runtime SHARE device /dev/gunyah_share registered\n");
	return 0;
}

void gunyah_vm_runtime_share_exit(void)
{
	if (!gunyah_share_registered)
		return;
	misc_deregister(&gunyah_share_dev);
	gunyah_share_registered = false;
}

MODULE_IMPORT_NS("DMA_BUF");
