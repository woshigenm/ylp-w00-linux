// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#define pr_fmt(fmt) "gunyah_vm_mgr: " fmt

#include <asm/gunyah.h>
#include <linux/gunyah_mem_pool.h>
#include <linux/mm.h>
#include <linux/overflow.h>
#include <linux/moduleparam.h>
#include <linux/pagemap.h>
#include <linux/rcupdate.h>

#include "rsc_mgr.h"
#include "vm_mgr.h"

static bool gunyah_allow_unprotected;
module_param_named(allow_unprotected, gunyah_allow_unprotected, bool, 0644);
MODULE_PARM_DESC(allow_unprotected, "Allow VMs whose image parcel is shared (needs an RM that accepts it)");

/* Optional pool lifecycle observer, registered by the in-tree page pool. */
static DEFINE_SPINLOCK(gunyah_mem_pool_ops_lock);
static const struct gunyah_mem_pool_ops *gunyah_mem_pool_ops;

int gunyah_mem_pool_register_ops(const struct gunyah_mem_pool_ops *ops)
{
	int ret = 0;

	if (!ops || (!ops->folio_owned && !ops->folio_released))
		return -EINVAL;

	spin_lock(&gunyah_mem_pool_ops_lock);
	if (gunyah_mem_pool_ops)
		ret = -EBUSY;
	else
		rcu_assign_pointer(gunyah_mem_pool_ops, ops);
	spin_unlock(&gunyah_mem_pool_ops_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(gunyah_mem_pool_register_ops);

void gunyah_mem_pool_unregister_ops(const struct gunyah_mem_pool_ops *ops)
{
	bool cleared = false;

	spin_lock(&gunyah_mem_pool_ops_lock);
	if (gunyah_mem_pool_ops == ops) {
		RCU_INIT_POINTER(gunyah_mem_pool_ops, NULL);
		cleared = true;
	}
	spin_unlock(&gunyah_mem_pool_ops_lock);
	if (cleared)
		synchronize_rcu();
}
EXPORT_SYMBOL_GPL(gunyah_mem_pool_unregister_ops);

static void gunyah_mem_pool_notify_owned(struct folio *folio, u64 gpa,
					 u16 vmid, bool shared)
{
	const struct gunyah_mem_pool_ops *ops;

	rcu_read_lock();
	ops = rcu_dereference(gunyah_mem_pool_ops);
	if (ops && ops->folio_owned)
		ops->folio_owned(folio, gpa, vmid, shared);
	rcu_read_unlock();
}

static void gunyah_mem_pool_notify_released(struct folio *folio, u64 gpa,
					    bool shared, int err)
{
	const struct gunyah_mem_pool_ops *ops;

	rcu_read_lock();
	ops = rcu_dereference(gunyah_mem_pool_ops);
	if (ops && ops->folio_released)
		ops->folio_released(folio, gpa, shared, err);
	rcu_read_unlock();
}

void gunyah_mem_pool_notify_parcel(struct gunyah_rm_mem_parcel *parcel,
				   u16 vmid, bool owned, int err)
{
	struct gunyah_rm_mem_entry *entry;
	bool shared = parcel->n_acl_entries > 1;
	size_t i;

	if (!rcu_access_pointer(gunyah_mem_pool_ops))
		return;

	for (i = 0; i < parcel->n_mem_entries; i++) {
		u64 addr, end, size;

		entry = &parcel->mem_entries[i];
		addr = le64_to_cpu(entry->phys_addr);
		size = le64_to_cpu(entry->size);
		end = addr + size;
		if (WARN_ON_ONCE(!size || end < addr))
			continue;

		/*
		 * A runtime SHARE blob or DMA-BUF slice may start in the
		 * middle of a larger folio (or end before the folio does).
		 * Notify each touched folio exactly for the part covered by
		 * this entry; never warn just because the folio is larger than
		 * the requested range.  The pool treats the whole pool folio
		 * as owned, which is the conservative direction for a 2MiB
		 * folio that is only partially shared.
		 */
		while (addr < end) {
			struct folio *folio;
			u64 fstart, fsize, cover_end;

			if (WARN_ON_ONCE(!pfn_valid(PHYS_PFN(addr))))
				break;
			folio = pfn_folio(PHYS_PFN(addr));
			fstart = (u64)folio_pfn(folio) << PAGE_SHIFT;
			fsize = folio_size(folio);

			if (WARN_ON_ONCE(!fsize || addr < fstart))
				break;
			cover_end = min(end, fstart + fsize);
			if (owned)
				gunyah_mem_pool_notify_owned(folio, 0, vmid,
							     shared);
			else
				gunyah_mem_pool_notify_released(folio, 0,
								shared, err);
			addr = cover_end;
		}
	}
}

#define WRITE_TAG (1 << 0)
#define SHARE_TAG (1 << 1)

static inline bool gunyah_vm_is_fw_binding(struct gunyah_vm *ghvm, struct gunyah_vm_binding *b)
{
	return ghvm->fw.config.size &&
	       b->guest_phys_addr == ghvm->fw.config.guest_phys_addr;
}

static bool gunyah_vm_skip_eager_binding(struct gunyah_vm *ghvm,
					 struct gunyah_vm_binding *b)
{
	if (gunyah_vm_is_fw_binding(ghvm, b))
		return true;
	if (ghvm->config_image.parcel.pages &&
	    mtree_load(&ghvm->bindings, ghvm->config_image.parcel.start) == b)
		return true;
	return false;
}

static inline struct gunyah_resource *
__first_resource(struct gunyah_vm_resource_ticket *ticket)
{
	return list_first_entry_or_null(&ticket->resources,
					struct gunyah_resource, list);
}

/*
 * Once the parcel is converted to paged, vm_mgr only tracks
 * the pages. The parcel needs to be reclaimed by the caller.
 */
int gunyah_vm_parcel_to_paged(struct gunyah_vm *ghvm,
			      struct gunyah_rm_mem_parcel *parcel, u64 gfn,
			      u64 nr)
{
	struct gunyah_vm_parcel *vm_parcel;
	struct gunyah_rm_mem_entry *entry;
	struct gunyah_vm_binding *b;
	unsigned long i, tag = 0;
	struct folio *folio;
	pgoff_t off = 0;
	u64 size;
	int ret = 0;

	down_write(&ghvm->bindings_lock);
	b = mtree_load(&ghvm->bindings, gfn);
	if (!b) {
		dev_err_ratelimited(ghvm->parent,
				    "No backing binding for paged parcel\n");
		ret = -ENOENT;
		goto unlock;
	}

	vm_parcel = b->vm_parcel;
	if (!vm_parcel) {
		dev_err_ratelimited(ghvm->parent,
				    "No parcel found for paged binding\n");
		ret = -ENOENT;
		goto unlock;
	}

	if (!parcel->n_mem_entries || !parcel->mem_entries) {
		ret = -EINVAL;
		goto unlock;
	}
	if (parcel->n_acl_entries > 1)
		tag |= SHARE_TAG;
	if (parcel->acl_entries &&
	    (parcel->acl_entries[0].perms & GUNYAH_RM_ACL_W))
		tag |= WRITE_TAG;

	for (i = 0; i < parcel->n_mem_entries; i++) {
		phys_addr_t pa;
		u64 start_gfn, end_gfn;

		entry = &parcel->mem_entries[i];
		pa = le64_to_cpu(entry->phys_addr);
		size = le64_to_cpu(entry->size);
		if (!size || !IS_ALIGNED(size, PAGE_SIZE) ||
		    !IS_ALIGNED(pa, PAGE_SIZE)) {
			ret = -EINVAL;
			goto err_erase;
		}
		folio = pfn_folio(PHYS_PFN(pa));
		if (folio_pfn(folio) != PHYS_PFN(pa)) {
			ret = -EINVAL;
			goto err_erase;
		}
		while (size > 0) {
			unsigned long fpages = folio_nr_pages(folio);
			size_t fsize = folio_size(folio);

			if (size < fsize || off > nr || fpages > nr - off ||
			    check_add_overflow(gfn, (u64)off, &start_gfn) ||
			    check_add_overflow(start_gfn, fpages - 1, &end_gfn)) {
				ret = -EINVAL;
				goto err_erase;
			}
			ret = mtree_insert_range(&ghvm->mm, start_gfn, end_gfn,
						 xa_tag_pointer(folio, tag),
						 GFP_KERNEL);
			if (ret) {
				if (ret != -ENOMEM)
					dev_err_ratelimited(ghvm->parent,
							    "Failed to insert paged folio: %d\n",
							    ret);
				goto err_erase;
			}
			off += fpages;
			size -= fsize;
			folio = folio_next(folio);
		}
	}
	if (off != nr) {
		ret = -EINVAL;
		goto err_erase;
	}
	if (b->mem_type == VM_MEM_CMA) {
		ghvm->config_image_paged_cma = true;
		ghvm->config_image_cma_file = b->cma.file;
		b->cma.file = NULL;
	}
	vm_parcel->start = 0;
	vm_parcel->pages = 0;
	b->vm_parcel = NULL;
	kfree(parcel->acl_entries);
	parcel->acl_entries = NULL;
	parcel->n_acl_entries = 0;
	kfree(parcel->mem_entries);
	parcel->mem_entries = NULL;
	parcel->n_mem_entries = 0;
	parcel->mem_handle = GUNYAH_MEM_HANDLE_INVAL;
	ret = 0;
	goto unlock;

err_erase:
	gunyah_vm_mm_erase_range(ghvm, gfn, off);

unlock:
	up_write(&ghvm->bindings_lock);
	return ret;
}

/**
 * gunyah_vm_mm_erase_range() - Erases a range of folios from ghvm's mm
 * @ghvm: gunyah vm
 * @gfn: start guest frame number
 * @nr: number of pages to erase
 *
 * Do not use this function unless rolling back gunyah_vm_parcel_to_paged.
 */
void gunyah_vm_mm_erase_range(struct gunyah_vm *ghvm, u64 gfn, u64 nr)
{
	struct folio *folio;
	u64 off = gfn, end;
	void *entry;

	if (check_add_overflow(gfn, nr, &end))
		return;

	while (off < end) {
		entry = mtree_erase(&ghvm->mm, off);
		if (!entry)
			return;
		folio = xa_untag_pointer(entry);
		if (!folio)
			return;
		off += folio_nr_pages(folio);
	}
}

static inline u32 donate_flags(bool share)
{
	if (share)
		return FIELD_PREP_CONST(GUNYAH_MEMEXTENT_OPTION_TYPE_MASK,
					GUNYAH_MEMEXTENT_DONATE_TO_SIBLING);
	else
		return FIELD_PREP_CONST(GUNYAH_MEMEXTENT_OPTION_TYPE_MASK,
					GUNYAH_MEMEXTENT_DONATE_TO_PROTECTED);
}

static inline u32 reclaim_flags(bool share, bool sync)
{
	u32 flags = 0;

	if (share)
		flags |= FIELD_PREP_CONST(GUNYAH_MEMEXTENT_OPTION_TYPE_MASK,
					  GUNYAH_MEMEXTENT_DONATE_TO_SIBLING);
	else
		flags |= FIELD_PREP_CONST(
			GUNYAH_MEMEXTENT_OPTION_TYPE_MASK,
			GUNYAH_MEMEXTENT_DONATE_FROM_PROTECTED);

	if (!sync)
		flags |= GUNYAH_MEMEXTENT_OPTION_NOSYNC;

	return flags;
}

int gunyah_vm_provide_folio(struct gunyah_vm *ghvm, struct folio *folio,
			    u64 gfn, bool share, bool write)
{
	struct gunyah_resource *guest_extent, *host_extent, *addrspace;
	u32 map_flags = BIT(GUNYAH_ADDRSPACE_MAP_FLAG_PARTIAL);
	u64 extent_attrs, gpa = gunyah_gfn_to_gpa(gfn);
	phys_addr_t pa = PFN_PHYS(folio_pfn(folio));
	enum gunyah_pagetable_access access;
	size_t size = folio_size(folio);
	enum gunyah_error gunyah_error;
	unsigned long tag = 0;
	int ret, tmp, rollback_err = 0;
	bool uncertain = false;

	/* clang-format off */
	if (!ghvm->is_protected) {
		guest_extent = __first_resource(&ghvm->guest_paged_extent_ticket);
		host_extent = __first_resource(&ghvm->host_unprotected_extent_ticket);
		tag |= SHARE_TAG;
		if (write)
			access = GUNYAH_PAGETABLE_ACCESS_RWX;
		else
			access = GUNYAH_PAGETABLE_ACCESS_RX;
	} else if (share) {
		guest_extent = __first_resource(&ghvm->guest_protected_shared_extent_ticket);
		host_extent = __first_resource(&ghvm->host_unprotected_extent_ticket);
		map_flags |= BIT(GUNYAH_ADDRSPACE_MAP_FLAG_VMMIO);
		tag |= SHARE_TAG;
		if (write)
			access = GUNYAH_PAGETABLE_ACCESS_RW;
		else
			access = GUNYAH_PAGETABLE_ACCESS_R;
	} else {
		guest_extent = __first_resource(&ghvm->guest_paged_extent_ticket);
		host_extent = __first_resource(&ghvm->host_protected_extent_ticket);
		map_flags |= BIT(GUNYAH_ADDRSPACE_MAP_FLAG_PRIVATE);
		if (write)
			access = GUNYAH_PAGETABLE_ACCESS_RWX;
		else
			access = GUNYAH_PAGETABLE_ACCESS_RX;
	}
	/* clang-format on */
	addrspace = __first_resource(&ghvm->addrspace_ticket);

	if (!addrspace || !guest_extent || !host_extent)
		return -ENODEV;

	if (write)
		tag |= WRITE_TAG;

	ret = mtree_insert_range(&ghvm->mm, gfn,
				 gfn + folio_nr_pages(folio) - 1,
				 xa_tag_pointer(folio, tag), GFP_KERNEL);
	if (ret == -EEXIST)
		ret = -EAGAIN;
	if (ret)
		return ret;

	ret = gunyah_rm_platform_pre_demand_page(ghvm->rm, ghvm->vmid, access,
						 folio);
	if (ret)
		goto reclaim_host;

	gunyah_error = gunyah_hypercall_memextent_donate(donate_flags(share),
							 host_extent->capid,
							 guest_extent->capid,
							 pa, size);
	if (gunyah_error != GUNYAH_ERROR_OK) {
		pr_err("Failed to donate memory for guest address 0x%016llx: %d\n",
		       gpa, gunyah_error);
		ret = gunyah_error_remap(gunyah_error);
		goto platform_release;
	}

	extent_attrs =
		FIELD_PREP_CONST(GUNYAH_MEMEXTENT_MAPPING_TYPE,
				 ARCH_GUNYAH_DEFAULT_MEMTYPE) |
		FIELD_PREP(GUNYAH_MEMEXTENT_MAPPING_USER_ACCESS, access) |
		FIELD_PREP(GUNYAH_MEMEXTENT_MAPPING_KERNEL_ACCESS, access);
	gunyah_error = gunyah_hypercall_addrspace_map(addrspace->capid,
						      guest_extent->capid, gpa,
						      extent_attrs, map_flags,
						      pa, size);
	if (gunyah_error != GUNYAH_ERROR_OK) {
		pr_err("Failed to map guest address 0x%016llx: %d\n", gpa,
		       gunyah_error);
		ret = gunyah_error_remap(gunyah_error);
		goto memextent_reclaim;
	}

	gunyah_mem_pool_notify_owned(folio, gpa, ghvm->vmid, share);
	return 0;
memextent_reclaim:
	gunyah_error = gunyah_hypercall_memextent_donate(
		reclaim_flags(share, true), guest_extent->capid,
		host_extent->capid, pa, size);
	if (gunyah_error != GUNYAH_ERROR_OK) {
		pr_err("Failed to reclaim memory donation for guest address 0x%016llx: %d\n",
		       gpa, gunyah_error);
		rollback_err = gunyah_error_remap(gunyah_error);
		uncertain = true;
	}
platform_release:
	tmp = gunyah_rm_platform_reclaim_demand_page(ghvm->rm, ghvm->vmid,
						     access, folio);
	if (tmp) {
		pr_err("Platform failed to reclaim memory for guest address 0x%016llx: %d",
		       gpa, tmp);
		gunyah_mem_pool_notify_released(folio, gpa, share, tmp);
		mtree_erase(&ghvm->mm, gfn);
		return GUNYAH_RM_ERR_UNCERTAIN;
	}
	if (uncertain) {
		gunyah_mem_pool_notify_released(folio, gpa, share,
						rollback_err);
		mtree_erase(&ghvm->mm, gfn);
		return GUNYAH_RM_ERR_UNCERTAIN;
	}
reclaim_host:
	gunyah_folio_host_reclaim(folio);
	mtree_erase(&ghvm->mm, gfn);
	return ret;
}

static int __gunyah_vm_reclaim_folio_locked(struct gunyah_vm *ghvm, void *entry,
					    u64 gfn, const bool sync)
{
	u32 map_flags = BIT(GUNYAH_ADDRSPACE_MAP_FLAG_PARTIAL);
	struct gunyah_resource *guest_extent, *host_extent, *addrspace;
	enum gunyah_pagetable_access access;
	enum gunyah_error gunyah_error;
	struct folio *folio;
	bool write, share;
	phys_addr_t pa;
	size_t size;
	int ret;

	addrspace = __first_resource(&ghvm->addrspace_ticket);
	if (!addrspace)
		return -ENODEV;

	share = !!(xa_pointer_tag(entry) & SHARE_TAG);
	write = !!(xa_pointer_tag(entry) & WRITE_TAG);
	folio = xa_untag_pointer(entry);

	if (!sync)
		map_flags |= BIT(GUNYAH_ADDRSPACE_MAP_FLAG_NOSYNC);

	/* clang-format off */
	if (!ghvm->is_protected) {
		guest_extent = __first_resource(&ghvm->guest_paged_extent_ticket);
		host_extent = __first_resource(&ghvm->host_unprotected_extent_ticket);
		if (write)
			access = GUNYAH_PAGETABLE_ACCESS_RWX;
		else
			access = GUNYAH_PAGETABLE_ACCESS_RX;
	} else if (share) {
		guest_extent = __first_resource(&ghvm->guest_protected_shared_extent_ticket);
		host_extent = __first_resource(&ghvm->host_unprotected_extent_ticket);
		map_flags |= BIT(GUNYAH_ADDRSPACE_MAP_FLAG_VMMIO);
		if (write)
			access = GUNYAH_PAGETABLE_ACCESS_RW;
		else
			access = GUNYAH_PAGETABLE_ACCESS_R;
	} else {
		guest_extent = __first_resource(&ghvm->guest_paged_extent_ticket);
		host_extent = __first_resource(&ghvm->host_protected_extent_ticket);
		map_flags |= BIT(GUNYAH_ADDRSPACE_MAP_FLAG_PRIVATE);
		if (write)
			access = GUNYAH_PAGETABLE_ACCESS_RWX;
		else
			access = GUNYAH_PAGETABLE_ACCESS_RX;
	}
	/* clang-format on */

	pa = PFN_PHYS(folio_pfn(folio));
	size = folio_size(folio);

	gunyah_error = gunyah_hypercall_addrspace_unmap(addrspace->capid,
							guest_extent->capid,
							gunyah_gfn_to_gpa(gfn),
							map_flags, pa, size);
	if (gunyah_error != GUNYAH_ERROR_OK) {
		pr_err_ratelimited(
			"Failed to unmap guest address 0x%016llx: %d\n",
			gunyah_gfn_to_gpa(gfn), gunyah_error);
		ret = gunyah_error_remap(gunyah_error);
		goto err;
	}

	gunyah_error = gunyah_hypercall_memextent_donate(
		reclaim_flags(share, sync), guest_extent->capid,
		host_extent->capid, pa, size);
	if (gunyah_error != GUNYAH_ERROR_OK) {
		pr_err_ratelimited(
			"Failed to reclaim memory donation for guest address 0x%016llx: %d\n",
			gunyah_gfn_to_gpa(gfn), gunyah_error);
		ret = gunyah_error_remap(gunyah_error);
		goto err;
	}

	ret = gunyah_rm_platform_reclaim_demand_page(ghvm->rm, ghvm->vmid,
						     access, folio);
	if (ret) {
		pr_err_ratelimited(
			"Platform failed to reclaim memory for guest address 0x%016llx: %d",
			gunyah_gfn_to_gpa(gfn), ret);
		goto err;
	}

	BUG_ON(mtree_erase(&ghvm->mm, gfn) != entry);

	/*
	 * SCM ownership is back with the host and the stage-2 mapping is gone.
	 * Notify before dropping the last pin so the pool can enter RETURNING
	 * before its free path may see the folio.
	 */
	gunyah_mem_pool_notify_released(folio, gunyah_gfn_to_gpa(gfn), share,
					0);
	if (!ghvm->config_image_paged_cma) {
		unpin_user_page(folio_page(folio, 0));
		account_locked_vm(ghvm->mm_s, 1, false);
	}
	return 0;
err:
	gunyah_mem_pool_notify_released(folio, gunyah_gfn_to_gpa(gfn), share,
					ret);
	return ret;
}

int gunyah_vm_reclaim_folio(struct gunyah_vm *ghvm, u64 gfn, struct folio *folio)
{
	void *entry;

	entry = mtree_load(&ghvm->mm, gfn);
	if (!entry)
		return 0;

	if (folio != xa_untag_pointer(entry))
		return -EAGAIN;

	return __gunyah_vm_reclaim_folio_locked(ghvm, entry, gfn, true);
}

int gunyah_vm_reclaim_range(struct gunyah_vm *ghvm, u64 gfn, u64 nr)
{
	unsigned long next = gfn, g;
	u64 max_gfn;
	struct folio *folio;
	int ret, ret2 = 0;
	void *entry;
	bool sync;

	if (check_add_overflow(gfn, nr, &max_gfn))
		return -EOVERFLOW;

	mt_for_each(&ghvm->mm, entry, next, max_gfn) {
		folio = xa_untag_pointer(entry);
		g = next;
		sync = !mt_find_after(&ghvm->mm, &g, max_gfn);

		g = next - folio_nr_pages(folio);
		folio_get(folio);
		folio_lock(folio);
		if (mtree_load(&ghvm->mm, g) == entry)
			ret = __gunyah_vm_reclaim_folio_locked(ghvm, entry, g, sync);
		else
			ret = -EAGAIN;
		folio_unlock(folio);
		folio_put(folio);
		if (ret && ret2 != -EAGAIN)
			ret2 = ret;
	}

	return ret2;
}

int gunyah_vm_binding_alloc(struct gunyah_vm *ghvm,
			    struct gunyah_userspace_memory_region *region,
			    bool lend)
{
	struct gunyah_vm_binding *binding;
	u64 end;
	int ret = 0;

	if (!region->memory_size || !PAGE_ALIGNED(region->memory_size) ||
		!PAGE_ALIGNED(region->userspace_addr) ||
		!PAGE_ALIGNED(region->guest_phys_addr))
		return -EINVAL;

	if (check_add_overflow(region->guest_phys_addr, region->memory_size,
			       &end) ||
	    check_add_overflow(region->userspace_addr, region->memory_size,
			       &end))
		return -EOVERFLOW;

	binding = kzalloc(sizeof(*binding), GFP_KERNEL_ACCOUNT);
	if (!binding) {
		return -ENOMEM;
	}

	binding->mem_type = VM_MEM_USER;
	binding->userspace_addr = region->userspace_addr;
	binding->vm_parcel = NULL;
	binding->guest_phys_addr = region->guest_phys_addr;
	binding->size = region->memory_size;
	binding->flags = region->flags;
	binding->label = region->label;

	if (lend) {
		binding->share_type = VM_MEM_LEND;
	} else {
		binding->share_type = VM_MEM_SHARE;
	}
	down_write(&ghvm->bindings_lock);
	ret = mtree_insert_range(&ghvm->bindings,
				 gunyah_gpa_to_gfn(binding->guest_phys_addr),
				 gunyah_gpa_to_gfn(end - 1),
				 binding, GFP_KERNEL);

	if(ret != 0)
		kfree(binding);
	up_write(&ghvm->bindings_lock);

	return ret;
}

static int gunyah_gup_demand_page(struct gunyah_vm *ghvm, struct gunyah_vm_binding *b,
								u64 gpa, bool write)
{
	unsigned long gfn = gunyah_gpa_to_gfn(gpa);
	unsigned int gup_flags;
	u64 offset, start_gfn, bind_start, bind_end;
	int pinned, ret;
	struct page *page;
	struct folio *folio;

	if (write && !(b->flags & GUNYAH_MEM_ALLOW_WRITE))
		return -EPERM;
	gup_flags = FOLL_LONGTERM;
	if (b->flags & GUNYAH_MEM_ALLOW_WRITE)
		gup_flags |= FOLL_WRITE;

	offset =  (gunyah_gfn_to_gpa(gfn) - b->guest_phys_addr);

	ret = account_locked_vm(ghvm->mm_s, 1, true);
	if (ret)
		return ret;

	pinned = pin_user_pages_fast(b->userspace_addr + offset, 1,
					gup_flags, &page);

	if (pinned != 1) {
		ret = pinned ? pinned : -EFAULT;
		goto unlock_page;
	}

	folio = page_folio(page);

	if (!folio_test_swapbacked(folio)) {
		ret = -EIO;
		goto unpin_page;
	}

	if (folio_page_idx(folio, page) > gfn) {
		ret = -EINVAL;
		goto unpin_page;
	}
	start_gfn = gfn - folio_page_idx(folio, page);
	bind_start = gunyah_gpa_to_gfn(b->guest_phys_addr);
	bind_end = gunyah_gpa_to_gfn(b->guest_phys_addr + b->size);
	if (start_gfn < bind_start ||
	    folio_nr_pages(folio) > bind_end - start_gfn) {
		ret = -EINVAL;
		goto unpin_page;
	}

	folio_lock(folio);
	ret = gunyah_vm_provide_folio(ghvm, folio, start_gfn,
				      !(b->share_type == VM_MEM_LEND),
				      !!(b->flags & GUNYAH_MEM_ALLOW_WRITE));
	folio_unlock(folio);
	if (ret) {
		if (ret != -EAGAIN)
			pr_err_ratelimited(
				"Failed to provide folio for guest addr: %016llx: %d\n",
				gpa, ret);
		if (ret == GUNYAH_RM_ERR_UNCERTAIN) {
			/*
			 * The folio may still be owned by RM/hypervisor. Keep the
			 * GUP pin and locked_vm accounting in place (ERROR_HOLD)
			 * instead of unpinning and handing it back to the host.
			 */
			pr_err_ratelimited(
				"Uncertain Gunyah ownership for guest addr: %016llx; holding page pinned\n",
				gpa);
			return ret;
		}
		goto unpin_page;
	}
	return ret;

unpin_page:
	unpin_user_page(page);
unlock_page:
	account_locked_vm(ghvm->mm_s, 1, false);
	return ret;
}

int gunyah_demand_page(struct gunyah_vm *ghvm, u64 gpa, bool write)
{
	unsigned long gfn = gunyah_gpa_to_gfn(gpa);
	struct gunyah_vm_binding *b;
	int ret;

	down_read(&ghvm->bindings_lock);
	b = mtree_load(&ghvm->bindings, gfn);
	if (!b) {
		ret = -ENOENT;
		goto unlock;
	}

	if (b->mem_type == VM_MEM_CMA) {
		dev_warn(ghvm->parent, "Demand paging of CMA mem not supported\n");
		ret = -EOPNOTSUPP;
	} else {
		ret = gunyah_gup_demand_page(ghvm, b, gpa, write);
	}

unlock:
	up_read(&ghvm->bindings_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(gunyah_demand_page);

static int gunyah_gup_share_parcel(struct gunyah_vm *ghvm,
			struct gunyah_vm_parcel *vm_parcel,
			struct gunyah_vm_binding *b, u64 *gfn, u64 *nr)
{
	struct gunyah_rm_mem_parcel *parcel = &vm_parcel->parcel;
	struct page **pages;
	unsigned long i, entries, entry_size, remaining;
	u64 parcel_start, parcel_pages, offset, length;
	u64 bind_start, bind_end;
	unsigned int gup_flags;
	struct folio *folio;
	unsigned long prev_pfn;
	int pinned, ret;

	if (!*nr || gunyah_gfn_to_gpa(*gfn) < b->guest_phys_addr)
		return -EINVAL;
	offset = gunyah_gfn_to_gpa(*gfn) - b->guest_phys_addr;
	if (check_mul_overflow((u64)*nr, (u64)PAGE_SIZE, &length) ||
	    offset >= b->size || length > b->size - offset)
		return -EINVAL;
	bind_start = gunyah_gpa_to_gfn(b->guest_phys_addr);
	bind_end = gunyah_gpa_to_gfn(b->guest_phys_addr + b->size);
	pages = kcalloc(*nr, sizeof(*pages), GFP_KERNEL_ACCOUNT);
	if (!pages)
		return -ENOMEM;

	gup_flags = FOLL_LONGTERM;
	if (b->flags & GUNYAH_MEM_ALLOW_WRITE)
		gup_flags |= FOLL_WRITE;

	pinned = pin_user_pages_fast(b->userspace_addr + offset, *nr,
			gup_flags, pages);
	if (pinned < 0) {
		ret = pinned;
		goto free_pages;
	} else if (pinned != *nr) {
		ret = -EFAULT;
		goto unpin_all;
	}

	ret = account_locked_vm(ghvm->mm_s, pinned, true);
	if (ret)
		goto unpin_all;
	remaining = pinned;

	/* overallocate & assume no large folios */
	parcel->mem_entries = kcalloc(pinned, sizeof(parcel->mem_entries[0]),
					GFP_KERNEL_ACCOUNT);
	if (!parcel->mem_entries) {
		ret = -ENOMEM;
		goto unaccount_remaining;
	}

	folio = page_folio(pages[0]);
	if (folio_page_idx(folio, pages[0]) > *gfn) {
		ret = -EINVAL;
		goto free_mem_entries;
	}
	parcel_start = *gfn - folio_page_idx(folio, pages[0]);
	parcel_pages = folio_nr_pages(folio);
	if (parcel_start < bind_start ||
	    parcel_pages > bind_end - parcel_start) {
		ret = -EINVAL;
		goto free_mem_entries;
	}
	parcel->mem_entries[0].phys_addr = cpu_to_le64(PFN_PHYS(folio_pfn(folio)));
	entry_size = folio_size(folio);
	entries = 0;
	prev_pfn = page_to_pfn(pages[0]);

	for (i = 1; i < pinned; i++) {
		unsigned long pfn = page_to_pfn(pages[i]);

		folio = page_folio(pages[i]);
		if (pages[i] != folio_page(folio, 0)) {
			/*
			 * Only the head page of each folio stays pinned.  Drop
			 * the tail-page pin now and clear the slot so failure
			 * rollback never unpins it a second time.
			 */
			unpin_user_page(pages[i]);
			account_locked_vm(ghvm->mm_s, 1, false);
			pages[i] = NULL;
			remaining--;
		} else if (prev_pfn + 1 == pfn) {
			entry_size += folio_size(folio);
			parcel_pages += folio_nr_pages(folio);
		} else {
			parcel->mem_entries[entries].size = cpu_to_le64(entry_size);
			entries++;
			parcel->mem_entries[entries].phys_addr =
				cpu_to_le64(PFN_PHYS(folio_pfn(folio)));
			entry_size = folio_size(folio);
			parcel_pages += folio_nr_pages(folio);
		}
		prev_pfn = pfn;
	}
	parcel->mem_entries[entries].size = cpu_to_le64(entry_size);
	parcel->n_mem_entries = entries + 1;
	if (parcel_pages > bind_end - parcel_start) {
		ret = -EINVAL;
		goto free_mem_entries;
	}
	ret = gunyah_rm_mem_share(ghvm->rm, parcel);
	if (ret) {
		if (ret == GUNYAH_RM_ERR_UNCERTAIN) {
			gunyah_mem_pool_notify_parcel(parcel, ghvm->vmid, false,
						      ret);
			pr_err("Gunyah memory ownership uncertain after share failure; keeping %lu pages pinned\n",
			       remaining);
			kfree(parcel->mem_entries);
			parcel->mem_entries = NULL;
			parcel->n_mem_entries = 0;
			kfree(pages);
			return ret;
		}
		/* Rollback confirmed: return pages to the host state. */
		gunyah_mem_pool_notify_parcel(parcel, ghvm->vmid, false, 0);
		goto free_mem_entries;
	}
	gunyah_mem_pool_notify_parcel(parcel, ghvm->vmid, true, 0);

	*gfn = parcel_start;
	*nr = parcel_pages;
	vm_parcel->start = *gfn;
	vm_parcel->pages = *nr;
	b->vm_parcel = vm_parcel;
	kfree(pages);
	return 0;

free_mem_entries:
	kfree(parcel->mem_entries);
	parcel->mem_entries = NULL;
	parcel->n_mem_entries = 0;
	account_locked_vm(ghvm->mm_s, remaining, false);
	for (i = 0; i < pinned; i++)
		if (pages[i])
			unpin_user_page(pages[i]);
	kfree(pages);
	return ret;
unaccount_remaining:
	account_locked_vm(ghvm->mm_s, remaining, false);
unpin_all:
	for (i = 0; i < pinned; i++)
		if (pages[i])
			unpin_user_page(pages[i]);
free_pages:
	kfree(pages);
	return ret;
}

int gunyah_share_parcel(struct gunyah_vm *ghvm, struct gunyah_vm_parcel *vm_parcel,
			     u64 *gfn, u64 *nr)
{
	struct gunyah_rm_mem_parcel *parcel = &vm_parcel->parcel;
	struct gunyah_vm_binding *b;
	bool lend;
	u16 vmid;
	int ret;

	if (!*nr)
		return -EINVAL;

	down_write(&ghvm->bindings_lock);
	b = mtree_load(&ghvm->bindings, *gfn);
	if (!b) {
		ret = -ENOENT;
		goto unlock;
	}

	parcel->mem_handle = GUNYAH_MEM_HANDLE_INVAL;
	if (b->share_type == VM_MEM_LEND) {
		parcel->n_acl_entries = 1;
		lend = true;
	} else {
		lend = false;
		parcel->n_acl_entries = 2;
		parcel->label = b->label;
	}
	parcel->acl_entries = kcalloc(parcel->n_acl_entries,
				      sizeof(*parcel->acl_entries), GFP_KERNEL);
	if (!parcel->acl_entries) {
		ret = -ENOMEM;
		goto unlock;
	}

	/* acl_entries[0].vmid will be this VM's vmid. We'll fill it when the
	 * VM is starting and we know the VM's vmid.
	 */
	parcel->acl_entries[0].vmid = cpu_to_le16(ghvm->vmid);
	if (b->flags & GUNYAH_MEM_ALLOW_READ)
		parcel->acl_entries[0].perms |= GUNYAH_RM_ACL_R;
	if (b->flags & GUNYAH_MEM_ALLOW_WRITE)
		parcel->acl_entries[0].perms |= GUNYAH_RM_ACL_W;
	if (b->flags & GUNYAH_MEM_ALLOW_EXEC)
		parcel->acl_entries[0].perms |= GUNYAH_RM_ACL_X;

	if (!lend) {
		ret = gunyah_rm_get_vmid(ghvm->rm, &vmid);
		if (ret)
			goto free_acl;

		parcel->acl_entries[1].vmid = cpu_to_le16(vmid);
		/* Host assumed to have all these permissions. Gunyah will not
		* grant new permissions if host actually had less than RWX
		*/
		parcel->acl_entries[1].perms = GUNYAH_RM_ACL_R | GUNYAH_RM_ACL_W | GUNYAH_RM_ACL_X;
	}

	if (b->mem_type == VM_MEM_CMA) {
		ret = gunyah_cma_share_parcel(ghvm, vm_parcel, b, gfn, nr);
		if (ret) {
			dev_warn(ghvm->parent, "Failed to share CMA memory: %d\n", ret);
			goto free_acl;
		}
	} else {
		ret = gunyah_gup_share_parcel(ghvm, vm_parcel, b, gfn, nr);
		if (ret) {
			dev_warn(ghvm->parent, "Failed to share GUP memory: %d\n", ret);
			goto free_acl;
		}
	}
	goto unlock;

free_acl:
	kfree(parcel->acl_entries);
	parcel->acl_entries = NULL;
unlock:
	up_write(&ghvm->bindings_lock);
	return ret;
}

int gunyah_vm_set_protected(struct gunyah_vm *ghvm)
{
	struct gunyah_vm_binding *b;

	down_read(&ghvm->bindings_lock);
	b = mtree_load(&ghvm->bindings, ghvm->config_image.parcel.start);
	if (!b) {
		up_read(&ghvm->bindings_lock);
		return -ENOENT;
	}

	/*
	 * If the Image parcel also called the primary parcel is lent, then the VM is
	 * considered to be a protected VM.
	 */
	ghvm->is_protected = b->share_type == VM_MEM_LEND;
	up_read(&ghvm->bindings_lock);

	if (!ghvm->is_protected && !gunyah_allow_unprotected) {
		dev_warn(ghvm->parent,
			 "refusing unprotected VM: the image parcel is shared; load with allow_unprotected=1 on firmware whose RM accepts it\n");
		return -EOPNOTSUPP;
	}
	return 0;
}


static int gunyah_gup_reclaim_parcel(struct gunyah_vm *ghvm,
		struct gunyah_vm_parcel *vm_parcel, struct gunyah_vm_binding *b)
{
	struct gunyah_rm_mem_parcel *parcel = &vm_parcel->parcel;
	struct gunyah_rm_mem_entry *entry;
	struct folio *folio;
	pgoff_t i;
	int ret;

	if (parcel->mem_handle == GUNYAH_MEM_HANDLE_INVAL)
		return 0;

	ret = gunyah_rm_mem_reclaim(ghvm->rm, parcel);
	if (ret) {
		dev_err(ghvm->parent, "Failed to reclaim parcel: %d\n",
			ret);
		gunyah_mem_pool_notify_parcel(parcel, ghvm->vmid, false, ret);
		/* We can't reclaim the pages -- hold onto the pages
		 * forever because we don't know what state the memory
		 * is in
		 */
		return ret;
	}
	gunyah_mem_pool_notify_parcel(parcel, ghvm->vmid, false, 0);

	for (i = 0; i < parcel->n_mem_entries; i++) {
		u64 addr, size;

		entry = &parcel->mem_entries[i];
		addr = le64_to_cpu(entry->phys_addr);
		size = le64_to_cpu(entry->size);
		/*
		 * gunyah_gup_share_parcel() merges physically contiguous
		 * folios (and 4K pages) into one mem entry while keeping one
		 * pin per folio head.  Unpin every folio covered by the entry,
		 * not just the first one.
		 */
		while (size) {
			size_t fsize;

			folio = pfn_folio(PHYS_PFN(addr));
			fsize = folio_size(folio);
			if (WARN_ON_ONCE(!fsize || fsize > size))
				break;

			if (folio_test_private(folio))
				gunyah_folio_host_reclaim(folio);

			unpin_user_page(folio_page(folio, 0));
			account_locked_vm(ghvm->mm_s, 1, false);
			addr += fsize;
			size -= fsize;
		}
	}

	parcel->mem_handle = GUNYAH_MEM_HANDLE_INVAL;
	kfree(parcel->mem_entries);
	kfree(parcel->acl_entries);
	vm_parcel->start = 0;
	vm_parcel->pages = 0;
	b->vm_parcel = NULL;
	return ret;
}

static int gunyah_reclaim_parcel(struct gunyah_vm *ghvm,
			    struct gunyah_vm_parcel *vm_parcel)
{
	struct gunyah_vm_binding *b;
	int ret;

	down_write(&ghvm->bindings_lock);
	b = mtree_load(&ghvm->bindings, vm_parcel->start);
	if (!b) {
		ret = -ENOENT;
		goto unlock;
	}

	if (b->mem_type == VM_MEM_CMA)
		ret = gunyah_cma_reclaim_parcel(ghvm, vm_parcel, b);
	else
		ret = gunyah_gup_reclaim_parcel(ghvm, vm_parcel, b);

unlock:
	up_write(&ghvm->bindings_lock);
	return ret;
}

/*
 * After VM_INIT, RM has converted the image (DTB) parcel into a paged
 * extent, so MEM_RECLAIM on it returns MEM_INUSE.  Normally
 * gunyah_generic_pre_vm_start() moves its folios into ghvm->mm and
 * __gunyah_vm_put() reclaims them through the per-folio unmap/donate/SCM
 * path.  If start fails before that conversion, quarantine the parcel:
 * keep the GUP pins and locked_vm accounting, notify the pool that the
 * ownership is uncertain, and drop the stale parcel state so the teardown
 * path does not issue a doomed MEM_RECLAIM.
 */
void gunyah_quarantine_paged_image_parcel(struct gunyah_vm *ghvm)
{
	struct gunyah_vm_binding *b;

	if (!ghvm->config_image_paged_at_rm)
		return;

	down_write(&ghvm->bindings_lock);
	b = mtree_load(&ghvm->bindings, ghvm->config_image.parcel.start);
	if (!b || b->vm_parcel != &ghvm->config_image.parcel) {
		up_write(&ghvm->bindings_lock);
		return;
	}

	if (b->vm_parcel->parcel.mem_handle == GUNYAH_MEM_HANDLE_INVAL) {
		b->vm_parcel = NULL;
		up_write(&ghvm->bindings_lock);
		return;
	}

	dev_warn(ghvm->parent,
		 "VM %u: image parcel %u became paged at VM_INIT but was not converted before start failure; holding its pages pinned\n",
		 ghvm->vmid, b->vm_parcel->parcel.mem_handle);
	gunyah_mem_pool_notify_parcel(&b->vm_parcel->parcel, ghvm->vmid, false,
				      GUNYAH_RM_ERR_UNCERTAIN);
	kfree(b->vm_parcel->parcel.mem_entries);
	b->vm_parcel->parcel.mem_entries = NULL;
	b->vm_parcel->parcel.n_mem_entries = 0;
	kfree(b->vm_parcel->parcel.acl_entries);
	b->vm_parcel->parcel.acl_entries = NULL;
	b->vm_parcel->parcel.n_acl_entries = 0;
	b->vm_parcel->parcel.mem_handle = GUNYAH_MEM_HANDLE_INVAL;
	b->vm_parcel = NULL;
	up_write(&ghvm->bindings_lock);
}

int gunyah_reclaim_parcels(struct gunyah_vm *ghvm, u64 start_gfn,
							u64 end_gfn)
{
	unsigned long gfn = start_gfn;
	struct gunyah_vm_binding *b;
	int ret, ret2 = 0;

	mt_for_each(&ghvm->bindings, b, gfn, end_gfn) {
		if (!b->vm_parcel)
			continue;
		ret = gunyah_reclaim_parcel(ghvm, b->vm_parcel);
		if (ret)
			ret2 = ret;
	}

	return ret2;
}

int gunyah_reclaim_fw_parcel(struct gunyah_vm *ghvm, u32 mem_handle)
{
	if (ghvm->fw.parcel.parcel.mem_handle != mem_handle)
		return -EINVAL;

	return gunyah_reclaim_parcel(ghvm, &ghvm->fw.parcel);
}
EXPORT_SYMBOL_GPL(gunyah_reclaim_fw_parcel);

/*
 * gunyah_share_range_as_parcels() - Share all bindings as parcels from start_gfn to end_gfn
 * @ghvm - The gunyah vm
 * @start_gfn: Start guest page number
 * @end_gfn: Last guest page number
 * @parcels: Array of parcels allocated.
 *
 * Use ULONG_MAX as the end_gfn to share all the bindings of the VM
 * provided enough space for parcels is present.
 * Caller is responsible to free the parcels when parcels are done
 * being used.
 */
int gunyah_share_range_as_parcels(struct gunyah_vm *ghvm, u64 start_gfn,
				u64 end_gfn, struct gunyah_vm_parcel **parcels)
{
	struct gunyah_vm_binding *b, **bindings;
	unsigned long gfn;
	u32 count = 0, n, i;
	int ret = 0;

	/*
	 * Snapshot the bindings under bindings_lock so a concurrent
	 * GH_VM_SET_USER_MEM_REGION cannot invalidate the array size while
	 * the parcels are created. Bindings are only freed on VM teardown,
	 * which cannot race a caller holding a VM reference.
	 */
	down_read(&ghvm->bindings_lock);
	n = 0;
	gfn = start_gfn;
	mt_for_each(&ghvm->bindings, b, gfn, end_gfn) {
		if (!gunyah_vm_skip_eager_binding(ghvm, b))
			n++;
	}
	if (!n) {
		up_read(&ghvm->bindings_lock);
		*parcels = NULL;
		return 0;
	}
	bindings = kcalloc(n, sizeof(*bindings), GFP_KERNEL);
	if (!bindings) {
		up_read(&ghvm->bindings_lock);
		return -ENOMEM;
	}
	gfn = start_gfn;
	mt_for_each(&ghvm->bindings, b, gfn, end_gfn) {
		if (count == n)
			break;
		if (gunyah_vm_skip_eager_binding(ghvm, b))
			continue;
		bindings[count++] = b;
	}
	up_read(&ghvm->bindings_lock);

	if (!count) {
		kfree(bindings);
		*parcels = NULL;
		return 0;
	}

	*parcels = kcalloc(count, sizeof(**parcels), GFP_KERNEL);
	if (!*parcels) {
		kfree(bindings);
		return -ENOMEM;
	}

	for (i = 0; i < count; i++) {
		u64 parcel_start = bindings[i]->guest_phys_addr >> PAGE_SHIFT;
		u64 parcel_pages = bindings[i]->size >> PAGE_SHIFT;

		ret = gunyah_share_parcel(ghvm, &(*parcels)[i],
					  &parcel_start, &parcel_pages);
		if (ret) {
			dev_err(ghvm->parent, "Failed to share parcel of %llx: %d\n",
				parcel_start, ret);
			while (i--) {
				int ret_err;

				if ((*parcels)[i].parcel.mem_handle ==
				    GUNYAH_MEM_HANDLE_INVAL)
					continue;
				ret_err = gunyah_reclaim_parcel(ghvm, &(*parcels)[i]);
				if (ret_err)
					dev_err(ghvm->parent,
						"Failed to reclaim parcel: %d, memory will leak\n",
						ret_err);
			}
			kfree(*parcels);
			*parcels = NULL;
			break;
		}
	}
	kfree(bindings);
	return ret;
}
EXPORT_SYMBOL_GPL(gunyah_share_range_as_parcels);

int gunyah_setup_demand_paging(struct gunyah_vm *ghvm, u64 start_gfn,
				u64 end_gfn)
{
	struct gunyah_rm_mem_entry *entries;
	unsigned long gfn = start_gfn;
	struct gunyah_vm_binding *b;
	u32 count = 0, i;
	int ret = 0;

	down_read(&ghvm->bindings_lock);
	if (ghvm->is_protected) {
		mt_for_each(&ghvm->bindings, b, gfn, end_gfn)
			if (b->share_type == VM_MEM_LEND &&
				!gunyah_vm_is_fw_binding(ghvm, b))
				count++;
	} else {
		mt_for_each(&ghvm->bindings, b, gfn, end_gfn)
			if (!gunyah_vm_is_fw_binding(ghvm, b))
				count++;
	}

	if (!count)
		goto out;

	entries = kcalloc(count, sizeof(*entries), GFP_KERNEL);
	if (!entries) {
		ret = -ENOMEM;
		goto out;
	}

	gfn = start_gfn;
	i = 0;
	mt_for_each(&ghvm->bindings, b, gfn, end_gfn) {
		if (ghvm->is_protected) {
			if (b->share_type != VM_MEM_LEND ||
				gunyah_vm_is_fw_binding(ghvm, b))
				continue;
		} else {
			if (gunyah_vm_is_fw_binding(ghvm, b))
				continue;
		}

		entries[i].phys_addr = cpu_to_le64(b->guest_phys_addr);
		entries[i].size = cpu_to_le64(b->size);
		if (++i == count)
			break;
	}

	ret = gunyah_rm_vm_set_demand_paging(ghvm->rm, ghvm->vmid, i, entries);
	kfree(entries);
out:
	up_read(&ghvm->bindings_lock);
	return ret;
}
