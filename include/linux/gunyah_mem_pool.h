/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Gunyah host memory-pool lifecycle hooks.
 *
 * The in-tree 2MiB hugepage pool (CONFIG_YLP_HUGEPAGE_POOL) supplies
 * order-9 folios to shmem allocations made by a VMM (crosvm/DroidVM).  Those
 * folios can later be committed to the Gunyah resource manager by the
 * demand-paging path (MEMEXTENT_DONATE + ADDRSPACE_MAP) or by an eager
 * parcel (MEM_LEND / MEM_SHARE).  The pool needs to know when a folio it
 * handed out is actually owned by the resource manager, and when ownership
 * comes back to the host, so that it never reclaims or reuses a folio that
 * is still mapped into a protected VM.
 *
 * The pool state machine maps these events onto:
 *   GUNYAH_MEM_POOL_FREE        - idle pool slot (folio not handed out)
 *   GUNYAH_MEM_POOL_RESERVED    - handed to a consumer allocation, host-owned
 *   GUNYAH_MEM_POOL_LENT        - private LEND, RM/SCM owns the folio
 *   GUNYAH_MEM_POOL_SHARED      - SHARE, RM/SCM has a stage-2 mapping too
 *   GUNYAH_MEM_POOL_RETURNING   - unmap/donate-back/SCM reclaim succeeded,
 *                                 Gunyah is about to unpin; wait for the last
 *                                 consumer reference before reclaiming
 *   GUNYAH_MEM_POOL_SYSTEM      - released back to the buddy allocator
 *   GUNYAH_MEM_POOL_ERROR_HOLD  - ownership uncertain (SCM/RM rollback failed);
 *                                 never reclaim or hand out again until reboot
 *
 * Callbacks run in process context while Gunyah may hold the folio lock,
 * ghvm->bindings_lock or an RCU read-side critical section.  They must not
 * sleep, allocate with GFP_KERNEL, or lock the folio/bindings again.  The
 * folio pointer is valid for the duration of the callback; after
 * folio_released() the caller may drop the last pin, so the pool must not
 * dereference page contents through a retained pointer.
 */
#ifndef _LINUX_GUNYAH_MEM_POOL_H
#define _LINUX_GUNYAH_MEM_POOL_H

#include <linux/kconfig.h>
#include <linux/types.h>

struct folio;

/**
 * enum gunyah_mem_pool_state - Pool/LEND lifecycle states
 * @GUNYAH_MEM_POOL_FREE: folio is idle in the pool; only state a shrinker
 *                        may reclaim.
 * @GUNYAH_MEM_POOL_RESERVED: folio was handed to a consumer allocation (for
 *                        example crosvm's shmem memfd) but RM does not own it.
 * @GUNYAH_MEM_POOL_LENT: private LEND folio: SCM ownership moved to the
 *                        RM-managed VMID and stage-2 mapped to the guest.
 * @GUNYAH_MEM_POOL_SHARED: SHARE folio: host keeps access and RM/guest have a
 *                        stage-2 mapping; still not reclaimable or splittable.
 * @GUNYAH_MEM_POOL_RETURNING: Gunyah unmapped and returned SCM ownership to
 *                        the host and is about to/just did unpin it; waiting
 *                        for the last consumer reference to be dropped.
 * @GUNYAH_MEM_POOL_SYSTEM: folio was released back to the buddy allocator.
 * @GUNYAH_MEM_POOL_ERROR_HOLD: ownership is uncertain (RM/SCM rollback failed);
 *                        never reclaim, never hand out again until reboot.
 */
enum gunyah_mem_pool_state {
	GUNYAH_MEM_POOL_FREE = 0,
	GUNYAH_MEM_POOL_RESERVED,
	GUNYAH_MEM_POOL_LENT,
	GUNYAH_MEM_POOL_SHARED,
	GUNYAH_MEM_POOL_RETURNING,
	GUNYAH_MEM_POOL_SYSTEM,
	GUNYAH_MEM_POOL_ERROR_HOLD,
};

/**
 * struct gunyah_mem_pool_ops - Pool notification callbacks
 * @folio_owned: Called after Gunyah has transferred ownership to RM (SCM
 *               assign_mem) and successfully mapped/donated the folio into
 *               the VM (MEMEXTENT_DONATE + ADDRSPACE_MAP, or RM MEM_LEND/
 *               MEM_SHARE for an eager parcel). @shared is true for SHARE,
 *               false for private LEND. @gpa is the guest physical address of
 *               the folio start; it is 0 for eager-parcel paths where only
 *               the PFN is known.
 * @folio_released: Called when Gunyah has unmapped the folio, returned SCM
 *               ownership to the host and is about to unpin it. @err == 0
 *               means the transition succeeded; @err != 0 means a rollback
 *               failed and the folio must be treated as ERROR_HOLD. Called
 *               before unpin_user_page() so the pool can move the folio to
 *               RETURNING before the last reference can be dropped.
 */
struct gunyah_mem_pool_ops {
	void (*folio_owned)(struct folio *folio, u64 gpa, u16 vmid, bool shared);
	void (*folio_released)(struct folio *folio, u64 gpa, bool shared, int err);
};

int gunyah_mem_pool_register_ops(const struct gunyah_mem_pool_ops *ops);
void gunyah_mem_pool_unregister_ops(const struct gunyah_mem_pool_ops *ops);

#if IS_ENABLED(CONFIG_GUNYAH)
/*
 * True while any Gunyah VM file is still open, including teardown.  Used by
 * the pool suspend guard to refuse s2idle with an active VM.
 */
bool gunyah_vm_any_active(void);
#else
static inline bool gunyah_vm_any_active(void)
{
	return false;
}
#endif

#endif /* _LINUX_GUNYAH_MEM_POOL_H */
