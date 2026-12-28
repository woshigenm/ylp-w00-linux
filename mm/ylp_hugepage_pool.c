// SPDX-License-Identifier: GPL-2.0-only
/*
 * YLP-W00 in-tree 2MiB hugepage pool for frozen order-9 allocations.
 *
 * The pool owns a bounded set of physically contiguous 2MiB (order-9) ranges
 * taken out of the buddy allocator through the 7.4 frozen page allocator
 * (__alloc_frozen_pages_noprof() with __GFP_COMP).  While parked in the pool
 * a range is kept in the exact state in which free_pages_prepare() leaves a
 * page: not in buddy/PCP, not on LRU, not mapped, not charged to memcg and
 * with refcount 0.  On checkout the exact 7.4 prep_new_page() sequence is
 * re-run (post_alloc_hook() + prep_compound_page() + clear_page_pfmemalloc())
 * so the caller receives the same frozen order-9 compound page that
 * __alloc_frozen_pages_noprof() would have returned from buddy; the caller
 * then performs set_page_refcounted()/folio_ref_unfreeze() at its normal
 * point.
 *
 * When a pool page is later freed it passes through the normal 7.4 folio
 * release path (page_cache_release()/folio_unqueue_deferred_split()/
 * mem_cgroup_uncharge() in __folio_put(), then __free_pages_prepare() in
 * the page allocator).  Only after __free_pages_prepare() succeeded does
 * ylp_hp_reclaim_frozen_page() park the prepared page back or disown it when
 * the order-9 compound was split (in which case the normal free path
 * continues).  No pool shrinker ever touches an in-flight page.
 */
#define pr_fmt(fmt) "ylp_hugepage_pool: " fmt

#include <linux/init.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/kernel.h>
#include <linux/kconfig.h>
#include <linux/mm.h>
#include <linux/gfp.h>
#include <linux/mmzone.h>
#include <linux/page-flags.h>
#include <linux/pageblock-flags.h>
#include <linux/page-isolation.h>
#include <linux/highmem.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/mutex.h>
#include <linux/sched.h>
#include <linux/signal.h>
#include <linux/sysfs.h>
#include <linux/kobject.h>
#include <linux/shrinker.h>
#include <linux/string.h>
#include <linux/kstrtox.h>
#include <linux/hash.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/suspend.h>
#include <linux/uaccess.h>
#include <linux/ylp_hugepage_pool.h>

#include "internal.h"
#include "page_alloc.h"

#if MAX_PAGE_ORDER < YLP_HP_ORDER
#error "YLP_HUGEPAGE_POOL needs MAX_PAGE_ORDER >= 9"
#endif

#define YLP_SLOT_NIL		(~0U)
#define YLP_MAX_SLOTS_LIMIT	16384U
#define YLP_DEFAULT_MAX_SLOTS	2048U

enum ylp_slot_state {
	YLP_SLOT_FREE = 0,
	YLP_SLOT_AVAIL,
	YLP_SLOT_INFLIGHT,
};

struct ylp_hp_slot {
	unsigned long pfn_base;
	int node;
	u8 state;
	u8 gstate;
	u16 vmid;
	u64 gpa;
	u32 owners;
	bool shared;
	u32 prev;
	u32 next;
};

static struct ylp_hp_slot *ylp_slots;
static u32 *ylp_hash;
static unsigned int ylp_hash_bits;
static unsigned int ylp_hash_mask;
static unsigned int ylp_max_slots = YLP_DEFAULT_MAX_SLOTS;
static unsigned int ylp_target_pages;
static int ylp_owner_tgid;
static bool ylp_enabled;
static bool ylp_shrinkable;
static bool ylp_ready;

static DEFINE_SPINLOCK(ylp_lock);
static DEFINE_MUTEX(ylp_mutex);

static unsigned long ylp_total;
static unsigned long ylp_avail;
static unsigned long ylp_inflight;
static u32 ylp_avail_head = YLP_SLOT_NIL;
static u32 ylp_avail_tail = YLP_SLOT_NIL;
static u32 ylp_free_head = YLP_SLOT_NIL;

static unsigned long ylp_stat_served;
static unsigned long ylp_stat_reclaimed;
static unsigned long ylp_stat_retired;
static unsigned long ylp_stat_disowned_split;
static unsigned long ylp_stat_disowned_unexpected;
static unsigned long ylp_stat_bad_state;
static unsigned long ylp_stat_reserve_fail;
static unsigned long ylp_stat_prep_fail;
static unsigned long ylp_stat_owned;
static unsigned long ylp_stat_released;
static unsigned long ylp_stat_error_hold;
static unsigned long ylp_stat_unreleased_owned;
/* Kept in stats for sysfs ABI compatibility; held pages no longer free. */
static unsigned long ylp_stat_error_hold_freed;
static unsigned long ylp_stat_error_hold_held;
static unsigned long ylp_stat_suspend_refused_vm;
static unsigned long ylp_stat_suspend_refused_pool;

static struct kobject *ylp_kobj;
static struct shrinker *ylp_shrinker;

module_param_named(max_slots, ylp_max_slots, uint, 0444);
MODULE_PARM_DESC(max_slots, "maximum number of 2MiB slots the pool can own");
module_param_named(target_pages, ylp_target_pages, uint, 0444);
MODULE_PARM_DESC(target_pages, "boot-time pool target in 2MiB slots");
module_param_named(owner_tgid, ylp_owner_tgid, int, 0444);
MODULE_PARM_DESC(owner_tgid, "tgid allowed to take pool pages (0 = any task)");
module_param_named(enabled, ylp_enabled, bool, 0444);
MODULE_PARM_DESC(enabled, "enable serving pool pages to order-9 frozen allocations");
module_param_named(shrinkable, ylp_shrinkable, bool, 0444);
MODULE_PARM_DESC(shrinkable, "let the shrinker reclaim idle pool pages");

static unsigned int ylp_hash_pos(unsigned long pfn_base)
{
	u64 key = pfn_base >> YLP_HP_ORDER;

	return (unsigned int)hash_64(key, ylp_hash_bits) & ylp_hash_mask;
}

static int ylp_hash_lookup_locked(unsigned long pfn_base)
{
	unsigned int pos = ylp_hash_pos(pfn_base);

	while (ylp_hash[pos]) {
		u32 idx = ylp_hash[pos] - 1;
		struct ylp_hp_slot *slot = &ylp_slots[idx];

		if (slot->pfn_base == pfn_base)
			return idx;
		pos = (pos + 1) & ylp_hash_mask;
	}

	return -1;
}

static void ylp_hash_insert_locked(u32 idx)
{
	unsigned int pos = ylp_hash_pos(ylp_slots[idx].pfn_base);

	while (ylp_hash[pos])
		pos = (pos + 1) & ylp_hash_mask;
	ylp_hash[pos] = idx + 1;
}

static void ylp_hash_remove_locked(u32 idx)
{
	unsigned int pos = ylp_hash_pos(ylp_slots[idx].pfn_base);

	while (ylp_hash[pos] && ylp_hash[pos] != idx + 1)
		pos = (pos + 1) & ylp_hash_mask;
	if (!ylp_hash[pos])
		return;

	ylp_hash[pos] = 0;
	pos = (pos + 1) & ylp_hash_mask;
	while (ylp_hash[pos]) {
		u32 moved = ylp_hash[pos] - 1;

		ylp_hash[pos] = 0;
		ylp_hash_insert_locked(moved);
		pos = (pos + 1) & ylp_hash_mask;
	}
}

static void ylp_avail_push_locked(u32 idx)
{
	struct ylp_hp_slot *slot = &ylp_slots[idx];

	slot->prev = ylp_avail_tail;
	slot->next = YLP_SLOT_NIL;
	if (ylp_avail_tail != YLP_SLOT_NIL)
		ylp_slots[ylp_avail_tail].next = idx;
	else
		ylp_avail_head = idx;
	ylp_avail_tail = idx;
	ylp_avail++;
}

static u32 ylp_avail_pop_locked(void)
{
	u32 idx = ylp_avail_head;
	struct ylp_hp_slot *slot;

	if (idx == YLP_SLOT_NIL)
		return YLP_SLOT_NIL;

	slot = &ylp_slots[idx];
	ylp_avail_head = slot->next;
	if (ylp_avail_head != YLP_SLOT_NIL)
		ylp_slots[ylp_avail_head].prev = YLP_SLOT_NIL;
	else
		ylp_avail_tail = YLP_SLOT_NIL;
	slot->prev = YLP_SLOT_NIL;
	slot->next = YLP_SLOT_NIL;
	ylp_avail--;
	return idx;
}

static void ylp_avail_remove_locked(u32 idx)
{
	struct ylp_hp_slot *slot = &ylp_slots[idx];

	if (slot->prev != YLP_SLOT_NIL)
		ylp_slots[slot->prev].next = slot->next;
	else
		ylp_avail_head = slot->next;
	if (slot->next != YLP_SLOT_NIL)
		ylp_slots[slot->next].prev = slot->prev;
	else
		ylp_avail_tail = slot->prev;
	slot->prev = YLP_SLOT_NIL;
	slot->next = YLP_SLOT_NIL;
	ylp_avail--;
}

static bool ylp_fresh_page_ok(struct page *page)
{
	struct folio *folio;

	if (!page)
		return false;
	if (page_ref_count(page) != 0)
		return false;
	folio = page_folio(page);
	if (!folio_test_large(folio) || folio_order(folio) != YLP_HP_ORDER)
		return false;
	if (page_to_pfn(page) & (YLP_HP_NR_PAGES - 1))
		return false;
	return true;
}

/* Page is in the post-free_pages_prepare() state, before prep_new_page(). */
static bool ylp_prepared_page_ok(struct page *page)
{
	if (page_ref_count(page) != 0)
		return false;
	if (PageHead(page) || PageTail(page))
		return false;
	if (page->flags.f & PAGE_FLAGS_CHECK_AT_PREP)
		return false;
	if (page->private)
		return false;
	return true;
}

static u32 ylp_free_slot_pop_locked(void)
{
	u32 idx = ylp_free_head;

	if (idx == YLP_SLOT_NIL)
		return idx;
	ylp_free_head = ylp_slots[idx].next;
	ylp_slots[idx].prev = YLP_SLOT_NIL;
	ylp_slots[idx].next = YLP_SLOT_NIL;
	return idx;
}

static void ylp_free_slot_push_locked(u32 idx)
{
	ylp_slots[idx].prev = YLP_SLOT_NIL;
	ylp_slots[idx].next = ylp_free_head;
	ylp_free_head = idx;
}

static void ylp_slot_unlink_hash_locked(u32 idx)
{
	struct ylp_hp_slot *slot = &ylp_slots[idx];

	ylp_hash_remove_locked(idx);
	slot->pfn_base = 0;
	slot->node = NUMA_NO_NODE;
	slot->prev = YLP_SLOT_NIL;
	slot->next = YLP_SLOT_NIL;
	slot->state = YLP_SLOT_FREE;
	slot->gstate = GUNYAH_MEM_POOL_SYSTEM;
	slot->vmid = 0;
	slot->gpa = 0;
	slot->owners = 0;
	slot->shared = false;
	ylp_free_slot_push_locked(idx);
	ylp_total--;
}

/* Slot is still in the hash; remove it from the AVAIL list or INFLIGHT count. */
static void ylp_slot_disown_locked(u32 idx, enum ylp_slot_state old_state)
{
	if (old_state == YLP_SLOT_AVAIL)
		ylp_avail_remove_locked(idx);
	else if (old_state == YLP_SLOT_INFLIGHT)
		ylp_inflight--;

	ylp_slot_unlink_hash_locked(idx);
}

/* Slot was already removed from the AVAIL list by ylp_avail_pop_locked(). */
static void ylp_slot_disown_popped_locked(u32 idx)
{
	ylp_slot_unlink_hash_locked(idx);
}

static int ylp_hp_alloc_one_prepared(struct page **pagep)
{
	const unsigned int order = YLP_HP_ORDER;
	gfp_t gfp = GFP_KERNEL | __GFP_COMP | __GFP_RETRY_MAYFAIL |
		    __GFP_NOWARN;
	struct page *page;
	bool ok;

	page = __alloc_frozen_pages_noprof(gfp, order, numa_node_id(), NULL,
					   ALLOC_DEFAULT);
	if (!page)
		return -ENOMEM;

	ok = ylp_fresh_page_ok(page);
	if (!ok) {
		pr_err_ratelimited("fresh allocation is not an aligned order-9 compound frozen page\n");
		free_frozen_pages(page, order);
		return -EIO;
	}

	/*
	 * Normalize the freshly allocated frozen compound page to the same
	 * post-free_pages_prepare() state the pool keeps for reclaimed pages.
	 */
	if (!free_pages_prepare(page, order)) {
		pr_err_ratelimited("free_pages_prepare rejected fresh pool page\n");
		return -EIO;
	}

	if (!ylp_prepared_page_ok(page)) {
		pr_err_ratelimited("fresh page not in expected prepared state\n");
		ylp_hp_free_prepared_page(page, order);
		return -EIO;
	}

	*pagep = page;
	return 0;
}

static int ylp_hp_set_target_locked(unsigned int target)
{
	unsigned int max_slots = READ_ONCE(ylp_max_slots);
	int ret = 0;

	if (target > max_slots)
		target = max_slots;
	WRITE_ONCE(ylp_target_pages, target);

	/* Drop idle pages down to target; never touch in-flight pages. */
	for (;;) {
		unsigned long flags;
		u32 idx;
		unsigned long pfn;
		struct page *page;

		spin_lock_irqsave(&ylp_lock, flags);
		if (ylp_total <= target) {
			spin_unlock_irqrestore(&ylp_lock, flags);
			break;
		}
		idx = ylp_avail_pop_locked();
		if (idx == YLP_SLOT_NIL) {
			spin_unlock_irqrestore(&ylp_lock, flags);
			break;
		}
		pfn = ylp_slots[idx].pfn_base;
		ylp_slot_disown_popped_locked(idx);
		spin_unlock_irqrestore(&ylp_lock, flags);

		page = pfn_to_page(pfn);
		ylp_hp_free_prepared_page(page, YLP_HP_ORDER);
		cond_resched();
	}

	/* Refill from buddy until target or first failure. */
	while (READ_ONCE(ylp_total) < target) {
		struct page *page = NULL;
		unsigned long flags;
		u32 idx;
		int err;

		err = ylp_hp_alloc_one_prepared(&page);
		if (err) {
			spin_lock_irqsave(&ylp_lock, flags);
			ylp_stat_reserve_fail++;
			if (err == -EIO)
				ylp_stat_prep_fail++;
			spin_unlock_irqrestore(&ylp_lock, flags);
			ret = err;
			break;
		}

		spin_lock_irqsave(&ylp_lock, flags);
		if (ylp_total >= READ_ONCE(ylp_target_pages) ||
		    ylp_total >= READ_ONCE(ylp_max_slots)) {
			spin_unlock_irqrestore(&ylp_lock, flags);
			ylp_hp_free_prepared_page(page, YLP_HP_ORDER);
			break;
		}
		idx = ylp_free_slot_pop_locked();
		if (idx == YLP_SLOT_NIL) {
			spin_unlock_irqrestore(&ylp_lock, flags);
			ylp_hp_free_prepared_page(page, YLP_HP_ORDER);
			break;
		}
		ylp_slots[idx].pfn_base = page_to_pfn(page);
		ylp_slots[idx].node = page_to_nid(page);
		ylp_slots[idx].state = YLP_SLOT_AVAIL;
		ylp_slots[idx].gstate = GUNYAH_MEM_POOL_FREE;
		ylp_slots[idx].vmid = 0;
		ylp_slots[idx].gpa = 0;
		ylp_slots[idx].owners = 0;
		ylp_slots[idx].shared = false;
		ylp_slots[idx].prev = YLP_SLOT_NIL;
		ylp_slots[idx].next = YLP_SLOT_NIL;
		ylp_hash_insert_locked(idx);
		ylp_avail_push_locked(idx);
		ylp_total++;
		spin_unlock_irqrestore(&ylp_lock, flags);
		cond_resched();
	}

	if (READ_ONCE(ylp_total) < target)
		ret = ret ?: -ENOMEM;
	return ret;
}

static int ylp_hp_set_target(unsigned int target)
{
	int ret;

	mutex_lock(&ylp_mutex);
	ret = ylp_hp_set_target_locked(target);
	mutex_unlock(&ylp_mutex);
	return ret;
}

bool ylp_hp_alloc_enabled_for_task(void)
{
	int owner;

	if (!READ_ONCE(ylp_ready) || !READ_ONCE(ylp_enabled))
		return false;
	if (!READ_ONCE(ylp_target_pages) && !READ_ONCE(ylp_total))
		return false;
	if (!in_task())
		return false;
	owner = READ_ONCE(ylp_owner_tgid);
	if (owner && current->tgid != owner)
		return false;
	return true;
}

struct page *ylp_hp_alloc_frozen_page(gfp_t gfp, unsigned int order,
		int preferred_nid, const nodemask_t *nodemask,
		unsigned int highest_zoneidx)
{
	unsigned long flags;
	unsigned int to_try;
	u32 found = YLP_SLOT_NIL;
	struct page *page;

	if (order != YLP_HP_ORDER)
		return NULL;

	spin_lock_irqsave(&ylp_lock, flags);
	to_try = (unsigned int)ylp_avail;
	while (to_try--) {
		u32 idx = ylp_avail_pop_locked();
		struct ylp_hp_slot *slot;
		struct page *cand;
		int nid;
		bool ok = true;

		if (idx == YLP_SLOT_NIL)
			break;
		slot = &ylp_slots[idx];
		cand = pfn_to_page(slot->pfn_base);
		nid = slot->node;

		if (nodemask && !node_isset(nid, *nodemask))
			ok = false;
		if (ok && (gfp & __GFP_THISNODE) &&
		    preferred_nid != NUMA_NO_NODE && nid != preferred_nid)
			ok = false;
		if (ok && (unsigned int)zone_idx(page_zone(cand)) >
			  highest_zoneidx)
			ok = false;

		if (!ok) {
			ylp_avail_push_locked(idx);
			continue;
		}

		slot->state = YLP_SLOT_INFLIGHT;
		slot->gstate = GUNYAH_MEM_POOL_RESERVED;
		slot->vmid = 0;
		slot->gpa = 0;
		slot->owners = 0;
		slot->shared = false;
		ylp_inflight++;
		found = idx;
		break;
	}
	spin_unlock_irqrestore(&ylp_lock, flags);

	if (found == YLP_SLOT_NIL)
		return NULL;

	page = pfn_to_page(ylp_slots[found].pfn_base);
	if (!ylp_prepared_page_ok(page)) {
		spin_lock_irqsave(&ylp_lock, flags);
		if (ylp_slots[found].state == YLP_SLOT_INFLIGHT) {
			ylp_stat_bad_state++;
			ylp_slot_disown_locked(found, YLP_SLOT_INFLIGHT);
		}
		spin_unlock_irqrestore(&ylp_lock, flags);
		pr_err_ratelimited("idle pool page %p failed prepared-state check\n",
				   page);
		ylp_hp_free_prepared_page(page, YLP_HP_ORDER);
		return NULL;
	}

	/*
	 * Exact 7.4 prep_new_page() sequence (page_alloc.c): the caller gets
	 * the same frozen compound page that __alloc_frozen_pages_noprof()
	 * returns from buddy, with refcount 0 and with __GFP_ZERO /
	 * init_on_alloc handled by post_alloc_hook().
	 */
	post_alloc_hook(page, order, gfp | __GFP_COMP, ALLOC_DEFAULT);
	prep_compound_page(page, order);
	clear_page_pfmemalloc(page);

	spin_lock_irqsave(&ylp_lock, flags);
	ylp_stat_served++;
	spin_unlock_irqrestore(&ylp_lock, flags);
	return page;
}

bool ylp_hp_reclaim_frozen_page(struct page *page, unsigned int order)
{
	unsigned long base;
	unsigned long flags;
	u32 idx;
	struct ylp_hp_slot *slot;
	int found;

	if (!READ_ONCE(ylp_ready))
		return false;

	base = page_to_pfn(page) & ~(YLP_HP_NR_PAGES - 1);

	spin_lock_irqsave(&ylp_lock, flags);
	found = ylp_hash_lookup_locked(base);
	if (found < 0) {
		spin_unlock_irqrestore(&ylp_lock, flags);
		return false;
	}
	idx = (u32)found;
	slot = &ylp_slots[idx];

	if (slot->state == YLP_SLOT_AVAIL) {
		/* Unexpected free of an idle pool page: give it to buddy. */
		ylp_stat_disowned_unexpected++;
		ylp_slot_disown_locked(idx, YLP_SLOT_AVAIL);
		spin_unlock_irqrestore(&ylp_lock, flags);
		return false;
	}

	if (slot->state != YLP_SLOT_INFLIGHT) {
		ylp_stat_bad_state++;
		spin_unlock_irqrestore(&ylp_lock, flags);
		return false;
	}

	/*
	 * The folio is still owned by RM (LENT/SHARED) or its ownership is
	 * uncertain (ERROR_HOLD).  Never hand it back to the pool or to the
	 * buddy allocator: keep the slot quarantined as ERROR_HOLD and return
	 * true so the caller stops the free path.  This turns a late/leaked
	 * release of RM-owned memory into a bounded leak until reboot instead
	 * of letting the host or another VM reuse it.
	 */
	if (slot->gstate == GUNYAH_MEM_POOL_LENT ||
	    slot->gstate == GUNYAH_MEM_POOL_SHARED ||
	    slot->gstate == GUNYAH_MEM_POOL_ERROR_HOLD) {
		if (slot->gstate != GUNYAH_MEM_POOL_ERROR_HOLD) {
			ylp_stat_unreleased_owned++;
			slot->gstate = GUNYAH_MEM_POOL_ERROR_HOLD;
			ylp_stat_error_hold++;
		}
		ylp_stat_error_hold_held++;
		spin_unlock_irqrestore(&ylp_lock, flags);
		return true;
	}

	/*
	 * A split (or any partial/sub-page free) breaks the order-9 compound
	 * contract: disown the range and let the normal free path continue.
	 * Remaining subpages no longer match the hash and free normally.
	 */
	if (order != YLP_HP_ORDER || page_to_pfn(page) != slot->pfn_base) {
		ylp_stat_disowned_split++;
		ylp_slot_disown_locked(idx, YLP_SLOT_INFLIGHT);
		spin_unlock_irqrestore(&ylp_lock, flags);
		return false;
	}

	/* Do not trust an FPI_PREPARED caller with a dirty/invalid page. */
	if (!ylp_prepared_page_ok(page)) {
		ylp_stat_bad_state++;
		ylp_slot_disown_locked(idx, YLP_SLOT_INFLIGHT);
		spin_unlock_irqrestore(&ylp_lock, flags);
		return false;
	}

	/*
	 * Target was lowered while this page was in flight: let it return to
	 * buddy instead of parking it in the pool.
	 */
	if (ylp_total > READ_ONCE(ylp_target_pages)) {
		ylp_stat_retired++;
		ylp_slot_disown_locked(idx, YLP_SLOT_INFLIGHT);
		spin_unlock_irqrestore(&ylp_lock, flags);
		return false;
	}

	slot->state = YLP_SLOT_AVAIL;
	slot->gstate = GUNYAH_MEM_POOL_FREE;
	slot->vmid = 0;
	slot->gpa = 0;
	slot->owners = 0;
	slot->shared = false;
	ylp_inflight--;
	ylp_avail_push_locked(idx);
	ylp_stat_reclaimed++;
	spin_unlock_irqrestore(&ylp_lock, flags);
	return true;
}

static void ylp_hp_folio_owned(struct folio *folio, u64 gpa, u16 vmid,
			       bool shared)
{
	unsigned long base, flags;
	int found;
	struct ylp_hp_slot *slot;

	if (!READ_ONCE(ylp_ready))
		return;

	base = folio_pfn(folio) & ~(YLP_HP_NR_PAGES - 1);
	spin_lock_irqsave(&ylp_lock, flags);
	found = ylp_hash_lookup_locked(base);
	if (found < 0)
		goto out;

	slot = &ylp_slots[found];
	if (slot->state != YLP_SLOT_INFLIGHT) {
		ylp_stat_bad_state++;
		goto out;
	}

	/*
	 * A runtime SHARE parcel may contain several non-contiguous entries
	 * that touch the same 2MiB folio, and different parcels or VMs can
	 * own the same pool folio concurrently.  Count every ownership
	 * notification and require matching releases before entering
	 * RETURNING instead of treating only the first owner as valid.
	 * ERROR_HOLD is sticky and cannot gain new ownership.
	 */
	if (slot->gstate == GUNYAH_MEM_POOL_ERROR_HOLD)
		goto out;
	if (slot->gstate != GUNYAH_MEM_POOL_RESERVED &&
	    slot->gstate != GUNYAH_MEM_POOL_LENT &&
	    slot->gstate != GUNYAH_MEM_POOL_SHARED &&
	    slot->gstate != GUNYAH_MEM_POOL_RETURNING) {
		ylp_stat_bad_state++;
		goto out;
	}

	if (!slot->owners) {
		slot->gpa = gpa;
		slot->vmid = vmid;
		slot->shared = shared;
	} else {
		slot->shared = slot->shared || shared;
	}
	slot->owners++;
	if (slot->owners > 1)
		slot->shared = true;
	slot->gstate = slot->shared ? GUNYAH_MEM_POOL_SHARED :
				      GUNYAH_MEM_POOL_LENT;
	ylp_stat_owned++;
out:
	spin_unlock_irqrestore(&ylp_lock, flags);
}

static void ylp_hp_folio_released(struct folio *folio, u64 gpa, bool shared,
				  int err)
{
	unsigned long base, flags;
	int found;
	struct ylp_hp_slot *slot;

	if (!READ_ONCE(ylp_ready))
		return;

	base = folio_pfn(folio) & ~(YLP_HP_NR_PAGES - 1);
	spin_lock_irqsave(&ylp_lock, flags);
	found = ylp_hash_lookup_locked(base);
	if (found < 0)
		goto out;

	slot = &ylp_slots[found];
	if (slot->state != YLP_SLOT_INFLIGHT) {
		ylp_stat_bad_state++;
		goto out;
	}

	if (err) {
		if (slot->gstate != GUNYAH_MEM_POOL_ERROR_HOLD) {
			slot->gstate = GUNYAH_MEM_POOL_ERROR_HOLD;
			ylp_stat_error_hold++;
		}
		goto out;
	}
	if (slot->gstate == GUNYAH_MEM_POOL_ERROR_HOLD)
		goto out;

	if (slot->owners) {
		slot->owners--;
		if (slot->owners)
			goto out;
	}

	if (slot->gstate == GUNYAH_MEM_POOL_LENT ||
	    slot->gstate == GUNYAH_MEM_POOL_SHARED ||
	    slot->gstate == GUNYAH_MEM_POOL_RESERVED) {
		slot->gstate = GUNYAH_MEM_POOL_RETURNING;
		ylp_stat_released++;
	} else if (slot->gstate != GUNYAH_MEM_POOL_RETURNING) {
		ylp_stat_bad_state++;
	}
out:
	spin_unlock_irqrestore(&ylp_lock, flags);
}

static const struct gunyah_mem_pool_ops ylp_hp_gunyah_ops = {
	.folio_owned = ylp_hp_folio_owned,
	.folio_released = ylp_hp_folio_released,
};

#ifdef CONFIG_PM_SLEEP
/*
 * Refuse system suspend while any pool page is in flight (including
 * LENT/SHARED/RETURNING and quarantined ERROR_HOLD) or any Gunyah VM is
 * still open.  Idle AVAIL pages are plain frozen pages and need no guard.
 * Returning NOTIFY_BAD/EBUSY from PM_SUSPEND_PREPARE aborts the transition
 * before processes are frozen or devices are suspended.
 */
static int ylp_hp_pm_notify(struct notifier_block *nb, unsigned long action,
			    void *data)
{
	unsigned long inflight;
	bool vm_active = false;
	bool busy;

	if (action != PM_SUSPEND_PREPARE)
		return NOTIFY_DONE;

#if IS_REACHABLE(CONFIG_GUNYAH)
	vm_active = gunyah_vm_any_active();
#endif
	spin_lock_irq(&ylp_lock);
	inflight = ylp_inflight;
	if (vm_active)
		ylp_stat_suspend_refused_vm++;
	if (inflight)
		ylp_stat_suspend_refused_pool++;
	spin_unlock_irq(&ylp_lock);
	busy = inflight || vm_active;
	if (busy) {
		pr_warn_ratelimited("refusing suspend: active_gunyah_vm=%d pool_inflight=%lu\n",
				    vm_active ? 1 : 0, inflight);
		return notifier_from_errno(-EBUSY);
	}
	return NOTIFY_DONE;
}

static struct notifier_block ylp_hp_pm_nb = {
	.notifier_call = ylp_hp_pm_notify,
};
#endif /* CONFIG_PM_SLEEP */

static unsigned long ylp_hp_shrink_count(struct shrinker *shrinker,
					 struct shrink_control *sc)
{
	unsigned long count;

	if (!READ_ONCE(ylp_shrinkable))
		return SHRINK_EMPTY;

	spin_lock_irq(&ylp_lock);
	count = ylp_avail;
	spin_unlock_irq(&ylp_lock);
	return count ? count : SHRINK_EMPTY;
}

static unsigned long ylp_hp_shrink_scan(struct shrinker *shrinker,
					struct shrink_control *sc)
{
	unsigned long freed = 0;

	while (freed < sc->nr_to_scan) {
		unsigned long flags;
		u32 idx;
		unsigned long pfn;

		spin_lock_irqsave(&ylp_lock, flags);
		if (!READ_ONCE(ylp_shrinkable)) {
			spin_unlock_irqrestore(&ylp_lock, flags);
			break;
		}
		idx = ylp_avail_pop_locked();
		if (idx == YLP_SLOT_NIL) {
			spin_unlock_irqrestore(&ylp_lock, flags);
			break;
		}
		pfn = ylp_slots[idx].pfn_base;
		ylp_slot_disown_popped_locked(idx);
		spin_unlock_irqrestore(&ylp_lock, flags);

		ylp_hp_free_prepared_page(pfn_to_page(pfn), YLP_HP_ORDER);
		freed++;
	}

	return freed ? freed : SHRINK_STOP;
}

static ssize_t ylp_hp_target_show(struct kobject *kobj,
				  struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(ylp_target_pages));
}

static ssize_t ylp_hp_target_store(struct kobject *kobj,
				   struct kobj_attribute *attr,
				   const char *buf, size_t count)
{
	unsigned int target;
	int ret;

	ret = kstrtouint(buf, 0, &target);
	if (ret)
		return ret;
	ret = ylp_hp_set_target(target);
	if (ret)
		return ret;
	return count;
}
static struct kobj_attribute ylp_hp_target_attr =
	__ATTR(target, 0644, ylp_hp_target_show, ylp_hp_target_store);

static ssize_t ylp_hp_refill_store(struct kobject *kobj,
				   struct kobj_attribute *attr,
				   const char *buf, size_t count)
{
	int ret;

	ret = ylp_hp_set_target(READ_ONCE(ylp_target_pages));
	if (ret)
		return ret;
	return count;
}
static struct kobj_attribute ylp_hp_refill_attr =
	__ATTR(refill, 0200, NULL, ylp_hp_refill_store);

static ssize_t ylp_hp_drop_store(struct kobject *kobj,
				 struct kobj_attribute *attr,
				 const char *buf, size_t count)
{
	int ret;

	ret = ylp_hp_set_target(0);
	if (ret)
		return ret;
	return count;
}
static struct kobj_attribute ylp_hp_drop_attr =
	__ATTR(drop, 0200, NULL, ylp_hp_drop_store);

static ssize_t ylp_hp_owner_show(struct kobject *kobj,
				 struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", READ_ONCE(ylp_owner_tgid));
}

static ssize_t ylp_hp_owner_store(struct kobject *kobj,
				  struct kobj_attribute *attr,
				  const char *buf, size_t count)
{
	int owner;
	int ret;

	ret = kstrtoint(buf, 0, &owner);
	if (ret)
		return ret;
	if (owner < 0)
		return -EINVAL;
	WRITE_ONCE(ylp_owner_tgid, owner);
	return count;
}
static struct kobj_attribute ylp_hp_owner_attr =
	__ATTR(owner_tgid, 0644, ylp_hp_owner_show, ylp_hp_owner_store);

static ssize_t ylp_hp_enabled_show(struct kobject *kobj,
				   struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(ylp_enabled) ? 1 : 0);
}

static ssize_t ylp_hp_enabled_store(struct kobject *kobj,
				    struct kobj_attribute *attr,
				    const char *buf, size_t count)
{
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;
	WRITE_ONCE(ylp_enabled, val);
	return count;
}
static struct kobj_attribute ylp_hp_enabled_attr =
	__ATTR(enabled, 0644, ylp_hp_enabled_show, ylp_hp_enabled_store);

static ssize_t ylp_hp_shrinkable_show(struct kobject *kobj,
				      struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(ylp_shrinkable) ? 1 : 0);
}

static ssize_t ylp_hp_shrinkable_store(struct kobject *kobj,
				       struct kobj_attribute *attr,
				       const char *buf, size_t count)
{
	bool val;
	int ret;

	ret = kstrtobool(buf, &val);
	if (ret)
		return ret;
	WRITE_ONCE(ylp_shrinkable, val);
	return count;
}
static struct kobj_attribute ylp_hp_shrinkable_attr =
	__ATTR(shrinkable, 0644, ylp_hp_shrinkable_show, ylp_hp_shrinkable_store);

static ssize_t ylp_hp_stats_show(struct kobject *kobj,
				 struct kobj_attribute *attr, char *buf)
{
	unsigned long total, avail, inflight;
	unsigned long served, reclaimed, retired, split, unexpected, bad;
	unsigned long reserve_fail, prep_fail;
	unsigned long owned, released, error_hold;
	unsigned long unreleased_owned, error_hold_freed, error_hold_held;
	unsigned long suspend_refused_vm, suspend_refused_pool;

	spin_lock_irq(&ylp_lock);
	total = ylp_total;
	avail = ylp_avail;
	inflight = ylp_inflight;
	served = ylp_stat_served;
	reclaimed = ylp_stat_reclaimed;
	retired = ylp_stat_retired;
	split = ylp_stat_disowned_split;
	unexpected = ylp_stat_disowned_unexpected;
	bad = ylp_stat_bad_state;
	reserve_fail = ylp_stat_reserve_fail;
	prep_fail = ylp_stat_prep_fail;
	owned = ylp_stat_owned;
	released = ylp_stat_released;
	error_hold = ylp_stat_error_hold;
	unreleased_owned = ylp_stat_unreleased_owned;
	error_hold_freed = ylp_stat_error_hold_freed;
	error_hold_held = ylp_stat_error_hold_held;
	suspend_refused_vm = ylp_stat_suspend_refused_vm;
	suspend_refused_pool = ylp_stat_suspend_refused_pool;
	spin_unlock_irq(&ylp_lock);

	return sysfs_emit(buf,
		"target=%u max_slots=%u total=%lu avail=%lu inflight=%lu\n"
		"served=%lu reclaimed=%lu retired=%lu disowned_split=%lu\n"
		"disowned_unexpected=%lu bad_state=%lu reserve_fail=%lu prep_fail=%lu\n"
		"owned=%lu released=%lu error_hold=%lu unreleased_owned=%lu error_hold_freed=%lu error_hold_held=%lu\n"
		"suspend_refused_vm=%lu suspend_refused_pool=%lu\n",
		READ_ONCE(ylp_target_pages), READ_ONCE(ylp_max_slots),
		total, avail, inflight, served, reclaimed, retired, split,
		unexpected, bad, reserve_fail, prep_fail, owned, released,
		error_hold, unreleased_owned, error_hold_freed,
		error_hold_held, suspend_refused_vm, suspend_refused_pool);
}
static struct kobj_attribute ylp_hp_stats_attr =
	__ATTR(stats, 0444, ylp_hp_stats_show, NULL);

static int ylp_hp_format_refill_stat(char *buf, size_t bufsize)
{
	unsigned long total, avail, inflight;

	spin_lock_irq(&ylp_lock);
	total = ylp_total;
	avail = ylp_avail;
	inflight = ylp_inflight;
	spin_unlock_irq(&ylp_lock);

	return scnprintf(buf, bufsize,
		"pool_avail=%lu pool_total=%lu pool_inflight=%lu pool_target=%u\n",
		avail, total, inflight, READ_ONCE(ylp_target_pages));
}

static ssize_t ylp_hp_refill_stat_show(struct kobject *kobj,
				      struct kobj_attribute *attr, char *buf)
{
	return ylp_hp_format_refill_stat(buf, PAGE_SIZE);
}
static struct kobj_attribute ylp_hp_refill_stat_attr =
	__ATTR(refill_stat, 0444, ylp_hp_refill_stat_show, NULL);

/*
 * Legacy read-only ABI used by the DroidVM crosvm fork:
 * /sys/module/gh_hugepage_reserve/parameters/refill_stat
 * It is a 0444 parameter (getter only, no write callback) that reports the
 * same pool_avail=... counters as the real pool sysfs file.  Built-in
 * parameters are published by param_sysfs_builtin() from the __param section;
 * the explicit "gh_hugepage_reserve." prefix creates the legacy module name
 * without requiring a fake module.
 */
static int ylp_hp_legacy_refill_stat_get(char *buffer,
					 const struct kernel_param *kp)
{
	return ylp_hp_format_refill_stat(buffer, PAGE_SIZE);
}

static const struct kernel_param_ops ylp_hp_legacy_refill_stat_ops = {
	.get = ylp_hp_legacy_refill_stat_get,
};
__module_param_call("gh_hugepage_reserve.", refill_stat,
		    &ylp_hp_legacy_refill_stat_ops, NULL, 0444, -1, 0);

/*
 * Minimal read-only /dev/gh_pinprobe compatibility node for the same crosvm
 * fork.  It needs no pool state: it samples the caller's own range with
 * FOLL_NOFAULT and reports whether the sampled pageblocks are in CMA,
 * isolated, or ZONE_MOVABLE, exactly like the out-of-tree probe it replaces.
 * There is no write path and no migration/population side effect.
 */
#define GH_PINPROBE_IOC_MAGIC 'P'

struct gh_pinprobe_range {
	u64 addr;
	u64 len;
	u64 samples;
	u64 samples_cma;
	u64 samples_isolate;
	u64 samples_movable;
	u64 samples_absent;
	u64 first_bad_offset;
	u32 sample_bytes;
	u32 flags;
};

static_assert(sizeof(struct gh_pinprobe_range) == 72);

#define GH_PINPROBE_RANGE	_IOWR(GH_PINPROBE_IOC_MAGIC, 1, \
				      struct gh_pinprobe_range)
#define GHP_SAMPLE_BYTES	(2UL << 20)

static bool ylp_gh_pinprobe_classify(struct page *page,
				     struct gh_pinprobe_range *r)
{
	struct folio *folio = page_folio(page);
	int mt = get_pfnblock_migratetype(&folio->page, page_to_pfn(page));
	bool bad = false;

	if (is_migrate_cma(mt)) {
		r->samples_cma++;
		bad = true;
	}
	if (is_migrate_isolate(mt)) {
		r->samples_isolate++;
		bad = true;
	}
	if (is_zone_movable_page(&folio->page)) {
		r->samples_movable++;
		bad = true;
	}
	return bad;
}

static long ylp_gh_pinprobe_ioctl(struct file *file, unsigned int cmd,
				  unsigned long arg)
{
	struct gh_pinprobe_range r;
	unsigned long off;

	if (cmd != GH_PINPROBE_RANGE)
		return -ENOTTY;
	if (copy_from_user(&r, (void __user *)arg, sizeof(r)))
		return -EFAULT;
	if (!r.len || r.flags || (r.addr & ~PAGE_MASK))
		return -EINVAL;
	if (r.len > ULONG_MAX - r.addr)
		return -EINVAL;

	r.samples = 0;
	r.samples_cma = 0;
	r.samples_isolate = 0;
	r.samples_movable = 0;
	r.samples_absent = 0;
	r.first_bad_offset = ~0ULL;
	r.sample_bytes = GHP_SAMPLE_BYTES;

	for (off = 0; off < r.len; ) {
		unsigned long va = (unsigned long)(r.addr + off);
		struct page *page = NULL;
		int got;

		if (fatal_signal_pending(current))
			return -EINTR;

		got = get_user_pages_fast(va, 1, FOLL_NOFAULT, &page);
		if (got == -EINVAL)
			pr_warn_once("pinprobe: kernel rejected FOLL_NOFAULT; every sample reads absent\n");
		if (got != 1) {
			r.samples_absent++;
		} else {
			if (ylp_gh_pinprobe_classify(page, &r) &&
			    r.first_bad_offset == ~0ULL)
				r.first_bad_offset = off;
			put_page(page);
		}
		r.samples++;
		if (r.len - off <= GHP_SAMPLE_BYTES)
			break;
		off += GHP_SAMPLE_BYTES;
		cond_resched();
	}

	if (copy_to_user((void __user *)arg, &r, sizeof(r)))
		return -EFAULT;
	return 0;
}

static const struct file_operations ylp_gh_pinprobe_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = ylp_gh_pinprobe_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.llseek = noop_llseek,
};

static struct miscdevice ylp_gh_pinprobe_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "gh_pinprobe",
	.fops = &ylp_gh_pinprobe_fops,
	.mode = 0400,
};

static struct attribute *ylp_hp_attrs[] = {
	&ylp_hp_target_attr.attr,
	&ylp_hp_refill_attr.attr,
	&ylp_hp_drop_attr.attr,
	&ylp_hp_owner_attr.attr,
	&ylp_hp_enabled_attr.attr,
	&ylp_hp_shrinkable_attr.attr,
	&ylp_hp_stats_attr.attr,
	&ylp_hp_refill_stat_attr.attr,
	NULL,
};

static const struct attribute_group ylp_hp_group = {
	.attrs = ylp_hp_attrs,
};

static int __init ylp_hp_init(void)
{
	unsigned int hash_size = 1;
	unsigned int max_slots = READ_ONCE(ylp_max_slots);
	int ret;

	if (max_slots == 0)
		max_slots = YLP_DEFAULT_MAX_SLOTS;
	if (max_slots > YLP_MAX_SLOTS_LIMIT)
		max_slots = YLP_MAX_SLOTS_LIMIT;
	WRITE_ONCE(ylp_max_slots, max_slots);

	while (hash_size < max_slots * 2)
		hash_size <<= 1;
	ylp_hash_bits = ilog2(hash_size);
	ylp_hash_mask = hash_size - 1;

	ylp_slots = kvcalloc(max_slots, sizeof(*ylp_slots), GFP_KERNEL);
	ylp_hash = kvcalloc(hash_size, sizeof(*ylp_hash), GFP_KERNEL);
	if (!ylp_slots || !ylp_hash) {
		kvfree(ylp_slots);
		kvfree(ylp_hash);
		ylp_slots = NULL;
		ylp_hash = NULL;
		pr_err("failed to allocate slot/hash tables\n");
		return -ENOMEM;
	}
	for (int i = max_slots - 1; i >= 0; i--) {
		ylp_slots[i].node = NUMA_NO_NODE;
		ylp_slots[i].state = YLP_SLOT_FREE;
		ylp_slots[i].gstate = GUNYAH_MEM_POOL_SYSTEM;
		ylp_slots[i].next = ylp_free_head;
		ylp_free_head = i;
	}
	WRITE_ONCE(ylp_ready, true);

#if IS_REACHABLE(CONFIG_GUNYAH)
	ret = gunyah_mem_pool_register_ops(&ylp_hp_gunyah_ops);
	if (ret)
		pr_warn("gunyah_mem_pool_register_ops failed: %d\n", ret);
#endif

	ylp_kobj = kobject_create_and_add("ylp_hugepage_pool", kernel_kobj);
	if (ylp_kobj) {
		ret = sysfs_create_group(ylp_kobj, &ylp_hp_group);
		if (ret) {
			pr_warn("sysfs_create_group failed: %d\n", ret);
			kobject_put(ylp_kobj);
			ylp_kobj = NULL;
		}
	} else {
		pr_warn("kobject_create_and_add failed\n");
	}

	ylp_shrinker = shrinker_alloc(0, "ylp_hugepage_pool");
	if (ylp_shrinker) {
		ylp_shrinker->count_objects = ylp_hp_shrink_count;
		ylp_shrinker->scan_objects = ylp_hp_shrink_scan;
		ylp_shrinker->seeks = DEFAULT_SEEKS;
		shrinker_register(ylp_shrinker);
	} else {
		pr_warn("shrinker_alloc failed; sysfs drop remains available\n");
	}

	ret = misc_register(&ylp_gh_pinprobe_dev);
	if (ret)
		pr_warn("/dev/gh_pinprobe unavailable: %d\n", ret);
	else
		pr_info("/dev/gh_pinprobe ready (longterm-pinnability probe)\n");

#ifdef CONFIG_PM_SLEEP
	ret = register_pm_notifier(&ylp_hp_pm_nb);
	if (ret)
		pr_warn("register_pm_notifier failed: %d\n", ret);
#endif

	if (READ_ONCE(ylp_target_pages)) {
		ret = ylp_hp_set_target(ylp_target_pages);
		if (ret)
			pr_warn("boot-time target %u incomplete: total=%lu ret=%d\n",
				READ_ONCE(ylp_target_pages),
				READ_ONCE(ylp_total), ret);
	}

	pr_info("ready: target=%u total=%lu max_slots=%u enabled=%d owner=%d\n",
		READ_ONCE(ylp_target_pages), READ_ONCE(ylp_total),
		READ_ONCE(ylp_max_slots), READ_ONCE(ylp_enabled),
		READ_ONCE(ylp_owner_tgid));
	return 0;
}

module_init(ylp_hp_init);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("YLP-W00 in-tree 2MiB frozen-page hugepage pool");
