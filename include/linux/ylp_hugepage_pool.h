/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * YLP-W00 in-tree 2MiB hugepage pool built on the 7.4 frozen page allocator.
 */
#ifndef _LINUX_YLP_HUGEPAGE_POOL_H
#define _LINUX_YLP_HUGEPAGE_POOL_H

#include <linux/types.h>
#include <linux/gfp_types.h>
#include <linux/gunyah_mem_pool.h>
#include <linux/nodemask.h>

#define YLP_HP_ORDER		9
#define YLP_HP_NR_PAGES		(1UL << YLP_HP_ORDER)

struct page;

/*
 * Pool slot states exposed to the Gunyah lifecycle observer use the unified
 * enum gunyah_mem_pool_state from <linux/gunyah_mem_pool.h>:
 *   idle slot              <-> GUNYAH_MEM_POOL_FREE
 *   handed out, host-owned <-> GUNYAH_MEM_POOL_RESERVED
 *   RM-owned LEND / SHARE  <-> GUNYAH_MEM_POOL_LENT / GUNYAH_MEM_POOL_SHARED
 *   reclaimed, awaiting IB  <-> GUNYAH_MEM_POOL_RETURNING
 *   uncertain ownership    <-> GUNYAH_MEM_POOL_ERROR_HOLD
 */

#ifdef CONFIG_YLP_HUGEPAGE_POOL
/*
 * True when the current task is allowed to take a frozen order-9 folio from
 * the pool.  Callers must still be able to fall back to the normal allocator.
 */
bool ylp_hp_alloc_enabled_for_task(void);

/*
 * Take one prepared frozen order-9 compound page from the pool.  The returned
 * page has refcount 0 and is ready for the frozen-allocator caller to call
 * set_page_refcounted() / folio_ref_unfreeze() at the normal point.  Returns
 * NULL when the pool has no compatible page (never allocates).
 */
struct page *ylp_hp_alloc_frozen_page(gfp_t gfp, unsigned int order,
		int preferred_nid, const nodemask_t *nodemask,
		unsigned int highest_zoneidx);

/*
 * Called from the page allocator after __free_pages_prepare() succeeded and
 * before the page is handed to PCP/buddy.  Returns true if the page was
 * reclaimed into the pool (caller must stop freeing it).
 */
bool ylp_hp_reclaim_frozen_page(struct page *page, unsigned int order);

/* Free a clean, already free_pages_prepare()d order-N page to the buddy. */
void ylp_hp_free_prepared_page(struct page *page, unsigned int order);
#else
static inline bool ylp_hp_alloc_enabled_for_task(void)
{
	return false;
}

static inline struct page *ylp_hp_alloc_frozen_page(gfp_t gfp,
		unsigned int order, int preferred_nid,
		const nodemask_t *nodemask, unsigned int highest_zoneidx)
{
	return NULL;
}

static inline bool ylp_hp_reclaim_frozen_page(struct page *page,
					      unsigned int order)
{
	return false;
}

static inline void ylp_hp_free_prepared_page(struct page *page,
					     unsigned int order)
{
}
#endif /* CONFIG_YLP_HUGEPAGE_POOL */

#endif /* _LINUX_YLP_HUGEPAGE_POOL_H */
