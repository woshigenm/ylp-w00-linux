// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2014 Red Hat
 * Author: Rob Clark <robdclark@gmail.com>
 */

#include <linux/completion.h>
#include <linux/ktime.h>
#include <linux/workqueue.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_uapi.h>
#include <drm/drm_self_refresh_helper.h>
#include <drm/drm_vblank.h>

#include "msm_atomic_trace.h"
#include "msm_drv.h"
#include "msm_gem.h"
#include "msm_kms.h"
#include "msm_sde_compat.h"

/*
 * Helpers to control vblanks while we flush.. basically just to ensure
 * that vblank accounting is switched on, so we get valid seqn/timestamp
 * on pageflip events (if requested)
 */

static void vblank_get(struct msm_kms *kms, unsigned crtc_mask)
{
	struct drm_crtc *crtc;

	for_each_crtc_mask(kms->dev, crtc, crtc_mask) {
		if (!crtc->state->active)
			continue;
		drm_crtc_vblank_get(crtc);
	}
}

static void vblank_put(struct msm_kms *kms, unsigned crtc_mask)
{
	struct drm_crtc *crtc;

	for_each_crtc_mask(kms->dev, crtc, crtc_mask) {
		if (!crtc->state->active)
			continue;
		drm_crtc_vblank_put(crtc);
	}
}

static void lock_crtcs(struct msm_kms *kms, unsigned int crtc_mask)
{
	int crtc_index;
	struct drm_crtc *crtc;

	for_each_crtc_mask(kms->dev, crtc, crtc_mask) {
		crtc_index = drm_crtc_index(crtc);
		mutex_lock_nested(&kms->commit_lock[crtc_index], crtc_index);
	}
}

static void unlock_crtcs(struct msm_kms *kms, unsigned int crtc_mask)
{
	struct drm_crtc *crtc;

	for_each_crtc_mask_reverse(kms->dev, crtc, crtc_mask)
		mutex_unlock(&kms->commit_lock[drm_crtc_index(crtc)]);
}

static void msm_atomic_async_commit(struct msm_kms *kms, int crtc_idx)
{
	unsigned crtc_mask = BIT(crtc_idx);

	trace_msm_atomic_async_commit_start(crtc_mask);

	lock_crtcs(kms, crtc_mask);

	if (!(kms->pending_crtc_mask & crtc_mask)) {
		unlock_crtcs(kms, crtc_mask);
		goto out;
	}

	kms->pending_crtc_mask &= ~crtc_mask;

	kms->funcs->enable_commit(kms);

	vblank_get(kms, crtc_mask);

	/*
	 * Flush hardware updates:
	 */
	trace_msm_atomic_flush_commit(crtc_mask);
	kms->funcs->flush_commit(kms, crtc_mask);

	/*
	 * Wait for flush to complete:
	 */
	trace_msm_atomic_wait_flush_start(crtc_mask);
	kms->funcs->wait_flush(kms, crtc_mask);
	trace_msm_atomic_wait_flush_finish(crtc_mask);

	vblank_put(kms, crtc_mask);

	kms->funcs->complete_commit(kms, crtc_mask);
	unlock_crtcs(kms, crtc_mask);
	kms->funcs->disable_commit(kms);

out:
	trace_msm_atomic_async_commit_finish(crtc_mask);
}

static void msm_atomic_pending_work(struct kthread_work *work)
{
	struct msm_pending_timer *timer = container_of(work,
			struct msm_pending_timer, work.work);

	msm_atomic_async_commit(timer->kms, timer->crtc_idx);
}

int msm_atomic_init_pending_timer(struct msm_pending_timer *timer,
		struct msm_kms *kms, int crtc_idx)
{
	timer->kms = kms;
	timer->crtc_idx = crtc_idx;

	timer->worker = kthread_run_worker(0, "atomic-worker-%d", crtc_idx);
	if (IS_ERR(timer->worker)) {
		int ret = PTR_ERR(timer->worker);
		timer->worker = NULL;
		return ret;
	}
	sched_set_fifo(timer->worker->task);

	msm_hrtimer_work_init(&timer->work, timer->worker,
			      msm_atomic_pending_work,
			      CLOCK_MONOTONIC, HRTIMER_MODE_ABS);

	return 0;
}

void msm_atomic_destroy_pending_timer(struct msm_pending_timer *timer)
{
	if (timer->worker)
		kthread_destroy_worker(timer->worker);
	timer->worker = NULL;
}

static bool can_do_async(struct drm_atomic_commit *state,
		struct drm_crtc **async_crtc)
{
	struct drm_connector_state *connector_state;
	struct drm_connector *connector;
	struct drm_crtc_state *crtc_state;
	struct drm_crtc *crtc;
	int i, num_crtcs = 0;

	if (!(state->legacy_cursor_update || state->async_update))
		return false;

	/* any connector change, means slow path: */
	for_each_new_connector_in_state(state, connector, connector_state, i)
		return false;

	for_each_new_crtc_in_state(state, crtc, crtc_state, i) {
		if (drm_atomic_crtc_needs_modeset(crtc_state))
			return false;
		if (!crtc_state->active)
			return false;
		if (++num_crtcs > 1)
			return false;
		*async_crtc = crtc;
	}

	return true;
}

/* Get bitmask of crtcs that will need to be flushed.  The bitmask
 * can be used with for_each_crtc_mask() iterator, to iterate
 * effected crtcs without needing to preserve the atomic state.
 */
static unsigned get_crtc_mask(struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state;
	struct drm_crtc *crtc;
	unsigned i, mask = 0;

	for_each_new_crtc_in_state(state, crtc, crtc_state, i)
		mask |= drm_crtc_mask(crtc);

	return mask;
}

#define MSM_ATOMIC_PREV_COMMIT_TIMEOUT	(10 * HZ)

/*
 * Wait for a previous atomic commit to finish before queueing a new
 * nonblocking commit. The previous commit's hardware programming must be
 * complete before the new state can be swapped in, and SDM treats -EBUSY
 * from a nonblocking commit as a fatal error and falls back to a null
 * commit, so serialize here like the downstream SDE commit path instead.
 *
 * The timeout is only a safety net for a wedged display pipeline. Slow GPU
 * input fences are waited for before a commit is queued, so they must never
 * delay the previous commit's completion past this wait.
 */
static int msm_atomic_wait_commit(struct drm_crtc *crtc,
				  struct drm_crtc_commit *commit)
{
	long ret;

	if (!commit)
		return 0;

	ret = wait_for_completion_interruptible_timeout(&commit->hw_done,
			MSM_ATOMIC_PREV_COMMIT_TIMEOUT);
	if (ret == 0) {
		DRM_ERROR_RATELIMITED("%s: previous commit hw_done timed out\n",
				      crtc ? crtc->name : "unknown");
		return -ETIMEDOUT;
	} else if (ret < 0) {
		return ret;
	}

	ret = wait_for_completion_interruptible_timeout(&commit->flip_done,
			MSM_ATOMIC_PREV_COMMIT_TIMEOUT);
	if (ret == 0) {
		DRM_ERROR_RATELIMITED("%s: previous commit flip_done timed out\n",
				      crtc ? crtc->name : "unknown");
		return -ETIMEDOUT;
	} else if (ret < 0) {
		return ret;
	}

	return 0;
}

static int msm_atomic_wait_for_previous_commit(struct drm_atomic_commit *state)
{
	struct drm_crtc_state *old_crtc_state;
	struct drm_connector_state *old_conn_state;
	struct drm_plane_state *old_plane_state;
	struct drm_crtc *crtc;
	struct drm_connector *connector;
	struct drm_plane *plane;
	int i, ret;

	/*
	 * setup_commit() and swap_state() check and wait for the commits of
	 * the old CRTC, connector and plane states. Wait for them up front so
	 * the nonblocking path never returns -EBUSY for an in-flight frame.
	 */
	for_each_old_crtc_in_state(state, crtc, old_crtc_state, i) {
		ret = msm_atomic_wait_commit(crtc, old_crtc_state->commit);
		if (ret)
			return ret;
	}
	for_each_old_connector_in_state(state, connector, old_conn_state, i) {
		ret = msm_atomic_wait_commit(old_conn_state->crtc,
					     old_conn_state->commit);
		if (ret)
			return ret;
	}
	for_each_old_plane_in_state(state, plane, old_plane_state, i) {
		ret = msm_atomic_wait_commit(old_plane_state->crtc,
					     old_plane_state->commit);
		if (ret)
			return ret;
	}

	return 0;
}

static void msm_atomic_commit_work(struct work_struct *work);

int msm_atomic_commit(struct drm_device *dev,
		      struct drm_atomic_commit *state, bool nonblock)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_kms *kms = priv->kms;
	struct drm_crtc_state *crtc_state;
	struct drm_crtc *crtc;
	bool has_crtc = false;
	bool fence_prepared = false;
	int i, ret;

	for_each_new_crtc_in_state(state, crtc, crtc_state, i) {
		has_crtc = true;
		break;
	}

	if (!nonblock || state->async_update) {
		if (has_crtc)
			msm_sde_compat_prepare_fence(dev);
		ret = drm_atomic_helper_commit(dev, state, nonblock);
		if (ret && has_crtc)
			msm_sde_compat_abort_fence(dev);
		return ret;
	}

	ret = msm_atomic_wait_for_previous_commit(state);
	if (ret)
		goto err_abort;

	/*
	 * Optional SDE userspace fence timeline accounting; compiles out when
	 * CONFIG_DRM_MSM_SDE_COMPAT is disabled.  The wait/commit-tail logic
	 * below is generic and independent of the vendor compat layer.
	 */
	if (has_crtc) {
		msm_sde_compat_prepare_fence(dev);
		fence_prepared = true;
	}

	ret = drm_atomic_helper_setup_commit(state, true);
	if (ret)
		goto err_abort;

	INIT_WORK(&state->commit_work, msm_atomic_commit_work);

	ret = drm_atomic_helper_prepare_planes(dev, state);
	if (ret)
		goto err_abort;

	/*
	 * Wait for explicit SDM input fences and implicit framebuffer fences
	 * before swapping state and queueing the commit tail. This keeps GPU
	 * rendering latency out of the commit worker so the previous commit's
	 * flip_done cannot stall behind a slow input fence.
	 */
	ret = drm_atomic_helper_wait_for_fences(dev, state, true);
	if (ret) {
		drm_atomic_helper_unprepare_planes(dev, state);
		goto err_abort;
	}

	ret = drm_atomic_helper_swap_state(state, true);
	if (ret) {
		drm_atomic_helper_unprepare_planes(dev, state);
		goto err_abort;
	}

	drm_atomic_commit_get(state);
	queue_work(kms->commit_wq, &state->commit_work);

	return 0;

err_abort:
	if (fence_prepared)
		msm_sde_compat_abort_fence(dev);
	return ret;
}

int msm_atomic_check(struct drm_device *dev, struct drm_atomic_commit *state)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_kms *kms = priv->kms;
	struct drm_crtc_state *old_crtc_state, *new_crtc_state;
	struct drm_crtc *crtc;
	int i, ret = 0;

	/*
	 * FIXME: stop setting allow_modeset and move this check to the DPU
	 * driver.
	 */
	for_each_oldnew_crtc_in_state(state, crtc, old_crtc_state,
				      new_crtc_state, i) {
		if ((old_crtc_state->ctm && !new_crtc_state->ctm) ||
		    (!old_crtc_state->ctm && new_crtc_state->ctm)) {
			new_crtc_state->mode_changed = true;
			state->allow_modeset = true;
		}
	}

	if (kms && kms->funcs && kms->funcs->check_mode_changed)
		ret = kms->funcs->check_mode_changed(kms, state);
	if (ret)
		return ret;

	return drm_atomic_helper_check(dev, state);
}

void msm_atomic_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *dev = state->dev;
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_kms *kms = priv->kms;
	struct drm_crtc *async_crtc = NULL;
	unsigned crtc_mask = get_crtc_mask(state);
	bool async = can_do_async(state, &async_crtc);

	trace_msm_atomic_commit_tail_start(async, crtc_mask);

	kms->funcs->enable_commit(kms);

	/*
	 * Ensure any previous (potentially async) commit has
	 * completed:
	 */
	lock_crtcs(kms, crtc_mask);
	trace_msm_atomic_wait_flush_start(crtc_mask);
	kms->funcs->wait_flush(kms, crtc_mask);
	trace_msm_atomic_wait_flush_finish(crtc_mask);

	atomic_set(&kms->fault_snapshot_capture, 0);

	/*
	 * Now that there is no in-progress flush, prepare the
	 * current update:
	 */
	if (kms->funcs->prepare_commit)
		kms->funcs->prepare_commit(kms, state);

	/*
	 * Push atomic updates down to hardware:
	 */
	drm_atomic_helper_commit_modeset_disables(dev, state);
	drm_atomic_helper_commit_planes(dev, state, 0);
	drm_atomic_helper_commit_modeset_enables(dev, state);

	if (async) {
		struct msm_pending_timer *timer =
			&kms->pending_timers[drm_crtc_index(async_crtc)];

		/* async updates are limited to single-crtc updates: */
		WARN_ON(crtc_mask != drm_crtc_mask(async_crtc));

		/*
		 * Start timer if we don't already have an update pending
		 * on this crtc:
		 */
		if (!(kms->pending_crtc_mask & crtc_mask)) {
			ktime_t vsync_time, wakeup_time;

			kms->pending_crtc_mask |= crtc_mask;

			if (drm_crtc_next_vblank_start(async_crtc, &vsync_time))
				goto fallback;

			wakeup_time = ktime_sub(vsync_time, ms_to_ktime(1));

			msm_hrtimer_queue_work(&timer->work, wakeup_time,
					HRTIMER_MODE_ABS);
		}

		kms->funcs->disable_commit(kms);
		unlock_crtcs(kms, crtc_mask);
		/*
		 * At this point, from drm core's perspective, we
		 * are done with the atomic update, so we can just
		 * go ahead and signal that it is done:
		 */
		drm_atomic_helper_commit_hw_done(state);
		drm_atomic_helper_cleanup_planes(dev, state);

		trace_msm_atomic_commit_tail_finish(async, crtc_mask);

		return;
	}

fallback:
	/*
	 * If there is any async flush pending on updated crtcs, fold
	 * them into the current flush.
	 */
	kms->pending_crtc_mask &= ~crtc_mask;

	vblank_get(kms, crtc_mask);

	/*
	 * Flush hardware updates:
	 */
	trace_msm_atomic_flush_commit(crtc_mask);
	kms->funcs->flush_commit(kms, crtc_mask);
	unlock_crtcs(kms, crtc_mask);
	/*
	 * Wait for flush to complete:
	 */
	trace_msm_atomic_wait_flush_start(crtc_mask);
	kms->funcs->wait_flush(kms, crtc_mask);
	trace_msm_atomic_wait_flush_finish(crtc_mask);

	vblank_put(kms, crtc_mask);

	lock_crtcs(kms, crtc_mask);
	kms->funcs->complete_commit(kms, crtc_mask);
	unlock_crtcs(kms, crtc_mask);
	kms->funcs->disable_commit(kms);

	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_cleanup_planes(dev, state);

	trace_msm_atomic_commit_tail_finish(async, crtc_mask);
}

static void msm_atomic_commit_work(struct work_struct *work)
{
	struct drm_atomic_commit *state = container_of(work,
			struct drm_atomic_commit, commit_work);
	struct drm_device *dev = state->dev;
	struct drm_crtc_state *new_crtc_state;
	struct drm_crtc *crtc;
	ktime_t start = ktime_get();
	s64 commit_time_ms;
	unsigned int i, new_self_refresh_mask = 0;

	drm_atomic_helper_wait_for_fences(dev, state, false);
	drm_atomic_helper_wait_for_dependencies(state);

	for_each_new_crtc_in_state(state, crtc, new_crtc_state, i)
		if (new_crtc_state->self_refresh_active)
			new_self_refresh_mask |= BIT(i);

	msm_atomic_commit_tail(state);

	commit_time_ms = ktime_ms_delta(ktime_get(), start);
	if (commit_time_ms > 0)
		drm_self_refresh_helper_update_avg_times(state,
				(unsigned long)commit_time_ms,
				new_self_refresh_mask);

	drm_atomic_helper_commit_cleanup_done(state);
	drm_atomic_commit_put(state);
}
