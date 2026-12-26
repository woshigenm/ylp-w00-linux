/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _TRACE_HOOK_GUNYAH_H
#define _TRACE_HOOK_GUNYAH_H

#include <linux/types.h>

struct gunyah_hypercall_vcpu_run_resp;
struct gunyah_vcpu;
struct gunyah_vm;

static inline void trace_android_rvh_gh_before_vcpu_run(u16 vmid, u32 vcpu_id)
{
}

static inline void
trace_android_rvh_gh_after_vcpu_run(u16 vmid, u32 vcpu_id, int hcall_ret,
				    const struct gunyah_hypercall_vcpu_run_resp *resp)
{
}

static inline void trace_android_rvh_gh_vm_release(u16 vmid, struct gunyah_vm *ghvm)
{
}

static inline void trace_android_rvh_gh_vcpu_release(u16 vmid, struct gunyah_vcpu *vcpu)
{
}

static inline void trace_android_rvh_gh_note_fw_parcel(struct gunyah_vm *ghvm, u16 ghvm_vmid,
						       u32 fw_mem_handle)
{
}

#endif
