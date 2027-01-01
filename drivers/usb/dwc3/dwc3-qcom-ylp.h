/* SPDX-License-Identifier: GPL-2.0 */
/*
 * YLP-W00 board-specific DWC3 QCOM glue quirks.
 *
 * Kept separate from the generic Qualcomm DWC3 wrapper so board machine
 * checks, the USB GDSC s2idle notifier and the YLP PM state transitions stay
 * in a board/quirk layer.
 */
#ifndef _DWC3_QCOM_YLP_H
#define _DWC3_QCOM_YLP_H

#include <linux/device.h>
#include <linux/notifier.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>

struct dwc3;

struct dwc3_qcom_ylp {
	struct notifier_block	nb;
	struct device		*dev;
	struct dwc3		*dwc;
	bool			enabled;
	bool			prepare_ref;
	bool			keep_alive;
	struct usb_role_switch	*role_sw;
	struct work_struct	role_work;
	spinlock_t		role_lock;
	enum usb_role		role;
};

static inline bool dwc3_qcom_ylp_is_enabled(const struct dwc3_qcom_ylp *ylp)
{
	return ylp->enabled;
}

int dwc3_qcom_ylp_init(struct dwc3_qcom_ylp *ylp, struct device *dev,
		       struct dwc3 *dwc);
void dwc3_qcom_ylp_remove(struct dwc3_qcom_ylp *ylp);
bool dwc3_qcom_ylp_keep_gadget_alive(struct dwc3_qcom_ylp *ylp);
bool dwc3_qcom_ylp_prepare_abort(struct dwc3_qcom_ylp *ylp);
int dwc3_qcom_ylp_pm_suspend(struct dwc3_qcom_ylp *ylp);
bool dwc3_qcom_ylp_keep_alive_leave(struct dwc3_qcom_ylp *ylp);
int dwc3_qcom_ylp_resume_check(struct dwc3_qcom_ylp *ylp);
bool dwc3_qcom_ylp_runtime_suspend_blocked(struct dwc3_qcom_ylp *ylp);
void dwc3_qcom_ylp_complete(struct dwc3_qcom_ylp *ylp);
void dwc3_qcom_ylp_report_resume_error(struct dwc3_qcom_ylp *ylp, int ret);

#endif /* _DWC3_QCOM_YLP_H */
