// SPDX-License-Identifier: GPL-2.0
/*
 * YLP-W00 board-specific DWC3 QCOM glue quirks.
 */

#include <linux/device.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/pm_domain.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/usb/gadget.h>
#include <linux/usb/role.h>

#include "core.h"
#include "dwc3-qcom-ylp.h"

struct dwc3_qcom_ylp_hold {
	struct notifier_block	nb;
	struct dwc3_qcom_ylp	*ylp;
};

/*
 * Keep a bound peripheral gadget enumerated across s2idle. The DWC3 core and
 * PHY stay initialized and the USB GDSC must not be gated by genpd, otherwise
 * the host sees a disconnect until the next wakeup.
 */
bool dwc3_qcom_ylp_keep_gadget_alive(struct dwc3_qcom_ylp *ylp)
{
	struct dwc3 *dwc = ylp->dwc;

	return ylp->enabled &&
	       pm_suspend_target_state == PM_SUSPEND_TO_IDLE &&
	       !dwc->xhci &&
	       (dwc->softconnect || dwc->connected || dwc->pending_events);
}

static int dwc3_qcom_ylp_genpd_keep(struct notifier_block *nb,
				    unsigned long event, void *data)
{
	struct dwc3_qcom_ylp_hold *hold =
		container_of(nb, struct dwc3_qcom_ylp_hold, nb);

	if (event != GENPD_NOTIFY_PRE_OFF ||
	    !dwc3_qcom_ylp_keep_gadget_alive(hold->ylp))
		return NOTIFY_DONE;

	return notifier_from_errno(-EBUSY);
}

static void dwc3_qcom_ylp_remove_hold(void *data)
{
	dev_pm_genpd_remove_notifier(data);
}

static int dwc3_qcom_ylp_add_hold(struct device *dev,
				  struct dwc3_qcom_ylp *ylp)
{
	struct dwc3_qcom_ylp_hold *hold;
	int ret;

	hold = devm_kzalloc(dev, sizeof(*hold), GFP_KERNEL);
	if (!hold)
		return -ENOMEM;

	hold->ylp = ylp;
	hold->nb.notifier_call = dwc3_qcom_ylp_genpd_keep;
	ret = dev_pm_genpd_add_notifier(dev, &hold->nb);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dev, dwc3_qcom_ylp_remove_hold, dev);
}

static int dwc3_qcom_ylp_role_set(struct usb_role_switch *sw,
				  enum usb_role role)
{
	struct dwc3_qcom_ylp *ylp = usb_role_switch_get_drvdata(sw);
	unsigned long flags;

	spin_lock_irqsave(&ylp->role_lock, flags);
	ylp->role = role;
	spin_unlock_irqrestore(&ylp->role_lock, flags);

	queue_work(system_freezable_wq, &ylp->role_work);
	return 0;
}

static enum usb_role dwc3_qcom_ylp_role_get(struct usb_role_switch *sw)
{
	struct dwc3_qcom_ylp *ylp = usb_role_switch_get_drvdata(sw);
	unsigned long flags;
	enum usb_role role;

	spin_lock_irqsave(&ylp->role_lock, flags);
	role = ylp->role;
	spin_unlock_irqrestore(&ylp->role_lock, flags);

	return role;
}

static void dwc3_qcom_ylp_role_work(struct work_struct *work)
{
	struct dwc3_qcom_ylp *ylp = container_of(work, struct dwc3_qcom_ylp,
						 role_work);
	struct usb_gadget *gadget = ylp->dwc->gadget;
	unsigned long flags;
	enum usb_role role;
	bool data_attached;

	if (!gadget)
		return;

	spin_lock_irqsave(&ylp->role_lock, flags);
	role = ylp->role;
	spin_unlock_irqrestore(&ylp->role_lock, flags);

	/*
	 * UCSI reports USB_ROLE_DEVICE for a host/data-capable partner and
	 * USB_ROLE_NONE on detach.  In peripheral-only mode the DWC3 VBUS
	 * override stays enabled, so update the UDC VBUS state explicitly to
	 * make the gadget disconnect and emit USB_STATE=DISCONNECTED.
	 */
	data_attached = role == USB_ROLE_DEVICE;
	dev_info(ylp->dev, "UCSI USB role=%s data=%s\n",
		 usb_role_string(role), data_attached ? "attached" : "detached");
	usb_udc_vbus_handler(gadget, data_attached);
}

static int dwc3_qcom_ylp_register_role_switch(struct device *dev,
					      struct dwc3_qcom_ylp *ylp)
{
	struct usb_role_switch_desc desc = {};
	int ret;

	if (ylp->dwc->dr_mode != USB_DR_MODE_PERIPHERAL ||
	    !device_property_read_bool(dev, "usb-role-switch"))
		return 0;

	desc.fwnode = dev_fwnode(dev);
	desc.set = dwc3_qcom_ylp_role_set;
	desc.get = dwc3_qcom_ylp_role_get;
	desc.driver_data = ylp;
	desc.name = dev_name(dev);

	ylp->role_sw = usb_role_switch_register(dev, &desc);
	if (IS_ERR(ylp->role_sw)) {
		ret = PTR_ERR(ylp->role_sw);
		ylp->role_sw = NULL;
		dev_err_probe(dev, ret, "failed to register USB role switch\n");
		return ret;
	}

	return 0;
}

int dwc3_qcom_ylp_init(struct dwc3_qcom_ylp *ylp, struct device *dev,
		       struct dwc3 *dwc)
{
	int ret;

	ylp->dev = dev;
	ylp->dwc = dwc;
	ylp->enabled = of_machine_is_compatible("honor,ylp-w00");
	if (!ylp->enabled)
		return 0;

	spin_lock_init(&ylp->role_lock);
	ylp->role = USB_ROLE_DEVICE;
	INIT_WORK(&ylp->role_work, dwc3_qcom_ylp_role_work);

	ret = dwc3_qcom_ylp_add_hold(dev, ylp);
	if (ret)
		return ret;

	return dwc3_qcom_ylp_register_role_switch(dev, ylp);
}

void dwc3_qcom_ylp_remove(struct dwc3_qcom_ylp *ylp)
{
	if (!ylp->enabled)
		return;

	if (ylp->role_sw) {
		usb_role_switch_unregister(ylp->role_sw);
		ylp->role_sw = NULL;
	}
	cancel_work_sync(&ylp->role_work);
}

bool dwc3_qcom_ylp_prepare_abort(struct dwc3_qcom_ylp *ylp)
{
	return dwc3_qcom_ylp_keep_gadget_alive(ylp) && ylp->dwc->connected;
}

int dwc3_qcom_ylp_pm_suspend(struct dwc3_qcom_ylp *ylp)
{
	/*
	 * The keepalive path leaves the DWC3/PHY powered and does not
	 * soft-disconnect, but system suspend masks the non-wakeup DWC3
	 * IRQ (no device-mode wake IRQ is armed). A host that already
	 * enumerated the gadget would then time out on EP0 while the AP
	 * sleeps and reset the port. Abort this s2idle attempt instead so USB
	 * remains responsive; wall charging (not connected) still enters
	 * s2idle through the keepalive path. Normally an enumerated gadget is
	 * already rejected in ->prepare(), before any device is suspended;
	 * keep this as a late safety net.
	 */
	if (ylp->dwc->connected) {
		ylp->keep_alive = false;
		return -EBUSY;
	}
	ylp->keep_alive = true;
	return 0;
}

bool dwc3_qcom_ylp_keep_alive_leave(struct dwc3_qcom_ylp *ylp)
{
	if (!ylp->keep_alive)
		return false;

	ylp->keep_alive = false;
	return true;
}

int dwc3_qcom_ylp_resume_check(struct dwc3_qcom_ylp *ylp)
{
	if (ylp->enabled && !dev_pm_genpd_is_on(ylp->dev))
		return -EIO;

	return 0;
}

bool dwc3_qcom_ylp_runtime_suspend_blocked(struct dwc3_qcom_ylp *ylp)
{
	return ylp->enabled &&
	       (ylp->dwc->connected || ylp->dwc->pending_events);
}

void dwc3_qcom_ylp_complete(struct dwc3_qcom_ylp *ylp)
{
	ylp->keep_alive = false;
	if (ylp->prepare_ref) {
		ylp->prepare_ref = false;
		pm_runtime_put_autosuspend(ylp->dev);
	}
}

void dwc3_qcom_ylp_report_resume_error(struct dwc3_qcom_ylp *ylp, int ret)
{
	if (ylp->dev)
		dev_err(ylp->dev, "YLP block path=qscratch rc=%d\n", ret);
}
