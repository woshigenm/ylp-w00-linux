// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm BCL SoC (low battery) thermal zone driver.
 *
 * Polls the battery capacity and exposes 100 - capacity to the "socd"
 * thermal zone, matching the stock bcl_soc module for YLP-W00.
 */

#include <linux/err.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

struct bcl_soc_peripheral {
	struct device *dev;
	struct notifier_block nb;
	struct work_struct work;
	struct mutex lock;
	struct thermal_zone_device *tzd;
	int low_trip;
	int high_trip;
	int last_temp;
};

static bool low_battery;
module_param(low_battery, bool, 0444);
MODULE_PARM_DESC(low_battery, "Report 0% battery if battery capacity is unreadable");

static int bcl_soc_read_soc(struct bcl_soc_peripheral *perph, int *temp)
{
	union power_supply_propval val = { };
	struct power_supply *psy;
	int ret;

	*temp = 0;

	/*
	 * Take a fresh reference for each read.  The battery supply is
	 * registered by a separately loadable module, so caching the pointer
	 * without a reference would leave a stale power_supply after unload.
	 */
	psy = power_supply_get_by_name("battery");
	if (!psy)
		return -ENODEV;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_CAPACITY, &val);
	power_supply_put(psy);
	if (ret) {
		if (ret != -EAGAIN && ret != -EPROBE_DEFER)
			dev_err_ratelimited(perph->dev,
					    "bcl_read_soc battery percentage read error: %d\n",
					    ret);
		if (low_battery) {
			dev_warn(perph->dev, "booting with low battery\n");
			*temp = 100;
			return 0;
		}
		return ret;
	}

	*temp = 100 - val.intval;

	return 0;
}

static int bcl_soc_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct bcl_soc_peripheral *perph = thermal_zone_device_priv(tz);
	int ret;

	ret = bcl_soc_read_soc(perph, temp);
	if (!ret) {
		mutex_lock(&perph->lock);
		perph->last_temp = *temp;
		mutex_unlock(&perph->lock);
	}

	return ret;
}

static int bcl_soc_set_trips(struct thermal_zone_device *tz, int low, int high)
{
	struct bcl_soc_peripheral *perph = thermal_zone_device_priv(tz);

	mutex_lock(&perph->lock);
	if (perph->low_trip == low && perph->high_trip == high) {
		mutex_unlock(&perph->lock);
		return 0;
	}

	perph->low_trip = low;
	perph->high_trip = high;
	queue_work(system_wq, &perph->work);
	mutex_unlock(&perph->lock);

	return 0;
}

static int bcl_soc_get_trend(struct thermal_zone_device *tz,
			     const struct thermal_trip *trip,
			     enum thermal_trend *trend)
{
	struct bcl_soc_peripheral *perph = thermal_zone_device_priv(tz);
	int temp = READ_ONCE(perph->last_temp);

	if (temp >= trip->temperature)
		*trend = THERMAL_TREND_RAISING;
	else if (!trip->hysteresis)
		*trend = THERMAL_TREND_DROPPING;
	else if (temp <= trip->temperature - trip->hysteresis)
		*trend = THERMAL_TREND_DROPPING;
	else
		*trend = THERMAL_TREND_STABLE;

	return 0;
}

static const struct thermal_zone_device_ops bcl_soc_tzd_ops = {
	.get_temp = bcl_soc_get_temp,
	.set_trips = bcl_soc_set_trips,
	.get_trend = bcl_soc_get_trend,
};

static void bcl_evaluate_soc(struct work_struct *work)
{
	struct bcl_soc_peripheral *perph = container_of(work,
							struct bcl_soc_peripheral,
							work);
	int low, high, temp;
	bool updated;
	int ret;

	if (!perph->tzd)
		return;

	ret = bcl_soc_read_soc(perph, &temp);
	if (ret)
		return;

	mutex_lock(&perph->lock);
	perph->last_temp = temp;
	low = perph->low_trip;
	high = perph->high_trip;
	updated = temp <= low || temp >= high;
	mutex_unlock(&perph->lock);

	if (updated)
		thermal_zone_device_update(perph->tzd,
					   THERMAL_EVENT_UNSPECIFIED);
}

static int battery_supply_callback(struct notifier_block *nb,
				   unsigned long event, void *data)
{
	struct bcl_soc_peripheral *perph = container_of(nb,
							struct bcl_soc_peripheral,
							nb);
	struct power_supply *psy = data;

	if (psy && psy->desc && !strcmp(psy->desc->name, "battery"))
		queue_work(system_wq, &perph->work);

	return NOTIFY_OK;
}

static int bcl_soc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bcl_soc_peripheral *perph;
	int ret;

	perph = devm_kzalloc(dev, sizeof(*perph), GFP_KERNEL);
	if (!perph)
		return -ENOMEM;

	perph->dev = dev;
	perph->low_trip = -INT_MAX;
	perph->high_trip = INT_MAX;
	mutex_init(&perph->lock);
	INIT_WORK(&perph->work, bcl_evaluate_soc);
	perph->nb.notifier_call = battery_supply_callback;

	perph->tzd = devm_thermal_of_zone_register(dev, 0, perph,
						    &bcl_soc_tzd_ops);
	if (IS_ERR(perph->tzd)) {
		dev_err(dev, "soc TZ register failed: %ld\n",
			PTR_ERR(perph->tzd));
		return PTR_ERR(perph->tzd);
	}

	ret = power_supply_reg_notifier(&perph->nb);
	if (ret) {
		dev_err(dev, "soc notifier registration error: %d\n", ret);
		return ret;
	}

	platform_set_drvdata(pdev, perph);

	thermal_zone_device_update(perph->tzd, THERMAL_EVENT_UNSPECIFIED);
	queue_work(system_wq, &perph->work);

	return 0;
}

static void bcl_soc_remove(struct platform_device *pdev)
{
	struct bcl_soc_peripheral *perph = platform_get_drvdata(pdev);

	power_supply_unreg_notifier(&perph->nb);
	cancel_work_sync(&perph->work);
}

static const struct of_device_id bcl_soc_match_table[] = {
	{ .compatible = "qcom,msm-bcl-soc" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcl_soc_match_table);

static struct platform_driver bcl_soc_driver = {
	.probe = bcl_soc_probe,
	.remove = bcl_soc_remove,
	.driver = {
		.name = "qcom-bcl-soc",
		.of_match_table = bcl_soc_match_table,
	},
};
module_platform_driver(bcl_soc_driver);

MODULE_DESCRIPTION("Qualcomm BCL SoC thermal driver");
MODULE_LICENSE("GPL");
