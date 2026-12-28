// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PMIC BCL v5 battery current/voltage comparator driver.
 *
 * The register layout, defaults and conversion formulas are derived from
 * the stock bcl_pmic5 driver for YLP-W00 (pmh0101 SID1 and pmih010x SID7).
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/thermal.h>
#include <linux/types.h>

#define BCL_REG_INT_STATUS		0x08
#define BCL_REG_ENABLE			0x46
#define BCL_ENABLE_VAL			0x80
#define BCL_REG_VBAT_ADC		0x76
#define BCL_REG_IBAT_ADC		0x86
#define BCL_REG_VBAT_CHARGER_ADC	0x90
#define BCL_REG_VBAT_CHARGER_CAL	0x91
#define BCL_REG_BOOT_CHECK		0x3050
#define BCL_BOOT_CHECK_MASK		0xffffff7f
#define BCL_BOOT_CHECK_VAL		0x71

#define BCL_VBAT_ADC_SENTINEL_8		0x7f
#define BCL_VBAT_ADC_SENTINEL_16	0x7fff
#define BCL_VBAT_CHARGER_CAL_VAL	0x17

#define BCL_MAX_THRESHOLD_REGS		5
#define BCL_NUM_ZONES			10

struct bcl_pmic5_chip;

struct bcl_pmic5_data {
	u8 lvl0_special;
	u32 vbat_thr_reg[3];
	u8 notify_vph_source;
	int min_value;
	int max_value;
};

static const struct bcl_pmic5_data bcl_pmih010x_data = {
	.lvl0_special = 1,
	.vbat_thr_reg = { 0x48, 0x49, 0x4a },
	.notify_vph_source = 1,
	.min_value = 2250,
	.max_value = 3600,
};

static const struct bcl_pmic5_data bcl_pmh0101_data = {
	.lvl0_special = 0,
	.vbat_thr_reg = { 0x47, 0x49, 0x4a },
	.notify_vph_source = 0,
	.min_value = 1500,
	.max_value = 4000,
};

struct bcl_pmic5_zone {
	struct thermal_zone_device *tzd;
	struct bcl_pmic5_chip *chip;
	struct mutex lock;
	int id;
	int cached;
	int min_vbat;
	int threshold;
	bool cached_valid;
	int irq;
	unsigned int bit;
	bool irq_enabled;
};

struct bcl_pmic5_chip {
	struct device *dev;
	struct regmap *map;
	const struct bcl_pmic5_data *data;
	unsigned int base;
	u8 rev;
	u8 feature_reg;
	u8 feature_reg2;
	u8 pmu_id;
	u8 ibat_scale;
	u8 monitor_mode;
	bool pmic7_threshold;
	bool use_qg_adc_5a;
	bool vph_nb_registered;
	struct nvmem_cell *cal_cell;
	struct notifier_block vph_nb;
	struct bcl_pmic5_zone zones[BCL_NUM_ZONES];
	struct bcl_threshold_data *threshold;
};

struct bcl_threshold_data {
	struct device *dev;
	struct device *class_dev;
	struct regmap *map;
	struct class *class;
	unsigned int base;
	u8 chip_id;
	u8 count;
	u32 regs[BCL_MAX_THRESHOLD_REGS];
	int values[BCL_MAX_THRESHOLD_REGS];
	struct mutex lock;
};

static BLOCKING_NOTIFIER_HEAD(bcl_pmic5_chain);

static struct class *bcl_threshold_class;
static unsigned int bcl_threshold_class_users;
static DEFINE_MUTEX(bcl_threshold_class_lock);

static int bcl_set_adc_value(struct bcl_pmic5_chip *chip, int index, int value,
			     int *adc_out);

static struct bcl_pmic5_zone *bcl_zone_from_tz(struct thermal_zone_device *tz)
{
	return thermal_zone_device_priv(tz);
}

struct bcl_trip_lookup {
	const struct thermal_trip *needle;
	int index;
	int found;
};

static int bcl_trip_lookup_cb(struct thermal_trip *trip, void *data)
{
	struct bcl_trip_lookup *lookup = data;

	if (trip == lookup->needle) {
		lookup->found = 1;
		return 1;
	}

	lookup->index++;

	return 0;
}

static int bcl_get_trip_index(struct thermal_zone_device *tz,
			      const struct thermal_trip *trip)
{
	struct bcl_trip_lookup lookup = {
		.needle = trip,
		.index = 0,
		.found = 0,
	};

	for_each_thermal_trip(tz, bcl_trip_lookup_cb, &lookup);

	return lookup.found ? lookup.index : -EINVAL;
}

static int bcl_set_adc_value(struct bcl_pmic5_chip *chip, int index, int value,
			     int *adc_out)
{
	const struct bcl_pmic5_data *data = chip->data;
	u32 reg;
	int adc;
	int ret;

	if (index < 0 || index >= ARRAY_SIZE(data->vbat_thr_reg))
		return -EINVAL;

	if (value < 1 || value < data->min_value || value > data->max_value)
		return -EINVAL;

	if (index == 0 && data->lvl0_special == 1) {
		int scale = chip->pmic7_threshold ? 1000 : 2000;

		adc = div_s64((s64)value * scale, 49827);
	} else {
		int delta = value - data->min_value;

		if (delta < 0)
			delta = 0;

		adc = div_u64((u64)delta, 25);
	}

	reg = chip->base + data->vbat_thr_reg[index];
	ret = regmap_write(chip->map, reg, adc & 0xff);
	if (ret) {
		dev_err(chip->dev,
			"failed to write vbat threshold reg 0x%04x: %d\n",
			reg, ret);
		return ret;
	}

	*adc_out = adc;

	return 0;
}

static int bcl_config_vph_cb(struct notifier_block *nb, unsigned long val,
			     void *data)
{
	struct bcl_pmic5_chip *chip = container_of(nb, struct bcl_pmic5_chip,
						   vph_nb);
	int value = *(int *)data;
	int adc;
	int ret;

	ret = bcl_set_adc_value(chip, (int)val, value, &adc);
	if (ret)
		dev_err(chip->dev, "failed to set vph threshold regs: %d\n",
			ret);

	return ret ? NOTIFY_BAD : NOTIFY_OK;
}

static int bcl_vbat_read_zone(struct bcl_pmic5_zone *zone, int *temp)
{
	struct bcl_pmic5_chip *chip = zone->chip;
	unsigned int raw;
	int value;
	int ret;

	if (chip->rev > 4) {
		u8 buf[2] = { };

		ret = regmap_bulk_read(chip->map,
				       chip->base + BCL_REG_VBAT_ADC,
				       buf, sizeof(buf));
		if (ret) {
			dev_err(chip->dev,
				"failed to read vbat ADC: %d\n", ret);
			return ret;
		}

		raw = buf[0] | (buf[1] << 8);
		if (raw == BCL_VBAT_ADC_SENTINEL_16) {
			if (!zone->cached_valid)
				return -ENODATA;
			value = zone->cached;
		} else {
			value = div_u64((u64)raw * 194637ULL, 1000000ULL);
		}
	} else {
		ret = regmap_read(chip->map,
				  chip->base + BCL_REG_VBAT_ADC, &raw);
		if (ret) {
			dev_err(chip->dev,
				"failed to read vbat ADC: %d\n", ret);
			return ret;
		}

		if (raw == BCL_VBAT_ADC_SENTINEL_8) {
			if (!zone->cached_valid)
				return -ENODATA;
			value = zone->cached;
		} else {
			value = div_u64((u64)raw * 49827ULL, 1000ULL);
		}
	}

	/*
	 * The stock YLP-W00 thermal HAL consumes this raw battery voltage and
	 * interprets the DT vbat_lvl trips as low-voltage thresholds.  Keep
	 * that mV ABI unchanged here; using this zone with mainline high-temp
	 * cooling maps would require inverted trip values and a separate DTS
	 * change, so do not synthesize a 0 mV reading from an unusable sentinel.
	 */
	zone->cached = value;
	zone->cached_valid = true;
	*temp = value;

	return 0;
}

static int bcl_vbat_get_temp(struct thermal_zone_device *tz, int *temp)
{
	return bcl_vbat_read_zone(bcl_zone_from_tz(tz), temp);
}

static int bcl_vbat_set_trip_temp(struct thermal_zone_device *tz,
				  const struct thermal_trip *trip, int temp)
{
	struct bcl_pmic5_zone *zone = bcl_zone_from_tz(tz);
	struct bcl_pmic5_chip *chip = zone->chip;
	int index;
	int adc;
	int ret;

	index = bcl_get_trip_index(tz, trip);
	if (index < 0 || index >= ARRAY_SIZE(chip->data->vbat_thr_reg))
		return -EINVAL;

	if (zone->min_vbat > 0 && temp < zone->min_vbat) {
		dev_err(chip->dev,
			"user vbat threshold %d lower than minimum %d\n",
			temp, zone->min_vbat);
		return -EINVAL;
	}

	mutex_lock(&zone->lock);
	ret = bcl_set_adc_value(chip, index, temp, &adc);
	mutex_unlock(&zone->lock);

	if (ret) {
		dev_err(chip->dev, "failed to set vbat regs: %d\n", ret);
		return ret;
	}

	if (chip->data->notify_vph_source == 1) {
		ret = notifier_to_errno(blocking_notifier_call_chain(
						&bcl_pmic5_chain, index, &temp));
		if (ret) {
			dev_err(chip->dev,
				"failed to sync VPH threshold via notifier: %d\n",
				ret);
			return ret;
		}
	}

	return 0;
}

static const struct thermal_zone_device_ops bcl_vbat_tzd_ops = {
	.get_temp = bcl_vbat_get_temp,
	.set_trip_temp = bcl_vbat_set_trip_temp,
};

static int bcl_ibat_read_zone(struct bcl_pmic5_zone *zone, int *temp)
{
	struct bcl_pmic5_chip *chip = zone->chip;
	unsigned int loaded;
	int raw;
	int denom;
	int value;
	int ret;

	if (chip->rev > 4) {
		u8 buf[2] = { };

		ret = regmap_bulk_read(chip->map,
				       chip->base + BCL_REG_IBAT_ADC,
				       buf, sizeof(buf));
		if (ret) {
			dev_err(chip->dev,
				"failed to read ibat ADC: %d\n", ret);
			return ret;
		}

		loaded = buf[0] | (buf[1] << 8);
		raw = (s16)loaded;
	} else {
		ret = regmap_read(chip->map,
				  chip->base + BCL_REG_IBAT_ADC, &loaded);
		if (ret) {
			dev_err(chip->dev,
				"failed to read ibat ADC: %d\n", ret);
			return ret;
		}

		raw = (s8)loaded;
	}

	if (loaded == 0) {
		*temp = zone->cached;
		return 0;
	}

	denom = chip->use_qg_adc_5a ? 2000 : 10000;

	if (chip->rev > 4) {
		value = div_s64((s64)raw * chip->ibat_scale * 61037,
				1000000);
	} else {
		int factor = chip->rev == 4 ? 93753 : 78127;

		value = div_s64((s64)raw * chip->ibat_scale * factor, denom);
	}

	zone->cached = value;
	*temp = value;

	return 0;
}

static int bcl_ibat_get_temp(struct thermal_zone_device *tz, int *temp)
{
	return bcl_ibat_read_zone(bcl_zone_from_tz(tz), temp);
}

static int bcl_ibat_set_trips(struct thermal_zone_device *tz, int low,
			      int high)
{
	struct bcl_pmic5_zone *zone = bcl_zone_from_tz(tz);
	struct bcl_pmic5_chip *chip = zone->chip;
	int reg;
	int factor;
	int code;
	int ret;

	mutex_lock(&zone->lock);

	if (zone->threshold == high) {
		mutex_unlock(&zone->lock);
		return 0;
	}

	if (high == INT_MAX) {
		zone->threshold = high;
		mutex_unlock(&zone->lock);
		return 0;
	}

	switch (zone->id) {
	case 0:
	case 8:
		reg = 0x4b;
		break;
	case 1:
	case 9:
		reg = 0x4c;
		if (chip->rev >= 4 && (chip->feature_reg & BIT(2)))
			reg = 0x4d;
		break;
	default:
		mutex_unlock(&zone->lock);
		return 0;
	}

	if (chip->rev > 4)
		factor = chip->ibat_scale * 156255;
	else
		factor = chip->ibat_scale *
			 (chip->rev == 4 ? 93753 : 78127);

	if (!factor) {
		mutex_unlock(&zone->lock);
		return -EINVAL;
	}

	if (chip->use_qg_adc_5a)
		code = div_s64((s64)high * 4000, factor);
	else
		code = div_s64((s64)high *
			       (chip->pmic7_threshold ? 10000 : 20000),
			       factor);

	ret = regmap_write(chip->map, chip->base + reg, code & 0xff);
	if (ret) {
		dev_err(chip->dev,
			"failed to write ibat threshold reg 0x%04x: %d\n",
			chip->base + reg, ret);
		mutex_unlock(&zone->lock);
		return ret;
	}

	zone->threshold = high;
	mutex_unlock(&zone->lock);

	return 0;
}

static const struct thermal_zone_device_ops bcl_ibat_tzd_ops = {
	.get_temp = bcl_ibat_get_temp,
	.set_trips = bcl_ibat_set_trips,
};

static int bcl_lvl_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct bcl_pmic5_zone *zone = bcl_zone_from_tz(tz);
	struct bcl_pmic5_chip *chip = zone->chip;
	unsigned int status;
	int value;
	int ret;

	ret = regmap_read(chip->map, chip->base + BCL_REG_INT_STATUS,
			  &status);
	if (ret) {
		dev_err(chip->dev, "failed to read BCL status: %d\n", ret);
		return ret;
	}

	switch (zone->id) {
	case 5:
		value = status & BIT(0);
		break;
	case 6:
		value = status & BIT(1);
		break;
	case 7:
		value = status & BIT(2);
		break;
	default:
		return -EINVAL;
	}

	zone->cached = value;
	*temp = value;

	return 0;
}

static int bcl_lvl_set_trips(struct thermal_zone_device *tz, int low,
			     int high)
{
	struct bcl_pmic5_zone *zone = bcl_zone_from_tz(tz);

	mutex_lock(&zone->lock);

	if (zone->irq >= 0) {
		if (high == INT_MAX) {
			if (zone->irq_enabled) {
				disable_irq_nosync(zone->irq);
				irq_set_irq_wake(zone->irq, 0);
				zone->irq_enabled = false;
			}
		} else {
			if (!zone->irq_enabled) {
				enable_irq(zone->irq);
				irq_set_irq_wake(zone->irq, 1);
				zone->irq_enabled = true;
			}
		}
	}

	mutex_unlock(&zone->lock);

	return 0;
}

static int bcl_lvl_get_trend(struct thermal_zone_device *tz,
			     const struct thermal_trip *trip,
			     enum thermal_trend *trend)
{
	struct bcl_pmic5_zone *zone = bcl_zone_from_tz(tz);
	int temp = zone->cached;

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

static const struct thermal_zone_device_ops bcl_lvl_tzd_ops = {
	.get_temp = bcl_lvl_get_temp,
	.set_trips = bcl_lvl_set_trips,
	.get_trend = bcl_lvl_get_trend,
};

static irqreturn_t bcl_handle_irq(int irq, void *dev_id)
{
	struct bcl_pmic5_zone *zone = dev_id;
	struct bcl_pmic5_chip *chip = zone->chip;
	unsigned int status;
	int ret;

	ret = regmap_read(chip->map, chip->base + BCL_REG_INT_STATUS,
			  &status);
	if (ret) {
		dev_err(chip->dev, "failed to read BCL status: %d\n", ret);
		return IRQ_HANDLED;
	}

	if (status & zone->bit)
		dev_dbg(chip->dev, "BCL %s irq status=0x%x\n",
			zone->id == 5 ? "lvl0" : zone->id == 6 ? "lvl1" : "lvl2",
			status);

	if (zone->tzd)
		thermal_zone_device_update(zone->tzd,
					   THERMAL_EVENT_UNSPECIFIED);

	return IRQ_HANDLED;
}

static int bcl_probe_vbat(struct platform_device *pdev,
			  struct bcl_pmic5_chip *chip)
{
	struct bcl_pmic5_zone *zone = &chip->zones[2];
	unsigned int raw = 0;
	int ret;

	zone->chip = chip;
	zone->id = 2;
	zone->irq = -1;
	mutex_init(&zone->lock);

	ret = regmap_read(chip->map,
			  chip->base + chip->data->vbat_thr_reg[2], &raw);
	if (ret) {
		dev_err(chip->dev,
			"failed to read vbat threshold reg 0x%04x: %d\n",
			chip->base + chip->data->vbat_thr_reg[2], ret);
	} else if (raw) {
		zone->min_vbat = raw * 25 + chip->data->min_value;
	}

	zone->tzd = devm_thermal_of_zone_register(chip->dev, 2, zone,
						  &bcl_vbat_tzd_ops);
	if (IS_ERR(zone->tzd)) {
		ret = PTR_ERR(zone->tzd);
		zone->tzd = NULL;
		if (ret == -ENODEV) {
			dev_dbg(chip->dev, "no vbat thermal zone for this PMIC\n");
			return 0;
		}
		if (ret == -EPROBE_DEFER)
			return ret;
		return dev_err_probe(chip->dev, ret,
				     "failed to register vbat thermal zone\n");
	}

	return 0;
}

static bool bcl_ibat_uses_2s(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	struct nvmem_cell *cell;
	const char *name;
	void *buf;
	size_t len;
	u32 val = 0;
	bool ret = false;

	if (of_property_read_string(node, "nvmem-cell-names", &name))
		return false;

	cell = nvmem_cell_get(dev, name);
	if (IS_ERR(cell))
		return false;

	buf = nvmem_cell_read(cell, &len);
	nvmem_cell_put(cell);
	if (IS_ERR(buf))
		return false;

	if (len > 0 && len <= sizeof(val))
		memcpy(&val, buf, len);

	kfree(buf);

	if (val == 1)
		ret = true;

	return ret;
}

static int bcl_probe_ibat_ids(struct bcl_pmic5_chip *chip,
			      const int *ids, int num_ids)
{
	int registered = 0;
	int i;

	for (i = 0; i < num_ids; i++) {
		struct bcl_pmic5_zone *zone = &chip->zones[ids[i]];
		int ret;

		zone->chip = chip;
		zone->id = ids[i];
		zone->irq = -1;
		mutex_init(&zone->lock);

		zone->tzd = devm_thermal_of_zone_register(chip->dev, ids[i],
							  zone,
							  &bcl_ibat_tzd_ops);
		if (IS_ERR(zone->tzd)) {
			ret = PTR_ERR(zone->tzd);
			zone->tzd = NULL;
			if (ret == -ENODEV)
				continue;
			if (ret == -EPROBE_DEFER)
				return ret;
			return dev_err_probe(chip->dev, ret,
					     "failed to register ibat thermal zone %d\n",
					     ids[i]);
		}

		registered++;
		thermal_zone_device_update(zone->tzd,
					   THERMAL_EVENT_UNSPECIFIED);
	}

	return registered ? 0 : -ENODEV;
}

static int bcl_probe_ibat(struct platform_device *pdev,
			  struct bcl_pmic5_chip *chip)
{
	static const int ids_2s[] = { 8, 9 };
	static const int ids_1s[] = { 0, 1 };
	int ret;

	if (bcl_ibat_uses_2s(pdev)) {
		ret = bcl_probe_ibat_ids(chip, ids_2s,
					 ARRAY_SIZE(ids_2s));
		if (ret != -ENODEV)
			return ret;
		dev_warn(chip->dev,
			 "no 2s ibat thermal zones, falling back to 1s zones\n");
	}

	ret = bcl_probe_ibat_ids(chip, ids_1s, ARRAY_SIZE(ids_1s));
	if (ret == -ENODEV) {
		dev_dbg(chip->dev, "no ibat thermal zones for this PMIC\n");
		return 0;
	}

	return ret;
}

static int bcl_lvl_init(struct platform_device *pdev,
			struct bcl_pmic5_chip *chip, int id)
{
	static const char * const irq_names[] = {
		"bcl-lvl0", "bcl-lvl1", "bcl-lvl2"
	};
	struct bcl_pmic5_zone *zone = &chip->zones[id];
	struct device *dev = &pdev->dev;
	int irq;
	int ret;

	zone->chip = chip;
	zone->id = id;
	zone->bit = BIT(id - 5);
	zone->irq = -1;
	mutex_init(&zone->lock);

	irq = platform_get_irq_byname(pdev, irq_names[id - 5]);
	if (irq < 0)
		return dev_err_probe(dev, irq, "failed to get %s\n",
				     irq_names[id - 5]);

	ret = devm_request_threaded_irq(dev, irq, NULL, bcl_handle_irq,
					IRQF_ONESHOT, irq_names[id - 5], zone);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request %s\n",
				     irq_names[id - 5]);

	disable_irq_nosync(irq);
	zone->irq = irq;
	zone->irq_enabled = false;

	zone->tzd = devm_thermal_of_zone_register(dev, id, zone,
						  &bcl_lvl_tzd_ops);
	if (IS_ERR(zone->tzd)) {
		ret = PTR_ERR(zone->tzd);
		zone->tzd = NULL;
		enable_irq(irq);
		zone->irq = -1;
		if (ret == -EPROBE_DEFER)
			return ret;
		return dev_err_probe(dev, ret,
				     "failed to register BCL lvl%d thermal zone\n",
				     id - 5);
	}

	thermal_zone_device_update(zone->tzd, THERMAL_EVENT_UNSPECIFIED);

	return 0;
}

/*
 * BCL_CHIP sysfs nodes: L0/L1/L2/H0/H1 map to the threshold registers
 * listed by the DT bcl_threshold_register property.  Writing 0 restores
 * the register value captured at probe time.
 */
struct bcl_threshold_attr {
	struct device_attribute dev_attr;
	int index;
};

static ssize_t bcl_threshold_show(struct device *dev,
				  struct device_attribute *dev_attr, char *buf)
{
	struct bcl_threshold_data *thr = dev_get_drvdata(dev);
	struct bcl_threshold_attr *attr =
		container_of(dev_attr, struct bcl_threshold_attr, dev_attr);

	return sysfs_emit(buf, "%d\n", thr->values[attr->index]);
}

static ssize_t bcl_threshold_store(struct device *dev,
				   struct device_attribute *dev_attr,
				   const char *buf, size_t count)
{
	struct bcl_threshold_data *thr = dev_get_drvdata(dev);
	struct bcl_threshold_attr *attr =
		container_of(dev_attr, struct bcl_threshold_attr, dev_attr);
	int value;
	int ret;

	ret = kstrtoint(buf, 10, &value);
	if (ret)
		return ret;

	if (value < 0 || value > 0xff)
		return -EINVAL;

	mutex_lock(&thr->lock);
	if (value == 0)
		value = thr->values[attr->index];

	ret = regmap_write(thr->map,
			   thr->base + thr->regs[attr->index],
			   value & 0xff);
	mutex_unlock(&thr->lock);
	if (ret)
		return ret;

	dev_dbg(dev, "wrote threshold %s value %d\n",
		attr->dev_attr.attr.name, value);

	return count;
}

#define BCL_THRESHOLD_ATTR(_name, _index)				\
	{								\
		.dev_attr = __ATTR(_name, 0644, bcl_threshold_show,	\
				   bcl_threshold_store),		\
		.index = _index,					\
	}

static struct bcl_threshold_attr bcl_threshold_attrs[] = {
	BCL_THRESHOLD_ATTR(L0, 0),
	BCL_THRESHOLD_ATTR(L1, 1),
	BCL_THRESHOLD_ATTR(L2, 2),
	BCL_THRESHOLD_ATTR(H0, 3),
	BCL_THRESHOLD_ATTR(H1, 4),
};

static struct class *bcl_threshold_class_get(void)
{
	struct class *cls;

	mutex_lock(&bcl_threshold_class_lock);
	if (!bcl_threshold_class) {
		bcl_threshold_class = class_create("BCL_CHIP");
		if (IS_ERR(bcl_threshold_class)) {
			cls = bcl_threshold_class;
			bcl_threshold_class = NULL;
			mutex_unlock(&bcl_threshold_class_lock);
			return cls;
		}
	}
	bcl_threshold_class_users++;
	cls = bcl_threshold_class;
	mutex_unlock(&bcl_threshold_class_lock);

	return cls;
}

static void bcl_threshold_class_put(void)
{
	struct class *cls = NULL;

	mutex_lock(&bcl_threshold_class_lock);
	if (bcl_threshold_class_users)
		bcl_threshold_class_users--;
	if (!bcl_threshold_class_users) {
		cls = bcl_threshold_class;
		bcl_threshold_class = NULL;
	}
	mutex_unlock(&bcl_threshold_class_lock);

	if (cls)
		class_destroy(cls);
}

static void bcl_threshold_remove(struct bcl_pmic5_chip *chip)
{
	struct bcl_threshold_data *thr = chip->threshold;

	if (!thr)
		return;

	chip->threshold = NULL;

	if (thr->class_dev) {
		device_unregister(thr->class_dev);
		thr->class_dev = NULL;
	}
	bcl_threshold_class_put();
}

static void bcl_threshold_setup(struct platform_device *pdev,
				struct bcl_pmic5_chip *chip)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	struct bcl_threshold_data *thr;
	struct class *cls;
	unsigned int raw;
	u8 count;
	int ret;
	int i;

	if (of_property_read_u8(node, "bcl_threshold_register_count",
				&count)) {
		dev_err(dev, "unable to get bcl_threshold_register_count\n");
		return;
	}

	if (!count || count > BCL_MAX_THRESHOLD_REGS) {
		dev_err(dev, "invalid bcl_threshold_register_count %u\n",
			count);
		return;
	}

	thr = devm_kzalloc(dev, sizeof(*thr), GFP_KERNEL);
	if (!thr)
		return;

	thr->dev = dev;
	thr->map = chip->map;
	thr->base = chip->base;
	thr->count = count;
	mutex_init(&thr->lock);

	ret = of_property_read_u32_array(node, "bcl_threshold_register",
					 thr->regs, count);
	if (ret) {
		dev_err(dev, "unable to get bcl_threshold_register: %d\n",
			ret);
		return;
	}

	for (i = 0; i < count; i++) {
		ret = regmap_read(chip->map, chip->base + thr->regs[i], &raw);
		if (ret) {
			dev_err(dev,
				"failed to read threshold reg 0x%04x: %d\n",
				chip->base + thr->regs[i], ret);
			return;
		}
		thr->values[i] = raw;
	}

	ret = of_property_read_u8(node, "bcl_chip", &thr->chip_id);
	if (ret) {
		dev_err(dev, "unable to get bcl_chip: %d\n", ret);
		return;
	}

	cls = bcl_threshold_class_get();
	if (IS_ERR(cls)) {
		ret = PTR_ERR(cls);
		dev_err(dev, "unable to create bcl threshold class: %d\n", ret);
		return;
	}

	thr->class = cls;
	thr->class_dev = device_create(cls, NULL, 0, thr, "bcl_0x%04x_%d",
				       chip->base, thr->chip_id);
	if (IS_ERR(thr->class_dev)) {
		ret = PTR_ERR(thr->class_dev);
		thr->class_dev = NULL;
		bcl_threshold_class_put();
		dev_err(dev, "unable to create bcl threshold device: %d\n",
			ret);
		return;
	}

	for (i = 0; i < count; i++) {
		ret = device_create_file(thr->class_dev,
					 &bcl_threshold_attrs[i].dev_attr);
		if (ret) {
			dev_err(dev,
				"unable to create bcl threshold attribute %d: %d\n",
				i, ret);
			device_unregister(thr->class_dev);
			thr->class_dev = NULL;
			bcl_threshold_class_put();
			return;
		}
	}

	chip->threshold = thr;
}

static void bcl_unreg_vph_notifier(void *data)
{
	struct bcl_pmic5_chip *chip = data;

	if (chip->vph_nb_registered) {
		blocking_notifier_chain_unregister(&bcl_pmic5_chain,
						   &chip->vph_nb);
		chip->vph_nb_registered = false;
	}
}

static int bcl_parse_pmu_id(struct device_node *node, u8 *pmu_id)
{
	u32 val;
	int ret;

	ret = of_property_read_u32_index(node, "interrupts", 0, &val);
	if (ret)
		return ret;

	if (val != 1 && val != 7)
		return -EINVAL;

	*pmu_id = val;

	return 0;
}

static int bcl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	struct bcl_pmic5_chip *chip;
	static const struct {
		const char *name;
		u32 reg;
	} defaults[] = {
		{ "qcom,bcl_vbat_thr_l1", 0x49 },
		{ "qcom,bcl_vbat_deb_l0", 0x50 },
		{ "qcom,bcl_vbat_deb_l2", 0x52 },
		{ "qcom,bcl_vbat_deb_bf", 0x54 },
		{ "qcom,bcl_ibat_deb_bf", 0x59 },
		{ "qcom,bcl_ibat_high", 0x4b },
		{ "qcom,bcl_ibat_too_high_rev4", 0x4d },
		{ "qcom,bcl_vbat_charger_adc", 0x90 },
		{ "qcom,bcl_vbat_clr_l0", 0x65 },
		{ "qcom,bcl_comp_vcmp_ctl", 0x44 },
	};
	void *buf;
	size_t len;
	unsigned int raw;
	u32 value;
	int ret;
	int i;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = dev;
	chip->data = of_device_get_match_data(dev);
	if (!chip->data)
		return -EINVAL;

	chip->map = dev_get_regmap(dev->parent, NULL);
	if (!chip->map)
		return -ENXIO;

	ret = of_property_read_u32(node, "reg", &chip->base);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read reg\n");

	chip->base &= 0xffff;

	ret = bcl_parse_pmu_id(node, &chip->pmu_id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse BCL pmu id\n");

	if (chip->pmu_id == 7) {
		chip->cal_cell = devm_nvmem_cell_get(dev,
						     "bcl_adc_calibration");
		if (IS_ERR(chip->cal_cell)) {
			ret = PTR_ERR(chip->cal_cell);
			chip->cal_cell = NULL;
			if (ret == -EPROBE_DEFER)
				return ret;
			dev_err(dev, "failed to get nvmem cell: %d\n", ret);
		}
	}

	chip->pmic7_threshold = of_property_read_bool(node,
						      "qcom,pmic7-threshold");
	chip->use_qg_adc_5a = of_property_read_bool(node,
						    "qcom,ibat-use-qg-adc-5a");

	if (of_property_present(node, "qcom,bcl-mon-vbat-only"))
		chip->monitor_mode = 1;
	else if (of_property_present(node, "qcom,bcl-mon-ibat-only"))
		chip->monitor_mode = 2;
	else
		chip->monitor_mode = 0;

	/*
	 * The board bcl_adc_calibration nvmem cell is the 16-bit PMIC7 ADC
	 * calibration consumed below, not the 1-byte IBAT scale selector.
	 * Platform firmware does not provide a separate scale selector, so
	 * keep the default factor instead of rejecting calibration data.
	 */
	chip->ibat_scale = 10;

	for (i = 0; i < ARRAY_SIZE(defaults); i++) {
		if (of_property_read_u32(node, defaults[i].name, &value))
			continue;

		ret = regmap_write(chip->map, chip->base + defaults[i].reg,
				   value & 0xff);
		if (ret) {
			dev_err(dev,
				"failed to set %s (reg 0x%04x) to %u: %d\n",
				defaults[i].name, chip->base + defaults[i].reg,
				value & 0xff, ret);
			return ret;
		}
	}

	if (chip->pmu_id == 7 && chip->cal_cell) {
		buf = nvmem_cell_read(chip->cal_cell, &len);
		if (IS_ERR(buf))
			return dev_err_probe(dev, PTR_ERR(buf),
					     "failed to read bcl adc calibration\n");

		if (len != 2) {
			kfree(buf);
			dev_err(dev, "nvmem len:%zu error\n", len);
			return -EINVAL;
		}

		{
			s16 cal;

			memcpy(&cal, buf, sizeof(cal));
			kfree(buf);

			if (cal != (s16)0x8000) {
				ret = regmap_read(chip->map,
						  chip->base + BCL_REG_VBAT_CHARGER_CAL,
						  &raw);
				if (ret)
					return ret;
				if (raw == 0) {
					ret = regmap_write(chip->map,
							   chip->base + BCL_REG_VBAT_CHARGER_CAL,
							   BCL_VBAT_CHARGER_CAL_VAL);
					if (ret)
						return ret;
				}
			}
		}
	}

	ret = regmap_read(chip->map, chip->base + 1, &raw);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read BCL revision\n");
	chip->rev = raw;

	ret = regmap_read(chip->map, chip->base, &raw);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read BCL subtype\n");

	if (chip->rev >= 4) {
		ret = regmap_read(chip->map, chip->base + 0xe, &raw);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to read BCL feature reg\n");
		chip->feature_reg = raw;

		ret = regmap_read(chip->map, chip->base + 0xf, &raw);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to read BCL feature reg2\n");
		chip->feature_reg2 = raw;
	}

	if (chip->monitor_mode == 1 || chip->monitor_mode == 2) {
		ret = regmap_read(chip->map, BCL_REG_BOOT_CHECK, &raw);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to read BCL boot check\n");
		if ((raw & BCL_BOOT_CHECK_MASK) != BCL_BOOT_CHECK_VAL) {
			if (chip->monitor_mode == 2)
				return -ENODEV;
			if (chip->monitor_mode == 1)
				chip->monitor_mode = 0;
		}
	}

	if (chip->monitor_mode != 2) {
		ret = bcl_probe_vbat(pdev, chip);
		if (ret)
			return ret;
	}

	if (chip->monitor_mode != 1) {
		ret = bcl_probe_ibat(pdev, chip);
		if (ret)
			return ret;
	}

	for (i = 5; i <= 7; i++) {
		ret = bcl_lvl_init(pdev, chip, i);
		if (ret)
			return ret;
	}

	ret = regmap_write(chip->map, chip->base + BCL_REG_ENABLE,
			   BCL_ENABLE_VAL);
	if (ret)
		dev_err(dev, "failed to enable BCL block: %d\n", ret);

	if (chip->data->notify_vph_source == 0) {
		chip->vph_nb.notifier_call = bcl_config_vph_cb;
		ret = blocking_notifier_chain_register(&bcl_pmic5_chain,
						       &chip->vph_nb);
		if (ret) {
			dev_err(dev, "failed to register vph notifier: %d\n",
				ret);
		} else {
			chip->vph_nb_registered = true;
			ret = devm_add_action_or_reset(dev,
						       bcl_unreg_vph_notifier,
						       chip);
			if (ret)
				return ret;
		}
	}

	bcl_threshold_setup(pdev, chip);

	platform_set_drvdata(pdev, chip);

	return 0;
}

static void bcl_remove(struct platform_device *pdev)
{
	struct bcl_pmic5_chip *chip = platform_get_drvdata(pdev);

	/* devm unregisters the notifier; threshold class needs manual cleanup. */
	bcl_threshold_remove(chip);
}

static const struct of_device_id bcl_pmic5_match_table[] = {
	{ .compatible = "qcom,bcl-v5", .data = &bcl_pmih010x_data },
	{ .compatible = "qcom,pmh0101-bcl-v5", .data = &bcl_pmh0101_data },
	{ }
};
MODULE_DEVICE_TABLE(of, bcl_pmic5_match_table);

static struct platform_driver bcl_pmic5_driver = {
	.probe = bcl_probe,
	.remove = bcl_remove,
	.driver = {
		.name = "qcom-bcl-pmic5",
		.of_match_table = bcl_pmic5_match_table,
	},
};
module_platform_driver(bcl_pmic5_driver);

MODULE_DESCRIPTION("Qualcomm PMIC BCL v5 driver");
MODULE_LICENSE("GPL");
