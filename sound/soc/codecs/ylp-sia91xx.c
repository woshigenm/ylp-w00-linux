// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal YLP-W00 Si-in smart PA driver (SIA5118x / SIA9196).
 *
 * The amplifier register tables, procedures and trim check are derived
 * from the vendor snd-audio-cust.ko and /odm/firmware/sipa.bin.
 */

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/regmap.h>
#include <sound/control.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "ylp-sia91xx-tables.h"

#define YLP_PA_MAX_CHANNELS	ARRAY_SIZE(ylp_pa_tables)
#define YLP_PA_MAX_GPIO		8
#define YLP_PA_TRIM_BUF_SIZE	16
#define YLP_PA_TRIM_AUX_SIZE	4
#define YLP_PA_REG_BITS		16

struct ylp_shared_gpio {
	unsigned int gpio;
	struct gpio_desc *desc;
	int refs;
};

struct ylp_pa_kcontrol {
	struct snd_kcontrol_new kctl;
	struct soc_enum enum_data;
};

struct ylp_pa {
	struct device *dev;
	struct regmap *regmap;
	int channel;
	u8 type;
	const char *name;
	const struct ylp_pa_table *tbl;

	struct gpio_desc *reset_gpio;
	int reset_group;
	struct gpio_desc *boost_gpio;
	int irq;

	struct mutex lock;
	bool powered;
	bool muted;
	bool faulted;
	u8 status;
	unsigned int irq_fault_count;
	int scene;
	int id_val;
};

static DEFINE_MUTEX(ylp_shared_gpio_lock);
static DEFINE_MUTEX(ylp_pa_probe_lock);
static struct ylp_shared_gpio ylp_shared_gpios[YLP_PA_MAX_GPIO];

static void __ylp_pa_power_off(struct ylp_pa *pa);

/*
 * The SIA interrupt is shared between several amplifiers (GPIO175 for the
 * four SIA5118x, GPIO180 for the two SIA9196).  Vendor sia91xx_interrupt()
 * acknowledges an active interrupt by writing low16(IntReg) to reg 0x09 after
 * a 1-2 ms delay.  Fault bit semantics are not publicly documented, so an
 * active interrupt is treated as a PA fault: latch it and park the amplifier
 * in the proven-safe power-off state instead of continuing to drive the
 * speaker.  Both actions can be disabled for staged bring-up.
 */
static bool ylp_pa_irq_ack = true;
module_param_named(irq_ack, ylp_pa_irq_ack, bool, 0644);
MODULE_PARM_DESC(irq_ack,
		 "Acknowledge active SIA IRQ via reg 0x09 vendor sequence");

static bool ylp_pa_irq_protect = true;
module_param_named(irq_protect, ylp_pa_irq_protect, bool, 0644);
MODULE_PARM_DESC(irq_protect,
		 "Power off and latch fault on active SIA IRQ");

static const char * const ylp_pa_mute_text[] = {
	"Off", "On",
};

static const char * const ylp_pa_scene_text[] = {
	"Playback", "Voice", "Voip", "Receiver", "Factory", "FM",
};

static unsigned int ylp_pa_id_reg(struct ylp_pa *pa)
{
	return pa->type == 7 ? 0x06 : 0x00;
}

/*
 * Vendor sipa_read_reg()/sipa_write_reg(): retry a failed I2C transfer up to
 * five more times with 5 ms sleeps (six attempts total).
 */
static int ylp_pa_reg_read(struct ylp_pa *pa, unsigned int reg,
			   unsigned int *val)
{
	int ret = 0;
	int i;

	for (i = 0; i < 6; i++) {
		ret = regmap_read(pa->regmap, reg, val);
		if (!ret)
			return 0;
		if (i < 5) {
			dev_dbg(pa->dev,
				"ch%d reg 0x%02x read retry %d: %d\n",
				pa->channel, reg, i + 1, ret);
			usleep_range(5000, 5100);
		}
	}
	return ret;
}

static int ylp_pa_reg_write(struct ylp_pa *pa, unsigned int reg,
			    unsigned int val)
{
	int ret = 0;
	int i;

	for (i = 0; i < 6; i++) {
		ret = regmap_write(pa->regmap, reg, val);
		if (!ret)
			return 0;
		if (i < 5) {
			dev_dbg(pa->dev,
				"ch%d reg 0x%02x write 0x%04x retry %d: %d\n",
				pa->channel, reg, val, i + 1, ret);
			usleep_range(5000, 5100);
		}
	}
	return ret;
}

/*
 * Vendor sia91xx IRQ handler reads reg 0x0a (IntReg), reg 0x11 (mask) and
 * reg 0x08, then writes reg 0x09 = low16(reg 0x0a) after a 1-2 ms delay.
 * On an active unmasked interrupt, latch the fault and power the amplifier
 * off; subsequent playback is rejected until the user clears the fault via
 * the "Fault Clear" control.  Other devices sharing the line see no active
 * bit in their own (IntReg & IntMask) and stay silent.
 */
static irqreturn_t ylp_pa_irq_handler(int irq, void *data)
{
	return IRQ_WAKE_THREAD;
}

static irqreturn_t ylp_pa_irq_thread(int irq, void *data)
{
	struct ylp_pa *pa = data;
	unsigned int int_reg = 0, mask_reg = 0, info_reg = 0, active;
	int ret;

	guard(mutex)(&pa->lock);
	if (!pa->powered)
		return IRQ_HANDLED;

	ret = ylp_pa_reg_read(pa, 0x0a, &int_reg);
	if (ret) {
		dev_warn_ratelimited(pa->dev,
				     "ch%d irq read 0x0a failed: %d\n",
				     pa->channel, ret);
		return IRQ_HANDLED;
	}
	ret = ylp_pa_reg_read(pa, 0x11, &mask_reg);
	if (ret) {
		dev_warn_ratelimited(pa->dev,
				     "ch%d irq read 0x11 failed: %d\n",
				     pa->channel, ret);
		return IRQ_HANDLED;
	}
	active = int_reg & mask_reg;
	if (!active) {
		dev_dbg_ratelimited(pa->dev,
				    "ch%d no unmasked irq IntReg=0x%04x IntMask=0x%04x\n",
				    pa->channel, int_reg, mask_reg);
		return IRQ_HANDLED;
	}

	pa->irq_fault_count++;
	ret = ylp_pa_reg_read(pa, 0x08, &info_reg);
	if (ret)
		dev_warn_ratelimited(pa->dev,
				     "ch%d irq read 0x08 failed: %d\n",
				     pa->channel, ret);
	dev_warn_ratelimited(pa->dev,
			     "ch%d irq fault IntReg=0x%04x IntMask=0x%04x Reg08=0x%04x active=0x%04x count=%u\n",
			     pa->channel, int_reg, mask_reg, info_reg, active,
			     pa->irq_fault_count);

	if (ylp_pa_irq_ack) {
		/* Vendor sia91xx_interrupt(): sleep 1-2 ms then ack low16(IntReg). */
		usleep_range(1000, 2000);
		ret = ylp_pa_reg_write(pa, 0x09, int_reg & 0xffff);
		if (ret)
			dev_warn_ratelimited(pa->dev,
					     "ch%d irq ack write 0x09=0x%04x failed: %d\n",
					     pa->channel, int_reg & 0xffff, ret);
	}
	if (ylp_pa_irq_protect) {
		pa->faulted = true;
		dev_err(pa->dev,
			"ch%d fault latched (active=0x%04x), powering off PA\n",
			pa->channel, active);
		__ylp_pa_power_off(pa);
	}
	return IRQ_HANDLED;
}

static struct gpio_desc *ylp_pa_get_shared_gpio(struct device *dev,
						int group)
{
	struct gpio_desc *desc = NULL;
	int i;

	if (group < 0 || group >= YLP_PA_MAX_GPIO)
		return ERR_PTR(-EINVAL);

	mutex_lock(&ylp_shared_gpio_lock);
	for (i = 0; i < YLP_PA_MAX_GPIO; i++) {
		if (ylp_shared_gpios[i].desc &&
		    ylp_shared_gpios[i].gpio == (unsigned int)group) {
			desc = ylp_shared_gpios[i].desc;
			ylp_shared_gpios[i].refs++;
			break;
		}
	}
	if (!desc) {
		desc = gpiod_get(dev, "reset", GPIOD_ASIS);
		if (IS_ERR(desc)) {
			mutex_unlock(&ylp_shared_gpio_lock);
			return desc;
		}
		for (i = 0; i < YLP_PA_MAX_GPIO; i++) {
			if (!ylp_shared_gpios[i].desc) {
				ylp_shared_gpios[i].gpio = group;
				ylp_shared_gpios[i].desc = desc;
				ylp_shared_gpios[i].refs = 1;
				break;
			}
		}
		if (i == YLP_PA_MAX_GPIO) {
			gpiod_put(desc);
			mutex_unlock(&ylp_shared_gpio_lock);
			return ERR_PTR(-ENOSPC);
		}
	}
	mutex_unlock(&ylp_shared_gpio_lock);

	return desc;
}

static void ylp_pa_put_shared_gpio(int group)
{
	int i;

	if (group < 0 || group >= YLP_PA_MAX_GPIO)
		return;

	mutex_lock(&ylp_shared_gpio_lock);
	for (i = 0; i < YLP_PA_MAX_GPIO; i++) {
		if (!ylp_shared_gpios[i].desc ||
		    ylp_shared_gpios[i].gpio != (unsigned int)group)
			continue;
		if (--ylp_shared_gpios[i].refs == 0) {
			gpiod_put(ylp_shared_gpios[i].desc);
			ylp_shared_gpios[i].desc = NULL;
		}
		break;
	}
	mutex_unlock(&ylp_shared_gpio_lock);
}

static int ylp_pa_write_defaults(struct ylp_pa *pa)
{
	int ret;
	size_t i;

	for (i = 0; i < pa->tbl->common_len; i++) {
		const struct ylp_pa_common_reg *reg = &pa->tbl->common[i];
		u16 val = reg->vals[pa->scene];

		ret = ylp_pa_reg_write(pa, reg->addr, val);
		if (ret) {
			dev_err(pa->dev,
				"ch%d default write 0x%02x=0x%04x failed: %d\n",
				pa->channel, reg->addr, val, ret);
			return ret;
		}
	}
	return 0;
}

/*
 * Execute a vendor SIPA_REG_PROC list:
 *   op 0: read register (vendor caches the value, unused by later entries)
 *   op 1: write, with read-modify-write when mask != 0xffff
 *   op 2: verify (reg & mask) == (val & mask)
 *   op 3: delay only
 * All ops sleep delay_us after completion when nonzero.
 */
static int ylp_pa_run_proc(struct ylp_pa *pa,
			   const struct ylp_pa_proc_reg *regs, size_t len)
{
	size_t i;
	int ret;

	for (i = 0; i < len; i++) {
		const struct ylp_pa_proc_reg *reg = &regs[i];
		unsigned int val = reg->vals[pa->scene];
		unsigned int read_val, out_val;

		switch (reg->op) {
		case YLP_PA_OP_READ:
			ret = ylp_pa_reg_read(pa, reg->addr, &read_val);
			if (ret) {
				dev_err(pa->dev,
					"ch%d reg 0x%02x read failed: %d\n",
					pa->channel, reg->addr, ret);
				return ret;
			}
			dev_dbg(pa->dev, "ch%d reg 0x%02x read 0x%04x\n",
				pa->channel, reg->addr, read_val);
			break;
		case YLP_PA_OP_WRITE:
			if (reg->mask == 0xffff) {
				out_val = val;
			} else {
				ret = ylp_pa_reg_read(pa, reg->addr,
						      &read_val);
				if (ret) {
					dev_err(pa->dev,
						"ch%d reg 0x%02x read failed: %d\n",
						pa->channel, reg->addr, ret);
					return ret;
				}
				out_val = (read_val & ~(unsigned int)reg->mask) |
					  (val & reg->mask);
			}
			ret = ylp_pa_reg_write(pa, reg->addr, out_val);
			if (ret) {
				dev_err(pa->dev,
					"ch%d reg 0x%02x write 0x%04x failed: %d\n",
					pa->channel, reg->addr, out_val, ret);
				return ret;
			}
			dev_dbg(pa->dev, "ch%d reg 0x%02x <- 0x%04x\n",
				pa->channel, reg->addr, out_val);
			break;
		case YLP_PA_OP_CHECK:
			ret = ylp_pa_reg_read(pa, reg->addr, &read_val);
			if (ret) {
				dev_err(pa->dev,
					"ch%d reg 0x%02x read failed: %d\n",
					pa->channel, reg->addr, ret);
				return ret;
			}
			if ((read_val & reg->mask) != (val & reg->mask)) {
				dev_err(pa->dev,
					"ch%d check reg 0x%02x=0x%04x, expected 0x%04x (mask 0x%04x)\n",
					pa->channel, reg->addr, read_val,
					val, reg->mask);
				return -EIO;
			}
			break;
		case YLP_PA_OP_DELAY:
			break;
		default:
			dev_err(pa->dev, "ch%d unsupported op %u\n",
				pa->channel, reg->op);
			return -EINVAL;
		}

		if (reg->delay_us)
			usleep_range(reg->delay_us, reg->delay_us + 200);
	}
	return 0;
}

static bool ylp_pa_id_valid(u8 type, int val)
{
	if (type == 21)
		return val >= 0x3b80 && val <= 0x3b82;
	if (type == 7)
		return (val >= 0x6190 && val <= 0x6191) || val == 0x6200;
	return false;
}

/*
 * Pack bits selected by mask, walking bits 15..0 (MSB first) and writing
 * them MSB first into buf, matching vendor sipa_regmap_bits_pack().
 */
static int ylp_pa_pack_trim_regs(struct ylp_pa *pa,
				 const struct ylp_pa_trim_reg *regs, size_t len,
				 u8 *buf, size_t buf_len,
				 unsigned int *bits_out)
{
	unsigned int bitpos = 0;
	size_t i;
	int bit, ret;

	memset(buf, 0, buf_len);
	for (i = 0; i < len; i++) {
		unsigned int val;

		ret = ylp_pa_reg_read(pa, regs[i].addr, &val);
		if (ret) {
			dev_err(pa->dev,
				"ch%d trim reg 0x%02x read failed: %d\n",
				pa->channel, regs[i].addr, ret);
			return ret;
		}
		for (bit = YLP_PA_REG_BITS - 1; bit >= 0; bit--) {
			if (!(regs[i].mask & BIT(bit)))
				continue;
			if (bitpos >= buf_len * 8) {
				dev_err(pa->dev, "ch%d trim bit buffer overflow\n",
					pa->channel);
				return -E2BIG;
			}
			if ((val >> bit) & 1)
				buf[bitpos / 8] |= BIT(7 - (bitpos % 8));
			bitpos++;
		}
	}
	*bits_out = bitpos;
	return 0;
}

/* Vendor crc8()/crc8_maxim(): reflected poly 0x8c, init 0, no final xor */
static u8 ylp_pa_crc8(const u8 *data, size_t len)
{
	u8 crc = 0;
	size_t i;
	int bit;

	for (i = 0; i < len; i++) {
		crc ^= data[i];
		for (bit = 0; bit < 8; bit++)
			crc = (crc & 1) ? ((crc >> 1) ^ 0x8c) : (crc >> 1);
	}
	return crc;
}

/*
 * Vendor sipa_regmap_check_trimming():
 *  - sleep 1..2 ms, read trim registers into a packed CRC bitstream
 *  - compare its CRC8 against the packed aux CRC register
 *  - SIA9196 accepts a second CRC8 over a 2-byte-modified copy
 *  - on failure set status bit 0 and run the trim_write fallback list
 */
static void ylp_pa_check_trimming(struct ylp_pa *pa)
{
	const struct ylp_pa_table *tbl = pa->tbl;
	u8 buf[YLP_PA_TRIM_BUF_SIZE];
	u8 aux[YLP_PA_TRIM_AUX_SIZE];
	unsigned int bits, aux_bits;
	size_t len;
	u8 expected, crc;
	int ret;

	usleep_range(1000, 2000);

	ret = ylp_pa_pack_trim_regs(pa, tbl->trim_read, tbl->trim_read_len,
				    buf, sizeof(buf), &bits);
	if (ret) {
		dev_err(pa->dev, "ch%d read trim regs failed: %d\n",
			pa->channel, ret);
		return;
	}
	len = (bits + 7) / 8;
	if (!bits || len > sizeof(buf)) {
		dev_err(pa->dev, "ch%d invalid trim bit count %u\n",
			pa->channel, bits);
		return;
	}
	if (tbl->trim_crc_width != 8) {
		dev_err(pa->dev, "ch%d crc_width %u unsupported\n",
			pa->channel, tbl->trim_crc_width);
		return;
	}

	ret = ylp_pa_pack_trim_regs(pa, tbl->trim_aux, tbl->trim_aux_len,
				    aux, sizeof(aux), &aux_bits);
	if (ret) {
		dev_err(pa->dev, "ch%d read trim crc regs failed: %d\n",
			pa->channel, ret);
		return;
	}
	if (aux_bits != tbl->trim_crc_width) {
		dev_err(pa->dev, "ch%d trim crc width mismatch %u != %u\n",
			pa->channel, aux_bits, tbl->trim_crc_width);
		return;
	}

	expected = aux[0];
	crc = ylp_pa_crc8(buf, len);
	if (crc != expected) {
		bool accepted = false;

		if (pa->type == 7 && len >= 5) {
			u8 tmp[YLP_PA_TRIM_BUF_SIZE];

			memcpy(tmp, buf, len);
			tmp[3] = 0;
			tmp[4] &= 0x04;
			accepted = ylp_pa_crc8(tmp, len) == expected;
		}
		if (!accepted) {
			dev_warn(pa->dev,
				 "ch%d %s check trim crc failed: expected 0x%02x crc 0x%02x\n",
				 pa->channel, pa->name, expected, crc);
			pa->status |= 0x01;
			ret = ylp_pa_run_proc(pa, tbl->trim_write,
					      tbl->trim_write_len);
			if (ret)
				dev_warn(pa->dev,
					 "ch%d trim fallback write failed: %d\n",
					 pa->channel, ret);
			return;
		}
	}

	pa->status &= ~0x01;
	dev_dbg(pa->dev, "ch%d trim check ok\n", pa->channel);
}

static int __ylp_pa_power_on(struct ylp_pa *pa)
{
	unsigned int val;
	int ret;
	int attempt;

	if (pa->powered)
		return 0;

	if (pa->type == 21) {
		gpiod_set_raw_value_cansleep(pa->reset_gpio, 1);
		if (pa->boost_gpio)
			gpiod_set_raw_value_cansleep(pa->boost_gpio, 1);
		usleep_range(1000, 1200);
	} else {
		gpiod_set_raw_value_cansleep(pa->reset_gpio, 0);
		usleep_range(5000, 6000);
	}

	ret = ylp_pa_write_defaults(pa);
	if (ret)
		goto err_power;
	usleep_range(100, 200);

	ret = ylp_pa_reg_read(pa, ylp_pa_id_reg(pa), &val);
	if (ret) {
		dev_err(pa->dev, "ch%d chip id read failed: %d\n",
			pa->channel, ret);
		goto err_power;
	}
	pa->id_val = val;
	if (!ylp_pa_id_valid(pa->type, val))
		dev_warn(pa->dev, "ch%d unexpected chip id 0x%04x\n",
			 pa->channel, val);

	/*
	 * Vendor sia91xx_startup()/sia91xx_smartpa_start() retry the full ON
	 * procedure up to five times; the register writes are idempotent.
	 */
	for (attempt = 0; attempt < 5; attempt++) {
		ret = ylp_pa_run_proc(pa, pa->tbl->on, pa->tbl->on_len);
		if (!ret)
			break;
		dev_warn(pa->dev, "ch%d SIA on attempt %d failed: %d\n",
			 pa->channel, attempt + 1, ret);
	}
	if (ret)
		goto err_power;

	ylp_pa_check_trimming(pa);
	pa->powered = true;
	dev_info(pa->dev, "ch%d %s powered on (id 0x%04x, tdm slot %u)\n",
		 pa->channel, pa->name, val, pa->tbl->tdm_slot);
	return 0;

err_power:
	if (pa->type == 21 && pa->boost_gpio)
		gpiod_set_raw_value_cansleep(pa->boost_gpio, 0);
	gpiod_set_raw_value_cansleep(pa->reset_gpio, pa->type == 21 ? 0 : 1);
	return ret;
}

static int ylp_pa_power_on(struct ylp_pa *pa)
{
	guard(mutex)(&pa->lock);
	return __ylp_pa_power_on(pa);
}

static void __ylp_pa_power_off(struct ylp_pa *pa)
{
	int ret;

	if (!pa->powered)
		return;

	ret = ylp_pa_run_proc(pa, pa->tbl->off, pa->tbl->off_len);
	if (ret) {
		dev_warn(pa->dev, "ch%d chip off sequence failed: %d\n",
			 pa->channel, ret);
		/*
		 * Vendor sia91xx_mute(): on SIA9196 (type 7) a failed off
		 * sequence (e.g. reg0x01 status not yet 5 during an early
		 * hw_clean mute) asserts the shared reset line and holds it
		 * 5-6 ms, so the next startup sees a clean reset release and
		 * reg0x01 low nibble 0.
		 */
		if (pa->type == 7) {
			gpiod_set_raw_value_cansleep(pa->reset_gpio, 1);
			usleep_range(5000, 6000);
		}
	}

	if (pa->type == 21 && pa->boost_gpio)
		gpiod_set_raw_value_cansleep(pa->boost_gpio, 0);

	pa->powered = false;
}

static void ylp_pa_power_off(struct ylp_pa *pa)
{
	guard(mutex)(&pa->lock);
	__ylp_pa_power_off(pa);
}

static int ylp_pa_status_info(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = 0xff;
	return 0;
}

static int ylp_pa_status_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct ylp_pa *pa = snd_soc_component_get_drvdata(component);

	guard(mutex)(&pa->lock);
	ucontrol->value.integer.value[0] = pa->status;
	return 0;
}

static int ylp_pa_type_info(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = 0x64;
	return 0;
}

static int ylp_pa_type_get(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct ylp_pa *pa = snd_soc_component_get_drvdata(component);

	guard(mutex)(&pa->lock);
	ucontrol->value.integer.value[0] = pa->type;
	return 0;
}

static int ylp_pa_fault_info(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = 0x3;
	return 0;
}

static int ylp_pa_fault_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct ylp_pa *pa = snd_soc_component_get_drvdata(component);
	unsigned int fault = 0;

	guard(mutex)(&pa->lock);
	if (pa->faulted)
		fault |= BIT(0);
	if (pa->status & 0x01)
		fault |= BIT(1);
	ucontrol->value.integer.value[0] = fault;
	return 0;
}

static int ylp_pa_fault_clear_info(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = 1;
	return 0;
}

static int ylp_pa_fault_clear_get(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.integer.value[0] = 0;
	return 0;
}

static int ylp_pa_fault_clear_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct ylp_pa *pa = snd_soc_component_get_drvdata(component);
	unsigned int val = ucontrol->value.integer.value[0];

	if (val > 1)
		return -EINVAL;
	guard(mutex)(&pa->lock);
	if (!val || !pa->faulted)
		return 0;
	pa->faulted = false;
	dev_info(pa->dev, "ch%d irq fault cleared\n", pa->channel);
	return 1;
}

static int ylp_pa_irq_count_info(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = 0x7fffffff;
	return 0;
}

static int ylp_pa_irq_count_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct ylp_pa *pa = snd_soc_component_get_drvdata(component);
	unsigned int count;

	guard(mutex)(&pa->lock);
	count = pa->irq_fault_count;
	if (count > 0x7fffffffU)
		count = 0x7fffffffU;
	ucontrol->value.integer.value[0] = count;
	return 0;
}

static int ylp_pa_mute_get(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct ylp_pa *pa = snd_soc_component_get_drvdata(component);

	guard(mutex)(&pa->lock);
	ucontrol->value.enumerated.item[0] = pa->muted ? 1 : 0;
	return 0;
}

static int ylp_pa_mute_put(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct ylp_pa *pa = snd_soc_component_get_drvdata(component);
	bool muted = ucontrol->value.enumerated.item[0] != 0;

	guard(mutex)(&pa->lock);
	/* Vendor sipa_mute_set() ignores mute changes while powered. */
	if (pa->powered) {
		dev_dbg(pa->dev, "ch%d mute change ignored while powered\n",
			pa->channel);
		return 0;
	}
	if (pa->muted == muted)
		return 0;
	pa->muted = muted;
	return 1;
}

static int ylp_pa_scene_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct ylp_pa *pa = snd_soc_component_get_drvdata(component);

	guard(mutex)(&pa->lock);
	ucontrol->value.enumerated.item[0] = pa->scene;
	return 0;
}

static int ylp_pa_scene_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct ylp_pa *pa = snd_soc_component_get_drvdata(component);
	unsigned int scene = ucontrol->value.enumerated.item[0];
	int ret = 0;

	guard(mutex)(&pa->lock);
	if (scene >= YLP_PA_SCENE_COUNT)
		return -EINVAL;
	if (scene == pa->scene)
		return 0;

	pa->scene = scene;
	/*
	 * Vendor sipa_scene_set(): SIA5118x (types 20..22) only caches the
	 * new scene for the next power-up; SIA9196 power-cycles an active
	 * amplifier to apply it immediately.
	 */
	if (pa->type == 7 && pa->powered) {
		__ylp_pa_power_off(pa);
		usleep_range(5000, 6000);
		ret = __ylp_pa_power_on(pa);
		if (ret)
			return ret;
	}
	return 1;
}

static int ylp_pa_component_probe(struct snd_soc_component *component)
{
	struct ylp_pa *pa = dev_get_drvdata(component->dev);
	struct ylp_pa_kcontrol *ctrls;
	struct device *dev = component->dev;
	int ret;

	snd_soc_component_set_drvdata(component, pa);

	ctrls = devm_kcalloc(dev, 7, sizeof(*ctrls), GFP_KERNEL);
	if (!ctrls)
		return -ENOMEM;

	ctrls[0].enum_data.items = ARRAY_SIZE(ylp_pa_mute_text);
	ctrls[0].enum_data.texts = ylp_pa_mute_text;
	ctrls[0].kctl.iface = SNDRV_CTL_ELEM_IFACE_MIXER;
	ctrls[0].kctl.name = devm_kasprintf(dev, GFP_KERNEL,
					    "Spkr_ch_%d Sipa Mute",
					    pa->channel);
	if (!ctrls[0].kctl.name)
		return -ENOMEM;
	ctrls[0].kctl.info = snd_soc_info_enum_double;
	ctrls[0].kctl.get = ylp_pa_mute_get;
	ctrls[0].kctl.put = ylp_pa_mute_put;
	ctrls[0].kctl.private_value = (unsigned long)&ctrls[0].enum_data;

	ctrls[1].enum_data.items = ARRAY_SIZE(ylp_pa_scene_text);
	ctrls[1].enum_data.texts = ylp_pa_scene_text;
	ctrls[1].kctl.iface = SNDRV_CTL_ELEM_IFACE_MIXER;
	ctrls[1].kctl.name = devm_kasprintf(dev, GFP_KERNEL,
					    "Spkr_ch_%d Sipa Audio Scene",
					    pa->channel);
	if (!ctrls[1].kctl.name)
		return -ENOMEM;
	ctrls[1].kctl.info = snd_soc_info_enum_double;
	ctrls[1].kctl.get = ylp_pa_scene_get;
	ctrls[1].kctl.put = ylp_pa_scene_put;
	ctrls[1].kctl.private_value = (unsigned long)&ctrls[1].enum_data;

	ret = snd_soc_add_component_controls(component, &ctrls[0].kctl, 1);
	if (ret)
		return ret;
	ret = snd_soc_add_component_controls(component, &ctrls[1].kctl, 1);
	if (ret)
		return ret;

	ctrls[2].kctl.iface = SNDRV_CTL_ELEM_IFACE_MIXER;
	ctrls[2].kctl.name = devm_kasprintf(dev, GFP_KERNEL,
					    "Spkr_ch_%d Sipa Status",
					    pa->channel);
	if (!ctrls[2].kctl.name)
		return -ENOMEM;
	ctrls[2].kctl.info = ylp_pa_status_info;
	ctrls[2].kctl.get = ylp_pa_status_get;

	ctrls[3].kctl.iface = SNDRV_CTL_ELEM_IFACE_MIXER;
	ctrls[3].kctl.name = devm_kasprintf(dev, GFP_KERNEL,
					    "Spkr_ch_%d Sipa Type",
					    pa->channel);
	if (!ctrls[3].kctl.name)
		return -ENOMEM;
	ctrls[3].kctl.info = ylp_pa_type_info;
	ctrls[3].kctl.get = ylp_pa_type_get;

	ret = snd_soc_add_component_controls(component, &ctrls[2].kctl, 1);
	if (ret)
		return ret;
	ret = snd_soc_add_component_controls(component, &ctrls[3].kctl, 1);
	if (ret)
		return ret;

	ctrls[4].kctl.iface = SNDRV_CTL_ELEM_IFACE_MIXER;
	ctrls[4].kctl.name = devm_kasprintf(dev, GFP_KERNEL,
					    "Spkr_ch_%d Sipa Fault",
					    pa->channel);
	if (!ctrls[4].kctl.name)
		return -ENOMEM;
	ctrls[4].kctl.info = ylp_pa_fault_info;
	ctrls[4].kctl.get = ylp_pa_fault_get;

	ctrls[5].kctl.iface = SNDRV_CTL_ELEM_IFACE_MIXER;
	ctrls[5].kctl.name = devm_kasprintf(dev, GFP_KERNEL,
					    "Spkr_ch_%d Sipa Fault Clear",
					    pa->channel);
	if (!ctrls[5].kctl.name)
		return -ENOMEM;
	ctrls[5].kctl.info = ylp_pa_fault_clear_info;
	ctrls[5].kctl.get = ylp_pa_fault_clear_get;
	ctrls[5].kctl.put = ylp_pa_fault_clear_put;

	ctrls[6].kctl.iface = SNDRV_CTL_ELEM_IFACE_MIXER;
	ctrls[6].kctl.name = devm_kasprintf(dev, GFP_KERNEL,
					    "Spkr_ch_%d Sipa IRQ Count",
					    pa->channel);
	if (!ctrls[6].kctl.name)
		return -ENOMEM;
	ctrls[6].kctl.info = ylp_pa_irq_count_info;
	ctrls[6].kctl.get = ylp_pa_irq_count_get;

	ret = snd_soc_add_component_controls(component, &ctrls[4].kctl, 1);
	if (ret)
		return ret;
	ret = snd_soc_add_component_controls(component, &ctrls[5].kctl, 1);
	if (ret)
		return ret;
	ret = snd_soc_add_component_controls(component, &ctrls[6].kctl, 1);
	if (ret)
		return ret;
	return 0;
}

static int ylp_pa_dai_startup(struct snd_pcm_substream *substream,
			      struct snd_soc_dai *dai)
{
	struct ylp_pa *pa = snd_soc_component_get_drvdata(dai->component);

	if (substream->stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;
	guard(mutex)(&pa->lock);
	if (pa->faulted) {
		dev_warn_ratelimited(pa->dev,
				     "ch%d fault latched, refusing power on\n",
				     pa->channel);
		return -EIO;
	}
	if (pa->muted) {
		dev_dbg(pa->dev, "ch%d muted, skip power on\n", pa->channel);
		return 0;
	}
	return __ylp_pa_power_on(pa);
}

static void ylp_pa_dai_shutdown(struct snd_pcm_substream *substream,
				struct snd_soc_dai *dai)
{
	struct ylp_pa *pa = snd_soc_component_get_drvdata(dai->component);

	if (substream->stream != SNDRV_PCM_STREAM_PLAYBACK)
		return;
	guard(mutex)(&pa->lock);
	__ylp_pa_power_off(pa);
}

static int ylp_pa_dai_hw_params(struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *params,
				struct snd_soc_dai *dai)
{
	struct ylp_pa *pa = snd_soc_component_get_drvdata(dai->component);

	dev_dbg(pa->dev, "ch%d hw_params: rate=%u ch=%u fmt=%u\n",
		pa->channel, params_rate(params), params_channels(params),
		params_format(params));
	return 0;
}

static int ylp_pa_dai_mute_stream(struct snd_soc_dai *dai, int mute, int stream)
{
	struct ylp_pa *pa = snd_soc_component_get_drvdata(dai->component);

	if (stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;
	guard(mutex)(&pa->lock);
	if (pa->muted)
		return 0;
	if (mute) {
		if (pa->powered)
			__ylp_pa_power_off(pa);
	} else if (pa->faulted) {
		dev_warn_ratelimited(pa->dev,
				     "ch%d fault latched, refusing unmute\n",
				     pa->channel);
		return -EIO;
	} else if (!pa->powered) {
		return __ylp_pa_power_on(pa);
	}
	return 0;
}

static int ylp_pa_dai_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct ylp_pa *pa = snd_soc_component_get_drvdata(dai->component);

	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S) {
		dev_err(pa->dev, "ch%d unsupported DAI format %u\n",
			pa->channel, fmt & SND_SOC_DAIFMT_FORMAT_MASK);
		return -EINVAL;
	}
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) !=
	    SND_SOC_DAIFMT_CBC_CFC) {
		dev_err(pa->dev, "ch%d unsupported clock mode 0x%x\n",
			pa->channel,
			fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK);
		return -EINVAL;
	}
	return 0;
}

static int ylp_pa_dai_set_tdm_slot(struct snd_soc_dai *dai,
				   unsigned int tx_mask, unsigned int rx_mask,
				   int slots, int slot_width)
{
	struct ylp_pa *pa = snd_soc_component_get_drvdata(dai->component);

	if (!slots || !slot_width)
		return 0;
	if (slot_width != 32) {
		dev_err(pa->dev, "ch%d unsupported TDM slot width %d\n",
			pa->channel, slot_width);
		return -EINVAL;
	}
	dev_dbg(pa->dev,
		"ch%d TDM slots=%d width=%d tx=0x%x rx=0x%x fixed slot %u\n",
		pa->channel, slots, slot_width, tx_mask, rx_mask,
		pa->tbl->tdm_slot);
	if (pa->tbl->tdm_slot >= slots) {
		dev_err(pa->dev, "ch%d fixed slot %u outside %d slots\n",
			pa->channel, pa->tbl->tdm_slot, slots);
		return -EINVAL;
	}
	return 0;
}

static const struct snd_soc_dai_ops ylp_pa_dai_ops = {
	.startup	= ylp_pa_dai_startup,
	.shutdown	= ylp_pa_dai_shutdown,
	.hw_params	= ylp_pa_dai_hw_params,
	.mute_stream	= ylp_pa_dai_mute_stream,
	.set_fmt	= ylp_pa_dai_set_fmt,
	.set_tdm_slot	= ylp_pa_dai_set_tdm_slot,
};

static struct snd_soc_dai_driver ylp_pa_dai_driver = {
	.name = "sia91xx-aif",
	.id = 0,
	.playback = {
		.stream_name = "AIF Playback",
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE |
			   SNDRV_PCM_FMTBIT_S24_LE |
			   SNDRV_PCM_FMTBIT_S32_LE,
		.channels_min = 1,
		.channels_max = 8,
		.rate_min = 48000,
		.rate_max = 48000,
	},
	.ops = &ylp_pa_dai_ops,
};

static const struct snd_soc_component_driver ylp_pa_component_driver = {
	.name = "ylp-sia91xx",
	.probe = ylp_pa_component_probe,
};

static const struct regmap_config ylp_pa_regmap_config = {
	.reg_bits = 8,
	.val_bits = 16,
	.max_register = 0xff,
	.val_format_endian = REGMAP_ENDIAN_DEFAULT,
};

static int ylp_pa_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	const struct ylp_pa_table *tbl;
	struct ylp_pa *pa;
	u32 channel, reset_group;
	unsigned int id;
	int ret;

	ret = device_property_read_u32(dev, "channel", &channel);
	if (ret) {
		dev_err(dev, "missing channel property\n");
		return ret;
	}
	if (channel >= YLP_PA_MAX_CHANNELS) {
		dev_err(dev, "invalid channel %u\n", channel);
		return -EINVAL;
	}
	ret = device_property_read_u32(dev, "reset-group", &reset_group);
	if (ret)
		reset_group = channel;

	tbl = &ylp_pa_tables[channel];

	pa = devm_kzalloc(dev, sizeof(*pa), GFP_KERNEL);
	if (!pa)
		return -ENOMEM;

	pa->dev = dev;
	pa->channel = channel;
	pa->reset_group = reset_group;
	pa->type = tbl->type;
	pa->name = tbl->name;
	pa->tbl = tbl;
	mutex_init(&pa->lock);
	dev_set_drvdata(dev, pa);

	pa->reset_gpio = ylp_pa_get_shared_gpio(dev, reset_group);
	if (IS_ERR(pa->reset_gpio))
		return PTR_ERR(pa->reset_gpio);

	if (pa->type == 21) {
		pa->boost_gpio = devm_gpiod_get_optional(dev, "boost",
							 GPIOD_OUT_LOW);
		if (IS_ERR(pa->boost_gpio)) {
			ret = PTR_ERR(pa->boost_gpio);
			ylp_pa_put_shared_gpio(pa->reset_group);
			return ret;
		}
		if (!pa->boost_gpio)
			dev_warn(dev, "ch%d missing boost gpio\n", pa->channel);
	}

	pa->regmap = devm_regmap_init_i2c(client, &ylp_pa_regmap_config);
	if (IS_ERR(pa->regmap)) {
		ret = PTR_ERR(pa->regmap);
		dev_err(dev, "regmap init failed: %d\n", ret);
		ylp_pa_put_shared_gpio(pa->reset_group);
		return ret;
	}

	/*
	 * Reset lines are shared between several amplifiers on different I2C
	 * buses, so serialize probe ID reads across all PA instances.
	 */
	guard(mutex)(&ylp_pa_probe_lock);

	/* Hold reset asserted while probing. */
	gpiod_direction_output_raw(pa->reset_gpio,
				   pa->type == 21 ? 0 : 1);
	usleep_range(1000, 1200);

	/* Release reset and confirm the chip responds on I2C. */
	gpiod_set_raw_value_cansleep(pa->reset_gpio,
				     pa->type == 21 ? 1 : 0);
	if (pa->type == 7)
		usleep_range(5000, 6000);
	else
		usleep_range(1000, 1200);

	ret = ylp_pa_reg_read(pa, ylp_pa_id_reg(pa), &id);
	if (ret) {
		dev_err(dev, "ch%d chip id read failed: %d\n",
			pa->channel, ret);
	} else {
		pa->id_val = id;
		dev_info(dev, "ch%d %s id=0x%04x (tdm slot %u)\n",
			 pa->channel, pa->name, id, tbl->tdm_slot);
		if (!ylp_pa_id_valid(pa->type, id))
			dev_warn(dev, "ch%d unexpected chip id 0x%04x for %s\n",
				 pa->channel, id, pa->name);
	}

	/* Park the amplifier in reset; playback startup releases it. */
	gpiod_set_raw_value_cansleep(pa->reset_gpio,
				     pa->type == 21 ? 0 : 1);

	ret = devm_snd_soc_register_component(dev, &ylp_pa_component_driver,
					      &ylp_pa_dai_driver, 1);
	if (ret) {
		dev_err(dev, "component register failed: %d\n", ret);
		ylp_pa_put_shared_gpio(pa->reset_group);
		return ret;
	}

	/* Optional vendor GPIO175/180 shared falling-edge IRQ (diagnostics). */
	pa->irq = client->irq;
	if (pa->irq <= 0) {
		int irq = of_irq_get(dev->of_node, 0);

		if (irq > 0)
			pa->irq = irq;
		else if (irq != -ENOENT)
			dev_dbg(dev, "ch%d no irq (%d)\n", pa->channel, irq);
	}
	if (pa->irq > 0) {
		const char *irq_name = devm_kasprintf(dev, GFP_KERNEL,
						      "sipa_irq_ch_%d",
						      pa->channel);

		ret = devm_request_threaded_irq(dev, pa->irq,
						ylp_pa_irq_handler,
						ylp_pa_irq_thread,
						IRQF_SHARED |
						IRQF_TRIGGER_FALLING |
						IRQF_ONESHOT,
						irq_name ? irq_name : dev_name(dev),
						pa);
		if (ret)
			dev_warn(dev,
				 "ch%d request irq %d failed: %d (continuing without irq)\n",
				 pa->channel, pa->irq, ret);
		else
			dev_info(dev,
				 "ch%d irq %d registered (shared, fault protection)\n",
				 pa->channel, pa->irq);
	}

	return 0;
}

static void ylp_pa_i2c_remove(struct i2c_client *client)
{
	struct ylp_pa *pa = dev_get_drvdata(&client->dev);

	if (!pa)
		return;
	ylp_pa_power_off(pa);
	ylp_pa_put_shared_gpio(pa->reset_group);
}

static const struct of_device_id ylp_pa_of_match[] = {
	{ .compatible = "si,sia91xx" },
	{ }
};
MODULE_DEVICE_TABLE(of, ylp_pa_of_match);

static const struct i2c_device_id ylp_pa_i2c_id[] = {
	{ "sia91xx", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ylp_pa_i2c_id);

static struct i2c_driver ylp_pa_i2c_driver = {
	.driver = {
		.name = "ylp-sia91xx",
		.of_match_table = ylp_pa_of_match,
	},
	.probe = ylp_pa_i2c_probe,
	.remove = ylp_pa_i2c_remove,
	.id_table = ylp_pa_i2c_id,
};
module_i2c_driver(ylp_pa_i2c_driver);

MODULE_DESCRIPTION("YLP-W00 Si-in SIA5118x/SIA9196 smart PA driver");
MODULE_LICENSE("GPL");
