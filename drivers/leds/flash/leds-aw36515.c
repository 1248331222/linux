// SPDX-License-Identifier: GPL-2.0
/*
 * Awinic AW36515 dual-LED camera flash/torch driver.
 *
 * The qqcandy board has the AW36515 at i2c6 @ 0x63 with GPIO122 wired to
 * the driver's HWEN/STROBE line (driven through the "default"/"hwen_high"/
 * "hwen_low" pinctrl states).  Only LED1 is populated on this board; LED2
 * is open, so enabling LED2 makes the boost hit OVP, which clears the mode
 * bits in REG_ENABLE and leaves the torch off.  Register layout and
 * brightness/timeout encodings follow the AW36515 datasheet.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/led-class-flash.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/regmap.h>

#define AW36515_NAME		"aw36515"

#define REG_ENABLE		0x01
#define REG_LED1_FLASH_BR	0x03
#define REG_LED2_FLASH_BR	0x04
#define REG_LED1_TORCH_BR	0x05
#define REG_LED2_TORCH_BR	0x06
#define REG_BOOST_CFG		0x07
#define REG_FLASH_TOUT		0x08
#define REG_FLAG1		0x0a
#define REG_FLAG2		0x0b

#define AW36515_MODE_SHDN	0x00
#define AW36515_MODE_TORCH	0x08
#define AW36515_MODE_FLASH	0x0c
#define AW36515_MODE_MASK	(0x03 << 2)
#define AW36515_LED1_EN		BIT(0) /* populated LED */
#define AW36515_LED2_EN		BIT(1) /* unpopulated on qqcandy: trips OVP */
#define AW36515_LED_ALL_MASK	(AW36515_LED1_EN | AW36515_LED2_EN)
#define AW36515_TX_EN		BIT(7)

/* Flags1 (0x0a) */
#define AW36515_FLAG1_TIMEOUT	BIT(0)
#define AW36515_FLAG1_UVLO	BIT(1)
#define AW36515_FLAG1_THERMAL	BIT(2)
#define AW36515_FLAG1_CURRENT_LIMIT BIT(3)
#define AW36515_FLAG1_LED2_SHORT	BIT(4)
#define AW36515_FLAG1_LED1_SHORT	BIT(5)
#define AW36515_FLAG1_VOUT_SHORT	BIT(6)
/* Flags2 (0x0b) */
#define AW36515_FLAG2_OVP	BIT(1)

#define AW36515_FLASH_BRT_MIN	3910
#define AW36515_FLASH_BRT_STEP	7830
#define AW36515_FLASH_BRT_MAX	2000000
#define AW36515_FLASH_BRT_TO_REG(a) \
	((a) < AW36515_FLASH_BRT_MIN ? 0 : \
	 (((a) - AW36515_FLASH_BRT_MIN) / AW36515_FLASH_BRT_STEP))

#define AW36515_TORCH_BRT_MIN	980
#define AW36515_TORCH_BRT_STEP	1960
#define AW36515_TORCH_BRT_MAX	500000
#define AW36515_TORCH_BRT_TO_REG(a) \
	((a) < AW36515_TORCH_BRT_MIN ? 0 : \
	 (((a) - AW36515_TORCH_BRT_MIN) / AW36515_TORCH_BRT_STEP))

#define AW36515_TOUT_MIN_US	40000
#define AW36515_TOUT_MAX_US	1600000
#define AW36515_TOUT_STEP_US	40000
#define AW36515_TOUT_DEFAULT_US	400000

enum aw36515_mode {
	AW36515_OFF = 0,
	AW36515_TORCH,
	AW36515_FLASH,
};

struct aw36515 {
	struct device *dev;
	struct regmap *regmap;
	struct mutex lock;
	struct pinctrl *pinctrl;
	struct pinctrl_state *hwen_high;
	struct pinctrl_state *hwen_low;
	struct led_classdev_flash flash;
	enum aw36515_mode mode;
	u32 flash_brt_ua;
	u32 timeout_us;
	enum led_brightness torch_brightness;
	bool powered;
};

static const struct regmap_config aw36515_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x0f,
};

static int aw36515_hwen(struct aw36515 *aw, bool on)
{
	struct pinctrl_state *state;
	int ret;

	if (!aw->pinctrl)
		return 0;
	state = on ? aw->hwen_high : aw->hwen_low;
	if (!state)
		return 0;
	ret = pinctrl_select_state(aw->pinctrl, state);
	if (ret)
		dev_err(aw->dev, "failed to set HWEN %s: %d\n",
			on ? "high" : "low", ret);
	return ret;
}

static u8 aw36515_tout_to_reg(u32 timeout_us)
{
	u32 ms = clamp_val(DIV_ROUND_UP(timeout_us, 1000), 40, 1600);

	if (ms <= 400)
		return (ms - 40) / 40;
	return 9 + (ms - 400) / 200;
}

/*
 * Reading Flags1 clears the latched fault flags; reading Flags2 clears the
 * OVP fault.  A latched fault blocks the chip from accepting mode bits.
 */
static int aw36515_clear_faults(struct aw36515 *aw)
{
	unsigned int flags;
	int ret;

	ret = regmap_read(aw->regmap, REG_FLAG1, &flags);
	if (ret)
		return ret;
	return regmap_read(aw->regmap, REG_FLAG2, &flags);
}

static int aw36515_set_mode_locked(struct aw36515 *aw, u8 mode, u8 led_en)
{
	const unsigned int mask = AW36515_MODE_MASK | AW36515_LED_ALL_MASK;
	unsigned int val;
	int ret;

	ret = aw36515_clear_faults(aw);
	if (ret)
		return ret;
	ret = regmap_update_bits(aw->regmap, REG_ENABLE, mask,
				 mode | led_en);
	if (ret)
		return ret;
	/* The mode bits are cleared by the chip on any protection event. */
	ret = regmap_read(aw->regmap, REG_ENABLE, &val);
	if (ret)
		return ret;
	if ((val & mask) != (mode | led_en)) {
		dev_err(aw->dev, "mode 0x%02x did not latch (REG_ENABLE=0x%02x)\n",
			mode | led_en, val);
		return -EIO;
	}
	return 0;
}

static int aw36515_hw_init(struct aw36515 *aw)
{
	int ret;

	ret = aw36515_clear_faults(aw);
	if (ret)
		return ret;
	ret = regmap_update_bits(aw->regmap, REG_ENABLE,
				 AW36515_TX_EN | AW36515_MODE_MASK |
				 AW36515_LED_ALL_MASK, AW36515_TX_EN);
	if (ret)
		return ret;
	ret = regmap_write(aw->regmap, REG_FLASH_TOUT,
			   aw36515_tout_to_reg(AW36515_TOUT_DEFAULT_US));
	if (ret)
		return ret;
	ret = regmap_write(aw->regmap, REG_LED1_TORCH_BR, 0);
	if (ret)
		return ret;
	return regmap_write(aw->regmap, REG_LED1_FLASH_BR, 0);
}

static int aw36515_power_on(struct aw36515 *aw)
{
	int ret;

	if (aw->powered)
		return 0;
	ret = aw36515_hwen(aw, true);
	if (ret)
		return ret;
	msleep(2);
	ret = aw36515_hw_init(aw);
	if (ret) {
		aw36515_hwen(aw, false);
		return ret;
	}
	aw->powered = true;
	return 0;
}

static void aw36515_power_off_locked(struct aw36515 *aw)
{
	if (!aw->powered)
		return;
	regmap_update_bits(aw->regmap, REG_ENABLE,
			   AW36515_MODE_MASK | AW36515_LED_ALL_MASK,
			   AW36515_MODE_SHDN);
	aw36515_hwen(aw, false);
	aw->powered = false;
	aw->mode = AW36515_OFF;
	aw->torch_brightness = 0;
}

/* A flash timeout or protection event clears the chip's mode bits. */
static int aw36515_refresh_mode_locked(struct aw36515 *aw)
{
	unsigned int val;
	int ret;

	if (!aw->powered) {
		aw->mode = AW36515_OFF;
		aw->torch_brightness = 0;
		return 0;
	}
	ret = regmap_read(aw->regmap, REG_ENABLE, &val);
	if (ret)
		return ret;
	switch (val & AW36515_MODE_MASK) {
	case AW36515_MODE_TORCH:
		aw->mode = AW36515_TORCH;
		break;
	case AW36515_MODE_FLASH:
		aw->mode = AW36515_FLASH;
		break;
	default:
		aw->mode = AW36515_OFF;
		aw->torch_brightness = 0;
		break;
	}
	return 0;
}

static int aw36515_torch_set(struct led_classdev *lcdev,
			     enum led_brightness brightness)
{
	struct led_classdev_flash *fled = lcdev_to_flcdev(lcdev);
	struct aw36515 *aw = container_of(fled, struct aw36515, flash);
	u8 brt;
	int ret;

	mutex_lock(&aw->lock);
	ret = aw36515_refresh_mode_locked(aw);
	if (ret)
		goto out;
	if (aw->mode == AW36515_FLASH) {
		ret = -EBUSY;
		goto out;
	}
	if (!brightness) {
		aw36515_power_off_locked(aw);
		ret = 0;
		goto out;
	}
	ret = aw36515_power_on(aw);
	if (ret)
		goto out;

	/* Torch brightness is an 8-bit code: 0.98 mA + code * 1.96 mA. */
	brt = min_t(unsigned int, (unsigned int)brightness, 255);

	ret = regmap_write(aw->regmap, REG_LED1_TORCH_BR, brt);
	if (ret)
		goto out;
	ret = aw36515_set_mode_locked(aw, AW36515_MODE_TORCH,
				      AW36515_LED1_EN);
	if (!ret) {
		aw->mode = AW36515_TORCH;
		aw->torch_brightness = brightness;
	}
out:
	mutex_unlock(&aw->lock);
	return ret;
}

static enum led_brightness aw36515_torch_get(struct led_classdev *lcdev)
{
	struct led_classdev_flash *fled = lcdev_to_flcdev(lcdev);
	struct aw36515 *aw = container_of(fled, struct aw36515, flash);
	enum led_brightness brightness;

	mutex_lock(&aw->lock);
	brightness = aw->mode == AW36515_TORCH ? aw->torch_brightness : 0;
	mutex_unlock(&aw->lock);
	return brightness;
}

static int aw36515_flash_brightness_set(struct led_classdev_flash *fled,
					u32 brightness)
{
	struct aw36515 *aw = container_of(fled, struct aw36515, flash);
	u8 brt = AW36515_FLASH_BRT_TO_REG(brightness);
	int ret;

	mutex_lock(&aw->lock);
	aw->flash_brt_ua = brightness;
	if (!aw->powered) {
		ret = 0;
		goto out;
	}
	ret = regmap_write(aw->regmap, REG_LED1_FLASH_BR, brt);
out:
	mutex_unlock(&aw->lock);
	return ret;
}

static int aw36515_flash_brightness_get(struct led_classdev_flash *fled,
					u32 *brightness)
{
	struct aw36515 *aw = container_of(fled, struct aw36515, flash);

	*brightness = aw->flash_brt_ua;
	return 0;
}

static int aw36515_strobe_set(struct led_classdev_flash *fled, bool state)
{
	struct aw36515 *aw = container_of(fled, struct aw36515, flash);
	u8 brt;
	int ret;

	mutex_lock(&aw->lock);
	if (!state) {
		if (aw->mode == AW36515_FLASH) {
			regmap_update_bits(aw->regmap, REG_ENABLE,
					   AW36515_MODE_MASK | AW36515_LED_ALL_MASK,
					   AW36515_MODE_SHDN);
			aw->mode = AW36515_OFF;
		}
		aw36515_power_off_locked(aw);
		ret = 0;
		goto out;
	}
	ret = aw36515_power_on(aw);
	if (ret)
		goto out;
	brt = AW36515_FLASH_BRT_TO_REG(aw->flash_brt_ua);
	ret = regmap_write(aw->regmap, REG_LED1_FLASH_BR, brt);
	if (ret)
		goto out;
	ret = aw36515_set_mode_locked(aw, AW36515_MODE_FLASH,
				      AW36515_LED1_EN);
	if (!ret)
		aw->mode = AW36515_FLASH;
out:
	mutex_unlock(&aw->lock);
	return ret;
}

static int aw36515_strobe_get(struct led_classdev_flash *fled, bool *state)
{
	struct aw36515 *aw = container_of(fled, struct aw36515, flash);
	int ret;

	mutex_lock(&aw->lock);
	ret = aw36515_refresh_mode_locked(aw);
	*state = !ret && aw->mode == AW36515_FLASH;
	mutex_unlock(&aw->lock);
	return ret;
}

static int aw36515_timeout_set(struct led_classdev_flash *fled, u32 timeout)
{
	struct aw36515 *aw = container_of(fled, struct aw36515, flash);
	u8 tout;
	int ret;

	timeout = clamp(timeout, AW36515_TOUT_MIN_US, AW36515_TOUT_MAX_US);
	tout = aw36515_tout_to_reg(timeout);

	mutex_lock(&aw->lock);
	aw->timeout_us = timeout;
	if (aw->powered)
		ret = regmap_write(aw->regmap, REG_FLASH_TOUT, tout);
	else
		ret = 0;
	mutex_unlock(&aw->lock);
	return ret;
}

static int aw36515_fault_get(struct led_classdev_flash *fled, u32 *fault)
{
	struct aw36515 *aw = container_of(fled, struct aw36515, flash);
	u32 flags1 = 0, flags2 = 0, led_faults = 0;
	int ret;

	mutex_lock(&aw->lock);
	if (!aw->powered) {
		*fault = 0;
		mutex_unlock(&aw->lock);
		return 0;
	}
	ret = regmap_read(aw->regmap, REG_FLAG1, &flags1);
	if (!ret)
		ret = regmap_read(aw->regmap, REG_FLAG2, &flags2);
	mutex_unlock(&aw->lock);
	if (ret)
		return ret;

	if (flags1 & AW36515_FLAG1_TIMEOUT)
		led_faults |= LED_FAULT_TIMEOUT;
	if (flags1 & AW36515_FLAG1_UVLO)
		led_faults |= LED_FAULT_UNDER_VOLTAGE;
	if (flags1 & AW36515_FLAG1_THERMAL)
		led_faults |= LED_FAULT_OVER_TEMPERATURE;
	if (flags1 & AW36515_FLAG1_CURRENT_LIMIT)
		led_faults |= LED_FAULT_OVER_CURRENT;
	if (flags1 & (AW36515_FLAG1_LED1_SHORT | AW36515_FLAG1_LED2_SHORT |
		      AW36515_FLAG1_VOUT_SHORT))
		led_faults |= LED_FAULT_SHORT_CIRCUIT;
	if (flags2 & AW36515_FLAG2_OVP)
		led_faults |= LED_FAULT_OVER_VOLTAGE;
	*fault = led_faults;
	return 0;
}

static const struct led_flash_ops aw36515_flash_ops = {
	.flash_brightness_set = aw36515_flash_brightness_set,
	.flash_brightness_get = aw36515_flash_brightness_get,
	.strobe_set = aw36515_strobe_set,
	.strobe_get = aw36515_strobe_get,
	.timeout_set = aw36515_timeout_set,
	.fault_get = aw36515_fault_get,
};

static int aw36515_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct aw36515 *aw;
	struct led_flash_setting *s;
	int ret;

	aw = devm_kzalloc(dev, sizeof(*aw), GFP_KERNEL);
	if (!aw)
		return -ENOMEM;
	aw->dev = dev;
	mutex_init(&aw->lock);

	aw->regmap = devm_regmap_init_i2c(client, &aw36515_regmap_config);
	if (IS_ERR(aw->regmap))
		return dev_err_probe(dev, PTR_ERR(aw->regmap),
				     "failed to init regmap\n");

	aw->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(aw->pinctrl)) {
		dev_dbg(dev, "no pinctrl: %ld\n", PTR_ERR(aw->pinctrl));
		aw->pinctrl = NULL;
	} else {
		aw->hwen_high = pinctrl_lookup_state(aw->pinctrl, "hwen_high");
		if (IS_ERR(aw->hwen_high)) {
			dev_warn(dev, "missing hwen_high pinctrl state\n");
			aw->hwen_high = NULL;
		}
		aw->hwen_low = pinctrl_lookup_state(aw->pinctrl, "hwen_low");
		if (IS_ERR(aw->hwen_low)) {
			dev_warn(dev, "missing hwen_low pinctrl state\n");
			aw->hwen_low = NULL;
		}
	}

	aw->flash_brt_ua = 750000;
	aw->timeout_us = AW36515_TOUT_DEFAULT_US;

	aw->flash.led_cdev.name = "aw36515:flash";
	aw->flash.led_cdev.max_brightness = 255;
	aw->flash.led_cdev.brightness = 0;
	aw->flash.led_cdev.brightness_set_blocking = aw36515_torch_set;
	aw->flash.led_cdev.brightness_get = aw36515_torch_get;
	aw->flash.led_cdev.flags |= LED_DEV_CAP_FLASH;
	aw->flash.ops = &aw36515_flash_ops;

	s = &aw->flash.brightness;
	s->min = AW36515_FLASH_BRT_MIN;
	s->max = AW36515_FLASH_BRT_MAX;
	s->step = AW36515_FLASH_BRT_STEP;
	s->val = aw->flash_brt_ua;

	s = &aw->flash.timeout;
	s->min = AW36515_TOUT_MIN_US;
	s->max = AW36515_TOUT_MAX_US;
	s->step = AW36515_TOUT_STEP_US;
	s->val = aw->timeout_us;

	i2c_set_clientdata(client, aw);

	/* Power up once to verify the chip is reachable, then park it. */
	ret = aw36515_power_on(aw);
	if (ret) {
		dev_err(dev, "AW36515 not responding: %d\n", ret);
		return ret;
	}
	dev_info(dev, "AW36515 flash/torch registered\n");
	aw36515_power_off_locked(aw);

	return devm_led_classdev_flash_register(dev, &aw->flash);
}

static void aw36515_remove(struct i2c_client *client)
{
	struct aw36515 *aw = i2c_get_clientdata(client);

	mutex_lock(&aw->lock);
	aw36515_power_off_locked(aw);
	mutex_unlock(&aw->lock);
}

static const struct of_device_id aw36515_of_table[] = {
	{ .compatible = "mediatek,aw36515" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw36515_of_table);

static const struct i2c_device_id aw36515_id_table[] = {
	{ AW36515_NAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, aw36515_id_table);

static struct i2c_driver aw36515_driver = {
	.driver = {
		.name = AW36515_NAME,
		.of_match_table = aw36515_of_table,
	},
	.probe = aw36515_probe,
	.remove = aw36515_remove,
	.id_table = aw36515_id_table,
};
module_i2c_driver(aw36515_driver);

MODULE_AUTHOR("qqcandy 7.4 port");
MODULE_DESCRIPTION("Awinic AW36515 LED flash driver");
MODULE_LICENSE("GPL");
