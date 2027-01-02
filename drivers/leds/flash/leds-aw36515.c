// SPDX-License-Identifier: GPL-2.0
/*
 * Awinic AW36515 dual-LED camera flash/torch driver.
 *
 * The qqcandy board has the AW36515 at i2c6 @ 0x63 with HWEN on GPIO122
 * (driven through the "default"/"hwen_high"/"hwen_low" pinctrl states).
 * Register layout and brightness/timeout encodings follow the OPLUS
 * vendor V4L2 driver for this part.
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
#define REG_LED0_FLASH_BR	0x03
#define REG_LED1_FLASH_BR	0x04
#define REG_LED0_TORCH_BR	0x05
#define REG_LED1_TORCH_BR	0x06
#define REG_FLASH_TOUT		0x08
#define REG_FLAG1		0x0a
#define REG_FLAG2		0x0b

#define AW36515_MODE_SHDN	0x00
#define AW36515_MODE_TORCH	0x08
#define AW36515_MODE_FLASH	0x0c
#define AW36515_MODE_MASK	0x0c
#define AW36515_LED_EN_MASK	0x02 /* only LED1 is populated/working on qqcandy */

#define AW36515_FAULT_TIMEOUT		BIT(0)
#define AW36515_FAULT_THERMAL		BIT(2)
#define AW36515_FAULT_LED1_SHORT	BIT(4)
#define AW36515_FAULT_LED0_SHORT	BIT(5)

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

#define AW36515_TOUT_MIN_US	200
#define AW36515_TOUT_STEP_US	200
#define AW36515_TOUT_MAX_US	1600
#define AW36515_TOUT_DEFAULT_US	400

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

static int aw36515_hw_init(struct aw36515 *aw)
{
	u8 tout = 0x07 + (AW36515_TOUT_DEFAULT_US / AW36515_TOUT_STEP_US);
	int ret;

	ret = regmap_write(aw->regmap, REG_FLASH_TOUT, tout);
	if (ret)
		return ret;
	ret = regmap_write(aw->regmap, REG_ENABLE, AW36515_MODE_SHDN);
	if (ret)
		return ret;
	/* match the vendor init: clear LED0 output-enable latch bits */
	regmap_update_bits(aw->regmap, REG_LED0_TORCH_BR, 0x80, 0x00);
	regmap_update_bits(aw->regmap, REG_LED0_FLASH_BR, 0x80, 0x00);
	return 0;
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
	regmap_write(aw->regmap, REG_ENABLE, AW36515_MODE_SHDN);
	aw36515_hwen(aw, false);
	aw->powered = false;
	aw->mode = AW36515_OFF;
}

static int aw36515_torch_set(struct led_classdev *lcdev,
			     enum led_brightness brightness)
{
	struct led_classdev_flash *fled = lcdev_to_flcdev(lcdev);
	struct aw36515 *aw = container_of(fled, struct aw36515, flash);
	u32 ua;
	u8 brt;
	int ret;

	mutex_lock(&aw->lock);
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

	/* torch brightness is exposed in mA-like 0..255 steps */
	ua = AW36515_TORCH_BRT_MIN +
	     (u32)(brightness - 1) * AW36515_TORCH_BRT_STEP * 4;
	if (ua > AW36515_TORCH_BRT_MAX)
		ua = AW36515_TORCH_BRT_MAX;
	brt = AW36515_TORCH_BRT_TO_REG(ua) & 0x7f;

	ret = regmap_write(aw->regmap, REG_LED0_TORCH_BR, brt);
	if (ret)
		goto out;
	ret = regmap_write(aw->regmap, REG_LED1_TORCH_BR, brt);
	if (ret)
		goto out;
	ret = regmap_update_bits(aw->regmap, REG_ENABLE,
				 AW36515_MODE_MASK | AW36515_LED_EN_MASK,
				 AW36515_MODE_TORCH | AW36515_LED_EN_MASK);
	if (!ret)
		aw->mode = AW36515_TORCH;
out:
	mutex_unlock(&aw->lock);
	return ret;
}

static int aw36515_flash_brightness_set(struct led_classdev_flash *fled,
					u32 brightness)
{
	struct aw36515 *aw = container_of(fled, struct aw36515, flash);
	u8 brt = AW36515_FLASH_BRT_TO_REG(brightness) & 0x7f;
	int ret;

	mutex_lock(&aw->lock);
	aw->flash_brt_ua = brightness;
	if (!aw->powered) {
		ret = 0;
		goto out;
	}
	ret = regmap_write(aw->regmap, REG_LED0_FLASH_BR, brt);
	if (!ret)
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
			regmap_write(aw->regmap, REG_ENABLE,
				     AW36515_MODE_SHDN);
			aw->mode = AW36515_OFF;
		}
		/* keep rail up for torch? no; power off */
		aw36515_power_off_locked(aw);
		ret = 0;
		goto out;
	}
	ret = aw36515_power_on(aw);
	if (ret)
		goto out;
	brt = AW36515_FLASH_BRT_TO_REG(aw->flash_brt_ua) & 0x7f;
	ret = regmap_write(aw->regmap, REG_LED0_FLASH_BR, brt);
	if (ret)
		goto out;
	ret = regmap_write(aw->regmap, REG_LED1_FLASH_BR, brt);
	if (ret)
		goto out;
	ret = regmap_update_bits(aw->regmap, REG_ENABLE,
				 AW36515_MODE_MASK | AW36515_LED_EN_MASK,
				 AW36515_MODE_FLASH | AW36515_LED_EN_MASK);
	if (!ret)
		aw->mode = AW36515_FLASH;
out:
	mutex_unlock(&aw->lock);
	return ret;
}

static int aw36515_strobe_get(struct led_classdev_flash *fled, bool *state)
{
	struct aw36515 *aw = container_of(fled, struct aw36515, flash);

	*state = aw->mode == AW36515_FLASH;
	return 0;
}

static int aw36515_timeout_set(struct led_classdev_flash *fled, u32 timeout)
{
	struct aw36515 *aw = container_of(fled, struct aw36515, flash);
	u8 tout;
	int ret;

	if (timeout < AW36515_TOUT_MIN_US)
		timeout = AW36515_TOUT_MIN_US;
	if (timeout > AW36515_TOUT_MAX_US)
		timeout = AW36515_TOUT_MAX_US;
	tout = 0x07 + (timeout / AW36515_TOUT_STEP_US);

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
	u32 flags = 0, led_faults = 0;
	int ret;

	mutex_lock(&aw->lock);
	if (!aw->powered) {
		*fault = 0;
		mutex_unlock(&aw->lock);
		return 0;
	}
	ret = regmap_read(aw->regmap, REG_FLAG1, &flags);
	mutex_unlock(&aw->lock);
	if (ret)
		return ret;

	if (flags & AW36515_FAULT_TIMEOUT)
		led_faults |= LED_FAULT_TIMEOUT;
	if (flags & AW36515_FAULT_THERMAL)
		led_faults |= LED_FAULT_OVER_TEMPERATURE;
	if (flags & (AW36515_FAULT_LED0_SHORT | AW36515_FAULT_LED1_SHORT))
		led_faults |= LED_FAULT_SHORT_CIRCUIT;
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
	aw->flash.led_cdev.brightness_set_blocking = aw36515_torch_set;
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
