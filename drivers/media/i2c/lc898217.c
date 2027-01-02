// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 *
 * LC898217 voice coil motor (VCM) autofocus driver.
 *
 * Adapted from the vendor V4L2 lens driver for the qqcandy main camera
 * (i2c8 @ 0x0a, AFVDD from FAN53870 LDO6).
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/swab.h>
#include <media/media-entity.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#define LC898217_NAME			"lc898217"
/* Actual 7-bit I2C slave address (vendor driver uses 0xE4 >> 1). */
#define LC898217_I2C_ADDR		0x72
#define LC898217_MAX_FOCUS_POS		1023
#define LC898217_FOCUS_STEPS		1
#define LC898217_SET_POSITION_ADDR	0x84

#define LC898217_CTRL_DELAY_US		5000
#define LC898217_MOVE_STEPS		16
#define LC898217_MOVE_DELAY_US		1000
#define LC898217_STABLE_TIME_US		1000

struct lc898217_device {
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_subdev sd;
	struct v4l2_ctrl *focus;
	struct regulator *vin;
	struct regulator *vdd;
	struct delayed_work register_nodes_work;
};

static inline struct lc898217_device *to_lc898217_vcm(struct v4l2_ctrl *ctrl)
{
	return container_of(ctrl->handler, struct lc898217_device, ctrls);
}

static inline struct lc898217_device *sd_to_lc898217_vcm(struct v4l2_subdev *sd)
{
	return container_of(sd, struct lc898217_device, sd);
}

static int lc898217_set_position(struct lc898217_device *lc898217, u16 val)
{
	struct i2c_client *client = v4l2_get_subdevdata(&lc898217->sd);

	/*
	 * The LC898217 DAC is split across two 8-bit registers: 0x84 holds
	 * the MSB and 0x85 the LSB.  i2c_smbus_write_word_data() transmits
	 * the low byte first, hence the byte swap.
	 */
	return i2c_smbus_write_word_data(client, LC898217_SET_POSITION_ADDR,
					 swab16(val));
}

static int lc898217_release(struct lc898217_device *lc898217)
{
	int ret, val;

	for (val = round_down(lc898217->focus->val, LC898217_MOVE_STEPS);
	     val >= 16; val = val / 2) {
		ret = lc898217_set_position(lc898217, val);
		if (ret) {
			dev_err(lc898217->sd.dev, "release I2C failure: %d\n",
				ret);
			return ret;
		}
		usleep_range(LC898217_MOVE_DELAY_US,
			     LC898217_MOVE_DELAY_US + 1000);
	}

	/* Let the motor settle so it does not shake after power-off. */
	usleep_range(LC898217_STABLE_TIME_US - LC898217_MOVE_DELAY_US,
		     LC898217_STABLE_TIME_US - LC898217_MOVE_DELAY_US + 1000);

	return 0;
}

static int lc898217_init(struct lc898217_device *lc898217)
{
	struct i2c_client *client = v4l2_get_subdevdata(&lc898217->sd);
	struct device *dev = &client->dev;
	int ret;

	dev_dbg(dev, "init\n");

	ret = i2c_smbus_write_byte_data(client, 0xF6, 0x00);
	if (ret < 0)
		return ret;
	ret = i2c_smbus_write_byte_data(client, 0x96, 0x20);
	if (ret < 0)
		return ret;
	ret = i2c_smbus_write_byte_data(client, 0x98, 0x00);
	if (ret < 0)
		return ret;

	ret = i2c_smbus_read_byte_data(client, 0xF0);
	if (ret < 0)
		return ret;
	dev_info(dev, "HW version: 0x%x\n", ret);

	if (ret == 0x72) {
		int wait_cnt = 20;

		ret = i2c_smbus_write_byte_data(client, 0xE0, 0x01);
		if (ret < 0)
			return ret;

		while (wait_cnt > 0) {
			ret = i2c_smbus_read_byte_data(client, 0xB3);
			if (ret < 0)
				return ret;
			if (ret == 0)
				break;
			usleep_range(1000, 2000);
			wait_cnt--;
		}
	}

	return 0;
}

static int lc898217_power_on(struct lc898217_device *lc898217)
{
	struct device *dev = lc898217->sd.dev;
	int ret;

	ret = regulator_enable(lc898217->vin);
	if (ret < 0)
		return ret;

	if (lc898217->vdd) {
		ret = regulator_enable(lc898217->vdd);
		if (ret < 0)
			goto err_disable_vin;
	}

	usleep_range(LC898217_CTRL_DELAY_US, LC898217_CTRL_DELAY_US + 100);

	ret = lc898217_init(lc898217);
	if (ret < 0)
		goto err_disable_regs;

	return 0;

err_disable_regs:
	if (lc898217->vdd)
		regulator_disable(lc898217->vdd);
err_disable_vin:
	regulator_disable(lc898217->vin);
	dev_err(dev, "power on failed: %d\n", ret);
	return ret;
}

static void lc898217_power_off(struct lc898217_device *lc898217)
{
	struct i2c_client *client = v4l2_get_subdevdata(&lc898217->sd);
	int ret;

	if (lc898217->focus && lc898217->focus->val)
		lc898217_release(lc898217);

	ret = i2c_smbus_write_byte_data(client, 0x98, 0xC0);
	if (ret == 0)
		ret = i2c_smbus_write_byte_data(client, 0x96, 0x28);
	if (ret == 0)
		ret = i2c_smbus_write_byte_data(client, 0xF6, 0x80);
	if (ret < 0)
		dev_dbg(lc898217->sd.dev, "standby I2C write failed: %d\n", ret);

	if (lc898217->vdd)
		regulator_disable(lc898217->vdd);
	regulator_disable(lc898217->vin);
}

static int lc898217_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct lc898217_device *lc898217 = to_lc898217_vcm(ctrl);
	int ret;

	if (ctrl->id == V4L2_CID_FOCUS_ABSOLUTE) {
		dev_dbg(lc898217->sd.dev, "pos %d\n", ctrl->val);
		ret = lc898217_set_position(lc898217, ctrl->val);
		if (ret) {
			dev_err(lc898217->sd.dev, "set focus I2C failure: %d\n",
				ret);
			return ret;
		}
	}

	return 0;
}

static const struct v4l2_ctrl_ops lc898217_vcm_ctrl_ops = {
	.s_ctrl = lc898217_set_ctrl,
};

static int lc898217_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct lc898217_device *lc898217 = sd_to_lc898217_vcm(sd);

	return lc898217_power_on(lc898217);
}

static int lc898217_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct lc898217_device *lc898217 = sd_to_lc898217_vcm(sd);

	lc898217_power_off(lc898217);

	return 0;
}

static const struct v4l2_subdev_internal_ops lc898217_int_ops = {
	.open = lc898217_open,
	.close = lc898217_close,
};

static const struct v4l2_subdev_ops lc898217_ops = { };

static void lc898217_register_nodes_work(struct work_struct *work)
{
	struct lc898217_device *lc898217 = container_of(to_delayed_work(work),
							 struct lc898217_device,
							 register_nodes_work);
	unsigned int i;

	/* Wait for the sensor's lens-focus notifier to bind us. */
	for (i = 0; i < 50 && !lc898217->sd.v4l2_dev; i++)
		msleep(100);

	if (lc898217->sd.v4l2_dev)
		(void)v4l2_device_register_subdev_nodes(lc898217->sd.v4l2_dev);
}

static void lc898217_subdev_cleanup(struct lc898217_device *lc898217)
{
	v4l2_async_unregister_subdev(&lc898217->sd);
	v4l2_ctrl_handler_free(&lc898217->ctrls);
	media_entity_cleanup(&lc898217->sd.entity);
}

static int lc898217_init_controls(struct lc898217_device *lc898217)
{
	struct v4l2_ctrl_handler *hdl = &lc898217->ctrls;
	const struct v4l2_ctrl_ops *ops = &lc898217_vcm_ctrl_ops;

	v4l2_ctrl_handler_init(hdl, 1);

	lc898217->focus = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_FOCUS_ABSOLUTE,
					    0, LC898217_MAX_FOCUS_POS,
					    LC898217_FOCUS_STEPS, 0);

	if (hdl->error)
		return hdl->error;

	lc898217->sd.ctrl_handler = hdl;

	return 0;
}

static int lc898217_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct lc898217_device *lc898217;
	int ret;

	lc898217 = devm_kzalloc(dev, sizeof(*lc898217), GFP_KERNEL);
	if (!lc898217)
		return -ENOMEM;

	lc898217->vin = devm_regulator_get(dev, "vin");
	if (IS_ERR(lc898217->vin))
		return dev_err_probe(dev, PTR_ERR(lc898217->vin),
				     "cannot get vin regulator\n");

	lc898217->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(lc898217->vdd)) {
		if (PTR_ERR(lc898217->vdd) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(lc898217->vdd),
					     "cannot get vdd regulator\n");
		lc898217->vdd = NULL;
	}

	v4l2_i2c_subdev_init(&lc898217->sd, client, &lc898217_ops);
	/*
	 * The stock DT node uses reg = <0x0a>, but the LC898217 sits at
	 * 0x72 (0xE4 >> 1); the vendor V4L2 driver overwrites client->addr
	 * the same way.  Keep the firmware address for set_position().
	 */
	client->addr = LC898217_I2C_ADDR;
	lc898217->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	lc898217->sd.internal_ops = &lc898217_int_ops;

	ret = lc898217_init_controls(lc898217);
	if (ret)
		goto err_cleanup;

	ret = media_entity_pads_init(&lc898217->sd.entity, 0, NULL);
	if (ret < 0)
		goto err_cleanup;

	lc898217->sd.entity.function = MEDIA_ENT_F_LENS;

	ret = v4l2_async_register_subdev(&lc898217->sd);
	if (ret < 0)
		goto err_cleanup;

	/*
	 * When the VCM is bound through a sensor's lens-focus notifier it can
	 * register before the binding has happened: the parent then already ran
	 * v4l2_device_register_subdev_nodes(), so no device node is created.
	 * Retry from a delayed work until the binding gives us a v4l2_device.
	 */
	INIT_DELAYED_WORK(&lc898217->register_nodes_work,
			  lc898217_register_nodes_work);
	schedule_delayed_work(&lc898217->register_nodes_work,
			      msecs_to_jiffies(500));

	dev_info(dev, "LC898217 VCM registered\n");

	return 0;

err_cleanup:
	lc898217_subdev_cleanup(lc898217);
	return ret;
}

static void lc898217_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct lc898217_device *lc898217 = sd_to_lc898217_vcm(sd);

	cancel_delayed_work_sync(&lc898217->register_nodes_work);
	lc898217_subdev_cleanup(lc898217);
}

static const struct i2c_device_id lc898217_id_table[] = {
	{ LC898217_NAME, 0 },
	{ },
};
MODULE_DEVICE_TABLE(i2c, lc898217_id_table);

static const struct of_device_id lc898217_of_table[] = {
	{ .compatible = "mediatek,lc898217" },
	{ },
};
MODULE_DEVICE_TABLE(of, lc898217_of_table);

static struct i2c_driver lc898217_i2c_driver = {
	.driver = {
		.name = LC898217_NAME,
		.of_match_table = lc898217_of_table,
	},
	.probe = lc898217_probe,
	.remove = lc898217_remove,
	.id_table = lc898217_id_table,
};

module_i2c_driver(lc898217_i2c_driver);

MODULE_AUTHOR("Sam Hung <Sam.Hung@mediatek.com>");
MODULE_DESCRIPTION("LC898217 VCM driver");
MODULE_LICENSE("GPL v2");
