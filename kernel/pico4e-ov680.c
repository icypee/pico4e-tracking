// SPDX-License-Identifier: GPL-2.0
/*
 * The PICO 4 Pro / PICO 4 Enterprise eye and mouth tracking camera aggregator
 * (OmniVision OV680 on CCI 1 master 1, two lanes of CSIPHY 2, stock cam-sensor5).
 *
 * The OV680 aggregates the headset's internal OV6211 IR cameras (left eye, right eye,
 * and mouth/lower face) into a single vertically stacked 400x1600 RAW8 (Y8) stream
 * (Mode 0 in com.qti.sensormodule.liteon_ov680.bin).
 *
 * Following pico4-imx471.c:
 *  - Probe never touches the sensor over I2C so an original PICO 4 (which has no OV680)
 *    still completes CAMSS's v4l2-async notifier without error.
 *  - PICO's proprietary OV680 init/mode register tables stay out of the kernel and are
 *    loaded via request_firmware() from qcom/sm8250/pico4/ov680-mode.bin, extracted
 *    from the headset's own vendor image by tools/extract_etft_modes.py.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-subdev.h>

#define OV680_WIDTH		400
#define OV680_HEIGHT		1600	/* 4x 400x400 stacked RAW8 tiles (Mode 0) */
#define OV680_CODE		MEDIA_BUS_FMT_Y8_1X8
#define OV680_MCLK_HZ		19200000
#define OV680_PIXEL_RATE	480000000LL	/* opPixelClk = 480 MHz */
#define OV680_LINK_FREQ		960000000LL	/* 480 MHz * 8 bpp / (2 lanes * 2 DDR) */

#define OV680_REG_CHIP_ID	0x6000
#define OV680_CHIP_ID		0x1e

/* OV680 internal SCCB master bridge registers targeting broadcast OV6211 slave 0xe0 */
#define OV680_SCCB_SLAVE	0x6b20
#define OV680_SCCB_ADDR_H	0x6b21
#define OV680_SCCB_ADDR_L	0x6b22
#define OV680_SCCB_DATA		0x6b23
#define OV680_SCCB_TRIG		0x6b24
#define OV680_OV6211_BCAST	0xe0
#define OV680_SCCB_COMMIT	0x10

/* Custom V4L2 control: OV6211 IR LED hardware strobe trigger (0x3208 = 0xa1 / 0xa0) */
#define V4L2_CID_PICO4E_STROBE	(V4L2_CID_USER_BASE | 0x1010)

#define OV680_MODE_FIRMWARE	"qcom/sm8250/pico4/ov680-mode.bin"
#define OV680_MODE_MAGIC	"OV680M1\0"
#define OV680_MODE_HEADER	32
#define OV680_MODE_WRITE	5	/* be16 reg, u8 val, le16 delay_ms */
#define OV680_MODE_MAX_WRITES	8192

struct ov680_fw_layout {
	u32 init_cnt;
	u32 mode0_cnt;
	u32 stream_on_cnt;
	u32 stream_off_cnt;
	u32 strobe_on_cnt;
	u32 strobe_off_cnt;
};

struct pico4e_ov680 {
	struct device *dev;
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;
	struct v4l2_ctrl *strobe;
	struct clk *mclk;
	struct regulator *vio;
	struct regulator *vdig;
	struct regulator *bob;
	struct regulator *vio_en;	/* shared GPIO 58 (CAM_VIO / AW210XX 1V8) */
	struct gpio_desc *reset;	/* GPIO 5 */
	struct gpio_desc *standby;	/* GPIO 37 */
	struct gpio_desc *flash;	/* GPIO 78 (CAM_FLASH / custom1) */
	const struct firmware *fw;
	struct ov680_fw_layout layout;
	bool streaming;
};

static const s64 pico4e_ov680_link_freqs[] = { OV680_LINK_FREQ };

static int pico4e_ov680_write(struct pico4e_ov680 *cam, u16 reg, u8 val)
{
	u8 buf[3] = { reg >> 8, reg & 0xff, val };
	int ret = i2c_master_send(cam->client, buf, sizeof(buf));

	return ret < 0 ? ret : ret == sizeof(buf) ? 0 : -EIO;
}

static int pico4e_ov680_read8(struct pico4e_ov680 *cam, u16 reg, u8 *val)
{
	u8 addr[2] = { reg >> 8, reg & 0xff };
	struct i2c_msg msgs[] = {
		{ .addr = cam->client->addr, .len = sizeof(addr), .buf = addr },
		{ .addr = cam->client->addr, .flags = I2C_M_RD, .len = 1, .buf = val },
	};
	int ret = i2c_transfer(cam->client->adapter, msgs, ARRAY_SIZE(msgs));

	return ret == ARRAY_SIZE(msgs) ? 0 : (ret < 0 ? ret : -EIO);
}

static int pico4e_ov680_write_sccb_bcast(struct pico4e_ov680 *cam, u16 sensor_reg, u8 val)
{
	int ret;

	ret = pico4e_ov680_write(cam, OV680_SCCB_SLAVE, OV680_OV6211_BCAST);
	if (ret)
		return ret;
	usleep_range(1000, 1500);
	ret = pico4e_ov680_write(cam, OV680_SCCB_ADDR_H, sensor_reg >> 8);
	if (ret)
		return ret;
	usleep_range(1000, 1500);
	ret = pico4e_ov680_write(cam, OV680_SCCB_ADDR_L, sensor_reg & 0xff);
	if (ret)
		return ret;
	usleep_range(1000, 1500);
	ret = pico4e_ov680_write(cam, OV680_SCCB_DATA, val);
	if (ret)
		return ret;
	usleep_range(1000, 1500);
	ret = pico4e_ov680_write(cam, OV680_SCCB_TRIG, OV680_SCCB_COMMIT);
	if (ret)
		return ret;
	usleep_range(1000, 1500);
	return 0;
}

static int pico4e_ov680_run_table(struct pico4e_ov680 *cam, u32 start_idx, u32 count)
{
	const u8 *base = cam->fw->data + OV680_MODE_HEADER + (size_t)start_idx * OV680_MODE_WRITE;
	u32 i;

	for (i = 0; i < count; i++) {
		const u8 *p = base + (size_t)i * OV680_MODE_WRITE;
		u16 reg = get_unaligned_be16(p);
		u8 val = p[2];
		u16 dly_ms = get_unaligned_le16(p + 3);
		int ret = pico4e_ov680_write(cam, reg, val);

		if (ret) {
			dev_err(cam->dev, "OV680 write failed at idx %u (0x%04x=0x%02x): %d\n",
				start_idx + i, reg, val, ret);
			return ret;
		}
		if (dly_ms)
			usleep_range((unsigned long)dly_ms * 1000, (unsigned long)dly_ms * 1000 + 200);
	}
	return 0;
}

static int pico4e_ov680_load_fw(struct pico4e_ov680 *cam)
{
	const struct firmware *fw;
	struct ov680_fw_layout l;
	u64 total;
	int ret;

	if (cam->fw)
		return 0;

	ret = request_firmware(&fw, OV680_MODE_FIRMWARE, cam->dev);
	if (ret) {
		dev_err(cam->dev, "missing %s: %d\n", OV680_MODE_FIRMWARE, ret);
		return ret;
	}
	if (fw->size < OV680_MODE_HEADER || memcmp(fw->data, OV680_MODE_MAGIC, 8)) {
		dev_err(cam->dev, "%s: invalid header\n", OV680_MODE_FIRMWARE);
		release_firmware(fw);
		return -EINVAL;
	}

	l.init_cnt       = get_unaligned_le32(fw->data + 8);
	l.mode0_cnt      = get_unaligned_le32(fw->data + 12);
	l.stream_on_cnt  = get_unaligned_le32(fw->data + 16);
	l.stream_off_cnt = get_unaligned_le32(fw->data + 20);
	l.strobe_on_cnt  = get_unaligned_le32(fw->data + 24);
	l.strobe_off_cnt = get_unaligned_le32(fw->data + 28);

	total = (u64)l.init_cnt + l.mode0_cnt + l.stream_on_cnt +
		l.stream_off_cnt + l.strobe_on_cnt + l.strobe_off_cnt;
	if (!l.init_cnt || total > OV680_MODE_MAX_WRITES ||
	    fw->size != OV680_MODE_HEADER + (size_t)total * OV680_MODE_WRITE) {
		dev_err(cam->dev, "%s: invalid table size (total=%llu, size=%zu)\n",
			OV680_MODE_FIRMWARE, total, fw->size);
		release_firmware(fw);
		return -EINVAL;
	}

	cam->layout = l;
	cam->fw = fw;
	return 0;
}

/*
 * Stock powerUpSequence from com.qti.sensormodule.liteon_ov680.bin (node 4):
 *   reset=0 (1ms) -> standby=1 (2ms) -> vio_en/custom2=1 (2ms) ->
 *   vio=1.8V (1ms) -> vdig=1.2V (1ms) -> mclk6=19.2MHz (1ms) ->
 *   reset=1 (1ms) -> flash/custom1=1 (100ms)
 */
static int pico4e_ov680_power_on(struct pico4e_ov680 *cam)
{
	int ret;

	ret = pm_runtime_resume_and_get(cam->dev);
	if (ret < 0)
		return ret;

	ret = regulator_enable(cam->bob);
	if (ret)
		goto err_pm;

	gpiod_set_value_cansleep(cam->reset, 0);
	usleep_range(1000, 1500);

	gpiod_set_value_cansleep(cam->standby, 1);
	usleep_range(2000, 2500);

	ret = regulator_enable(cam->vio_en);
	if (ret)
		goto err_standby;
	usleep_range(2000, 2500);

	ret = regulator_enable(cam->vio);
	if (ret)
		goto err_vio_en;
	usleep_range(1000, 1500);

	ret = regulator_enable(cam->vdig);
	if (ret)
		goto err_vio;
	usleep_range(1000, 1500);

	ret = clk_set_rate(cam->mclk, OV680_MCLK_HZ);
	if (ret)
		goto err_vdig;
	ret = clk_prepare_enable(cam->mclk);
	if (ret)
		goto err_vdig;
	usleep_range(1000, 1500);

	gpiod_set_value_cansleep(cam->reset, 1);
	usleep_range(1000, 1500);

	if (cam->flash)
		gpiod_set_value_cansleep(cam->flash, 1);
	msleep(100);

	return 0;

err_vdig:
	regulator_disable(cam->vdig);
err_vio:
	regulator_disable(cam->vio);
err_vio_en:
	regulator_disable(cam->vio_en);
err_standby:
	gpiod_set_value_cansleep(cam->standby, 0);
	regulator_disable(cam->bob);
err_pm:
	pm_runtime_put(cam->dev);
	return ret;
}

static void pico4e_ov680_power_off(struct pico4e_ov680 *cam)
{
	gpiod_set_value_cansleep(cam->reset, 0);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(cam->standby, 0);
	if (cam->flash)
		gpiod_set_value_cansleep(cam->flash, 0);
	regulator_disable(cam->vio_en);
	usleep_range(1000, 1500);
	regulator_disable(cam->vio);
	clk_disable_unprepare(cam->mclk);
	usleep_range(1000, 1500);
	regulator_disable(cam->vdig);
	regulator_disable(cam->bob);
	pm_runtime_put(cam->dev);
}

static int pico4e_ov680_start(struct pico4e_ov680 *cam)
{
	u8 id = 0;
	u32 off = 0;
	int ret;

	ret = pico4e_ov680_read8(cam, OV680_REG_CHIP_ID, &id);
	if (ret) {
		dev_err(cam->dev, "no answer at 0x%02x (original PICO 4 without ET/FT?): %d\n",
			cam->client->addr, ret);
		return ret;
	}
	if (id != OV680_CHIP_ID) {
		dev_err(cam->dev, "chip ID 0x%02x, expected OV680 (0x%02x)\n", id, OV680_CHIP_ID);
		return -ENODEV;
	}

	/* 1. Run 3,683-write OV680 init sequence */
	ret = pico4e_ov680_run_table(cam, off, cam->layout.init_cnt);
	if (ret)
		return ret;
	off += cam->layout.init_cnt;

	/* 2. Run Mode 0 (400x1600 RAW8) register table */
	ret = pico4e_ov680_run_table(cam, off, cam->layout.mode0_cnt);
	if (ret)
		return ret;
	off += cam->layout.mode0_cnt;

	/* 3. Run streamOn table */
	ret = pico4e_ov680_run_table(cam, off, cam->layout.stream_on_cnt);
	if (ret)
		return ret;

	cam->streaming = true;
	ret = v4l2_ctrl_handler_setup(&cam->ctrls);
	if (ret)
		return ret;

	return 0;
}

static int pico4e_ov680_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct pico4e_ov680 *cam = container_of(sd, struct pico4e_ov680, sd);
	u32 stream_off_start;
	int ret;

	if (!!enable == cam->streaming)
		return 0;

	if (!enable) {
		stream_off_start = cam->layout.init_cnt + cam->layout.mode0_cnt +
				   cam->layout.stream_on_cnt;
		pico4e_ov680_run_table(cam, stream_off_start, cam->layout.stream_off_cnt);
		cam->streaming = false;
		pico4e_ov680_power_off(cam);
		return 0;
	}

	ret = pico4e_ov680_load_fw(cam);
	if (ret)
		return ret;
	ret = pico4e_ov680_power_on(cam);
	if (ret)
		return ret;
	ret = pico4e_ov680_start(cam);
	if (ret) {
		cam->streaming = false;
		pico4e_ov680_power_off(cam);
	}
	return ret;
}

static int pico4e_ov680_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct pico4e_ov680 *cam = container_of(ctrl->handler, struct pico4e_ov680, ctrls);
	u32 strobe_base;
	int ret;

	if (!cam->streaming)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		/* OV6211 coarse exposure: 0x3501 (high), 0x3502 (low) via OV680 SCCB bridge */
		ret = pico4e_ov680_write_sccb_bcast(cam, 0x3501, (ctrl->val >> 4) & 0xff);
		if (!ret)
			ret = pico4e_ov680_write_sccb_bcast(cam, 0x3502, (ctrl->val & 0x0f) << 4);
		return ret;
	case V4L2_CID_ANALOGUE_GAIN:
		/* OV6211 gain: 0x350b via OV680 SCCB bridge (stock Mode 0 default = 0x80) */
		return pico4e_ov680_write_sccb_bcast(cam, 0x350b, ctrl->val & 0xff);
	case V4L2_CID_PICO4E_STROBE:
		strobe_base = cam->layout.init_cnt + cam->layout.mode0_cnt +
			      cam->layout.stream_on_cnt + cam->layout.stream_off_cnt;
		if (ctrl->val)
			return pico4e_ov680_run_table(cam, strobe_base, cam->layout.strobe_on_cnt);
		return pico4e_ov680_run_table(cam, strobe_base + cam->layout.strobe_on_cnt,
					      cam->layout.strobe_off_cnt);
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ctrl_ops pico4e_ov680_ctrl_ops = {
	.s_ctrl = pico4e_ov680_s_ctrl,
};

static const struct v4l2_ctrl_config pico4e_ov680_strobe_ctrl = {
	.ops = &pico4e_ov680_ctrl_ops,
	.id = V4L2_CID_PICO4E_STROBE,
	.name = "IR Strobe Enable",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.min = 0,
	.max = 1,
	.step = 1,
	.def = 1,
};

static void pico4e_ov680_fill_fmt(struct v4l2_mbus_framefmt *fmt)
{
	*fmt = (struct v4l2_mbus_framefmt) {
		.width = OV680_WIDTH,
		.height = OV680_HEIGHT,
		.code = OV680_CODE,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
	};
}

static int pico4e_ov680_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	pico4e_ov680_fill_fmt(v4l2_subdev_state_get_format(state, 0));
	return 0;
}

static int pico4e_ov680_set_fmt(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				struct v4l2_subdev_format *format)
{
	pico4e_ov680_fill_fmt(&format->format);
	return 0;
}

static int pico4e_ov680_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				       struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = OV680_CODE;
	return 0;
}

static int pico4e_ov680_enum_frame_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
					struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != OV680_CODE)
		return -EINVAL;
	fse->min_width = OV680_WIDTH;
	fse->max_width = OV680_WIDTH;
	fse->min_height = OV680_HEIGHT;
	fse->max_height = OV680_HEIGHT;
	return 0;
}

static const struct v4l2_subdev_video_ops pico4e_ov680_video_ops = {
	.s_stream = pico4e_ov680_s_stream,
};

static const struct v4l2_subdev_pad_ops pico4e_ov680_pad_ops = {
	.enum_mbus_code = pico4e_ov680_enum_mbus_code,
	.enum_frame_size = pico4e_ov680_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = pico4e_ov680_set_fmt,
};

static const struct v4l2_subdev_ops pico4e_ov680_ops = {
	.video = &pico4e_ov680_video_ops,
	.pad = &pico4e_ov680_pad_ops,
};

static const struct v4l2_subdev_internal_ops pico4e_ov680_internal_ops = {
	.init_state = pico4e_ov680_init_state,
};

static int pico4e_ov680_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct pico4e_ov680 *cam;
	struct v4l2_ctrl *ctrl;
	int ret;

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	cam->dev = dev;
	cam->client = client;

	cam->mclk = devm_clk_get(dev, "xclk");
	if (IS_ERR(cam->mclk))
		return dev_err_probe(dev, PTR_ERR(cam->mclk), "no MCLK\n");
	cam->vio = devm_regulator_get(dev, "vio");
	if (IS_ERR(cam->vio))
		return dev_err_probe(dev, PTR_ERR(cam->vio), "no VIO\n");
	cam->vdig = devm_regulator_get(dev, "vdig");
	if (IS_ERR(cam->vdig))
		return dev_err_probe(dev, PTR_ERR(cam->vdig), "no VDIG\n");
	cam->bob = devm_regulator_get(dev, "bob");
	if (IS_ERR(cam->bob))
		return dev_err_probe(dev, PTR_ERR(cam->bob), "no BOB\n");
	cam->vio_en = devm_regulator_get(dev, "vio-en");
	if (IS_ERR(cam->vio_en))
		return dev_err_probe(dev, PTR_ERR(cam->vio_en), "no vio-en supply\n");
	cam->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(cam->reset))
		return dev_err_probe(dev, PTR_ERR(cam->reset), "no reset line\n");
	cam->standby = devm_gpiod_get(dev, "standby", GPIOD_OUT_LOW);
	if (IS_ERR(cam->standby))
		return dev_err_probe(dev, PTR_ERR(cam->standby), "no standby line\n");
	cam->flash = devm_gpiod_get_optional(dev, "flash", GPIOD_OUT_LOW);
	if (IS_ERR(cam->flash))
		return dev_err_probe(dev, PTR_ERR(cam->flash), "bad flash line\n");

	v4l2_i2c_subdev_init(&cam->sd, client, &pico4e_ov680_ops);
	cam->sd.internal_ops = &pico4e_ov680_internal_ops;
	cam->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	cam->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	v4l2_ctrl_handler_init(&cam->ctrls, 5);
	ctrl = v4l2_ctrl_new_int_menu(&cam->ctrls, NULL, V4L2_CID_LINK_FREQ,
				      ARRAY_SIZE(pico4e_ov680_link_freqs) - 1, 0,
				      pico4e_ov680_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	v4l2_ctrl_new_std(&cam->ctrls, NULL, V4L2_CID_PIXEL_RATE, OV680_PIXEL_RATE,
			  OV680_PIXEL_RATE, 1, OV680_PIXEL_RATE);
	/* Stock Mode 0 default: 0x3501=0x06, 0x3502=0x90 -> 0x69 (105 lines) */
	cam->exposure = v4l2_ctrl_new_std(&cam->ctrls, &pico4e_ov680_ctrl_ops,
					  V4L2_CID_EXPOSURE, 4, 390, 1, 0x69);
	/* Stock Mode 0 default: 0x350b=0x80 */
	cam->gain = v4l2_ctrl_new_std(&cam->ctrls, &pico4e_ov680_ctrl_ops,
				      V4L2_CID_ANALOGUE_GAIN, 0x10, 0xf8, 1, 0x80);
	cam->strobe = v4l2_ctrl_new_custom(&cam->ctrls, &pico4e_ov680_strobe_ctrl, NULL);
	ret = cam->ctrls.error;
	if (ret)
		goto err_ctrls;
	cam->sd.ctrl_handler = &cam->ctrls;

	cam->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&cam->sd.entity, 1, &cam->pad);
	if (ret)
		goto err_ctrls;

	ret = v4l2_subdev_init_finalize(&cam->sd);
	if (ret)
		goto err_entity;

	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&cam->sd);
	if (ret) {
		dev_err_probe(dev, ret, "cannot register OV680 subdevice\n");
		goto err_pm;
	}

	return 0;

err_pm:
	pm_runtime_disable(dev);
	v4l2_subdev_cleanup(&cam->sd);
err_entity:
	media_entity_cleanup(&cam->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&cam->ctrls);
	return ret;
}

static void pico4e_ov680_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct pico4e_ov680 *cam = container_of(sd, struct pico4e_ov680, sd);

	v4l2_async_unregister_subdev(sd);
	if (cam->streaming)
		pico4e_ov680_power_off(cam);
	pm_runtime_disable(&client->dev);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&cam->ctrls);
	release_firmware(cam->fw);
}

static const struct of_device_id pico4e_ov680_of_match[] = {
	{ .compatible = "pico,phoenix-ov680" },
	{ }
};
MODULE_DEVICE_TABLE(of, pico4e_ov680_of_match);

static struct i2c_driver pico4e_ov680_driver = {
	.probe = pico4e_ov680_probe,
	.remove = pico4e_ov680_remove,
	.driver = {
		.name = "pico4e-ov680",
		.of_match_table = pico4e_ov680_of_match,
	},
};
module_i2c_driver(pico4e_ov680_driver);

MODULE_FIRMWARE(OV680_MODE_FIRMWARE);
MODULE_DESCRIPTION("PICO 4 Pro / Enterprise eye and mouth camera aggregator (OV680)");
MODULE_LICENSE("GPL");
