// SPDX-License-Identifier: GPL-2.0
/*
 * Eye-safe Awinic AW21009 / AW210XX IR LED driver for the
 * PICO 4 Pro / PICO 4 Enterprise (stock qupv3_se17_i2c, addr 0x20).
 *
 * Verified against live PICO OS 5.13.7 (b9665) on PICO 4 Enterprise A8E40
 * (sysfs /sys/class/leds/aw210xx_led + PvrEyeCameraBase::writeLedNode()):
 *   bus:             i2c17 (0x88c000, gpio52/53)
 *   reg:             0x20
 *   enable-gpio:     tlmm gpio55 (active high)
 *   enable-gpio-1V8: tlmm gpio58 (shared regulator etft_1v8 with OV680 CAM_VIO)
 *
 * Exact stock AW21009 register sequence (9 channels):
 *   Init:   0x70=0x00 (reset), 0x20=0x01 (GCR CHIPEN=1, 8-bit mode),
 *           0x58=0xFF (GCCR), 0x60=0x03, 0x61=0x02,
 *           0x21..0x29=0xFF (BR0..BR8 = 100% duty, stride 1)
 *   Zones:  0x46..0x48 (SL0..SL2) = Mouth / Face IR LEDs (stock: 40 = 0x28)
 *           0x49..0x4B (SL3..SL5) = Eye A IR LEDs        (stock: 10 = 0x0A)
 *           0x4C..0x4E (SL6..SL8) = Eye B IR LEDs        (stock: 10 = 0x0A)
 *   Latch:  0x45=0x00 (UPDATE)
 *
 * Eye-safety invariants enforced in kernel space:
 *  1. Starts OFF (brightness=0, CHIPEN=0, enable-gpio=0) on boot.
 *  2. Eye channels (SL3..SL8) default to stock 10 (0x0A) and are hard-capped
 *     at <= 32 (0x20) in kernel space.
 *  3. Face/mouth channels (SL0..SL2) default to stock 40 (0x28) and are
 *     hard-capped at <= 102 (0x66) in kernel space.
 *  4. Master brightness (0..255) scales the configured zone currents linearly
 *     (brightness=255 -> 1.0x stock zone current; brightness=0 -> hardware off).
 *  5. Watchdog timer automatically cuts power to the IR emitters if userspace
 *     does not refresh brightness within `watchdog_ms` (default 5000 ms).
 *  6. Immediate hardware shutoff on suspend, shutdown, and module removal.
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define AW210XX_REG_GCR		0x20
#define AW210XX_REG_BR0		0x21	/* BR0..BR8 at 0x21..0x29 (stride 1 in 8-bit mode) */
#define AW210XX_REG_UPDATE	0x45
#define AW210XX_REG_SL0		0x46	/* SL0..SL2 face/mouth, SL3..SL5 eye A, SL6..SL8 eye B */
#define AW210XX_REG_GCCR	0x58
#define AW210XX_REG_CFG60	0x60
#define AW210XX_REG_CFG61	0x61
#define AW210XX_REG_RESET	0x70
#define AW210XX_REG_VER		0x71

#define AW210XX_NUM_CHANNELS	9
#define AW210XX_FACE_CH_START	0
#define AW210XX_FACE_CH_END	2
#define AW210XX_EYE_CH_START	3
#define AW210XX_EYE_CH_END	8

#define AW210XX_STOCK_EYE_CUR	10	/* 0x0A: verified live PICO OS eye IR current */
#define AW210XX_MAX_EYE_CUR	32	/* 0x20: hard kernel eye-safety ceiling */
#define AW210XX_STOCK_FACE_CUR	40	/* 0x28: verified live PICO OS mouth/face IR current */
#define AW210XX_MAX_FACE_CUR	102	/* 0x66: hard kernel mouth/face ceiling */

#define AW210XX_DEFAULT_WD_MS	5000	/* Auto-shutoff if daemon dies without closing */
#define AW210XX_MAX_WD_MS	30000

struct pico4e_aw210xx {
	struct i2c_client *client;
	struct led_classdev cdev;
	struct gpio_desc *enable_gpio;
	struct regulator *vio;
	struct mutex lock;
	struct delayed_work watchdog_work;
	u8 reg70_id;
	u8 reg71_ver;
	u8 eye_current;
	u8 face_current;
	u32 channel_mask;
	u32 watchdog_ms;
	bool powered;
};

static int aw210xx_write(struct pico4e_aw210xx *led, u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(led->client, reg, val);
}

static int aw210xx_read(struct pico4e_aw210xx *led, u8 reg, u8 *val)
{
	int ret = i2c_smbus_read_byte_data(led->client, reg);

	if (ret < 0)
		return ret;
	*val = (u8)ret;
	return 0;
}

static void aw210xx_hw_power_off_locked(struct pico4e_aw210xx *led)
{
	u8 ch;

	if (!led->powered)
		return;

	for (ch = 0; ch < AW210XX_NUM_CHANNELS; ch++)
		aw210xx_write(led, AW210XX_REG_SL0 + ch, 0x00);
	aw210xx_write(led, AW210XX_REG_UPDATE, 0x00);
	aw210xx_write(led, AW210XX_REG_GCR, 0x00);
	gpiod_set_value_cansleep(led->enable_gpio, 0);
	regulator_disable(led->vio);
	led->powered = false;
}

static int aw210xx_hw_power_on_locked(struct pico4e_aw210xx *led)
{
	int ret;
	u8 ch, gcr = 0;

	if (led->powered)
		return 0;

	ret = regulator_enable(led->vio);
	if (ret)
		return ret;
	usleep_range(2000, 3000);

	gpiod_set_value_cansleep(led->enable_gpio, 1);
	usleep_range(2000, 3000);

	/* Verify chip ACKs on I2C (NACKs cleanly on base PICO 4) */
	ret = aw210xx_read(led, AW210XX_REG_GCR, &gcr);
	if (ret)
		goto err_off;

	aw210xx_read(led, AW210XX_REG_RESET, &led->reg70_id);
	aw210xx_read(led, AW210XX_REG_VER, &led->reg71_ver);

	/* Verbatim 14-write stock PICO OS init sequence, keeping SL0..SL8 = 0 until set */
	ret = aw210xx_write(led, AW210XX_REG_RESET, 0x00);
	if (ret)
		goto err_off;
	usleep_range(2000, 3000);

	ret = aw210xx_write(led, AW210XX_REG_GCR, 0x01);	/* CHIPEN=1, 8-bit mode */
	if (ret)
		goto err_off;
	aw210xx_write(led, AW210XX_REG_GCCR, 0xff);
	aw210xx_write(led, AW210XX_REG_CFG60, 0x03);
	aw210xx_write(led, AW210XX_REG_CFG61, 0x02);

	for (ch = 0; ch < AW210XX_NUM_CHANNELS; ch++) {
		aw210xx_write(led, AW210XX_REG_BR0 + ch, 0xff);
		aw210xx_write(led, AW210XX_REG_SL0 + ch, 0x00);
	}
	aw210xx_write(led, AW210XX_REG_UPDATE, 0x00);

	led->powered = true;
	return 0;

err_off:
	gpiod_set_value_cansleep(led->enable_gpio, 0);
	regulator_disable(led->vio);
	return ret;
}

static u8 aw210xx_scale_zone(u8 zone_cur, u8 master_brightness)
{
	u32 scaled;

	if (!zone_cur || !master_brightness)
		return 0;
	scaled = ((u32)zone_cur * (u32)master_brightness + 127U) / 255U;
	return scaled ? (u8)scaled : 1;
}

static int aw210xx_apply_brightness_locked(struct pico4e_aw210xx *led, enum led_brightness val)
{
	int ret;
	u8 ch, eye_sl, face_sl;

	if (val == LED_OFF) {
		cancel_delayed_work(&led->watchdog_work);
		aw210xx_hw_power_off_locked(led);
		return 0;
	}

	ret = aw210xx_hw_power_on_locked(led);
	if (ret)
		return ret;

	/* Enforce hard kernel eye-safety ceilings before every register update */
	eye_sl = aw210xx_scale_zone(min_t(u8, led->eye_current, AW210XX_MAX_EYE_CUR), (u8)val);
	face_sl = aw210xx_scale_zone(min_t(u8, led->face_current, AW210XX_MAX_FACE_CUR), (u8)val);

	for (ch = 0; ch < AW210XX_NUM_CHANNELS; ch++) {
		u8 cur = 0;

		if (led->channel_mask & BIT(ch)) {
			if (ch <= AW210XX_FACE_CH_END)
				cur = face_sl;
			else
				cur = eye_sl;
		}
		aw210xx_write(led, AW210XX_REG_SL0 + ch, cur);
	}
	ret = aw210xx_write(led, AW210XX_REG_UPDATE, 0x00);
	if (ret) {
		aw210xx_hw_power_off_locked(led);
		return ret;
	}

	if (led->watchdog_ms > 0)
		mod_delayed_work(system_wq, &led->watchdog_work,
				 msecs_to_jiffies(led->watchdog_ms));
	return 0;
}

static void aw210xx_watchdog_fn(struct work_struct *work)
{
	struct pico4e_aw210xx *led = container_of(work, struct pico4e_aw210xx, watchdog_work.work);

	mutex_lock(&led->lock);
	if (led->powered) {
		dev_warn(&led->client->dev,
			 "IR emitter watchdog expired (%u ms without heartbeat) — shutting off\n",
			 led->watchdog_ms);
		aw210xx_hw_power_off_locked(led);
		led->cdev.brightness = LED_OFF;
	}
	mutex_unlock(&led->lock);
}

static int aw210xx_brightness_set_blocking(struct led_classdev *cdev, enum led_brightness val)
{
	struct pico4e_aw210xx *led = container_of(cdev, struct pico4e_aw210xx, cdev);
	int ret;

	mutex_lock(&led->lock);
	ret = aw210xx_apply_brightness_locked(led, val);
	mutex_unlock(&led->lock);
	return ret;
}

static ssize_t channel_mask_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct pico4e_aw210xx *led = container_of(cdev, struct pico4e_aw210xx, cdev);

	return sysfs_emit(buf, "0x%x\n", led->channel_mask);
}

static ssize_t channel_mask_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct pico4e_aw210xx *led = container_of(cdev, struct pico4e_aw210xx, cdev);
	u32 mask;

	if (kstrtou32(buf, 0, &mask))
		return -EINVAL;
	mutex_lock(&led->lock);
	led->channel_mask = mask & 0x1ff;
	if (led->powered)
		aw210xx_apply_brightness_locked(led, led->cdev.brightness);
	mutex_unlock(&led->lock);
	return count;
}
static DEVICE_ATTR_RW(channel_mask);

static ssize_t eye_current_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct pico4e_aw210xx *led = container_of(cdev, struct pico4e_aw210xx, cdev);

	return sysfs_emit(buf, "%u (stock=%u hard_max=%u)\n",
			  led->eye_current, AW210XX_STOCK_EYE_CUR, AW210XX_MAX_EYE_CUR);
}

static ssize_t eye_current_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct pico4e_aw210xx *led = container_of(cdev, struct pico4e_aw210xx, cdev);
	u32 val;

	if (kstrtou32(buf, 0, &val) || val > AW210XX_MAX_EYE_CUR)
		return -EINVAL;
	mutex_lock(&led->lock);
	led->eye_current = (u8)val;
	if (led->powered)
		aw210xx_apply_brightness_locked(led, led->cdev.brightness);
	mutex_unlock(&led->lock);
	return count;
}
static DEVICE_ATTR_RW(eye_current);

static ssize_t face_current_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct pico4e_aw210xx *led = container_of(cdev, struct pico4e_aw210xx, cdev);

	return sysfs_emit(buf, "%u (stock=%u hard_max=%u)\n",
			  led->face_current, AW210XX_STOCK_FACE_CUR, AW210XX_MAX_FACE_CUR);
}

static ssize_t face_current_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct pico4e_aw210xx *led = container_of(cdev, struct pico4e_aw210xx, cdev);
	u32 val;

	if (kstrtou32(buf, 0, &val) || val > AW210XX_MAX_FACE_CUR)
		return -EINVAL;
	mutex_lock(&led->lock);
	led->face_current = (u8)val;
	if (led->powered)
		aw210xx_apply_brightness_locked(led, led->cdev.brightness);
	mutex_unlock(&led->lock);
	return count;
}
static DEVICE_ATTR_RW(face_current);

static ssize_t watchdog_ms_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct pico4e_aw210xx *led = container_of(cdev, struct pico4e_aw210xx, cdev);

	return sysfs_emit(buf, "%u\n", led->watchdog_ms);
}

static ssize_t watchdog_ms_store(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct pico4e_aw210xx *led = container_of(cdev, struct pico4e_aw210xx, cdev);
	u32 ms;

	if (kstrtou32(buf, 0, &ms) || ms < 500 || ms > AW210XX_MAX_WD_MS)
		return -EINVAL;
	mutex_lock(&led->lock);
	led->watchdog_ms = ms;
	mutex_unlock(&led->lock);
	return count;
}
static DEVICE_ATTR_RW(watchdog_ms);

static struct attribute *pico4e_aw210xx_attrs[] = {
	&dev_attr_channel_mask.attr,
	&dev_attr_eye_current.attr,
	&dev_attr_face_current.attr,
	&dev_attr_watchdog_ms.attr,
	NULL,
};
ATTRIBUTE_GROUPS(pico4e_aw210xx);

static int pico4e_aw210xx_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct pico4e_aw210xx *led;
	int ret;

	led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
	if (!led)
		return -ENOMEM;

	led->client = client;
	mutex_init(&led->lock);
	INIT_DELAYED_WORK(&led->watchdog_work, aw210xx_watchdog_fn);

	led->eye_current = AW210XX_STOCK_EYE_CUR;
	led->face_current = AW210XX_STOCK_FACE_CUR;
	led->channel_mask = 0x1ff; /* all 9 channels: bits 0..2 face/mouth, 3..5 eye A, 6..8 eye B */
	led->watchdog_ms = AW210XX_DEFAULT_WD_MS;

	led->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(led->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(led->enable_gpio), "no enable gpio\n");

	led->vio = devm_regulator_get(dev, "vio");
	if (IS_ERR(led->vio))
		return dev_err_probe(dev, PTR_ERR(led->vio), "no vio supply\n");

	/* Probe presence once briefly, then immediately power back off */
	mutex_lock(&led->lock);
	ret = aw210xx_hw_power_on_locked(led);
	if (!ret)
		aw210xx_hw_power_off_locked(led);
	mutex_unlock(&led->lock);
	if (ret) {
		dev_info(dev, "no AW210XX IR LED controller detected (base PICO 4): %d\n", ret);
		return 0; /* benign on original PICO 4 */
	}

	led->cdev.name = "pico4e:ir:eye";
	led->cdev.max_brightness = 0xff;
	led->cdev.brightness = LED_OFF;
	led->cdev.brightness_set_blocking = aw210xx_brightness_set_blocking;
	led->cdev.groups = pico4e_aw210xx_groups;
	led->cdev.flags = LED_CORE_SUSPENDRESUME;

	i2c_set_clientdata(client, led);
	ret = devm_led_classdev_register(dev, &led->cdev);
	if (ret)
		return ret;

	dev_info(dev, "registered AW21009 IR LEDs (r70=0x%02x r71=0x%02x, eye=%u/%u face=%u/%u, wd=%ums)\n",
		 led->reg70_id, led->reg71_ver,
		 led->eye_current, AW210XX_MAX_EYE_CUR,
		 led->face_current, AW210XX_MAX_FACE_CUR,
		 led->watchdog_ms);
	return 0;
}

static void pico4e_aw210xx_remove(struct i2c_client *client)
{
	struct pico4e_aw210xx *led = i2c_get_clientdata(client);

	if (!led)
		return;
	cancel_delayed_work_sync(&led->watchdog_work);
	mutex_lock(&led->lock);
	aw210xx_hw_power_off_locked(led);
	mutex_unlock(&led->lock);
}

static void pico4e_aw210xx_shutdown(struct i2c_client *client)
{
	pico4e_aw210xx_remove(client);
}

static const struct of_device_id pico4e_aw210xx_of_match[] = {
	{ .compatible = "pico,phoenix-aw210xx-ir" },
	{ }
};
MODULE_DEVICE_TABLE(of, pico4e_aw210xx_of_match);

static struct i2c_driver pico4e_aw210xx_driver = {
	.probe = pico4e_aw210xx_probe,
	.remove = pico4e_aw210xx_remove,
	.shutdown = pico4e_aw210xx_shutdown,
	.driver = {
		.name = "pico4e-aw210xx-ir",
		.of_match_table = pico4e_aw210xx_of_match,
	},
};
module_i2c_driver(pico4e_aw210xx_driver);

MODULE_DESCRIPTION("Eye-safe AW21009/AW210XX IR LED driver for PICO 4 Pro / Enterprise");
MODULE_LICENSE("GPL");
