// SPDX-License-Identifier: GPL-2.0-only
/*
 * ChromeOS EC motion sensor driver for the Google Pixel C.
 *
 * Each accelerometer or gyroscope reported by the EC is its own IIO device
 * with the attribute names and units of the mainline cros_ec_sensors driver:
 * in_<type>_{x,y,z}_raw, in_<type>_scale and sampling_frequency in Hz.
 *
 * When the EC has a sensor FIFO, each device also has a triggered buffer and
 * its own trigger, fired for every sample the FIFO holds for that sensor.
 * The EC only samples for the AP and fills the FIFO while the AP has set a
 * rate, so the rate is sent to the EC while the buffer runs and set back to 0
 * when it stops.
 *
 * The ambient light sensor is a device with in_illuminance_input in lux, as
 * in the mainline cros_ec_light_prox driver. The EC samples it on its own to
 * dim the lightbar, so it is only read directly.
 */

#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/mfd/cros_ec.h>
#include <linux/mfd/cros_ec_commands.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/timekeeping.h>

/* The EC reports 16-bit signed samples across the configured range. */
#define CROS_EC_SENSOR_BITS 16

enum {
	CROS_EC_SENSOR_X,
	CROS_EC_SENSOR_Y,
	CROS_EC_SENSOR_Z,
	CROS_EC_SENSOR_TIMESTAMP,
	CROS_EC_SENSOR_CHANNELS,
};

struct cros_ec_sensor_state {
	struct cros_ec_device *ec;
	struct cros_ec_dev *ec_dev;
	struct cros_ec_sensor_platform *platform;
	/* Serializes EC commands and the rate state below. */
	struct mutex lock;
	enum motionsensor_type type;
	/* sampling_frequency_available in mHz: 0 (off), minimum, maximum. */
	int frequencies[3];
	/* Requested ODR in mHz, sent to the EC while the buffer runs. */
	int odr;
	bool streaming;
	struct iio_chan_spec channels[CROS_EC_SENSOR_CHANNELS];
	struct iio_trigger *trig;
	/*
	 * The sample being pushed, set just before the trigger fires: three
	 * axes, padding, then room for the 64-bit timestamp.
	 */
	s16 scan[8] __aligned(8);
	s64 timestamp;
};

/* Always capture all three axes; the IIO core picks out enabled ones. */
static const unsigned long cros_ec_sensor_scan_masks[] = {
	BIT(CROS_EC_SENSOR_X) | BIT(CROS_EC_SENSOR_Y) | BIT(CROS_EC_SENSOR_Z),
	0,
};

#define CROS_EC_SENSOR_XFER_PAYLOAD_SIZE \
	(sizeof(struct cros_ec_motion_sense_params) > \
	 sizeof(struct cros_ec_motion_sense_response) ? \
	 sizeof(struct cros_ec_motion_sense_params) : \
	 sizeof(struct cros_ec_motion_sense_response))

static int cros_ec_sensor_xfer(struct cros_ec_sensor_state *state,
		struct cros_ec_motion_sense_params *params,
		void *response, size_t response_size)
{
	u8 buffer[sizeof(struct cros_ec_command) +
		  CROS_EC_SENSOR_XFER_PAYLOAD_SIZE];
	struct cros_ec_command *msg = (struct cros_ec_command *)buffer;
	unsigned int size = max_t(unsigned int, sizeof(*params), response_size);
	int ret;

	if (size > CROS_EC_SENSOR_XFER_PAYLOAD_SIZE)
		return -EMSGSIZE;

	memset(buffer, 0, sizeof(buffer));
	msg->version = 2;
	msg->command = EC_CMD_MOTION_SENSE_CMD + state->ec_dev->cmd_offset;
	msg->outsize = sizeof(*params);
	msg->insize = response_size;
	memcpy(msg->data, params, sizeof(*params));
	ret = cros_ec_cmd_xfer_status(state->ec, msg);
	if (ret >= 0) {
		memcpy(response, msg->data, response_size);
		/* A positive return is the response length. */
		ret = 0;
	}

	return ret;
}

static int cros_ec_sensor_get_value(struct cros_ec_sensor_state *state,
				    u8 cmd, s32 *value)
{
	struct cros_ec_motion_sense_params params = { };
	struct cros_ec_motion_sense_response response = { };
	int ret;

	params.cmd = cmd;
	params.config.sensor_num = state->platform->sensor_num;
	params.config.data = EC_MOTION_SENSE_NO_VALUE;
	ret = cros_ec_sensor_xfer(state, &params, &response,
				  sizeof(response.value));
	if (!ret)
		*value = response.value.ret;

	return ret;
}

static int cros_ec_sensor_read_raw(struct iio_dev *indio_dev,
				  const struct iio_chan_spec *chan,
				  int *val, int *val2, long mask)
{
	struct cros_ec_sensor_state *state = iio_priv(indio_dev);
	struct cros_ec_motion_sense_params params = { };
	struct cros_ec_motion_sense_response response = { };
	s32 value;
	int ret;

	mutex_lock(&state->lock);
	switch (mask) {
	case IIO_CHAN_INFO_RAW:
	case IIO_CHAN_INFO_PROCESSED:
		/*
		 * DATA returns the sensor's last sample. For a motion sensor it
		 * only changes while a buffer runs, as the EC does not sample
		 * it for the AP otherwise.
		 */
		params.cmd = MOTIONSENSE_CMD_DATA;
		params.sensor.sensor_num = state->platform->sensor_num;
		ret = cros_ec_sensor_xfer(state, &params, &response,
					  sizeof(response.data));
		if (ret)
			break;
		/* Lux is unsigned; bright light goes past 32767. */
		if (chan->type == IIO_LIGHT)
			*val = (u16)response.data.data[0];
		else
			*val = response.data.data[chan->channel2 - IIO_MOD_X];
		ret = IIO_VAL_INT;
		break;
	case IIO_CHAN_INFO_SCALE:
		ret = cros_ec_sensor_get_value(state,
				MOTIONSENSE_CMD_SENSOR_RANGE, &value);
		if (ret)
			break;
		if (state->type == MOTIONSENSE_TYPE_GYRO) {
			/* The range is in dps; IIO expects rad/s. */
			*val = 0;
			*val2 = div_s64((s64)value * 3141592653ULL,
					180 << (CROS_EC_SENSOR_BITS - 1));
			ret = IIO_VAL_INT_PLUS_NANO;
		} else {
			/* The range is in g; IIO expects m/s^2. */
			*val = div_s64((s64)value * 980665, 10);
			*val2 = 10000 << (CROS_EC_SENSOR_BITS - 1);
			ret = IIO_VAL_FRACTIONAL;
		}
		break;
	case IIO_CHAN_INFO_SAMP_FREQ:
		/*
		 * Report the rate the AP asked for, in Hz. The EC's own ODR
		 * can be higher, as the EC also samples for its gestures.
		 */
		*val = state->odr / 1000;
		*val2 = (state->odr % 1000) * 1000;
		ret = IIO_VAL_INT_PLUS_MICRO;
		break;
	default:
		ret = -EINVAL;
		break;
	}
	mutex_unlock(&state->lock);

	return ret;
}

static int cros_ec_sensor_set_value(struct cros_ec_sensor_state *state,
				    u8 cmd, s32 value)
{
	struct cros_ec_motion_sense_params params = { };
	struct cros_ec_motion_sense_response response = { };

	params.cmd = cmd;
	params.config.sensor_num = state->platform->sensor_num;
	/* Round the ODR up, so the AP gets at least the rate it asked for. */
	params.config.roundup = 1;
	params.config.data = value;

	return cros_ec_sensor_xfer(state, &params, &response,
				   sizeof(response.value));
}

/*
 * Set the AP's ODR, in mHz, and how often the EC reports FIFO data. This
 * driver does not offer batching, so ask for a report per sample. The EC
 * ignores the report interval while the ODR is 0, so set the ODR first.
 */
static int cros_ec_sensor_set_rate(struct cros_ec_sensor_state *state,
				   int odr)
{
	int ret;

	ret = cros_ec_sensor_set_value(state, MOTIONSENSE_CMD_SENSOR_ODR, odr);
	if (ret)
		return ret;

	return cros_ec_sensor_set_value(state, MOTIONSENSE_CMD_EC_RATE,
					odr ? DIV_ROUND_UP(1000000, odr) : 0);
}

static int cros_ec_sensor_write_raw(struct iio_dev *indio_dev,
				   const struct iio_chan_spec *chan,
				   int val, int val2, long mask)
{
	struct cros_ec_sensor_state *state = iio_priv(indio_dev);
	int ret = 0;

	if (mask != IIO_CHAN_INFO_SAMP_FREQ || val < 0 || val2 < 0 ||
	    val > INT_MAX / 1000 - 1)
		return -EINVAL;

	mutex_lock(&state->lock);
	state->odr = val * 1000 + val2 / 1000;
	if (state->streaming)
		ret = cros_ec_sensor_set_rate(state, state->odr);
	mutex_unlock(&state->lock);

	return ret;
}

static int cros_ec_sensor_validate_trigger(struct iio_dev *indio_dev,
					   struct iio_trigger *trig)
{
	struct cros_ec_sensor_state *state = iio_priv(indio_dev);

	return trig == state->trig ? 0 : -EINVAL;
}

static int cros_ec_sensor_trigger_validate_device(struct iio_trigger *trig,
						  struct iio_dev *indio_dev)
{
	return indio_dev == iio_trigger_get_drvdata(trig) ? 0 : -EINVAL;
}

static const struct iio_trigger_ops cros_ec_sensor_trigger_ops = {
	.owner = THIS_MODULE,
	.validate_device = cros_ec_sensor_trigger_validate_device,
};

/* Called by the FIFO reader for each sample of this sensor. */
static void cros_ec_sensor_push(void *priv, const s16 *data, s64 timestamp)
{
	struct iio_dev *indio_dev = priv;
	struct cros_ec_sensor_state *state = iio_priv(indio_dev);
	s64 offset;

	if (!iio_buffer_enabled(indio_dev))
		return;

	memcpy(state->scan, data, 3 * sizeof(*data));
	/*
	 * The FIFO reader works in boot time; IIO timestamps use the device
	 * clock, CLOCK_REALTIME unless current_timestamp_clock changes it.
	 */
	offset = iio_get_time_ns(indio_dev) - ktime_get_boot_ns();
	state->timestamp = timestamp + offset;
	/* The handler runs before this returns, so one scan slot is enough. */
	iio_trigger_poll_chained(state->trig);
}

static irqreturn_t cros_ec_sensor_trigger_handler(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct cros_ec_sensor_state *state = iio_priv(indio_dev);

	iio_push_to_buffers_with_timestamp(indio_dev, state->scan,
					   state->timestamp);
	iio_trigger_notify_done(indio_dev->trig);

	return IRQ_HANDLED;
}

static int cros_ec_sensor_buffer_postenable(struct iio_dev *indio_dev)
{
	struct cros_ec_sensor_state *state = iio_priv(indio_dev);
	int ret;

	ret = iio_triggered_buffer_postenable(indio_dev);
	if (ret)
		return ret;

	mutex_lock(&state->lock);
	ret = cros_ec_sensor_set_rate(state, state->odr);
	state->streaming = !ret;
	mutex_unlock(&state->lock);
	if (ret)
		iio_triggered_buffer_predisable(indio_dev);

	return ret;
}

static int cros_ec_sensor_buffer_predisable(struct iio_dev *indio_dev)
{
	struct cros_ec_sensor_state *state = iio_priv(indio_dev);
	int ret;

	mutex_lock(&state->lock);
	state->streaming = false;
	ret = cros_ec_sensor_set_rate(state, 0);
	mutex_unlock(&state->lock);
	if (ret)
		dev_warn(&indio_dev->dev, "cannot stop the EC sensor: %d\n",
			 ret);

	return iio_triggered_buffer_predisable(indio_dev);
}

static const struct iio_buffer_setup_ops cros_ec_sensor_buffer_ops = {
	.postenable = cros_ec_sensor_buffer_postenable,
	.predisable = cros_ec_sensor_buffer_predisable,
};

static void cros_ec_sensor_detach(void *data)
{
	struct cros_ec_sensor_state *state = data;

	cros_ec_sensors_fifo_detach(state->ec_dev,
				    state->platform->sensor_num);
}

static int cros_ec_sensor_setup_buffer(struct platform_device *pdev,
				       struct iio_dev *indio_dev)
{
	struct cros_ec_sensor_state *state = iio_priv(indio_dev);
	int ret;

	/* The usual <name>-dev<id> form, which the Intel HAL looks for. */
	state->trig = devm_iio_trigger_alloc(&pdev->dev, "%s-dev%d",
					     indio_dev->name, indio_dev->id);
	if (!state->trig)
		return -ENOMEM;
	state->trig->dev.parent = &pdev->dev;
	state->trig->ops = &cros_ec_sensor_trigger_ops;
	iio_trigger_set_drvdata(state->trig, indio_dev);
	ret = devm_iio_trigger_register(&pdev->dev, state->trig);
	if (ret)
		return ret;
	indio_dev->trig = iio_trigger_get(state->trig);

	indio_dev->available_scan_masks = cros_ec_sensor_scan_masks;
	return devm_iio_triggered_buffer_setup(&pdev->dev, indio_dev, NULL,
					       cros_ec_sensor_trigger_handler,
					       &cros_ec_sensor_buffer_ops);
}

static ssize_t cros_ec_sensor_frequency_available(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct cros_ec_sensor_state *state = iio_priv(dev_to_iio_dev(dev));
	ssize_t len = 0;
	int i;

	for (i = 0; i < ARRAY_SIZE(state->frequencies); i++)
		len += scnprintf(buf + len, PAGE_SIZE - len, "%d.%06d ",
				 state->frequencies[i] / 1000,
				 (state->frequencies[i] % 1000) * 1000);
	buf[len - 1] = '\n';

	return len;
}

static IIO_DEV_ATTR_SAMP_FREQ_AVAIL(cros_ec_sensor_frequency_available);

static struct attribute *cros_ec_sensor_attributes[] = {
	&iio_dev_attr_sampling_frequency_available.dev_attr.attr,
	NULL,
};

static const struct attribute_group cros_ec_sensor_attribute_group = {
	.attrs = cros_ec_sensor_attributes,
};

static const struct iio_info cros_ec_sensor_info = {
	.read_raw = cros_ec_sensor_read_raw,
	.write_raw = cros_ec_sensor_write_raw,
	.validate_trigger = cros_ec_sensor_validate_trigger,
	.attrs = &cros_ec_sensor_attribute_group,
	.driver_module = THIS_MODULE,
};

static const struct iio_info cros_ec_light_info = {
	.read_raw = cros_ec_sensor_read_raw,
	.driver_module = THIS_MODULE,
};

static const struct iio_chan_spec cros_ec_light_channel = {
	.type = IIO_LIGHT,
	.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
	.scan_index = -1,
};

static int cros_ec_sensor_probe(struct platform_device *pdev)
{
	struct cros_ec_sensor_state *state;
	struct cros_ec_motion_sense_params params = { };
	struct cros_ec_motion_sense_response response = { };
	struct iio_dev *indio_dev;
	int ret, i;

	indio_dev = devm_iio_device_alloc(&pdev->dev, sizeof(*state));
	if (!indio_dev)
		return -ENOMEM;
	state = iio_priv(indio_dev);

	state->ec_dev = dev_get_drvdata(pdev->dev.parent);
	if (!state->ec_dev || !state->ec_dev->ec_dev)
		return -ENODEV;
	state->ec = state->ec_dev->ec_dev;
	state->platform = dev_get_platdata(&pdev->dev);
	if (!state->platform)
		return -EINVAL;

	mutex_init(&state->lock);
	params.cmd = MOTIONSENSE_CMD_INFO;
	params.sensor.sensor_num = state->platform->sensor_num;
	ret = cros_ec_sensor_xfer(state, &params, &response,
				  sizeof(response.info));
	if (ret)
		return ret;
	state->type = response.info.type;

	indio_dev->dev.parent = &pdev->dev;
	indio_dev->name = pdev->name;
	indio_dev->modes = INDIO_DIRECT_MODE;
	platform_set_drvdata(pdev, indio_dev);

	if (state->type == MOTIONSENSE_TYPE_LIGHT) {
		indio_dev->info = &cros_ec_light_info;
		indio_dev->channels = &cros_ec_light_channel;
		indio_dev->num_channels = 1;
		return devm_iio_device_register(&pdev->dev, indio_dev);
	}

	/*
	 * Motion-sense versions before 3 do not report the supported rates.
	 * Use the defaults the mainline driver assumes for such ECs.
	 */
	if (state->type == MOTIONSENSE_TYPE_GYRO) {
		state->frequencies[1] = 25000;
		state->frequencies[2] = 100000;
	} else {
		state->frequencies[1] = 12500;
		state->frequencies[2] = 100000;
	}
	state->odr = state->frequencies[1];

	indio_dev->info = &cros_ec_sensor_info;
	for (i = CROS_EC_SENSOR_X; i <= CROS_EC_SENSOR_Z; i++) {
		state->channels[i].type =
			state->type == MOTIONSENSE_TYPE_GYRO ?
			IIO_ANGL_VEL : IIO_ACCEL;
		state->channels[i].channel2 = IIO_MOD_X + i;
		state->channels[i].modified = 1;
		state->channels[i].info_mask_separate = BIT(IIO_CHAN_INFO_RAW);
		state->channels[i].info_mask_shared_by_type =
			BIT(IIO_CHAN_INFO_SCALE);
		state->channels[i].info_mask_shared_by_all =
			BIT(IIO_CHAN_INFO_SAMP_FREQ);
		state->channels[i].scan_index = i;
		state->channels[i].scan_type.sign = 's';
		state->channels[i].scan_type.realbits = CROS_EC_SENSOR_BITS;
		state->channels[i].scan_type.storagebits = CROS_EC_SENSOR_BITS;
	}
	state->channels[CROS_EC_SENSOR_TIMESTAMP] = (struct iio_chan_spec)
		IIO_CHAN_SOFT_TIMESTAMP(CROS_EC_SENSOR_TIMESTAMP);
	indio_dev->channels = state->channels;
	indio_dev->num_channels = ARRAY_SIZE(state->channels);

	/* Without a FIFO, only direct reads are available. */
	if (state->ec_dev->sensors_fifo) {
		ret = cros_ec_sensor_setup_buffer(pdev, indio_dev);
		if (ret)
			return ret;
	}

	ret = devm_iio_device_register(&pdev->dev, indio_dev);
	if (ret || !state->trig)
		return ret;

	ret = cros_ec_sensors_fifo_attach(state->ec_dev,
					  state->platform->sensor_num,
					  cros_ec_sensor_push, indio_dev);
	if (ret)
		return ret;

	return devm_add_action_or_reset(&pdev->dev, cros_ec_sensor_detach,
					state);
}

static const struct platform_device_id cros_ec_sensor_ids[] = {
	{ .name = "cros-ec-accel" },
	{ .name = "cros-ec-gyro" },
	{ .name = "cros-ec-light" },
	{ }
};
MODULE_DEVICE_TABLE(platform, cros_ec_sensor_ids);

static struct platform_driver cros_ec_sensor_driver = {
	.driver = {
		.name = "cros-ec-sensors",
	},
	.probe = cros_ec_sensor_probe,
	.id_table = cros_ec_sensor_ids,
};
module_platform_driver(cros_ec_sensor_driver);

MODULE_DESCRIPTION("ChromeOS EC motion and light sensors for the Google Pixel C");
MODULE_LICENSE("GPL v2");
