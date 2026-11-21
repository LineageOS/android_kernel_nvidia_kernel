/*
 * ChromeOS EC motion sensor driver for the Google Pixel C.
 */

#include <linux/iio/iio.h>
#include <linux/kernel.h>
#include <linux/mfd/cros_ec.h>
#include <linux/mfd/cros_ec_commands.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

struct cros_ec_sensor_state {
	struct cros_ec_device *ec;
	struct cros_ec_dev *ec_dev;
	struct cros_ec_sensor_platform *platform;
	struct mutex lock;
	enum motionsensor_type type;
	enum motionsensor_location location;
	struct iio_chan_spec channels[3];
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

	BUILD_BUG_ON(sizeof(struct cros_ec_motion_sense_params) >
		     CROS_EC_SENSOR_XFER_PAYLOAD_SIZE);
	BUILD_BUG_ON(sizeof(struct cros_ec_motion_sense_response) >
		     CROS_EC_SENSOR_XFER_PAYLOAD_SIZE);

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

static int cros_ec_sensor_read_raw(struct iio_dev *indio_dev,
				  const struct iio_chan_spec *chan,
				  int *val, int *val2, long mask)
{
	struct cros_ec_sensor_state *state = iio_priv(indio_dev);
	struct cros_ec_motion_sense_params params = { };
	struct cros_ec_motion_sense_response response = { };
	int ret;

	if (mask != IIO_CHAN_INFO_RAW &&
	    mask != IIO_CHAN_INFO_FREQUENCY &&
	    mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;

	mutex_lock(&state->lock);
	if (mask == IIO_CHAN_INFO_RAW) {
		params.cmd = CROS_EC_MOTIONSENSE_CMD_DATA;
		params.sensor.sensor_num = state->platform->sensor_num;
		ret = cros_ec_sensor_xfer(state, &params, &response,
					  sizeof(response.data));
		if (!ret)
			*val = response.data.data[chan->channel2 - IIO_MOD_X];
	} else {
		params.cmd = mask == IIO_CHAN_INFO_FREQUENCY ?
			CROS_EC_MOTIONSENSE_CMD_SENSOR_ODR :
			CROS_EC_MOTIONSENSE_CMD_EC_RATE;
		params.config.sensor_num = state->platform->sensor_num;
		params.config.data = CROS_EC_MOTION_SENSE_NO_VALUE;
		ret = cros_ec_sensor_xfer(state, &params, &response,
					  sizeof(response.value));
		if (!ret)
			*val = response.value.ret;
	}
	mutex_unlock(&state->lock);

	return ret ? ret : IIO_VAL_INT;
}

static int cros_ec_sensor_write_raw(struct iio_dev *indio_dev,
				   const struct iio_chan_spec *chan,
				   int val, int val2, long mask)
{
	struct cros_ec_sensor_state *state = iio_priv(indio_dev);
	struct cros_ec_motion_sense_params params = { };
	struct cros_ec_motion_sense_response response = { };
	int ret;

	if (val2 || (mask != IIO_CHAN_INFO_FREQUENCY &&
		     mask != IIO_CHAN_INFO_SAMP_FREQ))
		return -EINVAL;
	if (val < 0)
		return -EINVAL;

	mutex_lock(&state->lock);
	params.cmd = mask == IIO_CHAN_INFO_FREQUENCY ?
		CROS_EC_MOTIONSENSE_CMD_SENSOR_ODR :
		CROS_EC_MOTIONSENSE_CMD_EC_RATE;
	params.config.sensor_num = state->platform->sensor_num;
	params.config.roundup = mask == IIO_CHAN_INFO_FREQUENCY;
	params.config.data = val;
	ret = cros_ec_sensor_xfer(state, &params, &response,
				  sizeof(response.value));
	mutex_unlock(&state->lock);

	return ret;
}

static const struct iio_info cros_ec_sensor_info = {
	.read_raw = cros_ec_sensor_read_raw,
	.write_raw = cros_ec_sensor_write_raw,
	.driver_module = THIS_MODULE,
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
	state->location = response.info.location;

	indio_dev->dev.parent = &pdev->dev;
	indio_dev->name = dev_name(&pdev->dev);
	indio_dev->info = &cros_ec_sensor_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	for (i = 0; i < 3; i++) {
		state->channels[i].type =
			state->type == CROS_EC_MOTIONSENSE_TYPE_GYRO ?
			IIO_ANGL_VEL : IIO_ACCEL;
		state->channels[i].channel2 = IIO_MOD_X + i;
		state->channels[i].modified = 1;
		state->channels[i].info_mask_separate = BIT(IIO_CHAN_INFO_RAW);
		state->channels[i].info_mask_shared_by_all =
			BIT(IIO_CHAN_INFO_FREQUENCY) |
			BIT(IIO_CHAN_INFO_SAMP_FREQ);
		state->channels[i].scan_type.sign = 's';
		state->channels[i].scan_type.realbits = 16;
		state->channels[i].scan_type.storagebits = 16;
	}
	indio_dev->channels = state->channels;
	indio_dev->num_channels = ARRAY_SIZE(state->channels);
	platform_set_drvdata(pdev, indio_dev);

	return devm_iio_device_register(&pdev->dev, indio_dev);
}

static const struct platform_device_id cros_ec_sensor_ids[] = {
	{ .name = "cros-ec-sensors" },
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

MODULE_DESCRIPTION("ChromeOS EC motion sensors for the Google Pixel C");
MODULE_LICENSE("GPL v2");
