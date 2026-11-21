// SPDX-License-Identifier: GPL-2.0-only
/*
 * ChromeOS EC motion-sense FIFO driver for the Google Pixel C.
 *
 * Copyright (C) 2015 Google, Inc
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/mfd/cros_ec.h>
#include <linux/mfd/cros_ec_commands.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/time.h>

#define PIXELC_RING_MAX_READ 64
#define PIXELC_RING_FLUSH_BIT MOTIONSENSE_SENSOR_FLAG_FLUSH

struct pixelc_ring_sample {
	u8 sensor_id;
	u8 flag;
	s16 vector[3];
	s64 timestamp;
} __packed;

struct pixelc_ring_state {
	struct cros_ec_device *ec;
	u16 cmd_offset;
	struct mutex lock;
	struct notifier_block notifier;
	struct iio_trigger *trig;
	struct pixelc_ring_sample *samples;
	unsigned int sample_capacity;
	struct ec_response_motion_sense_fifo_info fifo_info;
	s64 fifo_timestamp_ns;
	s64 last_timestamp_ns;
};

static s64 pixelc_ring_now_ns(void)
{
	struct timespec ts;

	get_monotonic_boottime(&ts);
	return timespec_to_ns(&ts);
}

static int pixelc_ring_xfer(struct pixelc_ring_state *state,
			    void *out, size_t outsize,
			    void *in, size_t insize)
{
	struct cros_ec_command *msg;
	unsigned int size;
	int ret;

	if (outsize > state->ec->max_request ||
	    insize > state->ec->max_response)
		return -EMSGSIZE;

	size = max_t(unsigned int, outsize, insize);
	msg = kzalloc(sizeof(*msg) + size, GFP_KERNEL);
	if (!msg)
		return -ENOMEM;

	msg->version = 2;
	msg->command = EC_CMD_MOTION_SENSE_CMD + state->cmd_offset;
	msg->outsize = outsize;
	msg->insize = insize;
	memcpy(msg->data, out, outsize);

	ret = cros_ec_cmd_xfer_status(state->ec, msg);
	if (ret >= 0) {
		memcpy(in, msg->data, insize);
		/* A positive return is the response length. */
		ret = 0;
	}

	kfree(msg);
	return ret;
}

static int
pixelc_ring_fifo_info(struct pixelc_ring_state *state,
		     struct ec_response_motion_sense_fifo_info *info)
{
	struct ec_params_motion_sense params = { };
	u8 response[sizeof(*info) + 2 * CROS_EC_MOTIONSENSE_MAX_SENSORS];
	int ret;

	params.cmd = MOTIONSENSE_CMD_FIFO_INFO;
	ret = pixelc_ring_xfer(state, &params, sizeof(params), response,
			       sizeof(response));
	if (ret)
		return ret;

	memcpy(info, response, sizeof(*info));
	return 0;
}

/* Legacy EC firmware can report several samples before a timestamp marker. */
static void
pixelc_ring_spread_timestamps(struct pixelc_ring_sample *samples,
			      unsigned int count, s64 start, s64 end)
{
	unsigned int pending[CROS_EC_MOTIONSENSE_MAX_SENSORS] = { };
	s64 period[CROS_EC_MOTIONSENSE_MAX_SENSORS];
	unsigned int i, id;

	for (i = 0; i < count; i++) {
		id = samples[i].sensor_id;
		if (id < ARRAY_SIZE(pending) && !samples[i].flag)
			pending[id]++;
	}

	for (id = 0; id < ARRAY_SIZE(pending); id++)
		if (pending[id])
			period[id] = div_s64(end - start, pending[id]);

	for (i = 0; i < count; i++) {
		id = samples[i].sensor_id;
		if (id >= ARRAY_SIZE(pending) || samples[i].flag)
			continue;
		pending[id]--;
		samples[i].timestamp = end - pending[id] * period[id];
	}
}

static int
pixelc_ring_process(struct pixelc_ring_state *state,
		    s64 timestamp, struct ec_response_motion_sensor_data *in,
		    unsigned int *sample_count)
{
	struct pixelc_ring_sample *out;
	int axis;

	if (*sample_count >= state->sample_capacity)
		return -ENOSPC;

	out = &state->samples[*sample_count];
	out->sensor_id = in->sensor_num;
	out->timestamp = timestamp;
	if (in->flags & MOTIONSENSE_SENSOR_FLAG_FLUSH) {
		out->flag = PIXELC_RING_FLUSH_BIT;
		memset(out->vector, 0, sizeof(out->vector));
	} else {
		out->flag = 0;
		for (axis = 0; axis < 3; axis++)
			out->vector[axis] = in->data[axis];
	}
	(*sample_count)++;
	return 0;
}

static irqreturn_t pixelc_ring_handler(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct pixelc_ring_state *state = iio_priv(indio_dev);
	struct ec_response_motion_sense_fifo_info info;
	struct ec_response_motion_sense_fifo_data *response;
	struct ec_response_motion_sensor_data *entry;
	s64 current_timestamp;
	s64 fifo_timestamp_ns;
	unsigned int remaining, request_count, max_request_count;
	unsigned int number_data, i, samples = 0;
	unsigned int first = 0;
	size_t response_size;
	int ret;

	(void)irq;
	mutex_lock(&state->lock);
	memcpy(&info, &state->fifo_info, sizeof(info));
	fifo_timestamp_ns = state->fifo_timestamp_ns;
	mutex_unlock(&state->lock);
	current_timestamp = state->last_timestamp_ns;
	remaining = info.count;
	if (state->ec->max_response <= sizeof(*response)) {
		dev_err_ratelimited(&indio_dev->dev,
					"pixelc: invalid EC max_response=%u\n",
					state->ec->max_response);
		goto done;
	}
	max_request_count = (state->ec->max_response - sizeof(*response)) /
		sizeof(*entry);
	if (!max_request_count) {
		dev_err_ratelimited(&indio_dev->dev,
				    "EC response cannot hold a FIFO record\n");
		goto done;
	}
	while (remaining) {
		request_count = min_t(unsigned int, remaining,
				       PIXELC_RING_MAX_READ);
		request_count = min(request_count, max_request_count);
		response_size = sizeof(*response) +
			request_count * sizeof(*entry);
		response = kzalloc(response_size, GFP_KERNEL);
		if (!response)
			break;

		{
			struct ec_params_motion_sense params = { };

			params.cmd = MOTIONSENSE_CMD_FIFO_READ;
			params.fifo_read.max_data_vector = request_count;
			ret = pixelc_ring_xfer(state, &params, sizeof(params),
					       response, response_size);
		}
		if (ret) {
			dev_err_ratelimited(&indio_dev->dev,
					    "FIFO read of %u records failed: %d\n",
					    request_count, ret);
			kfree(response);
			break;
		}

		number_data = min_t(unsigned int, response->number_data,
				    request_count);
		if (!number_data) {
			kfree(response);
			break;
		}
		entry = response->data;
		for (i = 0; i < number_data; i++, entry++) {
			s64 timestamp;

			if (!(entry->flags &
			      MOTIONSENSE_SENSOR_FLAG_TIMESTAMP)) {
				pixelc_ring_process(state, current_timestamp,
						    entry, &samples);
				continue;
			}

			timestamp = fifo_timestamp_ns +
				(s64)(s32)(entry->timestamp - info.timestamp) *
				1000;
			if (timestamp <= current_timestamp)
				continue;

			pixelc_ring_spread_timestamps(state->samples + first,
						     samples - first,
						     current_timestamp,
						     timestamp);
			first = samples;
			current_timestamp = timestamp;
		}
		remaining -= number_data;
		kfree(response);
	}

done:
	/* Use the FIFO interrupt for a trailing group without a marker. */
	if (!remaining && first < samples &&
	    fifo_timestamp_ns > current_timestamp) {
		pixelc_ring_spread_timestamps(state->samples + first,
					     samples - first,
					     current_timestamp,
					     fifo_timestamp_ns);
		current_timestamp = fifo_timestamp_ns;
	}
	if (indio_dev->active_scan_mask &&
	    !bitmap_empty(indio_dev->active_scan_mask,
			  indio_dev->masklength)) {
		for (i = 0; i < samples; i++)
			iio_push_to_buffers(indio_dev,
					    (u8 *)&state->samples[i]);
	}
	state->last_timestamp_ns = current_timestamp;
	iio_trigger_notify_done(indio_dev->trig);
	return IRQ_HANDLED;
}

static int pixelc_ring_event(struct notifier_block *nb,
			     unsigned long queued_during_suspend,
			     void *notify)
{
	struct pixelc_ring_state *state =
		container_of(nb, struct pixelc_ring_state, notifier);
	struct cros_ec_device *ec = state->ec;

	(void)notify;
	if (queued_during_suspend ||
	    ec->event_data.event_type != EC_MKBP_EVENT_SENSOR_FIFO)
		return NOTIFY_DONE;
	if (ec->event_size != sizeof(ec->event_data.data.sensor_fifo))
		return NOTIFY_DONE;

	mutex_lock(&state->lock);
	memcpy(&state->fifo_info, &ec->event_data.data.sensor_fifo.info,
	       sizeof(state->fifo_info));
	state->fifo_timestamp_ns = pixelc_ring_now_ns();
	mutex_unlock(&state->lock);

	iio_trigger_poll_chained(state->trig);
	return NOTIFY_OK;
}

static const struct iio_info pixelc_ring_info = {
	.driver_module = THIS_MODULE,
};

static const struct iio_trigger_ops pixelc_ring_trigger_ops = {
	.owner = THIS_MODULE,
};

/* Unmodified, so the scan elements are named in_accel_<name>_*. */
#define PIXELC_RING_ID(_index, _name) { \
	.type = IIO_ACCEL, \
	.scan_index = (_index), .scan_type = { .sign = 'u', \
		.realbits = 8, .storagebits = 8 }, .extend_name = (_name), \
}

#define PIXELC_RING_AXIS(_axis) { \
	.type = IIO_ACCEL, .modified = 1, .channel2 = IIO_MOD_##_axis, \
	.scan_index = CHANNEL_##_axis, .scan_type = { .sign = 's', \
		.realbits = 16, .storagebits = 16 }, .extend_name = "ring", \
}

enum {
	CHANNEL_SENSOR_ID,
	CHANNEL_SENSOR_FLAG,
	CHANNEL_X,
	CHANNEL_Y,
	CHANNEL_Z,
	CHANNEL_TIMESTAMP,
	CHANNEL_COUNT,
};

static const struct iio_chan_spec pixelc_ring_channels[] = {
	PIXELC_RING_ID(CHANNEL_SENSOR_ID, "id"),
	PIXELC_RING_ID(CHANNEL_SENSOR_FLAG, "flag"),
	PIXELC_RING_AXIS(X),
	PIXELC_RING_AXIS(Y),
	PIXELC_RING_AXIS(Z),
	IIO_CHAN_SOFT_TIMESTAMP(CHANNEL_TIMESTAMP),
};

static int pixelc_ring_probe(struct platform_device *pdev)
{
	struct cros_ec_dev *ec_dev = dev_get_drvdata(pdev->dev.parent);
	struct pixelc_ring_state *state;
	struct iio_dev *indio_dev;
	int ret;

	if (!ec_dev || !ec_dev->ec_dev)
		return -ENODEV;

	indio_dev = devm_iio_device_alloc(&pdev->dev, sizeof(*state));
	if (!indio_dev)
		return -ENOMEM;
	state = iio_priv(indio_dev);
	state->ec = ec_dev->ec_dev;
	state->cmd_offset = ec_dev->cmd_offset;
	mutex_init(&state->lock);

	ret = pixelc_ring_fifo_info(state, &state->fifo_info);
	if (ret || !state->fifo_info.size)
		return -ENODEV;
	state->sample_capacity = state->fifo_info.size;
	state->samples = devm_kcalloc(&pdev->dev, state->sample_capacity,
				      sizeof(*state->samples), GFP_KERNEL);
	if (!state->samples)
		return -ENOMEM;
	state->last_timestamp_ns = pixelc_ring_now_ns();

	indio_dev->dev.parent = &pdev->dev;
	indio_dev->name = "cros-ec-ring";
	indio_dev->info = &pixelc_ring_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = pixelc_ring_channels;
	indio_dev->num_channels = ARRAY_SIZE(pixelc_ring_channels);
	platform_set_drvdata(pdev, indio_dev);

	state->trig = devm_iio_trigger_alloc(&pdev->dev,
					     "%s-trigger%d",
					     indio_dev->name, indio_dev->id);
	if (!state->trig)
		return -ENOMEM;
	state->trig->ops = &pixelc_ring_trigger_ops;
	state->trig->dev.parent = &pdev->dev;
	iio_trigger_set_drvdata(state->trig, indio_dev);
	ret = iio_trigger_register(state->trig);
	if (ret)
		return ret;

	ret = iio_triggered_buffer_setup(indio_dev, NULL,
					 pixelc_ring_handler, NULL);
	if (ret)
		goto err_trigger;
	ret = iio_device_register(indio_dev);
	if (ret)
		goto err_buffer;

	state->notifier.notifier_call = pixelc_ring_event;
	ret = blocking_notifier_chain_register(&state->ec->event_notifier,
					       &state->notifier);
	if (ret)
		goto err_device;
	return 0;

err_device:
	iio_device_unregister(indio_dev);
err_buffer:
	iio_triggered_buffer_cleanup(indio_dev);
err_trigger:
	iio_trigger_unregister(state->trig);
	return ret;
}

static int pixelc_ring_remove(struct platform_device *pdev)
{
	struct iio_dev *indio_dev = platform_get_drvdata(pdev);
	struct pixelc_ring_state *state = iio_priv(indio_dev);

	blocking_notifier_chain_unregister(&state->ec->event_notifier,
					   &state->notifier);
	iio_device_unregister(indio_dev);
	iio_triggered_buffer_cleanup(indio_dev);
	iio_trigger_unregister(state->trig);
	return 0;
}

static const struct platform_device_id pixelc_ring_ids[] = {
	{ .name = "cros-ec-ring" },
	{ }
};
MODULE_DEVICE_TABLE(platform, pixelc_ring_ids);

static struct platform_driver pixelc_ring_driver = {
	.driver = {
		.name = "cros-ec-ring",
	},
	.probe = pixelc_ring_probe,
	.remove = pixelc_ring_remove,
	.id_table = pixelc_ring_ids,
};
module_platform_driver(pixelc_ring_driver);

MODULE_DESCRIPTION("Pixel C ChromeOS EC sensor FIFO ring");
MODULE_LICENSE("GPL v2");
