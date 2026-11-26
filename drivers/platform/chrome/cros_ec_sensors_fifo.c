// SPDX-License-Identifier: GPL-2.0-only
/*
 * cros_ec_sensors_fifo - read the ChromeOS EC motion sensor FIFO
 *
 * The EC queues the samples of all its motion sensors in one FIFO and sends
 * an MKBP event when the AP should drain it. Read the FIFO on each event,
 * convert the EC timestamps to boot time and pass every sample to the driver
 * of the sensor it belongs to.
 *
 * Copyright (C) 2015 Google, Inc
 */

#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/mfd/cros_ec.h>
#include <linux/mfd/cros_ec_commands.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/slab.h>
#include <linux/timekeeping.h>

#include "cros_ec_dev.h"

/* Records read per host command, at most. */
#define CROS_EC_SENSORS_FIFO_MAX_READ	64

/*
 * The EC adds a timestamp after a group of samples, so a group is spread
 * back from its timestamp to the previous one. After an idle period the
 * previous timestamp can be minutes old. No sensor runs slower than 12.5 Hz,
 * so never space samples further apart than that.
 */
#define CROS_EC_SENSORS_FIFO_MAX_PERIOD_NS	(80 * NSEC_PER_MSEC)

struct cros_ec_sensors_fifo_sample {
	u8 sensor_num;
	s16 data[3];
	s64 timestamp;
};

struct cros_ec_sensors_fifo_client {
	cros_ec_sensors_push_fn push;
	void *priv;
};

struct cros_ec_sensors_fifo {
	struct cros_ec_device *ec_dev;
	struct device *dev;
	u16 cmd_offset;
	struct notifier_block notifier;
	/* Serializes FIFO reads with client changes. */
	struct mutex lock;
	struct cros_ec_sensors_fifo_client
		clients[CROS_EC_MOTIONSENSE_MAX_SENSORS];
	struct cros_ec_sensors_fifo_sample *samples;
	unsigned int capacity;
	unsigned int max_read;
	struct cros_ec_command *msg;
	s64 last_timestamp;
};

static int cros_ec_sensors_fifo_cmd(struct cros_ec_sensors_fifo *fifo,
				    struct ec_params_motion_sense *params,
				    unsigned int insize)
{
	struct cros_ec_command *msg = fifo->msg;

	msg->version = 2;
	msg->command = EC_CMD_MOTION_SENSE_CMD + fifo->cmd_offset;
	msg->outsize = sizeof(*params);
	msg->insize = insize;
	memcpy(msg->data, params, sizeof(*params));

	return cros_ec_cmd_xfer_status(fifo->ec_dev, msg);
}

/* Space each sensor's samples evenly, the last one at @end. */
static void
cros_ec_sensors_fifo_spread(struct cros_ec_sensors_fifo_sample *samples,
			    unsigned int count, s64 start, s64 end)
{
	unsigned int pending[CROS_EC_MOTIONSENSE_MAX_SENSORS] = { };
	s64 period[CROS_EC_MOTIONSENSE_MAX_SENSORS];
	unsigned int i, id;

	for (i = 0; i < count; i++)
		pending[samples[i].sensor_num]++;

	for (id = 0; id < ARRAY_SIZE(pending); id++)
		if (pending[id])
			period[id] = min_t(s64, div_s64(end - start,
							pending[id]),
					   CROS_EC_SENSORS_FIFO_MAX_PERIOD_NS);

	for (i = 0; i < count; i++) {
		id = samples[i].sensor_num;
		pending[id]--;
		samples[i].timestamp = end - pending[id] * period[id];
	}
}

static void
cros_ec_sensors_fifo_read(struct cros_ec_sensors_fifo *fifo,
			  const struct ec_response_motion_sense_fifo_info *info,
			  s64 now)
{
	struct ec_response_motion_sense_fifo_data *response =
		(void *)fifo->msg->data;
	struct ec_params_motion_sense params = { };
	struct ec_response_motion_sensor_data *entry;
	struct cros_ec_sensors_fifo_sample *sample;
	struct cros_ec_sensors_fifo_client *client;
	unsigned int remaining = info->count, count = 0, first = 0;
	unsigned int request, number, i;
	s64 current_ts = fifo->last_timestamp, ts;
	int ret;

	while (remaining) {
		request = min(remaining, fifo->max_read);
		params.cmd = MOTIONSENSE_CMD_FIFO_READ;
		params.fifo_read.max_data_vector = request;
		ret = cros_ec_sensors_fifo_cmd(fifo, &params,
					       sizeof(*response) +
					       request * sizeof(*entry));
		if (ret < 0) {
			dev_err_ratelimited(fifo->dev,
					    "sensor FIFO read failed: %d\n",
					    ret);
			break;
		}

		number = min(response->number_data, request);
		if (!number)
			break;

		for (i = 0, entry = response->data; i < number;
		     i++, entry++) {
			if (entry->flags & MOTIONSENSE_SENSOR_FLAG_TIMESTAMP) {
				/*
				 * EC time is in microseconds; the event
				 * reported the EC time at @now.
				 */
				ts = now + (s64)(s32)(entry->timestamp -
						      info->timestamp) *
					   NSEC_PER_USEC;
				if (ts <= current_ts)
					continue;
				cros_ec_sensors_fifo_spread(fifo->samples +
							    first,
							    count - first,
							    current_ts, ts);
				first = count;
				current_ts = ts;
				continue;
			}

			/* Skip flush markers, unknown sensors and overflow. */
			if (entry->flags & MOTIONSENSE_SENSOR_FLAG_FLUSH ||
			    entry->sensor_num >= ARRAY_SIZE(fifo->clients) ||
			    count >= fifo->capacity)
				continue;

			sample = &fifo->samples[count++];
			sample->sensor_num = entry->sensor_num;
			memcpy(sample->data, entry->data, sizeof(sample->data));
			sample->timestamp = current_ts;
		}
		remaining -= number;
	}

	/* Samples after the last timestamp end at the event. */
	if (first < count && now > current_ts) {
		cros_ec_sensors_fifo_spread(fifo->samples + first,
					    count - first, current_ts, now);
		current_ts = now;
	}
	fifo->last_timestamp = current_ts;

	for (i = 0; i < count; i++) {
		sample = &fifo->samples[i];
		client = &fifo->clients[sample->sensor_num];
		if (client->push)
			client->push(client->priv, sample->data,
				     sample->timestamp);
	}
}

static int cros_ec_sensors_fifo_event(struct notifier_block *nb,
				      unsigned long queued_during_suspend,
				      void *notify)
{
	struct cros_ec_sensors_fifo *fifo =
		container_of(nb, struct cros_ec_sensors_fifo, notifier);
	struct cros_ec_device *ec_dev = fifo->ec_dev;
	struct ec_response_motion_sense_fifo_info info;
	s64 now;

	if (ec_dev->event_data.event_type != EC_MKBP_EVENT_SENSOR_FIFO ||
	    ec_dev->event_size != sizeof(ec_dev->event_data.data.sensor_fifo))
		return NOTIFY_DONE;

	/* Samples left from suspend are read with the next event. */
	if (queued_during_suspend)
		return NOTIFY_OK;

	now = ktime_get_boot_ns();
	memcpy(&info, &ec_dev->event_data.data.sensor_fifo.info, sizeof(info));

	mutex_lock(&fifo->lock);
	cros_ec_sensors_fifo_read(fifo, &info, now);
	mutex_unlock(&fifo->lock);

	return NOTIFY_OK;
}

int cros_ec_sensors_fifo_attach(struct cros_ec_dev *ec, u8 sensor_num,
				cros_ec_sensors_push_fn push, void *priv)
{
	struct cros_ec_sensors_fifo *fifo = ec->sensors_fifo;
	int ret = 0;

	if (!fifo)
		return -ENODEV;
	if (sensor_num >= CROS_EC_MOTIONSENSE_MAX_SENSORS)
		return -EINVAL;

	mutex_lock(&fifo->lock);
	if (fifo->clients[sensor_num].push) {
		ret = -EBUSY;
	} else {
		fifo->clients[sensor_num].push = push;
		fifo->clients[sensor_num].priv = priv;
	}
	mutex_unlock(&fifo->lock);

	return ret;
}
EXPORT_SYMBOL_GPL(cros_ec_sensors_fifo_attach);

void cros_ec_sensors_fifo_detach(struct cros_ec_dev *ec, u8 sensor_num)
{
	struct cros_ec_sensors_fifo *fifo = ec->sensors_fifo;

	if (!fifo || sensor_num >= CROS_EC_MOTIONSENSE_MAX_SENSORS)
		return;

	mutex_lock(&fifo->lock);
	fifo->clients[sensor_num].push = NULL;
	fifo->clients[sensor_num].priv = NULL;
	mutex_unlock(&fifo->lock);
}
EXPORT_SYMBOL_GPL(cros_ec_sensors_fifo_detach);

static void cros_ec_sensors_fifo_unregister(void *data)
{
	struct cros_ec_sensors_fifo *fifo = data;

	blocking_notifier_chain_unregister(&fifo->ec_dev->event_notifier,
					   &fifo->notifier);
}

int cros_ec_sensors_fifo_init(struct cros_ec_dev *ec)
{
	struct ec_response_motion_sense_fifo_info *info;
	struct ec_params_motion_sense params = { };
	const size_t record = sizeof(struct ec_response_motion_sensor_data);
	const size_t header = sizeof(struct ec_response_motion_sense_fifo_data);
	struct cros_ec_sensors_fifo *fifo;
	unsigned int info_size, read_size;
	int ret;

	fifo = devm_kzalloc(ec->dev, sizeof(*fifo), GFP_KERNEL);
	if (!fifo)
		return -ENOMEM;

	fifo->ec_dev = ec->ec_dev;
	fifo->dev = ec->dev;
	fifo->cmd_offset = ec->cmd_offset;
	mutex_init(&fifo->lock);

	info_size = sizeof(*info) +
		    CROS_EC_MOTIONSENSE_MAX_SENSORS * sizeof(info->lost[0]);
	if (fifo->ec_dev->max_response < info_size)
		return -EMSGSIZE;
	fifo->max_read = min_t(unsigned int, CROS_EC_SENSORS_FIFO_MAX_READ,
			       (fifo->ec_dev->max_response - header) / record);
	read_size = header + fifo->max_read * record;

	fifo->msg = devm_kzalloc(ec->dev, sizeof(*fifo->msg) +
				 max3(info_size, read_size,
				      (unsigned int)sizeof(params)),
				 GFP_KERNEL);
	if (!fifo->msg)
		return -ENOMEM;

	params.cmd = MOTIONSENSE_CMD_FIFO_INFO;
	ret = cros_ec_sensors_fifo_cmd(fifo, &params, info_size);
	if (ret < 0)
		return ret;
	info = (void *)fifo->msg->data;
	if (!info->size)
		return -ENODEV;

	fifo->capacity = info->size;
	fifo->samples = devm_kcalloc(ec->dev, fifo->capacity,
				     sizeof(*fifo->samples), GFP_KERNEL);
	if (!fifo->samples)
		return -ENOMEM;
	fifo->last_timestamp = ktime_get_boot_ns();

	fifo->notifier.notifier_call = cros_ec_sensors_fifo_event;
	ret = blocking_notifier_chain_register(&fifo->ec_dev->event_notifier,
					       &fifo->notifier);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(ec->dev,
				       cros_ec_sensors_fifo_unregister, fifo);
	if (ret)
		return ret;

	ec->sensors_fifo = fifo;
	return 0;
}
