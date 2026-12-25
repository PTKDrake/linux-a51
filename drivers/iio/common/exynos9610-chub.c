// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Exynos9610 CHUB / Samsung SSP sensors.
 *
 * Mailbox, SRAM ABI and startup sequence derived from Samsung's GPL
 * drivers/staging/nanohub/{chub,chub_ipc}.c and drivers/sensorhub/ssp_*.c.
 * The firmware owns the sensor buses. AP clients use ordinary IIO channels.
 *
 * Based on patches/upstream/0220-exynos9610-chub-sensors.patch from
 * github.com/arhammahajan/gta4xl-linux at 4d4f1fdba48b, which runs on the
 * Galaxy Tab S6 Lite.  Added for the Galaxy A51: the magnetometer, the light
 * sensor, mounting positions, and the clock setup of cal_dll_apm_enable() in
 * Samsung's cal-if/exynos9610/cal_data.c, as our CMU_APM driver has no SHUB
 * clocks.
 */
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/hex.h>
#include <linux/iio/iio.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#define CHUB_BL "sensorhub/shub_bl.fw"
#define CHUB_OS "sensorhub/shub_exynos9611_a51.fw"
#define SRAM_SIZE 0x40000
#define IPC_VERSION 181024
#define PACKET_MAX 769
#define CHANNELS 16
#define EVENTS 30
#define SSP_HEADER 13
#define SSP_CMD_SIZE 64
#define CMD_ADD 0
#define CMD_REMOVE 1
#define CMD_SET 3
#define CMD_GET 4
#define CMD_REPORT 5
#define MCU 255
#define ACCEL 1
#define MAG 2
#define GYRO 4
#define LIGHT 5
#define SENSOR_COUNT 4
#define INTGR1 0x1c
#define INTCR0 0x0c
#define INTMR0 0x10
#define INTSR0 0x14
#define INTSR1 0x28
#define ISSR0 0x80
#define ALIVE BIT(31)
#define CPU_CFG 0x3d20
#define CPU_STATUS 0x3d24
#define CPU_OPTION 0x3d28

/* SSP subcommands of CMD_SET and CMD_GET (ssp_cmd_define.h) */
#define SUB_LCD_ON 5
#define SUB_AXIS 26
#define SUB_MAG_MATRIX 32
#define SUB_LIGHT_COEF 34
#define SUB_CAL_DATA 35
#define SUB_LIGHT_BRIGHTNESS 47
#define MAG_MATRIX_SIZE 27
#define MAG_CAL_SIZE 13		/* accuracy, offsets, soft iron: three LE16 each */

/* CMU_APM (cmucal-sfr.c) */
#define CMU_MUX_DLL_USER 0x0120
#define CMU_MUX_SHUB 0x1000
#define CMU_MUX_APM_BUS 0x1004
#define CMU_DIV_SHUB 0x1800
#define CMU_GATE_SHUB 0x2010
#define DLL_N_DCO 0xc65
#define SHUB_RATE ((DLL_N_DCO + 1) * 32768U)	/* the DLL divided by two */

/* These layouts are a fixed little-endian firmware ABI, including padding. */
struct chub_bootargs {
	u8 magic[16];
	__le32 version, bl_start, bl_end, code_start, code_end;
	__le32 ipc_start, ipc_end, ram_start, ram_end;
	__le32 shared_start, shared_end, dump_start, dump_end, clock;
	__le16 bootmode, kernel_log;
};

struct chub_channel {
	u32 size;
	u8 data[PACKET_MAX];
	u8 padding[3];
};

struct chub_queue {
	u32 eq, dq, full, empty;
	struct chub_channel channel[CHANNELS];
};

struct chub_event {
	u32 event, irq, status;
};

struct chub_events {
	struct chub_event event[EVENTS];
	u32 eq, dq, full, empty, irq;
};

struct chub_ipc {
	struct chub_queue queue[2]; /* C2A, A2C */
	struct chub_events events[2];
	u32 debug[3];
	u32 log_eq, log_dq, log_size, log_token, log_full;
};

struct chub;
struct chub_sensor {
	struct chub *hub;
	struct mutex lock; /* Serializes reads, enable/disable and idle work. */
	spinlock_t sample_lock; /* Protects the sample and validity flag. */
	wait_queue_head_t wait;
	struct delayed_work idle_work;
	struct iio_mount_matrix mount;
	u8 type, index;
	bool enabled, valid;
	unsigned long sample_jiffies;
	int sample[3];
	u8 accuracy;		/* compass only: 0 not calibrated to 3 good */
};

struct chub {
	struct device *dev;
	void __iomem *sram, *mailbox, *baaw, *qch, *bus_mux;
	void __iomem *dll, *sysreg, *cmu;
	struct chub_ipc __iomem *ipc;
	struct regmap *pmu;
	struct mutex command_lock; /* One SSP command in flight at a time. */
	spinlock_t reply_lock; /* Protects IRQ replies and the pending command. */
	struct completion alive, reply;
	u8 pending[3], response[64];
	size_t response_len;
	bool waiting, suspended, started;
	u64 sensor_mask;
	int irq;
	spinlock_t mag_cal_lock; /* Protects the compass calibration. */
	u8 mag_cal[MAG_CAL_SIZE];
	bool mag_cal_valid;
	struct chub_sensor *sensors[SENSOR_COUNT];
};

static const u8 sensor_types[] = { ACCEL, MAG, GYRO, LIGHT };

static_assert(sizeof(struct chub_bootargs) == 76);
static_assert(sizeof(struct chub_channel) == 776);
static_assert(sizeof(struct chub_queue) == 12432);
static_assert(sizeof(struct chub_events) == 380);
static_assert(sizeof(struct chub_ipc) == 25656);

static int chub_send(struct chub *hub, const u8 *packet)
{
	struct chub_queue __iomem *q = &hub->ipc->queue[1];
	struct chub_events __iomem *events = &hub->ipc->events[1];
	struct chub_channel __iomem *channel;
	struct chub_event __iomem *event;
	u32 eq = readl(&q->eq), dq = readl(&q->dq);
	u32 eeq = readl(&events->eq), edq = readl(&events->dq);
	u32 irq = readl(&events->irq), pending;
	u64 now = ktime_get_boottime_ns();
	int ret;

	if (eq >= CHANNELS || dq >= CHANNELS || eeq >= EVENTS ||
	    edq >= EVENTS || irq >= 15)
		return -EPROTO;
	if ((eq + 1) % CHANNELS == dq || readl(&events->full))
		return -EBUSY;
	ret = readl_poll_timeout(hub->mailbox + INTSR1, pending,
				 !(pending & BIT(irq)), 100, 30000);
	if (ret)
		return ret;
	channel = &q->channel[eq];
	writel(SSP_CMD_SIZE, &channel->size);
	memcpy_toio(channel->data, packet, SSP_CMD_SIZE);
	writel((eq + 1) % CHANNELS, &q->eq);
	event = &events->event[eeq];
	writel(0, &event->event);
	writel(irq, &event->irq);
	writel(1, &event->status);
	/* One published event consumes one slot in the firmware ring. */
	eeq = (eeq + 1) % EVENTS;
	writel(eeq, &events->eq);
	if (eeq == edq)
		writel(1, &events->full);
	writel(lower_32_bits(now), hub->mailbox + ISSR0 + 4);
	writel(upper_32_bits(now), hub->mailbox + ISSR0 + 8);
	/* Publish SRAM contents before ringing the mailbox. */
	wmb();
	writel(BIT(irq), hub->mailbox + INTGR1);
	return 0;
}

static int chub_command(struct chub *hub, u8 cmd, u8 type, u8 subcmd,
			const void *payload, size_t len, void *response,
			size_t response_size)
{
	u8 packet[SSP_CMD_SIZE] = { cmd, type, subcmd };
	unsigned long flags;
	int ret;

	if (len > SSP_CMD_SIZE - SSP_HEADER)
		return -EINVAL;
	put_unaligned_le16(len, packet + 3);
	put_unaligned_le64(ktime_get_boottime_ns(), packet + 5);
	if (len)
		memcpy(packet + SSP_HEADER, payload, len);
	mutex_lock(&hub->command_lock);
	reinit_completion(&hub->reply);
	spin_lock_irqsave(&hub->reply_lock, flags);
	memcpy(hub->pending, packet, 3);
	hub->waiting = !!response;
	hub->response_len = 0;
	spin_unlock_irqrestore(&hub->reply_lock, flags);
	ret = chub_send(hub, packet);
	if (!ret && response &&
	    !wait_for_completion_timeout(&hub->reply, msecs_to_jiffies(1500)))
		ret = -ETIMEDOUT;
	spin_lock_irqsave(&hub->reply_lock, flags);
	hub->waiting = false;
	if (!ret && response) {
		if (hub->response_len < response_size)
			ret = -EPROTO;
		else
			memcpy(response, hub->response, response_size);
	}
	spin_unlock_irqrestore(&hub->reply_lock, flags);
	mutex_unlock(&hub->command_lock);
	if (ret)
		dev_err_ratelimited(hub->dev, "command %u/%u/%u failed: %d\n",
				    cmd, type, subcmd, ret);
	return ret;
}

static unsigned int chub_data_size(u8 type)
{
	switch (type) {
	case ACCEL: case GYRO: return 6;
	case MAG: return 7; /* three axes and the accuracy */
	case LIGHT: return 28;
	default: return 0;
	}
}

static void chub_sample(struct chub *hub, u8 type, const u8 *p)
{
	struct chub_sensor *sensor;
	unsigned long flags;
	unsigned int i, n;

	for (i = 0; i < SENSOR_COUNT; i++) {
		sensor = READ_ONCE(hub->sensors[i]);
		if (!sensor || sensor->type != type)
			continue;
		spin_lock_irqsave(&sensor->sample_lock, flags);
		if (type == LIGHT) {
			sensor->sample[0] = get_unaligned_le32(p);
		} else {
			for (n = 0; n < 3; n++)
				sensor->sample[n] = (s16)get_unaligned_le16(p + n * 2);
			if (type == MAG)
				sensor->accuracy = p[6];
		}
		sensor->valid = true;
		sensor->sample_jiffies = jiffies;
		spin_unlock_irqrestore(&sensor->sample_lock, flags);
		wake_up(&sensor->wait);
	}
}

/* The hub finds the calibration itself while the phone is being turned */
static void chub_mag_calibrated(struct chub *hub, const u8 *p)
{
	unsigned long flags;

	spin_lock_irqsave(&hub->mag_cal_lock, flags);
	memcpy(hub->mag_cal, p, MAG_CAL_SIZE);
	hub->mag_cal_valid = true;
	spin_unlock_irqrestore(&hub->mag_cal_lock, flags);
	dev_info(hub->dev, "compass calibrated, accuracy %u\n", p[0]);
}

static void chub_report(struct chub *hub, const u8 *p, size_t len)
{
	unsigned int i, count, size, n;
	u8 tag, type;

	while (len) {
		tag = *p++;
		len--;
		switch (tag) {
		case 0x03: /* length-prefixed debug string */
			if (!len || p[0] > len - 1)
				return;
			n = p[0];
			dev_dbg(hub->dev, "firmware: %.*s\n", n, p + 1);
			p += n + 1;
			len -= n + 1;
			break;
		case 0x37: /* sensor type, LE16 count, samples + LE64 timestamp */
			if (len < 3)
				return;
			type = p[0];
			count = get_unaligned_le16(p + 1);
			size = chub_data_size(type);
			p += 3;
			len -= 3;
			if (!size || !count || count > len / (size + 8))
				return;
			for (; count; count--, p += size + 8, len -= size + 8)
				chub_sample(hub, type, p);
			break;
		case 0x41: /* packed sensor specifications, 46 bytes each */
			if (!len || p[0] > (len - 1) / 46)
				return;
			n = *p++;
			len--;
			for (i = 0; i < n; i++, p += 46, len -= 46)
				dev_dbg(hub->dev, "sensor %u: %.15s %*ph\n", p[0], p + 1, 30, p + 16);
			break;
		case 0x05: /* flush metadata */
			if (len < 2)
				return;
			p += 2;
			len -= 2;
			break;
		case 0x08: /* gyroscope calibration */
		case 0x0b: /* magnetometer calibration */
			n = tag == 0x08 ? 6 : 13;
			if (len < n)
				return;
			if (tag == 0x0b)
				chub_mag_calibrated(hub, p);
			p += n;
			len -= n;
			break;
		case 0x07:
			dev_info(hub->dev, "firmware ready\n");
			break;
		default:
			/* Unknown records have no common length field. */
			dev_dbg(hub->dev, "unhandled report tag %#x\n", tag);
			return;
		}
	}
}

static void chub_receive(struct chub *hub)
{
	struct chub_queue __iomem *q = &hub->ipc->queue[0];
	u32 eq = readl(&q->eq), dq = readl(&q->dq), size;
	u8 packet[PACKET_MAX];
	unsigned long flags;
	size_t len;

	if (eq >= CHANNELS || dq >= CHANNELS || eq == dq)
		return;
	size = readl(&q->channel[dq].size);
	if (size >= SSP_HEADER && size <= PACKET_MAX)
		memcpy_fromio(packet, q->channel[dq].data, size);
	/* Copy before returning ownership to CHUB. */
	writel((dq + 1) % CHANNELS, &q->dq);
	if (size < SSP_HEADER || size > PACKET_MAX)
		return;
	len = get_unaligned_le16(packet + 3);
	if (!len || len > size - SSP_HEADER)
		return;
	if (packet[0] == CMD_REPORT) {
		chub_report(hub, packet + SSP_HEADER, len);
	} else {
		spin_lock_irqsave(&hub->reply_lock, flags);
		if (hub->waiting && !memcmp(packet, hub->pending, 3)) {
			hub->response_len = min(len, sizeof(hub->response));
			memcpy(hub->response, packet + SSP_HEADER, hub->response_len);
			hub->waiting = false;
			complete(&hub->reply);
		}
		spin_unlock_irqrestore(&hub->reply_lock, flags);
	}
}

static irqreturn_t chub_irq(int irq, void *data)
{
	struct chub *hub = data;
	struct chub_events __iomem *events = &hub->ipc->events[0];
	u32 status, eq, dq, event, line;
	int budget = EVENTS;

	status = readl(hub->mailbox + INTSR0) & 0xffff0000;
	if (!status)
		return IRQ_NONE;
	if (status & ALIVE) {
		writel(ALIVE, hub->mailbox + INTCR0);
		complete(&hub->alive);
		status &= ~ALIVE;
	}
	while (status && budget--) {
		eq = readl(&events->eq);
		dq = readl(&events->dq);
		if (eq >= EVENTS || dq >= EVENTS ||
		    (eq == dq && !readl(&events->full)))
			break;
		event = readl(&events->event[dq].event);
		line = readl(&events->event[dq].irq);
		if (line >= 15 || !(status & BIT(line + 16)))
			break;
		if (event < 3)
			chub_receive(hub);
		else if (event == 3)
			dev_warn_ratelimited(hub->dev, "firmware debug event %#x\n",
					     readl(&hub->ipc->debug[0]));
		writel(0, &events->event[dq].status);
		writel((dq + 1) % EVENTS, &events->dq);
		writel(0, &events->full);
		writel(BIT(line + 16), hub->mailbox + INTCR0);
		status &= ~BIT(line + 16);
	}
	if (status) {
		dev_warn_ratelimited(hub->dev, "invalid mailbox events %#x\n", status);
		writel(status, hub->mailbox + INTCR0);
	}
	return IRQ_HANDLED;
}

static int chub_sensor_enable(struct chub_sensor *sensor, bool enable)
{
	__le32 period[2] = { cpu_to_le32(50), 0 };
	int ret;

	if (sensor->enabled == enable)
		return 0;
	ret = chub_command(sensor->hub, enable ? CMD_ADD : CMD_REMOVE,
			   sensor->type, 0, period, enable ? 8 : 4, NULL, 0);
	if (!ret)
		sensor->enabled = enable;
	return ret;
}

static void chub_sensor_idle(struct work_struct *work)
{
	struct chub_sensor *sensor = container_of(to_delayed_work(work),
						struct chub_sensor, idle_work);

	mutex_lock(&sensor->lock);
	if (!READ_ONCE(sensor->hub->suspended))
		chub_sensor_enable(sensor, false);
	mutex_unlock(&sensor->lock);
}

static bool chub_sample_ready(struct chub_sensor *sensor)
{
	if (!READ_ONCE(sensor->valid))
		return false;
	/* Light is an on-change sensor; motion data must remain fresh. */
	return sensor->type == LIGHT ||
		time_before(jiffies, READ_ONCE(sensor->sample_jiffies) + HZ);
}

static int chub_read_raw(struct iio_dev *indio_dev,
			 const struct iio_chan_spec *chan, int *val, int *val2,
			 long mask)
{
	struct chub_sensor *sensor = iio_priv(indio_dev);
	unsigned long flags;
	int ret = 0;

	if (mask == IIO_CHAN_INFO_SCALE) {
		*val = 0;
		switch (sensor->type) {
		case ACCEL: *val2 = 2394202; break;	/* 4096 LSB/g */
		case GYRO: *val2 = 610865; break;	/* 35 mdps per LSB */
		default: *val2 = 600000; break;		/* 0.06 uT, in gauss */
		}
		return IIO_VAL_INT_PLUS_NANO;
	}
	if (mask != IIO_CHAN_INFO_RAW && mask != IIO_CHAN_INFO_PROCESSED)
		return -EINVAL;
	mutex_lock(&sensor->lock);
	if (READ_ONCE(sensor->hub->suspended)) {
		ret = -EBUSY;
		goto out;
	}
	if (!sensor->enabled) {
		spin_lock_irqsave(&sensor->sample_lock, flags);
		sensor->valid = false;
		spin_unlock_irqrestore(&sensor->sample_lock, flags);
		ret = chub_sensor_enable(sensor, true);
		if (ret)
			goto out;
	}
	if (!wait_event_timeout(sensor->wait, chub_sample_ready(sensor),
				msecs_to_jiffies(2000))) {
		ret = -ETIMEDOUT;
		goto idle;
	}
	spin_lock_irqsave(&sensor->sample_lock, flags);
	*val = sensor->sample[chan->address];
	spin_unlock_irqrestore(&sensor->sample_lock, flags);
	ret = IIO_VAL_INT;
idle:
	mod_delayed_work(system_dfl_wq, &sensor->idle_work, 2 * HZ);
out:
	mutex_unlock(&sensor->lock);
	return ret;
}

static const struct iio_mount_matrix *
chub_mount(const struct iio_dev *indio_dev, const struct iio_chan_spec *chan)
{
	struct chub_sensor *sensor = iio_priv(indio_dev);

	return &sensor->mount;
}

static const struct iio_chan_spec_ext_info chub_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_TYPE, chub_mount),
	{ }
};

#define CHUB_AXIS(_type, _axis, _address) { \
	.type = _type, .modified = 1, .channel2 = IIO_MOD_##_axis, \
	.address = _address, .info_mask_separate = BIT(IIO_CHAN_INFO_RAW), \
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE), \
	.ext_info = chub_ext_info, \
}

static const struct iio_chan_spec accel_channels[] = {
	CHUB_AXIS(IIO_ACCEL, X, 0), CHUB_AXIS(IIO_ACCEL, Y, 1),
	CHUB_AXIS(IIO_ACCEL, Z, 2),
};

static const struct iio_chan_spec gyro_channels[] = {
	CHUB_AXIS(IIO_ANGL_VEL, X, 0), CHUB_AXIS(IIO_ANGL_VEL, Y, 1),
	CHUB_AXIS(IIO_ANGL_VEL, Z, 2),
};

static const struct iio_chan_spec mag_channels[] = {
	CHUB_AXIS(IIO_MAGN, X, 0), CHUB_AXIS(IIO_MAGN, Y, 1),
	CHUB_AXIS(IIO_MAGN, Z, 2),
};

static const struct iio_chan_spec light_channels[] = {
	{ .type = IIO_LIGHT, .info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED) },
};

static const struct iio_info chub_iio_info = { .read_raw = chub_read_raw };

static ssize_t in_magn_accuracy_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct chub_sensor *sensor = iio_priv(dev_to_iio_dev(dev));

	return sysfs_emit(buf, "%u\n", READ_ONCE(sensor->accuracy));
}
static DEVICE_ATTR_RO(in_magn_accuracy);

/*
 * The hub forgets its calibration when it restarts.  User space reads it here
 * to store it, and writes it back after the next start.
 */
static ssize_t in_magn_calibration_show(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct chub_sensor *sensor = iio_priv(dev_to_iio_dev(dev));
	struct chub *hub = sensor->hub;
	u8 cal[MAG_CAL_SIZE];
	unsigned long flags;
	bool valid;

	spin_lock_irqsave(&hub->mag_cal_lock, flags);
	memcpy(cal, hub->mag_cal, sizeof(cal));
	valid = hub->mag_cal_valid;
	spin_unlock_irqrestore(&hub->mag_cal_lock, flags);

	return valid ? sysfs_emit(buf, "%*phN\n", MAG_CAL_SIZE, cal) : -ENODATA;
}

static ssize_t in_magn_calibration_store(struct device *dev,
					 struct device_attribute *attr,
					 const char *buf, size_t count)
{
	struct chub_sensor *sensor = iio_priv(dev_to_iio_dev(dev));
	struct chub *hub = sensor->hub;
	u8 cal[MAG_CAL_SIZE];
	unsigned long flags;
	int ret;

	if (strcspn(buf, "\n") != 2 * MAG_CAL_SIZE || hex2bin(cal, buf, MAG_CAL_SIZE))
		return -EINVAL;

	mutex_lock(&sensor->lock);
	if (READ_ONCE(hub->suspended))
		ret = -EBUSY;
	else
		ret = chub_command(hub, CMD_SET, MAG, SUB_CAL_DATA, cal,
				   sizeof(cal), NULL, 0);
	mutex_unlock(&sensor->lock);
	if (ret)
		return ret;

	spin_lock_irqsave(&hub->mag_cal_lock, flags);
	memcpy(hub->mag_cal, cal, sizeof(cal));
	hub->mag_cal_valid = true;
	spin_unlock_irqrestore(&hub->mag_cal_lock, flags);

	return count;
}
static DEVICE_ATTR_RW(in_magn_calibration);

static struct attribute *chub_mag_attrs[] = {
	&dev_attr_in_magn_accuracy.attr,
	&dev_attr_in_magn_calibration.attr,
	NULL
};

static const struct attribute_group chub_mag_group = { .attrs = chub_mag_attrs };

static const struct iio_info chub_mag_info = {
	.read_raw = chub_read_raw,
	.attrs = &chub_mag_group,
};

static void chub_sensor_cleanup(void *data)
{
	struct chub_sensor *sensor = data;
	struct chub *hub = sensor->hub;

	cancel_delayed_work_sync(&sensor->idle_work);
	mutex_lock(&sensor->lock);
	chub_sensor_enable(sensor, false);
	mutex_unlock(&sensor->lock);
	WRITE_ONCE(hub->sensors[sensor->index], NULL);
	synchronize_irq(hub->irq);
}

static int chub_register_sensor(struct chub *hub, unsigned int index)
{
	struct iio_dev *indio_dev;
	struct chub_sensor *sensor;
	int ret;

	indio_dev = devm_iio_device_alloc(hub->dev, sizeof(*sensor));
	if (!indio_dev)
		return -ENOMEM;
	sensor = iio_priv(indio_dev);
	sensor->hub = hub;
	sensor->type = sensor_types[index];
	sensor->index = index;
	mutex_init(&sensor->lock);
	spin_lock_init(&sensor->sample_lock);
	init_waitqueue_head(&sensor->wait);
	INIT_DELAYED_WORK(&sensor->idle_work, chub_sensor_idle);
	ret = iio_read_mount_matrix(hub->dev, &sensor->mount);
	if (ret)
		return ret;
	indio_dev->info = &chub_iio_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	if (sensor->type == ACCEL) {
		indio_dev->name = "chub-accelerometer";
		indio_dev->channels = accel_channels;
		indio_dev->num_channels = ARRAY_SIZE(accel_channels);
	} else if (sensor->type == GYRO) {
		indio_dev->name = "chub-gyroscope";
		indio_dev->channels = gyro_channels;
		indio_dev->num_channels = ARRAY_SIZE(gyro_channels);
	} else if (sensor->type == MAG) {
		indio_dev->name = "chub-magnetometer";
		indio_dev->info = &chub_mag_info;
		indio_dev->channels = mag_channels;
		indio_dev->num_channels = ARRAY_SIZE(mag_channels);
	} else {
		indio_dev->name = "chub-light";
		indio_dev->channels = light_channels;
		indio_dev->num_channels = ARRAY_SIZE(light_channels);
	}
	WRITE_ONCE(hub->sensors[index], sensor);
	ret = devm_add_action_or_reset(hub->dev, chub_sensor_cleanup, sensor);
	if (ret)
		return ret;
	return devm_iio_device_register(hub->dev, indio_dev);
}

static void chub_stop(void *data)
{
	struct chub *hub = data;
	int i;

	WRITE_ONCE(hub->suspended, true);
	for (i = 0; i < SENSOR_COUNT; i++)
		if (hub->sensors[i])
			cancel_delayed_work_sync(&hub->sensors[i]->idle_work);
	writel(0xffff0000, hub->mailbox + INTMR0);
	disable_irq(hub->irq);
	if (hub->started)
		regmap_update_bits(hub->pmu, CPU_CFG, BIT(0), 0);
}

static int chub_clock_wait(struct chub *hub, u32 reg, u32 busy)
{
	u32 val;

	return readl_poll_timeout(hub->cmu + reg, val, !(val & busy), 1, 1000);
}

/*
 * The boot chain leaves DLL_APM unlocked. Switching CMU_SHUB onto that source
 * first stops the bus, including accesses to CHUB SRAM, so lock it before.
 * It stays on when the driver goes: the source is shared.
 */
static int chub_clocks_enable(struct chub *hub)
{
	u32 status;
	int ret;

	if (!(readl(hub->sysreg + 0x444) & BIT(0))) {
		if (readl(hub->cmu + CMU_MUX_APM_BUS) & BIT(0))
			return dev_err_probe(hub->dev, -EBUSY, "APM bus uses unlocked DLL\n");
		writel(DLL_N_DCO, hub->dll + 4);
		writel(0x111, hub->sysreg + 0x440);
		ret = readl_poll_timeout(hub->sysreg + 0x444, status,
					 status & BIT(0), 10, 20000);
		if (ret)
			return dev_err_probe(hub->dev, ret, "DLL lock timed out\n");
	}
	if (readl(hub->dll + 4) != DLL_N_DCO)
		return dev_err_probe(hub->dev, -EINVAL, "unexpected DLL rate\n");

	writel(readl(hub->cmu + CMU_MUX_DLL_USER) | BIT(4), hub->cmu + CMU_MUX_DLL_USER);
	ret = chub_clock_wait(hub, CMU_MUX_DLL_USER, BIT(7));
	if (ret)
		return dev_err_probe(hub->dev, ret, "DLL mux busy\n");
	/* Divide by two before the faster source comes in */
	writel((readl(hub->cmu + CMU_DIV_SHUB) & ~7) | 1, hub->cmu + CMU_DIV_SHUB);
	ret = chub_clock_wait(hub, CMU_DIV_SHUB, BIT(16));
	if (ret)
		return dev_err_probe(hub->dev, ret, "SHUB divider busy\n");
	writel(readl(hub->cmu + CMU_MUX_SHUB) | BIT(0), hub->cmu + CMU_MUX_SHUB);
	ret = chub_clock_wait(hub, CMU_MUX_SHUB, BIT(16));
	if (ret)
		return dev_err_probe(hub->dev, ret, "SHUB mux busy\n");
	writel(readl(hub->cmu + CMU_GATE_SHUB) | BIT(21), hub->cmu + CMU_GATE_SHUB);
	return 0;
}

static int chub_boot(struct chub *hub)
{
	const struct firmware *bl, *os;
	const char *name = CHUB_OS;
	struct chub_bootargs args;
	u32 code, end, start, ipc_end, status, value;
	unsigned int i, j;
	int ret;

	ret = request_firmware(&bl, CHUB_BL, hub->dev);
	if (ret)
		return ret;
	device_property_read_string(hub->dev, "firmware-name", &name);
	ret = request_firmware(&os, name, hub->dev);
	if (ret)
		goto release_bl;
	if (bl->size < 256 + sizeof(args) || bl->size > SRAM_SIZE) {
		ret = -EINVAL;
		goto release_os;
	}
	memcpy(&args, bl->data + 256, sizeof(args));
	code = le32_to_cpu(args.code_start);
	end = le32_to_cpu(args.code_end);
	start = le32_to_cpu(args.ipc_start);
	ipc_end = le32_to_cpu(args.ipc_end);
	if (memcmp(args.magic, "Nanohub OS", sizeof("Nanohub OS")) ||
	    le32_to_cpu(args.version) != IPC_VERSION ||
	    code < bl->size || end < code || end > SRAM_SIZE || os->size > end - code ||
	    start < end || ipc_end > SRAM_SIZE || ipc_end < start ||
	    ipc_end - start < sizeof(struct chub_ipc) + 96) {
		ret = -EINVAL;
		goto release_os;
	}
	ret = regmap_read(hub->pmu, CPU_STATUS, &status);
	if (ret)
		goto release_os;
	if (status & BIT(0)) {
		dev_err(hub->dev, "hub CPU already running; refusing SRAM overwrite\n");
		ret = -EBUSY;
		goto release_os;
	}
	memcpy_toio(hub->sram, bl->data, bl->size);
	memcpy_toio(hub->sram + code, os->data, os->size);
	hub->ipc = hub->sram + start;
	for (i = 0; i < 2; i++) {
		writel(0, &hub->ipc->queue[i].eq);
		writel(0, &hub->ipc->queue[i].dq);
		writel(0, &hub->ipc->queue[i].full);
		writel(1, &hub->ipc->queue[i].empty);
		memset_io(&hub->ipc->events[i], 0, sizeof(struct chub_events));
		writel(1, &hub->ipc->events[i].empty);
		for (j = 0; j < EVENTS; j++) {
			writel(0xff, &hub->ipc->events[i].event[j].event);
			writel(0xff, &hub->ipc->events[i].event[j].irq);
		}
	}
	writel(0, &hub->ipc->log_eq);
	writel(0, &hub->ipc->log_dq);
	writel(ipc_end - start - sizeof(struct chub_ipc) - 96,
	       &hub->ipc->log_size);
	writel(SHUB_RATE,
	       hub->sram + 256 + offsetof(struct chub_bootargs, clock));
	writew(0x7733, hub->sram + 256 + offsetof(struct chub_bootargs, bootmode));
	writew(0, hub->sram + 256 + offsetof(struct chub_bootargs, kernel_log));
	writel(0x40300, hub->baaw);
	writel(0x40800, hub->baaw + 4);
	writel(0x11900, hub->baaw + 8);
	writel(0x80000003, hub->baaw + 12);
	writel(0xffff0000, hub->mailbox + INTCR0);
	writel(0, hub->mailbox + INTMR0);
	writel(1, hub->mailbox + ISSR0); /* bootloader must run the supplied OS */
	value = readl(hub->qch) & ~7;
	writel(value | 4, hub->qch);
	/* CMU_SHUB user mux: select the APM bus clock, rather than OSCCLK. */
	writel(readl(hub->bus_mux) | BIT(4), hub->bus_mux);
	ret = readl_poll_timeout(hub->bus_mux, status, !(status & BIT(7)), 10, 10000);
	if (ret)
		goto release_os;
	/* Complete firmware and bootarg writes before releasing the CPU. */
	wmb();
	ret = regmap_update_bits(hub->pmu, CPU_CFG, BIT(0), BIT(0));
	if (ret)
		goto release_os;
	hub->started = true;
	ret = regmap_update_bits(hub->pmu, CPU_OPTION, BIT(15), BIT(15));
	if (ret)
		goto release_os;
	/* Boot ROM releases CPU_CFG after RESET_RELEASE is requested. */
	ret = regmap_read_poll_timeout(hub->pmu, CPU_CFG, status,
				       status & BIT(0), 1000, 20000);
	writel(value | 6, hub->qch);
	writel(value | 2, hub->qch);
	if (ret)
		goto release_os;
	for (i = 0; i < 4; i++) {
		msleep(50);
		reinit_completion(&hub->alive);
		writel(BIT(15), hub->mailbox + INTGR1);
		if (wait_for_completion_timeout(&hub->alive, msecs_to_jiffies(200)))
			break;
	}
	ret = i == 4 ? -ETIMEDOUT : 0;
	if (!ret)
		dev_info(hub->dev, "CHUB alive, clock %u Hz, IPC %#x-%#x\n",
			 SHUB_RATE, start, ipc_end);
release_os:
	release_firmware(os);
release_bl:
	release_firmware(bl);
	return ret;
}

/* Where the chips sit, and what the panel's magnets do to the compass */
static int chub_setup_sensor(struct chub *hub, u8 type)
{
	/* Defaults of Samsung's ssp_dev.c */
	static const s32 light_coef[] = { -947, -425, -1777, 1754, 3588, 1112, 1370 };
	__le32 value, coef[ARRAY_SIZE(light_coef)];
	u8 matrix[MAG_MATRIX_SIZE];
	u32 position = 0;
	int ret, i;

	if (type == LIGHT) {
		for (i = 0; i < ARRAY_SIZE(coef); i++)
			coef[i] = cpu_to_le32(light_coef[i]);
		ret = chub_command(hub, CMD_SET, LIGHT, SUB_LIGHT_COEF, coef,
				   sizeof(coef), NULL, 0);
		if (ret)
			return ret;
		value = cpu_to_le32(-1);	/* panel brightness not known */
		return chub_command(hub, CMD_SET, LIGHT, SUB_LIGHT_BRIGHTNESS,
				    &value, sizeof(value), NULL, 0);
	}
	device_property_read_u32(hub->dev, type == MAG ? "samsung,mag-position" :
				 "samsung,accel-position", &position);
	value = cpu_to_le32(position);
	ret = chub_command(hub, CMD_SET, type, SUB_AXIS, &value, sizeof(value), NULL, 0);
	if (ret || type != MAG)
		return ret;
	if (device_property_read_u8_array(hub->dev, "samsung,mag-matrix", matrix,
					  sizeof(matrix)))
		return 0;
	return chub_command(hub, CMD_SET, MAG, SUB_MAG_MATRIX, matrix,
			    sizeof(matrix), NULL, 0);
}

static int chub_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpio_desc *gpio;
	struct clk *clk;
	struct chub *hub;
	__le64 mask;
	__le32 revision;
	int ret, i;

	hub = devm_kzalloc(dev, sizeof(*hub), GFP_KERNEL);
	if (!hub)
		return -ENOMEM;
	hub->dev = dev;
	dev_info(dev, "initializing CHUB transport\n");
	platform_set_drvdata(pdev, hub);
	mutex_init(&hub->command_lock);
	spin_lock_init(&hub->reply_lock);
	spin_lock_init(&hub->mag_cal_lock);
	init_completion(&hub->alive);
	init_completion(&hub->reply);
	hub->pmu = syscon_regmap_lookup_by_compatible("samsung,exynos9610-pmu");
	if (IS_ERR(hub->pmu))
		return dev_err_probe(dev, PTR_ERR(hub->pmu), "PMU unavailable\n");
	hub->sram = devm_platform_ioremap_resource_byname(pdev, "sram");
	if (IS_ERR(hub->sram))
		return PTR_ERR(hub->sram);
	hub->mailbox = devm_platform_ioremap_resource_byname(pdev, "mailbox");
	if (IS_ERR(hub->mailbox))
		return PTR_ERR(hub->mailbox);
	hub->baaw = devm_platform_ioremap_resource_byname(pdev, "baaw");
	if (IS_ERR(hub->baaw))
		return PTR_ERR(hub->baaw);
	hub->qch = devm_platform_ioremap_resource_byname(pdev, "qch");
	if (IS_ERR(hub->qch))
		return PTR_ERR(hub->qch);
	hub->bus_mux = devm_platform_ioremap_resource_byname(pdev, "bus-mux");
	if (IS_ERR(hub->bus_mux))
		return PTR_ERR(hub->bus_mux);
	hub->dll = devm_platform_ioremap_resource_byname(pdev, "dll");
	if (IS_ERR(hub->dll))
		return PTR_ERR(hub->dll);
	hub->sysreg = devm_platform_ioremap_resource_byname(pdev, "sysreg");
	if (IS_ERR(hub->sysreg))
		return PTR_ERR(hub->sysreg);
	hub->cmu = devm_platform_ioremap_resource_byname(pdev, "cmu");
	if (IS_ERR(hub->cmu))
		return PTR_ERR(hub->cmu);
	clk = devm_clk_get_enabled(dev, "i2c");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "sensor bus clock unavailable\n");
	ret = chub_clocks_enable(hub);
	if (ret)
		return ret;
	gpio = devm_gpiod_get(dev, "sensor-enable", GPIOD_OUT_HIGH);
	if (IS_ERR(gpio))
		return dev_err_probe(dev, PTR_ERR(gpio), "sensor supply unavailable\n");
	gpio = devm_gpiod_get_optional(dev, "sensor-3v3-enable", GPIOD_OUT_HIGH);
	if (IS_ERR(gpio))
		return dev_err_probe(dev, PTR_ERR(gpio), "3V3 supply unavailable\n");
	usleep_range(5000, 6000);
	hub->irq = platform_get_irq(pdev, 0);
	if (hub->irq < 0)
		return hub->irq;
	/* Until firmware supplies the map, keep mailbox interrupts masked. */
	writel(0xffff0000, hub->mailbox + INTMR0);
	ret = devm_request_threaded_irq(dev, hub->irq, NULL, chub_irq,
					IRQF_ONESHOT, dev_name(dev), hub);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, chub_stop, hub);
	if (ret)
		return ret;
	ret = chub_boot(hub);
	if (ret)
		return dev_err_probe(dev, ret, "hub startup failed\n");
	ret = chub_command(hub, CMD_GET, MCU, 27, NULL, 0, &mask, sizeof(mask));
	if (ret)
		return ret;
	hub->sensor_mask = le64_to_cpu(mask);
	dev_info(dev, "sensor mask %#llx\n", hub->sensor_mask);
	ret = chub_command(hub, CMD_GET, MCU, 12, NULL, 0, &revision, sizeof(revision));
	if (ret)
		return ret;
	dev_info(dev, "firmware revision %u\n", le32_to_cpu(revision));
	for (i = 0; i < SENSOR_COUNT; i++) {
		if (!(hub->sensor_mask & BIT_ULL(sensor_types[i])))
			continue;
		ret = chub_setup_sensor(hub, sensor_types[i]);
		if (ret)
			return ret;
		ret = chub_register_sensor(hub, i);
		if (ret)
			return ret;
	}
	ret = chub_command(hub, CMD_SET, MCU, SUB_LCD_ON, NULL, 0, NULL, 0);
	if (ret)
		return ret;
	return chub_command(hub, CMD_SET, MCU, 1, NULL, 0, NULL, 0);
}

static int chub_suspend(struct device *dev)
{
	struct chub *hub = dev_get_drvdata(dev);
	struct chub_sensor *sensor;
	int i, ret;

	WRITE_ONCE(hub->suspended, true);
	for (i = 0; i < SENSOR_COUNT; i++) {
		sensor = hub->sensors[i];
		if (!sensor)
			continue;
		cancel_delayed_work_sync(&sensor->idle_work);
		mutex_lock(&sensor->lock);
		ret = chub_sensor_enable(sensor, false);
		mutex_unlock(&sensor->lock);
		if (ret) {
			WRITE_ONCE(hub->suspended, false);
			return ret;
		}
	}
	ret = chub_command(hub, CMD_SET, MCU, 2, NULL, 0, NULL, 0);
	if (ret)
		WRITE_ONCE(hub->suspended, false);
	return ret;
}

static int chub_resume(struct device *dev)
{
	struct chub *hub = dev_get_drvdata(dev);
	int ret = chub_command(hub, CMD_SET, MCU, 1, NULL, 0, NULL, 0);

	if (!ret)
		WRITE_ONCE(hub->suspended, false);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(chub_pm, chub_suspend, chub_resume);

static void chub_shutdown(struct platform_device *pdev)
{
	chub_stop(platform_get_drvdata(pdev));
}

static const struct of_device_id chub_of_match[] = {
	{ .compatible = "samsung,exynos9610-chub" },
	{ }
};
MODULE_DEVICE_TABLE(of, chub_of_match);

static struct platform_driver chub_driver = {
	.probe = chub_probe,
	.shutdown = chub_shutdown,
	.driver = {
		.name = "exynos9610-chub",
		.of_match_table = chub_of_match,
		.pm = pm_sleep_ptr(&chub_pm),
	},
};
module_platform_driver(chub_driver);

MODULE_AUTHOR("arhammahajan (gta4xl-linux)");
MODULE_DESCRIPTION("Exynos9610 CHUB SSP IIO sensors");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(CHUB_BL);
MODULE_FIRMWARE(CHUB_OS);
