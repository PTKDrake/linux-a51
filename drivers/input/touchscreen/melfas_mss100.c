// SPDX-License-Identifier: GPL-2.0-only
/*
 * Melfas MSS100 touchscreen controller (Samsung Galaxy A51)
 *
 * The MSS100 speaks Melfas' MIP protocol over a bare I2C byte stream: a read
 * is "send [page, offset] then receive N bytes", with no register addressing
 * at all, so i2c_master_send()/i2c_master_recv() are used instead of the SMBus
 * helpers.  Layout and offsets come from the vendor driver,
 * DOWNSTREAM_READONLY/drivers/input/touchscreen/melfas/mss100/
 * (melfas_mss100.c, melfas_mss100_reg.h).
 *
 * It powers the panel rail, waits for the controller, reads its
 * identification, enables interrupt-triggered events and reports them through
 * the input subsystem.  Boards without the attention interrupt described in
 * DT fall back to polling.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>

/* MIP pages and INFO offsets (MIP_R0_*, MIP_R1_INFO_* in the vendor header) */
#define MSS100_R0_INFO			0x01
#define MSS100_INFO_PRODUCT_NAME	0x00
#define MSS100_INFO_VERSION_BOOT	0x20
#define MSS100_INFO_VERSION_CORE	0x22

#define MSS100_R0_EVENT			0x02
#define MSS100_EVENT_PACKET_INFO	0x10
#define MSS100_EVENT_PACKET_DATA	0x11

#define MSS100_R0_CTRL			0x06
#define MSS100_CTRL_EVENT_TRIGGER	0x11
#define MSS100_TRIGGER_INTR		1

#define MSS100_EVENT_FORMAT_16BYTE	0x01
#define MSS100_EVENT_SIZE		16
#define MSS100_MAX_FINGERS		10
#define MSS100_ABS_MAX			4095
#define MSS100_PANEL_X			1080
#define MSS100_PANEL_Y			2400

/*
 * Some panels report a touch that is not there on the edge, pressing several
 * times a second or resting for minutes, and so does the hand that holds the
 * phone. To the desktop this is one finger more, and no swipe works. A contact
 * that starts within EDGE of a side is kept back until it has moved EDGE_LEAVE
 * inwards, as a swipe does, and then starts where it did start.
 */
#define MSS100_EDGE			20
#define MSS100_EDGE_LEAVE		12

/* packet[0]: bits 7:6 state, bits 5:2 finger id (1-based), bits 1:0 event id */
#define MSS100_STATE_RELEASE		3

#define MSS100_PRODUCT_NAME_LEN		16
#define MSS100_I2C_RETRY		3

/**
 * struct mss100 - controller state
 * @dev:	device pointer
 * @client:	I2C client
 * @vdd:	panel supply
 */
struct mss100 {
	struct device *dev;
	struct i2c_client *client;
	struct regulator *vdd;
	struct input_dev *input;
	bool slots[MSS100_MAX_FINGERS];
	bool held[MSS100_MAX_FINGERS];
	u16 start_x[MSS100_MAX_FINGERS];
	u16 start_y[MSS100_MAX_FINGERS];
	struct delayed_work poll;
	bool suspended;
};

/**
 * mss100_read() - MIP read: send a page/offset pair, then receive
 * @ts: controller state
 * @page: MIP page (MSS100_R0_*)
 * @offset: offset within the page
 * @buf: receive buffer
 * @len: number of bytes to read
 *
 * Returns 0 on success or a negative error code.
 */
static int mss100_read(struct mss100 *ts, u8 page, u8 offset, u8 *buf, size_t len)
{
	u8 cmd[2] = { page, offset };
	struct i2c_msg msgs[2] = {
		{ .addr = ts->client->addr, .flags = 0, .buf = cmd, .len = sizeof(cmd) },
		{ .addr = ts->client->addr, .flags = I2C_M_RD, .buf = buf, .len = len },
	};
	int ret, i;

	for (i = 0; i < MSS100_I2C_RETRY; i++) {
		ret = i2c_transfer(ts->client->adapter, msgs, ARRAY_SIZE(msgs));
		if (ret == ARRAY_SIZE(msgs))
			return 0;
		dev_warn(ts->dev, "read %#x/%#x failed: %d\n", page, offset,
			 ret);
		usleep_range(1000, 2000);
	}

	return ret < 0 ? ret : -EIO;
}

/**
 * mss100_write() - MIP write: send [page, offset, data...] in one transfer
 * @ts: controller state
 * @page: MIP page (MSS100_R0_*)
 * @offset: offset within the page
 * @buf: bytes to write
 * @len: number of bytes to write
 *
 * Returns 0 on success or a negative error code.
 */
static int mss100_write(struct mss100 *ts, u8 page, u8 offset, const u8 *buf,
			size_t len)
{
	u8 cmd[2 + 1];
	int ret, i;

	if (len > sizeof(cmd) - 2)
		return -EINVAL;

	cmd[0] = page;
	cmd[1] = offset;
	memcpy(&cmd[2], buf, len);

	for (i = 0; i < MSS100_I2C_RETRY; i++) {
		ret = i2c_master_send(ts->client, cmd, 2 + len);
		if (ret == 2 + len)
			return 0;
		dev_warn(ts->dev, "write %#x/%#x failed: %d\n", page, offset,
			 ret);
		usleep_range(1000, 2000);
	}

	return ret < 0 ? ret : -EIO;
}

/**
 * mss100_irq() - threaded interrupt: read one event packet and report it
 * @irq: interrupt number
 * @dev_id: controller state
 *
 * The packet is a single info byte followed by event_size * fingers bytes of
 * events; the info byte's low 7 bits count events when bit 7 is clear, and
 * bit 7 marks an alert rather than touch data.
 */
static void mss100_poll(struct work_struct *work);

static unsigned int mss100_from_side(unsigned int x)
{
	x = min(x, MSS100_PANEL_X - 1U);
	return min(x, MSS100_PANEL_X - 1U - x);
}

/*
 * True while a contact that started on the edge has not left it. The first
 * report after that is moved back to where the contact started.
 */
static bool mss100_on_edge(struct mss100 *ts, unsigned int id,
			   unsigned int *x, unsigned int *y)
{
	if (ts->slots[id])
		return false;

	if (!ts->held[id]) {
		if (mss100_from_side(*x) >= MSS100_EDGE)
			return false;
		ts->held[id] = true;
		ts->start_x[id] = *x;
		ts->start_y[id] = *y;
		return true;
	}

	if (mss100_from_side(*x) <
	    mss100_from_side(ts->start_x[id]) + MSS100_EDGE_LEAVE)
		return true;

	ts->held[id] = false;
	*x = ts->start_x[id];
	*y = ts->start_y[id];
	return false;
}

static irqreturn_t mss100_irq(int irq, void *dev_id)
{
	struct mss100 *ts = dev_id;

	mss100_poll(&ts->poll.work);
	return IRQ_HANDLED;
}

static void mss100_poll(struct work_struct *work)
{
	struct mss100 *ts = container_of(work, struct mss100, poll.work);
	u8 info, packet[MSS100_EVENT_SIZE * MSS100_MAX_FINGERS];
	unsigned int count, i;

	if (mss100_read(ts, MSS100_R0_EVENT, MSS100_EVENT_PACKET_INFO, &info, 1))
		return;

	if (info & 0x80) {
		count = info & 0x7f;
		if (count && count <= sizeof(packet)) {
			if (mss100_read(ts, MSS100_R0_EVENT,
					MSS100_EVENT_PACKET_DATA, packet,
					count))
				return;
			dev_dbg(ts->dev, "alert type %#x data %#x\n",
				packet[0], packet[1]);
		}
		return;
	}

	count = info & 0x7f;
	if (!count || count > MSS100_MAX_FINGERS)
		return;

	if (mss100_read(ts, MSS100_R0_EVENT, MSS100_EVENT_PACKET_DATA, packet,
			count * MSS100_EVENT_SIZE))
		return;

	for (i = 0; i < count; i++) {
		const u8 *ev = &packet[i * MSS100_EVENT_SIZE];
		unsigned int id = ((ev[0] >> 2) & 0x0f) - 1;
		unsigned int state = ev[0] >> 6;
		unsigned int x = (ev[1] << 4) | ((ev[3] >> 4) & 0x0f);
		unsigned int y = (ev[2] << 4) | (ev[3] & 0x0f);
		unsigned int px = x * MSS100_PANEL_X / MSS100_ABS_MAX;
		unsigned int py = y * MSS100_PANEL_Y / MSS100_ABS_MAX;

		if (id >= MSS100_MAX_FINGERS)
			continue;

		input_mt_slot(ts->input, id);

		if (state == MSS100_STATE_RELEASE) {
			input_mt_report_slot_state(ts->input, MT_TOOL_FINGER,
						   false);
			ts->slots[id] = false;
			ts->held[id] = false;
			continue;
		}

		if (mss100_on_edge(ts, id, &px, &py))
			continue;

		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		input_report_abs(ts->input, ABS_MT_POSITION_X,
				 px);
		input_report_abs(ts->input, ABS_MT_POSITION_Y,
				 py);
		input_report_abs(ts->input, ABS_MT_PRESSURE, ev[6] & 0x3f);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, ev[4]);
		input_report_abs(ts->input, ABS_MT_TOUCH_MINOR, ev[5]);
		ts->slots[id] = true;
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

/*
 * The attention line is wired through the gpa0 wakeup EINT on this board.
 * Keep the delayed-work path as a fallback for DTBs that do not describe
 * the interrupt; it is not scheduled when the IRQ is available.
 */
static void mss100_poll_work(struct work_struct *work)
{
	struct mss100 *ts = container_of(to_delayed_work(work),
					 struct mss100, poll);

	/* The I2C bus is suspended; resuming schedules this again. */
	if (ts->suspended)
		return;

	mss100_poll(&ts->poll.work);
	schedule_delayed_work(&ts->poll, msecs_to_jiffies(10));
}

/*
 * System sleep: stop talking to the controller before its I2C bus goes away.
 * Without this the poll work (or the attention interrupt) reaches the adapter
 * after it has been suspended, which trips "Transfer while suspended" in the
 * I2C core on every suspend and, on a real bus, can hang the resume.
 */
static int mss100_suspend(struct device *dev)
{
	struct mss100 *ts = dev_get_drvdata(dev);

	ts->suspended = true;

	if (ts->client->irq > 0)
		disable_irq(ts->client->irq);

	cancel_delayed_work_sync(&ts->poll);
	return 0;
}

static int mss100_resume(struct device *dev)
{
	struct mss100 *ts = dev_get_drvdata(dev);

	ts->suspended = false;

	if (ts->client->irq > 0)
		enable_irq(ts->client->irq);
	else
		schedule_delayed_work(&ts->poll, msecs_to_jiffies(10));

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mss100_pm_ops, mss100_suspend, mss100_resume);

static int mss100_probe(struct i2c_client *client)
{
	struct mss100 *ts;
	u8 name[MSS100_PRODUCT_NAME_LEN + 1] = { 0 };
	u8 boot[4] = { 0 }, core[4] = { 0 };
	int ret;

	ts = devm_kzalloc(&client->dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->dev = &client->dev;
	ts->client = client;
	i2c_set_clientdata(client, ts);

	/* Initialised even in interrupt mode: suspend cancels it either way. */
	INIT_DELAYED_WORK(&ts->poll, mss100_poll_work);

	ts->vdd = devm_regulator_get(&client->dev, "vdd");
	if (IS_ERR(ts->vdd))
		return dev_err_probe(&client->dev, PTR_ERR(ts->vdd),
				     "Failed to get panel supply\n");

	ret = regulator_enable(ts->vdd);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "Failed to enable panel supply\n");

	/*
	 * The rail is boot-on, so enabling it again does not reset the
	 * controller.  Cycle it explicitly: otherwise a controller left in
	 * register-trigger mode by the boot chain never raises attention.
	 */
	if (regulator_is_enabled(ts->vdd)) {
		regulator_disable(ts->vdd);
		usleep_range(10000, 11000);
	}

	ret = regulator_enable(ts->vdd);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "Failed to enable panel supply\n");

	/* The controller needs time after power-on before it answers. */
	msleep(100);

	ret = mss100_read(ts, MSS100_R0_INFO, MSS100_INFO_PRODUCT_NAME, name,
			  MSS100_PRODUCT_NAME_LEN);
	if (ret) {
		dev_err(&client->dev, "Controller did not answer: %d\n", ret);
		goto err_disable;
	}

	dev_info(&client->dev, "MSS100 product name: %s\n", name);

	if (!mss100_read(ts, MSS100_R0_INFO, MSS100_INFO_VERSION_BOOT, boot,
			 sizeof(boot)))
		dev_info(&client->dev, "boot version: %*ph\n",
			 (int)sizeof(boot), boot);

	if (!mss100_read(ts, MSS100_R0_INFO, MSS100_INFO_VERSION_CORE, core,
			 sizeof(core)))
		dev_info(&client->dev, "core version: %*ph\n",
			 (int)sizeof(core), core);

	ts->input = devm_input_allocate_device(&client->dev);
	if (!ts->input)
		goto err_disable;

	ts->input->name = "mss100";
	ts->input->id.bustype = BUS_I2C;
	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0,
			     MSS100_PANEL_X - 1, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0,
			     MSS100_PANEL_Y - 1, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_PRESSURE, 0, 0x3f, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 0xff, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MINOR, 0, 0xff, 0, 0);
	input_mt_init_slots(ts->input, MSS100_MAX_FINGERS,
			    INPUT_MT_DIRECT);

	ret = input_register_device(ts->input);
	if (ret)
		goto err_disable;

	/*
	 * Use the attention interrupt when DT describes it, and tell the
	 * controller to assert it.  Fall back to polling if either setup step
	 * is unavailable.
	 */
	if (client->irq > 0) {
		u8 trigger = MSS100_TRIGGER_INTR;

		ret = devm_request_threaded_irq(&client->dev, client->irq, NULL,
						mss100_irq, IRQF_ONESHOT,
						"mss100", ts);
		if (ret) {
			dev_warn(&client->dev, "Failed to request IRQ %d: %d\n",
				 client->irq, ret);
		} else {
			/* Drain an alert or touch packet left by the boot chain. */
			mss100_poll(&ts->poll.work);

			ret = mss100_write(ts, MSS100_R0_CTRL,
					   MSS100_CTRL_EVENT_TRIGGER, &trigger,
					   sizeof(trigger));
			if (ret) {
				dev_warn(&client->dev,
					 "Failed to enable interrupt trigger: %d\n",
					 ret);
				devm_free_irq(&client->dev, client->irq, ts);
			} else {
				dev_info(&client->dev,
					 "Touch reporting enabled (IRQ %d)\n",
					 client->irq);
				return 0;
			}
		}
	}

	schedule_delayed_work(&ts->poll, msecs_to_jiffies(10));
	dev_info(&client->dev, "Touch reporting enabled (polled)\n");

	return 0;

err_disable:
	regulator_disable(ts->vdd);
	return ret;
}

static const struct of_device_id mss100_of_match[] = {
	{ .compatible = "melfas,mss100" },
	{ }
};
MODULE_DEVICE_TABLE(of, mss100_of_match);

static const struct i2c_device_id mss100_i2c_id[] = {
	{ "mss100" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, mss100_i2c_id);

static struct i2c_driver mss100_driver = {
	.driver = {
		.name = "mss100",
		.of_match_table = mss100_of_match,
		.pm = pm_ptr(&mss100_pm_ops),
	},
	.probe = mss100_probe,
	.id_table = mss100_i2c_id,
};
module_i2c_driver(mss100_driver);

MODULE_DESCRIPTION("Melfas MSS100 touchscreen controller");
MODULE_LICENSE("GPL");
