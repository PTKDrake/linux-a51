// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5713 USB Type-C port: chargers and accessories
 *
 * A Type-C source says with a resistor on the CC pin whether it supplies the
 * USB default current, 1.5 A or 3 A; an accessory shows a pull-down there and
 * waits for 5 V.  The SM5713 looks for both by itself, as the boot chain set it
 * up; this driver only reads the result.  For an accessory it turns the 5 V on,
 * connects the data pair and makes the USB controller the host.
 *
 * With a charger it speaks USB Power Delivery 2.0, as a sink only: it takes the
 * fixed voltage, 9 V at most, that gives the phone the most power.  Every role
 * swap is refused.  The part checks and acknowledges messages and counts their
 * IDs.  A source that never answers is left at what its resistor says.
 *
 * Register layout and the order of the resets from drivers/usb/typec/sm5713/
 * sm5713_typec.c, .h, sm5713_pd.c and sm5713_policy.c of
 * map220v/kernel_samsung_a51-linux at 9941c7a0f25c:
 * Copyrights (C) 2018 Samsung Electronics, Inc.
 * Copyrights (C) 2018 Silicon Mitus, Inc.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/mux/consumer.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <linux/usb/pd.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>

#define SM5713_TYPEC_INT1		0x01
#define SM5713_TYPEC_INT1_ATTACH	BIT(3)
#define SM5713_TYPEC_INT1_DETACH	BIT(4)
#define SM5713_TYPEC_INT4_RX_DONE	BIT(0)
#define SM5713_TYPEC_INT4_PRL_RST_DONE	BIT(4)
#define SM5713_TYPEC_INT4_HRST_RCVED	BIT(5)
#define SM5713_TYPEC_INT4_HCRST_DONE	BIT(6)
#define SM5713_TYPEC_NUM_INT		5
#define SM5713_TYPEC_INT_MASK1		0x06
#define SM5713_TYPEC_CC_STATUS		0x28
#define SM5713_TYPEC_ATTACH_TYPE	GENMASK(2, 0)
#define SM5713_TYPEC_ATTACH_SOURCE	1
#define SM5713_TYPEC_ATTACH_SINK	2
#define SM5713_TYPEC_ADV_CURR		GENMASK(4, 3)
#define SM5713_TYPEC_ADV_CURR_1A5	1
#define SM5713_TYPEC_ADV_CURR_3A	2
#define SM5713_TYPEC_PD_CNTL1		0x38
#define SM5713_TYPEC_PD_SINK_ON		0x03
#define SM5713_TYPEC_PD_CNTL2		0x39
#define SM5713_TYPEC_PD_CNTL2_ROLES	GENMASK(1, 0)	/* 0: sink, device */
#define SM5713_TYPEC_PD_CNTL4		0x3b
#define SM5713_TYPEC_PD_HRST_HANDLED	BIT(0)
#define SM5713_TYPEC_PD_SEND_HRST	BIT(2)
#define SM5713_TYPEC_PD_PRL_RESET	BIT(3)
#define SM5713_TYPEC_RX_HEADER		0x40
#define SM5713_TYPEC_RX_PAYLOAD		0x42
#define SM5713_TYPEC_RX_SRC		0x5e
#define SM5713_TYPEC_RX_SRC_MASK	GENMASK(3, 0)	/* 0: SOP */
#define SM5713_TYPEC_RX_BUF_ST		0x5f
#define SM5713_TYPEC_RX_BUF_EMPTY	BIT(2)
#define SM5713_TYPEC_TX_HEADER		0x60
#define SM5713_TYPEC_TX_PAYLOAD		0x62
#define SM5713_TYPEC_TX_REQ		0x7e
#define SM5713_TYPEC_TX_SOP		0x01

/* What the phone takes in, from the battery node of the stock device tree */
#define SM5713_PD_MAX_MV		9000
#define SM5713_PD_5V_MA			2400U
#define SM5713_PD_9V_MA			1650U
/* While the voltage changes a sink may only take 2.5 W */
#define SM5713_PD_STANDBY_MA		500

#define SM5713_PD_T_RESET		50
#define SM5713_PD_T_WAIT_CAP		620
/* After a hard reset the source turns its supply off and on again */
#define SM5713_PD_T_RECOVER		2500
#define SM5713_PD_T_RESPONSE		100
#define SM5713_PD_T_TRANSITION		550
#define SM5713_PD_HARD_RESETS		2

/* A person plugs the accessory in: nobody notices half a second */
#define SM5713_TYPEC_POLL_PERIOD	msecs_to_jiffies(500)

enum sm5713_pd_state {
	SM5713_PD_OFF,		/* no source on the port */
	SM5713_PD_RESET,	/* the protocol layer resets, then @next */
	SM5713_PD_WAIT_CAPS,	/* the source has to say what it has */
	SM5713_PD_SOFT_RESET,	/* sent, waiting for the Accept */
	SM5713_PD_REQUESTED,	/* sent, waiting for the Accept */
	SM5713_PD_TRANSITION,	/* accepted, the voltage changes */
	SM5713_PD_READY,
	SM5713_PD_HARD_RESET,	/* being sent */
	SM5713_PD_SILENT,	/* the source does not speak PD */
};

/* What to do once the protocol layer is reset */
enum sm5713_pd_next {
	SM5713_PD_NEXT_WAIT,
	SM5713_PD_NEXT_SOFT_RESET,
	SM5713_PD_NEXT_ACCEPT,
};

/**
 * struct sm5713_typec - state of the port
 * @client:	I2C client
 * @work:	looks for an accessory
 * @vbus:	5 V for the accessory
 * @data:	switch of the data pair, state 1 is the USB controller
 * @role:	role switch of the USB controller, NULL without host support
 * @host:	an accessory is being served
 * @failed:	it could not be served; wait until it is unplugged
 * @psy:	what the source offers, read by the charger driver
 * @lock:	serialises everything about power delivery below.  Never held
 *		while calling the regulator: the charger driver reads @psy under
 *		the lock that the regulator takes
 * @pd_timer:	ends the wait of the current state at @deadline
 * @rx_again:	looks for a second message in the buffer
 * @deadline:	when @pd_timer is due
 * @timed:	the current state has a deadline
 * @state:	where the negotiation is
 * @next:	what follows SM5713_PD_RESET
 * @wait_ms:	how long to wait for the capabilities
 * @rx_id:	ID of the last message received, -1 for none
 * @spoke:	the source sent a message since it was attached
 * @soft_tried:	a soft reset was tried since the last contract
 * @hard_tries:	hard resets sent since the last contract
 * @asked_mv:	voltage requested
 * @asked_ma:	current requested
 * @mv:		voltage of the contract, 0 without one
 * @ma:		current of the contract
 */
struct sm5713_typec {
	struct i2c_client *client;
	struct delayed_work work;
	struct regulator *vbus;
	struct mux_control *data;
	struct usb_role_switch *role;
	bool host;
	bool failed;
	struct power_supply *psy;
	struct mutex lock;
	struct delayed_work pd_timer;
	struct delayed_work rx_again;
	unsigned long deadline;
	bool timed;
	enum sm5713_pd_state state;
	enum sm5713_pd_next next;
	unsigned int wait_ms;
	int rx_id;
	bool spoke;
	bool soft_tried;
	unsigned int hard_tries;
	unsigned int asked_mv;
	unsigned int asked_ma;
	unsigned int mv;
	unsigned int ma;
};

static const u8 sm5713_typec_ints[SM5713_TYPEC_NUM_INT] = {
	[0] = SM5713_TYPEC_INT1_ATTACH | SM5713_TYPEC_INT1_DETACH,
	[3] = SM5713_TYPEC_INT4_RX_DONE | SM5713_TYPEC_INT4_PRL_RST_DONE |
	      SM5713_TYPEC_INT4_HRST_RCVED | SM5713_TYPEC_INT4_HCRST_DONE,
};

static int sm5713_pd_write(struct sm5713_typec *port, u8 reg, u8 val)
{
	int ret = i2c_smbus_write_byte_data(port->client, reg, val);

	if (ret)
		dev_err_ratelimited(&port->client->dev,
				    "failed to write %#04x: %d\n", reg, ret);
	return ret;
}

/* A state without a time stays until something happens */
static void sm5713_pd_set_state(struct sm5713_typec *port,
				enum sm5713_pd_state state, unsigned int ms)
{
	bool was_moving = port->state == SM5713_PD_REQUESTED ||
			  port->state == SM5713_PD_TRANSITION;
	bool moving = state == SM5713_PD_REQUESTED ||
		      state == SM5713_PD_TRANSITION;

	WRITE_ONCE(port->state, state);
	port->timed = ms;
	if (ms) {
		port->deadline = jiffies + msecs_to_jiffies(ms);
		mod_delayed_work(system_highpri_wq, &port->pd_timer,
				 msecs_to_jiffies(ms));
	} else {
		cancel_delayed_work(&port->pd_timer);
	}

	/* The charger follows: less current while the voltage moves */
	if (moving != was_moving)
		power_supply_changed(port->psy);
}

static void sm5713_pd_set_contract(struct sm5713_typec *port, unsigned int mv,
				   unsigned int ma)
{
	if (port->mv == mv && port->ma == ma)
		return;

	WRITE_ONCE(port->ma, ma);
	WRITE_ONCE(port->mv, mv);
	if (mv)
		dev_info(&port->client->dev, "the source gives %u mV, %u mA\n",
			 mv, ma);
	power_supply_changed(port->psy);
}

static void sm5713_pd_send(struct sm5713_typec *port, u8 type, const u32 *obj,
			   unsigned int count)
{
	u8 buf[PD_MAX_PAYLOAD * 4];
	unsigned int i;
	__le16 header;
	int ret = 0;

	/* The part fills in the message ID */
	header = PD_HEADER_LE(type, TYPEC_SINK, TYPEC_DEVICE, PD_REV20, 0,
			      count);
	for (i = 0; i < count; i++)
		put_unaligned_le32(obj[i], buf + 4 * i);

	if (count)
		ret = i2c_smbus_write_i2c_block_data(port->client,
						     SM5713_TYPEC_TX_PAYLOAD,
						     4 * count, buf);
	if (!ret)
		ret = i2c_smbus_write_i2c_block_data(port->client,
						     SM5713_TYPEC_TX_HEADER,
						     sizeof(header),
						     (u8 *)&header);
	if (!ret)
		ret = i2c_smbus_write_byte_data(port->client,
						SM5713_TYPEC_TX_REQ,
						SM5713_TYPEC_TX_SOP);
	if (ret)
		dev_err_ratelimited(&port->client->dev,
				    "failed to send a message: %d\n", ret);
}

static void sm5713_pd_reset(struct sm5713_typec *port, enum sm5713_pd_next next,
			    unsigned int wait_ms)
{
	port->next = next;
	port->wait_ms = wait_ms;
	port->rx_id = -1;
	sm5713_pd_set_state(port, SM5713_PD_RESET, SM5713_PD_T_RESET);
	sm5713_pd_write(port, SM5713_TYPEC_PD_CNTL4, SM5713_TYPEC_PD_PRL_RESET);
}

static void sm5713_pd_reset_done(struct sm5713_typec *port)
{
	sm5713_pd_write(port, SM5713_TYPEC_PD_CNTL1, SM5713_TYPEC_PD_SINK_ON);

	switch (port->next) {
	case SM5713_PD_NEXT_SOFT_RESET:
		sm5713_pd_send(port, PD_CTRL_SOFT_RESET, NULL, 0);
		sm5713_pd_set_state(port, SM5713_PD_SOFT_RESET,
				    SM5713_PD_T_RESPONSE);
		return;
	case SM5713_PD_NEXT_ACCEPT:
		sm5713_pd_send(port, PD_CTRL_ACCEPT, NULL, 0);
		break;
	case SM5713_PD_NEXT_WAIT:
		break;
	}
	sm5713_pd_set_state(port, SM5713_PD_WAIT_CAPS, port->wait_ms);
}

static void sm5713_pd_start(struct sm5713_typec *port)
{
	int val;

	port->spoke = false;
	port->soft_tried = false;
	port->hard_tries = 0;

	val = i2c_smbus_read_byte_data(port->client, SM5713_TYPEC_PD_CNTL2);
	if (val >= 0)
		sm5713_pd_write(port, SM5713_TYPEC_PD_CNTL2,
				val & ~SM5713_TYPEC_PD_CNTL2_ROLES);
	sm5713_pd_reset(port, SM5713_PD_NEXT_WAIT, SM5713_PD_T_WAIT_CAP);
}

static void sm5713_pd_stop(struct sm5713_typec *port)
{
	sm5713_pd_set_state(port, SM5713_PD_OFF, 0);
	sm5713_pd_set_contract(port, 0, 0);
	sm5713_pd_write(port, SM5713_TYPEC_PD_CNTL2, 0);
	sm5713_pd_write(port, SM5713_TYPEC_PD_CNTL4, 0);
	sm5713_pd_write(port, SM5713_TYPEC_PD_CNTL1, 0);
}

/* Start or stop with the source; the interrupt and the poll both call this */
static void sm5713_pd_check_source(struct sm5713_typec *port, int status)
{
	bool source = FIELD_GET(SM5713_TYPEC_ATTACH_TYPE, status) ==
		      SM5713_TYPEC_ATTACH_SOURCE;

	if (source && port->state == SM5713_PD_OFF)
		sm5713_pd_start(port);
	else if (!source && port->state != SM5713_PD_OFF)
		sm5713_pd_stop(port);
}

static void sm5713_pd_send_hard_reset(struct sm5713_typec *port)
{
	dev_warn(&port->client->dev, "power delivery stuck, hard reset\n");
	port->hard_tries++;
	sm5713_pd_set_state(port, SM5713_PD_HARD_RESET, SM5713_PD_T_RESPONSE);
	sm5713_pd_write(port, SM5713_TYPEC_PD_CNTL4, SM5713_TYPEC_PD_SEND_HRST);
}

/* Sent or received: the source goes back to 5 V and starts over */
static void sm5713_pd_hard_reset_done(struct sm5713_typec *port)
{
	sm5713_pd_set_contract(port, 0, 0);
	sm5713_pd_write(port, SM5713_TYPEC_PD_CNTL4,
			SM5713_TYPEC_PD_HRST_HANDLED);
	sm5713_pd_reset(port, SM5713_PD_NEXT_WAIT, SM5713_PD_T_RECOVER);
}

/*
 * No answer in time.  A source that never said a word gets no hard reset: it
 * most likely has no power delivery, and a PC would cut the 5 V.
 */
static void sm5713_pd_recover(struct sm5713_typec *port)
{
	if (!port->soft_tried) {
		port->soft_tried = true;
		sm5713_pd_reset(port, SM5713_PD_NEXT_SOFT_RESET,
				SM5713_PD_T_WAIT_CAP);
	} else if (port->spoke && port->hard_tries < SM5713_PD_HARD_RESETS) {
		sm5713_pd_send_hard_reset(port);
	} else {
		sm5713_pd_set_state(port, SM5713_PD_SILENT, 0);
	}
}

static void sm5713_pd_timer(struct work_struct *work)
{
	struct sm5713_typec *port = container_of(to_delayed_work(work),
						 struct sm5713_typec, pd_timer);

	mutex_lock(&port->lock);
	/* A message may have come while this waited for the lock */
	if (!port->timed || time_before(jiffies, port->deadline))
		goto out;

	switch (port->state) {
	case SM5713_PD_RESET:
		sm5713_pd_reset_done(port);
		break;
	case SM5713_PD_HARD_RESET:
		sm5713_pd_hard_reset_done(port);
		break;
	case SM5713_PD_TRANSITION:
		/* Nobody knows what the voltage is now */
		sm5713_pd_send_hard_reset(port);
		break;
	default:
		sm5713_pd_recover(port);
		break;
	}
out:
	mutex_unlock(&port->lock);
}

static void sm5713_pd_request(struct sm5713_typec *port, const u32 *pdo,
			      unsigned int count)
{
	unsigned int i, mv, ma, best = 0, best_mv = 0, best_ma = 0;
	u32 rdo;

	for (i = 0; i < count; i++) {
		if (pdo_type(pdo[i]) != PDO_TYPE_FIXED)
			continue;
		mv = pdo_fixed_voltage(pdo[i]);
		if (mv > SM5713_PD_MAX_MV)
			continue;
		ma = min(pdo_max_current(pdo[i]),
			 mv > 5000 ? SM5713_PD_9V_MA : SM5713_PD_5V_MA);
		dev_dbg(&port->client->dev, "offer %u: %u mV, %u mA\n", i + 1,
			mv, ma);
		if (mv * ma > best_mv * best_ma) {
			best = i + 1;
			best_mv = mv;
			best_ma = ma;
		}
	}

	/* The first object is always 5 V; anything else is a broken message */
	if (!best) {
		sm5713_pd_recover(port);
		return;
	}

	port->asked_mv = best_mv;
	port->asked_ma = best_ma;
	rdo = RDO_FIXED(best, best_ma, best_ma, RDO_USB_COMM | RDO_NO_SUSPEND);
	sm5713_pd_send(port, PD_DATA_REQUEST, &rdo, 1);
	sm5713_pd_set_state(port, SM5713_PD_REQUESTED, SM5713_PD_T_RESPONSE);
}

static void sm5713_pd_control(struct sm5713_typec *port, u8 type)
{
	static const u32 sink_caps[] = {
		PDO_FIXED(5000, SM5713_PD_5V_MA,
			  PDO_FIXED_USB_COMM | PDO_FIXED_HIGHER_CAP),
		PDO_FIXED(9000, SM5713_PD_9V_MA, 0),
	};

	switch (type) {
	case PD_CTRL_ACCEPT:
		if (port->state == SM5713_PD_REQUESTED)
			sm5713_pd_set_state(port, SM5713_PD_TRANSITION,
					    SM5713_PD_T_TRANSITION);
		else if (port->state == SM5713_PD_SOFT_RESET)
			sm5713_pd_set_state(port, SM5713_PD_WAIT_CAPS,
					    SM5713_PD_T_WAIT_CAP);
		break;
	case PD_CTRL_REJECT:
	case PD_CTRL_WAIT:
		/* The old contract, or the 5 V without one, goes on */
		if (port->state == SM5713_PD_REQUESTED)
			sm5713_pd_set_state(port, SM5713_PD_READY, 0);
		break;
	case PD_CTRL_PS_RDY:
		if (port->state != SM5713_PD_TRANSITION)
			break;
		port->soft_tried = false;
		port->hard_tries = 0;
		sm5713_pd_set_contract(port, port->asked_mv, port->asked_ma);
		sm5713_pd_set_state(port, SM5713_PD_READY, 0);
		break;
	case PD_CTRL_SOFT_RESET:
		sm5713_pd_reset(port, SM5713_PD_NEXT_ACCEPT,
				SM5713_PD_T_WAIT_CAP);
		/* Until the next message this one is still in the buffer */
		port->rx_id = 0;
		break;
	case PD_CTRL_GET_SINK_CAP:
		sm5713_pd_send(port, PD_DATA_SINK_CAP, sink_caps,
			       ARRAY_SIZE(sink_caps));
		break;
	case PD_CTRL_GET_SOURCE_CAP:
	case PD_CTRL_DR_SWAP:
	case PD_CTRL_PR_SWAP:
	case PD_CTRL_VCONN_SWAP:
		sm5713_pd_send(port, PD_CTRL_REJECT, NULL, 0);
		break;
	}
}

static void sm5713_pd_receive(struct sm5713_typec *port, bool again)
{
	u8 buf[PD_MAX_PAYLOAD * 4];
	u32 obj[PD_MAX_PAYLOAD];
	unsigned int i, count, id, type;
	int src, ret;
	u16 header;

	if (port->state == SM5713_PD_OFF)
		return;

	ret = i2c_smbus_read_i2c_block_data(port->client, SM5713_TYPEC_RX_HEADER,
					    2, buf);
	if (ret != 2)
		return;
	header = get_unaligned_le16(buf);
	count = pd_header_cnt(header);
	type = pd_header_type(header);
	id = pd_header_msgid(header);

	if (count) {
		ret = i2c_smbus_read_i2c_block_data(port->client,
						    SM5713_TYPEC_RX_PAYLOAD,
						    4 * count, buf);
		if (ret != 4 * count)
			return;
		for (i = 0; i < count; i++)
			obj[i] = get_unaligned_le32(buf + 4 * i);
	}

	src = i2c_smbus_read_byte_data(port->client, SM5713_TYPEC_RX_SRC);
	if (!header || src < 0 || FIELD_GET(SM5713_TYPEC_RX_SRC_MASK, src))
		return;

	/* Sent again; a soft reset starts the numbers from 0 */
	if (id == port->rx_id &&
	    (again || count || type != PD_CTRL_SOFT_RESET))
		return;
	port->rx_id = id;
	port->spoke = true;
	dev_dbg(&port->client->dev, "message %#06x in state %d\n", header,
		port->state);

	/* Vendor messages may go without an answer; nothing else applies */
	if (header & PD_HEADER_EXT_HDR)
		return;
	if (!count)
		sm5713_pd_control(port, type);
	else if (type == PD_DATA_SOURCE_CAP)
		sm5713_pd_request(port, obj, count);
}

static void sm5713_pd_rx_again(struct work_struct *work)
{
	struct sm5713_typec *port = container_of(to_delayed_work(work),
						 struct sm5713_typec, rx_again);
	int status;

	mutex_lock(&port->lock);
	status = i2c_smbus_read_byte_data(port->client, SM5713_TYPEC_RX_BUF_ST);
	if (status >= 0 && !(status & SM5713_TYPEC_RX_BUF_EMPTY))
		sm5713_pd_receive(port, true);
	mutex_unlock(&port->lock);
}

static irqreturn_t sm5713_pd_irq(int irq, void *data)
{
	struct sm5713_typec *port = data;
	u8 ints[SM5713_TYPEC_NUM_INT];
	int status, ret, i;

	mutex_lock(&port->lock);

	/* Reading clears them */
	ret = i2c_smbus_read_i2c_block_data(port->client, SM5713_TYPEC_INT1,
					    sizeof(ints), ints);
	if (ret != sizeof(ints)) {
		/* The line stays low: do not spin on a bus that fails */
		msleep(20);
		goto out;
	}
	for (i = 0; i < sizeof(ints); i++)
		ints[i] &= sm5713_typec_ints[i];

	if (ints[0]) {
		if (ints[0] & SM5713_TYPEC_INT1_DETACH &&
		    port->state != SM5713_PD_OFF)
			sm5713_pd_stop(port);
		status = i2c_smbus_read_byte_data(port->client,
						  SM5713_TYPEC_CC_STATUS);
		if (status >= 0)
			sm5713_pd_check_source(port, status);
	}

	if (ints[3] & SM5713_TYPEC_INT4_HRST_RCVED &&
	    port->state != SM5713_PD_OFF) {
		dev_info(&port->client->dev, "hard reset by the source\n");
		sm5713_pd_hard_reset_done(port);
		goto out;
	}
	if (ints[3] & SM5713_TYPEC_INT4_HCRST_DONE &&
	    port->state == SM5713_PD_HARD_RESET)
		sm5713_pd_hard_reset_done(port);
	else if (ints[3] & SM5713_TYPEC_INT4_PRL_RST_DONE &&
		 port->state == SM5713_PD_RESET)
		sm5713_pd_reset_done(port);

	if (ints[3] & SM5713_TYPEC_INT4_RX_DONE) {
		sm5713_pd_receive(port, false);
		mod_delayed_work(system_highpri_wq, &port->rx_again,
				 msecs_to_jiffies(10));
	}
out:
	mutex_unlock(&port->lock);
	return IRQ_HANDLED;
}

static void sm5713_pd_remove(void *data)
{
	struct sm5713_typec *port = data;
	u8 masks[SM5713_TYPEC_NUM_INT];

	memset(masks, 0xff, sizeof(masks));
	i2c_smbus_write_i2c_block_data(port->client, SM5713_TYPEC_INT_MASK1,
				       sizeof(masks), masks);
	disable_irq(port->client->irq);
	mutex_lock(&port->lock);
	/* Nobody watches the voltage any more: back to 5 V */
	if (port->mv > 5000) {
		sm5713_pd_send_hard_reset(port);
		msleep(20);
	}
	if (port->state != SM5713_PD_OFF)
		sm5713_pd_stop(port);
	mutex_unlock(&port->lock);
	cancel_delayed_work_sync(&port->rx_again);
	cancel_delayed_work_sync(&port->pd_timer);
}

static int sm5713_pd_probe(struct sm5713_typec *port)
{
	struct i2c_client *client = port->client;
	u8 regs[SM5713_TYPEC_NUM_INT];
	int ret, i;

	/* Without the interrupt the answers would come too late */
	if (!client->irq)
		return 0;

	for (i = 0; i < sizeof(regs); i++)
		regs[i] = ~sm5713_typec_ints[i];
	ret = i2c_smbus_write_i2c_block_data(client, SM5713_TYPEC_INT_MASK1,
					     sizeof(regs), regs);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "failed to set the interrupts up\n");
	/* Clear what the boot chain left */
	i2c_smbus_read_i2c_block_data(client, SM5713_TYPEC_INT1, sizeof(regs),
				      regs);

	ret = devm_request_threaded_irq(&client->dev, client->irq, NULL,
					sm5713_pd_irq, IRQF_ONESHOT,
					"sm5713-typec", port);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "failed to request the interrupt\n");

	ret = devm_add_action_or_reset(&client->dev, sm5713_pd_remove, port);
	if (ret)
		return ret;

	mutex_lock(&port->lock);
	ret = i2c_smbus_read_byte_data(client, SM5713_TYPEC_CC_STATUS);
	if (ret >= 0)
		sm5713_pd_check_source(port, ret);
	mutex_unlock(&port->lock);

	return 0;
}

static int sm5713_typec_host_on(struct sm5713_typec *port)
{
	int ret;

	ret = mux_control_select(port->data, 1);
	if (ret)
		return ret;

	ret = regulator_enable(port->vbus);
	if (ret)
		goto err_data;

	ret = usb_role_switch_set_role(port->role, USB_ROLE_HOST);
	if (ret)
		goto err_vbus;

	port->host = true;
	return 0;

err_vbus:
	regulator_disable(port->vbus);
err_data:
	mux_control_deselect(port->data);
	return ret;
}

static void sm5713_typec_host_off(struct sm5713_typec *port)
{
	int ret;

	ret = usb_role_switch_set_role(port->role, USB_ROLE_DEVICE);
	if (ret)
		dev_err(&port->client->dev,
			"failed to leave the host role: %d\n", ret);

	regulator_disable(port->vbus);
	mux_control_deselect(port->data);
	port->host = false;
}

static void sm5713_typec_work(struct work_struct *work)
{
	struct sm5713_typec *port = container_of(to_delayed_work(work),
						 struct sm5713_typec, work);
	struct device *dev = &port->client->dev;
	bool accessory;
	int status, ret;

	status = i2c_smbus_read_byte_data(port->client, SM5713_TYPEC_CC_STATUS);
	if (status < 0)
		goto again;

	/* In case an interrupt got lost */
	if (port->client->irq) {
		mutex_lock(&port->lock);
		sm5713_pd_check_source(port, status);
		mutex_unlock(&port->lock);
	}

	accessory = FIELD_GET(SM5713_TYPEC_ATTACH_TYPE, status) ==
		    SM5713_TYPEC_ATTACH_SINK;

	if (!accessory)
		port->failed = false;

	if (accessory && !port->host && !port->failed) {
		ret = sm5713_typec_host_on(port);
		port->failed = ret;
		if (ret)
			dev_err(dev, "failed to serve the accessory: %d\n", ret);
		else
			dev_info(dev, "accessory attached, USB host\n");
	} else if (!accessory && port->host) {
		sm5713_typec_host_off(port);
		dev_info(dev, "accessory gone, USB device\n");
	}

again:
	schedule_delayed_work(&port->work, SM5713_TYPEC_POLL_PERIOD);
}

static void sm5713_typec_stop(void *data)
{
	struct sm5713_typec *port = data;

	cancel_delayed_work_sync(&port->work);
	if (port->host)
		sm5713_typec_host_off(port);
	usb_role_switch_put(port->role);
}

static int sm5713_typec_start(struct sm5713_typec *port)
{
	struct device *dev = &port->client->dev;
	int ret;

	/* Boards that only charge through the port do not name a switch */
	if (!device_property_present(dev, "usb-role-switch"))
		return 0;

	port->data = devm_mux_control_get(dev, NULL);
	if (IS_ERR(port->data))
		return dev_err_probe(dev, PTR_ERR(port->data),
				     "failed to get the data switch\n");

	port->vbus = devm_regulator_get(dev, "vbus");
	if (IS_ERR(port->vbus))
		return dev_err_probe(dev, PTR_ERR(port->vbus),
				     "failed to get the 5 V supply\n");

	port->role = usb_role_switch_get(dev);
	if (IS_ERR_OR_NULL(port->role)) {
		ret = port->role ? PTR_ERR(port->role) : -ENODEV;
		port->role = NULL;
		return dev_err_probe(dev, ret, "failed to get the role switch\n");
	}

	ret = devm_add_action_or_reset(dev, sm5713_typec_stop, port);
	if (ret)
		return ret;

	schedule_delayed_work(&port->work, 0);
	return 0;
}

static int sm5713_typec_get_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct sm5713_typec *port = power_supply_get_drvdata(psy);
	enum sm5713_pd_state state = READ_ONCE(port->state);
	unsigned int mv = READ_ONCE(port->mv);
	bool attached, moving;
	int status;

	status = i2c_smbus_read_byte_data(port->client, SM5713_TYPEC_CC_STATUS);
	if (status < 0)
		return status;

	moving = state == SM5713_PD_REQUESTED || state == SM5713_PD_TRANSITION;

	attached = FIELD_GET(SM5713_TYPEC_ATTACH_TYPE, status) ==
		   SM5713_TYPEC_ATTACH_SOURCE;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = attached;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		/* 0: the USB default, which the cable detection knows better */
		val->intval = 0;
		if (!attached)
			return 0;
		if (moving) {
			val->intval = SM5713_PD_STANDBY_MA * 1000;
			return 0;
		}
		if (mv) {
			val->intval = READ_ONCE(port->ma) * 1000;
			return 0;
		}
		switch (FIELD_GET(SM5713_TYPEC_ADV_CURR, status)) {
		case SM5713_TYPEC_ADV_CURR_1A5:
			val->intval = 1500000;
			break;
		case SM5713_TYPEC_ADV_CURR_3A:
			val->intval = 3000000;
			break;
		}
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = attached ? (mv ?: 5000) * 1000 : 0;
		return 0;
	case POWER_SUPPLY_PROP_USB_TYPE:
		if (!attached)
			val->intval = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		else if (mv || moving)
			val->intval = POWER_SUPPLY_USB_TYPE_PD;
		else
			val->intval = POWER_SUPPLY_USB_TYPE_C;
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property sm5713_typec_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static const struct power_supply_desc sm5713_typec_desc = {
	.name		= "sm5713-typec",
	.type		= POWER_SUPPLY_TYPE_USB,
	.usb_types	= BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
			  BIT(POWER_SUPPLY_USB_TYPE_C) |
			  BIT(POWER_SUPPLY_USB_TYPE_PD),
	.properties	= sm5713_typec_props,
	.num_properties	= ARRAY_SIZE(sm5713_typec_props),
	.get_property	= sm5713_typec_get_property,
};

static int sm5713_typec_probe(struct i2c_client *client)
{
	struct power_supply_config cfg = {
		.fwnode = dev_fwnode(&client->dev),
	};
	struct sm5713_typec *port;
	int ret;

	ret = i2c_smbus_read_byte_data(client, SM5713_TYPEC_CC_STATUS);
	if (ret < 0)
		return dev_err_probe(&client->dev, ret,
				     "failed to read the CC status\n");

	port = devm_kzalloc(&client->dev, sizeof(*port), GFP_KERNEL);
	if (!port)
		return -ENOMEM;

	port->client = client;
	mutex_init(&port->lock);
	port->rx_id = -1;
	INIT_DELAYED_WORK(&port->work, sm5713_typec_work);
	INIT_DELAYED_WORK(&port->pd_timer, sm5713_pd_timer);
	INIT_DELAYED_WORK(&port->rx_again, sm5713_pd_rx_again);
	i2c_set_clientdata(client, port);
	cfg.drv_data = port;

	port->psy = devm_power_supply_register(&client->dev, &sm5713_typec_desc,
					       &cfg);
	if (IS_ERR(port->psy))
		return dev_err_probe(&client->dev, PTR_ERR(port->psy),
				     "failed to register the power supply\n");

	ret = sm5713_pd_probe(port);
	if (ret)
		return ret;

	return sm5713_typec_start(port);
}

/* The I2C bus is gone while suspended.  An accessory keeps its 5 V. */
static int sm5713_typec_suspend(struct device *dev)
{
	struct sm5713_typec *port = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&port->work);
	if (port->client->irq) {
		disable_irq(port->client->irq);
		cancel_delayed_work_sync(&port->rx_again);
		cancel_delayed_work_sync(&port->pd_timer);
	}
	return 0;
}

static int sm5713_typec_resume(struct device *dev)
{
	struct sm5713_typec *port = dev_get_drvdata(dev);

	if (port->client->irq) {
		/* Whatever was being said is long over */
		mutex_lock(&port->lock);
		if (port->timed)
			sm5713_pd_start(port);
		mutex_unlock(&port->lock);
		enable_irq(port->client->irq);
	}
	if (port->role)
		schedule_delayed_work(&port->work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sm5713_typec_pm_ops, sm5713_typec_suspend,
				sm5713_typec_resume);

static const struct of_device_id sm5713_typec_of_match[] = {
	{ .compatible = "samsung,sm5713-typec" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5713_typec_of_match);

static const struct i2c_device_id sm5713_typec_i2c_id[] = {
	{ "sm5713-typec" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sm5713_typec_i2c_id);

static struct i2c_driver sm5713_typec_driver = {
	.driver = {
		.name = "sm5713-typec",
		.of_match_table = sm5713_typec_of_match,
		.pm = pm_sleep_ptr(&sm5713_typec_pm_ops),
	},
	.probe = sm5713_typec_probe,
	.id_table = sm5713_typec_i2c_id,
};
module_i2c_driver(sm5713_typec_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5713 USB Type-C port");
MODULE_LICENSE("GPL");
