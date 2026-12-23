// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos9610 GNSS receiver ("KEPLER"): power, reset and the shared memory link.
 *
 * Based on drivers/gnss_if/{gnss_main,gnss_io_device,gnss_keplerctl_device,
 * gnss_link_device_shmem,pmu-gnss}.c, drivers/misc/mcu_ipc/mcu_ipc.c and
 * cal-if/exynos9610/pmucal_gnss_exynos9610.h from
 * github.com/map220v/kernel_samsung_a51-linux at 9941c7a0f25c.
 * Copyright (C) 2010, 2014 Samsung Electronics.
 *
 * The receiver runs firmware of its own, and what it says over the link is
 * known only to Samsung's daemon, which brings the firmware along. So this
 * keeps the user space interface of the vendor kernel, /dev/gnss_ipc: a few
 * ioctls to start the receiver, then one frame per read() and write().
 *
 * Changed from the original: one driver instead of four layers, frames go
 * straight into the ring, a fault interrupt stays off until the next start,
 * and the receiver is put into reset when the last user closes the device.
 */
#include <linux/arm-smccc.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/regmap.h>
#include <linux/skbuff.h>
#include <linux/uaccess.h>

/* Shared memory: the firmware from 0, a fault dump, two rings, registers */
#define SHMEM_SIZE		SZ_8M
#define FAULT_OFFSET		0x200000
#define FAULT_SIZE		0x180000
#define RX_OFFSET		0x380000
#define RX_SIZE			0x40000
#define TX_OFFSET		0x3c0000
#define TX_SIZE			0x3ff80
#define IPC_SIZE		0x80000
#define REG_OFFSET		(TX_OFFSET + TX_SIZE)

enum { REG_TX_TAIL, REG_TX_HEAD, REG_RX_TAIL, REG_RX_HEAD, REG_TX_MSG, REG_RX_MSG };

#define TX_MSG_DATA		0x82

/* Mailbox. Interrupts to us are in the high half of the "0" registers. */
#define MCUCTLR			0x00
#define INTCR0			0x0c
#define INTSR0			0x14
#define INTGR1			0x1c
#define INTCR1			0x20
#define ISSR(n)			(0x80 + 4 * (n))

#define TO_GNSS_BCMD		BIT(0)
#define TO_GNSS_FAULT_INFO	BIT(1)
#define TO_GNSS_IPC_MSG		BIT(2)
#define TO_GNSS_WAKE_ACK	BIT(3)

#define FROM_GNSS_BCMD		BIT(16)
#define FROM_GNSS_FAULT_INFO	BIT(17)
#define FROM_GNSS_IPC_MSG	BIT(18)
#define FROM_GNSS_WAKE		BIT(31)
#define FROM_GNSS_ALL		(FROM_GNSS_BCMD | FROM_GNSS_FAULT_INFO | \
				 FROM_GNSS_IPC_MSG | FROM_GNSS_WAKE)

/* PMU */
#define GNSS_CTRL_NS		0x0040
#define   CTRL_RESET_SET	BIT(0)
#define   CTRL_ACTIVE_CLR	BIT(6)
#define   CTRL_RESET_REQ_CLR	BIT(8)
#define   CTRL_WAKEUP_CLR	BIT(15)
#define   CTRL_SWEEPER_BYPASS	BIT(16)
#define   CTRL_MASK_PWR_REQ	BIT(18)
#define   CTRL_MASK_TCXO_REQ	BIT(20)
#define GNSS_CTRL_S		0x0044
#define   CTRL_START		BIT(0)
#define CENTRAL_SEQ_CFG		0x02c0
#define CENTRAL_SEQ_STATUS	0x02c4
#define RESET_SEQ_STATUS	0x0504
#define RESET_AHEAD		0x1340
#define CLEANY_BUS		0x1344
#define LOGIC_RESET		0x1348
#define TCXO_GATE		0x134c
#define DISABLE_ISO		0x1350
#define RESET_ISO		0x1354
#define EXT_REGULATOR_STATUS	0x3644
#define CLEANY_BUS_CFG		0x3a20
#define CLEANY_BUS_STATUS	0x3a24
#define SHARED_PWR_REQ		0x800c

#define SMC_CMD_CONN_IF		0x82000710
#define CONN_GNSS_TZPC		0

/* Where the receiver sees the shared memory */
#define GNSS_DRAM		0x60000000
#define GNSS_DRAM_2ND		0xa0000000
#define BAAW_ENABLE		0x80000003

#define FRAME_START		0xabcd
#define FRAME_SINGLE		0xc000
#define RXQ_MAX			2048

struct gnss_frame_header {
	__le16 start;
	__le16 seq;
	__le16 cfg;
	__le16 len;		/* header and data, without padding */
	u8 ch;
	u8 ch_seq;
	__le16 reserved;
} __packed;
static_assert(sizeof(struct gnss_frame_header) == 12);

/* The vendor's user space interface */
#define GNSS_IOCTL_RESET		_IO('K', 0x00)
#define GNSS_IOCTL_LOAD_FIRMWARE	_IO('K', 0x01)
#define GNSS_IOCTL_REQ_FAULT_INFO	_IO('K', 0x02)
#define GNSS_IOCTL_REQ_BCMD		_IO('K', 0x03)
#define GNSS_IOCTL_READ_FIRMWARE	_IO('K', 0x04)
#define GNSS_IOCTL_SET_SENSOR_POWER	_IO('K', 0x07)
#define GNSS_IOCTL_PURE_RELEASE		_IO('K', 0x50)

#define BCMD_BRANCH		4	/* jumps into the firmware, no answer */

struct gnss_bcmd_args {
	u16 flags;
	u16 cmd_id;
	u32 param1;
	u32 param2;
	u32 ret_val;
};

struct gnss_firmware_args {
	u32 size;
	u32 offset;
	u64 data;
};

enum gnss_state { GNSS_OFFLINE, GNSS_ONLINE, GNSS_RESET, GNSS_FAULT };
enum gnss_irq { IRQ_ACTIVE, IRQ_WATCHDOG, IRQ_REQ_INIT, IRQ_COUNT };

struct exynos9610_gnss {
	struct device *dev;
	struct miscdevice misc;
	void __iomem *mbox;
	void __iomem *baaw_cmgp;
	void __iomem *baaw_dbus;
	struct regmap *pmu;

	void *shmem;
	dma_addr_t shmem_dma;
	u32 __iomem *regs;

	struct mutex lock;		/* state, commands, users */
	struct mutex tx_lock;		/* the ring to the receiver */
	enum gnss_state state;
	unsigned int users;
	u16 frame_seq;
	u8 ch_seq;

	int irq[IRQ_COUNT];
	unsigned long irq_on;		/* bit per enum gnss_irq */
	struct completion init_done;
	struct completion bcmd_done;
	struct completion fault_done;

	struct sk_buff_head rxq;
	wait_queue_head_t wq;
};

static u32 gnss_reg_read(struct exynos9610_gnss *gnss, int reg)
{
	return readl(gnss->regs + reg);
}

static void gnss_reg_write(struct exynos9610_gnss *gnss, int reg, u32 val)
{
	writel(val, gnss->regs + reg);
}

static void gnss_irq_arm(struct exynos9610_gnss *gnss, enum gnss_irq n)
{
	if (!test_and_set_bit(n, &gnss->irq_on))
		enable_irq(gnss->irq[n]);
}

static void gnss_irq_disarm(struct exynos9610_gnss *gnss, enum gnss_irq n)
{
	if (test_and_clear_bit(n, &gnss->irq_on))
		disable_irq_nosync(gnss->irq[n]);
}

/* Power and reset */

static int gnss_pmu_set(struct exynos9610_gnss *gnss, u32 reg, u32 mask, u32 val)
{
	return regmap_update_bits(gnss->pmu, reg, mask, val);
}

static int gnss_pmu_wait(struct exynos9610_gnss *gnss, u32 reg, u32 mask, u32 want)
{
	u32 val = 0;
	int ret;

	ret = regmap_read_poll_timeout(gnss->pmu, reg, val, (val & mask) == want,
				       10, 200 * USEC_PER_MSEC);
	if (ret)
		dev_err(gnss->dev, "PMU %#x is %#x, not %#x/%#x\n", reg, val, want, mask);
	return ret;
}

static int gnss_pmu_init(struct exynos9610_gnss *gnss)
{
	int ret;

	gnss_pmu_set(gnss, GNSS_CTRL_NS, CTRL_MASK_PWR_REQ, CTRL_MASK_PWR_REQ);
	gnss_pmu_set(gnss, GNSS_CTRL_S, CTRL_START, CTRL_START);
	ret = gnss_pmu_wait(gnss, RESET_SEQ_STATUS, 7 << 4, 5 << 4);
	if (ret)
		return ret;
	ret = gnss_pmu_wait(gnss, SHARED_PWR_REQ, BIT(0), BIT(0));
	if (ret)
		return ret;
	gnss_pmu_set(gnss, GNSS_CTRL_NS, CTRL_MASK_TCXO_REQ, 0);
	return gnss_pmu_set(gnss, GNSS_CTRL_NS, CTRL_MASK_PWR_REQ, 0);
}

static int gnss_pmu_assert(struct exynos9610_gnss *gnss)
{
	int ret;

	gnss_pmu_set(gnss, GNSS_CTRL_NS, CTRL_MASK_TCXO_REQ, CTRL_MASK_TCXO_REQ);
	gnss_pmu_set(gnss, GNSS_CTRL_NS, CTRL_MASK_PWR_REQ, CTRL_MASK_PWR_REQ);
	ret = gnss_pmu_wait(gnss, EXT_REGULATOR_STATUS, BIT(0), BIT(0));
	if (ret)
		return ret;
	gnss_pmu_set(gnss, CENTRAL_SEQ_CFG, BIT(16), 0);
	gnss_pmu_set(gnss, RESET_AHEAD, 3, 0);
	gnss_pmu_set(gnss, CLEANY_BUS, 1, 0);
	gnss_pmu_set(gnss, LOGIC_RESET, 3, 0);
	gnss_pmu_set(gnss, TCXO_GATE, 1, 0);
	gnss_pmu_set(gnss, DISABLE_ISO, 1, 1);
	gnss_pmu_set(gnss, RESET_ISO, 1, 0);
	gnss_pmu_set(gnss, GNSS_CTRL_NS, CTRL_RESET_SET, CTRL_RESET_SET);
	return gnss_pmu_wait(gnss, CENTRAL_SEQ_STATUS, 0xff << 16, 0x80 << 16);
}

static int gnss_pmu_release(struct exynos9610_gnss *gnss)
{
	int ret;

	gnss_pmu_set(gnss, GNSS_CTRL_NS, CTRL_MASK_PWR_REQ, CTRL_MASK_PWR_REQ);
	gnss_pmu_set(gnss, GNSS_CTRL_NS, CTRL_MASK_TCXO_REQ, CTRL_MASK_TCXO_REQ);
	gnss_pmu_set(gnss, GNSS_CTRL_NS, CTRL_SWEEPER_BYPASS, CTRL_SWEEPER_BYPASS);
	gnss_pmu_set(gnss, GNSS_CTRL_NS, CTRL_RESET_SET, 0);
	ret = gnss_pmu_wait(gnss, CENTRAL_SEQ_STATUS, 0xff << 16, 0);
	if (ret)
		return ret;
	ret = gnss_pmu_wait(gnss, SHARED_PWR_REQ, BIT(0), BIT(0));
	if (ret)
		return ret;
	gnss_pmu_set(gnss, CLEANY_BUS_CFG, 1, 1);
	ret = gnss_pmu_wait(gnss, CLEANY_BUS_STATUS, 3 << 16, 0);
	if (ret)
		return ret;
	gnss_pmu_set(gnss, GNSS_CTRL_NS, CTRL_SWEEPER_BYPASS, 0);
	gnss_pmu_set(gnss, GNSS_CTRL_NS, CTRL_MASK_TCXO_REQ, 0);
	return gnss_pmu_set(gnss, GNSS_CTRL_NS, CTRL_MASK_PWR_REQ, 0);
}

/*
 * The receiver's windows to the rest of the SoC: start and end as it sees
 * them, and the address behind them, in pages. They lie in the receiver's
 * power domain: only to be touched while it is on.
 */
static void gnss_window(void __iomem *baaw, int n, u32 start, u32 end, u32 phys)
{
	baaw += n * 0x10;
	writel(start, baaw);
	writel(end, baaw + 0x4);
	writel(phys, baaw + 0x8);
	writel(BAAW_ENABLE, baaw + 0xc);
}

static void gnss_open_windows(struct exynos9610_gnss *gnss)
{
	static const struct { u32 start, end, phys; } cmgp[] = {
		{ 0xb4120, 0xb4130, 0x119f0 },	/* mailbox to the APM */
		{ 0xb4150, 0xb4160, 0x11940 },	/* to the modem */
		{ 0xb4160, 0xb4170, 0x11990 },	/* to the sensor hub */
		{ 0xb4170, 0xb4180, 0x119e0 },	/* to Wi-Fi */
		{ 0xb4190, 0xb41a0, 0x11a00 },	/* to us */
		{ 0xb3900, 0xb3a00, 0x11200 },	/* sensor hub memory */
		{ 0xb4200, 0xb4400, 0x11c00 },	/* CMGP peripherals */
	};
	u32 size = SHMEM_SIZE >> 12, phys = gnss->shmem_dma >> 12;
	int i;

	for (i = 0; i < ARRAY_SIZE(cmgp); i++)
		gnss_window(gnss->baaw_cmgp, i, cmgp[i].start, cmgp[i].end, cmgp[i].phys);
	gnss_window(gnss->baaw_dbus, 0, GNSS_DRAM >> 12, (GNSS_DRAM >> 12) + size, phys);
	gnss_window(gnss->baaw_dbus, 1, GNSS_DRAM_2ND >> 12, (GNSS_DRAM_2ND >> 12) + size, phys);
}

static int gnss_hold_reset(struct exynos9610_gnss *gnss)
{
	int ret;

	if (gnss->state == GNSS_OFFLINE)
		return 0;

	gnss_irq_disarm(gnss, IRQ_ACTIVE);
	gnss_irq_disarm(gnss, IRQ_WATCHDOG);
	gnss_irq_disarm(gnss, IRQ_REQ_INIT);
	WRITE_ONCE(gnss->state, GNSS_RESET);
	ret = gnss_pmu_assert(gnss);
	msleep(50);
	writel(readl(gnss->mbox + MCUCTLR) | BIT(0), gnss->mbox + MCUCTLR);
	udelay(5);
	return ret;
}

/* From off or reset to a running boot ROM that takes commands */
static int gnss_start(struct exynos9610_gnss *gnss)
{
	struct arm_smccc_res res;
	u32 status = 0;
	int ret;

	regmap_read(gnss->pmu, RESET_SEQ_STATUS, &status);
	dev_dbg(gnss->dev, "start: state %d, sequencer %#x\n", gnss->state, status);

	if (gnss->state == GNSS_OFFLINE && ((status >> 4) & 7) == 5) {
		/* left running by whoever was here before us */
		ret = gnss_pmu_assert(gnss);
		if (ret)
			return ret;
		msleep(50);
		WRITE_ONCE(gnss->state, GNSS_RESET);
	}

	skb_queue_purge(&gnss->rxq);
	mutex_lock(&gnss->tx_lock);
	memset(gnss->shmem + RX_OFFSET, 0, IPC_SIZE);
	mutex_unlock(&gnss->tx_lock);

	writel(0xffff, gnss->mbox + INTCR1);
	reinit_completion(&gnss->init_done);

	ret = gnss->state == GNSS_RESET ? gnss_pmu_release(gnss) : gnss_pmu_init(gnss);
	if (ret)
		goto fail;

	gnss_irq_arm(gnss, IRQ_REQ_INIT);
	if (!wait_for_completion_timeout(&gnss->init_done, HZ)) {
		gnss_irq_disarm(gnss, IRQ_REQ_INIT);
		dev_err(gnss->dev, "the receiver does not start\n");
		ret = -EIO;
		goto fail;
	}

	/* the secure world opens the receiver's registers to us */
	arm_smccc_smc(SMC_CMD_CONN_IF, CONN_GNSS_TZPC, 0, 0, 0, 0, 0, 0, &res);
	if (res.a0) {
		dev_err(gnss->dev, "secure world refused access: %#lx\n", res.a0);
		ret = -EIO;
		goto fail;
	}
	gnss_open_windows(gnss);

	WRITE_ONCE(gnss->state, GNSS_ONLINE);
	gnss_irq_arm(gnss, IRQ_ACTIVE);
	gnss_irq_arm(gnss, IRQ_WATCHDOG);
	return 0;

fail:
	/* the next try begins from reset */
	WRITE_ONCE(gnss->state, GNSS_RESET);
	gnss_pmu_assert(gnss);
	return ret;
}

static int gnss_bcmd(struct exynos9610_gnss *gnss, struct gnss_bcmd_args *args)
{
	long left;
	int ret;

	if (gnss->state == GNSS_OFFLINE || gnss->state == GNSS_RESET) {
		ret = gnss_start(gnss);
		if (ret)
			return ret;
	}

	writel(args->flags << 16 | args->cmd_id, gnss->mbox + ISSR(0));
	writel(args->param1, gnss->mbox + ISSR(1));
	writel(args->param2, gnss->mbox + ISSR(2));
	writel(0xff, gnss->mbox + ISSR(3));
	reinit_completion(&gnss->bcmd_done);
	writel(TO_GNSS_BCMD, gnss->mbox + INTGR1);

	args->ret_val = 0;
	if (args->cmd_id == BCMD_BRANCH)
		return 0;

	left = wait_for_completion_interruptible_timeout(&gnss->bcmd_done,
							 msecs_to_jiffies(200));
	if (left < 0)
		return left;
	if (!left) {
		dev_err(gnss->dev, "no answer to command %#x\n", args->cmd_id);
		return -EIO;
	}
	args->ret_val = readl(gnss->mbox + ISSR(3));
	dev_dbg(gnss->dev, "command %#x(%#x, %#x) flags %#x: %#x\n", args->cmd_id,
		args->param1, args->param2, args->flags, args->ret_val);
	return 0;
}

static int gnss_fault_info(struct exynos9610_gnss *gnss, void __user *to)
{
	u32 size;

	if (gnss->state == GNSS_OFFLINE || gnss->state == GNSS_RESET)
		return -EFAULT;
	reinit_completion(&gnss->fault_done);
	writel(TO_GNSS_FAULT_INFO, gnss->mbox + INTGR1);
	if (!wait_for_completion_timeout(&gnss->fault_done, HZ))
		return -EFAULT;
	size = readl(gnss->mbox + ISSR(3));
	if (size > FAULT_SIZE)
		return -EFAULT;
	if (copy_to_user(to, gnss->shmem + FAULT_OFFSET, size))
		return -EFAULT;
	return size;
}

/* Interrupts */

static irqreturn_t gnss_init_isr(int irq, void *data)
{
	struct exynos9610_gnss *gnss = data;

	gnss_irq_disarm(gnss, IRQ_REQ_INIT);
	complete_all(&gnss->init_done);
	return IRQ_HANDLED;
}

static irqreturn_t gnss_fault_isr(int irq, void *data)
{
	struct exynos9610_gnss *gnss = data;
	bool wdt = irq == gnss->irq[IRQ_WATCHDOG];

	dev_err(gnss->dev, "receiver stopped (%s)\n", wdt ? "watchdog" : "active");
	gnss_irq_disarm(gnss, wdt ? IRQ_WATCHDOG : IRQ_ACTIVE);
	gnss_pmu_set(gnss, GNSS_CTRL_NS, wdt ? CTRL_RESET_REQ_CLR : CTRL_ACTIVE_CLR,
		     wdt ? CTRL_RESET_REQ_CLR : CTRL_ACTIVE_CLR);
	cmpxchg(&gnss->state, GNSS_ONLINE, GNSS_FAULT);
	wake_up_interruptible(&gnss->wq);
	return IRQ_HANDLED;
}

static irqreturn_t gnss_mbox_isr(int irq, void *data)
{
	struct exynos9610_gnss *gnss = data;
	u32 stat = readl(gnss->mbox + INTSR0) & FROM_GNSS_ALL;

	if (!stat)
		return IRQ_NONE;
	writel(stat, gnss->mbox + INTCR0);

	if (stat & FROM_GNSS_BCMD)
		complete_all(&gnss->bcmd_done);
	if (stat & FROM_GNSS_FAULT_INFO)
		complete_all(&gnss->fault_done);
	if (stat & FROM_GNSS_WAKE) {
		writel(TO_GNSS_WAKE_ACK, gnss->mbox + INTGR1);
		gnss_pmu_set(gnss, GNSS_CTRL_NS, CTRL_WAKEUP_CLR, CTRL_WAKEUP_CLR);
	}
	return stat & FROM_GNSS_IPC_MSG ? IRQ_WAKE_THREAD : IRQ_HANDLED;
}

static void gnss_ring_read(struct exynos9610_gnss *gnss, void *to, u32 pos, u32 len)
{
	u32 first = min(len, RX_SIZE - pos);

	memcpy(to, gnss->shmem + RX_OFFSET + pos, first);
	memcpy(to + first, gnss->shmem + RX_OFFSET, len - first);
}

static irqreturn_t gnss_rx_thread(int irq, void *data)
{
	struct exynos9610_gnss *gnss = data;
	u32 head = gnss_reg_read(gnss, REG_RX_HEAD);
	u32 tail = gnss_reg_read(gnss, REG_RX_TAIL);
	struct gnss_frame_header hdr;
	struct sk_buff *skb;
	u32 used, len, total;

	if (head >= RX_SIZE || tail >= RX_SIZE) {
		dev_err_ratelimited(gnss->dev, "bad ring: head %#x tail %#x\n", head, tail);
		return IRQ_HANDLED;
	}
	dma_rmb();	/* the head before the data it covers */

	while (tail != head) {
		used = (head - tail + RX_SIZE) % RX_SIZE;
		if (used < sizeof(hdr))
			goto bad;
		gnss_ring_read(gnss, &hdr, tail, sizeof(hdr));
		len = le16_to_cpu(hdr.len);
		total = ALIGN(len, 4);
		if (le16_to_cpu(hdr.start) != FRAME_START || len < sizeof(hdr) || total > used)
			goto bad;

		skb = alloc_skb(len, GFP_KERNEL);
		if (skb && skb_queue_len(&gnss->rxq) < RXQ_MAX) {
			gnss_ring_read(gnss, skb_put(skb, len), tail, len);
			skb_pull(skb, sizeof(hdr));
			skb_queue_tail(&gnss->rxq, skb);
		} else {
			kfree_skb(skb);
			dev_warn_ratelimited(gnss->dev, "frame dropped\n");
		}
		tail = (tail + total) % RX_SIZE;
	}
	goto out;
bad:
	dev_err_ratelimited(gnss->dev, "bad frame %*ph, %u bytes dropped\n",
			    (int)min_t(u32, used, sizeof(hdr)), &hdr, used);
	tail = head;
out:
	dma_mb();	/* done with the data before the room is given back */
	gnss_reg_write(gnss, REG_RX_TAIL, tail);
	wake_up_interruptible(&gnss->wq);
	return IRQ_HANDLED;
}

/* /dev/gnss_ipc */

static struct exynos9610_gnss *to_gnss(struct file *file)
{
	return container_of(file->private_data, struct exynos9610_gnss, misc);
}

static int gnss_open(struct inode *inode, struct file *file)
{
	struct exynos9610_gnss *gnss = to_gnss(file);

	guard(mutex)(&gnss->lock);
	gnss->users++;
	return 0;
}

static int gnss_release(struct inode *inode, struct file *file)
{
	struct exynos9610_gnss *gnss = to_gnss(file);

	guard(mutex)(&gnss->lock);
	if (!--gnss->users) {
		gnss_hold_reset(gnss);
		skb_queue_purge(&gnss->rxq);
	}
	return 0;
}

static __poll_t gnss_poll(struct file *file, struct poll_table_struct *wait)
{
	struct exynos9610_gnss *gnss = to_gnss(file);
	enum gnss_state state;

	poll_wait(file, &gnss->wq, wait);
	state = READ_ONCE(gnss->state);
	if (!skb_queue_empty(&gnss->rxq) && state != GNSS_OFFLINE)
		return EPOLLIN | EPOLLRDNORM;
	return state == GNSS_OFFLINE || state == GNSS_FAULT ? EPOLLHUP : 0;
}

/* Returns 0 when there is nothing: the daemon asks poll() first */
static ssize_t gnss_read(struct file *file, char __user *buf, size_t count, loff_t *pos)
{
	struct exynos9610_gnss *gnss = to_gnss(file);
	struct sk_buff *skb = skb_dequeue(&gnss->rxq);
	size_t len;

	if (!skb)
		return 0;
	len = min_t(size_t, skb->len, count);
	if (copy_to_user(buf, skb->data, len)) {
		kfree_skb(skb);
		return -EFAULT;
	}
	if (skb->len > len) {
		skb_pull(skb, len);
		skb_queue_head(&gnss->rxq, skb);
	} else {
		consume_skb(skb);
	}
	return len;
}

static int gnss_tx_space(struct exynos9610_gnss *gnss, u32 head)
{
	u32 tail = gnss_reg_read(gnss, REG_TX_TAIL);

	if (tail >= TX_SIZE)
		return -EIO;
	return (tail + TX_SIZE - head - 1) % TX_SIZE;
}

static ssize_t gnss_write(struct file *file, const char __user *buf, size_t count, loff_t *pos)
{
	struct exynos9610_gnss *gnss = to_gnss(file);
	struct gnss_frame_header *hdr;
	u32 len = sizeof(*hdr) + count;
	u32 total = ALIGN(len, 4);
	u32 head, first;
	int space, ret;
	u8 *frame;

	if (!count || count > U16_MAX - sizeof(*hdr) - 3)
		return -EINVAL;
	frame = kzalloc(total, GFP_KERNEL);
	if (!frame)
		return -ENOMEM;
	if (copy_from_user(frame + sizeof(*hdr), buf, count)) {
		ret = -EFAULT;
		goto free;
	}

	mutex_lock(&gnss->tx_lock);
	if (READ_ONCE(gnss->state) != GNSS_ONLINE) {
		ret = -EIO;
		goto unlock;
	}
	head = gnss_reg_read(gnss, REG_TX_HEAD);
	if (head >= TX_SIZE) {
		ret = -EIO;
		goto unlock;
	}
	ret = read_poll_timeout(gnss_tx_space, space, space < 0 || space >= total,
				1000, 200 * USEC_PER_MSEC, false, gnss, head);
	if (ret || space < 0) {
		dev_err_ratelimited(gnss->dev, "the receiver takes no data\n");
		ret = -EIO;
		goto unlock;
	}

	hdr = (struct gnss_frame_header *)frame;
	hdr->start = cpu_to_le16(FRAME_START);
	hdr->seq = cpu_to_le16(++gnss->frame_seq);
	hdr->cfg = cpu_to_le16(FRAME_SINGLE);
	hdr->len = cpu_to_le16(len);
	hdr->ch_seq = ++gnss->ch_seq;

	first = min(total, TX_SIZE - head);
	memcpy(gnss->shmem + TX_OFFSET + head, frame, first);
	memcpy(gnss->shmem + TX_OFFSET, frame + first, total - first);
	dma_wmb();	/* the data before the head that covers it */
	gnss_reg_write(gnss, REG_TX_HEAD, (head + total) % TX_SIZE);
	gnss_reg_write(gnss, REG_TX_MSG, TX_MSG_DATA);
	writel(TO_GNSS_IPC_MSG, gnss->mbox + INTGR1);
	ret = count;
unlock:
	mutex_unlock(&gnss->tx_lock);
free:
	kfree(frame);
	return ret;
}

static int gnss_copy_firmware(struct exynos9610_gnss *gnss, void __user *arg, bool load)
{
	struct gnss_firmware_args fw;
	void __user *data;
	unsigned long left;

	if (copy_from_user(&fw, arg, sizeof(fw)))
		return -EFAULT;
	if (fw.offset > SHMEM_SIZE || fw.size > SHMEM_SIZE - fw.offset)
		return -EFAULT;
	dev_dbg(gnss->dev, "%s %u bytes at %#x\n", load ? "load" : "read", fw.size, fw.offset);
	data = u64_to_user_ptr(fw.data);
	if (load)
		left = copy_from_user(gnss->shmem + fw.offset, data, fw.size);
	else
		left = copy_to_user(data, gnss->shmem + fw.offset, fw.size);
	return left ? -EFAULT : 0;
}

static long gnss_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct exynos9610_gnss *gnss = to_gnss(file);
	void __user *uarg = (void __user *)arg;
	struct gnss_bcmd_args bcmd;
	int ret;

	guard(mutex)(&gnss->lock);
	switch (cmd) {
	case GNSS_IOCTL_RESET:
		gnss_hold_reset(gnss);
		skb_queue_purge(&gnss->rxq);
		return 0;
	case GNSS_IOCTL_LOAD_FIRMWARE:
		return gnss_copy_firmware(gnss, uarg, true);
	case GNSS_IOCTL_READ_FIRMWARE:
		return gnss_copy_firmware(gnss, uarg, false);
	case GNSS_IOCTL_REQ_FAULT_INFO:
		return gnss_fault_info(gnss, uarg);
	case GNSS_IOCTL_REQ_BCMD:
		if (copy_from_user(&bcmd, uarg, sizeof(bcmd)))
			return -EFAULT;
		ret = gnss_bcmd(gnss, &bcmd);
		if (ret)
			return ret;
		return copy_to_user(uarg, &bcmd, sizeof(bcmd)) ? -EFAULT : 0;
	case GNSS_IOCTL_SET_SENSOR_POWER:
		return 0;	/* no supply of its own on these boards */
	case GNSS_IOCTL_PURE_RELEASE:
		return gnss->state == GNSS_ONLINE ? 0 : gnss_start(gnss);
	default:
		return -EINVAL;
	}
}

static const struct file_operations gnss_fops = {
	.owner = THIS_MODULE,
	.open = gnss_open,
	.release = gnss_release,
	.poll = gnss_poll,
	.read = gnss_read,
	.write = gnss_write,
	.unlocked_ioctl = gnss_ioctl,
};

static int gnss_probe(struct platform_device *pdev)
{
	static const char * const irq_names[IRQ_COUNT] = { "active", "watchdog", "req-init" };
	struct device *dev = &pdev->dev;
	struct exynos9610_gnss *gnss;
	int i, irq, ret;

	gnss = devm_kzalloc(dev, sizeof(*gnss), GFP_KERNEL);
	if (!gnss)
		return -ENOMEM;
	gnss->dev = dev;
	mutex_init(&gnss->lock);
	mutex_init(&gnss->tx_lock);
	init_completion(&gnss->init_done);
	init_completion(&gnss->bcmd_done);
	init_completion(&gnss->fault_done);
	skb_queue_head_init(&gnss->rxq);
	init_waitqueue_head(&gnss->wq);
	platform_set_drvdata(pdev, gnss);

	gnss->mbox = devm_platform_ioremap_resource_byname(pdev, "mailbox");
	if (IS_ERR(gnss->mbox))
		return PTR_ERR(gnss->mbox);
	gnss->baaw_cmgp = devm_platform_ioremap_resource_byname(pdev, "baaw-cmgp");
	if (IS_ERR(gnss->baaw_cmgp))
		return PTR_ERR(gnss->baaw_cmgp);
	gnss->baaw_dbus = devm_platform_ioremap_resource_byname(pdev, "baaw-dbus");
	if (IS_ERR(gnss->baaw_dbus))
		return PTR_ERR(gnss->baaw_dbus);
	gnss->pmu = syscon_regmap_lookup_by_compatible("samsung,exynos9610-pmu");
	if (IS_ERR(gnss->pmu))
		return dev_err_probe(dev, PTR_ERR(gnss->pmu), "no PMU\n");

	if (of_property_present(dev->of_node, "memory-region")) {
		ret = devm_of_reserved_mem_device_init(dev);
		if (ret)
			return dev_err_probe(dev, ret, "no reserved memory\n");
	}
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	gnss->shmem = dmam_alloc_coherent(dev, SHMEM_SIZE, &gnss->shmem_dma, GFP_KERNEL);
	if (!gnss->shmem)
		return -ENOMEM;
	gnss->regs = (u32 __force __iomem *)(gnss->shmem + REG_OFFSET);

	for (i = 0; i < IRQ_COUNT; i++) {
		gnss->irq[i] = platform_get_irq_byname(pdev, irq_names[i]);
		if (gnss->irq[i] < 0)
			return gnss->irq[i];
		ret = devm_request_irq(dev, gnss->irq[i],
				       i == IRQ_REQ_INIT ? gnss_init_isr : gnss_fault_isr,
				       IRQF_NO_AUTOEN, dev_name(dev), gnss);
		if (ret)
			return ret;
	}
	irq = platform_get_irq_byname(pdev, "mailbox");
	if (irq < 0)
		return irq;
	ret = devm_request_threaded_irq(dev, irq, gnss_mbox_isr, gnss_rx_thread, 0,
					dev_name(dev), gnss);
	if (ret)
		return ret;

	gnss->misc.minor = MISC_DYNAMIC_MINOR;
	gnss->misc.name = "gnss_ipc";
	gnss->misc.fops = &gnss_fops;
	gnss->misc.parent = dev;
	return misc_register(&gnss->misc);
}

/* No file is open here: they hold the module, and there is no unbind */
static void gnss_remove(struct platform_device *pdev)
{
	struct exynos9610_gnss *gnss = platform_get_drvdata(pdev);

	misc_deregister(&gnss->misc);
	skb_queue_purge(&gnss->rxq);
}

/* The receiver must not write to memory the next kernel uses */
static void gnss_shutdown(struct platform_device *pdev)
{
	struct exynos9610_gnss *gnss = platform_get_drvdata(pdev);

	guard(mutex)(&gnss->lock);
	gnss_hold_reset(gnss);
}

static const struct of_device_id gnss_of_match[] = {
	{ .compatible = "samsung,exynos9610-gnss" },
	{ }
};
MODULE_DEVICE_TABLE(of, gnss_of_match);

static struct platform_driver gnss_driver = {
	.probe = gnss_probe,
	.remove = gnss_remove,
	.shutdown = gnss_shutdown,
	.driver = {
		.name = "exynos9610-gnss",
		.of_match_table = gnss_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(gnss_driver);

MODULE_DESCRIPTION("Exynos9610 GNSS receiver");
MODULE_LICENSE("GPL");
