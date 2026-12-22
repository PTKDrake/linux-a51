// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright 2020 Samsung Electronics Co., Ltd.
 * Copyright 2020 Google LLC.
 * Copyright 2024 Linaro Ltd.
 */

#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mailbox_controller.h>
#include <linux/mailbox/exynos-message.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#define EXYNOS_MBOX_INTMR0		0x28	/* Interrupt Mask Register 0 */
#define EXYNOS_MBOX_INTGR1		0x40	/* Interrupt Generation Register 1 */

#define EXYNOS_MBOX_INTMR0_MASK		GENMASK(15, 0)
#define EXYNOS_MBOX_INTGR1_MASK		GENMASK(15, 0)

#define EXYNOS_MBOX_CHAN_COUNT		HWEIGHT32(EXYNOS_MBOX_INTGR1_MASK)

#define EXYNOS850_MBOX_INTGR0		0x8	/* Interrupt Generation Register 0	*/
#define EXYNOS850_MBOX_INTMR1		0x24	/* Interrupt Mask Register 1		*/

#define EXYNOS850_MBOX_INTMR1_MASK	GENMASK(15, 0)
#define EXYNOS850_MBOX_INTGR0_MASK	GENMASK(31, 16)

#define EXYNOS850_MBOX_CHAN_COUNT	HWEIGHT32(EXYNOS850_MBOX_INTGR0_MASK)

/**
 * struct exynos_mbox_driver_data - platform-specific mailbox configuration.
 * @intgr:		offset to the IRQ generation register, doorbell
 *			to APM co-processor.
 * @intgr_shift:	shift to apply to the value written to IRQ generation
 *			register.
 * @intmr:		offset to the IRQ mask register.
 * @intmr_mask:		value to write to the mask register to mask out all
 *			interrupts.
 * @num_chans:		number of channels the mailbox can support (hardware
 *			capability).
 * @intsr:		offset to the status register of the interrupts the
 *			firmware raises, 0 when only polling is supported.
 * @intcr:		offset to the clear register of the same interrupts.
 * @credit:		offset to the generation register that hands an RX
 *			credit back to the firmware.
 */
struct exynos_mbox_driver_data {
	u32 intgr;
	u32 intgr_shift;
	u32 intmr;
	u32 intmr_mask;
	int num_chans;
	u32 intsr;
	u32 intcr;
	u32 credit;
};

/**
 * struct exynos_mbox - driver's private data.
 * @regs:	mailbox registers base address.
 * @mbox:	pointer to the mailbox controller.
 * @data:	pointer to driver platform-specific data.
 * @irq_status:	interrupts latched by the hard handler for its thread.
 */
struct exynos_mbox {
	void __iomem *regs;
	struct mbox_controller *mbox;
	const struct exynos_mbox_driver_data *data;
	u32 irq_status;
};

static const struct exynos_mbox_driver_data exynos850_mbox_data = {
	.intgr = EXYNOS850_MBOX_INTGR0,
	.intgr_shift = 16,
	.intmr = EXYNOS850_MBOX_INTMR1,
	.intmr_mask = EXYNOS850_MBOX_INTMR1_MASK,
	.num_chans = EXYNOS850_MBOX_CHAN_COUNT,
};

/*
 * Exynos9611 (vendor drivers/soc/samsung/acpm/acpm_ipc.h): the Exynos850
 * layout. The firmware is woken through the APM NVIC, BIT(id) << 16 in INTGR0;
 * INTGR1 only returns RX credits. INTMR0 masks the doorbells the AP may raise
 * and must be left alone: masking it silently disables every request.
 */
static const struct exynos_mbox_driver_data exynos9611_mbox_data = {
	.intgr = EXYNOS850_MBOX_INTGR0,
	.intgr_shift = 16,
	.intmr = EXYNOS850_MBOX_INTMR1,
	.intmr_mask = EXYNOS850_MBOX_INTMR1_MASK,
	.num_chans = EXYNOS850_MBOX_CHAN_COUNT,
	.intsr = 0x28,
	.intcr = 0x20,
	.credit = 0x1c,
};

static const struct exynos_mbox_driver_data exynos_gs101_mbox_data = {
	.intgr = EXYNOS_MBOX_INTGR1,
	.intgr_shift = 0,
	.intmr = EXYNOS_MBOX_INTMR0,
	.intmr_mask = EXYNOS_MBOX_INTMR0_MASK,
	.num_chans = EXYNOS_MBOX_CHAN_COUNT,
};

static void exynos_mbox_unmask(struct exynos_mbox *exynos_mbox,
			       unsigned int chan_id)
{
	void __iomem *intmr = exynos_mbox->regs + exynos_mbox->data->intmr;
	u32 mask = readl(intmr);

	if (mask & BIT(chan_id))
		writel(mask & ~BIT(chan_id), intmr);
}

static int exynos_mbox_send_data(struct mbox_chan *chan, void *data)
{
	struct device *dev = chan->mbox->dev;
	struct exynos_mbox *exynos_mbox = dev_get_drvdata(dev);
	struct exynos_mbox_msg *msg = data;

	if (msg->chan_id >= exynos_mbox->mbox->num_chans) {
		dev_err(dev, "Invalid channel ID %d\n", msg->chan_id);
		return -EINVAL;
	}

	if (msg->chan_type != EXYNOS_MBOX_CHAN_TYPE_DOORBELL) {
		dev_err(dev, "Unsupported channel type [%d]\n", msg->chan_type);
		return -EINVAL;
	}

	/*
	 * The firmware answers on the interrupt bit of the ACPM channel the
	 * message belongs to, while startup() only unmasks the one mailbox
	 * channel the client requested.
	 */
	if (exynos_mbox->data->intsr)
		exynos_mbox_unmask(exynos_mbox, msg->chan_id);

	/* Ring the doorbell */
	writel(BIT(msg->chan_id) << exynos_mbox->data->intgr_shift,
	       exynos_mbox->regs + exynos_mbox->data->intgr);

	return 0;
}

static int exynos_mbox_startup(struct mbox_chan *chan)
{
	struct exynos_mbox *exynos_mbox = dev_get_drvdata(chan->mbox->dev);

	if (exynos_mbox->data->intsr)
		exynos_mbox_unmask(exynos_mbox, chan - chan->mbox->chans);

	return 0;
}

static irqreturn_t exynos_mbox_irq(int irq, void *data)
{
	struct exynos_mbox *exynos_mbox = data;
	u32 status;

	status = readl(exynos_mbox->regs + exynos_mbox->data->intsr);
	if (!status)
		return IRQ_NONE;

	/* Acknowledge the pending interrupts before waking the thread. */
	writel(status, exynos_mbox->regs + exynos_mbox->data->intcr);
	exynos_mbox->irq_status = status;

	return IRQ_WAKE_THREAD;
}

static irqreturn_t exynos_mbox_irq_thread(int irq, void *data)
{
	struct exynos_mbox *exynos_mbox = data;
	struct mbox_controller *mbox = exynos_mbox->mbox;
	int i;

	for (i = 0; i < mbox->num_chans; i++)
		if (exynos_mbox->irq_status & BIT(i))
			mbox_chan_received_data(&mbox->chans[i], NULL);

	return IRQ_HANDLED;
}

/**
 * exynos_mbox_chan_ack() - acknowledge a channel and return its RX credit.
 * @chan:	mailbox channel.
 * @chan_id:	hardware channel id whose data was consumed.
 *
 * The Exynos9611 firmware stops delivering on a channel until the AP clears
 * the pending bit and hands back a credit, as the vendor driver does after
 * draining a queue. No-op on SoCs that do not need it.
 */
void exynos_mbox_chan_ack(struct mbox_chan *chan, unsigned int chan_id)
{
	struct exynos_mbox *exynos_mbox = dev_get_drvdata(chan->mbox->dev);

	if (!exynos_mbox->data->intsr || chan_id >= exynos_mbox->data->num_chans)
		return;

	writel(BIT(chan_id), exynos_mbox->regs + exynos_mbox->data->intcr);
	writel(BIT(chan_id), exynos_mbox->regs + exynos_mbox->data->credit);
}
EXPORT_SYMBOL_GPL(exynos_mbox_chan_ack);

/**
 * exynos_mbox_int_status() - read the raw interrupt status register
 * @chan: mailbox channel used for the query
 *
 * Return: raw INTSR value, or 0 when the SoC has none described.
 */
u32 exynos_mbox_int_status(struct mbox_chan *chan)
{
	struct exynos_mbox *exynos_mbox = dev_get_drvdata(chan->mbox->dev);

	if (!exynos_mbox->data->intsr)
		return 0;

	return readl(exynos_mbox->regs + exynos_mbox->data->intsr);
}
EXPORT_SYMBOL_GPL(exynos_mbox_int_status);

static const struct mbox_chan_ops exynos_mbox_chan_ops = {
	.send_data = exynos_mbox_send_data,
	.startup = exynos_mbox_startup,
};

static struct mbox_chan *exynos_mbox_of_xlate(struct mbox_controller *mbox,
					      const struct of_phandle_args *sp)
{
	int i;

	if (sp->args_count != 0)
		return ERR_PTR(-EINVAL);

	/*
	 * Return the first available channel. When we don't pass the
	 * channel ID from device tree, each channel populated by the driver is
	 * just a software construct or a virtual channel. We use 'void *data'
	 * in send_data() to pass the channel identifiers.
	 */
	for (i = 0; i < mbox->num_chans; i++)
		if (mbox->chans[i].cl == NULL)
			return &mbox->chans[i];
	return ERR_PTR(-EINVAL);
}

static const struct of_device_id exynos_mbox_match[] = {
	{
		.compatible = "google,gs101-mbox",
		.data = &exynos_gs101_mbox_data
	},
	{
		.compatible = "samsung,exynos850-mbox",
		.data = &exynos850_mbox_data
	},
	{
		.compatible = "samsung,exynos9611-mbox",
		.data = &exynos9611_mbox_data
	},
	{},
};
MODULE_DEVICE_TABLE(of, exynos_mbox_match);

static int exynos_mbox_probe(struct platform_device *pdev)
{
	const struct exynos_mbox_driver_data *data;
	struct device *dev = &pdev->dev;
	struct exynos_mbox *exynos_mbox;
	struct mbox_controller *mbox;
	struct mbox_chan *chans;
	struct clk *pclk;

	data = device_get_match_data(&pdev->dev);
	if (!data)
		return -ENODEV;

	exynos_mbox = devm_kzalloc(dev, sizeof(*exynos_mbox), GFP_KERNEL);
	if (!exynos_mbox)
		return -ENOMEM;

	mbox = devm_kzalloc(dev, sizeof(*mbox), GFP_KERNEL);
	if (!mbox)
		return -ENOMEM;

	chans = devm_kcalloc(dev, data->num_chans, sizeof(*chans), GFP_KERNEL);
	if (!chans)
		return -ENOMEM;

	exynos_mbox->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(exynos_mbox->regs))
		return PTR_ERR(exynos_mbox->regs);

	/* Exynos9611 keeps the clock running from the boot chain: no clock in DT. */
	pclk = devm_clk_get_optional_enabled(dev, "pclk");
	if (IS_ERR(pclk))
		return dev_err_probe(dev, PTR_ERR(pclk),
				     "Failed to enable clock.\n");

	exynos_mbox->data = data;
	mbox->num_chans = data->num_chans;
	mbox->chans = chans;
	mbox->dev = dev;
	mbox->ops = &exynos_mbox_chan_ops;
	mbox->of_xlate = exynos_mbox_of_xlate;

	exynos_mbox->mbox = mbox;

	platform_set_drvdata(pdev, exynos_mbox);

	/* Mask out all interrupts. We support just polling channels for now. */
	writel(data->intmr_mask, exynos_mbox->regs + data->intmr);

	if (data->intsr) {
		int irq = platform_get_irq(pdev, 0);
		int ret;

		if (irq < 0)
			return irq;

		ret = devm_request_threaded_irq(dev, irq, exynos_mbox_irq,
						exynos_mbox_irq_thread,
						IRQF_ONESHOT, dev_name(dev),
						exynos_mbox);
		if (ret)
			return dev_err_probe(dev, ret, "Failed to request IRQ.\n");
	}

	return devm_mbox_controller_register(dev, mbox);
}

static struct platform_driver exynos_mbox_driver = {
	.probe	= exynos_mbox_probe,
	.driver	= {
		.name = "exynos-acpm-mbox",
		.of_match_table	= exynos_mbox_match,
	},
};
module_platform_driver(exynos_mbox_driver);

MODULE_AUTHOR("Tudor Ambarus <tudor.ambarus@linaro.org>");
MODULE_DESCRIPTION("Samsung Exynos mailbox driver");
MODULE_LICENSE("GPL");
