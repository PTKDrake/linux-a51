// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 9610 cellular modem ("Shannon 337"): load, start and message link.
 *
 * Based on drivers/misc/modem_v1/{modem_ctrl_ss310ap,link_device_shmem,
 * link_device_memory_sbd,modem_io_device}.c, drivers/misc/mcu_ipc/{mcu_ipc,
 * shm_ipc}.c and cal-if/{pmucal_cp.c,exynos9610/pmucal_cp_exynos9610.h} from
 * github.com/map220v/kernel_samsung_a51-linux at 9941c7a0f25c.
 * Copyright (C) 2010-2018 Samsung Electronics.
 *
 * The modem is a processor of its own inside the SoC. It runs Samsung's
 * signed firmware from a piece of the main memory: we copy the image there,
 * the secure world checks it and locks the memory away, and the modem starts.
 * Then both sides talk through rings in a shared window and a mailbox.
 *
 * Changed from the original: the image is loaded here and not by a daemon, on
 * the remoteproc framework, and one driver does the work of four layers.
 *
 * The settings and calibration of the radio (NV) belong to the one phone they
 * were made on. They are read from nv_data.bin next to the image, which user
 * space points at the phone's own copy. Without them the modem would transmit
 * uncalibrated, so then it is not started. It starts only on request, through
 * the state file of remoteproc.
 */
#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kfifo.h>
#include <linux/mfd/syscon.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/regmap.h>
#include <linux/remoteproc.h>
#include <linux/skbuff.h>
#include <linux/smp.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>

/* The modem's memory: its own part, then the window shared with us */
#define MODEM_VIEW		0x40000000	/* where it sees the start */
#define IPC_OFFSET		0x08000000
#define IPC_SIZE		SZ_8M

/* Shared window while booting: one ring of bytes per direction */
#define IPC_MAGIC		0x00
#define   MAGIC_BOOT		0x424f4f54
#define   MAGIC_IPC		0xaa
#define IPC_ACCESS		0x04
#define FMT_HEADS		0x08
#define RAW_TX_HEAD		0x18
#define RAW_TX_TAIL		0x1c
#define RAW_RX_HEAD		0x20
#define RAW_RX_TAIL		0x24
#define CLOCK_TABLE		0x28
#define ETDAC_OTP		0x7f8
#define RAW_TX_BUF		0x3000
#define RAW_TX_SIZE		2084864
#define RAW_RX_BUF		0x200000
#define RAW_RX_SIZE		SZ_2M

/* Shared window afterwards: a table of rings, their slots, the buffers */
#define SBD_DESC		0x800
#define SBD_BUFFERS		0x10000
#define SBD_MAX_CHANNELS	32

/* Mailbox. Interrupts to us are in the high half of the "0" registers. */
#define MCUCTLR			0x00
#define INTCR0			0x0c
#define INTSR0			0x14
#define INTGR1			0x1c
#define INTCR1			0x20
#define ISSR(n)			(0x80 + 4 * (n))
#define ISSR_COUNT		64

#define ISSR_TO_MODEM		0
#define ISSR_FROM_MODEM		1
#define ISSR_AP_STATUS		2
#define   AP_STATUS_READY	BIT(1)
#define   AP_STATUS_ACTIVE	BIT(5)
#define   AP_STATUS_BOARD	GENMASK(13, 6)
#define   AP_STATUS_SIMS	GENMASK(15, 14)
#define ISSR_CP_STATUS		3
#define   CP_STATUS_STATE	GENMASK(4, 1)
#define   CP_STATUS_ACTIVE	BIT(5)

#define TO_MODEM_MSG		BIT(0)
#define TO_MODEM_WAKEUP		BIT(1)
#define FROM_MODEM_MSG		BIT(16)
#define FROM_MODEM_ACTIVE	BIT(19)

/* Messages in the mailbox */
#define MSG_VALID		BIT(7)
#define MSG_CMD			BIT(6)
#define MSG_CMD_MASK		0x3f
#define MSG_SEND_DATA		BIT(0)
#define CMD_INIT_START		0x01
#define CMD_INIT_END		0x02
#define CMD_CRASH_RESET		0x07
#define CMD_PHONE_START		0x08
#define CMD_CRASH_EXIT		0x09
#define CMD_NV_REBUILDING	0x0b
#define CMD_PIF_INIT_DONE	0x0d
#define CMD_SILENT_NV_REBUILD	0x0e

/* PMU; the two control registers belong to the secure world */
#define   CTRL_RESET_SET	BIT(0)
#define   CTRL_START		BIT(0)
#define   CTRL_SWEEPER_BYPASS	BIT(16)
#define   CTRL_NO_POWER_DOWN	BIT(17)
#define   CTRL_MASK_PWR_REQ	BIT(18)
#define   CTRL_MASK_TCXO_REQ	BIT(20)
#define CENTRAL_SEQ_CFG		0x0280
#define CENTRAL_SEQ_STATUS	0x0284
#define RESET_SEQ_STATUS	0x0504
#define RESET_AHEAD		0x1320
#define CLEANY_BUS		0x1324
#define LOGIC_RESET		0x1328
#define TCXO_GATE		0x132c
#define DISABLE_ISO		0x1330
#define RESET_ISO		0x1334
#define DUMP_PC			0x1338
#define CLEANY_BUS_CFG		0x3920
#define CLEANY_BUS_STATUS	0x3924
#define SHARED_PWR_REQ		0x8004

#define SMC_CP			0x82000700
#define   CP_BOOT		0
#define   CP_REINIT		2
#define   CP_READ_CTRL		3
#define   CP_WRITE_CTRL		4
#define   CP_NOT_WORKING	11
#define SMC_SSS_CLOCK		0x82001011

enum { CTRL_S, CTRL_NS };

/* Link header of a frame */
#define FRAME_START		0xf8
#define FRAME_PADDED		BIT(2)
#define FRAME_EXT_MASK		GENMASK(1, 0)
#define   FRAME_EXT_LEN		2
#define   FRAME_MULTI		3
#define FRAME_MORE		BIT(7)
#define FRAME_HEADER		4
#define FRAME_MAX		SZ_1M

#define CH_BOOT			0xd7
#define RXQ_MAX			1024

struct toc_entry {
	char name[12];
	__le32 file_offset;
	__le32 mem_offset;
	__le32 size;
	__le32 crc;
	__le32 count;
} __packed;

struct sbd_ring_desc {
	__le16 ch;
	__le16 reserved;
	__le16 direction;
	__le16 signaling;
	__le32 sig_mask;
	__le16 length;
	__le16 id;
	__le16 buff_size;
	__le16 payload_offset;
} __packed;

struct sbd_global {
	__le32 version;
	__le32 num_channels;
	__le32 pointers;
	struct {
		__le32 ul_ring, ul_slots, dl_ring, dl_slots;
	} __packed ch[SBD_MAX_CHANNELS];
	struct sbd_ring_desc ring[SBD_MAX_CHANNELS][2];
} __packed;
static_assert(sizeof(struct sbd_global) == 1804);

enum { UL, DL };

/* The modem expects exactly these, in this order */
static const struct modem_channel_info {
	const char *name;		/* NULL: network data, not carried yet */
	u8 ch;
	u16 len[2];
	u16 size[2];
} modem_channels[] = {
	{ "umts_cass",	 35,  { 16, 16 },    { 2048, 2048 } },
	{ "umts_ipc0",	 235, { 16, 32 },    { 4096, 4096 } },
	{ "umts_ipc1",	 236, { 16, 32 },    { 4096, 4096 } },
	{ "umts_rfs0",	 245, { 16, 512 },   { 2048, 2048 } },
	{ "umts_csd",	 1,   { 32, 64 },    { 2048, 2048 } },
	{ "umts_router", 25,  { 16, 16 },    { 2048, 2048 } },
	{ "umts_dm0",	 28,  { 16, 128 },   { 2048, 2048 } },
	{ NULL,		 10,  { 256, 256 },  { 2048, 2048 } },
	{ NULL,		 11,  { 512, 1024 }, { 2048, 2048 } },
};
#define NUM_CHANNELS		ARRAY_SIZE(modem_channels)
#define CHANNEL_IPC0		1
#define CHANNEL_RFS0		3

enum modem_state { MODEM_OFFLINE, MODEM_BOOTING, MODEM_ONLINE, MODEM_CRASHED };

struct modem_ring {
	u16 len, size;
	__le16 *rp, *wp;
	__le32 *lengths;
	u8 *buffers;
};

struct modem_channel {
	struct exynos9610_modem *modem;
	const struct modem_channel_info *info;
	struct modem_ring ring[2];
	struct miscdevice misc;
	struct mutex tx_lock;
	struct sk_buff_head rxq;
	struct sk_buff *partial;	/* a frame in several buffers */
	u32 missing;
	wait_queue_head_t wq;
	int users;			/* under modem->lock */
};

struct exynos9610_modem {
	struct device *dev;
	struct rproc *rproc;
	struct regmap *pmu;
	struct acpm_handle *acpm;
	void __iomem *mbox, *start_reg, *otp;
	phys_addr_t mem;
	void *ipc;
	struct debugfs_blob_wrapper ipc_blob;
	int wdt_irq;
	u32 board_rev, sims;

	struct mutex lock;		/* state of the link and users */
	spinlock_t msg_lock;		/* one message at a time */
	enum modem_state state;
	bool ran, linked, init_end;
	u32 boot_answer;
	struct completion boot_msg, phone_start;
	DECLARE_KFIFO(cmds, u8, 32);
	struct modem_channel ch[NUM_CHANNELS];
};

static u32 ipc_read(struct exynos9610_modem *modem, u32 reg)
{
	return le32_to_cpu(READ_ONCE(*(__le32 *)(modem->ipc + reg)));
}

static void ipc_write(struct exynos9610_modem *modem, u32 reg, u32 val)
{
	WRITE_ONCE(*(__le32 *)(modem->ipc + reg), cpu_to_le32(val));
}

static void modem_send_msg(struct exynos9610_modem *modem, u32 msg)
{
	guard(spinlock_irqsave)(&modem->msg_lock);
	dma_wmb();	/* the data before the word about it */
	writel(msg | MSG_VALID, modem->mbox + ISSR(ISSR_TO_MODEM));
	writel(TO_MODEM_MSG, modem->mbox + INTGR1);
}

/* Secure world */

struct modem_smc {
	unsigned long arg[3];
};

static int modem_smc_call(void *data)
{
	struct modem_smc *smc = data;
	struct arm_smccc_res res, clk;

	arm_smccc_smc(SMC_SSS_CLOCK, 0, 0, 0, 0, 0, 0, 0, &clk);
	arm_smccc_smc(SMC_CP, smc->arg[0], smc->arg[1], smc->arg[2], 0, 0, 0, 0, &res);
	arm_smccc_smc(SMC_SSS_CLOCK, 1, 0, 0, 0, 0, 0, 0, &clk);
	return (int)res.a0;
}

/* Checking the image takes 150 ms: like the vendor, not on the first CPU */
static int modem_smc_boot(unsigned long mode, u32 boot_size, u32 main_size)
{
	struct modem_smc smc = { { mode, boot_size, main_size } };
	unsigned int cpu = cpumask_any_but(cpu_online_mask, 0);

	return smp_call_on_cpu(cpu < nr_cpu_ids ? cpu : 0, modem_smc_call, &smc, false);
}

static int modem_ctrl_read(struct exynos9610_modem *modem, int reg, u32 *val)
{
	struct arm_smccc_res res;
	int half;

	*val = 0;
	for (half = 0; half < 2; half++) {
		arm_smccc_smc(SMC_CP, CP_READ_CTRL, half, reg, 0, 0, 0, 0, &res);
		if (res.a0 & 0xffff) {
			dev_err(modem->dev, "control register not readable: %#lx\n", res.a0);
			return -EIO;
		}
		*val |= ((u32)res.a0 >> 16) << (16 * half);
	}
	return 0;
}

static int modem_ctrl_set(struct exynos9610_modem *modem, int reg, u32 mask, u32 val)
{
	struct arm_smccc_res res;
	u32 old;
	int ret;

	ret = modem_ctrl_read(modem, reg, &old);
	if (ret)
		return ret;
	arm_smccc_smc(SMC_CP, CP_WRITE_CTRL, (old & ~mask) | val, reg, 0, 0, 0, 0, &res);
	if ((int)res.a0 > 0) {
		dev_err(modem->dev, "control register not writable: %#lx\n", res.a0);
		return -EIO;
	}
	return 0;
}

/* Power and reset */

static int modem_pmu_wait(struct exynos9610_modem *modem, u32 reg, u32 mask, u32 want)
{
	u32 val = 0;
	int ret;

	ret = regmap_read_poll_timeout(modem->pmu, reg, val, (val & mask) == want,
				       10, 200 * USEC_PER_MSEC);
	if (ret)
		dev_err(modem->dev, "PMU %#x is %#x, not %#x/%#x\n", reg, val, want, mask);
	return ret;
}

static int modem_power_on(struct exynos9610_modem *modem)
{
	u32 status;
	int ret;

	ret = regmap_read(modem->pmu, RESET_SEQ_STATUS, &status);
	if (ret)
		return ret;
	dev_dbg(modem->dev, "sequencer %#x\n", status);
	if (status & 7)
		return 0;

	ret = modem_ctrl_set(modem, CTRL_NS, CTRL_MASK_PWR_REQ, CTRL_MASK_PWR_REQ);
	if (!ret)
		ret = modem_ctrl_set(modem, CTRL_S, CTRL_START, CTRL_START);
	if (!ret)
		ret = modem_pmu_wait(modem, RESET_SEQ_STATUS, 7, 5);
	if (!ret)
		ret = modem_pmu_wait(modem, SHARED_PWR_REQ, BIT(0), BIT(0));
	if (!ret)
		ret = modem_ctrl_set(modem, CTRL_NS, CTRL_MASK_TCXO_REQ, 0);
	if (!ret)
		ret = modem_ctrl_set(modem, CTRL_NS, CTRL_MASK_PWR_REQ, 0);
	return ret;
}

static int modem_reset(struct exynos9610_modem *modem)
{
	u32 keep = CTRL_MASK_TCXO_REQ | CTRL_MASK_PWR_REQ | CTRL_NO_POWER_DOWN;
	int ret;

	writel(TO_MODEM_WAKEUP, modem->mbox + INTGR1);
	usleep_range(5000, 6000);

	ret = modem_ctrl_set(modem, CTRL_NS, keep, keep);
	if (ret)
		return ret;
	regmap_update_bits(modem->pmu, CENTRAL_SEQ_CFG, BIT(16), 0);
	regmap_update_bits(modem->pmu, RESET_AHEAD, 3, 0);
	regmap_update_bits(modem->pmu, CLEANY_BUS, 1, 0);
	regmap_update_bits(modem->pmu, LOGIC_RESET, 3, 0);
	regmap_update_bits(modem->pmu, TCXO_GATE, 1, 0);
	regmap_update_bits(modem->pmu, DISABLE_ISO, 1, 1);
	regmap_update_bits(modem->pmu, RESET_ISO, 1, 0);
	regmap_update_bits(modem->pmu, DUMP_PC, 1, 0);
	ret = modem_ctrl_set(modem, CTRL_NS, CTRL_RESET_SET, CTRL_RESET_SET);
	if (ret)
		return ret;
	usleep_range(4000, 5000);
	ret = modem_pmu_wait(modem, CENTRAL_SEQ_STATUS, 0xff << 16, 0x80 << 16);
	if (ret)
		return ret;

	/* out of reset again; it runs only once the start register is set */
	ret = modem_ctrl_set(modem, CTRL_NS, CTRL_SWEEPER_BYPASS, CTRL_SWEEPER_BYPASS);
	if (!ret)
		ret = modem_ctrl_set(modem, CTRL_NS, CTRL_RESET_SET, 0);
	if (!ret)
		ret = modem_pmu_wait(modem, CENTRAL_SEQ_STATUS, 0xff << 16, 0);
	if (ret)
		return ret;
	regmap_update_bits(modem->pmu, CLEANY_BUS_CFG, 1, 1);
	ret = modem_pmu_wait(modem, CLEANY_BUS_STATUS, 3 << 16, 0);
	if (ret)
		return ret;
	ret = modem_ctrl_set(modem, CTRL_NS, CTRL_SWEEPER_BYPASS, 0);
	if (!ret)
		ret = modem_ctrl_set(modem, CTRL_NS, CTRL_MASK_TCXO_REQ | CTRL_MASK_PWR_REQ, 0);

	writel(readl(modem->mbox + MCUCTLR) | BIT(0), modem->mbox + MCUCTLR);
	udelay(5);
	if (!ret)
		modem->ran = false;
	return ret;
}

/* Image */

static const struct toc_entry *modem_find(const struct firmware *fw, const char *name)
{
	const struct toc_entry *toc = (const void *)fw->data;
	int i;

	for (i = 0; i < 16 && (i + 1) * sizeof(*toc) <= fw->size && toc[i].name[0]; i++)
		if (!strncmp(toc[i].name, name, sizeof(toc[i].name)))
			return &toc[i];
	return NULL;
}

static const char * const modem_parts[] = { "BOOT", "MAIN", "VSS" };

static int modem_sanity_check(struct rproc *rproc, const struct firmware *fw)
{
	const struct toc_entry *e;
	u32 off, mem, size;
	int i;

	if (!modem_find(fw, "TOC"))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(modem_parts); i++) {
		e = modem_find(fw, modem_parts[i]);
		if (!e)
			return -EINVAL;
		off = le32_to_cpu(e->file_offset);
		mem = le32_to_cpu(e->mem_offset);
		size = le32_to_cpu(e->size);
		if (off > fw->size || size > fw->size - off || mem < MODEM_VIEW ||
		    mem - MODEM_VIEW > IPC_OFFSET || size > IPC_OFFSET - (mem - MODEM_VIEW)) {
			dev_err(&rproc->dev, "bad %s in the image\n", modem_parts[i]);
			return -EINVAL;
		}
	}
	return 0;
}

/* The radio's data, from the directory of the image; to be freed by the caller */
static void *modem_get_nv(struct rproc *rproc, const struct toc_entry *e, size_t *len)
{
	struct exynos9610_modem *modem = rproc->priv;
	const char *base = strrchr(rproc->firmware, '/');
	const struct firmware *fw;
	u32 mem, size;
	char *name;
	void *buf;
	int ret;

	mem = le32_to_cpu(e->mem_offset);
	size = le32_to_cpu(e->size);
	if (!size || mem < MODEM_VIEW || mem - MODEM_VIEW > IPC_OFFSET ||
	    size > IPC_OFFSET - (mem - MODEM_VIEW))
		return ERR_PTR(-EINVAL);

	name = kasprintf(GFP_KERNEL, "%.*snv_data.bin",
			 base ? (int)(base + 1 - rproc->firmware) : 0, rproc->firmware);
	if (!name)
		return ERR_PTR(-ENOMEM);
	buf = kvzalloc(size, GFP_KERNEL);
	if (!buf) {
		kfree(name);
		return ERR_PTR(-ENOMEM);
	}

	/* into our own buffer: such a request is not cached for suspend */
	ret = request_firmware_into_buf(&fw, name, modem->dev, buf, size);
	kfree(name);
	if (!ret) {
		*len = fw->size;
		release_firmware(fw);
		if (!*len)
			ret = -ENODATA;
	}
	if (ret) {
		kvfree_sensitive(buf, size);
		return ERR_PTR(ret);
	}
	return buf;
}

static int modem_load(struct rproc *rproc, const struct firmware *fw)
{
	struct exynos9610_modem *modem = rproc->priv;
	const struct toc_entry *e, *nv_entry;
	size_t nv_len;
	void *mem, *nv;
	int i, ret;

	/* the power controller works for the modem too, and has to be complete */
	ret = acpm_attach_plugins(modem->acpm);
	if (ret)
		return ret;

	nv_entry = modem_find(fw, "NV");
	if (!nv_entry)
		return -EINVAL;
	nv = modem_get_nv(rproc, nv_entry, &nv_len);
	if (IS_ERR(nv)) {
		dev_err(modem->dev, "no calibration data, not starting: %pe\n", nv);
		return PTR_ERR(nv);
	}

	if (modem->ran) {
		ret = modem_reset(modem);
		if (ret)
			goto out;
	}
	ret = modem_power_on(modem);
	if (ret)
		goto out;

	/* give the memory back to us; there is nothing to give the first time */
	ret = modem_smc_boot(CP_REINIT, 0, 0);
	if (ret && ret != CP_NOT_WORKING) {
		dev_err(modem->dev, "secure world keeps the memory: %d\n", ret);
		ret = -EIO;
		goto out;
	}

	/* mapped only for the copy: once locked, any access to it is an error */
	mem = memremap(modem->mem, IPC_OFFSET, MEMREMAP_WC);
	if (!mem) {
		ret = -ENOMEM;
		goto out;
	}
	memset(mem, 0, IPC_OFFSET);
	for (i = 0; i < ARRAY_SIZE(modem_parts); i++) {
		e = modem_find(fw, modem_parts[i]);
		memcpy(mem + le32_to_cpu(e->mem_offset) - MODEM_VIEW,
		       fw->data + le32_to_cpu(e->file_offset), le32_to_cpu(e->size));
	}
	memcpy(mem + le32_to_cpu(nv_entry->mem_offset) - MODEM_VIEW, nv, nv_len);
	wmb();		/* all of it in memory before the secure world reads it */
	memunmap(mem);
	memset(modem->ipc, 0, IPC_SIZE);

	ret = modem_smc_boot(CP_BOOT | modem->mem, le32_to_cpu(modem_find(fw, "BOOT")->size),
			     le32_to_cpu(modem_find(fw, "MAIN")->size));
	if (ret) {
		dev_err(modem->dev, "secure world refused the image: %d\n", ret);
		ret = -EIO;
	}
out:
	kvfree_sensitive(nv, le32_to_cpu(nv_entry->size));
	return ret;
}

/* Link while booting */

static void modem_boot_send(struct exynos9610_modem *modem, u32 cmd)
{
	u8 frame[8] = { FRAME_START | FRAME_PADDED, CH_BOOT, sizeof(frame) };
	u32 head = ipc_read(modem, RAW_TX_HEAD);

	put_unaligned_le32(cmd, frame + FRAME_HEADER);
	memcpy(modem->ipc + RAW_TX_BUF + head, frame, sizeof(frame));
	dma_wmb();	/* the frame before the head that covers it */
	ipc_write(modem, RAW_TX_HEAD, head + sizeof(frame));
}

static void modem_boot_receive(struct exynos9610_modem *modem)
{
	u32 head = ipc_read(modem, RAW_RX_HEAD);
	u32 tail = ipc_read(modem, RAW_RX_TAIL);
	u8 *frame = modem->ipc + RAW_RX_BUF + tail;
	u32 len;

	if (head <= tail || head > RAW_RX_SIZE)
		return;
	dma_rmb();
	dev_dbg(modem->dev, "boot: %*ph\n", (int)min(head - tail, 32u), frame);
	len = head - tail >= FRAME_HEADER ? get_unaligned_le16(frame + 2) : 0;
	if (len >= FRAME_HEADER + 4 && len <= head - tail && frame[1] == CH_BOOT) {
		modem->boot_answer = get_unaligned_le32(frame + FRAME_HEADER);
		complete(&modem->boot_msg);
	}
	ipc_write(modem, RAW_RX_TAIL, head);
}

static int modem_boot_command(struct exynos9610_modem *modem, u32 cmd, u32 want)
{
	reinit_completion(&modem->boot_msg);
	modem_boot_send(modem, cmd);
	if (!wait_for_completion_timeout(&modem->boot_msg, 5 * HZ)) {
		dev_err(modem->dev, "no answer to boot command %#x (taken: %d)\n", cmd,
			ipc_read(modem, RAW_TX_HEAD) == ipc_read(modem, RAW_TX_TAIL));
		return -ETIMEDOUT;
	}
	if (modem->boot_answer != want) {
		dev_err(modem->dev, "boot command %#x: %#x\n", cmd, modem->boot_answer);
		return -EIO;
	}
	return 0;
}

/* Link in operation */

static void modem_link_setup(struct exynos9610_modem *modem)
{
	struct sbd_global *g = modem->ipc + SBD_DESC;
	__le16 *pointers = (void *)(g + 1);
	__le32 *slots = (void *)(pointers + 4 * NUM_CHANNELS);
	u32 buffers = SBD_BUFFERS;
	int i, dir, n;

	memset(g, 0, SBD_BUFFERS - SBD_DESC);
	g->version = cpu_to_le32(1);
	g->num_channels = cpu_to_le32(NUM_CHANNELS);
	g->pointers = cpu_to_le32((void *)pointers - modem->ipc);

	for (i = 0; i < NUM_CHANNELS; i++) {
		const struct modem_channel_info *info = &modem_channels[i];

		for (dir = UL; dir <= DL; dir++) {
			struct sbd_ring_desc *desc = &g->ring[i][dir];
			struct modem_ring *ring = &modem->ch[i].ring[dir];
			__le32 ring_offset = cpu_to_le32((void *)desc - modem->ipc);
			__le32 slot_offset = cpu_to_le32((void *)slots - modem->ipc);

			desc->ch = cpu_to_le16(info->ch);
			desc->direction = cpu_to_le16(dir);
			desc->signaling = cpu_to_le16(1);
			desc->sig_mask = cpu_to_le32(MSG_VALID | MSG_SEND_DATA);
			desc->length = cpu_to_le16(info->len[dir]);
			desc->id = cpu_to_le16(i);
			desc->buff_size = cpu_to_le16(info->size[dir]);
			if (dir == UL) {
				g->ch[i].ul_ring = ring_offset;
				g->ch[i].ul_slots = slot_offset;
			} else {
				g->ch[i].dl_ring = ring_offset;
				g->ch[i].dl_slots = slot_offset;
			}

			ring->len = info->len[dir];
			ring->size = info->size[dir];
			ring->rp = pointers + 2 * dir * NUM_CHANNELS + i;
			ring->wp = pointers + (2 * dir + 1) * NUM_CHANNELS + i;
			ring->buffers = modem->ipc + buffers;
			for (n = 0; n < ring->len; n++)
				slots[n] = cpu_to_le32(buffers + n * ring->size);
			ring->lengths = slots + ring->len;
			slots += 2 * ring->len;
			buffers += ring->len * ring->size;
		}
	}
	WRITE_ONCE(modem->linked, true);
}

/* Clock steps of this SoC in kHz, which the modem names in its wishes */
static void modem_write_clock_table(struct exynos9610_modem *modem)
{
	static const char names[4][4] = { "CL0", "CL1", "MIF", "INT" };
	static const u8 counts[4] = { 16, 20, 10, 5 };
	static const u32 khz[] = {
		403000, 598000, 702000, 806000, 910000, 1053000, 1118000, 1222000,
		1326000, 1456000, 1534000, 1638000, 1742000, 1846000, 1950000, 2054000,
		728000, 832000, 936000, 1040000, 1144000, 1248000, 1352000, 1456000,
		1508000, 1664000, 1768000, 1898000, 1976000, 2080000, 2184000, 2210000,
		2314000, 2496000, 2600000, 2704000,
		419000, 546000, 676000, 845000, 1014000, 1352000, 1539000, 1794000,
		2002000, 2093000,
		100000, 200000, 400000, 533000, 667000,
	};
	u32 pos = CLOCK_TABLE;
	int i;

	memcpy(modem->ipc + pos, "CT0", 4);
	ipc_write(modem, pos + 4, ARRAY_SIZE(names));
	pos += 8;
	for (i = 0; i < ARRAY_SIZE(names); i++, pos += 8) {
		memcpy(modem->ipc + pos, names[i], 4);
		ipc_write(modem, pos + 4, counts[i]);
	}
	for (i = 0; i < ARRAY_SIZE(khz); i++, pos += 4)
		ipc_write(modem, pos, khz[i]);
}

/* Trim of the modem's converter, burnt into the SoC */
static void modem_write_otp(struct exynos9610_modem *modem)
{
	u32 lo = readl(modem->otp), hi = readl(modem->otp + 4);

	ipc_write(modem, ETDAC_OTP, 0xedac);
	ipc_write(modem, ETDAC_OTP + 4, lo >> 26 | (hi << 6 & 0x3fffffc0));
}

/* The modem goes on once there is someone for its calls and its files */
static void modem_try_init_end(struct exynos9610_modem *modem)
{
	lockdep_assert_held(&modem->lock);
	if (modem->state != MODEM_ONLINE || modem->init_end ||
	    !modem->ch[CHANNEL_IPC0].users || !modem->ch[CHANNEL_RFS0].users)
		return;
	modem_write_clock_table(modem);
	modem_write_otp(modem);
	modem_send_msg(modem, MSG_CMD | CMD_INIT_END);
	modem->init_end = true;
	dev_info(modem->dev, "user space is ready\n");
}

static void modem_crashed(struct exynos9610_modem *modem, const char *why)
{
	int i;

	if (READ_ONCE(modem->state) != MODEM_ONLINE)
		return;
	WRITE_ONCE(modem->state, MODEM_CRASHED);
	dev_err(modem->dev, "the modem stopped (%s)\n", why);
	for (i = 0; i < NUM_CHANNELS; i++)
		wake_up_interruptible(&modem->ch[i].wq);
	rproc_report_crash(modem->rproc, RPROC_FATAL_ERROR);
}

static void modem_command(struct exynos9610_modem *modem, u8 cmd)
{
	dev_dbg(modem->dev, "command %#x\n", cmd);
	switch (cmd) {
	case CMD_INIT_START:
		if (READ_ONCE(modem->state) != MODEM_BOOTING)
			break;
		modem_link_setup(modem);
		modem_send_msg(modem, MSG_CMD | CMD_PIF_INIT_DONE);
		break;
	case CMD_PHONE_START:
		/* repeated until it hears that user space is there */
		if (READ_ONCE(modem->state) == MODEM_ONLINE) {
			if (READ_ONCE(modem->init_end))
				modem_send_msg(modem, MSG_CMD | CMD_INIT_END);
			break;
		}
		ipc_write(modem, IPC_ACCESS, 0);
		ipc_write(modem, IPC_MAGIC, 0);
		memset(modem->ipc + FMT_HEADS, 0, CLOCK_TABLE - FMT_HEADS);
		ipc_write(modem, IPC_MAGIC, MAGIC_IPC);
		ipc_write(modem, IPC_ACCESS, 1);
		complete(&modem->phone_start);
		break;
	case CMD_CRASH_RESET:
		modem_crashed(modem, "reset");
		break;
	case CMD_CRASH_EXIT:
		modem_crashed(modem, "fault");
		break;
	case CMD_NV_REBUILDING:
	case CMD_SILENT_NV_REBUILD:
		dev_info(modem->dev, "the modem makes new settings\n");
		break;
	default:
		dev_warn(modem->dev, "unknown command %#x\n", cmd);
	}
}

/* A buffer holds a frame, or a piece of a longer one */
static void modem_receive_buffer(struct modem_channel *ch, const u8 *data, u32 len)
{
	struct exynos9610_modem *modem = ch->modem;
	u32 total, hdr = FRAME_HEADER;
	bool more = false;

	if (!ch->missing) {
		if (len < FRAME_HEADER + 2 || (data[0] & FRAME_START) != FRAME_START)
			goto bad;
		total = get_unaligned_le16(data + 2);
		if ((data[0] & FRAME_EXT_MASK) == FRAME_EXT_LEN) {
			total = get_unaligned_le32(data + 2);
			hdr = 6;
		} else if ((data[0] & FRAME_EXT_MASK) == FRAME_MULTI) {
			more = data[4] & FRAME_MORE;
			hdr = 5;
		}
		if (total < hdr || total > FRAME_MAX)
			goto bad;
		if (!ch->partial)
			ch->partial = alloc_skb(total, GFP_KERNEL);
		else if (skb_tailroom(ch->partial) < total &&
			 (ch->partial->len + total > FRAME_MAX ||
			  pskb_expand_head(ch->partial, 0, total, GFP_KERNEL)))
			goto bad;
		if (!ch->partial)
			goto bad;
		ch->missing = total - hdr;
		data += hdr;
		len -= hdr;
	}

	len = min(len, ch->missing);
	skb_put_data(ch->partial, data, len);
	ch->missing -= len;
	if (ch->missing || more)
		return;

	if (ch->users && skb_queue_len(&ch->rxq) < RXQ_MAX)
		skb_queue_tail(&ch->rxq, ch->partial);
	else
		kfree_skb(ch->partial);
	ch->partial = NULL;
	return;
bad:
	dev_warn_ratelimited(modem->dev, "%s: bad frame of %u bytes\n", ch->info->name, len);
	kfree_skb(ch->partial);
	ch->partial = NULL;
	ch->missing = 0;
}

static void modem_receive(struct exynos9610_modem *modem)
{
	int i;

	for (i = 0; i < NUM_CHANNELS; i++) {
		struct modem_channel *ch = &modem->ch[i];
		struct modem_ring *ring = &ch->ring[DL];
		u16 rp = le16_to_cpu(READ_ONCE(*ring->rp));
		u16 wp = le16_to_cpu(READ_ONCE(*ring->wp));
		u32 len;

		if (rp == wp)
			continue;
		if (rp >= ring->len || wp >= ring->len) {
			dev_err_ratelimited(modem->dev, "ring %d: bad pointers %u %u\n", i, rp, wp);
			continue;
		}
		dma_rmb();	/* the pointer before the data it covers */
		for (; rp != wp; rp = (rp + 1) % ring->len) {
			len = le32_to_cpu(ring->lengths[rp]) & 0xffff;
			if (ch->info->name && len <= ring->size)
				modem_receive_buffer(ch, ring->buffers + rp * ring->size, len);
		}
		dma_mb();	/* done with the data before the room is given back */
		WRITE_ONCE(*ring->rp, cpu_to_le16(rp));
		wake_up_interruptible(&ch->wq);
	}
}

static irqreturn_t modem_mbox_isr(int irq, void *data)
{
	struct exynos9610_modem *modem = data;
	u32 stat = readl(modem->mbox + INTSR0) & 0xffff0000;
	u32 msg;

	if (!stat)
		return IRQ_NONE;
	writel(stat, modem->mbox + INTCR0);

	if (stat & FROM_MODEM_MSG) {
		msg = readl(modem->mbox + ISSR(ISSR_FROM_MODEM));
		if ((msg & (MSG_VALID | MSG_CMD)) == (MSG_VALID | MSG_CMD))
			kfifo_put(&modem->cmds, msg & MSG_CMD_MASK);
	}
	/* the rest are wishes for clocks and wake locks */
	return stat & (FROM_MODEM_MSG | FROM_MODEM_ACTIVE) ? IRQ_WAKE_THREAD : IRQ_HANDLED;
}

static irqreturn_t modem_mbox_thread(int irq, void *data)
{
	struct exynos9610_modem *modem = data;
	u8 cmd;

	while (kfifo_get(&modem->cmds, &cmd))
		modem_command(modem, cmd);

	switch (READ_ONCE(modem->state)) {
	case MODEM_BOOTING:
		if (!READ_ONCE(modem->linked))
			modem_boot_receive(modem);
		break;
	case MODEM_ONLINE:
		if (!(readl(modem->mbox + ISSR(ISSR_CP_STATUS)) & CP_STATUS_ACTIVE))
			dev_dbg(modem->dev, "not active\n");
		modem_receive(modem);
		break;
	default:
		break;
	}
	return IRQ_HANDLED;
}

static irqreturn_t modem_wdt_isr(int irq, void *data)
{
	struct exynos9610_modem *modem = data;

	disable_irq_nosync(irq);
	modem_crashed(modem, "watchdog");
	return IRQ_HANDLED;
}

/* Start and stop */

static int modem_boot(struct exynos9610_modem *modem)
{
	u32 val, status;
	int i, ret;

	for (i = 0; i < ISSR_COUNT; i++)
		writel(0, modem->mbox + ISSR(i));
	writel(0xffff0000, modem->mbox + INTCR0);
	writel(0xffff, modem->mbox + INTCR1);
	val = AP_STATUS_ACTIVE | FIELD_PREP(AP_STATUS_BOARD, modem->board_rev) |
	      FIELD_PREP(AP_STATUS_SIMS, modem->sims - 1);
	writel(val, modem->mbox + ISSR(ISSR_AP_STATUS));

	modem->ran = true;
	writel(1, modem->start_reg);
	msleep(300);
	ret = readl_poll_timeout(modem->mbox + ISSR(ISSR_CP_STATUS), status,
				 status & CP_STATUS_STATE, 10000, 2 * USEC_PER_SEC);
	if (ret) {
		dev_err(modem->dev, "the modem does not start\n");
		return ret;
	}

	memset(modem->ipc + FMT_HEADS, 0, CLOCK_TABLE - FMT_HEADS);
	ipc_write(modem, IPC_MAGIC, MAGIC_BOOT);
	wmb();		/* the rings before the word that they are there */
	writel(val | AP_STATUS_READY, modem->mbox + ISSR(ISSR_AP_STATUS));

	ret = modem_boot_command(modem, 0x900d, 0xa00d);
	if (!ret)
		ret = modem_boot_command(modem, 0x9f00, 0xaf00);
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&modem->phone_start, 20 * HZ)) {
		dev_err(modem->dev, "the firmware does not report (link set up: %d)\n",
			modem->linked);
		return -ETIMEDOUT;
	}
	return 0;
}

static void modem_clear_queues(struct exynos9610_modem *modem)
{
	int i;

	for (i = 0; i < NUM_CHANNELS; i++) {
		struct modem_channel *ch = &modem->ch[i];

		mutex_lock(&ch->tx_lock);	/* wait for writers */
		mutex_unlock(&ch->tx_lock);
		skb_queue_purge(&ch->rxq);
		kfree_skb(ch->partial);
		ch->partial = NULL;
		ch->missing = 0;
		wake_up_interruptible(&ch->wq);
	}
}

static int modem_start(struct rproc *rproc)
{
	struct exynos9610_modem *modem = rproc->priv;
	int ret;

	kfifo_reset(&modem->cmds);
	reinit_completion(&modem->phone_start);
	modem->linked = false;
	modem->init_end = false;
	WRITE_ONCE(modem->state, MODEM_BOOTING);
	ret = modem_boot(modem);

	scoped_guard(mutex, &modem->lock) {
		WRITE_ONCE(modem->state, ret ? MODEM_OFFLINE : MODEM_ONLINE);
		if (!ret) {
			enable_irq(modem->wdt_irq);
			modem_try_init_end(modem);
		}
	}
	if (ret)
		modem_reset(modem);
	return ret;
}

static int modem_stop(struct rproc *rproc)
{
	struct exynos9610_modem *modem = rproc->priv;
	enum modem_state was;
	int ret;

	scoped_guard(mutex, &modem->lock) {
		was = modem->state;
		WRITE_ONCE(modem->state, MODEM_OFFLINE);
	}
	if (was == MODEM_ONLINE || was == MODEM_CRASHED)
		disable_irq(modem->wdt_irq);
	ret = modem_reset(modem);
	modem_clear_queues(modem);
	return ret;
}

static const struct rproc_ops modem_rproc_ops = {
	.sanity_check = modem_sanity_check,
	.load = modem_load,
	.start = modem_start,
	.stop = modem_stop,
};

/* One device per channel, one frame per read() and write() */

static struct modem_channel *to_channel(struct file *file)
{
	return container_of(file->private_data, struct modem_channel, misc);
}

static int modem_dev_open(struct inode *inode, struct file *file)
{
	struct modem_channel *ch = to_channel(file);

	guard(mutex)(&ch->modem->lock);
	ch->users++;
	modem_try_init_end(ch->modem);
	return 0;
}

static int modem_dev_release(struct inode *inode, struct file *file)
{
	struct modem_channel *ch = to_channel(file);

	guard(mutex)(&ch->modem->lock);
	if (!--ch->users)
		skb_queue_purge(&ch->rxq);
	return 0;
}

static __poll_t modem_dev_poll(struct file *file, struct poll_table_struct *wait)
{
	struct modem_channel *ch = to_channel(file);
	__poll_t mask = 0;

	poll_wait(file, &ch->wq, wait);
	if (!skb_queue_empty(&ch->rxq))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (READ_ONCE(ch->modem->state) == MODEM_ONLINE)
		mask |= EPOLLOUT | EPOLLWRNORM;
	else
		mask |= EPOLLHUP;
	return mask;
}

static ssize_t modem_dev_read(struct file *file, char __user *buf, size_t count, loff_t *pos)
{
	struct modem_channel *ch = to_channel(file);
	struct sk_buff *skb;
	size_t len;
	int ret;

	while (!(skb = skb_dequeue(&ch->rxq))) {
		if (READ_ONCE(ch->modem->state) != MODEM_ONLINE)
			return -ENODEV;
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(ch->wq, !skb_queue_empty(&ch->rxq) ||
					READ_ONCE(ch->modem->state) != MODEM_ONLINE);
		if (ret)
			return ret;
	}
	len = min_t(size_t, skb->len, count);
	if (copy_to_user(buf, skb->data, len)) {
		kfree_skb(skb);
		return -EFAULT;
	}
	if (skb->len > len) {
		skb_pull(skb, len);
		skb_queue_head(&ch->rxq, skb);
	} else {
		consume_skb(skb);
	}
	return len;
}

static bool modem_ring_full(struct modem_ring *ring, u16 wp)
{
	return (wp + 1) % ring->len == le16_to_cpu(READ_ONCE(*ring->rp));
}

static ssize_t modem_dev_write(struct file *file, const char __user *buf, size_t count,
			       loff_t *pos)
{
	struct modem_channel *ch = to_channel(file);
	struct exynos9610_modem *modem = ch->modem;
	struct modem_ring *ring = &ch->ring[UL];
	u32 len = FRAME_HEADER + count;
	u8 *frame;
	bool full;
	u16 wp;

	if (!count)
		return -EINVAL;
	if (count > ch->info->size[UL] - FRAME_HEADER)
		return -EMSGSIZE;

	guard(mutex)(&ch->tx_lock);
	if (READ_ONCE(modem->state) != MODEM_ONLINE)
		return -ENODEV;
	wp = le16_to_cpu(READ_ONCE(*ring->wp));
	if (wp >= ring->len)
		return -EIO;
	if (read_poll_timeout(modem_ring_full, full, !full, 1000, 200 * USEC_PER_MSEC,
			      false, ring, wp))
		return -EBUSY;

	frame = ring->buffers + wp * ring->size;
	if (copy_from_user(frame + FRAME_HEADER, buf, count))
		return -EFAULT;
	frame[0] = FRAME_START;
	frame[1] = ch->info->ch;
	put_unaligned_le16(len, frame + 2);
	ring->lengths[wp] = cpu_to_le32(len);
	dma_wmb();	/* the frame before the pointer that covers it */
	WRITE_ONCE(*ring->wp, cpu_to_le16((wp + 1) % ring->len));
	modem_send_msg(modem, MSG_SEND_DATA);
	return count;
}

static const struct file_operations modem_dev_fops = {
	.owner = THIS_MODULE,
	.open = modem_dev_open,
	.release = modem_dev_release,
	.poll = modem_dev_poll,
	.read = modem_dev_read,
	.write = modem_dev_write,
};

static void modem_misc_deregister(void *misc)
{
	misc_deregister(misc);
}

static void modem_debugfs_remove(void *dir)
{
	debugfs_remove_recursive(dir);
}

static int modem_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos9610_modem *modem;
	struct reserved_mem *rmem;
	struct device_node *np;
	struct dentry *dir;
	struct rproc *rproc;
	const char *fw_name;
	int i, irq, ret;

	ret = of_property_read_string(dev->of_node, "firmware-name", &fw_name);
	if (ret)
		return dev_err_probe(dev, ret, "no firmware name\n");
	rproc = devm_rproc_alloc(dev, "modem", &modem_rproc_ops, fw_name, sizeof(*modem));
	if (!rproc)
		return -ENOMEM;
	rproc->auto_boot = false;
	rproc->recovery_disabled = true;
	modem = rproc->priv;
	modem->dev = dev;
	modem->rproc = rproc;
	mutex_init(&modem->lock);
	spin_lock_init(&modem->msg_lock);
	init_completion(&modem->boot_msg);
	init_completion(&modem->phone_start);
	INIT_KFIFO(modem->cmds);
	platform_set_drvdata(pdev, modem);

	modem->mbox = devm_platform_ioremap_resource_byname(pdev, "mailbox");
	if (IS_ERR(modem->mbox))
		return PTR_ERR(modem->mbox);
	modem->start_reg = devm_platform_ioremap_resource_byname(pdev, "start");
	if (IS_ERR(modem->start_reg))
		return PTR_ERR(modem->start_reg);
	modem->otp = devm_platform_ioremap_resource_byname(pdev, "otp");
	if (IS_ERR(modem->otp))
		return PTR_ERR(modem->otp);
	modem->pmu = syscon_regmap_lookup_by_compatible("samsung,exynos9610-pmu");
	if (IS_ERR(modem->pmu))
		return dev_err_probe(dev, PTR_ERR(modem->pmu), "no PMU\n");
	modem->acpm = devm_acpm_get_by_phandle(dev);
	if (IS_ERR(modem->acpm))
		return dev_err_probe(dev, PTR_ERR(modem->acpm), "no ACPM\n");
	of_property_read_u32(dev->of_node, "samsung,board-revision", &modem->board_rev);
	modem->sims = 1;
	of_property_read_u32(dev->of_node, "samsung,sim-slots", &modem->sims);
	if (!modem->sims || modem->sims > 4)
		return -EINVAL;

	np = of_parse_phandle(dev->of_node, "memory-region", 0);
	rmem = np ? of_reserved_mem_lookup(np) : NULL;
	of_node_put(np);
	if (!rmem || rmem->size < IPC_OFFSET + IPC_SIZE || !IS_ALIGNED(rmem->base, SZ_64K) ||
	    rmem->base > U32_MAX)
		return dev_err_probe(dev, -EINVAL, "no usable reserved memory\n");
	modem->mem = rmem->base;
	modem->ipc = devm_memremap(dev, rmem->base + IPC_OFFSET, IPC_SIZE, MEMREMAP_WC);
	if (IS_ERR(modem->ipc))
		return PTR_ERR(modem->ipc);

	for (i = 0; i < NUM_CHANNELS; i++) {
		struct modem_channel *ch = &modem->ch[i];

		ch->modem = modem;
		ch->info = &modem_channels[i];
		mutex_init(&ch->tx_lock);
		skb_queue_head_init(&ch->rxq);
		init_waitqueue_head(&ch->wq);
		if (!ch->info->name)
			continue;
		ch->misc.minor = MISC_DYNAMIC_MINOR;
		ch->misc.name = ch->info->name;
		ch->misc.fops = &modem_dev_fops;
		ch->misc.parent = dev;
		ret = misc_register(&ch->misc);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, modem_misc_deregister, &ch->misc);
		if (ret)
			return ret;
	}

	modem->wdt_irq = platform_get_irq_byname(pdev, "watchdog");
	if (modem->wdt_irq < 0)
		return modem->wdt_irq;
	ret = devm_request_irq(dev, modem->wdt_irq, modem_wdt_isr, IRQF_NO_AUTOEN,
			       dev_name(dev), modem);
	if (ret)
		return ret;
	irq = platform_get_irq_byname(pdev, "mailbox");
	if (irq < 0)
		return irq;
	ret = devm_request_threaded_irq(dev, irq, modem_mbox_isr, modem_mbox_thread, 0,
					dev_name(dev), modem);
	if (ret)
		return ret;

	/* the modem leaves its log and the reason of a crash in there */
	modem->ipc_blob.data = modem->ipc;
	modem->ipc_blob.size = IPC_SIZE;
	dir = debugfs_create_dir("exynos9610-modem", NULL);
	debugfs_create_blob("shared-memory", 0400, dir, &modem->ipc_blob);
	ret = devm_add_action_or_reset(dev, modem_debugfs_remove, dir);
	if (ret)
		return ret;

	return devm_rproc_add(dev, rproc);
}

/* The next kernel must find the modem quiet */
static void modem_shutdown(struct platform_device *pdev)
{
	struct exynos9610_modem *modem = platform_get_drvdata(pdev);

	if (READ_ONCE(modem->state) != MODEM_OFFLINE)
		rproc_shutdown(modem->rproc);
	if (modem->ran)
		modem_reset(modem);
}

static const struct of_device_id modem_of_match[] = {
	{ .compatible = "samsung,exynos9610-modem" },
	{ }
};
MODULE_DEVICE_TABLE(of, modem_of_match);

static struct platform_driver modem_driver = {
	.probe = modem_probe,
	.shutdown = modem_shutdown,
	.driver = {
		.name = "exynos9610-modem",
		.of_match_table = modem_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(modem_driver);

MODULE_DESCRIPTION("Exynos 9610 cellular modem");
MODULE_LICENSE("GPL");
