// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 9610 ABOX bring-up.
 *
 * Powers DISPAUD through the genpd provider, programs PLL_AUD and the ABOX
 * bus/CPU clocks, brings up the ABOX GIC and IPC mailbox, maps the firmware
 * DRAM, private, SFR and VSS windows through the ABOX SysMMU, and starts the
 * Cortex-A7 firmware.  WLBT can then register its BT SCO shared buffer.
 *
 * This is still a bring-up driver: there is no PCM/RDMA/WDMA path and no
 * ALSA sound card yet.
 *
 * The domain is requested through runtime PM, so a machine that never probes
 * ABOX never touches the DISPAUD PMU registers.  That avoids hanging the
 * whole boot before display init if DISPAUD is left in a bad state by a
 * previous experiment.
 */

#include <linux/bitops.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/gfp.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/memremap.h>
#include <linux/mutex.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define EXYNOS9610_ABOX_BUILD
#include "exynos9610-abox-bt.h"

#define ABOX_VERSION			0x0004
#define ABOX_SYSPOWER_CTRL		0x0010
#define ABOX_SYSPOWER_STATUS		0x0014

#define ABOX_IPC_TX_OFFSET		0x22000
#define ABOX_IPC_TX_ACK_OFFSET		0x222fc
#define ABOX_IPC_RX_OFFSET		0x22300
#define ABOX_IPC_RX_ACK_OFFSET		0x225fc
#define ABOX_BOOTARGS_OFFSET		0x22e00
#define ABOX_SRAM_SIZE			0x35000
#define ABOX_DRAM_SIZE			(SZ_16M + SZ_2M)
#define ABOX_FW_PHYS			0x80000000

#define ABOX_PMU_BASE			0x11860000
#define ABOX_PMU_CLKOUT0		0x0a00
#define ABOX_PMU_CLKOUT_SEL		GENMASK(13, 8)
#define ABOX_PMU_CLKOUT_ENABLE		BIT(0)
#define ABOX_CPU_CONFIGURATION		0x2520
#define ABOX_CPU_STATUS			0x2524
#define ABOX_CPU_OPTION			0x2528
#define ABOX_CPU_LOCAL_PWR_CFG		BIT(0)
#define ABOX_CPU_OPTION_ENABLE_CPU	BIT(15)

/* ABOX GIC (Cortex-A7 GIC-400, non-secure) */
#define GIC_DIST_CTRL			0x000
#define GIC_DIST_ENABLE_SET		0x100
#define GIC_DIST_ISPEND			0x200
#define GIC_DIST_IACTIVE		0x300
#define GIC_DIST_PRI			0x400
#define GIC_CPU_CTRL			0x000
#define GIC_CPU_PRIMASK			0x004
#define GIC_CPU_INTACK			0x00c
#define GIC_CPU_EOI			0x010
#define GIC_CPU_DEACTIVATE		0x1000

#define GIC_DIST_SOFTINT		0x0f00
#define GIC_PRI_MASKED			0xf0

#define ABOX_QCH_CPU			0x3000

/* One IPC mailbox slot is 0x2fc bytes; TX and RX are back to back. */
#define ABOX_IPC_MSG_SIZE		0x2fc
#define IPC_SYSTEM			1
#define IPC_PCMPLAYBACK			2
#define IPC_PCMCAPTURE			3
#define ABOX_BT_SCO_ENABLE		0xd0
#define ABOX_IPC_TIMEOUT_US		10000

#define ABOX_SET_MODE			0x50
#define ABOX_SET_TYPE			0x60
#define ABOX_MODE_NORMAL		0
#define ABOX_TYPE_SPEAKER		1
#define ABOX_TYPE_HEADSET		2

/*
 * Playback path: RDMA2 -> SPUS chain 2 -> SIFS0 -> UAIF2 for the speaker
 * amplifier or UAIF0 for the codec.  Both use the one DMA channel, so only one
 * of them plays at a time.
 */
#define ABOX_PCM_RDMA			2
/* Capture path: UAIF0 (the codec) -> NSRC0 -> SIFM0 -> WDMA1. */
#define ABOX_PCM_WDMA			1
#define ABOX_UAIF_CODEC			0
#define ABOX_UAIF_SPEAKER		2
/* ASoC replaces a DAI id of 0 by the index, so keep it one above the UAIF. */
#define ABOX_DAI_ID(uaif)		((uaif) + 1)

#define PCM_PLTDAI_OPEN			11
#define PCM_PLTDAI_CLOSE		12
#define PCM_PLTDAI_HW_PARAMS		14
#define PCM_PLTDAI_HW_FREE		15
#define PCM_PLTDAI_PREPARE		16
#define PCM_PLTDAI_TRIGGER		17
#define PCM_PLTDAI_POINTER		18
#define PCM_SET_BUFFER			20
#define PCM_PLTDAI_ACK			22
#define WDMA1_BUF_FULL			9
#define RDMA2_BUF_EMPTY			13

/* ABOX SFR */
#define ABOX_ROUTE_CTRL0		0x0040
#define ABOX_ROUTE_UAIF_SPK(id)		(GENMASK(3, 0) << ((id) * 4))
#define ABOX_ROUTE_SIFS0(id)		(1 << ((id) * 4))
#define ABOX_ROUTE_CTRL1		0x0044
#define ABOX_ROUTE_NSRC0		GENMASK(3, 0)
#define ABOX_ROUTE_NSRC_UAIF(id)	(8 + (id))
#define ABOX_SPUS_CTRL0			0x0200
#define ABOX_SPUS_CTRL1			0x0204
#define ABOX_SPUS_MIXP_FORMAT		GENMASK(4, 0)
#define ABOX_SPUM_CTRL0			0x0300
#define ABOX_SPUM_NSRC0_ASRC		BIT(4)
#define ABOX_SPUM_NSRC0_SIFMS		BIT(7)
#define ABOX_UAIF_CTRL0(id)		(0x0500 + (id) * 0x10)
#define ABOX_UAIF_CTRL1(id)		(0x0504 + (id) * 0x10)
#define ABOX_RDMA_CTRL0(id)		(0x1000 + (id) * 0x100)
#define ABOX_RDMA_STATUS(id)		(0x1030 + (id) * 0x100)
#define ABOX_WDMA_STATUS(id)		(0x2030 + (id) * 0x100)
/* The same fields in both: buffer offset and count from there, 16-byte units. */
#define ABOX_RDMA_PROGRESS		BIT(31)
#define ABOX_RDMA_RBUF_OFFSET		GENMASK(27, 16)
#define ABOX_RDMA_RBUF_CNT		GENMASK(12, 0)

#define ABOX_UAIF_MODE_MASTER		BIT(2)
#define ABOX_UAIF_MIC_ENABLE		BIT(1)
#define ABOX_UAIF_SPK_ENABLE		BIT(0)

/* RDMA_STATUS has 12 bits for the offset: a longer buffer's position wraps. */
#define ABOX_PCM_MAX_BUF		SZ_64K

#define ABOX_IOVA_DRAM			0x80000000
#define ABOX_IOVA_RDMA_BUFFER(id)	(0x91000000 + SZ_1M * (id))
#define ABOX_IOVA_WDMA_BUFFER(id)	(0x92000000 + SZ_1M * (id))
#define ABOX_IOVA_PRIVATE		0xe0000000
#define ABOX_IOVA_SFR			0x10000000
#define ABOX_PRIVATE_SIZE		SZ_8M

#define ABOX_IOVA_VSS			0xa0000000
#define ABOX_VSS_PHYS			0xf7900000
#define ABOX_VSS_SIZE			(SZ_4M + SZ_2M + SZ_1M)

/* Mailbox between the Bluetooth part of the radio and the DSP */
#define ABOX_BT_MAILBOX			0x119d0000

/* CMU_TOP */
#define TOP_GATE_DISPAUD_CPU		0x203c
#define TOP_GATE_DISPAUD_AUD		0x2038

/* CMU_DISPAUD */
#define AUD_PLL_LOCKTIME		0x0000
#define AUD_PLL_CON0			0x0160
#define AUD_PLL_CON3			0x016c
#define AUD_MUX_BUS			0x1000
#define AUD_MUX_CPU			0x1004
#define AUD_MUX_CPU_HCH		0x1008
#define AUD_MUX_UAIF(id)		(0x1010 + (id) * 4)
#define AUD_DIV_AUDIF			0x1800
#define AUD_DIV_UAIF(id)		(0x1824 + (id) * 4)
#define AUD_QCH_S_BCLK(id)		(0x3018 + (id) * 4)
#define AUD_DIV_BUS			0x1808
#define AUD_DIV_CPU			0x180c
#define AUD_DIV_CPU_ACLK		0x1810
#define AUD_DIV_CPU_PCLKDBG		0x1814
#define AUD_GATE_BCLK_UAIF(id)		(0x2000 + (id) * 4)
#define AUD_GATE_DISPAUD_OSCCLK		0x201c
#define AUD_GATE_ABOX_ACLK		0x2020
#define AUD_GATE_CCLK_ASB		0x202c
#define AUD_GATE_CCLK_CA7		0x2030
#define AUD_GATE_LHM_AXI		0x2070
#define AUD_GATE_PERI_ACLKM		0x207c
#define AUD_GATE_PERI_PCLK		0x2080
#define AUD_GATE_RSTNSYNC_CPU_ACLK	0x2094
#define AUD_GATE_RSTNSYNC_CPU_CLKIN	0x2098
#define AUD_GATE_RSTNSYNC_CPU_PCLKDBG	0x209c
#define AUD_GATE_RSTNSYNC_AUD		0x20a4
#define AUD_GATE_SYSREG_PCLK		0x20b8
#define AUD_GATE_SMMU_ABOX		0x20b0
#define AUD_GATE_AXI_US		0x203c

#define GATE_ON				BIT(21)

#define AUD_PLL_ENABLE			BIT(31)
#define AUD_PLL_STABLE			BIT(29)
#define AUD_PLL_M			45
#define AUD_PLL_P			1
#define AUD_PLL_S			0
#define AUD_PLL_K			24319

struct exynos9610_abox_ipc_system {
	u32 msgtype;
	s32 param1;
	s32 param2;
	s32 param3;
	u8 bundle[740];
};

struct exynos9610_abox_ipc {
	u32 ipcid;
	u32 task_id;
	struct exynos9610_abox_ipc_system system;
};

static_assert(sizeof(struct exynos9610_abox_ipc) == ABOX_IPC_MSG_SIZE);
static_assert(sizeof(struct scsc_bt_audio_abox) == 0x4100);

struct exynos9610_abox;

/* One direction of the PCM, indexed by SNDRV_PCM_STREAM_*. */
struct abox_stream {
	struct exynos9610_abox *abox;
	struct snd_pcm_substream *substream;
	u64 hw_ptr;
	u32 last_period;
	unsigned int poll_ms;
	bool running;
	bool ack_enabled;
	struct delayed_work period_work;
	size_t map_size;
};

struct exynos9610_abox {
	struct device *dev;
	void __iomem *sfr;
	void __iomem *cmu;
	void __iomem *top;
	void __iomem *sram;
	void __iomem *gicd;
	void __iomem *gicc;
	void __iomem *pmu;
	void *dram;
	u32 bootargs_offset;
	const char *bootargs;
	int irq;
	bool irq_requested;
	bool booted;
	struct mutex ipc_lock;
	spinlock_t pcm_lock;
	struct abox_stream pcm[SNDRV_PCM_STREAM_LAST + 1];
	struct iommu_domain *iommu_domain;
	struct page **priv_pages;
	size_t priv_nr_pages;
	size_t priv_size;
	phys_addr_t bt_paddr;
	dma_addr_t bt_iova;
	size_t bt_size;
	u32 bt_ref;
	int bt_active[2];
};

static struct exynos9610_abox *abox_priv;

static bool abox_boot;
module_param(abox_boot, bool, 0644);
MODULE_PARM_DESC(abox_boot, "Download firmware and start the ABOX CPU");

static bool abox_verbose;
module_param(abox_verbose, bool, 0644);
MODULE_PARM_DESC(abox_verbose, "Log every ABOX IPC message");

static void abox_gate(void __iomem *base, u32 off)
{
	writel(GATE_ON, base + off);
}

static void abox_set_div(void __iomem *base, u32 off, unsigned int div,
			 unsigned int width)
{
	u32 val = readl(base + off);

	val &= ~GENMASK(width - 1, 0);
	val |= (div - 1) & GENMASK(width - 1, 0);
	writel(val, base + off);
}

static void abox_set_mux(void __iomem *base, u32 off, unsigned int parent)
{
	u32 val = readl(base + off);

	val &= ~BIT(0);
	val |= parent & BIT(0);
	writel(val, base + off);
}

static int abox_setup_pll(struct exynos9610_abox *abox)
{
	u32 con0;
	int i;

	con0 = readl(abox->cmu + AUD_PLL_CON0);
	if ((con0 & AUD_PLL_ENABLE) && (con0 & AUD_PLL_STABLE) &&
	    ((con0 >> 16) & 0x3ff) == AUD_PLL_M &&
	    ((con0 >> 8) & 0x7) == AUD_PLL_P &&
	    (con0 & 0xf) == AUD_PLL_S) {
		dev_info(abox->dev, "PLL_AUD already locked, CON0=%#x\n", con0);
		return 0;
	}

	writel(150, abox->cmu + AUD_PLL_LOCKTIME);
	writel(AUD_PLL_K, abox->cmu + AUD_PLL_CON3);
	writel((AUD_PLL_M << 16) | (AUD_PLL_P << 8) | AUD_PLL_S,
	       abox->cmu + AUD_PLL_CON0);
	writel((AUD_PLL_M << 16) | (AUD_PLL_P << 8) | AUD_PLL_S |
	       AUD_PLL_ENABLE, abox->cmu + AUD_PLL_CON0);

	for (i = 0; i < 100; i++) {
		con0 = readl(abox->cmu + AUD_PLL_CON0);
		if (con0 & AUD_PLL_STABLE) {
			dev_info(abox->dev, "PLL_AUD locked, CON0=%#x\n", con0);
			return 0;
		}
		udelay(10);
	}

	dev_err(abox->dev, "PLL_AUD did not lock, CON0=%#x\n", con0);
	return -ETIMEDOUT;
}

static void abox_setup_rates(struct exynos9610_abox *abox)
{
	/* 1179.648 MHz PLL -> 1.179 GHz CPU, 294.9 MHz bus/ACLK. */
	abox_set_div(abox->cmu, AUD_DIV_CPU, 1, 4);
	abox_set_div(abox->cmu, AUD_DIV_BUS, 4, 3);
	abox_set_div(abox->cmu, AUD_DIV_AUDIF, 48, 9);
	abox_set_div(abox->cmu, AUD_DIV_CPU_ACLK, 4, 3);
	abox_set_div(abox->cmu, AUD_DIV_CPU_PCLKDBG, 8, 3);

	abox_set_mux(abox->cmu, AUD_MUX_BUS, 0);
	abox_set_mux(abox->cmu, AUD_MUX_CPU, 0);
	abox_set_mux(abox->cmu, AUD_MUX_CPU_HCH, 0);
}

static void abox_setup_clocks(struct exynos9610_abox *abox)
{
	/* Feed CMU_DISPAUD from CMU_TOP before touching its registers. */
	abox_gate(abox->top, TOP_GATE_DISPAUD_AUD);
	abox_gate(abox->top, TOP_GATE_DISPAUD_CPU);

	/* APB/AXI path to the ABOX register block. */
	abox_gate(abox->cmu, AUD_GATE_DISPAUD_OSCCLK);
	abox_gate(abox->cmu, AUD_GATE_SYSREG_PCLK);
	abox_gate(abox->cmu, AUD_GATE_SMMU_ABOX);
	abox_gate(abox->cmu, AUD_GATE_LHM_AXI);
	abox_gate(abox->cmu, AUD_GATE_AXI_US);
	abox_gate(abox->cmu, AUD_GATE_PERI_ACLKM);
	abox_gate(abox->cmu, AUD_GATE_PERI_PCLK);
	abox_gate(abox->cmu, AUD_GATE_ABOX_ACLK);
	abox_gate(abox->cmu, AUD_GATE_CCLK_ASB);
	abox_gate(abox->cmu, AUD_GATE_CCLK_CA7);
	abox_gate(abox->cmu, AUD_GATE_RSTNSYNC_CPU_ACLK);
	abox_gate(abox->cmu, AUD_GATE_RSTNSYNC_CPU_CLKIN);
	abox_gate(abox->cmu, AUD_GATE_RSTNSYNC_CPU_PCLKDBG);
	abox_gate(abox->cmu, AUD_GATE_RSTNSYNC_AUD);
}

static void abox_gic_init(struct exynos9610_abox *abox)
{
	int i;

	writel(GIC_PRI_MASKED, abox->gicc + GIC_CPU_PRIMASK);
	/* SGIs are enabled through the same ISENABLER0 bank as the PPIs. */
	writel(1, abox->gicd + GIC_DIST_ENABLE_SET);
	writel(0x3, abox->gicd + GIC_DIST_CTRL);
	for (i = 0; i < 40; i++)
		writel(0x10101010, abox->gicd + GIC_DIST_PRI + i * 4);
	/*
	 * The firmware forwards each DMA buffer interrupt to us as an SGI.
	 * Nothing here needs them (the position is polled), and after an
	 * underrun they can come 25000 times a second.  SGIs cannot be disabled
	 * in a GIC-400, so put them at the priority the mask holds back; the
	 * priorities of the SGIs are banked, the firmware keeps its own.
	 */
	writeb(GIC_PRI_MASKED, abox->gicd + GIC_DIST_PRI + WDMA1_BUF_FULL);
	writeb(GIC_PRI_MASKED, abox->gicd + GIC_DIST_PRI + RDMA2_BUF_EMPTY);
	writel(0x3, abox->gicc + GIC_CPU_CTRL);
}

static int abox_send_ipc(struct exynos9610_abox *abox,
			 struct exynos9610_abox_ipc *msg)
{
	void __iomem *tx = abox->sram + ABOX_IPC_TX_OFFSET;
	void __iomem *ack = abox->sram + ABOX_IPC_TX_ACK_OFFSET;
	int ret = 0, i;

	mutex_lock(&abox->ipc_lock);
	if (abox_verbose)
		dev_info(abox->dev,
			 "IPC send type=%#x ack=%#x gicd_ctrl=%#x gicc_ctrl=%#x primask=%#x isen=%#x pend=%#x act=%#x\n",
			 msg->system.msgtype, readl(ack),
			 readl(abox->gicd + GIC_DIST_CTRL),
			 readl(abox->gicc + GIC_CPU_CTRL),
			 readl(abox->gicc + GIC_CPU_PRIMASK),
			 readl(abox->gicd + GIC_DIST_ENABLE_SET),
			 readl(abox->gicd + GIC_DIST_ISPEND),
			 readl(abox->gicd + GIC_DIST_IACTIVE));
	memcpy_toio(tx, msg, sizeof(*msg));
	/* Publish the whole message before the doorbell ack. */
	wmb();
	writel(1, ack);
	/* The vendor passes msg.ipcid as the GIC interrupt number; for a
	 * system message that is IPC_SYSTEM (1), i.e. SGI 1, not SGI 0.
	 */
	writel((1 << 16) | (msg->ipcid & 0xf),
	       abox->gicd + GIC_DIST_SOFTINT);

	for (i = 0; i < ABOX_IPC_TIMEOUT_US; i++) {
		if (!readl(ack))
			break;
		udelay(1);
	}
	if (readl(ack)) {
		dev_warn(abox->dev, "IPC %#x timed out after %d us\n",
			 msg->system.msgtype, i);
		writel(0, ack);
		ret = -ETIMEDOUT;
	}
	mutex_unlock(&abox->ipc_lock);
	return ret;
}

static int abox_bt_sco_set(int dir, bool enable)
{
	struct exynos9610_abox *abox = abox_priv;
	struct exynos9610_abox_ipc msg = { };
	int ret;

	if (!abox || !abox->booted)
		return -ENODEV;
	if (dir < 0 || dir > 1)
		return -EINVAL;
	if (!abox->bt_paddr) {
		dev_warn(abox->dev, "BT SCO buffer is not registered\n");
		return -EIO;
	}

	msg.ipcid = IPC_SYSTEM;
	msg.system.msgtype = ABOX_BT_SCO_ENABLE;
	msg.system.param1 = enable;
	msg.system.param2 = (s32)abox->bt_iova;
	msg.system.param3 = dir;
	ret = abox_send_ipc(abox, &msg);
	if (!ret)
		abox->bt_active[dir] = enable;
	dev_info(abox->dev, "BT SCO %s %s: iova=%#llx ret=%d\n",
		 dir ? "mic" : "spk", enable ? "on" : "off",
		 (unsigned long long)abox->bt_iova, ret);
	return ret;
}

int exynos9610_abox_bt_register(phys_addr_t paddr, size_t size, u32 ref)
{
	struct exynos9610_abox *abox = abox_priv;
	size_t map_size;
	int ret;

	if (!abox || !abox->booted)
		return -ENODEV;
	if (!paddr || size < sizeof(struct scsc_bt_audio_abox))
		return -EINVAL;

	/* HCI open may register the same persistent buffer again. */
	if (abox->bt_size == size && abox->bt_paddr == paddr &&
	    abox->bt_iova == ABOX_IOVA_BLUETOOTH)
		return 0;

	if (abox->bt_size && abox->iommu_domain &&
	    abox->bt_iova == ABOX_IOVA_BLUETOOTH)
		iommu_unmap(abox->iommu_domain, ABOX_IOVA_BLUETOOTH,
			    PAGE_ALIGN(abox->bt_size));

	map_size = PAGE_ALIGN(size);
	if (abox->iommu_domain) {
		ret = iommu_map(abox->iommu_domain, ABOX_IOVA_BLUETOOTH, paddr,
				map_size, IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
		if (ret) {
			dev_err(abox->dev, "cannot map BT SCO buffer: %d\n", ret);
			abox->bt_paddr = 0;
			abox->bt_iova = 0;
			abox->bt_size = 0;
			return ret;
		}
		abox->bt_iova = ABOX_IOVA_BLUETOOTH;
	} else {
		abox->bt_iova = paddr;
	}

	abox->bt_paddr = paddr;
	abox->bt_size = size;
	abox->bt_ref = ref;
	dev_info(abox->dev, "BT SCO buffer: paddr=%pa iova=%#llx size=%zu ref=%#x\n",
		 &paddr, (unsigned long long)abox->bt_iova, size, ref);
	return 0;
}
EXPORT_SYMBOL_GPL(exynos9610_abox_bt_register);

void exynos9610_abox_bt_unregister(void)
{
	struct exynos9610_abox *abox = abox_priv;

	if (!abox)
		return;
	if (abox->iommu_domain && abox->bt_size &&
	    abox->bt_iova == ABOX_IOVA_BLUETOOTH)
		iommu_unmap(abox->iommu_domain, ABOX_IOVA_BLUETOOTH,
			    PAGE_ALIGN(abox->bt_size));
	abox->bt_paddr = 0;
	abox->bt_iova = 0;
	abox->bt_size = 0;
	abox->bt_ref = 0;
	abox->bt_active[0] = 0;
	abox->bt_active[1] = 0;
}
EXPORT_SYMBOL_GPL(exynos9610_abox_bt_unregister);

static int abox_bt_sco_param_set(const char *val,
				 const struct kernel_param *kp)
{
	int dir, enable;

	if (sscanf(val, "%d %d", &dir, &enable) != 2)
		return -EINVAL;
	if (dir < 0 || dir > 1 || enable < 0 || enable > 1)
		return -EINVAL;
	return abox_bt_sco_set(dir, enable);
}

static int abox_bt_sco_param_get(char *buf, const struct kernel_param *kp)
{
	struct exynos9610_abox *abox = abox_priv;

	if (!abox)
		return sysfs_emit(buf, "0 0\n");
	return sysfs_emit(buf, "%d %d\n", abox->bt_active[0],
			  abox->bt_active[1]);
}

static const struct kernel_param_ops abox_bt_sco_param_ops = {
	.set = abox_bt_sco_param_set,
	.get = abox_bt_sco_param_get,
};
module_param_cb(bt_sco, &abox_bt_sco_param_ops, NULL, 0644);
MODULE_PARM_DESC(bt_sco, "Enable ABOX BT SCO: <dir 0=spk 1=mic> <0|1>");
static int abox_pcm_send(struct exynos9610_abox *abox, int dir, u32 msgtype,
			 u32 param1, u32 param2, u32 param3, u32 bundle)
{
	bool playback = dir == SNDRV_PCM_STREAM_PLAYBACK;
	u32 channel = playback ? ABOX_PCM_RDMA : ABOX_PCM_WDMA;
	struct exynos9610_abox_ipc msg = { };

	msg.ipcid = playback ? IPC_PCMPLAYBACK : IPC_PCMCAPTURE;
	msg.task_id = channel;

	/*
	 * A PCM task message is struct IPC_PCMTASK_MSG: msgtype, channel_id,
	 * then the three union words.  Our packed system layout has no explicit
	 * channel_id, so param1 carries it while the caller's three parameters
	 * are shifted down one word.
	 */
	msg.system.msgtype = msgtype;
	msg.system.param1 = channel;
	msg.system.param2 = param1;
	msg.system.param3 = param2;
	memcpy(msg.system.bundle, &param3, sizeof(param3));

	if (abox_verbose)
		dev_info(abox->dev,
			 "PCM IPC %u type=%u ch=%u p=%#x,%#x,%#x\n",
			 msg.ipcid, msgtype, channel, param1, param2, param3);
	return abox_send_ipc(abox, &msg);
}

static int abox_config_send(struct exynos9610_abox *abox, u32 msgtype,
			    u32 param1)
{
	struct exynos9610_abox_ipc msg = { };

	msg.ipcid = IPC_SYSTEM;
	msg.system.msgtype = msgtype;
	msg.system.param1 = param1;
	return abox_send_ipc(abox, &msg);
}

static void abox_audio_power_on(struct exynos9610_abox *abox, unsigned int uaif,
				int dir)
{
	u32 val;

	/* XCLKOUT0: 26 MHz TCXO on gpq0-1, the RT5665's MCLK. */
	val = readl(abox->pmu + ABOX_PMU_CLKOUT0);
	val &= ~ABOX_PMU_CLKOUT_SEL;
	val |= ABOX_PMU_CLKOUT_ENABLE;
	writel(val, abox->pmu + ABOX_PMU_CLKOUT0);

	/* The UAIF's BCLK comes from AUDIF (24.576 MHz), /16 = 1.536 MHz. */
	abox_set_mux(abox->cmu, AUD_MUX_UAIF(uaif), 0);
	abox_set_div(abox->cmu, AUD_DIV_UAIF(uaif), 16, 9);
	abox_gate(abox->cmu, AUD_GATE_BCLK_UAIF(uaif));
	writel(readl(abox->cmu + AUD_QCH_S_BCLK(uaif)) | BIT(0),
	       abox->cmu + AUD_QCH_S_BCLK(uaif));

	if (dir == SNDRV_PCM_STREAM_CAPTURE) {
		/* Straight through, no ASRC. */
		val = readl(abox->sfr + ABOX_ROUTE_CTRL1) & ~ABOX_ROUTE_NSRC0;
		writel(val | FIELD_PREP(ABOX_ROUTE_NSRC0, ABOX_ROUTE_NSRC_UAIF(uaif)),
		       abox->sfr + ABOX_ROUTE_CTRL1);
		val = readl(abox->sfr + ABOX_SPUM_CTRL0);
		writel(val & ~(ABOX_SPUM_NSRC0_ASRC | ABOX_SPUM_NSRC0_SIFMS),
		       abox->sfr + ABOX_SPUM_CTRL0);
		return;
	}

	/*
	 * RDMA2 -> SPUS chain 2 (OUT2=SIFS0, IN2=RDMA) -> SIFS0 -> UAIF, no
	 * ASRC.  Clear the other UAIF's field so that a stale route cannot
	 * keep both interfaces active.
	 */
	writel((readl(abox->sfr + ABOX_ROUTE_CTRL0) &
		~(ABOX_ROUTE_UAIF_SPK(ABOX_UAIF_CODEC) |
		  ABOX_ROUTE_UAIF_SPK(ABOX_UAIF_SPEAKER))) |
	       ABOX_ROUTE_SIFS0(uaif), abox->sfr + ABOX_ROUTE_CTRL0);
	writel((readl(abox->sfr + ABOX_SPUS_CTRL0) &
		~(GENMASK(3, 0) | GENMASK(11, 8))) | (2 << 8),
	       abox->sfr + ABOX_SPUS_CTRL0);
}

static const struct snd_pcm_hardware abox_pcm_hardware = {
	.info = SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000,
	.rate_max = 48000,
	.channels_min = 1,
	.channels_max = 2,
	.buffer_bytes_max = ABOX_PCM_MAX_BUF,
	.period_bytes_min = 256,
	.period_bytes_max = ABOX_PCM_MAX_BUF / 2,
	.periods_min = 2,
	.periods_max = 32,
};

static unsigned int abox_dai_uaif(struct snd_soc_dai *dai)
{
	return dai->id - ABOX_DAI_ID(0);
}

static unsigned int abox_substream_uaif(struct snd_pcm_substream *substream)
{
	return abox_dai_uaif(snd_soc_rtd_to_cpu(snd_soc_substream_to_rtd(substream), 0));
}

static u32 abox_uaif_enable(struct snd_pcm_substream *substream)
{
	return substream->stream == SNDRV_PCM_STREAM_PLAYBACK ?
		ABOX_UAIF_SPK_ENABLE : ABOX_UAIF_MIC_ENABLE;
}

static int abox_pcm_open(struct snd_soc_component *component,
			 struct snd_pcm_substream *substream)
{
	struct exynos9610_abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_stream *st = &abox->pcm[substream->stream];
	unsigned int uaif = abox_substream_uaif(substream);
	unsigned long flags;
	int ret;

	if (!abox->booted)
		return -ENODEV;

	spin_lock_irqsave(&abox->pcm_lock, flags);
	if (st->substream) {
		spin_unlock_irqrestore(&abox->pcm_lock, flags);
		return -EBUSY;
	}
	st->substream = substream;
	spin_unlock_irqrestore(&abox->pcm_lock, flags);

	snd_soc_set_runtime_hwparams(substream, &abox_pcm_hardware);
	WRITE_ONCE(st->running, false);
	WRITE_ONCE(st->ack_enabled, false);
	abox_audio_power_on(abox, uaif, substream->stream);

	ret = abox_config_send(abox, ABOX_SET_MODE, ABOX_MODE_NORMAL);
	if (ret)
		goto err;
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		ret = abox_config_send(abox, ABOX_SET_TYPE,
				       uaif == ABOX_UAIF_SPEAKER ?
				       ABOX_TYPE_SPEAKER : ABOX_TYPE_HEADSET);
		if (ret)
			goto err;
	}
	ret = abox_pcm_send(abox, substream->stream, PCM_PLTDAI_OPEN, 0, 0, 0, 0);
	if (ret)
		goto err;

	/* The firmware may have reset the route registers while opening. */
	abox_audio_power_on(abox, uaif, substream->stream);
	return 0;

err:
	spin_lock_irqsave(&abox->pcm_lock, flags);
	st->substream = NULL;
	spin_unlock_irqrestore(&abox->pcm_lock, flags);
	return ret;
}

static u32 abox_pcm_iova(int dir)
{
	return dir == SNDRV_PCM_STREAM_PLAYBACK ?
		ABOX_IOVA_RDMA_BUFFER(ABOX_PCM_RDMA) :
		ABOX_IOVA_WDMA_BUFFER(ABOX_PCM_WDMA);
}

static void abox_pcm_unmap(struct abox_stream *st, int dir)
{
	struct exynos9610_abox *abox = st->abox;

	if (!st->map_size)
		return;

	if (abox->iommu_domain)
		iommu_unmap(abox->iommu_domain, abox_pcm_iova(dir),
			    st->map_size);
	st->map_size = 0;
}

/* Take the play position from the DMA; it keeps the last one when stopped. */
static u64 abox_pcm_update_position(struct abox_stream *st, int dir)
{
	u32 status = readl(st->abox->sfr + (dir == SNDRV_PCM_STREAM_PLAYBACK ?
					    ABOX_RDMA_STATUS(ABOX_PCM_RDMA) :
					    ABOX_WDMA_STATUS(ABOX_PCM_WDMA)));

	if (status & ABOX_RDMA_PROGRESS)
		WRITE_ONCE(st->hw_ptr,
			   (FIELD_GET(ABOX_RDMA_RBUF_OFFSET, status) +
			    FIELD_GET(ABOX_RDMA_RBUF_CNT, status)) << 4);
	return READ_ONCE(st->hw_ptr);
}

/* Look at the position in @ms, unless the stream has stopped. */
static void abox_pcm_poll(struct abox_stream *st, unsigned int ms)
{
	unsigned long flags;

	spin_lock_irqsave(&st->abox->pcm_lock, flags);
	if (st->running)
		mod_delayed_work(system_highpri_wq, &st->period_work,
				 msecs_to_jiffies(ms));
	spin_unlock_irqrestore(&st->abox->pcm_lock, flags);
}

static void abox_pcm_set_running(struct abox_stream *st, bool running)
{
	unsigned long flags;

	spin_lock_irqsave(&st->abox->pcm_lock, flags);
	st->running = running;
	spin_unlock_irqrestore(&st->abox->pcm_lock, flags);
}

/* The firmware sends no period message on this path: watch the position. */
static void abox_pcm_period_work(struct work_struct *work)
{
	struct abox_stream *st = container_of(to_delayed_work(work),
					      struct abox_stream, period_work);
	struct snd_pcm_substream *substream = st->substream;
	u32 period;

	if (!READ_ONCE(st->running))
		return;

	/*
	 * No spinlock here: on an underrun this stops the stream, which sends
	 * an IPC and sleeps.  The substream stays until close and sync_stop
	 * have waited for this work.
	 */
	period = div_u64(abox_pcm_update_position(st, substream->stream),
			 snd_pcm_lib_period_bytes(substream));
	if (period != st->last_period) {
		st->last_period = period;
		snd_pcm_period_elapsed(substream);
	}

	abox_pcm_poll(st, st->poll_ms);
}

static int abox_pcm_sync_stop(struct snd_soc_component *component,
			      struct snd_pcm_substream *substream)
{
	struct exynos9610_abox *abox = snd_soc_component_get_drvdata(component);

	cancel_delayed_work_sync(&abox->pcm[substream->stream].period_work);
	return 0;
}

static int abox_pcm_close(struct snd_soc_component *component,
			  struct snd_pcm_substream *substream)
{
	struct exynos9610_abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_stream *st = &abox->pcm[substream->stream];
	unsigned long flags;

	abox_pcm_set_running(st, false);
	WRITE_ONCE(st->ack_enabled, false);
	cancel_delayed_work_sync(&st->period_work);
	abox_pcm_send(abox, substream->stream, PCM_PLTDAI_CLOSE, 0, 0, 0, 0);
	abox_pcm_unmap(st, substream->stream);

	spin_lock_irqsave(&abox->pcm_lock, flags);
	st->substream = NULL;
	spin_unlock_irqrestore(&abox->pcm_lock, flags);
	return 0;
}

static int abox_pcm_hw_params(struct snd_soc_component *component,
			      struct snd_pcm_substream *substream,
			      struct snd_pcm_hw_params *params)
{
	struct exynos9610_abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_stream *st = &abox->pcm[substream->stream];
	struct snd_pcm_runtime *runtime = substream->runtime;
	size_t map_size = PAGE_ALIGN(runtime->dma_bytes);
	u32 phyaddr;
	int ret;

	if (!map_size)
		return -EINVAL;

	/*
	 * The firmware does not know the Linux DMA address: downstream maps
	 * each RDMA buffer at a fixed IOVA and passes that to the DSP.  Do the
	 * same, otherwise PCM_SET_BUFFER points at an address the ABOX MMU
	 * cannot see and playback stalls with EIO.  The buffer is only
	 * contiguous in the IOMMU's address space, so go page by page.
	 */
	if (abox->iommu_domain) {
		abox_pcm_unmap(st, substream->stream);
		while (st->map_size < map_size) {
			phys_addr_t phys;

			phys = iommu_iova_to_phys(abox->iommu_domain,
						  runtime->dma_addr +
						  st->map_size);
			ret = phys ? iommu_map(abox->iommu_domain,
					       abox_pcm_iova(substream->stream) +
					       st->map_size,
					       phys, PAGE_SIZE,
					       IOMMU_READ | IOMMU_WRITE,
					       GFP_KERNEL) : -EFAULT;
			if (ret)
				goto err_unmap;
			st->map_size += PAGE_SIZE;
		}
		phyaddr = abox_pcm_iova(substream->stream);
	} else {
		if (upper_32_bits(runtime->dma_addr))
			return -EADDRNOTAVAIL;
		phyaddr = runtime->dma_addr;
	}

	/* struct PCMTASK_SET_BUFFER: phyaddr, period size, period count. */
	ret = abox_pcm_send(abox, substream->stream, PCM_SET_BUFFER, phyaddr,
			    params_period_bytes(params), params_periods(params), 0);
	if (ret)
		goto err_unmap;

	/* struct PCMTASK_HW_PARAMS: sample rate, bit depth, channels. */
	ret = abox_pcm_send(abox, substream->stream, PCM_PLTDAI_HW_PARAMS, params_rate(params),
			    params_width(params), params_channels(params), 0);
	if (ret)
		goto err_unmap;

	return 0;

err_unmap:
	abox_pcm_unmap(st, substream->stream);
	return ret;
}

static int abox_pcm_hw_free(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	struct exynos9610_abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_stream *st = &abox->pcm[substream->stream];
	int ret;

	ret = abox_pcm_send(abox, substream->stream, PCM_PLTDAI_HW_FREE, 0, 0, 0, 0);
	abox_pcm_unmap(st, substream->stream);
	return ret;
}

static int abox_pcm_prepare(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	struct exynos9610_abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_stream *st = &abox->pcm[substream->stream];

	WRITE_ONCE(st->hw_ptr, 0);
	return abox_pcm_send(abox, substream->stream, PCM_PLTDAI_PREPARE, 0, 0, 0, 0);
}

static int abox_pcm_trigger(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream, int cmd)
{
	struct exynos9610_abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_stream *st = &abox->pcm[substream->stream];
	unsigned int uaif = abox_substream_uaif(substream);
	bool start;
	u32 ctrl0;
	int ret;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		start = true;
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		start = false;
		break;
	default:
		return -EINVAL;
	}

	/* struct IPC_PCMTASK_MSG.param.trigger is the first parameter. */
	ret = abox_pcm_send(abox, substream->stream, PCM_PLTDAI_TRIGGER, start ? 1 : 0, 0, 0, 0);

	/*
	 * Only start the clocks here.  They go off in abox_uaif_shutdown(),
	 * when the amplifier is muted: it tears if BCLK stops under it.
	 */
	if (start) {
		ctrl0 = readl(abox->sfr + ABOX_UAIF_CTRL0(uaif));
		writel(ctrl0 | abox_uaif_enable(substream),
		       abox->sfr + ABOX_UAIF_CTRL0(uaif));
	}

	if (start) {
		struct snd_pcm_runtime *runtime = substream->runtime;

		WRITE_ONCE(st->hw_ptr, 0);
		st->last_period = 0;
		/* Twice a period, so that none is missed. */
		st->poll_ms = max(1UL, runtime->period_size * 500 /
					     runtime->rate);
		abox_pcm_set_running(st, true);
		abox_pcm_poll(st, st->poll_ms);
	} else {
		abox_pcm_set_running(st, false);
		cancel_delayed_work(&st->period_work);
	}

	return ret;
}

static snd_pcm_uframes_t abox_pcm_pointer(struct snd_soc_component *component,
					  struct snd_pcm_substream *substream)
{
	struct exynos9610_abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_stream *st = &abox->pcm[substream->stream];
	struct snd_pcm_runtime *runtime = substream->runtime;
	u64 bytes = abox_pcm_update_position(st, substream->stream);
	u64 buffer_bytes = snd_pcm_lib_buffer_bytes(substream);

	if (buffer_bytes)
		bytes %= buffer_bytes;

	return bytes_to_frames(runtime, bytes);
}

static int abox_pcm_ack(struct snd_soc_component *component,
		       struct snd_pcm_substream *substream)
{
	struct exynos9610_abox *abox = snd_soc_component_get_drvdata(component);
	struct abox_stream *st = &abox->pcm[substream->stream];
	struct snd_pcm_runtime *runtime = substream->runtime;
	snd_pcm_uframes_t appl_ofs;

	/* The firmware enables host ACK only through PCM_PLTDAI_ACK. */
	if (!READ_ONCE(st->ack_enabled))
		return 0;

	appl_ofs = runtime->control->appl_ptr % runtime->buffer_size;

	/* struct IPC_PCMTASK_MSG.param.pointer is the first parameter. */
	return abox_pcm_send(abox, substream->stream, PCM_PLTDAI_ACK,
			     frames_to_bytes(runtime, appl_ofs), 0, 0, 0);
}

static int abox_pcm_construct(struct snd_soc_component *component,
			      struct snd_soc_pcm_runtime *rtd)
{
	struct exynos9610_abox *abox = snd_soc_component_get_drvdata(component);

	/* Trigger and ack send an IPC, which sleeps. */
	rtd->pcm->nonatomic = true;
	snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_DEV,
				       abox->dev, ABOX_PCM_MAX_BUF,
				       ABOX_PCM_MAX_BUF);
	return 0;
}

static int abox_uaif_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct exynos9610_abox *abox = snd_soc_component_get_drvdata(dai->component);
	unsigned int uaif = abox_dai_uaif(dai);
	u32 ctrl0;

	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S) {
		dev_err(abox->dev, "unsupported DAI format %#x: only I2S is supported\n",
			fmt);
		return -EINVAL;
	}
	/*
	 * The DAI link has the CPU (ABOX) as bit-clock and frame provider, so
	 * ASoC flips the codec-side CBC_CFC format to CBP_CFP before calling the
	 * CPU DAI.  ABOX always drives BCLK/LRCK in this setup.
	 */
	if ((fmt & SND_SOC_DAIFMT_MASTER_MASK) != SND_SOC_DAIFMT_CBP_CFP) {
		dev_err(abox->dev, "unsupported DAI clocking %#x: CPU must be provider\n",
			fmt);
		return -EINVAL;
	}

	ctrl0 = readl(abox->sfr + ABOX_UAIF_CTRL0(uaif));
	ctrl0 |= ABOX_UAIF_MODE_MASTER;
	writel(ctrl0, abox->sfr + ABOX_UAIF_CTRL0(uaif));
	return 0;
}

static int abox_uaif_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params,
			       struct snd_soc_dai *dai)
{
	struct exynos9610_abox *abox = snd_soc_component_get_drvdata(dai->component);
	unsigned int width = params_width(params);
	unsigned int channels = params_channels(params);
	unsigned int uaif = abox_dai_uaif(dai);
	u32 valid, format, ctrl1;

	if (width != 16 || channels != 2)
		return -EINVAL;

	valid = 0;
	format = (1 << 3) | (channels - 1);
	ctrl1 = (format << 24) |
		BIT(23) |
		((channels - 1) << 18) |
		((width - 1) << 12) |
		(valid << 6) |
		valid;

	writel(ctrl1, abox->sfr + ABOX_UAIF_CTRL1(uaif));

	/* SIFS0 is the mixer's output: silent until it knows the format. */
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		writel((readl(abox->sfr + ABOX_SPUS_CTRL1) &
			~ABOX_SPUS_MIXP_FORMAT) | format,
		       abox->sfr + ABOX_SPUS_CTRL1);
	dev_info(abox->dev, "UAIF%u hw_params: %u Hz, %u ch, %u bit, CTRL1=%#x\n",
		 uaif, params_rate(params), channels, width, ctrl1);
	return 0;
}

/*
 * The codec is powered up after this and before the trigger: give it BCLK and
 * LRCK by then, they click when they start under a running headphone amplifier.
 */
static int abox_uaif_prepare(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct exynos9610_abox *abox = snd_soc_component_get_drvdata(dai->component);
	unsigned int uaif = abox_dai_uaif(dai);

	if (uaif == ABOX_UAIF_CODEC)
		writel(readl(abox->sfr + ABOX_UAIF_CTRL0(uaif)) |
		       abox_uaif_enable(substream), abox->sfr + ABOX_UAIF_CTRL0(uaif));
	return 0;
}

static void abox_uaif_shutdown(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct exynos9610_abox *abox = snd_soc_component_get_drvdata(dai->component);
	unsigned int uaif = abox_dai_uaif(dai);
	u32 ctrl0 = readl(abox->sfr + ABOX_UAIF_CTRL0(uaif));

	writel(ctrl0 & ~abox_uaif_enable(substream),
	       abox->sfr + ABOX_UAIF_CTRL0(uaif));
}

static const struct snd_soc_dai_ops abox_uaif_dai_ops = {
	.prepare = abox_uaif_prepare,
	.shutdown = abox_uaif_shutdown,
	.set_fmt = abox_uaif_set_fmt,
	.hw_params = abox_uaif_hw_params,
};

#define ABOX_UAIF_DAI(uaif, ...)				\
	{							\
		.name = "abox-uaif" #uaif,			\
		.id = ABOX_DAI_ID(uaif),			\
		.playback = {					\
			.stream_name = "UAIF" #uaif " Playback", \
			.channels_min = 2,			\
			.channels_max = 2,			\
			.rates = SNDRV_PCM_RATE_48000,		\
			.rate_min = 48000,			\
			.rate_max = 48000,			\
			.formats = SNDRV_PCM_FMTBIT_S16_LE,	\
		},						\
		.ops = &abox_uaif_dai_ops,			\
		__VA_ARGS__					\
	}

/* The order is the device tree's: <&abox 0> speaker, <&abox 1> codec. */
static struct snd_soc_dai_driver abox_uaif_dais[] = {
	ABOX_UAIF_DAI(2),
	ABOX_UAIF_DAI(0,
		.symmetric_rate = 1,
		.capture = {
			.stream_name = "UAIF0 Capture",
			.channels_min = 2,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_48000,
			.rate_min = 48000,
			.rate_max = 48000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
	),
};

static const struct snd_soc_component_driver abox_component = {
	.name = "exynos9610-abox",
	.pcm_new = abox_pcm_construct,
	.open = abox_pcm_open,
	.close = abox_pcm_close,
	.hw_params = abox_pcm_hw_params,
	.hw_free = abox_pcm_hw_free,
	.prepare = abox_pcm_prepare,
	.trigger = abox_pcm_trigger,
	.sync_stop = abox_pcm_sync_stop,
	.pointer = abox_pcm_pointer,
	.ack = abox_pcm_ack,
};

static irqreturn_t abox_irq(int irq, void *data)
{
	struct exynos9610_abox *abox = data;
	u32 iar, id;
	int n;

	for (n = 0; n < 32; n++) {
		iar = readl(abox->gicc + GIC_CPU_INTACK);
		id = iar & 0x3ff;
		if (id >= 1020)
			break;

		writel(iar, abox->gicc + GIC_CPU_EOI);
		writel(iar, abox->gicc + GIC_CPU_DEACTIVATE);

		/*
		 * The firmware's word on a DMA buffer, not a message in the
		 * mailbox.  Normally masked, see abox_gic_init().
		 */
		if (id == RDMA2_BUF_EMPTY || id == WDMA1_BUF_FULL)
			continue;

		if (id < 16) {
			u32 ipcid = readl(abox->sram + ABOX_IPC_RX_OFFSET);
			u32 msgtype = readl(abox->sram + ABOX_IPC_RX_OFFSET + 8);
			u32 p1 = readl(abox->sram + ABOX_IPC_RX_OFFSET + 12);
			u32 p2 = readl(abox->sram + ABOX_IPC_RX_OFFSET + 16);
			u32 p3 = readl(abox->sram + ABOX_IPC_RX_OFFSET + 20);

			struct abox_stream *st = NULL;
			int dir = id == IPC_PCMCAPTURE ? SNDRV_PCM_STREAM_CAPTURE :
							 SNDRV_PCM_STREAM_PLAYBACK;

			if ((id == IPC_PCMPLAYBACK && p1 == ABOX_PCM_RDMA) ||
			    (id == IPC_PCMCAPTURE && p1 == ABOX_PCM_WDMA))
				st = &abox->pcm[dir];
			if (st && abox_verbose)
				dev_info(abox->dev,
					 "PCM RX type=%u ch=%u param1=%#x param2=%#x param3=%#x\n",
					 msgtype, p1, p2, p3,
					 readl(abox->sram + ABOX_IPC_RX_OFFSET + 24));
			if (st && msgtype == PCM_PLTDAI_ACK) {
				WRITE_ONCE(st->ack_enabled, !!p2);
			} else if (st && msgtype == PCM_PLTDAI_POINTER) {
				u32 pointer = readl(abox->sram +
						    ABOX_IPC_RX_OFFSET + 16);

				if (pointer >= abox_pcm_iova(dir))
					pointer -= abox_pcm_iova(dir);
				WRITE_ONCE(st->hw_ptr, pointer);
				abox_pcm_poll(st, 0);
			} else if (msgtype == 0x3) {
				dev_info(abox->dev,
					 "ABOX boot done: version=%#x string=%#x\n",
					 p1, p3);
			} else if (abox_verbose) {
				dev_info(abox->dev,
					 "ABOX IPC irq=%u id=%u ipcid=%u type=%#x p=%#x,%#x,%#x\n",
					 irq, id, ipcid, msgtype, p1, p2, p3);
			}
			writel(0, abox->sram + ABOX_IPC_RX_ACK_OFFSET);
		} else {
			dev_info(abox->dev, "ABOX GIC irq=%u id=%u\n", irq, id);
		}
	}

	return IRQ_HANDLED;
}

static int abox_iommu_setup(struct exynos9610_abox *abox)
{
	struct iommu_domain *domain;
	size_t i;
	int ret;

	domain = iommu_get_domain_for_dev(abox->dev);
	if (!domain) {
		dev_warn(abox->dev, "no IOMMU domain; ABOX DMA stays physical\n");
		return 0;
	}
	abox->iommu_domain = domain;

	ret = iommu_map(domain, ABOX_IOVA_DRAM, ABOX_FW_PHYS, ABOX_DRAM_SIZE,
			IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
	if (ret) {
		dev_err(abox->dev, "cannot map ABOX firmware DRAM: %d\n", ret);
		return ret;
	}

	abox->priv_size = ABOX_PRIVATE_SIZE;
	abox->priv_nr_pages = abox->priv_size / PAGE_SIZE;
	abox->priv_pages = kcalloc(abox->priv_nr_pages,
				   sizeof(*abox->priv_pages), GFP_KERNEL);
	if (!abox->priv_pages) {
		ret = -ENOMEM;
		goto err_dram;
	}

	for (i = 0; i < abox->priv_nr_pages; i++) {
		struct page *page;

		page = alloc_page(GFP_KERNEL | __GFP_ZERO);
		if (!page) {
			dev_err(abox->dev, "cannot allocate ABOX private page %zu\n", i);
			ret = -ENOMEM;
			goto err_private;
		}
		abox->priv_pages[i] = page;
		ret = iommu_map(domain, ABOX_IOVA_PRIVATE + i * PAGE_SIZE,
				page_to_phys(page), PAGE_SIZE,
				IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
		if (ret) {
			dev_err(abox->dev,
				"cannot map ABOX private page %zu: %d\n", i, ret);
			__free_page(page);
			abox->priv_pages[i] = NULL;
			goto err_private;
		}
	}

	ret = iommu_map(domain, ABOX_IOVA_SFR, ABOX_IOVA_SFR, PAGE_SIZE,
			IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
	if (ret) {
		dev_err(abox->dev, "cannot map ABOX SFR window: %d\n", ret);
		goto err_private;
	}

	ret = iommu_map(domain, ABOX_IOVA_VSS, ABOX_VSS_PHYS, ABOX_VSS_SIZE,
			IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
	if (ret) {
		dev_err(abox->dev, "cannot map ABOX VSS memory: %d\n", ret);
		goto err_sfr;
	}

	/*
	 * The firmware reads the mailbox by its physical address whenever the
	 * radio rings it, call or not.  Without the page that is a SysMMU fault,
	 * which stops the kernel.
	 */
	ret = iommu_map(domain, ABOX_BT_MAILBOX, ABOX_BT_MAILBOX, PAGE_SIZE,
			IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
	if (ret) {
		dev_err(abox->dev, "cannot map the Bluetooth mailbox: %d\n", ret);
		goto err_vss;
	}

	dev_info(abox->dev,
		 "IOMMU: firmware %#x -> %#x, private %#x (%zu pages)\n",
		 ABOX_IOVA_DRAM, ABOX_FW_PHYS, ABOX_IOVA_PRIVATE,
		 abox->priv_nr_pages);
	return 0;

err_vss:
	iommu_unmap(domain, ABOX_IOVA_VSS, ABOX_VSS_SIZE);
err_sfr:
	iommu_unmap(domain, ABOX_IOVA_SFR, PAGE_SIZE);
err_private:
	while (i-- > 0) {
		iommu_unmap(domain, ABOX_IOVA_PRIVATE + i * PAGE_SIZE, PAGE_SIZE);
		__free_page(abox->priv_pages[i]);
		abox->priv_pages[i] = NULL;
	}
	kfree(abox->priv_pages);
	abox->priv_pages = NULL;
	abox->priv_nr_pages = 0;
err_dram:
	iommu_unmap(domain, ABOX_IOVA_DRAM, ABOX_DRAM_SIZE);
	return ret;
}

static void abox_iommu_teardown(struct exynos9610_abox *abox)
{
	size_t i;

	if (!abox->iommu_domain)
		return;
	if (abox->bt_size && abox->bt_iova == ABOX_IOVA_BLUETOOTH)
		iommu_unmap(abox->iommu_domain, ABOX_IOVA_BLUETOOTH,
			    PAGE_ALIGN(abox->bt_size));
	iommu_unmap(abox->iommu_domain, ABOX_BT_MAILBOX, PAGE_SIZE);
	iommu_unmap(abox->iommu_domain, ABOX_IOVA_VSS, ABOX_VSS_SIZE);
	iommu_unmap(abox->iommu_domain, ABOX_IOVA_SFR, PAGE_SIZE);
	for (i = 0; i < abox->priv_nr_pages; i++) {
		if (!abox->priv_pages[i])
			continue;
		iommu_unmap(abox->iommu_domain,
			    ABOX_IOVA_PRIVATE + i * PAGE_SIZE, PAGE_SIZE);
		__free_page(abox->priv_pages[i]);
	}
	kfree(abox->priv_pages);
	abox->priv_pages = NULL;
	abox->priv_nr_pages = 0;
	iommu_unmap(abox->iommu_domain, ABOX_IOVA_DRAM, ABOX_DRAM_SIZE);
	abox->iommu_domain = NULL;
}

static void abox_cpu_power_down(struct exynos9610_abox *abox)
{
	u32 val, status;
	int i;

	val = readl(abox->pmu + ABOX_CPU_CONFIGURATION);
	writel(val & ~ABOX_CPU_LOCAL_PWR_CFG,
	       abox->pmu + ABOX_CPU_CONFIGURATION);
	val = readl(abox->pmu + ABOX_CPU_OPTION);
	writel(val & ~ABOX_CPU_OPTION_ENABLE_CPU,
	       abox->pmu + ABOX_CPU_OPTION);
	for (i = 0; i < 100; i++) {
		status = readl(abox->pmu + ABOX_CPU_STATUS);
		if (!(status & BIT(0)))
			break;
		mdelay(1);
	}
	dev_info(abox->dev, "CPU powered down, STATUS=%#x after %d ms\n",
		 status, i);
}

static int abox_boot_firmware(struct exynos9610_abox *abox)
{
	const struct firmware *sram_fw, *dram_fw;
	char bootargs[SZ_512];
	u32 val, status = 0;
	int i, ret;

	ret = request_firmware(&sram_fw, "calliope_sram.bin", abox->dev);
	if (ret) {
		dev_err(abox->dev, "cannot load calliope_sram.bin: %d\n", ret);
		return ret;
	}
	ret = request_firmware(&dram_fw, "calliope_dram.bin", abox->dev);
	if (ret) {
		dev_err(abox->dev, "cannot load calliope_dram.bin: %d\n", ret);
		release_firmware(sram_fw);
		return ret;
	}

	dev_info(abox->dev, "firmware: sram %zu bytes, dram %zu bytes\n",
		 sram_fw->size, dram_fw->size);
	if (sram_fw->size > ABOX_SRAM_SIZE || dram_fw->size > ABOX_DRAM_SIZE) {
		ret = -EINVAL;
		goto out;
	}

	/*
	 * A previous load may have left the ABOX CPU running.  Power it down
	 * before overwriting SRAM so the new firmware starts from reset.
	 */
	abox_cpu_power_down(abox);

	memcpy_toio(abox->sram, sram_fw->data, sram_fw->size);
	memset_io(abox->sram + sram_fw->size, 0,
		  ABOX_SRAM_SIZE - sram_fw->size);
	memcpy(abox->dram, dram_fw->data, dram_fw->size);
	memset(abox->dram + dram_fw->size, 0, ABOX_DRAM_SIZE - dram_fw->size);

	if (abox->bootargs && abox->bootargs_offset) {
		memset(bootargs, 0, sizeof(bootargs));
		strscpy(bootargs, abox->bootargs, sizeof(bootargs));
		memcpy_toio(abox->sram + abox->bootargs_offset, bootargs,
			    sizeof(bootargs));
		dev_info(abox->dev, "bootargs at SRAM+%#x: %s\n",
			 abox->bootargs_offset, bootargs);
	}

	abox_gic_init(abox);

	if (abox->irq > 0) {
		ret = request_irq(abox->irq, abox_irq, IRQF_TRIGGER_RISING,
				  "exynos9610-abox", abox);
		if (ret) {
			dev_warn(abox->dev, "cannot request ABOX IRQ %d: %d\n",
				 abox->irq, ret);
		} else {
			abox->irq_requested = true;
			dev_info(abox->dev, "ABOX IRQ %d requested\n",
				 abox->irq);
		}
	} else {
		dev_warn(abox->dev, "no ABOX IRQ in DT\n");
	}

	writel(0x3, abox->cmu + ABOX_QCH_CPU);

	writel(1, abox->sfr + ABOX_SYSPOWER_CTRL);
	for (i = 0; i < 100; i++) {
		status = readl(abox->sfr + ABOX_SYSPOWER_STATUS);
		if (status & BIT(0))
			break;
		udelay(10);
	}
	dev_info(abox->dev, "SYSPOWER_STATUS=%#x\n", status);

	val = readl(abox->pmu + ABOX_CPU_CONFIGURATION);
	writel(val | ABOX_CPU_LOCAL_PWR_CFG,
	       abox->pmu + ABOX_CPU_CONFIGURATION);
	val = readl(abox->pmu + ABOX_CPU_OPTION);
	writel(val | ABOX_CPU_OPTION_ENABLE_CPU,
	       abox->pmu + ABOX_CPU_OPTION);

	status = 0;
	for (i = 0; i < 100; i++) {
		status = readl(abox->pmu + ABOX_CPU_STATUS);
		if (status & BIT(0))
			break;
		mdelay(1);
	}
	dev_info(abox->dev, "CPU_STATUS=%#x after %d ms\n", status, i);

	mdelay(100);
	if (abox_verbose)
		for (i = 0; i < 12; i++)
			dev_info(abox->dev, "IPC RX[%02d]=%#010x\n", i,
				 readl(abox->sram + ABOX_IPC_RX_OFFSET + i * 4));

	ret = (status & BIT(0)) ? 0 : -ETIMEDOUT;
out:
	release_firmware(dram_fw);
	release_firmware(sram_fw);
	return ret;
}

static int exynos9610_abox_probe(struct platform_device *pdev)
{
	struct exynos9610_abox *abox;
	u32 version;
	int ret, i;

	abox = devm_kzalloc(&pdev->dev, sizeof(*abox), GFP_KERNEL);
	if (!abox)
		return -ENOMEM;

	abox->dev = &pdev->dev;
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	mutex_init(&abox->ipc_lock);
	spin_lock_init(&abox->pcm_lock);
	for (i = 0; i < ARRAY_SIZE(abox->pcm); i++) {
		abox->pcm[i].abox = abox;
		INIT_DELAYED_WORK(&abox->pcm[i].period_work, abox_pcm_period_work);
	}
	abox->sfr = devm_platform_ioremap_resource_byname(pdev, "sfr");
	if (IS_ERR(abox->sfr))
		return PTR_ERR(abox->sfr);
	abox->cmu = devm_platform_ioremap_resource_byname(pdev, "cmu");
	if (IS_ERR(abox->cmu))
		return PTR_ERR(abox->cmu);
	abox->top = devm_platform_ioremap_resource_byname(pdev, "top");
	if (IS_ERR(abox->top))
		return PTR_ERR(abox->top);
	abox->sram = devm_platform_ioremap_resource_byname(pdev, "sram");
	if (IS_ERR(abox->sram))
		return PTR_ERR(abox->sram);
	abox->gicd = devm_platform_ioremap_resource_byname(pdev, "gicd");
	if (IS_ERR(abox->gicd))
		return PTR_ERR(abox->gicd);
	abox->gicc = devm_platform_ioremap_resource_byname(pdev, "gicc");
	if (IS_ERR(abox->gicc))
		return PTR_ERR(abox->gicc);

	abox->pmu = devm_ioremap(&pdev->dev, ABOX_PMU_BASE, 0x10000);
	if (!abox->pmu)
		return -ENOMEM;

	abox->irq = platform_get_irq(pdev, 0);
	if (abox->irq < 0)
		dev_warn(&pdev->dev, "no ABOX IRQ: %d\n", abox->irq);

	of_property_read_u32(pdev->dev.of_node, "samsung,abox-bootargs-offset",
			      &abox->bootargs_offset);
	of_property_read_string(pdev->dev.of_node, "samsung,abox-bootargs",
				&abox->bootargs);

	platform_set_drvdata(pdev, abox);
	abox_priv = abox;

	pm_runtime_enable(&pdev->dev);
	ret = pm_runtime_get_sync(&pdev->dev);
	if (ret < 0) {
		dev_err(&pdev->dev, "cannot power DISPAUD: %d\n", ret);
		goto err_rpm;
	}

	abox_setup_clocks(abox);

	ret = abox_setup_pll(abox);
	if (ret)
		goto err_put;

	abox_setup_rates(abox);
	abox_audio_power_on(abox, ABOX_UAIF_SPEAKER, SNDRV_PCM_STREAM_PLAYBACK);

	version = readl(abox->sfr + ABOX_VERSION);
	dev_info(&pdev->dev, "ABOX version %#08x\n", version);
	{
		void __iomem *smmu = devm_ioremap(&pdev->dev, 0x14920000, 0x9000);

		if (smmu)
			dev_info(&pdev->dev, "SMMU_ABOX version=%#x ctrl=%#x\n",
				 readl(smmu + 0x34), readl(smmu));
	}
	if (!version || version == 0xffffffff) {
		dev_err(&pdev->dev, "ABOX did not answer\n");
		ret = -ENODEV;
		goto err_put;
	}

	dev_info(&pdev->dev, "SRAM words %#x %#x %#x %#x, GICD=%#x GICC=%#x\n",
		 readl(abox->sram), readl(abox->sram + 4),
		 readl(abox->sram + 8), readl(abox->sram + 12),
		 readl(abox->gicd + GIC_DIST_CTRL),
		 readl(abox->gicc + GIC_CPU_CTRL));

	ret = abox_iommu_setup(abox);
	if (ret)
		goto err_put;

	if (abox_boot) {
		abox->dram = memremap(ABOX_FW_PHYS, ABOX_DRAM_SIZE,
				      MEMREMAP_WC);
		if (!abox->dram) {
			dev_err(&pdev->dev, "cannot map ABOX firmware DRAM\n");
			goto err_put;
		}

		ret = abox_boot_firmware(abox);
		if (ret)
			dev_err(&pdev->dev,
				"ABOX boot did not complete: %d; hardware left running\n",
				ret);
		else
			abox->booted = true;
		ret = 0;
	}

	ret = devm_snd_soc_register_component(&pdev->dev, &abox_component,
					      abox_uaif_dais,
					      ARRAY_SIZE(abox_uaif_dais));
	if (ret) {
		dev_err(&pdev->dev, "cannot register ASoC component: %d\n", ret);
		goto err_put;
	}

	pm_runtime_put(&pdev->dev);
	return 0;

err_put:
	pm_runtime_put(&pdev->dev);
err_rpm:
	pm_runtime_disable(&pdev->dev);
	return ret;
}

static void exynos9610_abox_remove(struct platform_device *pdev)
{
	struct exynos9610_abox *abox = platform_get_drvdata(pdev);
	int i;

	for (i = 0; i < ARRAY_SIZE(abox->pcm); i++) {
		WRITE_ONCE(abox->pcm[i].running, false);
		cancel_delayed_work_sync(&abox->pcm[i].period_work);
	}
	if (abox->irq_requested)
		free_irq(abox->irq, abox);

	/* Its next access would fault once the IOMMU mappings are gone. */
	if (abox->booted)
		abox_cpu_power_down(abox);
	abox->booted = false;
	if (abox_priv == abox)
		abox_priv = NULL;

	abox_iommu_teardown(abox);
	pm_runtime_disable(&pdev->dev);
}

static const struct of_device_id exynos9610_abox_of_match[] = {
	{ .compatible = "samsung,exynos9610-abox" },
	{ }
};
MODULE_DEVICE_TABLE(of, exynos9610_abox_of_match);

static struct platform_driver exynos9610_abox_driver = {
	.probe = exynos9610_abox_probe,
	.remove = exynos9610_abox_remove,
	.driver = {
		.name = "exynos9610-abox",
		.of_match_table = exynos9610_abox_of_match,
	},
};
module_platform_driver(exynos9610_abox_driver);

MODULE_DESCRIPTION("Exynos 9610 ABOX bring-up");
MODULE_LICENSE("GPL");
