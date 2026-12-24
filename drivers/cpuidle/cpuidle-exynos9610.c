// SPDX-License-Identifier: GPL-2.0-only
/*
 * CPU idle driver for Samsung Exynos 9610/9611
 *
 * The secure monitor offers CPU_SUSPEND, but it leaves the power gate of the
 * core to the kernel, as it does for CPU hotplug (exynos9610_cpuhp.c): the
 * low nibble of the core's CONFIGURATION register in the PMU has to be 0
 * before the call and 0xf again after it. A plain cpuidle-psci would enter
 * the monitor with the gate still set to "on", hence a driver of its own.
 *
 * Only single cores are powered down. The clusters and the system stay on.
 *
 * The sequence is based on drivers/cpuidle/cpuidle-exynos64.c,
 * drivers/soc/samsung/exynos-cpupm.c and
 * drivers/soc/samsung/cal-if/exynos9610/pmucal_{cpu,system}_exynos9610.h
 * from https://github.com/map220v/kernel_samsung_a51-linux at
 * 9941c7a0f25cb343b99f8d453c0c11428fd67b38:
 * Copyright (c) 2018 Samsung Electronics Co., Ltd.
 */

#define pr_fmt(fmt) "cpuidle-exynos9610: " fmt

#include <linux/bits.h>
#include <linux/cpu_pm.h>
#include <linux/cpuidle.h>
#include <linux/cpumask.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/percpu.h>
#include <linux/psci.h>
#include <linux/slab.h>
#include <linux/string.h>

#include <asm/cpuidle.h>

#include "dt_idle_states.h"

#define EXYNOS9610_CPU_CONFIGURATION(cpu) \
	(((cpu) < 4 ? 0x2000 : 0x2200) + 0x80 * ((cpu) % 4))
#define EXYNOS9610_CPU_CONFIGURATION_ON		GENMASK(3, 0)
#define EXYNOS9610_CPU_OPTION(cpu)	(EXYNOS9610_CPU_CONFIGURATION(cpu) + 0x8)
/*
 * Without this bit on every core, a core that is down while another one goes
 * down may never wake. The boot loader sets it for all cores but the first.
 */
#define EXYNOS9610_CPU_OPTION_POWER_DOWN	BIT(28)

static void __iomem *pmu;
static DEFINE_PER_CPU_READ_MOSTLY(u32 [CPUIDLE_STATE_MAX], psci_param);

static __cpuidle int exynos9610_power_down(u32 param)
{
	void __iomem *conf = pmu + EXYNOS9610_CPU_CONFIGURATION(smp_processor_id());
	int ret;

	writel(readl(conf) & ~EXYNOS9610_CPU_CONFIGURATION_ON, conf);
	/* The write must have arrived before the core stops. */
	readl(conf);

	ret = psci_cpu_suspend_enter(param);

	/* Also when an interrupt kept the core from going down. */
	writel(readl(conf) | EXYNOS9610_CPU_CONFIGURATION_ON, conf);
	readl(conf);

	return ret;
}

static __cpuidle int exynos9610_enter_idle(struct cpuidle_device *dev,
					   struct cpuidle_driver *drv, int idx)
{
	return CPU_PM_CPU_IDLE_ENTER_PARAM(exynos9610_power_down, idx,
					   __this_cpu_read(psci_param[idx]));
}

static const struct of_device_id exynos9610_idle_state_match[] = {
	{ .compatible = "arm,idle-state", .data = exynos9610_enter_idle },
	{ }
};

static int __init exynos9610_idle_read_params(unsigned int cpu, int count)
{
	struct device_node *cpu_node, *state;
	int i, ret = 0;

	cpu_node = of_cpu_device_node_get(cpu);
	if (!cpu_node)
		return -ENODEV;

	for (i = 1; i < count && !ret; i++) {
		state = of_get_cpu_state_node(cpu_node, i - 1);
		if (!state) {
			ret = -ENODEV;
			break;
		}
		ret = of_property_read_u32(state, "arm,psci-suspend-param",
					   &per_cpu(psci_param[i], cpu));
		of_node_put(state);
	}
	of_node_put(cpu_node);

	return ret;
}

static int __init exynos9610_idle_init_cpu(unsigned int cpu)
{
	struct cpuidle_driver *drv;
	int i, ret;

	drv = kzalloc_obj(*drv);
	if (!drv)
		return -ENOMEM;

	drv->name = "exynos9610_idle";
	drv->owner = THIS_MODULE;
	drv->cpumask = (struct cpumask *)cpumask_of(cpu);
	drv->states[0].enter = exynos9610_enter_idle;
	drv->states[0].exit_latency = 1;
	drv->states[0].target_residency = 1;
	drv->states[0].power_usage = UINT_MAX;
	strscpy(drv->states[0].name, "WFI");
	strscpy(drv->states[0].desc, "ARM WFI");

	ret = dt_init_idle_driver(drv, exynos9610_idle_state_match, 1);
	if (ret <= 0) {
		ret = ret ?: -ENODEV;
		goto err;
	}

	ret = exynos9610_idle_read_params(cpu, drv->state_count);
	if (ret)
		goto err;

	/*
	 * Off until it has run for long on this device:
	 * echo 0 > /sys/devices/system/cpu/cpuN/cpuidle/state1/disable
	 */
	for (i = 1; i < drv->state_count; i++)
		drv->states[i].flags |= CPUIDLE_FLAG_OFF;

	ret = cpuidle_register(drv, NULL);
	if (ret)
		goto err;

	return 0;

err:
	kfree(drv);
	return ret;
}

static int __init exynos9610_idle_init(void)
{
	struct device_node *np;
	unsigned int cpu;
	int ret;

	np = of_find_compatible_node(NULL, NULL, "samsung,exynos9610-pmu");
	if (!np)
		return -ENODEV;

	if (!psci_ops.cpu_suspend) {
		of_node_put(np);
		return -EOPNOTSUPP;
	}

	pmu = of_iomap(np, 0);
	of_node_put(np);
	if (!pmu)
		return -ENOMEM;

	for_each_possible_cpu(cpu) {
		void __iomem *option = pmu + EXYNOS9610_CPU_OPTION(cpu);

		writel(readl(option) | EXYNOS9610_CPU_OPTION_POWER_DOWN, option);
	}

	for_each_present_cpu(cpu) {
		ret = exynos9610_idle_init_cpu(cpu);
		if (ret)
			pr_err("CPU %u: no idle states: %d\n", cpu, ret);
	}

	return 0;
}
device_initcall(exynos9610_idle_init);
