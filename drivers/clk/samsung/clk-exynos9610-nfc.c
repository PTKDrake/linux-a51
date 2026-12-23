// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos9610 NFC reference clock.
 *
 * The PMU hands the 26 MHz oscillator to the NFC chip on the XCLKOUT1 pin,
 * whenever the chip raises its clock request line.  This gate only arms that;
 * the PMU follows the request on its own, also while the kernel sleeps.
 * Register and bits: drivers/nfc/pn547.c in Samsung's GPL kernel.
 */
#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#define PMU_CLKOUT_NFC		0x0a0c
#define NFC_CLK_ENABLE		BIT(31)
#define NFC_CLK_REQ_HIGH	BIT(30)	/* the request is active high */

struct nfc_clk {
	struct clk_hw hw;
	struct regmap *pmu;
};

static int nfc_clk_enable(struct clk_hw *hw)
{
	struct nfc_clk *nfc = container_of(hw, struct nfc_clk, hw);

	return regmap_set_bits(nfc->pmu, PMU_CLKOUT_NFC,
			       NFC_CLK_ENABLE | NFC_CLK_REQ_HIGH);
}

static void nfc_clk_disable(struct clk_hw *hw)
{
	struct nfc_clk *nfc = container_of(hw, struct nfc_clk, hw);

	regmap_clear_bits(nfc->pmu, PMU_CLKOUT_NFC, NFC_CLK_ENABLE);
}

static int nfc_clk_is_enabled(struct clk_hw *hw)
{
	struct nfc_clk *nfc = container_of(hw, struct nfc_clk, hw);

	return regmap_test_bits(nfc->pmu, PMU_CLKOUT_NFC, NFC_CLK_ENABLE) > 0;
}

static const struct clk_ops nfc_clk_ops = {
	.prepare	= nfc_clk_enable,
	.unprepare	= nfc_clk_disable,
	.is_prepared	= nfc_clk_is_enabled,
};

static int nfc_clk_probe(struct platform_device *pdev)
{
	const struct clk_parent_data parent = { .index = 0 };
	struct clk_init_data init = {
		.name = "nfc_ref",
		.ops = &nfc_clk_ops,
		.parent_data = &parent,
		.num_parents = 1,
	};
	struct device *dev = &pdev->dev;
	struct nfc_clk *nfc;
	int ret;

	nfc = devm_kzalloc(dev, sizeof(*nfc), GFP_KERNEL);
	if (!nfc)
		return -ENOMEM;
	nfc->pmu = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(nfc->pmu))
		return dev_err_probe(dev, PTR_ERR(nfc->pmu), "no PMU\n");
	nfc->hw.init = &init;
	ret = devm_clk_hw_register(dev, &nfc->hw);
	if (ret)
		return ret;
	return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &nfc->hw);
}

static const struct of_device_id nfc_clk_of_match[] = {
	{ .compatible = "samsung,exynos9610-nfc-clock" },
	{ }
};
MODULE_DEVICE_TABLE(of, nfc_clk_of_match);

static struct platform_driver nfc_clk_driver = {
	.probe = nfc_clk_probe,
	.driver = {
		.name = "exynos9610-nfc-clock",
		.of_match_table = nfc_clk_of_match,
	},
};
builtin_platform_driver(nfc_clk_driver);
