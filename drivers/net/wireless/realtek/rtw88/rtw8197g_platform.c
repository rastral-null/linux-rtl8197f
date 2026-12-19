// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
/* Copyright(c) 2026 Realtek Corporation
 */

#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include "mmio.h"
#include "rtw8197g.h"

#define RTW8197G_SYS_WIFI_GATE		0x0064
#define RTW8197G_SYS_WIFI_GATE_MASK	0x1f

struct rtw8197g_drv {
	struct ieee80211_hw *hw;
	void __iomem *sys;
	u32 saved_gate;
	bool gate_enabled;
};

static int rtw8197g_gate_enable(struct device *dev, struct rtw8197g_drv *drv)
{
	u32 val;

	val = readl(drv->sys + RTW8197G_SYS_WIFI_GATE);
	drv->saved_gate = val;

	writel(val | RTW8197G_SYS_WIFI_GATE_MASK,
	       drv->sys + RTW8197G_SYS_WIFI_GATE);

	/* Flush the write before the first access to the MAC window. */
	val = readl(drv->sys + RTW8197G_SYS_WIFI_GATE);
	if ((val & RTW8197G_SYS_WIFI_GATE_MASK) !=
	    RTW8197G_SYS_WIFI_GATE_MASK) {
		dev_err(dev, "failed to enable Wi-Fi gate: 0x%08x\n", val);
		writel(drv->saved_gate, drv->sys + RTW8197G_SYS_WIFI_GATE);
		readl(drv->sys + RTW8197G_SYS_WIFI_GATE);
		return -EIO;
	}

	drv->gate_enabled = true;
	dev_dbg(dev, "Wi-Fi gate enabled: 0x%08x -> 0x%08x\n",
		drv->saved_gate, val);

	return 0;
}

static void rtw8197g_gate_disable(struct rtw8197g_drv *drv)
{
	if (!drv->gate_enabled)
		return;

	writel(drv->saved_gate, drv->sys + RTW8197G_SYS_WIFI_GATE);
	readl(drv->sys + RTW8197G_SYS_WIFI_GATE);
	drv->gate_enabled = false;
}

static int rtw8197g_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rtw8197g_drv *drv;
	struct ieee80211_hw *hw;
	struct resource *res;
	int ret;

	drv = devm_kzalloc(dev, sizeof(*drv), GFP_KERNEL);
	if (!drv)
		return -ENOMEM;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sys");
	if (!res) {
		dev_err(dev, "failed to get system controller resource\n");
		return -ENODEV;
	}

	drv->sys = devm_ioremap_resource(dev, res);
	if (IS_ERR(drv->sys))
		return PTR_ERR(drv->sys);

	platform_set_drvdata(pdev, drv);

	ret = rtw8197g_gate_enable(dev, drv);
	if (ret)
		return ret;

	hw = rtw_mmio_probe(pdev, &rtw8197g_hw_spec);
	if (IS_ERR(hw)) {
		ret = PTR_ERR(hw);
		rtw8197g_gate_disable(drv);
		return ret;
	}

	drv->hw = hw;

	return 0;
}

static void rtw8197g_remove(struct platform_device *pdev)
{
	struct rtw8197g_drv *drv = platform_get_drvdata(pdev);

	rtw_mmio_remove(drv->hw);
	rtw8197g_gate_disable(drv);
}

static void rtw8197g_shutdown(struct platform_device *pdev)
{
	struct rtw8197g_drv *drv = platform_get_drvdata(pdev);

	rtw_mmio_shutdown(drv->hw);
	rtw8197g_gate_disable(drv);
}

static const struct of_device_id rtw8197g_of_match[] = {
	{ .compatible = "realtek,rtl8197g-wifi" },
	{},
};
MODULE_DEVICE_TABLE(of, rtw8197g_of_match);

static struct platform_driver rtw8197g_driver = {
	.driver = {
		.name = KBUILD_MODNAME,
		.of_match_table = rtw8197g_of_match,
	},
	.probe = rtw8197g_probe,
	.remove = rtw8197g_remove,
	.shutdown = rtw8197g_shutdown,
};
module_platform_driver(rtw8197g_driver);

MODULE_FIRMWARE("rtw88/rtl8197g_fw.bin");
MODULE_AUTHOR("Realtek Corporation");
MODULE_DESCRIPTION("Realtek RTL8197G integrated 802.11n wireless driver");
MODULE_LICENSE("Dual BSD/GPL");
