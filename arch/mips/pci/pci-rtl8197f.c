// SPDX-License-Identifier: GPL-2.0-only
/*
 * PCIe host controller driver for the Realtek RTL8197F router SoC.
 *
 * The controller exposes four register windows: the root complex
 * configuration space, its extended register block and two device
 * configuration windows.  The host bridge is a normal PCI-to-PCI bridge
 * (class 0x0604, header type 1), with the on-board RTL8812FE radio on the
 * secondary bus.
 *
 * The switch-core and PCIe clocks, the PCIe PHY reset and the PHY MDIO
 * parameters have to be programmed before any PCIe register is accessed.
 * The values and ordering follow the vendor SDK for the RTL8197F-VG.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/platform_device.h>

#include <asm/pci.h>

#define RTL8197F_SYSC_BASE		0x18000000
#define RTL8197F_SYSC_SIZE		0x1000

#define RTL8197F_SYS_CLK_MANAGE		0x10
#define RTL8197F_SYS_HW_STRAP		0x08
#define RTL8197F_SYS_ECO_SN		0x00
#define RTL8197F_SYS_ENABLE		0x50
#define RTL8197F_SYS_PCIE_PHY		0x100

#define RTL8197F_SYS_ENABLE_PERST	BIT(1)
#define RTL8197F_STRAP_40MHZ		BIT(24)

#define RTL8197F_PCIE_CLK_BITS		(BIT(12) | BIT(13) | BIT(14) | BIT(18))

#define RTL8197F_RC_STATUS		0x728
#define RTL8197F_RC_STATUS_LTSSM_MASK	0x1f
#define RTL8197F_RC_STATUS_L0		0x11

#define RTL8197F_PCIE_PHY_RESET		0x08
#define RTL8197F_RC_IPCFG		0x0c

struct rtl8197f_pci {
	struct device *dev;
	void __iomem *sysc;
	void __iomem *rc_cfg;
	void __iomem *rc_ext;
	void __iomem *dev_cfg0;
	void __iomem *dev_cfg1;
	int irq;
	unsigned int root_bus;
	bool root_bus_set;
	bool link_up;
	struct pci_controller hose;
	struct resource mem_res;
	struct resource io_res;
};

static struct rtl8197f_pci *rtl8197f_pci_from_bus(struct pci_bus *bus)
{
	struct pci_controller *hose = bus->sysdata;

	return container_of(hose, struct rtl8197f_pci, hose);
}

static int rtl8197f_pci_raw_read(void __iomem *base, int where, int size,
				 u32 *value)
{
	u32 data = readl(base + (where & ~3));

	switch (size) {
	case 1:
		data = (data >> ((where & 3) * 8)) & 0xff;
		break;
	case 2:
		data = (data >> ((where & 3) * 8)) & 0xffff;
		break;
	case 4:
		break;
	default:
		return PCIBIOS_BAD_REGISTER_NUMBER;
	}

	*value = data;
	return PCIBIOS_SUCCESSFUL;
}

static int rtl8197f_pci_raw_write(void __iomem *base, int where, int size,
				  u32 value)
{
	u32 data;
	int shift;

	switch (size) {
	case 1:
	case 2:
		shift = (where & 3) * 8;
		data = readl(base + (where & ~3));
		data &= ~(((size == 1 ? 0xff : 0xffff)) << shift);
		data |= value << shift;
		break;
	case 4:
		data = value;
		break;
	default:
		return PCIBIOS_BAD_REGISTER_NUMBER;
	}

	writel(data, base + (where & ~3));
	return PCIBIOS_SUCCESSFUL;
}

static int rtl8197f_pci_read(struct pci_bus *bus, unsigned int devfn,
			     int where, int size, u32 *value)
{
	struct rtl8197f_pci *rp = rtl8197f_pci_from_bus(bus);
	unsigned int slot = PCI_SLOT(devfn);
	unsigned int func = PCI_FUNC(devfn);

	if (!rp->link_up)
		return PCIBIOS_DEVICE_NOT_FOUND;

	if (!rp->root_bus_set) {
		rp->root_bus = bus->number;
		rp->root_bus_set = true;
	}

	if (bus->number == rp->root_bus) {
		if (slot != 0)
			return PCIBIOS_DEVICE_NOT_FOUND;
		return rtl8197f_pci_raw_read(rp->rc_cfg, where, size, value);
	}

	if (bus->number == rp->root_bus + 1) {
		if (slot != 0)
			return PCIBIOS_DEVICE_NOT_FOUND;
		return rtl8197f_pci_raw_read(rp->dev_cfg0 + (func << 12),
					     where, size, value);
	}

	if (slot < 4) {
		writel((bus->number << 8) | (slot << 3) | func,
		       rp->rc_ext + RTL8197F_RC_IPCFG);
		return rtl8197f_pci_raw_read(rp->dev_cfg1, where, size, value);
	}

	return PCIBIOS_DEVICE_NOT_FOUND;
}

static int rtl8197f_pci_write(struct pci_bus *bus, unsigned int devfn,
			      int where, int size, u32 value)
{
	struct rtl8197f_pci *rp = rtl8197f_pci_from_bus(bus);
	unsigned int slot = PCI_SLOT(devfn);
	unsigned int func = PCI_FUNC(devfn);

	if (!rp->link_up)
		return PCIBIOS_DEVICE_NOT_FOUND;

	if (!rp->root_bus_set) {
		rp->root_bus = bus->number;
		rp->root_bus_set = true;
	}

	if (bus->number == rp->root_bus) {
		if (slot != 0)
			return PCIBIOS_DEVICE_NOT_FOUND;
		return rtl8197f_pci_raw_write(rp->rc_cfg, where, size, value);
	}

	if (bus->number == rp->root_bus + 1) {
		if (slot != 0)
			return PCIBIOS_DEVICE_NOT_FOUND;
		return rtl8197f_pci_raw_write(rp->dev_cfg0 + (func << 12),
					      where, size, value);
	}

	if (slot < 4) {
		writel((bus->number << 8) | (slot << 3) | func,
		       rp->rc_ext + RTL8197F_RC_IPCFG);
		return rtl8197f_pci_raw_write(rp->dev_cfg1, where, size, value);
	}

	return PCIBIOS_DEVICE_NOT_FOUND;
}

static struct pci_ops rtl8197f_pci_ops = {
	.read = rtl8197f_pci_read,
	.write = rtl8197f_pci_write,
};

static void rtl8197f_pcie_mdio_write(struct rtl8197f_pci *rp, u32 reg,
				     u16 value)
{
	writel(((reg & 0x1f) << 8) | ((value & 0xffff) << 16) | BIT(0),
	       rp->rc_ext);
	mdelay(1);
}

static void rtl8197f_pcie_phy_reset(struct rtl8197f_pci *rp)
{
	writel(0x01, rp->rc_ext + RTL8197F_PCIE_PHY_RESET);
	writel(0x81, rp->rc_ext + RTL8197F_PCIE_PHY_RESET);
}

static int rtl8197f_pcie_reset(struct rtl8197f_pci *rp)
{
	u32 clk, strap, id, enable, status;
	int i;

	clk = readl(rp->sysc + RTL8197F_SYS_CLK_MANAGE);
	writel(clk | RTL8197F_PCIE_CLK_BITS,
	       rp->sysc + RTL8197F_SYS_CLK_MANAGE);
	mdelay(20);

	strap = readl(rp->sysc + RTL8197F_SYS_HW_STRAP);
	id = readl(rp->sysc + RTL8197F_SYS_ECO_SN);

	/* MDIO reset and load done. */
	writel(BIT(3), rp->sysc + RTL8197F_SYS_PCIE_PHY);
	writel(BIT(3) | BIT(0), rp->sysc + RTL8197F_SYS_PCIE_PHY);
	writel(BIT(3) | BIT(1) | BIT(0), rp->sysc + RTL8197F_SYS_PCIE_PHY);
	mdelay(20);

	rtl8197f_pcie_phy_reset(rp);
	mdelay(20);

	if (strap & RTL8197F_STRAP_40MHZ) {
		rtl8197f_pcie_mdio_write(rp, 0x0f, 0x12f6);
		rtl8197f_pcie_mdio_write(rp, 0x00, 0x0071);
		rtl8197f_pcie_mdio_write(rp, 0x06, 0x1ac1);
		if ((id & 0xfffff000) == 0x81970000)
			rtl8197f_pcie_mdio_write(rp, 0x08, 0x3101);
	} else {
		rtl8197f_pcie_mdio_write(rp, 0x00, 0x0071);
		rtl8197f_pcie_mdio_write(rp, 0x06, 0x18c1);
	}

	mdelay(20);
	rtl8197f_pcie_phy_reset(rp);
	mdelay(20);

	/* PERST# on the endpoint. */
	enable = readl(rp->sysc + RTL8197F_SYS_ENABLE);
	writel(enable & ~RTL8197F_SYS_ENABLE_PERST,
	       rp->sysc + RTL8197F_SYS_ENABLE);
	mdelay(300);
	enable = readl(rp->sysc + RTL8197F_SYS_ENABLE);
	writel(enable | RTL8197F_SYS_ENABLE_PERST,
	       rp->sysc + RTL8197F_SYS_ENABLE);
	mdelay(20);

	status = 0;
	for (i = 0; i < 100; i++) {
		status = readl(rp->rc_cfg + RTL8197F_RC_STATUS);
		if ((status & RTL8197F_RC_STATUS_LTSSM_MASK) ==
		    RTL8197F_RC_STATUS_L0)
			break;
		mdelay(10);
	}

	if (i == 100) {
		dev_err(rp->dev, "PCIe link is down (status 0x%08x)\n", status);
		return -ENODEV;
	}

	/*
	 * The root complex is a PCI-to-PCI bridge.  Its MEMORY, IO and MASTER
	 * enables have to be set before accesses to the endpoint BARs are
	 * forwarded to the secondary bus.
	 */
	status = readl(rp->rc_cfg + PCI_COMMAND);
	status &= ~0xffff;
	status |= PCI_COMMAND_IO | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER;
	writel(status, rp->rc_cfg + PCI_COMMAND);

	rp->link_up = true;
	return 0;
}

static int rtl8197f_pci_probe(struct platform_device *pdev)
{
	struct rtl8197f_pci *rp;
	int ret;

	rp = devm_kzalloc(&pdev->dev, sizeof(*rp), GFP_KERNEL);
	if (!rp)
		return -ENOMEM;

	rp->dev = &pdev->dev;

	rp->sysc = devm_ioremap(&pdev->dev, RTL8197F_SYSC_BASE,
				RTL8197F_SYSC_SIZE);
	if (!rp->sysc)
		return -ENOMEM;

	rp->rc_cfg = devm_platform_get_and_ioremap_resource(pdev, 0, NULL);
	if (IS_ERR(rp->rc_cfg))
		return PTR_ERR(rp->rc_cfg);

	rp->rc_ext = devm_platform_get_and_ioremap_resource(pdev, 1, NULL);
	if (IS_ERR(rp->rc_ext))
		return PTR_ERR(rp->rc_ext);

	rp->dev_cfg0 = devm_platform_get_and_ioremap_resource(pdev, 2, NULL);
	if (IS_ERR(rp->dev_cfg0))
		return PTR_ERR(rp->dev_cfg0);

	rp->dev_cfg1 = devm_platform_get_and_ioremap_resource(pdev, 3, NULL);
	if (IS_ERR(rp->dev_cfg1))
		return PTR_ERR(rp->dev_cfg1);

	rp->irq = platform_get_irq(pdev, 0);
	if (rp->irq < 0)
		return rp->irq;

	ret = rtl8197f_pcie_reset(rp);
	if (ret)
		return ret;

	rp->hose.pci_ops = &rtl8197f_pci_ops;
	rp->hose.mem_resource = &rp->mem_res;
	rp->hose.io_resource = &rp->io_res;
	pci_load_of_ranges(&rp->hose, pdev->dev.of_node);

	/*
	 * The generic MIPS IO space limit is 64 KiB, while this controller
	 * maps its I/O window at 0x18c00000.  Extend the root resources so
	 * that register_pci_controller() accepts the window, as the vendor
	 * driver does.
	 */
	iomem_resource.start = 0;
	iomem_resource.end = ~0;
	ioport_resource.start = 0;
	ioport_resource.end = ~0;

	register_pci_controller(&rp->hose);
	dev_info(&pdev->dev, "RTL8197F PCIe host controller initialized\n");

	return 0;
}

int pcibios_map_irq(const struct pci_dev *dev, u8 slot, u8 pin)
{
	struct rtl8197f_pci *rp = rtl8197f_pci_from_bus(dev->bus);

	pci_write_config_byte(dev, PCI_INTERRUPT_LINE, rp->irq);
	return rp->irq;
}

int pcibios_plat_dev_init(struct pci_dev *dev)
{
	return 0;
}

static const struct of_device_id rtl8197f_pci_of_match[] = {
	{ .compatible = "realtek,rtl8197f-pcie" },
	{},
};
MODULE_DEVICE_TABLE(of, rtl8197f_pci_of_match);

static struct platform_driver rtl8197f_pci_driver = {
	.probe = rtl8197f_pci_probe,
	.driver = {
		.name = "rtl8197f-pcie",
		.of_match_table = rtl8197f_pci_of_match,
	},
};
module_platform_driver(rtl8197f_pci_driver);

MODULE_DESCRIPTION("Realtek RTL8197F PCIe host controller driver");
MODULE_LICENSE("GPL");
