// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Rastral <221143537+rastral-null@users.noreply.github.com>
 */

#include <linux/init.h>
#include <linux/io.h>
#include <linux/irqflags.h>
#include <linux/types.h>

#include <asm/bootinfo.h>
#include <asm/idle.h>
#include <asm/machine.h>
#include <asm/reboot.h>

static const struct of_device_id realtek_rtl8197f_of_match[] __initconst = {
	{ .compatible = "transerv,ts7022" },
	{ .compatible = "realtek,rtl8197f-soc" },
	{}
};

/*
 * The RTL8197F boots again when its watchdog timer register is cleared.
 * There is no dedicated reset controller, so hook the machine restart
 * callback and poke the register directly like the vendor SDK does.
 */
#define RTL8197F_WATCHDOG_REG	0x1800311c

/*
 * System controller registers.
 *
 * The Ethernet MAC and the embedded switch core are only accessible when
 * the switch core clock/resource bits (0x3800) are set in CLKMANAGE.
 * The boot ROM leaves them clear when booting a kernel directly from
 * flash; only its network boot path enables them.
 *
 * The pin mux registers route the RGMII pins between the MAC/switch core
 * and the external RTL8367RB switch.  These values match the vendor SDK
 * and the stock firmware.
 */
#define RTL8197F_SYSC_BASE	0x18000000
#define RTL8197F_SS_CLKMANAGE	0x10
#define RTL8197F_SS_PINMUX_800	0x800
#define RTL8197F_SS_PINMUX_804	0x804
#define RTL8197F_SS_PINMUX_808	0x808
#define RTL8197F_SS_PINMUX_834	0x834

static void rtl8197f_machine_restart(char *command)
{
	void __iomem *wdt;

	local_irq_disable();

	wdt = ioremap(RTL8197F_WATCHDOG_REG, sizeof(u32));
	if (wdt)
		writel(0, wdt);

	for (;;)
		cpu_wait();
}

static int __init rtl8197f_init(void)
{
	void __iomem *sysc;

	_machine_restart = rtl8197f_machine_restart;
	system_type = "Realtek RTL8197F";

	sysc = ioremap(RTL8197F_SYSC_BASE, 0x1000);
	if (!sysc)
		return -ENOMEM;

	writel(readl(sysc + RTL8197F_SS_CLKMANAGE) | 0x3800,
	       sysc + RTL8197F_SS_CLKMANAGE);
	writel(0, sysc + RTL8197F_SS_PINMUX_800);
	writel(0, sysc + RTL8197F_SS_PINMUX_804);
	writel(0x660, sysc + RTL8197F_SS_PINMUX_808);
	writel((readl(sysc + RTL8197F_SS_PINMUX_834) & 0xf00fffff) | 0x03300000,
	       sysc + RTL8197F_SS_PINMUX_834);

	iounmap(sysc);
	return 0;
}
arch_initcall(rtl8197f_init);

MIPS_MACHINE(realtek_rtl8197f) = {
	.matches = realtek_rtl8197f_of_match,
};
