// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Rastral <221143537+rastral-null@users.noreply.github.com>
 */

#include <linux/init.h>
#include <linux/io.h>
#include <linux/irqflags.h>
#include <linux/types.h>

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

static int __init rtl8197f_restart_init(void)
{
	_machine_restart = rtl8197f_machine_restart;

	return 0;
}
arch_initcall(rtl8197f_restart_init);

MIPS_MACHINE(realtek_rtl8197f) = {
	.matches = realtek_rtl8197f_of_match,
};
