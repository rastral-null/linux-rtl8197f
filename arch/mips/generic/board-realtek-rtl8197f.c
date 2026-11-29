// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Rastral <221143537+rastral-null@users.noreply.github.com>
 */

#include <linux/init.h>
#include <linux/types.h>

#include <asm/machine.h>

static const struct of_device_id realtek_rtl8197f_of_match[] __initconst = {
	{ .compatible = "transerv,ts7022" },
	{ .compatible = "realtek,rtl8197f-soc" },
	{}
};

MIPS_MACHINE(realtek_rtl8197f) = {
	.matches = realtek_rtl8197f_of_match,
};
