// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
/* Copyright(c) 2026 Realtek Corporation
 */

#include <linux/module.h>
#include "rtw8197g.h"

/*
 * Placeholder power sequences until the clean-room RTL8197G power
 * tables are implemented.  An empty sequence lets the common code
 * reach the firmware download step without touching analog state.
 */
static const struct rtw_pwr_seq_cmd rtw8197g_pwr_seq_noop[] = {
	{
		.offset = 0xffff,
		.cut_mask = RTW_PWR_CUT_ALL_MSK,
		.intf_mask = RTW_PWR_INTF_ALL_MSK,
		.cmd = RTW_PWR_CMD_END,
	},
};

static const struct rtw_pwr_seq_cmd * const rtw8197g_pwr_on_seq[] = {
	rtw8197g_pwr_seq_noop,
	NULL,
};

static const struct rtw_pwr_seq_cmd * const rtw8197g_pwr_off_seq[] = {
	rtw8197g_pwr_seq_noop,
	NULL,
};

static const struct rtw_chip_ops rtw8197g_ops = {
};

const struct rtw_chip_info rtw8197g_hw_spec = {
	.ops = &rtw8197g_ops,
	.id = RTW_CHIP_TYPE_8197G,
	.fw_name = "rtw88/rtl8197g_fw.bin",
	.wlan_cpu = RTW_WCPU_3081,
	.tx_pkt_desc_sz = 48,
	.tx_buf_desc_sz = 16,
	.rx_pkt_desc_sz = 24,
	.rx_buf_desc_sz = 8,
	.band = RTW_BAND_2G,
	.ht_supported = true,
	.vht_supported = false,
	.pwr_on_seq = rtw8197g_pwr_on_seq,
	.pwr_off_seq = rtw8197g_pwr_off_seq,
};
