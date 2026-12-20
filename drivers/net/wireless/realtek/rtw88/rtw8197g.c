// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
/* Copyright(c) 2026 Realtek Corporation
 */

#include <linux/module.h>
#include "main.h"
#include "mac.h"
#include "reg.h"
#include "debug.h"
#include "bf.h"
#include "phy.h"
#include "rtw8197g.h"
#include "rtw8197g_table.h"

static void rtw8197g_config_txrx_mode(struct rtw_dev *rtwdev, u8 tx_path,
				      u8 rx_path, bool is_tx2_path);

/*
 * RTL8197G power sequences, written from the hardware power state
 * description.  The integrated MAC is reached through the PCI-style
 * register window, so only the MAC register actions apply.
 */

/* Configure the 40 MHz reference clock (XFER clock select = 40M). */
static const struct rtw_pwr_seq_cmd trans_init_8197g[] = {
	{0x0097,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0x1e, 0x00},
	{0xFFFF,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 0,
	 RTW_PWR_CMD_END, 0, 0},
};

/* Card disable -> card emulation: wake up PMAC/PMC and RF paths. */
static const struct rtw_pwr_seq_cmd trans_carddis_to_cardemu_8197g[] = {
	{0x00A3,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0x07, 0x00},
	{0x00A0,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_POLLING, 0xF0, 0x20},
	{0x00A1,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_POLLING, 0x03, 0x02},
	{0x0005,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(0), BIT(0)},
	{0x0006,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(0), BIT(0)},
	{0x0005,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_POLLING, BIT(0), 0},
	{0x00A3,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0x07, 0x04},
	{0x00A0,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_POLLING, 0xFF, 0x00},
	{0x00A1,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_POLLING, 0x03, 0x01},
	{0x0002,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0xFF, 0xFF},
	{0x0003,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0xFF, 0xFF},
	{0x001F,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0x07, 0x00},
	{0x007B,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0x07, 0x00},
	{0x001F,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0x07, 0x07},
	{0x007B,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0x07, 0x07},
	{0x0020,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(3), BIT(3)},
	{0x0021,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(2), BIT(2)},
	{0x0025,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(1), 0},
	{0x001F,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(7), 0},
	{0x007B,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(7), 0},
	{0x0078,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(6), 0},
	{0xFFFF,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 0,
	 RTW_PWR_CMD_END, 0, 0},
};

/* Active -> card emulation: stop RF and reset WMAC. */
static const struct rtw_pwr_seq_cmd trans_act_to_cardemu_8197g[] = {
	{0x001F,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, 0xFF, 0x00},
	{0x0049,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(1), 0},
	{0x0006,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(0), BIT(0)},
	{0x0005,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(1), BIT(1)},
	{0x0005,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_POLLING, BIT(1), 0},
	{0x0000,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_USB_MSK | RTW_PWR_INTF_SDIO_MSK,
	 RTW_PWR_ADDR_MAC,
	 RTW_PWR_CMD_WRITE, BIT(5), BIT(5)},
	{0xFFFF,
	 RTW_PWR_CUT_ALL_MSK,
	 RTW_PWR_INTF_ALL_MSK,
	 0,
	 RTW_PWR_CMD_END, 0, 0},
};

static const struct rtw_pwr_seq_cmd * const rtw8197g_pwr_on_seq[] = {
	trans_init_8197g,
	trans_carddis_to_cardemu_8197g,
	NULL,
};

static const struct rtw_pwr_seq_cmd * const rtw8197g_pwr_off_seq[] = {
	trans_act_to_cardemu_8197g,
	NULL,
};

static int rtw8197g_mac_init(struct rtw_dev *rtwdev)
{
	u32 value32;

	/* protocol configuration */
	rtw_write8(rtwdev, REG_AMPDU_MAX_TIME_V1,
		   RTW8197G_WLAN_AMPDU_MAX_TIME);
	rtw_write8_set(rtwdev, REG_TX_HANG_CTRL, BIT_EN_EOF_V1);
	value32 = RTW8197G_WLAN_RTS_LEN_TH |
		  (RTW8197G_WLAN_RTS_TX_TIME_TH << 8) |
		  (RTW8197G_WLAN_MAX_AGG_PKT_LIMIT << 16) |
		  (RTW8197G_WLAN_RTS_MAX_AGG_PKT_LIMIT << 24);
	rtw_write32(rtwdev, REG_PROT_MODE_CTRL, value32);
	rtw_write16(rtwdev, REG_BAR_MODE_CTRL + 2,
		    RTW8197G_WLAN_BAR_RETRY_LIMIT |
		    (RTW8197G_WLAN_RA_TRY_RATE_AGG_LIMIT << 8));
	rtw_write8(rtwdev, REG_FAST_EDCA_VOVI_SETTING,
		   RTW8197G_FAST_EDCA_VO_TH);
	rtw_write8(rtwdev, REG_FAST_EDCA_VOVI_SETTING + 2,
		   RTW8197G_FAST_EDCA_VI_TH);
	rtw_write8(rtwdev, REG_FAST_EDCA_BEBK_SETTING,
		   RTW8197G_FAST_EDCA_BE_TH);
	rtw_write8(rtwdev, REG_FAST_EDCA_BEBK_SETTING + 2,
		   RTW8197G_FAST_EDCA_BK_TH);

	/* EDCA configuration */
	rtw_write8_clr(rtwdev, REG_TIMER0_SRC_SEL, BIT_TSFT_SEL_TIMER0);
	rtw_write16(rtwdev, REG_TXPAUSE, 0x0000);
	rtw_write8(rtwdev, REG_SLOT, RTW8197G_WLAN_SLOT_TIME);
	rtw_write8(rtwdev, REG_PIFS, RTW8197G_WLAN_PIFS_TIME);
	rtw_write32(rtwdev, REG_SIFS, RTW8197G_WLAN_SIFS_CFG);
	rtw_write16(rtwdev, REG_EDCA_VO_PARAM + 2,
		    RTW8197G_WLAN_VO_TXOP_LIMIT);
	rtw_write16(rtwdev, REG_EDCA_VI_PARAM + 2,
		    RTW8197G_WLAN_VI_TXOP_LIMIT);
	rtw_write32(rtwdev, REG_RD_NAV_NXT, RTW8197G_WLAN_NAV_CFG);
	rtw_write16(rtwdev, REG_RXTSF_OFFSET_CCK,
		    RTW8197G_WLAN_RX_TSF_CFG);

	/* beacon control - enable TSF and related functions */
	rtw_write8_set(rtwdev, REG_BCN_CTRL, BIT_EN_BCN_FUNCTION);
	rtw_write32(rtwdev, REG_TBTT_PROHIBIT, RTW8197G_WLAN_TBTT_TIME);
	rtw_write8(rtwdev, REG_DRVERLYINT, RTW8197G_WLAN_DRV_EARLY_INT);
	rtw_write8(rtwdev, REG_BCNDMATIM, RTW8197G_WLAN_BCN_DMA_TIME);
	rtw_write8_clr(rtwdev, REG_TX_PTCL_CTRL + 1,
		       BIT_SIFS_BK_EN >> 8);

	/* WMAC configuration */
	rtw_write16(rtwdev, REG_RXFLTMAP0, RTW8197G_WLAN_RX_FILTER0);
	rtwdev->hal.rxfltmap1 = RTW8197G_WLAN_RX_FILTER1;
	rtw_write16(rtwdev, REG_RXFLTMAP1, rtwdev->hal.rxfltmap1);
	rtw_write16(rtwdev, REG_RXFLTMAP2, RTW8197G_WLAN_RX_FILTER2);
	rtw_write32(rtwdev, REG_RCR, RTW8197G_WLAN_RCR_CFG);
	rtw_write8(rtwdev, REG_RX_PKT_LIMIT,
		   RTW8197G_WLAN_RXPKT_MAX_SZ_512);
	rtw_write8(rtwdev, REG_TCR + 2, RTW8197G_WLAN_TX_FUNC_CFG2);
	rtw_write8(rtwdev, REG_TCR + 1, RTW8197G_WLAN_TX_FUNC_CFG1);
	rtw_write32(rtwdev, REG_WMAC_OPTION_FUNCTION + 8,
		    RTW8197G_WLAN_MAC_OPT_FUNC2);
	rtw_write8(rtwdev, REG_WMAC_OPTION_FUNCTION + 4,
		   RTW8197G_WLAN_MAC_OPT_NORM_FUNC1);
	rtw_write8_set(rtwdev, REG_SND_PTCL_CTRL, BIT_DIS_CHK_VHTSIGB_CRC);

	return 0;
}

static void rtw8197g_cfg_ldo25(struct rtw_dev *rtwdev, bool enable)
{
	u8 ldo_pwr;

	ldo_pwr = rtw_read8(rtwdev, REG_LDO_EFUSE_CTRL + 3);
	if (enable)
		ldo_pwr |= BIT_LDO25_EN;
	else
		ldo_pwr &= ~BIT_LDO25_EN;
	rtw_write8(rtwdev, REG_LDO_EFUSE_CTRL + 3, ldo_pwr);
}

static int rtw8197g_read_efuse(struct rtw_dev *rtwdev, u8 *log_map)
{
	struct rtw_efuse *efuse = &rtwdev->efuse;
	int i;

	/*
	 * The RTL8197G has no board Wi-Fi efuse map; use the board
	 * defaults and the MAC address provided by device tree nvmem.
	 */
	efuse->rfe_option = 0;
	efuse->rf_board_option = 0;
	efuse->crystal_cap = 0;
	efuse->channel_plan = 0x7f;
	efuse->bt_setting = 0;
	efuse->regd = 0;
	efuse->thermal_meter[RF_PATH_A] = 0x20;
	efuse->thermal_meter[RF_PATH_B] = 0x20;
	efuse->thermal_meter_k = 0x20;
	efuse->power_track_type = 0;

	for (i = 0; i < 4; i++) {
		struct rtw_txpwr_idx *idx = &efuse->txpwr_idx_table[i];

		memset(idx, 0, sizeof(*idx));
		if (i < 2) {
			memset(idx->pwr_idx_2g.cck_base, 0x2e,
			       sizeof(idx->pwr_idx_2g.cck_base));
			memset(idx->pwr_idx_2g.bw40_base, 0x26,
			       sizeof(idx->pwr_idx_2g.bw40_base));
		}
	}

	/* No firmware hardware feature report is available. */
	efuse->hw_cap.nss = max_t(u8, rtwdev->hal.rf_path_num, 1);
	efuse->hw_cap.ant_num = efuse->hw_cap.nss;
	efuse->hw_cap.bw = BIT(RTW_CHANNEL_WIDTH_20) |
			   BIT(RTW_CHANNEL_WIDTH_40);

	rtw_dbg(rtwdev, RTW_DBG_EFUSE,
		"RTL8197G uses default efuse values\n");
	return 0;
}

static void rtw8197g_bb_reset(struct rtw_dev *rtwdev)
{
	rtw_write32_mask(rtwdev, 0x0000, BIT(16), 0x1);
	rtw_write32_mask(rtwdev, 0x0000, BIT(16), 0x0);
	rtw_write32_mask(rtwdev, 0x0000, BIT(16), 0x1);
}

static void rtw8197g_phy_set_param(struct rtw_dev *rtwdev)
{
	const struct rtw_chip_info *chip = rtwdev->chip;
	struct rtw_dm_info *dm_info = &rtwdev->dm_info;

	u8 cck_gi_u_bnd_msb, cck_gi_u_bnd_lsb;
	u8 cck_gi_l_bnd_msb, cck_gi_l_bnd_lsb;

	/* power on BB/RF domain */
	rtw_write8_set(rtwdev, REG_SYS_FUNC_EN,
		       BIT_FEN_BB_RSTB | BIT_FEN_BB_GLB_RST);
	rtw_write8_set(rtwdev, REG_RF_CTRL,
		       BIT_RF_EN | BIT_RF_RSTB | BIT_RF_SDM_RSTB);
	rtw_write32_set(rtwdev, REG_WLRF1, BIT_WLRF1_BBRF_EN);

	/* RFE type 0 uses the default board with no external FEM. */
	rtw_write32_mask(rtwdev, 0x4c, BIT(24), 0x0);
	rtw_write32_mask(rtwdev, 0x64, 0x30000000, 0x0);

	/* Enable 3-wire and hold the OFDM/CCK blocks in reset. */
	rtw_write32_mask(rtwdev, 0x180c, 0x3, 0x3);
	rtw_write32_mask(rtwdev, 0x180c, BIT(28), 0x1);
	rtw_write32_mask(rtwdev, 0x410c, 0x3, 0x3);
	rtw_write32_mask(rtwdev, 0x410c, BIT(28), 0x1);
	rtw_write32_mask(rtwdev, 0x1c3c, BIT(0) | BIT(1), 0x0);
	rtw8197g_bb_reset(rtwdev);

	rtw_load_table(rtwdev, chip->mac_tbl);
	rtw_load_table(rtwdev, chip->bb_tbl);
	if (chip->rfk_init_tbl) {
		rtw_write32_mask(rtwdev, 0x1e24, BIT(17), 0x1);
		rtw_write32_mask(rtwdev, 0x1cd0, BIT(28), 0x1);
		rtw_write32_mask(rtwdev, 0x1cd0, BIT(29), 0x1);
		rtw_write32_mask(rtwdev, 0x1cd0, BIT(30), 0x1);
		rtw_write32_mask(rtwdev, 0x1cd0, BIT(31), 0x0);
		rtw_load_table(rtwdev, chip->rfk_init_tbl);
		rtwdev->dm_info.dpk_info.is_dpk_pwr_on = true;
	}
	rtw_load_table(rtwdev, chip->agc_tbl);
	rtw_load_table(rtwdev, chip->rf_tbl[RF_PATH_A]);
	rtw_load_table(rtwdev, chip->rf_tbl[RF_PATH_B]);

	/* Release the OFDM/CCK blocks. */
	rtw_write32_mask(rtwdev, 0x1c3c, BIT(0) | BIT(1), 0x3);
	rtw8197g_config_txrx_mode(rtwdev, rtwdev->hal.antenna_tx,
				  rtwdev->hal.antenna_rx, false);

	rtw_phy_init(rtwdev);

	cck_gi_u_bnd_msb = rtw_read32_mask(rtwdev, 0x1a98, 0xc000);
	cck_gi_u_bnd_lsb = rtw_read32_mask(rtwdev, 0x1aa8, 0xf0000);
	cck_gi_l_bnd_msb = rtw_read32_mask(rtwdev, 0x1a98, 0xc0);
	cck_gi_l_bnd_lsb = rtw_read32_mask(rtwdev, 0x1a70, 0x0f000000);
	dm_info->cck_gi_u_bnd = (cck_gi_u_bnd_msb << 4) | cck_gi_u_bnd_lsb;
	dm_info->cck_gi_l_bnd = (cck_gi_l_bnd_msb << 4) | cck_gi_l_bnd_lsb;
}

static void rtw8197g_igi_toggle(struct rtw_dev *rtwdev)
{
	u32 igi;

	igi = rtw_read32_mask(rtwdev, 0x1d70, 0x7f);
	rtw_write32_mask(rtwdev, 0x1d70, 0x7f, igi - 2);
	rtw_write32_mask(rtwdev, 0x1d70, 0x7f00, igi - 2);
	rtw_write32_mask(rtwdev, 0x1d70, 0x7f, igi);
	rtw_write32_mask(rtwdev, 0x1d70, 0x7f00, igi);
}

static void rtw8197g_config_cck_tx_path(struct rtw_dev *rtwdev, u8 tx_path)
{
	u32 val;

	if (tx_path == BB_PATH_A)
		val = 0x8;
	else if (tx_path == BB_PATH_B)
		val = 0x4;
	else
		val = 0xc;

	rtw_write32_mask(rtwdev, 0x1a04, 0xf0000000, val);
}

static void rtw8197g_config_cck_rx_path(struct rtw_dev *rtwdev, u8 rx_path)
{
	if (rx_path == BB_PATH_A) {
		rtw_write32_mask(rtwdev, 0x1a04, 0x0f000000, 0x0);
		rtw_write32_mask(rtwdev, 0x1a2c, BIT(5), 0x0);
		rtw_write32_mask(rtwdev, 0x1a2c, 0x00060000, 0x0);
		rtw_write32_mask(rtwdev, 0x1a2c, 0x00600000, 0x0);
	} else if (rx_path == BB_PATH_B) {
		rtw_write32_mask(rtwdev, 0x1a04, 0x0f000000, 0x5);
		rtw_write32_mask(rtwdev, 0x1a2c, BIT(5), 0x0);
		rtw_write32_mask(rtwdev, 0x1a2c, 0x00060000, 0x0);
		rtw_write32_mask(rtwdev, 0x1a2c, 0x00600000, 0x0);
	} else {
		rtw_write32_mask(rtwdev, 0x1a04, 0x0f000000, 0x1);
		rtw_write32_mask(rtwdev, 0x1a2c, BIT(5), 0x0);
		rtw_write32_mask(rtwdev, 0x1a2c, 0x00060000, 0x1);
		rtw_write32_mask(rtwdev, 0x1a2c, 0x00600000, 0x1);
	}
}

static void rtw8197g_config_ofdm_rx_path(struct rtw_dev *rtwdev, u8 rx_path)
{
	if (rx_path == BB_PATH_AB) {
		rtw_write32_mask(rtwdev, 0x1d30, 0x300, 0x1);
		rtw_write32_mask(rtwdev, 0x1d30, 0x600000, 0x1);
		rtw_write32_mask(rtwdev, 0xc44, BIT(17), 0x1);
		rtw_write32_mask(rtwdev, 0xc54, BIT(20), 0x1);
		rtw_write32_mask(rtwdev, 0xc38, BIT(24), 0x1);
		rtw_write32_mask(rtwdev, 0x824, 0x0f000000, 0x3);
		rtw_write32_mask(rtwdev, 0x824, 0x000f0000, 0x3);
	} else {
		u32 path = rx_path == BB_PATH_A ? BB_PATH_A : BB_PATH_B;

		rtw_write32_mask(rtwdev, 0x1d30, 0x300, 0x0);
		rtw_write32_mask(rtwdev, 0x1d30, 0x600000, 0x0);
		rtw_write32_mask(rtwdev, 0xc44, BIT(17), 0x0);
		rtw_write32_mask(rtwdev, 0xc54, BIT(20), 0x0);
		rtw_write32_mask(rtwdev, 0xc38, BIT(24), 0x0);
		rtw_write32_mask(rtwdev, 0x824, 0x0f000000, path);
		rtw_write32_mask(rtwdev, 0x824, 0x000f0000, path);
	}
}

static void rtw8197g_config_ofdm_tx_path(struct rtw_dev *rtwdev,
					 u8 tx_path_en, u8 tx_path_1ss)
{
	if (tx_path_en == BB_PATH_A) {
		rtw_write32_mask(rtwdev, 0x820, 0xff, 0x1);
		rtw_write32_mask(rtwdev, 0x1e2c, 0xff, 0x0);
	} else if (tx_path_en == BB_PATH_B) {
		rtw_write32_mask(rtwdev, 0x820, 0xff, 0x2);
		rtw_write32_mask(rtwdev, 0x1e2c, 0xff, 0x0);
	} else if (tx_path_1ss == BB_PATH_A) {
		rtw_write32_mask(rtwdev, 0x820, 0xff, 0x31);
		rtw_write32_mask(rtwdev, 0x1e2c, 0xffff, 0x0400);
	} else if (tx_path_1ss == BB_PATH_B) {
		rtw_write32_mask(rtwdev, 0x820, 0xff, 0x32);
		rtw_write32_mask(rtwdev, 0x1e2c, 0xffff, 0x0400);
	} else {
		rtw_write32_mask(rtwdev, 0x820, 0xff, 0x33);
		rtw_write32_mask(rtwdev, 0x1e2c, 0xffff, 0x0404);
	}

	if (tx_path_en == BB_PATH_A || tx_path_en == BB_PATH_B) {
		rtw_write32_mask(rtwdev, 0x820, 0xf0, 0x1);
		rtw_write32_mask(rtwdev, 0x1e2c, 0xf00, 0x0);
	}
}

static void rtw8197g_config_txrx_mode(struct rtw_dev *rtwdev, u8 tx_path,
				      u8 rx_path, bool is_tx2_path)
{
	u8 tx_1ss = tx_path;

	if (tx_path == BB_PATH_A && rx_path == BB_PATH_A) {
		rtw_write32_mask(rtwdev, 0x1800, GENMASK(19, 0), 0x33312);
		rtw_write32_mask(rtwdev, 0x4100, GENMASK(19, 0), 0x11111);
	} else if (tx_path == BB_PATH_AB && rx_path == BB_PATH_AB) {
		rtw_write32_mask(rtwdev, 0x1800, GENMASK(19, 0), 0x33312);
		rtw_write32_mask(rtwdev, 0x4100, GENMASK(19, 0), 0x33312);
	} else if (tx_path == BB_PATH_AB && rx_path == BB_PATH_A) {
		rtw_write32_mask(rtwdev, 0x1800, GENMASK(19, 0), 0x33312);
		rtw_write32_mask(rtwdev, 0x4100, GENMASK(19, 0), 0x11112);
	} else if (tx_path == BB_PATH_AB && rx_path == BB_PATH_B) {
		rtw_write32_mask(rtwdev, 0x1800, GENMASK(19, 0), 0x11112);
		rtw_write32_mask(rtwdev, 0x4100, GENMASK(19, 0), 0x33312);
	} else if (tx_path == BB_PATH_B && rx_path == BB_PATH_B) {
		rtw_write32_mask(rtwdev, 0x1800, GENMASK(19, 0), 0x11111);
		rtw_write32_mask(rtwdev, 0x4100, GENMASK(19, 0), 0x33312);
	}

	rtw8197g_config_cck_rx_path(rtwdev, rx_path);
	rtw8197g_config_ofdm_rx_path(rtwdev, rx_path);
	rtw8197g_config_cck_tx_path(rtwdev, tx_1ss);
	rtw8197g_config_ofdm_tx_path(rtwdev, tx_path, tx_1ss);
	rtw8197g_bb_reset(rtwdev);
	if (!is_tx2_path)
		rtw8197g_igi_toggle(rtwdev);
}

static void rtw8197g_switch_band(struct rtw_dev *rtwdev, u8 channel)
{
	u32 rf18;

	rf18 = rtw_read_rf(rtwdev, RF_PATH_A, 0x18, RFREG_MASK);
	if (rf18 == INV_RF_DATA)
		return;

	rf18 &= ~(BIT(16) | BIT(9) | BIT(8));

	/* Enable CCK transmit/receive in the 2.4 GHz band. */
	rtw_write32_mask(rtwdev, 0x1a9c, BIT(20), 0x1);
	rtw_write32_mask(rtwdev, 0x1a14, 0x300, 0x0);
	rtw8197g_config_cck_tx_path(rtwdev, rtwdev->hal.antenna_tx);
	rtw_write32_mask(rtwdev, 0x454, BIT(7), 0x0);
	rtw_write32_mask(rtwdev, 0x1a80, BIT(18), 0x0);
	rtw_write32_mask(rtwdev, 0x1c80, 0x3f000000, 0xf);

	rtw_write_rf(rtwdev, RF_PATH_A, 0x18, RFREG_MASK, rf18);
	rtw_write_rf(rtwdev, RF_PATH_B, 0x18, RFREG_MASK, rf18);
	rtw8197g_bb_reset(rtwdev);
}

static void rtw8197g_switch_channel(struct rtw_dev *rtwdev, u8 channel)
{
	u32 rf18;

	rf18 = rtw_read_rf(rtwdev, RF_PATH_A, 0x18, RFREG_MASK);
	if (rf18 == INV_RF_DATA)
		return;

	rf18 &= ~(BIT(18) | BIT(17) | 0xff);
	rf18 |= channel;

	/* CCK AGC table 0 and OFDM AGC table 2 (RFE 0). */
	rtw_write32_mask(rtwdev, 0x18ac, 0xf000, 0x0);
	rtw_write32_mask(rtwdev, 0x41ac, 0xf000, 0x0);
	rtw_write32_mask(rtwdev, 0x18ac, 0x1f0, 2);
	rtw_write32_mask(rtwdev, 0x41ac, 0x1f0, 2);

	if (channel == 13 || channel == 14)
		rtw_write32_mask(rtwdev, 0xc30, 0xfff, 0x969);
	else if (channel == 11 || channel == 12)
		rtw_write32_mask(rtwdev, 0xc30, 0xfff, 0x96a);
	else
		rtw_write32_mask(rtwdev, 0xc30, 0xfff, 0x9aa);

	if (channel == 14) {
		rtw_write32_mask(rtwdev, 0x1a20, 0xffff0000, 0x3da0);
		rtw_write32_mask(rtwdev, 0x1a24, 0xffffffff, 0x4962c931);
		rtw_write32_mask(rtwdev, 0x1a28, 0x0000ffff, 0x6aa3);
		rtw_write32_mask(rtwdev, 0x1a98, 0xffff0000, 0xaa7b);
		rtw_write32_mask(rtwdev, 0x1a9c, 0x0000ffff, 0xf3d7);
		rtw_write32_mask(rtwdev, 0x1aa0, 0xffffffff, 0x00000000);
		rtw_write32_mask(rtwdev, 0x1aac, 0xffffffff, 0xed012455);
		rtw_write32_mask(rtwdev, 0x1ab0, 0xffffffff, 0x0000ffff);
	} else {
		rtw_write32_mask(rtwdev, 0x1a20, 0xffff0000, 0x5284);
		rtw_write32_mask(rtwdev, 0x1a24, 0xffffffff, 0x3e18fec8);
		rtw_write32_mask(rtwdev, 0x1a28, 0x0000ffff, 0x0a88);
		rtw_write32_mask(rtwdev, 0x1a98, 0xffff0000, 0xacc4);
		rtw_write32_mask(rtwdev, 0x1a9c, 0x0000ffff, 0xc8b2);
		rtw_write32_mask(rtwdev, 0x1aa0, 0xffffffff, 0x00faf0de);
		rtw_write32_mask(rtwdev, 0x1aac, 0xffffffff, 0x00122344);
		rtw_write32_mask(rtwdev, 0x1ab0, 0xffffffff, 0x0fffffff);
	}

	rtw_write_rf(rtwdev, RF_PATH_A, 0x18, RFREG_MASK, rf18);
	rtw_write_rf(rtwdev, RF_PATH_B, 0x18, RFREG_MASK, rf18);
	rtw8197g_bb_reset(rtwdev);
	rtw8197g_igi_toggle(rtwdev);
}

static void rtw8197g_switch_bandwidth(struct rtw_dev *rtwdev, u8 primary_idx,
				      u8 bandwidth)
{
	u32 rf18;

	rf18 = rtw_read_rf(rtwdev, RF_PATH_A, 0x18, RFREG_MASK);
	if (rf18 == INV_RF_DATA)
		return;
	rf18 &= ~(BIT(11) | BIT(10));

	if (bandwidth == RTW_CHANNEL_WIDTH_40) {
		if (primary_idx == 1) {
			rtw_write32_mask(rtwdev, 0x1a00, BIT(4), 1);
			rtw_write32_mask(rtwdev, 0x1ae0, 0x7000, 0x5);
		} else {
			rtw_write32_mask(rtwdev, 0x1a00, BIT(4), 0);
			rtw_write32_mask(rtwdev, 0x1ae0, 0x7000, 0x6);
		}
		rtw_write32_mask(rtwdev, 0x9b0, 0xf, 0x5);
		rtw_write32_mask(rtwdev, 0x9b0, 0xc0, 0x0);
		rtw_write32_mask(rtwdev, 0x9b0, 0xff00,
				 primary_idx | (primary_idx << 4));
		rf18 |= BIT(11);
		rtw_write32_mask(rtwdev, 0xcbc, BIT(21), 0x1);
		rtw_write32_mask(rtwdev, 0x1abc, BIT(31), 0x1);
		rtw_write32_mask(rtwdev, 0x1abc, BIT(30), 0x1);
		rtw_write32_mask(rtwdev, 0x18ac, 0xf000, 0x0);
		rtw_write32_mask(rtwdev, 0x41ac, 0xf000, 0x0);
		rtw_write32_mask(rtwdev, 0x18ac, 0x1f0, 2);
		rtw_write32_mask(rtwdev, 0x41ac, 0x1f0, 2);
		rtw_write32_mask(rtwdev, 0x808, 0x000f0000, 0x5);
		rtw_write32_mask(rtwdev, 0x808, 0xff, 0x24);
		rtw_write32_mask(rtwdev, 0x1a08, 0x08000000, 0x1);
	} else {
		rtw_write32_mask(rtwdev, 0x810, 0x3ff0, 0x19b);
		rtw_write32_mask(rtwdev, 0x9b0, 0xffc0, 0x0);
		rtw_write32_mask(rtwdev, 0x9b4, 0x00000700, 0x3);
		rtw_write32_mask(rtwdev, 0x9f0, 0x0000000f, 0xc);
		rtw_write32_mask(rtwdev, 0x9b0, 0xf, 0x0);
		rf18 |= BIT(11) | BIT(10);
		rtw_write32_mask(rtwdev, 0xcbc, BIT(21), 0x0);
		rtw_write32_mask(rtwdev, 0x1abc, BIT(31), 0x0);
		rtw_write32_mask(rtwdev, 0x1abc, BIT(30), 0x1);
		rtw_write32_mask(rtwdev, 0x18ac, 0xf000, 0x0);
		rtw_write32_mask(rtwdev, 0x41ac, 0xf000, 0x0);
		rtw_write32_mask(rtwdev, 0x18ac, 0x1f0, 2);
		rtw_write32_mask(rtwdev, 0x41ac, 0x1f0, 2);
		rtw_write32_mask(rtwdev, 0x808, 0x000f0000, 0x3);
		rtw_write32_mask(rtwdev, 0x808, 0xff, 0x40);
		rtw_write32_mask(rtwdev, 0x1a08, 0x08000000, 0x0);
	}

	rtw_write_rf(rtwdev, RF_PATH_A, 0x18, RFREG_MASK, rf18);
	rtw_write_rf(rtwdev, RF_PATH_B, 0x18, RFREG_MASK, rf18);
	rtw8197g_bb_reset(rtwdev);
	rtw8197g_igi_toggle(rtwdev);
}

static void rtw8197g_set_channel(struct rtw_dev *rtwdev, u8 channel,
				 u8 bandwidth, u8 primary_chan_idx)
{
	rtw8197g_switch_band(rtwdev, channel);
	rtw8197g_switch_channel(rtwdev, channel);
	rtw8197g_switch_bandwidth(rtwdev, primary_chan_idx, bandwidth);
}

static void rtw8197g_query_phy_status_page0(struct rtw_dev *rtwdev,
					    u8 *phy_status,
					    struct rtw_rx_pkt_stat *pkt_stat)
{
	struct rtw_dm_info *dm_info = &rtwdev->dm_info;
	u8 l_bnd = dm_info->cck_gi_l_bnd;
	u8 u_bnd = dm_info->cck_gi_u_bnd;
	s8 rx_power[RTW_RF_PATH_MAX];
	u8 gain_a, gain_b, channel;
	int path;

	rx_power[RF_PATH_A] = le32_get_bits(*(__le32 *)(phy_status + 0x00),
					    GENMASK(15, 8));
	rx_power[RF_PATH_B] = le32_get_bits(*(__le32 *)(phy_status + 0x04),
					    GENMASK(7, 0));
	gain_a = le32_get_bits(*(__le32 *)(phy_status + 0x00),
			       GENMASK(21, 16));
	gain_b = le32_get_bits(*(__le32 *)(phy_status + 0x04),
			       GENMASK(29, 24));

	if (gain_a < l_bnd)
		rx_power[RF_PATH_A] += (l_bnd - gain_a) << 1;
	else if (gain_a > u_bnd)
		rx_power[RF_PATH_A] -= (gain_a - u_bnd) << 1;
	if (gain_b < l_bnd)
		rx_power[RF_PATH_B] += (l_bnd - gain_b) << 1;
	else if (gain_b > u_bnd)
		rx_power[RF_PATH_B] -= (gain_b - u_bnd) << 1;

	rx_power[RF_PATH_A] -= 110;
	rx_power[RF_PATH_B] -= 110;

	channel = le32_get_bits(*(__le32 *)(phy_status + 0x04),
				GENMASK(23, 16));
	if (channel)
		rtw_set_rx_freq_band(pkt_stat, channel);
	else
		pkt_stat->channel_invalid = true;

	pkt_stat->rx_power[RF_PATH_A] = rx_power[RF_PATH_A];
	pkt_stat->rx_power[RF_PATH_B] = rx_power[RF_PATH_B];

	for (path = 0; path < rtwdev->hal.rf_path_num; path++) {
		u8 rssi = rtw_phy_rf_power_2_rssi(&pkt_stat->rx_power[path], 1);

		dm_info->rssi[path] = rssi;
	}

	pkt_stat->rssi = rtw_phy_rf_power_2_rssi(pkt_stat->rx_power, 1);
	pkt_stat->bw = RTW_CHANNEL_WIDTH_20;
	pkt_stat->signal_power = max(pkt_stat->rx_power[RF_PATH_A],
				     (s8)-120);
}

static void rtw8197g_query_phy_status_page1(struct rtw_dev *rtwdev,
					    u8 *phy_status,
					    struct rtw_rx_pkt_stat *pkt_stat)
{
	struct rtw_dm_info *dm_info = &rtwdev->dm_info;
	u8 rxsc, bw, channel;
	s8 rx_evm;
	int path;

	if (pkt_stat->rate > DESC_RATE11M && pkt_stat->rate < DESC_RATEMCS0)
		rxsc = le32_get_bits(*(__le32 *)(phy_status + 0x04),
				     GENMASK(11, 8));
	else
		rxsc = le32_get_bits(*(__le32 *)(phy_status + 0x04),
				     GENMASK(15, 12));

	if (rxsc == 0)
		bw = rtwdev->hal.current_band_width;
	else if (rxsc <= 8)
		bw = RTW_CHANNEL_WIDTH_20;
	else
		bw = RTW_CHANNEL_WIDTH_40;

	channel = le32_get_bits(*(__le32 *)(phy_status + 0x04),
				GENMASK(23, 16));
	rtw_set_rx_freq_band(pkt_stat, channel);

	pkt_stat->rx_power[RF_PATH_A] =
		le32_get_bits(*(__le32 *)(phy_status + 0x00),
			      GENMASK(15, 8)) - 110;
	pkt_stat->rx_power[RF_PATH_B] =
		le32_get_bits(*(__le32 *)(phy_status + 0x00),
			      GENMASK(23, 16)) - 110;
	pkt_stat->rssi = rtw_phy_rf_power_2_rssi(pkt_stat->rx_power,
						 rtwdev->hal.rf_path_num);
	pkt_stat->bw = bw;
	pkt_stat->signal_power = max3(pkt_stat->rx_power[RF_PATH_A],
				      pkt_stat->rx_power[RF_PATH_B],
				      (s8)-120);
	dm_info->curr_rx_rate = pkt_stat->rate;

	pkt_stat->rx_evm[RF_PATH_A] =
		le32_get_bits(*(__le32 *)(phy_status + 0x10),
			      GENMASK(7, 0));
	pkt_stat->rx_evm[RF_PATH_B] =
		le32_get_bits(*(__le32 *)(phy_status + 0x10),
			      GENMASK(15, 8));
	pkt_stat->rx_snr[RF_PATH_A] =
		le32_get_bits(*(__le32 *)(phy_status + 0x18),
			      GENMASK(7, 0));
	pkt_stat->rx_snr[RF_PATH_B] =
		le32_get_bits(*(__le32 *)(phy_status + 0x18),
			      GENMASK(15, 8));
	pkt_stat->cfo_tail[RF_PATH_A] =
		le32_get_bits(*(__le32 *)(phy_status + 0x14),
			      GENMASK(7, 0));
	pkt_stat->cfo_tail[RF_PATH_B] =
		le32_get_bits(*(__le32 *)(phy_status + 0x14),
			      GENMASK(15, 8));

	for (path = 0; path < rtwdev->hal.rf_path_num; path++) {
		u8 rssi = rtw_phy_rf_power_2_rssi(&pkt_stat->rx_power[path], 1);

		dm_info->rssi[path] = rssi;
		dm_info->rx_snr[path] = pkt_stat->rx_snr[path] >> 1;
		dm_info->cfo_tail[path] = (pkt_stat->cfo_tail[path] * 5) >> 1;
		rx_evm = pkt_stat->rx_evm[path];
		if (rx_evm < 0) {
			if (rx_evm == S8_MIN)
				dm_info->rx_evm_dbm[path] = 0;
			else
				dm_info->rx_evm_dbm[path] = (u8)-rx_evm >> 1;
		}
	}

	rtw_phy_parsing_cfo(rtwdev, pkt_stat);
}

static void rtw8197g_query_phy_status(struct rtw_dev *rtwdev, u8 *phy_status,
				      struct rtw_rx_pkt_stat *pkt_stat)
{
	u8 page = *phy_status & 0xf;

	switch (page) {
	case 0:
		rtw8197g_query_phy_status_page0(rtwdev, phy_status, pkt_stat);
		break;
	case 1:
		rtw8197g_query_phy_status_page1(rtwdev, phy_status, pkt_stat);
		break;
	default:
		rtw_warn(rtwdev, "unused phy status page (%d)\n", page);
		return;
	}
}

static void rtw8197g_set_tx_power_index(struct rtw_dev *rtwdev)
{
	static const u32 cck_ref[2] = {0x18a0, 0x41a0};
	static const u32 ofdm_ref[2] = {0x18e8, 0x41e8};
	struct rtw_hal *hal = &rtwdev->hal;
	s8 diff[RTW_RF_PATH_MAX][DESC_RATEMCS15 + 1];
	u8 ref_cck[2] = {};
	u8 ref_ofdm[2] = {};
	int path, rate, i;

	for (path = 0; path < hal->rf_path_num && path < 2; path++) {
		ref_cck[path] = hal->tx_pwr_tbl[path][DESC_RATE11M] & 0x7f;
		ref_ofdm[path] = hal->tx_pwr_tbl[path][DESC_RATEMCS7] & 0x7f;

		rtw_write32_mask(rtwdev, 0x1c90, BIT(15), 0);
		rtw_write32_mask(rtwdev, cck_ref[path], 0x7f0000,
				 ref_cck[path]);
		rtw_write32_mask(rtwdev, ofdm_ref[path], 0x1fc00,
				 ref_ofdm[path]);

		for (rate = 0; rate <= DESC_RATEMCS15; rate++) {
			s8 ref = rate <= DESC_RATE11M ?
				 ref_cck[path] : ref_ofdm[path];

			diff[path][rate] = (s8)hal->tx_pwr_tbl[path][rate] -
					   ref;
		}
	}

	if (!hal->rf_path_num || hal->rf_path_num > 2)
		return;

	rtw_write32_mask(rtwdev, 0x1c90, BIT(15), 0);
	for (rate = 0; rate <= DESC_RATEMCS15; rate += 4) {
		u32 val = 0;

		for (i = 0; i < 4; i++) {
			s8 v = diff[0][rate + i];

			for (path = 1; path < hal->rf_path_num; path++)
				v = min(v, diff[path][rate + i]);
			val |= (u32)(v & 0x7f) << (i * 8);
		}

		rtw_write32(rtwdev, 0x3a00 + rate, val);
	}
}

static void rtw8197g_false_alarm_statistics(struct rtw_dev *rtwdev)
{
	struct rtw_dm_info *dm_info = &rtwdev->dm_info;
	u32 cck_enable, cck_fa_cnt, ofdm_fa_cnt;
	u32 crc32_cnt, cca32_cnt, val;
	u16 parity_fail, rate_illegal, crc8_fail, mcs_fail;
	u16 fast_fsync, sb_search_fail;

	cck_enable = !rtw_read32_mask(rtwdev, 0x1a14, 0x300);
	cck_fa_cnt = rtw_read32_mask(rtwdev, 0x1a5c, 0xffff);

	val = rtw_read32(rtwdev, 0x2d20);
	fast_fsync = FIELD_GET(GENMASK(15, 0), val);
	sb_search_fail = FIELD_GET(GENMASK(31, 16), val);
	val = rtw_read32(rtwdev, 0x2d04);
	parity_fail = FIELD_GET(GENMASK(31, 16), val);
	val = rtw_read32(rtwdev, 0x2d08);
	rate_illegal = FIELD_GET(GENMASK(15, 0), val);
	crc8_fail = FIELD_GET(GENMASK(31, 16), val);
	val = rtw_read32(rtwdev, 0x2d10);
	mcs_fail = FIELD_GET(GENMASK(15, 0), val);

	ofdm_fa_cnt = parity_fail + rate_illegal + crc8_fail + mcs_fail +
		      fast_fsync + sb_search_fail;

	dm_info->cck_fa_cnt = cck_fa_cnt;
	dm_info->ofdm_fa_cnt = ofdm_fa_cnt;
	dm_info->total_fa_cnt = ofdm_fa_cnt;
	if (cck_enable)
		dm_info->total_fa_cnt += cck_fa_cnt;

	crc32_cnt = rtw_read32(rtwdev, 0x2c04);
	dm_info->cck_ok_cnt = crc32_cnt & 0xffff;
	dm_info->cck_err_cnt = crc32_cnt >> 16;
	crc32_cnt = rtw_read32(rtwdev, 0x2c14);
	dm_info->ofdm_ok_cnt = crc32_cnt & 0xffff;
	dm_info->ofdm_err_cnt = crc32_cnt >> 16;
	crc32_cnt = rtw_read32(rtwdev, 0x2c10);
	dm_info->ht_ok_cnt = crc32_cnt & 0xffff;
	dm_info->ht_err_cnt = crc32_cnt >> 16;
	crc32_cnt = rtw_read32(rtwdev, 0x2c0c);
	dm_info->vht_ok_cnt = crc32_cnt & 0xffff;
	dm_info->vht_err_cnt = crc32_cnt >> 16;

	cca32_cnt = rtw_read32(rtwdev, 0x2c08);
	dm_info->ofdm_cca_cnt = cca32_cnt >> 16;
	dm_info->cck_cca_cnt = cca32_cnt & 0xffff;
	dm_info->total_cca_cnt = dm_info->ofdm_cca_cnt;
	if (cck_enable)
		dm_info->total_cca_cnt += dm_info->cck_cca_cnt;

	/* Reset the CCK/OFDM false-alarm and CCA counters. */
	rtw_write32_mask(rtwdev, 0x1a2c, GENMASK(15, 14), 0);
	rtw_write32_mask(rtwdev, 0x1a2c, GENMASK(15, 14), 2);
	rtw_write32_mask(rtwdev, 0x1a2c, GENMASK(13, 12), 0);
	rtw_write32_mask(rtwdev, 0x1a2c, GENMASK(13, 12), 2);

	rtw_write32_clr(rtwdev, 0x1d2c, BIT(31));
	rtw_write32_mask(rtwdev, 0x1eb4, BIT(25), 1);
	rtw_write32_mask(rtwdev, 0x1eb4, BIT(25), 0);
	rtw_write32_set(rtwdev, 0x1d2c, BIT(31));
}

static int rtw8197g_set_antenna(struct rtw_dev *rtwdev, int radio_idx,
				u32 antenna_tx, u32 antenna_rx)
{
	struct rtw_hal *hal = &rtwdev->hal;

	switch (antenna_tx) {
	case BB_PATH_A:
	case BB_PATH_B:
	case BB_PATH_AB:
		break;
	default:
		rtw_warn(rtwdev, "unsupported tx path 0x%x\n", antenna_tx);
		return -EINVAL;
	}

	switch (antenna_rx) {
	case BB_PATH_A:
	case BB_PATH_AB:
		break;
	default:
		rtw_warn(rtwdev, "unsupported rx path 0x%x\n", antenna_rx);
		return -EINVAL;
	}

	hal->antenna_tx = antenna_tx;
	hal->antenna_rx = antenna_rx;
	rtw8197g_config_txrx_mode(rtwdev, antenna_tx, antenna_rx, false);

	return 0;
}

static void rtw8197g_do_lck(struct rtw_dev *rtwdev)
{
	u32 val;
	int ret;

	/* Analog AAC (VCO capacitor bank) calibration. */
	rtw_write_rf(rtwdev, RF_PATH_A, 0xbb, RFREG_MASK, 0x80010);
	rtw_write_rf(rtwdev, RF_PATH_A, 0xb0, RFREG_MASK, 0x1f0fa);
	fsleep(1000);
	rtw_write_rf(rtwdev, RF_PATH_A, 0xca, RFREG_MASK, 0x80000);
	rtw_write_rf(rtwdev, RF_PATH_A, 0xc9, RFREG_MASK, 0x80001);
	ret = read_poll_timeout(rtw_read_rf, val, val != 0x1, 1000,
				100000, true, rtwdev, RF_PATH_A, 0xca,
				0x1000);
	if (ret)
		rtw_dbg(rtwdev, RTW_DBG_PHY, "AAC calibration timed out\n");
	rtw_write_rf(rtwdev, RF_PATH_A, 0xb0, RFREG_MASK, 0x1f0f8);
	rtw_write_rf(rtwdev, RF_PATH_B, 0xbb, RFREG_MASK, 0x80010);

	/* RF tracking calibration. */
	rtw_write_rf(rtwdev, RF_PATH_A, 0xb0, BIT(4), 1);
	rtw_write_rf(rtwdev, RF_PATH_A, 0xc2, BIT(19), 0);
	rtw_write_rf(rtwdev, RF_PATH_A, 0xc2, BIT(19), 1);
	fsleep(1000);
	rtw_read_rf(rtwdev, RF_PATH_A, 0xb2, 0xff);
}

static void rtw8197g_phy_calibration(struct rtw_dev *rtwdev)
{
	rtw8197g_do_lck(rtwdev);
}

static void rtw8197g_pwr_track(struct rtw_dev *rtwdev)
{
}

static const struct rtw_hw_reg rtw8197g_dig[] = {
	[0] = { .addr = 0x1d70, .mask = 0x7f },
	[1] = { .addr = 0x1d70, .mask = 0x7f00 },
};

static const struct rtw_page_table page_table_8197g[] = {
	{64, 64, 64, 64, 1},
	{64, 64, 64, 64, 1},
	{64, 64, 0, 0, 1},
	{64, 64, 64, 0, 1},
	{64, 64, 64, 64, 1},
};

static const struct rtw_rqpn rqpn_table_8197g[] = {
	{RTW_DMA_MAPPING_NORMAL, RTW_DMA_MAPPING_NORMAL,
	 RTW_DMA_MAPPING_LOW, RTW_DMA_MAPPING_LOW,
	 RTW_DMA_MAPPING_EXTRA, RTW_DMA_MAPPING_HIGH},
	{RTW_DMA_MAPPING_NORMAL, RTW_DMA_MAPPING_NORMAL,
	 RTW_DMA_MAPPING_LOW, RTW_DMA_MAPPING_LOW,
	 RTW_DMA_MAPPING_EXTRA, RTW_DMA_MAPPING_HIGH},
	{RTW_DMA_MAPPING_NORMAL, RTW_DMA_MAPPING_NORMAL,
	 RTW_DMA_MAPPING_NORMAL, RTW_DMA_MAPPING_HIGH,
	 RTW_DMA_MAPPING_HIGH, RTW_DMA_MAPPING_HIGH},
	{RTW_DMA_MAPPING_NORMAL, RTW_DMA_MAPPING_NORMAL,
	 RTW_DMA_MAPPING_LOW, RTW_DMA_MAPPING_LOW,
	 RTW_DMA_MAPPING_HIGH, RTW_DMA_MAPPING_HIGH},
	{RTW_DMA_MAPPING_NORMAL, RTW_DMA_MAPPING_NORMAL,
	 RTW_DMA_MAPPING_LOW, RTW_DMA_MAPPING_LOW,
	 RTW_DMA_MAPPING_EXTRA, RTW_DMA_MAPPING_HIGH},
};

static const struct rtw_prioq_addrs prioq_addrs_8197g = {
	.prio[RTW_DMA_MAPPING_EXTRA] = {
		.rsvd = REG_FIFOPAGE_INFO_4, .avail = REG_FIFOPAGE_INFO_4 + 2,
	},
	.prio[RTW_DMA_MAPPING_LOW] = {
		.rsvd = REG_FIFOPAGE_INFO_2, .avail = REG_FIFOPAGE_INFO_2 + 2,
	},
	.prio[RTW_DMA_MAPPING_NORMAL] = {
		.rsvd = REG_FIFOPAGE_INFO_3, .avail = REG_FIFOPAGE_INFO_3 + 2,
	},
	.prio[RTW_DMA_MAPPING_HIGH] = {
		.rsvd = REG_FIFOPAGE_INFO_1, .avail = REG_FIFOPAGE_INFO_1 + 2,
	},
	.wsize = true,
};

static const struct rtw_hw_reg_offset rtw8197g_edcca_th[] = {
	[EDCCA_TH_L2H_IDX] = {
		{.addr = RTW8197G_REG_DYMTHMIN, .mask = MASKBYTE0}, .offset = 0
	},
	[EDCCA_TH_H2L_IDX] = {
		{.addr = RTW8197G_REG_DYMTHMIN, .mask = MASKBYTE1}, .offset = 0
	},
};

static const struct rtw_chip_ops rtw8197g_ops = {
	.power_on		= rtw_power_on,
	.power_off		= rtw_power_off,
	.mac_init		= rtw8197g_mac_init,
	.read_efuse		= rtw8197g_read_efuse,
	.phy_set_param		= rtw8197g_phy_set_param,
	.set_channel		= rtw8197g_set_channel,
	.query_phy_status	= rtw8197g_query_phy_status,
	.read_rf		= rtw_phy_read_rf,
	.write_rf		= rtw_phy_write_rf_reg_sipi,
	.set_tx_power_index	= rtw8197g_set_tx_power_index,
	.set_antenna		= rtw8197g_set_antenna,
	.cfg_ldo25		= rtw8197g_cfg_ldo25,
	.config_txrx_mode	= rtw8197g_config_txrx_mode,
	.false_alarm_statistics	= rtw8197g_false_alarm_statistics,
	.phy_calibration	= rtw8197g_phy_calibration,
	.pwr_track		= rtw8197g_pwr_track,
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
	.phy_efuse_size = RTW8197G_EFUSE_PHYSICAL_SIZE,
	.log_efuse_size = RTW8197G_EFUSE_LOGICAL_SIZE,
	.ptct_efuse_size = 0,
	.txff_size = 262144,
	.rxff_size = 24576,
	.fw_rxff_size = 12288,
	.rsvd_drv_pg_num = 16,
	.txgi_factor = 2,
	.is_pwr_by_rate_dec = true,
	.max_power_index = 0x7f,
	.csi_buf_pg_num = 50,
	.band = RTW_BAND_2G,
	.page_size = TX_PAGE_SIZE,
	.dig_min = 0x20,
	.amsdu_in_ampdu = true,
	.usb_tx_agg_desc_num = 3,
	.hw_feature_report = false,
	.no_efuse_physical = true,
	.c2h_ra_report_size = 7,
	.old_datarate_fb_limit = false,
	.default_1ss_tx_path = BB_PATH_A,
	.path_div_supported = false,
	.ht_supported = true,
	.vht_supported = false,
	.lps_deep_mode_supported = 0,
	.sys_func_en = 0xD8,
	.pwr_on_seq = rtw8197g_pwr_on_seq,
	.pwr_off_seq = rtw8197g_pwr_off_seq,
	.page_table = page_table_8197g,
	.rqpn_table = rqpn_table_8197g,
	.prioq_addrs = &prioq_addrs_8197g,
	.dig = rtw8197g_dig,
	.dig_cck = NULL,
	.rf_base_addr = {0x3c00, 0x4c00},
	.rf_sipi_addr = {0x1808, 0x4108},
	.mac_tbl = &rtw8197g_mac_tbl,
	.agc_tbl = &rtw8197g_agc_tbl,
	.bb_tbl = &rtw8197g_bb_tbl,
	.rf_tbl = {&rtw8197g_rf_a_tbl, &rtw8197g_rf_b_tbl},
	.rfk_init_tbl = &rtw8197g_rfk_init_tbl,
	.rfe_defs = rtw8197g_rfe_defs,
	.rfe_defs_size = ARRAY_SIZE(rtw8197g_rfe_defs),
	.iqk_threshold = 8,
	.lck_threshold = 8,
	.rx_ldpc = false,
	.tx_stbc = true,
	.edcca_th = rtw8197g_edcca_th,
	.l2h_th_ini_cs = 10,
	.l2h_th_ini_ad = -17,
	.ampdu_density = IEEE80211_HT_MPDU_DENSITY_2,
	.fw_fifo_addr = {0x780, 0x700, 0x780, 0x660, 0x650, 0x680},
};
