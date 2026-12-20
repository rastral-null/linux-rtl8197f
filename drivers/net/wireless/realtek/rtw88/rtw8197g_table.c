// SPDX-License-Identifier: GPL-2.0 OR BSD-3-Clause
/* Copyright(c) 2026 Realtek Corporation
 */

/*
 * Board and PHY tables for the RTL8197G.
 *
 * The MAC/BB/RF programming values are still to be derived and
 * validated for clean-room bring-up.  Keep the table objects present
 * so the common PHY loader has valid, non-NULL inputs.
 */

#include "main.h"
#include "phy.h"
#include "rtw8197g_table.h"

static const u32 rtw8197g_mac[] = {
};

RTW_DECL_TABLE_PHY_COND(rtw8197g_mac, rtw_phy_cfg_mac);

static const u32 rtw8197g_agc[] = {
};

RTW_DECL_TABLE_PHY_COND(rtw8197g_agc, rtw_phy_cfg_agc);

static const u32 rtw8197g_bb[] = {
};

RTW_DECL_TABLE_PHY_COND(rtw8197g_bb, rtw_phy_cfg_bb);

static const struct rtw_phy_pg_cfg_pair rtw8197g_bb_pg_type0[] = {
};

RTW_DECL_TABLE_BB_PG(rtw8197g_bb_pg_type0);

static const u32 rtw8197g_rf_a[] = {
};

RTW_DECL_TABLE_RF_RADIO(rtw8197g_rf_a, A);

static const u32 rtw8197g_rf_b[] = {
};

RTW_DECL_TABLE_RF_RADIO(rtw8197g_rf_b, B);

static const struct rtw_txpwr_lmt_cfg_pair rtw8197g_txpwr_lmt_type0[] = {
};

RTW_DECL_TABLE_TXPWR_LMT(rtw8197g_txpwr_lmt_type0);

static const u8 rtw8197g_pwrtrk_dummy[RTW_PWR_TRK_TBL_SZ] = {
};

static const struct rtw_pwr_track_tbl rtw8197g_pwr_track_type0_tbl = {
	.pwrtrk_5gd_n = {[0 ... RTW_PWR_TRK_5G_NUM - 1] =
			 rtw8197g_pwrtrk_dummy},
	.pwrtrk_5gd_p = {[0 ... RTW_PWR_TRK_5G_NUM - 1] =
			 rtw8197g_pwrtrk_dummy},
	.pwrtrk_5gc_n = {[0 ... RTW_PWR_TRK_5G_NUM - 1] =
			 rtw8197g_pwrtrk_dummy},
	.pwrtrk_5gc_p = {[0 ... RTW_PWR_TRK_5G_NUM - 1] =
			 rtw8197g_pwrtrk_dummy},
	.pwrtrk_5gb_n = {[0 ... RTW_PWR_TRK_5G_NUM - 1] =
			 rtw8197g_pwrtrk_dummy},
	.pwrtrk_5gb_p = {[0 ... RTW_PWR_TRK_5G_NUM - 1] =
			 rtw8197g_pwrtrk_dummy},
	.pwrtrk_5ga_n = {[0 ... RTW_PWR_TRK_5G_NUM - 1] =
			 rtw8197g_pwrtrk_dummy},
	.pwrtrk_5ga_p = {[0 ... RTW_PWR_TRK_5G_NUM - 1] =
			 rtw8197g_pwrtrk_dummy},
	.pwrtrk_2gd_n = rtw8197g_pwrtrk_dummy,
	.pwrtrk_2gd_p = rtw8197g_pwrtrk_dummy,
	.pwrtrk_2gc_n = rtw8197g_pwrtrk_dummy,
	.pwrtrk_2gc_p = rtw8197g_pwrtrk_dummy,
	.pwrtrk_2gb_n = rtw8197g_pwrtrk_dummy,
	.pwrtrk_2gb_p = rtw8197g_pwrtrk_dummy,
	.pwrtrk_2ga_n = rtw8197g_pwrtrk_dummy,
	.pwrtrk_2ga_p = rtw8197g_pwrtrk_dummy,
	.pwrtrk_2g_cckd_n = rtw8197g_pwrtrk_dummy,
	.pwrtrk_2g_cckd_p = rtw8197g_pwrtrk_dummy,
	.pwrtrk_2g_cckc_n = rtw8197g_pwrtrk_dummy,
	.pwrtrk_2g_cckc_p = rtw8197g_pwrtrk_dummy,
	.pwrtrk_2g_cckb_n = rtw8197g_pwrtrk_dummy,
	.pwrtrk_2g_cckb_p = rtw8197g_pwrtrk_dummy,
	.pwrtrk_2g_ccka_n = rtw8197g_pwrtrk_dummy,
	.pwrtrk_2g_ccka_p = rtw8197g_pwrtrk_dummy,
	.pwrtrk_xtal_n = (const s8 *)rtw8197g_pwrtrk_dummy,
	.pwrtrk_xtal_p = (const s8 *)rtw8197g_pwrtrk_dummy,
};

const struct rtw_rfe_def rtw8197g_rfe_defs[] = {
	RTW_DEF_RFE(8197g, 0, 0, 0),
};
