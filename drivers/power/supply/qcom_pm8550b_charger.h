/* SPDX-License-Identifier: GPL-2.0 */

#ifndef __QCOM_PM8550B_CHARGER_H__
#define __QCOM_PM8550B_CHARGER_H__

#include <linux/platform_device.h>

#define CHGR_CHARGER_STATUS_ADDR (0x06)
#define CHGR_CHARGER_STATUS_MASK GENMASK(2, 0)
#define CHGR_CHARGER_STATUS_VALID_POWER_MASK BIT(7)

#define CHGR_VBAT_STATUS_ADDR (0x08)
#define CHGR_VBAT_STATUS_VBATT_LT_2V_MASK BIT(0) /* VBATT < 2V, trickle charge threshold */
#define CHGR_VBAT_STATUS_VBATT_GT_FULL_ON_MASK BIT(1) /* VBATT > VSYS_MIN, fast charge threshold */
#define CHGR_VBAT_STATUS_VBATT_GTET_INHIBIT_MASK BIT(2) /* VBAT (VADC) above inhibit threshold */
#define CHGR_VBAT_STATUS_VBATT_LTET_RECHARGE_MASK BIT(3) /* VBATT below recharge threshold */
#define CHGR_VBAT_STATUS_TAPER_REGION_MASK BIT(4) /* Charger in taper region (CV) */
#define CHGR_VBAT_STATUS_DROP_IN_BATT_VOLT_REF_MASK BIT(5) /* VBATT below float voltage during taper */
#define CHGR_VBAT_STATUS_GF_BATT_OV_MASK BIT(7) /* Deglitched BATT_OV */

#define CHGR_VBAT_STATUS2_ADDR (0x09)
#define CHGR_VBAT_STATUS2_PRE_FULLON_MASK BIT(1) /* Analog comparator, VBATT > VSYS_MIN */
#define CHGR_VBAT_STATUS2_PRE_INHIBIT_MASK BIT(3) /* VADC comparator, VBAT > inhibit threshold */
#define CHGR_VBAT_STATUS2_TAPER_MASK BIT(5) /* Error amp output, VFLT reference vs. VBATT */
#define CHGR_VBAT_STATUS2_PRE_OVRV_MASK BIT(7) /* Analog comparator, VBAT > VBAT_OV threshold */

#define CHGR_IBAT_STATUS_ADDR (0x0A)
#define CHGR_IBAT_STATUS_ZERO_CHARGE_CURRENT_MASK BIT(0) /* Charge current reached zero */
#define CHGR_IBAT_STATUS_FORCE_ZERO_CHARGE_CURRENT_MASK BIT(1) /* Ramped to zero by input suspend/swap */
#define CHGR_IBAT_STATUS_PRE_TERM_MASK BIT(2) /* Charge current < termination */
#define CHGR_IBAT_STATUS_ICL_INCR_REQ_FOR_PRECHG_MASK BIT(7) /* ICL increment request during precharge */

/*
 * Final float voltage sent to analog, after JEITA. Codes 0..118.
 *   1S: 3.60V + code * 10mV, 2S: 7.20V + code * 20mV
 */
#define CHGR_VFLT_STATUS_ADDR (0x0B)
#define CHGR_VFLT_STATUS_FLOAT_VOLTAGE_MASK GENMASK(7, 0)
#define CHGR_VFLT_STATUS_FLOAT_VOLTAGE_MAX (118)
#define CHGR_VFLT_STATUS_1S_TO_UV(code) (3600000 + (code) * 10000)
#define CHGR_VFLT_STATUS_2S_TO_UV(code) (7200000 + (code) * 20000)

#define CHGR_ADC_BATT_COMP_ADDR (0x0D)
#define CHGR_ADC_BATT_COMP_VBATT_LOW_BST_UVLO_MASK BIT(0) /* ADC_VBATT below LOW_BATT_BST_UVLO_THRESHOLD */
#define CHGR_ADC_BATT_COMP_VBATT_LOW_SYSOK_MASK BIT(1) /* ADC_VBATT below LOW_BATT_SYSOK_THRESHOLD */
#define CHGR_ADC_BATT_COMP_VBATT_GT_INHIBIT_MASK BIT(2) /* ADC_VBATT above CHARGE_INHIBIT_THRESHOLD */
#define CHGR_ADC_BATT_COMP_VBATT_LT_RCHG_MASK BIT(3) /* ADC_VBATT below recharge ADC threshold */
#define CHGR_ADC_BATT_COMP_IBATT_LT_TERM_MASK BIT(4) /* ADC IBATT within ITERM window */
#define CHGR_ADC_BATT_COMP_IBATT_BSM_DIG_TERM_MASK BIT(5) /* ADC IBATT below BSM_DIG_TERM_THRESHOLD */

#define CHGR_ICHG_STATUS_ADDR (0x0E)

#define CHGR_CHG_EN_ADDR (0x46)
#define CHGR_CHG_EN_CHARGING_PAUSE_CMD BIT(4)
#define CHGR_CHG_EN_CHARGING_ENABLE_CMD BIT(0)

#define CHGR_IPRE_CFG_ADDR (0x50)
#define CHGR_IPRE_CFG_MASK GENMASK(2, 0)

#define CHGR_ICHG_CFG_ADDR (0x54)
#define CHGR_ICHG_CFG_MA_PER_UNIT (50)

#define CHGR_ICHG_MAX_ADDR (0x55)

#define CHGR_VFLT_CFG_ADDR (0x58)
#define CHGR_VFLT_CFG_MV_PER_UNIT (20)
#define CHGR_VFLT_CFG_MV_OFFSET (7200)
// This is artificially limited for safety on this battery
#define CHGR_VFLT_CFG_MV_MAX (8900)

#define CHGR_TERM_CFG_ADDR (0x60)
// 100mA+50mA*(x)
#define CHGR_TERM_CFG_ANALOG_CHARGE_CURRENT_TERMINATION GENMASK(2, 0)
#define CHGR_TERM_CFG_USE_ANALOG_TERMINATION BIT(3)
#define CHGR_TERM_CFG_I_TERM BIT(7)

#define CHGR_ADC_ITERM_UP_MSB_ADDR (0x64)
#define CHGR_ADC_ITERM_UP_LSB_ADDR (0x65)
#define CHGR_ADC_ITERM_LO_MSB_ADDR (0x66)
#define CHGR_ADC_ITERM_LO_LSB_ADDR (0x67)

#define CHGR_QG_CHG_STS_ADDR (0x80)
#define CHGR_QG_CHG_STS_JEITA_WARM_COOL_MASK BIT(0)
#define CHGR_QG_CHG_STS_CV_CHARGING_MASK BIT(1)
#define CHGR_QG_CHG_STS_CC_CHARGING_MASK BIT(2)
#define CHGR_QG_CHG_STS_INPUT_CURRENT_LIMIT_MASK BIT(3)
#define CHGR_QG_CHG_STS_BOOST_SWITCHING_MASK BIT(4)
#define CHGR_QG_CHG_STS_BUCK_SWITCHING_MASK BIT(5)
#define CHGR_QG_CHG_STS_USB_PRESENT_MASK BIT(7)

#define CHGR_WD_CFG_ADDR (0x94)
#define CHGR_WD_CFG_BITE_WDOG_DISABLE_CHARGING_CFG BIT(7) //disable charging if bite wdog expire
#define CHGR_WD_CFG_BITE_WDOG_INT_EN BIT(5)
#define CHGR_WD_CFG_BITE_BARK_WDOG_INT_EN BIT(4)
#define CHGR_WD_CFG_BITE_WDOG_TIMER_EN_ON_PLUGIN BIT(1)
#define CHGR_WD_CFG_BITE_WDOG_TIMER_EN BIT(0)

/*
 * *_RT_STS registers report live status. Each *_LT_STS register uses the same
 * bit layout as its *_RT_STS register, latches when MAIN_CHG_OK or
 * INPUT_SS_DONE goes low, and is cleared by writing 1 to CHG_LT_CLR (0xAF).
 */
#define CHGR_CHG_LT_CLR (0xAF)
#define CHGR_CHG_LT_CLR_MASK BIT(0) /* Write 1 to clear all *_LT_STS registers */

#define CHGR_CHG_RT_STS (0xB0)
#define CHGR_CHG_LT_STS (0xB1)
#define CHGR_CHG_CHG_STS_INPUT_OK_MASK BIT(0)
#define CHGR_CHG_CHG_STS_BUCK_OK_MASK BIT(1)
#define CHGR_CHG_CHG_STS_TEMP_OK_MASK BIT(2)
#define CHGR_CHG_CHG_STS_BATT_OK_MASK BIT(3)
#define CHGR_CHG_CHG_STS_CHG_CTRL_OK_MASK BIT(7)

#define CHGR_USB_RT_STS (0xB2)
#define CHGR_USB_LT_STS (0xB3)
#define CHGR_USB_RT_STS_USB_UV_MASK BIT(0)
#define CHGR_USB_RT_STS_USB_OV_MASK BIT(1)
#define CHGR_USB_RT_STS_USB_SUSPEND_MASK BIT(2)
#define CHGR_USB_RT_STS_IMP_TRIGGER_MASK BIT(3)
#define CHGR_USB_RT_STS_INPUT_SWAP_MASK BIT(4)

#define CHGR_BUCK_RT_STS (0xB6)
#define CHGR_BUCK_LT_STS (0xB7)
#define CHGR_BUCK_RT_STS_SS_NOT_DONE_MASK BIT(0)
#define CHGR_BUCK_RT_STS_CFLY_HARD_FAULT_MASK BIT(1)
#define CHGR_BUCK_RT_STS_OC_MASK BIT(2)
#define CHGR_BUCK_RT_STS_VPH_OV_MASK BIT(3)
#define CHGR_BUCK_RT_STS_REV_BOOST_ON_MASK BIT(7)

#define CHGR_TEMP_RT_STS (0xB8)
#define CHGR_TEMP_LT_STS (0xB9)
#define CHGR_TEMP_RT_STS_CHGR_TEMP_MASK BIT(0) /* CHG_TEMP reached shutdown threshold */
#define CHGR_TEMP_RT_STS_SMB_TEMP_MASK BIT(1) /* SMB_TEMP reached shutdown threshold */
#define CHGR_TEMP_RT_STS_WLS_THERM_MASK BIT(2) /* WLS_THERM reached shutdown threshold */
#define CHGR_TEMP_RT_STS_USB_THERM_MASK BIT(3) /* USB_THERM reached shutdown threshold */

#define CHGR_BATT_RT_STS (0xBA)
#define CHGR_BATT_LT_STS (0xBB)
#define CHGR_BATT_RT_STS_JEITA_COLD_MASK BIT(0)
#define CHGR_BATT_RT_STS_JEITA_HOT_MASK BIT(1)
#define CHGR_BATT_RT_STS_BAT_MISSING_MASK BIT(2)
#define CHGR_BATT_RT_STS_VBAT_LT_VSYS_MIN_MASK BIT(4)
#define CHGR_BATT_RT_STS_VBAT_OV_ANA_MASK BIT(5)
#define CHGR_BATT_RT_STS_VBAT_OV_ADC_MASK BIT(6)
#define CHGR_BATT_RT_STS_IBAT_OC_ADC_MASK BIT(7)

#define CHGR2_INT_RT_STS (0x10)
#define CHGR2_INT_CHG_PATH_STS_MASK BIT(0)

#define CHGR2_QPH2_RT_STS (0x40)
#define CHGR2_QPH2_RT_STS_MAIN_CHG_OK_MASK BIT(0)
#define CHGR2_QPH2_RT_STS_VBAT1_HI_MASK BIT(1)
#define CHGR2_QPH2_RT_STS_VIN_HI_MASK BIT(2)
#define CHGR2_QPH2_RT_STS_QPH1_ON_MASK BIT(4)
#define CHGR2_QPH2_RT_STS_QPH2_ON_MASK BIT(5)

#define CHGR2_QPH2_CHG_CTRL (0x42)
#define CHGR2_QPH2_CHG_CTRL_ALLOW_QPH2_MASK BIT(7)

#define CHGR2_QPH2_CHG_RESUME (0x43)
#define CHGR2_QPH2_CHG_RESUME_MASK BIT(0)

//TODO Revisit 0x2544 for QPH2 Entry/Exit Conditions

#define CHGR2_QPH2_CHG_TRANS_ICL_MIN (0x46)

#define CHGR2_ICHG_SNS_CTRL (0x48)
#define CHGR2_ICHG_SNS_CTRL_MASK GENMASK(5, 0)
#define CHGR2_ICHG_SNS_CTRL_EN_QBAT1_ISNS_DISCHG BIT(5)
#define CHGR2_ICHG_SNS_CTRL_EN_QBAT1_ISNS_CHG BIT(4)
#define CHGR2_ICHG_SNS_CTRL_EN_QPH2_IDCDC BIT(3)
#define CHGR2_ICHG_SNS_CTRL_USE_RSNS BIT(2)
#define CHGR2_ICHG_SNS_CTRL_RSNS_SEL_1MOHM BIT(0)

/* MISC_AICL_STATUS bits are level signals: they show the current state, not a latched result */
#define MISC_AICL_STATUS (0x06)
#define MISC_AICL_STATUS_DONE_MASK BIT(0) /* ICL reached ICL_MAX or one step below collapse */
#define MISC_AICL_STATUS_FAIL_MASK BIT(1) /* ICL reached 50mA but USB input still collapsed */
#define MISC_AICL_STATUS_ICL_IMIN_MASK BIT(2) /* ICL collapsed to ICLmin (50mA) */
#define MISC_AICL_STATUS_USBIN_COLLAPSE_MASK BIT(4) /* USBIN below AICL_THRESHOLD */
#define MISC_AICL_STATUS_HIGHEST_DC_MASK BIT(5) /* Switcher in high duty cycle */
#define MISC_AICL_STATUS_SOFT_ILIMIT_MASK BIT(6) /* Switcher in input current limiting */
#define MISC_AICL_STATUS_LIVE_MASK GENMASK(6, 0)

/*
 * aicl_state sysfs bitmask. Bits 6:0 are the live MISC_AICL_STATUS bits;
 * bits 8 and 9 are the cached result of the last AICL run, cleared by
 * aicl_rerun and on power loss. With the optional DCDC base, bit 10 is set
 * and bits 22:16 / 30:24 hold DCDC_ICL_MAX_STATUS / DCDC_ICL_AICL_STATUS
 * (x 50 mA).
 */
#define PM8550B_AICL_STATE_DONE BIT(8)
#define PM8550B_AICL_STATE_FAILED BIT(9)
#define PM8550B_AICL_STATE_ICL_VALID BIT(10)
#define PM8550B_AICL_STATE_ICL_MAX_SHIFT (16)
#define PM8550B_AICL_STATE_ICL_AICL_SHIFT (24)
#define PM8550B_AICL_STATE_ICL_MASK (0x7F)

#define MISC_INT_STATUS (0x10)

#define MISC_AICL_CMD (0x50)
#define MISC_AICL_RERUN_MASK BIT(0) /* Rerun from the previous result, self clearing */
#define MISC_AICL_RESTART_MASK BIT(1) /* Restart from scratch, self clearing */

#define MISC_AICL_RERUN_TIME_CFG (0x54)
#define MISC_AICL_RERUN_TIME_ENABLE_MASK GENMASK(5, 4)

#define BATIF_JEITA_EN (0x7F)
#define BATIF_JEITA_EN_COOL_CC_COMP BIT(0)
#define BATIF_JEITA_EN_WARM_CC_COMP BIT(1)
#define BATIF_JEITA_EN_COOL_FV_COMP BIT(2)
#define BATIF_JEITA_EN_WARM_FV_COMP BIT(3)
#define BATIF_JEITA_EN_FV_COMP_IN_CV BIT(4)
#define BATIF_JEITA_EN_HOT_COLD_HARDLIMIT BIT(5)
#define BATIF_JEITA_EN_AFP_COLD BIT(6)
#define BATIF_JEITA_EN_AFP_HOT BIT(7)
#define BATIF_JEITA_EN_COOL_COMP (BATIF_JEITA_EN_COOL_CC_COMP | BATIF_JEITA_EN_COOL_FV_COMP)
#define BATIF_JEITA_EN_WARM_COMP (BATIF_JEITA_EN_WARM_CC_COMP | BATIF_JEITA_EN_WARM_FV_COMP)

/* JEITA CC = Fast Charge Current - (DATA x 50mA) */
#define BATIF_JEITA_CC_COMP_MA_PER_UNIT (50)
/* Charge current in the WARM / COOL zones is kept at or below 0.2 C */
#define BATIF_JEITA_CC_COMP_TARGET_MA (540)

/* JEITA Float Voltage = Float Voltage - (DATA x 20mV) */
#define BATIF_JEITA_FV_COMP_MV_PER_UNIT CHGR_VFLT_CFG_MV_PER_UNIT
/* Float voltage in the WARM zone is kept at or below 4.3 V per cell (2S) */
#define BATIF_JEITA_FV_WARM_TARGET_MV (4300 * 2)

/* jeita_comp sysfs bitmask, too cold / too warm for full charging */
#define PM8550B_JEITA_COMP_COOL BIT(0)
#define PM8550B_JEITA_COMP_WARM BIT(1)
#define BATIF_JEITA_FV_WARM (0x80)
#define BATIF_JEITA_FV_COOL (0x81)
#define BATIF_JEITA_CC_WARM (0x82)
#define BATIF_JEITA_CC_COOL (0x83)
#define BATIF_JEITA_THOT_MSB (0x84)
#define BATIF_JEITA_THOT_LSB (0x85)
#define BATIF_JEITA_WARM_MSB (0x86)
#define BATIF_JEITA_WARM_LSB (0x87)
#define BATIF_JEITA_COOL_MSB (0x88)
#define BATIF_JEITA_COOL_LSB (0x89)
#define BATIF_JEITA_COLD_MSB (0x8A)
#define BATIF_JEITA_COLD_LSB (0x8B)
#define BATIF_JEITA_THOT_AFP_MSB (0x8C)
#define BATIF_JEITA_THOT_AFP_LSB (0x8D)
#define BATIF_JEITA_COLD_AFP_MSB (0x8E)
#define BATIF_JEITA_COLD_AFP_LSB (0x8F)

#define BATIF_SHIP_MODE (0x52)

/*
 * charger_temp_status sysfs bitmask. Live (RT_STS) flags are in bits 7:0;
 * the same flags latched (LT_STS) are shifted up by 8. JEITA warm/cool has
 * no latched copy, so bit 15 is always 0.
 */
#define PM8550B_TEMP_STS_TEMP_OK BIT(0)
#define PM8550B_TEMP_STS_CHG_TEMP_SHDN BIT(1)
#define PM8550B_TEMP_STS_SMB_TEMP_SHDN BIT(2)
#define PM8550B_TEMP_STS_WLS_THERM_SHDN BIT(3)
#define PM8550B_TEMP_STS_USB_THERM_SHDN BIT(4)
#define PM8550B_TEMP_STS_JEITA_COLD BIT(5)
#define PM8550B_TEMP_STS_JEITA_HOT BIT(6)
#define PM8550B_TEMP_STS_JEITA_WARM_COOL BIT(7)
#define PM8550B_TEMP_STS_LATCHED_SHIFT (8)

/* DCDC peripheral (0x27xx), chg->base[BASE_DCDC], optional in the device tree */
/* Maximum ICL for the connected adapter (APSD and/or USB_ICL_CFG), DATA x 50 mA */
#define DCDC_ICL_MAX_STATUS (0x06)
/* ICL in effect after APSD and AICL, DATA x 50 mA */
#define DCDC_ICL_AICL_STATUS (0x07)
#define DCDC_ICL_STATUS_MASK GENMASK(6, 0) /* DATA = 0..100 */

#define DCDC_CFLY_STATUS (0x69)
#define DCDC_CFLY_STATUS_SS_DONE_MASK BIT(0) /* CFLY soft start completed */
#define DCDC_CFLY_STATUS_SS_DONE_OTG_MASK BIT(1) /* CFLY OTG fault, status only */
#define DCDC_CFLY_STATUS_SOFT_FAULT_MASK BIT(2) /* Cfly ~1V from 1/2 VMID, status only */
#define DCDC_CFLY_STATUS_HARD_FAULT_MASK BIT(3) /* Cfly > 2V from 1/2 VMID, hiccup if enabled */

// TODO Revisit Force Pulse Skip Mode

enum chgr_charge_status {
	CHGR_CHARGER_STATUS_INHIBIT,
	CHGR_CHARGER_STATUS_TRICKLE,
	CHGR_CHARGER_STATUS_PRECHARGE,
	CHGR_CHARGER_STATUS_FULLON,
	CHGR_CHARGER_STATUS_TAPER,
	CHGR_CHARGER_STATUS_TERMINATION,
	CHGR_CHARGER_STATUS_PAUSE,
	CHGR_CHARGER_STATUS_CHARGING_DISABLED
};

/* Interrupt numbers */
#define PM8550B_CHARGER_STATE_CHANGE_IRQ 0x0
#define PM8550B_CHARGER_CHARGING_ERROR_IRQ 0x1

#define PM8550B_CHARGER2_CHARGE_PATH_CHANGE_IRQ 0x0
#define PM8550B_CHARGER2_FULL_DUTY_CHARGE_IRQ 0x1

#define PM8550B_MISC_AICL_FAIL_IRQ 0x2
#define PM8550B_MISC_AICL_DONE_IRQ 0x3

/* Resources */
#define PM8550B_CHARGER_MAX_IRQS 0x08

#endif /* __QCOM_PM8550B_CHARGER_H__ */
