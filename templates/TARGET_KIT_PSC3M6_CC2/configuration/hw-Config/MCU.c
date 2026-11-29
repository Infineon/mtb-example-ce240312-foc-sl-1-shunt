/******************************************************************************
* File Name:   MCU.c
*
* Description: This file implements the PSOC Control C3 peripheral configuration
* used for single-shunt FOC.
*
* Related Document: See README.md
*
*
*******************************************************************************
* (c) 2024-2026, Infineon Technologies AG, or an affiliate of Infineon
* Technologies AG. All rights reserved.
* This software, associated documentation and materials ("Software") is
* owned by Infineon Technologies AG or one of its affiliates ("Infineon")
* and is protected by and subject to worldwide patent protection, worldwide
* copyright laws, and international treaty provisions. Therefore, you may use
* this Software only as provided in the license agreement accompanying the
* software package from which you obtained this Software. If no license
* agreement applies, then any use, reproduction, modification, translation, or
* compilation of this Software is prohibited without the express written
* permission of Infineon.
*
* Disclaimer: UNLESS OTHERWISE EXPRESSLY AGREED WITH INFINEON, THIS SOFTWARE
* IS PROVIDED AS-IS, WITH NO WARRANTY OF ANY KIND, EXPRESS OR IMPLIED,
* INCLUDING, BUT NOT LIMITED TO, ALL WARRANTIES OF NON-INFRINGEMENT OF
* THIRD-PARTY RIGHTS AND IMPLIED WARRANTIES SUCH AS WARRANTIES OF FITNESS FOR A
* SPECIFIC USE/PURPOSE OR MERCHANTABILITY.
* Infineon reserves the right to make changes to the Software without notice.
* You are responsible for properly designing, programming, and testing the
* functionality and safety of your intended application of the Software, as
* well as complying with any legal requirements related to its use. Infineon
* does not guarantee that the Software will be free from intrusion, data theft
* or loss, or other breaches ("Security Breaches"), and Infineon shall have
* no liability arising out of any Security Breaches. Unless otherwise
* explicitly approved by Infineon, the Software may not be used in any
* application where a failure of the Product or any consequences of the use
* thereof can reasonably be expected to result in personal injury.
*******************************************************************************/
#include "HardwareIface.h"
#include "MCU.h"
#include "ParamConfig.h"
#include "mtb_oscilloscope.h"
#include "mtb_oscilloscope_cfg.h"
#include "PgOut.h"

// ADC Configuration Constants
#define ADC_RESOLUTION_BITS       (12U)                          // HPPASS SAR ADC resolution
#define ADC_MAX_VALUE             (1U << ADC_RESOLUTION_BITS)    // 4096 ticks
#define ADC_VOLTAGE_PER_TICK_V    ((CY_CFG_PWR_VDDA_MV * 1.0E-3f) / (float)ADC_MAX_VALUE)
#define CURR_ADC_HALF_POINT_TICKS (0x1<<11)

// Current sensing offset detection
#define CURR_OFF_FAULT_PHASE_U    (0x01U)
#define CURR_OFF_FAULT_PHASE_V    (0x02U)
#define CURR_OFF_FAULT_PHASE_W    (0x04U)
#define CURR_OFF_ALL_FAULT_PHASE  (0x07U)

/******************************************************************************/

// Disable timer reloads
static inline void MCU_DisableTimerReload(uint8_t motor_id)
{
    TCPWM_GRP_CNT_TR_OUT_SEL(
        SYNC_ISR1_HW,
        TCPWM_GRP_CNT_GET_GRP(SYNC_ISR1_NUM),
        SYNC_ISR1_NUM
    ) = (
        _VAL2FLD(TCPWM_GRP_CNT_V2_TR_OUT_SEL_OUT0, CY_TCPWM_CNT_TRIGGER_ON_DISABLED) |
        _VAL2FLD(TCPWM_GRP_CNT_V2_TR_OUT_SEL_OUT1, CY_TCPWM_CNT_TRIGGER_ON_DISABLED)
    );
}

// Enable timer reloads
static inline void MCU_EnableTimerReload(uint8_t motor_id)
{
    TCPWM_GRP_CNT_TR_OUT_SEL(
        SYNC_ISR1_HW,
        TCPWM_GRP_CNT_GET_GRP(SYNC_ISR1_NUM),
        SYNC_ISR1_NUM
    ) = (
        _VAL2FLD(TCPWM_GRP_CNT_V2_TR_OUT_SEL_OUT0, CY_TCPWM_CNT_TRIGGER_ON_DISABLED) |
        _VAL2FLD(TCPWM_GRP_CNT_V2_TR_OUT_SEL_OUT1, CY_TCPWM_CNT_TRIGGER_ON_OVERFLOW)
    );
}

static void MCU_RestartKilledPWMs(uint8_t motor_id)
{
    // Restart PWM counters if stopped by kill (counter not running)
    if (!(Cy_TCPWM_PWM_GetStatus(PWM_U_HW, PWM_U_NUM) & CY_TCPWM_PWM_STATUS_COUNTER_RUNNING))
    {
        Cy_TCPWM_PWM_Disable(PWM_U_HW, PWM_U_NUM);
        Cy_TCPWM_PWM_Disable(PWM_V_HW, PWM_V_NUM);
        Cy_TCPWM_PWM_Disable(PWM_W_HW, PWM_W_NUM);
        Cy_TCPWM_PWM_Enable(PWM_U_HW, PWM_U_NUM);
        Cy_TCPWM_PWM_Enable(PWM_V_HW, PWM_V_NUM);
        Cy_TCPWM_PWM_Enable(PWM_W_HW, PWM_W_NUM);
        // Re-enable reload trigger so next SYNC_ISR1 overflow starts all PWMs in sync
        mcu[motor_id].isr1.count = 0U;
        MCU_EnableTimerReload(motor_id);
    }
}

static inline void MCU_InitChipInfo(void)
{
    mc_info.chip_id = Cy_SysLib_GetDevice();
    mc_info.chip_id <<= 16;
    mc_info.chip_id |= Cy_SysLib_GetDeviceRevision();
}

static inline void MCU_PhaseUEnterHighZ(void)
{
    Cy_GPIO_Clr(PWMUL_PORT, PWMUL_NUM);
    Cy_GPIO_Clr(PWMUH_PORT, PWMUH_NUM);
    Cy_GPIO_SetHSIOM(PWMUL_PORT, PWMUL_NUM, HSIOM_SEL_GPIO);
    Cy_GPIO_SetHSIOM(PWMUH_PORT, PWMUH_NUM, HSIOM_SEL_GPIO);
}

static inline void MCU_PhaseUExitHighZ(void)
{
    Cy_GPIO_SetHSIOM(PWMUL_PORT, PWMUL_NUM, PWMUL_HSIOM);
    Cy_GPIO_SetHSIOM(PWMUH_PORT, PWMUH_NUM, PWMUH_HSIOM);
}

static inline void MCU_PhaseVEnterHighZ(void)
{
    Cy_GPIO_Clr(PWMVL_PORT, PWMVL_NUM);
    Cy_GPIO_Clr(PWMVH_PORT, PWMVH_NUM);
    Cy_GPIO_SetHSIOM(PWMVL_PORT, PWMVL_NUM, HSIOM_SEL_GPIO);
    Cy_GPIO_SetHSIOM(PWMVH_PORT, PWMVH_NUM, HSIOM_SEL_GPIO);
}

static inline void MCU_PhaseVExitHighZ(void)
{
    Cy_GPIO_SetHSIOM(PWMVL_PORT, PWMVL_NUM, PWMVL_HSIOM);
    Cy_GPIO_SetHSIOM(PWMVH_PORT, PWMVH_NUM, PWMVH_HSIOM);
}

static inline  void MCU_PhaseWEnterHighZ(void)
{
    Cy_GPIO_Clr(PWMWL_PORT, PWMWL_NUM);
    Cy_GPIO_Clr(PWMWH_PORT, PWMWH_NUM);
    Cy_GPIO_SetHSIOM(PWMWL_PORT, PWMWL_NUM, HSIOM_SEL_GPIO);
    Cy_GPIO_SetHSIOM(PWMWH_PORT, PWMWH_NUM, HSIOM_SEL_GPIO);
}

static inline void MCU_PhaseWExitHighZ(void)
{
    Cy_GPIO_SetHSIOM(PWMWL_PORT, PWMWL_NUM, PWMWL_HSIOM);
    Cy_GPIO_SetHSIOM(PWMWH_PORT, PWMWH_NUM, PWMWH_HSIOM);
}

// Temperature sensor calculations
static inline float MCU_TempSensorCalc(void)
{
    // Local result holder
    float result = 0.0f;

#if (ACTIVE_TEMP_SENSOR)  // Active IC
    // Active temperature sensor path
    // result = (adc_scale.temp_ps * SAR_read) - (TEMP_SENSOR_OFFSET / TEMP_SENSOR_SCALE)
    {
        uint16_t sar_result = (uint16_t)Cy_HPPASS_SAR_Result_ChannelRead(ADC_SAMP_TEMP_CHAN_IDX);
        float scale       = mcu[0].adc_scale.temp_ps;
        result = (scale * sar_result) - (TEMP_SENSOR_OFFSET / TEMP_SENSOR_SCALE);
    }

#else  // Passive NTC
    // Passive NTC path using LUT
    {
        // Read raw input scaled by adc_scale
        float lut_input = mcu[0].adc_scale.temp_ps *
                          (uint16_t)Cy_HPPASS_SAR_Result_ChannelRead(ADC_SAMP_TEMP_CHAN_IDX);

        // Clamp index to valid LUT range
        uint32_t index = SAT(1U,
                             TEMP_SENS_LUT_WIDTH - 1U,
                             (uint32_t)(lut_input * Temp_Sens_LUT.step_inv));

        // Compute the exact LUT interpolation input
        float input_index = Temp_Sens_LUT.step * (float)index;

        // Linear interpolation between LUT[index-1] and LUT[index]
        float delta_y = Temp_Sens_LUT.val[index] - Temp_Sens_LUT.val[index - 1U];
        float delta_x = Temp_Sens_LUT.step_inv * (lut_input - input_index);
        result = Temp_Sens_LUT.val[index - 1U] + delta_x * delta_y;
    }
#endif

    return result;
}

static inline void MCU_InitADCs(void)
{
    Cy_HPPASS_AC_Start(0,1000U); //Start HPPASS Module
    
    // ADC conversion coefficients .............................................

    // Shunt gain and scale factors
    float cs_gain = motor[0].params_ptr->sys.analog.shunt.opamp_gain;

    mcu[0].adc_scale.i_uvw =
        (ADC_VREF_GAIN * CY_CFG_PWR_VDDA_MV * 1.0E-3f)
        / ((1 << 12U) * motor[0].params_ptr->sys.analog.shunt.res * cs_gain); // [A/ticks]

    mcu[0].adc_scale.v_uvw = (ADC_VREF_GAIN * CY_CFG_PWR_VDDA_MV * 1.0E-3f) / ((1<<12U) * motor[0].params_ptr->sys.analog.volt.vuvw_adc_scale); // [V/ticks]
    mcu[0].adc_scale.v_dc = (ADC_VREF_GAIN * CY_CFG_PWR_VDDA_MV * 1.0E-3f) / ((1<<12U) * motor[0].params_ptr->sys.analog.volt.vdc_adc_scale); // [V/ticks]


    mcu[0].adc_scale.v_pot = 1.0f / (1 << 12U); // [%/ticks]

#if (ACTIVE_TEMP_SENSOR)
    mcu[0].adc_scale.temp_ps =
        (ADC_VREF_GAIN * CY_CFG_PWR_VDDA_MV * 1.0E-3f)
        / ((1 << 12U) * TEMP_SENSOR_SCALE); // [Celsius/ticks]
#else
    // passive NTC
    mcu[0].adc_scale.temp_ps = 1.0f / (1 << 12U); // [1/ticks], normalized voltage wrt Vcc
#endif
}

static inline void MCU_InitTimers(void)
{
#if defined (EXE_TIMER_ENABLED)
    // Init Execution time capture timer
    Cy_TCPWM_Counter_Init(EXE_TIMER_HW, EXE_TIMER_NUM, &EXE_TIMER_config);
#endif

    // Clock frequencies .......................................................
    mcu[0].clk.tcpwm = Cy_SysClk_PeriPclkGetFrequency(
        (en_clk_dst_t)CLK_TCPWM_GRP_NUM, CY_SYSCLK_DIV_8_BIT, CLK_TCPWM_NUM); // [Hz]
    mcu[0].clk.hall  = Cy_SysClk_PeriPclkGetFrequency(
        (en_clk_dst_t)CLK_HALL_GRP_NUM,  CY_SYSCLK_DIV_8_BIT, CLK_HALL_NUM);  // [Hz]

    // Timer calculations ......................................................
    mcu[0].pwm.count           = 0U;
    mcu[0].pwm.period          = ((uint32_t)(mcu[0].clk.tcpwm * motor[0].params_ptr->sys.samp.tpwm)) & 
                                   (~((uint32_t)(0x1))); // must be even
    mcu[0].pwm.duty_cycle_coeff = (float)(mcu[0].pwm.period >> 1);
    mcu[0].pwm.deadtime = ((uint32_t)(mcu[0].clk.tcpwm * motor[0].params_ptr->sys.samp.deadtime)); 
    mcu[0].isr0.count            = 0U;
    mcu[0].isr0.period           = mcu[0].pwm.period * motor[0].params_ptr->sys.samp.fpwm_fs0_ratio;
    mcu[0].isr0.duty_cycle_coeff = (float)(mcu[0].isr0.period);

    mcu[0].isr1.count            = 0U;
    mcu[0].isr1.period           = mcu[0].isr0.period * motor[0].params_ptr->sys.samp.fs0_fs1_ratio;
    mcu[0].isr1.duty_cycle_coeff = (float)(mcu[0].isr1.period);

    mcu[0].isr0_exe.sec_per_tick  = (1.0f / mcu[0].clk.tcpwm); // [sec/ticks]
    mcu[0].isr0_exe.inv_max_time  = motor[0].params_ptr->sys.samp.fs0; // [1/sec]
    mcu[0].isr1_exe.sec_per_tick  = (1.0f / mcu[0].clk.tcpwm); // [sec/ticks]
    mcu[0].isr1_exe.inv_max_time  = motor[0].params_ptr->sys.samp.fs1; // [1/sec]

    // Configure timers (TCPWMs) .............................................

    uint32_t cc0 = (mcu[0].pwm.period >> 1);

    // Initialize and configure ISR PWM timers
    Cy_TCPWM_PWM_Init(ADC0_ISR0_HW, ADC0_ISR0_NUM, &ADC0_ISR0_config);
    Cy_TCPWM_PWM_Init(ADC1_ISR0_HW, ADC1_ISR0_NUM, &ADC1_ISR0_config);

    Cy_TCPWM_PWM_SetPeriod0(ADC0_ISR0_HW, ADC0_ISR0_NUM, mcu[0].isr0.period - 1U); // Sawtooth carrier
    Cy_TCPWM_PWM_SetPeriod0(ADC1_ISR0_HW, ADC1_ISR0_NUM, mcu[0].isr0.period - 1U); // Sawtooth carrier
    Cy_TCPWM_PWM_SetCompare0Val(ADC0_ISR0_HW, ADC0_ISR0_NUM, cc0); // Read ADCs at the middle of lower switches' on-times
    Cy_TCPWM_PWM_SetCompare1Val(ADC1_ISR0_HW, ADC1_ISR0_NUM, cc0); // Read ADCs at the middle of lower switches' on-times
    Cy_TCPWM_PWM_SetCompare0BufVal(ADC0_ISR0_HW, ADC0_ISR0_NUM, cc0); // Read ADCs at the middle of lower switches' on-times   
    Cy_TCPWM_PWM_SetCompare1BufVal(ADC1_ISR0_HW, ADC1_ISR0_NUM, cc0); // Read ADCs at the middle of lower switches' on-times

    // Initialize and configure PWM carriers for U, V, W
    Cy_TCPWM_PWM_Init(PWM_U_HW, PWM_U_NUM, &PWM_U_config);
    Cy_TCPWM_PWM_SetPeriod0(PWM_U_HW, PWM_U_NUM, mcu[0].pwm.period -1); // Triangle carrier
    Cy_TCPWM_PWM_SetCompare0Val(PWM_U_HW, PWM_U_NUM, (mcu[0].pwm.period >> 1) - (mcu[0].pwm.period >> 2)); // Start with duty cycle = 50%
    Cy_TCPWM_PWM_SetCompare1Val(PWM_U_HW, PWM_U_NUM, (mcu[0].pwm.period >> 1) + (mcu[0].pwm.period >> 2)); // Start with duty cycle = 50%
    Cy_TCPWM_PWM_SetCompare0BufVal(PWM_U_HW, PWM_U_NUM, (mcu[0].pwm.period >> 1) - (mcu[0].pwm.period >> 2)); // Start with duty cycle = 50%
    Cy_TCPWM_PWM_SetCompare1BufVal(PWM_U_HW, PWM_U_NUM, (mcu[0].pwm.period >> 1) + (mcu[0].pwm.period >> 2)); // Start with duty cycle = 50%

    Cy_TCPWM_PWM_PWMDeadTime(PWM_U_HW, PWM_U_NUM, mcu[0].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeN(PWM_U_HW, PWM_U_NUM, mcu[0].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeBuff(PWM_U_HW, PWM_U_NUM, mcu[0].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeBuffN(PWM_U_HW, PWM_U_NUM, mcu[0].pwm.deadtime); // set dead time value

    Cy_TCPWM_PWM_Init(PWM_V_HW, PWM_V_NUM, &PWM_V_config);

    Cy_TCPWM_PWM_SetPeriod0(PWM_V_HW, PWM_V_NUM, mcu[0].pwm.period -1); // Triangle carrier
    Cy_TCPWM_PWM_SetCompare0Val(PWM_V_HW, PWM_V_NUM, (mcu[0].pwm.period >> 1) - (mcu[0].pwm.period >> 2)); // Start with duty cycle = 50%
    Cy_TCPWM_PWM_SetCompare1Val(PWM_V_HW, PWM_V_NUM, (mcu[0].pwm.period >> 1) + (mcu[0].pwm.period >> 2)); // Start with duty cycle = 50%
    Cy_TCPWM_PWM_SetCompare0BufVal(PWM_V_HW, PWM_V_NUM, (mcu[0].pwm.period >> 1) - (mcu[0].pwm.period >> 2)); // Start with duty cycle = 50%
    Cy_TCPWM_PWM_SetCompare1BufVal(PWM_V_HW, PWM_V_NUM, (mcu[0].pwm.period >> 1) + (mcu[0].pwm.period >> 2)); // Start with duty cycle = 50%


    Cy_TCPWM_PWM_PWMDeadTime(PWM_V_HW, PWM_V_NUM, mcu[0].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeN(PWM_V_HW, PWM_V_NUM, mcu[0].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeBuff(PWM_V_HW, PWM_V_NUM, mcu[0].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeBuffN(PWM_V_HW, PWM_V_NUM, mcu[0].pwm.deadtime); // set dead time value
    
    Cy_TCPWM_PWM_Init(PWM_W_HW, PWM_W_NUM, &PWM_W_config);

    Cy_TCPWM_PWM_SetPeriod0(PWM_W_HW, PWM_W_NUM, mcu[0].pwm.period -1); // Triangle carrier
    Cy_TCPWM_PWM_SetCompare0Val(PWM_W_HW, PWM_W_NUM, (mcu[0].pwm.period >> 1) - (mcu[0].pwm.period >> 2)); // Start with duty cycle = 50%
    Cy_TCPWM_PWM_SetCompare1Val(PWM_W_HW, PWM_W_NUM, (mcu[0].pwm.period >> 1) + (mcu[0].pwm.period >> 2)); // Start with duty cycle = 50%
    Cy_TCPWM_PWM_SetCompare0BufVal(PWM_W_HW, PWM_W_NUM, (mcu[0].pwm.period >> 1) - (mcu[0].pwm.period >> 2)); // Start with duty cycle = 50%
    Cy_TCPWM_PWM_SetCompare1BufVal(PWM_W_HW, PWM_W_NUM, (mcu[0].pwm.period >> 1) + (mcu[0].pwm.period >> 2)); // Start with duty cycle = 50%

    Cy_TCPWM_PWM_PWMDeadTime(PWM_W_HW, PWM_W_NUM, mcu[0].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeN(PWM_W_HW, PWM_W_NUM, mcu[0].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeBuff(PWM_W_HW, PWM_W_NUM, mcu[0].pwm.deadtime); // set dead time value
    Cy_TCPWM_PWM_PWMDeadTimeBuffN(PWM_W_HW, PWM_W_NUM, mcu[0].pwm.deadtime); // set dead time value
    
    // ISR1 synchronization
    cc0 = mcu[0].isr1.period - 1U;
    Cy_TCPWM_PWM_Init(SYNC_ISR1_HW, SYNC_ISR1_NUM, &SYNC_ISR1_config);
    Cy_TCPWM_PWM_SetPeriod0(SYNC_ISR1_HW, SYNC_ISR1_NUM, mcu[0].isr1.period - 1U); // Sawtooth carrier
    Cy_TCPWM_PWM_SetCompare0Val(SYNC_ISR1_HW, SYNC_ISR1_NUM, cc0);

    // Link sensor interface
    motor[0].sensor_iface_ptr->uvw_idx = &motor[0].ctrl_ptr->volt_mod.uvw_idx;
}

static inline void MCU_FlashInit(void)
{
    // EEPROM Emulator configuration
    mcu[0].eeprom.config.eepromSize         = srss_0_eeprom_0_SIZE;
    mcu[0].eeprom.config.simpleMode         = srss_0_eeprom_0_SIMPLEMODE;
    mcu[0].eeprom.config.wearLevelingFactor = srss_0_eeprom_0_WEARLEVELING_FACTOR;
    mcu[0].eeprom.config.redundantCopy      = srss_0_eeprom_0_REDUNDANT_COPY;
    mcu[0].eeprom.config.blockingWrite      = srss_0_eeprom_0_BLOCKINGMODE;
    mcu[0].eeprom.config.userFlashStartAddr  = (uint32_t)Em_Eeprom_Storage[0U];

    // Initialize EEPROM emulator
    mcu[0].eeprom.status = Cy_Em_EEPROM_Init(
        &mcu[0].eeprom.config,
        &mcu[0].eeprom.context
    );

    // Mark initialization as complete
    mcu[0].eeprom.init_done = true;
}

static inline void MCU_InitInterrupts(void)
{
    // Interrupt callbacks and priorities (higher value = lower urgency)
    // ISR1
    cy_stc_sysint_t ISR1_cfg = {
        .intrSrc = SYNC_ISR1_IRQ,
        .intrPriority = 2
    };
    Cy_SysInt_Init(&ISR1_cfg, MCU_RunISR1);

    // ISR0
    /* The interrupt configuration structure of ADC group 0 done */
    cy_stc_sysint_t ISR0_cfg = {
        .intrSrc = pass_interrupt_sar_entry_done_1_IRQn,
        .intrPriority = 1U
    };
    Cy_SysInt_Init(&ISR0_cfg, MCU_RunISR0);
    Cy_HPPASS_SAR_Result_SetInterruptMask(CY_HPPASS_INTR_SAR_RESULT_GROUP_1);

    // NVIC connections
    mcu[0].interrupt.nvic_adc0_isr0 = ISR0_cfg.intrSrc;
    mcu[0].interrupt.nvic_sync_isr1 = ISR1_cfg.intrSrc;

    NVIC_ClearPendingIRQ(mcu[0].interrupt.nvic_adc0_isr0);
    NVIC_ClearPendingIRQ(mcu[0].interrupt.nvic_sync_isr1);
}
/**
 * @brief Validates current sensor offset voltages and sets fault flags if out of range
 *
 * Converts the stored current offset back to ADC ticks, applies current sense polarity,
 * scales to the ADC input voltage and compares against the configured min/max limits.
 * Only phase U is present for a single-shunt configuration.
 *
 * @param[in] motor_id Motor instance identifier (0 to MOTOR_CTRL_NO_OF_MOTOR-1)
 *
 * @warning If ADC scale factor is invalid (near zero), all phases are flagged as faulty
 *
 * @post Updates motor[motor_id].vars_ptr->curr_off_fault with fault bits:
 *       - Bit 0 (0x01): Phase U fault
 *       - Bit 1 (0x02): Phase V fault
 *       - Bit 2 (0x04): Phase W fault
 *       - All bits (0x07): Invalid ADC scale
 */
static void MCU_ComputeOffsetVoltage(uint8_t motor_id)
{
    float polarity = (float)motor[motor_id].params_ptr->sys.analog.shunt.current_sense_polarity;
    float min_limit = motor[motor_id].params_ptr->sys.faults.offset_curr_min_limit;
    float max_limit = motor[motor_id].params_ptr->sys.faults.offset_curr_max_limit;

    SHUNT_TYPE_t shunt = motor[motor_id].params_ptr->sys.analog.shunt.type;

    // Initialize: no fault
    motor[motor_id].vars_ptr->curr_off_fault = 0;

    // Check for invalid ADC scale
    if (fabsf(mcu[motor_id].adc_scale.i_uvw) < EPSILON)
    {
        motor[motor_id].vars_ptr->curr_off_fault = CURR_OFF_ALL_FAULT_PHASE;  // All phases fault
        return;
    }

    // Phase U � always present regardless of shunt type
    float offset_ticks_u = motor[motor_id].sensor_iface_ptr->i_uvw_offset_null.u
                           / mcu[motor_id].adc_scale.i_uvw;
    float v_u = ((float)CURR_ADC_HALF_POINT_TICKS - offset_ticks_u * polarity) * ADC_VOLTAGE_PER_TICK_V;

    if ((v_u < min_limit) || (v_u > max_limit))
    {
        motor[motor_id].vars_ptr->curr_off_fault |= CURR_OFF_FAULT_PHASE_U;  // Bit 0: Phase U fault
    }

    // Phase V � Three_Shunt and Two_Shunt
    if (shunt == Three_Shunt || shunt == Two_Shunt)
    {
        float offset_ticks_v = motor[motor_id].sensor_iface_ptr->i_uvw_offset_null.v
                               / mcu[motor_id].adc_scale.i_uvw;
        float v_v = ((float)CURR_ADC_HALF_POINT_TICKS - offset_ticks_v * polarity) * ADC_VOLTAGE_PER_TICK_V;

        if ((v_v < min_limit) || (v_v > max_limit))
        {
            motor[motor_id].vars_ptr->curr_off_fault |= CURR_OFF_FAULT_PHASE_V;  // Bit 1: Phase V fault
        }
    }

    // Phase W � Three_Shunt only
    if (shunt == Three_Shunt)
    {
        float offset_ticks_w = motor[motor_id].sensor_iface_ptr->i_uvw_offset_null.w
                               / mcu[motor_id].adc_scale.i_uvw;
        float v_w = ((float)CURR_ADC_HALF_POINT_TICKS - offset_ticks_w * polarity) * ADC_VOLTAGE_PER_TICK_V;

        if ((v_w < min_limit) || (v_w > max_limit))
        {
            motor[motor_id].vars_ptr->curr_off_fault |= CURR_OFF_FAULT_PHASE_W;  // Bit 2: Phase W fault
        }
    }
}

/******************************************************************************/
void MCU_RunISR0(void)
{
    /* Clear interrupt */
    Cy_HPPASS_SAR_Result_ClearInterrupt(CY_HPPASS_INTR_SAR_RESULT_GROUP_1);

#if defined (EXE_TIMER_ENABLED)
    MCU_StartTimeCap(&mcu[0].isr0_exe);
#endif   

    // Constants

    // Read and scale current samples
    float current_scale = mcu[0].adc_scale.i_uvw *
        motor[0].params_ptr->sys.analog.shunt.current_sense_polarity;
    motor[0].sensor_iface_ptr->i_samp_0.raw =
        current_scale * (CURR_ADC_HALF_POINT_TICKS - (uint16_t)Cy_HPPASS_FIFO_Read(0U, NULL));

    motor[0].sensor_iface_ptr->i_samp_1.raw =
        current_scale * (CURR_ADC_HALF_POINT_TICKS - (uint16_t)Cy_HPPASS_FIFO_Read(0U, NULL));

    // Read voltage and potentiometer
    motor[0].sensor_iface_ptr->v_dc.raw =
        mcu[0].adc_scale.v_dc * (uint16_t)Cy_HPPASS_SAR_Result_ChannelRead(ADC_SAMP_VBUS_CHAN_IDX);

    motor[0].sensor_iface_ptr->pot.raw =
        mcu[0].adc_scale.v_pot * (uint16_t)Cy_HPPASS_SAR_Result_ChannelRead(ADC_SAMP_VPOT_CHAN_IDX);

    // Run the ISR state machine
    STATE_MACHINE_RunISR0(&motor[0]);

#if (PG_OUT_ENABLED_MASK) && defined(PG_OUT_ENABLED)
    PgOut_Run();
#endif

    uint32_t pwm_u_cc0,pwm_u_cc1,pwm_v_cc0,pwm_v_cc1,pwm_w_cc0,pwm_w_cc1;
    
     UVW_t d_uvw_cmd_adj = (UVW_t){.w=motor[0].vars_ptr->d_uvw_cmd.w, .v=motor[0].vars_ptr->d_uvw_cmd.v, .u=motor[0].vars_ptr->d_uvw_cmd.u};

     pwm_u_cc0 = (uint32_t)(mcu[0].pwm.duty_cycle_coeff * d_uvw_cmd_adj.u);
     pwm_v_cc0 = (uint32_t)(mcu[0].pwm.duty_cycle_coeff * d_uvw_cmd_adj.v);
     pwm_w_cc0 = (uint32_t)(mcu[0].pwm.duty_cycle_coeff * d_uvw_cmd_adj.w);
     
     if(pwm_u_cc0<1){pwm_u_cc0=1;}
     if(pwm_v_cc0<1){pwm_v_cc0=1;}
     if(pwm_w_cc0<1){pwm_w_cc0=1;}
    
    d_uvw_cmd_adj = (UVW_t){.w=motor[0].vars_ptr->d_uvw_cmd_fall.w, .v=motor[0].vars_ptr->d_uvw_cmd_fall.v, .u=motor[0].vars_ptr->d_uvw_cmd_fall.u};

     pwm_u_cc1 = (uint32_t)((mcu[0].pwm.period) - (mcu[0].pwm.duty_cycle_coeff * d_uvw_cmd_adj.u));
     pwm_v_cc1 = (uint32_t)((mcu[0].pwm.period) - (mcu[0].pwm.duty_cycle_coeff * d_uvw_cmd_adj.v));
     pwm_w_cc1 = (uint32_t)((mcu[0].pwm.period) - (mcu[0].pwm.duty_cycle_coeff * d_uvw_cmd_adj.w));
  
    Cy_TCPWM_PWM_SetCompare0BufVal(PWM_U_HW, PWM_U_NUM, pwm_u_cc0);
    Cy_TCPWM_PWM_SetCompare1BufVal(PWM_U_HW, PWM_U_NUM, pwm_u_cc1);
    Cy_TCPWM_PWM_SetCompare0BufVal(PWM_V_HW, PWM_V_NUM, pwm_v_cc0);
    Cy_TCPWM_PWM_SetCompare1BufVal(PWM_V_HW, PWM_V_NUM, pwm_v_cc1);
    Cy_TCPWM_PWM_SetCompare0BufVal(PWM_W_HW, PWM_W_NUM, pwm_w_cc0);
    Cy_TCPWM_PWM_SetCompare1BufVal(PWM_W_HW, PWM_W_NUM, pwm_w_cc1);

    uint32_t adc_isr0_cc_samp0, adc_isr0_cc_samp1;
    if(motor[0].params_ptr->sys.analog.shunt.type == Single_Shunt)
    {
        adc_isr0_cc_samp0 = (uint32_t)(mcu[0].pwm.duty_cycle_coeff * motor[0].vars_ptr->d_samp[0]);
        adc_isr0_cc_samp1 = (uint32_t)(mcu[0].pwm.duty_cycle_coeff * motor[0].vars_ptr->d_samp[1]);

        Cy_TCPWM_PWM_SetCompare0BufVal(ADC0_ISR0_HW, ADC0_ISR0_NUM, adc_isr0_cc_samp0);
        Cy_TCPWM_PWM_SetCompare1BufVal(ADC1_ISR0_HW, ADC1_ISR0_NUM, adc_isr0_cc_samp1);

    }
#if MTB_OSCILLOSCOPE_MAX_CH > 0 /*if scope is enabled*/
    mtb_oscilloscope_sampling();
#endif

#if defined (EXE_TIMER_ENABLED)
    MCU_StopTimeCap(&mcu[0].isr0_exe);
#endif  

}

void MCU_RunISR1(void)
{
    // Clear ISR1 interrupt
    Cy_TCPWM_ClearInterrupt(SYNC_ISR1_HW, SYNC_ISR1_NUM, SYNC_ISR1_config.interruptSources);
#if defined (EXE_TIMER_ENABLED)
    MCU_StartTimeCap(&mcu[0].isr1_exe);
#endif

    // First run: disable timer reload
    if (mcu[0].isr1.count++ == 1U)
    {
        MCU_DisableTimerReload(0);
    }

    // Read sensors
    motor[0].sensor_iface_ptr->temp_ps.raw = MCU_TempSensorCalc();

    // using simple gate drivers
    motor[0].sensor_iface_ptr->digital.fault =
        !Cy_GPIO_Read(N_FAULT_HW_PORT, N_FAULT_HW_NUM);
    // Detect kill via TCPWM: counter not running indicates kill event
    if (!(Cy_TCPWM_PWM_GetStatus(PWM_U_HW, PWM_U_NUM) & CY_TCPWM_PWM_STATUS_COUNTER_RUNNING))
    {
        motor[0].sensor_iface_ptr->digital.fault = true;
    }
    motor[0].faults_ptr->flags.hw.cs_ocp =
        motor[0].sensor_iface_ptr->digital.fault ? 0b111 : 0b000; // hw faults only cover over-current without SGD

    // Direction switch
#if defined(DIR_SWITCH_PORT) // hardware direction switch
    motor[0].sensor_iface_ptr->digital.dir =
        Cy_GPIO_Read(DIR_SWITCH_PORT, DIR_SWITCH_NUM);
#elif defined(N_DIR_PUSHBTN_PORT) // push-button direction control
    static bool user_btn_prev, user_btn = true;
    user_btn_prev = user_btn;
    user_btn = Cy_GPIO_Read(N_DIR_PUSHBTN_PORT, N_DIR_PUSHBTN_NUM);

    motor[0].sensor_iface_ptr->digital.dir =
        FALL_EDGE(user_btn_prev, user_btn)
            ? ~motor[0].sensor_iface_ptr->digital.dir
            : motor[0].sensor_iface_ptr->digital.dir; // toggle switch
#endif

    // Direction LED
#if defined(DIR_LED_PORT)
    Cy_GPIO_Write(DIR_LED_PORT, DIR_LED_NUM,
                  motor[0].sensor_iface_ptr->digital.dir ? CYBSP_LED_STATE_ON : CYBSP_LED_STATE_OFF);
#endif

    // Brake switch
#if defined(N_BRK_SWITCH_PORT)
    motor[0].sensor_iface_ptr->digital.brk =
        !Cy_GPIO_Read(N_BRK_SWITCH_PORT, N_BRK_SWITCH_NUM);
#else
    motor[0].sensor_iface_ptr->digital.brk = 0x0; // no brake switch
#endif

    // Voltage reading for offset protection fault
    if (true == motor[0].vars_ptr->curr_off_check_enable)
    {
        MCU_ComputeOffsetVoltage(0);
    }

    // Control ISR1
    STATE_MACHINE_RunISR1(&motor[0]);

#if (PG_OUT_ENABLED_MASK) && defined(PG_OUT_ENABLED)
    PgOut_UpdateState();
#endif

    // SW fault LED
#if defined(N_FAULT_LED_SW_PORT) // separate LEDs for hw and sw faults
    Cy_GPIO_Write(N_FAULT_LED_SW_PORT, N_FAULT_LED_SW_NUM,
                  (bool)(!motor[0].faults_ptr->flags_latched.sw.reg));
#elif defined(FAULT_LED_ALL_PORT) // one LED for all faults
    Cy_GPIO_Write(FAULT_LED_ALL_PORT, FAULT_LED_ALL_NUM,
                  motor[0].faults_ptr->flags_latched.all ? CYBSP_LED_STATE_ON : CYBSP_LED_STATE_OFF);
#endif
#if (DRIVE_ENABLE_CONTROL_POT)
    DriveEnableControlforPot(&motor[0]);  // Update drive enable/disable based on potentiometer command (Motor 0)
#endif
#if defined (EXE_TIMER_ENABLED)
    MCU_StopTimeCap(&mcu[0].isr1_exe);
    //Process the execution time calculation
    MCU_ProcessTimeCapISR1(&mcu[0].isr0_exe);
    MCU_ProcessTimeCapISR1(&mcu[0].isr1_exe);
#endif
    
    // Watchdog kick
#if defined(CY_USING_HAL)
    cyhal_wdt_kick(&mcu[0].wdt_obj);
#endif
#if (CPU_LOAD_CALC_ENABLED)
    StopWatchRun(&mcu[0].cpu_calc.timer);  /* Advance CPU load measurement timer (tick every ts1) */
#endif

}

/******************************************************************************/
void MCU_Init(uint8_t motor_id)
{
    MCU_InitChipInfo();
    MCU_InitInterrupts();
    MCU_InitADCs();
    MCU_InitTimers();
    
#if MTB_OSCILLOSCOPE_MAX_CH > 0 /*if scope is enabled*/
    static bool oscilloscope_initialized = false;
    if (!oscilloscope_initialized)
    {
        mtb_oscilloscope_init((uint32_t)motor[0].params_ptr->sys.samp.fs0);
        oscilloscope_initialized = true;
    }
#endif

    // Initial direction: positive
    motor[motor_id].sensor_iface_ptr->digital.dir = true; // initial direction is positive

#if (PG_OUT_ENABLED_MASK) && defined(PG_OUT_ENABLED)
    PgOut_Init();
#endif
}

void MCU_EnterCriticalSection(void)
{
    mcu[0].interrupt.state = Cy_SysLib_EnterCriticalSection();
}

void MCU_ExitCriticalSection(void)
{
    Cy_SysLib_ExitCriticalSection(mcu[0].interrupt.state);
}

void MCU_GateDriverEnterHighZ(uint8_t motor_id)
{
    uint8_t phase_control = (motor_id>>5)&0x7;  //Special handling to control  driver per phase, Bit 7 - Phase W, Bit 6 - Phase V, Bit 5 - Phase U
    uint8_t motor_inst    =  motor_id &0x1F;

    MCU_RestartKilledPWMs(motor_id);

    if ((phase_control == 0) ||(phase_control == 0x7) ) //Control all the 3 phases 
    {
        if(motor_inst == MOTOR_CTRL_ID_MOTOR0)  /*Motor 0*/
        {
            MCU_PhaseUEnterHighZ();
            MCU_PhaseVEnterHighZ();
            MCU_PhaseWEnterHighZ();
        }
    }
    else 
    {
        if(motor_inst == MOTOR_CTRL_ID_MOTOR0)  /*Motor 0*/
        {
            if(phase_control&0x1){MCU_PhaseUEnterHighZ(); }  //Phase U control enabled
            if(phase_control&0x2){MCU_PhaseVEnterHighZ(); }  //Phase V control enabled
            if(phase_control&0x4){MCU_PhaseWEnterHighZ(); }  //Phase W control enabled
        }           
    }
}

void MCU_GateDriverExitHighZ(uint8_t motor_id)
{
    uint8_t phase_control = (motor_id>>5)&0x7;  //Special handling to control gate driver per phase separately, Bit 7 - Phase W, Bit 6 - Phase V, Bit 5 - Phase U
    uint8_t motor_inst    =  motor_id &0x1F;

    MCU_RestartKilledPWMs(motor_id);

    if ((phase_control == 0) ||(phase_control == 0x7) ) //Control all the 3 phases 
    {
        if(motor_inst == MOTOR_CTRL_ID_MOTOR0)  /*Motor 0*/
        {
            MCU_PhaseUExitHighZ();
            MCU_PhaseVExitHighZ();
            MCU_PhaseWExitHighZ();
        }
    } 
    else
    {
        if(motor_inst == MOTOR_CTRL_ID_MOTOR0)  /*Motor 0*/
        {
            if(phase_control&0x1){MCU_PhaseUExitHighZ(); }  //Phase U control enabled
            if(phase_control&0x2){MCU_PhaseVExitHighZ(); }  //Phase V control enabled
            if(phase_control&0x4){MCU_PhaseWExitHighZ(); }  //Phase W control enabled
        }
    }

}
void MCU_StartPeripherals(uint8_t motor_id)
{
    // Enter critical section to avoid ISR interference during peripheral setup
    MCU_EnterCriticalSection();
    
#if defined (EXE_TIMER_ENABLED)
    //Start Execution time capture timer
    Cy_TCPWM_Counter_Enable(EXE_TIMER_HW, EXE_TIMER_NUM);
    Cy_TCPWM_TriggerStart_Single(EXE_TIMER_HW, EXE_TIMER_NUM);   
#endif

    // Enable interrupts
    NVIC_EnableIRQ(mcu[0].interrupt.nvic_adc0_isr0);
    NVIC_EnableIRQ(mcu[0].interrupt.nvic_sync_isr1);

    // Enable PWM modules
    Cy_TCPWM_PWM_Enable(ADC0_ISR0_HW, ADC0_ISR0_NUM);
    Cy_TCPWM_PWM_Enable(ADC1_ISR0_HW, ADC1_ISR0_NUM);
    Cy_TCPWM_PWM_Enable(PWM_U_HW, PWM_U_NUM);
    Cy_TCPWM_PWM_Enable(PWM_V_HW, PWM_V_NUM);
    Cy_TCPWM_PWM_Enable(PWM_W_HW, PWM_W_NUM);
    Cy_TCPWM_PWM_Enable(SYNC_ISR1_HW, SYNC_ISR1_NUM);

    // Timer reload and start
    MCU_EnableTimerReload(motor_id);
    Cy_TCPWM_TriggerStart_Single(SYNC_ISR1_HW, SYNC_ISR1_NUM); // Start PWM_U, PWM_V, PWM_W, ADC0_ISR0 and ADC1_ISR0

    // Exit critical section
    MCU_ExitCriticalSection();
}

void MCU_StopPeripherals(uint8_t motor_id)
{
    // Enter critical section to safely disable peripherals
    MCU_EnterCriticalSection();

    // Disable PWM modules in reverse order
    Cy_TCPWM_PWM_Disable(SYNC_ISR1_HW, SYNC_ISR1_NUM);
    Cy_TCPWM_PWM_Disable(PWM_W_HW, PWM_W_NUM);
    Cy_TCPWM_PWM_Disable(PWM_V_HW, PWM_V_NUM);
    Cy_TCPWM_PWM_Disable(PWM_U_HW, PWM_U_NUM);
    Cy_TCPWM_PWM_Disable(ADC1_ISR0_HW, ADC1_ISR0_NUM);
    Cy_TCPWM_PWM_Disable(ADC0_ISR0_HW, ADC0_ISR0_NUM);

    // Disable interrupts
    NVIC_DisableIRQ(mcu[0].interrupt.nvic_sync_isr1);
    NVIC_DisableIRQ(mcu[0].interrupt.nvic_adc0_isr0);

#if defined (EXE_TIMER_ENABLED)    
    // Disable Execution time capture timer
    Cy_TCPWM_Counter_Disable(EXE_TIMER_HW, EXE_TIMER_NUM);
#endif    
    // Exit critical section
    MCU_ExitCriticalSection();
}

bool MCU_FlashRead(uint8_t motor_id, PARAMS_ID_t id, PARAMS_t* ram_data)
{
    // Ensure EEPROM is initialized
    if (!mcu[0].eeprom.init_done)
    {
        MCU_FlashInit();
    }

    // Check initialization/status
    if (CY_EM_EEPROM_SUCCESS != mcu[0].eeprom.status)
    {
        return false;
    }

    // Read the RAM data from EEPROM
    mcu[0].eeprom.status = Cy_Em_EEPROM_Read(
        0u,
        ram_data,
        sizeof(PARAMS_t),
        &mcu[0].eeprom.context
    );

    if (CY_EM_EEPROM_SUCCESS != mcu[0].eeprom.status)
    {
        return false;
    }

    // Validate the read data against the requested ID
    if (ram_data->id.code        != id.code  ||
        ram_data->id.build_config  != id.build_config ||
        ram_data->id.ver           != id.ver)
    {
        return false;
    }

    return true;
}

bool MCU_FlashWrite(uint8_t motor_id, PARAMS_t* ram_data)
{
    // Ensure EEPROM is initialized
    if (!mcu[0].eeprom.init_done)
    {
        MCU_FlashInit();
    }

    // Verify initialization/status
    if (CY_EM_EEPROM_SUCCESS != mcu[0].eeprom.status)
    {
        return false;
    }

    // Enter critical section before flash update
    MCU_EnterCriticalSection();
    
    // Write to EEPROM
    mcu[0].eeprom.status = Cy_Em_EEPROM_Write(
        0U,
        ram_data,
        sizeof(PARAMS_t),
        &mcu[0].eeprom.context
    );
    
    // Exit critical section
    MCU_ExitCriticalSection();
    
    // Check write result
    if (CY_EM_EEPROM_SUCCESS != mcu[0].eeprom.status)
    {
        return false;
    }

    return true;
}

bool MCU_ArePhaseVoltagesMeasured(uint8_t motor_id)
{
    return false;
}

#if defined (EXE_TIMER_ENABLED)
/**
 * @brief  Initializes the CPU load calculation module.
 *
 * Sets up the StopWatch timer used to periodically trigger CPU load
 * measurements. Must be called after STATE_MACHINE_Init() since it
 * requires motor[0].params_ptr->sys.samp.ts1 to be valid.
 * The timer is incremented each ISR1 tick via StopWatchRun() in MCU_RunISR1().
 */
 
 /**
 * @brief  Calculates and updates the CPU load periodically.
 *
 * Called from the main loop. Each time the StopWatch timer expires
 * (every CPU_LOAD_CALC_EXERATE seconds), a 100ms idle measurement is
 * performed using Cy_SysLib_Delay(). ISRs preempt this busy-wait loop,
 * causing it to take longer than the pure idle time. The extra elapsed
 * time relative to the idle baseline (CPU_LOAD_CALC_IDLE_TASKTIME +
 * CPU_LOAD_CALC_IDLE_TASKOVERHEAD) represents ISR execution time.
 *
 * cpu_load = (end_time - idle_baseline) / end_time
 *
 * Results are stored in mcu[0].cpu_calc.cpu_load [0.0 = 0%, 1.0 = 100%].
 * If end_time exceeds CPU_LOAD_CALC_TIMEOUT, cpu_load is set to 1.0 (100%).
 */
void MCU_CPULoadCalc(void)
{
  TIMER_t *timer_ptr = &mcu[0].cpu_calc.timer;

    StopWatchInit(timer_ptr, CPU_LOAD_CALC_TIMEOUT, motor[0].params_ptr->sys.samp.ts1); 
    StopWatchReset(timer_ptr);

    Cy_SysLib_Delay((uint32_t)(CPU_LOAD_CALC_IDLE_TASKTIME * 1000U));
    float end_time = StopWatchGetTime(timer_ptr);

    if(StopWatchIsDone(timer_ptr))
    {   mcu[0].cpu_calc.cpu_load = 1.0f; } 
    else if(end_time <= 0.0f)
    {   mcu[0].cpu_calc.cpu_load = 0.0f; } /* guard: no ticks counted yet */
    else
    {
        mcu[0].cpu_calc.cpu_load = (end_time - (CPU_LOAD_CALC_IDLE_TASKTIME + CPU_LOAD_CALC_IDLE_TASKOVERHEAD)) / end_time;
        /* Clamp to [0.0, 1.0] - tick resolution can cause small negative values */
        if(mcu[0].cpu_calc.cpu_load < 0.0f) { mcu[0].cpu_calc.cpu_load = 0.0f; }
        if(mcu[0].cpu_calc.cpu_load > 1.0f) { mcu[0].cpu_calc.cpu_load = 1.0f; }
    }
}
void MCU_StartTimeCap(MCU_TIME_CAP_t* time_cap)
{
    // Initialize start counter from hardware timer
    time_cap->start = (int32_t)(Cy_TCPWM_Counter_GetCounter(EXE_TIMER_HW, EXE_TIMER_NUM));
}

void MCU_StopTimeCap(MCU_TIME_CAP_t* time_cap)
{
    // Over flow and roll-over is OK as long as int32_t is used for 32bit timer/counters
    time_cap->stop = (int32_t)(Cy_TCPWM_Counter_GetCounter(EXE_TIMER_HW, EXE_TIMER_NUM));
    time_cap->duration_ticks = time_cap->stop - time_cap->start;
}

void MCU_ProcessTimeCapISR1(MCU_TIME_CAP_t* time_cap)
{
    // Convert ticks to seconds and compute utilization
    time_cap->duration_sec = ((float)(time_cap->duration_ticks)) * (time_cap->sec_per_tick);
    time_cap->util = time_cap->duration_sec * time_cap->inv_max_time;
}

#endif
