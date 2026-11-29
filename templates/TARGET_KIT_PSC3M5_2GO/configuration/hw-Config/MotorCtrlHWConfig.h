/*******************************************************************************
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

#pragma once

#include "General.h"

#define MOTOR_CTRL_MOTOR0_ENABLED  (1U)  /*Always true, minimum one motor should be configured*/
/* Temperature sensor configurations */
#define ACTIVE_TEMP_SENSOR           false        // Not supported in default board, Active IC (e.g. MCP9700T-E/TT) vs Passive NTC (e.g. NCP18WF104J03RB)
#if (ACTIVE_TEMP_SENSOR)
#define TEMP_SENSOR_1D_MV  (10.0f)  //mV
#define TEMP_SENSOR_0D_MV  (-250.0f) //mV
#define TEMP_SENSOR_SCALE  ((TEMP_SENSOR_1D_MV * (1 << 12U))/(ADC_VREF_GAIN * CY_CFG_PWR_VDDA_MV))
#define TEMP_SENSOR_OFFSET ((TEMP_SENSOR_SCALE/TEMP_SENSOR_1D_MV)*TEMP_SENSOR_0D_MV) 
#endif
extern  TEMP_SENS_LUT_t     Temp_Sens_LUT;


/* PWM configurations*/
#define PWM_INVERSION       (false)
#define PWM_TRIG_ADVANCE    (0U)        // [ticks]

/* Miscellaneous BSP definitions */
#define KIT_ID                (0x000CUL)    // For GUI's recognition of HW
/* CPU load calculation configuration */
#define CPU_LOAD_CALC_ENABLED           (1U)      // Set to (0U) to disable CPU load measurement
#define CPU_LOAD_CALC_TIMEOUT           (10.0f)   // [s] Overflow threshold: cpu_load set to 100% if exceeded
#define CPU_LOAD_CALC_IDLE_TASKTIME     (0.100f)  // [s] Idle busy-wait measurement window
#define CPU_LOAD_CALC_IDLE_TASKOVERHEAD (0.000f)  // [s] Known overhead to subtract from idle measurement


