/*******************************************************************************
* File Name:   PgOut.c
*
* Related Document: See README.md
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

#include "PgOut.h"
#include "cycfg_pins.h"
#include "MotorCtrlLibConfig.h"

#if (PG_OUT_ENABLED_MASK) && defined(PG_OUT_ENABLED)

#include "Controller.h"
#include "cy_gpio.h"
#include <math.h>

#define PGOUT_TWO_PI (6.28318530717958647692f)
#define PGOUT_LPF_TC (2048.0f)
#define PGOUT_LPF_ALPHA (1.0f / PGOUT_LPF_TC)

static float pgout_freq_filt;
static float pgout_angle;
static float pgout_delta;
static float pgout_freq_scale;

static bool PgOut_IsActive(void)
{
    STATE_ID_t state = motor[0].sm_ptr->current;

    return (state == Volt_OL) ||
           (state == Speed_CL) ||
#if defined(CTRL_METHOD_RFO) || defined(CTRL_METHOD_SFO)
           (state == Speed_OL_To_CL) ||
           (state == High_Freq) ||
#endif
#if defined(CTRL_METHOD_RFO)
           (state == Current_OL) ||
           (state == Current_CL) ||
           (state == Position_CL) ||
           (state == Catch_Spin) ||
#elif defined(CTRL_METHOD_SFO)
           (state == Torque_CL) ||
#elif defined(CTRL_METHOD_TBC)
           (state == Current_CL) ||
#endif
           false;
}

void PgOut_Init(void)
{
    float fs0 = motor[0].params_ptr->sys.samp.fs0;
    float pole_count = motor[0].params_ptr->motor.P;

    pgout_freq_filt = 0.0f;
    pgout_angle = 0.0f;
#if (PGOUT_PPR > 0U)
    pgout_delta = 1.0f / (2.0f * (float)PGOUT_PPR);
#else
    pgout_delta = 0.0f;
#endif
    pgout_freq_scale = 2.0f / (PGOUT_TWO_PI * fs0 * pole_count);
    Cy_GPIO_Clr(PG_OUT_PORT, PG_OUT_NUM);
}

RAMFUNC_BEGIN
void PgOut_Run(void)
{
    if (pgout_delta == 0.0f)
    {
        return;
    }

    float rotor_freq = motor[0].vars_ptr->w_final.elec * pgout_freq_scale;

    pgout_freq_filt += PGOUT_LPF_ALPHA * (rotor_freq - pgout_freq_filt);
    pgout_angle += fabsf(pgout_freq_filt);

    if (pgout_angle >= pgout_delta)
    {
        pgout_angle -= pgout_delta;
        Cy_GPIO_Inv(PG_OUT_PORT, PG_OUT_NUM);
    }
}
RAMFUNC_END

void PgOut_UpdateState(void)
{
    if (!PgOut_IsActive())
    {
        PgOut_Reset();
    }
}

void PgOut_Reset(void)
{
    pgout_freq_filt = 0.0f;
    pgout_angle = 0.0f;
    Cy_GPIO_Clr(PG_OUT_PORT, PG_OUT_NUM);
}

#endif