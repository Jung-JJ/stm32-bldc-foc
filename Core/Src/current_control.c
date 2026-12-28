/*
 * current_control.c
 *
 *  Created on: 2026. 12. 19.
 *      Author: Jung-JJ
 */


#include "current_control.h"
#include "pi_controller.h"
#include "foc_math.h"
#include "motor_config.h"

#include <math.h>
#include <stddef.h>

/* 대역폭 10Hz 기준: Kp = L * wc, Ki = R * wc, Kaw = Ki / Kp
 * (R = 3.265 ohm, L = 0.66 mH). 전류 센서 노이즈 때문에 10Hz로 낮춤 */
#define CURRENT_KP      0.041469f
#define CURRENT_KI      205.146f
#define CURRENT_KAW     4946.97f

#define CURRENT_DT      0.00005f    /* 20kHz */

#define CURRENT_MODULATION_MAX  0.95f

#define CURRENT_VMAX \
    (MOTOR_DC_BUS_VOLTAGE * 0.5f * CURRENT_MODULATION_MAX)

static PI_Controller_t pi_d;
static PI_Controller_t pi_q;

void CurrentControl_Init(void)
{
    PI_Init(&pi_d,
            CURRENT_KP,
            CURRENT_KI,
            CURRENT_KAW,
            CURRENT_DT,
            -CURRENT_VMAX,
            CURRENT_VMAX);

    PI_Init(&pi_q,
            CURRENT_KP,
            CURRENT_KI,
            CURRENT_KAW,
            CURRENT_DT,
            -CURRENT_VMAX,
            CURRENT_VMAX);
}

void CurrentControl_Reset(void)
{
    PI_Reset(&pi_d);
    PI_Reset(&pi_q);
}

bool CurrentControl_Update(float id_ref,
                           float iq_ref,
                           float id,
                           float iq,
                           float *vd,
                           float *vq)
{
    if (vd == NULL || vq == NULL)
    {
        return false;
    }

    *vd = 0.0f;
    *vq = 0.0f;

    /* Input validity check */
    if (!isfinite(id_ref) ||
        !isfinite(iq_ref) ||
        !isfinite(id) ||
        !isfinite(iq))
    {
        return false;
    }

    /* Raw PI output */
    float vd_raw = PI_CalculateRaw(&pi_d, id_ref, id);
    float vq_raw = PI_CalculateRaw(&pi_q, iq_ref, iq);

    float vd_sat = vd_raw;
    float vq_sat = vq_raw;

    /* Voltage vector saturation */
    if (!FOC_LimitVoltage(&vd_sat,
                          &vq_sat,
                          CURRENT_VMAX))
    {
        return false;
    }

    /* Back-calculation anti-windup */
    PI_UpdateIntegral(&pi_d,
                      id_ref,
                      id,
                      vd_raw,
                      vd_sat);

    PI_UpdateIntegral(&pi_q,
                      iq_ref,
                      iq,
                      vq_raw,
                      vq_sat);

    /* Integral validity check */
    if (!isfinite(pi_d.integral) ||
        !isfinite(pi_q.integral))
    {
        CurrentControl_Reset();
        return false;
    }

    /* Final output */
    *vd = vd_sat;
    *vq = vq_sat;

    return true;
}
