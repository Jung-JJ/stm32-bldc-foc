/*
 * foc_control.c
 *
 *  Created on: 2026. 12. 16.
 *      Author: Jung-JJ
 */


#include "foc_control.h"
#include "foc_math.h"
#include "motor_pwm.h"

HAL_StatusTypeDef FOC_SetVoltageDQ(float vd,
                                  float vq,
                                  float theta,
                                  float vdc)
{
    float v_alpha;
    float v_beta;

    float v_u;
    float v_v;
    float v_w;

    /* Inverse Park */
    FOC_InversePark(vd,
                    vq,
                    theta,
                    &v_alpha,
                    &v_beta);

    /* Inverse Clarke */
    FOC_InverseClarke(v_alpha,
                      v_beta,
                      &v_u,
                      &v_v,
                      &v_w);

    /* Voltage -> PWM Duty */
    return Motor_PWM_SetVoltage(v_u,
                                v_v,
                                v_w,
                                vdc);
}
