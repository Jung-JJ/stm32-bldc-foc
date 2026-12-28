/*
 * pi_controller.c
 *
 *  Created on: 2026. 12. 19.
 *      Author: Jung-JJ
 */

#include "pi_controller.h"

void PI_Init(PI_Controller_t *pi,
             float kp,
             float ki,
             float kaw,
             float dt,
             float out_min,
             float out_max)
{
    pi->kp = kp;
    pi->ki = ki;
    pi->kaw = kaw;

    pi->dt = dt;
    pi->integral = 0.0f;

    pi->out_min = out_min;
    pi->out_max = out_max;
}

float PI_CalculateRaw(const PI_Controller_t *pi,
                      float reference,
                      float feedback)
{
    float error = reference - feedback;

    return pi->kp * error + pi->integral;
}

void PI_UpdateIntegral(PI_Controller_t *pi,
                       float reference,
                       float feedback,
                       float u_raw,
                       float u_sat)
{
    float error = reference - feedback;

    pi->integral += pi->dt *
                   (pi->ki * error +
                    pi->kaw * (u_sat - u_raw));
}

void PI_Reset(PI_Controller_t *pi)
{
    pi->integral = 0.0f;
}
