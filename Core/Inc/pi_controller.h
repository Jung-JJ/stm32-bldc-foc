/*
 * pi_controller.h
 *
 *  Created on: 2026. 12. 19.
 *      Author: Jung-JJ
 */

#ifndef INC_PI_CONTROLLER_H_
#define INC_PI_CONTROLLER_H_

typedef struct
{
    float kp;
    float ki;
    float kaw;

    float dt;
    float integral;

    float out_min;
    float out_max;

} PI_Controller_t;

void PI_Init(PI_Controller_t *pi,
             float kp,
             float ki,
             float kaw,
             float dt,
             float out_min,
             float out_max);

void PI_Reset(PI_Controller_t *pi);

float PI_CalculateRaw(const PI_Controller_t *pi,
                      float reference,
                      float feedback);

void PI_UpdateIntegral(PI_Controller_t *pi,
                       float reference,
                       float feedback,
                       float u_raw,
                       float u_sat);

#endif /* INC_PI_CONTROLLER_H_ */
