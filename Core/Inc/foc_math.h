/*
 * foc_math.h
 *
 *  Created on: 2026. 12. 16.
 *      Author: Jung-JJ
 */

#ifndef INC_FOC_MATH_H_
#define INC_FOC_MATH_H_

#include <stdbool.h>

bool FOC_LimitVoltage(float *vd,
                      float *vq,
                      float v_max);

void FOC_InverseClarke(float alpha,
                      float beta,
                      float *u,
                      float *v,
                      float *w);

void FOC_InversePark(float d,
                     float q,
                     float theta,
                     float *alpha,
                     float *beta);

void FOC_Clarke(float iu, float iv,
                float *i_alpha, float *i_beta);

void FOC_Park(float i_alpha, float i_beta,
              float theta, float *id, float *iq);

#endif /* INC_FOC_MATH_H_ */
