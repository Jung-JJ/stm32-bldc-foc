/*
 * foc_math.c
 *
 *  Created on: 2026. 12. 16.
 *      Author: Jung-JJ
 */

#include "foc_math.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>

#define FOC_SQRT3_BY_2    0.8660254038f

void FOC_InverseClarke(float alpha,
                      float beta,
                      float *u,
                      float *v,
                      float *w)
{
    *u = alpha;

    *v = -0.5f * alpha + FOC_SQRT3_BY_2 * beta;

    *w = -0.5f * alpha - FOC_SQRT3_BY_2 * beta;
}

void FOC_InversePark(float d,
                     float q,
                     float theta,
                     float *alpha,
                     float *beta)
{
    float sin_theta = sinf(theta);
    float cos_theta = cosf(theta);

    *alpha = d * cos_theta - q * sin_theta;

    *beta = d * sin_theta + q * cos_theta;
}

void FOC_Clarke(float iu, float iv,
                float *i_alpha, float *i_beta)
{
    *i_alpha = iu;

    *i_beta = (iu + 2.0f * iv) * 0.57735026919f;
}

void FOC_Park(float i_alpha, float i_beta,
              float theta, float *id, float *iq)
{
    float sin_theta = sinf(theta);
    float cos_theta = cosf(theta);

    *id = i_alpha * cos_theta
        + i_beta * sin_theta;

    *iq = -i_alpha * sin_theta
        + i_beta * cos_theta;
}

bool FOC_LimitVoltage(float *vd,
                      float *vq,
                      float v_max)
{
    if (vd == NULL || vq == NULL)
    {
        return false;
    }

    if (!isfinite(*vd) ||
        !isfinite(*vq) ||
        !isfinite(v_max) ||
        v_max <= 0.0f)
    {
        return false;
    }

    float magnitude_sq =
        (*vd * *vd) + (*vq * *vq);

    float limit_sq = v_max * v_max;

    if (!isfinite(magnitude_sq) ||
        !isfinite(limit_sq))
    {
        return false;
    }

    if (magnitude_sq > limit_sq)
    {
        float magnitude = sqrtf(magnitude_sq);

        float scale = v_max / magnitude;

        *vd *= scale;
        *vq *= scale;
    }

    return true;
}
