/*
 * speed_control.c
 *
 *  Created on: 2026. 12. 19.
 *      Author: Jung-JJ
 */

#include "speed_control.h"
#include "pi_controller.h"
#include <math.h>
#include <stdint.h>

#define SPEED_KP       0.0003f
#define SPEED_KI       0.0001f
#define SPEED_IQ_FF    0.03f
#define SPEED_IQ_START_BOOST  0.005f
#define SPEED_BOOST_RPM       10.0f

/* 30RPM에서 멈칫거려서 저속에서만 게인과 기동 보상을 올림
 * 위치 제어는 기본 값에서 잘 멈춰서 속도 제어에만 적용 */
#define LOW_SPEED_KP              0.0006f
#define LOW_SPEED_IQ_START_BOOST  0.025f
#define LOW_SPEED_BOOST_RPM       30.0f
#define LOW_SPEED_FULL_RPM        40.0f   /* 여기까지 저속 값 */
#define LOW_SPEED_END_RPM         60.0f   /* 여기부터 기본 값, 사이는 섞음 */

#define SPEED_KAW      10.0f
#define SPEED_DT       0.020f
#define SPEED_IQ_MAX   1.5f

/* 위치 제어에서 목표 근처에 멈췄을 때 쓰는 값 */
#define POSITION_IQ_FF        0.023f  /* 위치 제어의 기본 마찰 보상 (속도 제어는 0.03) */
#define POSITION_STICTION_IQ  0.035f
#define POSITION_STALL_RPM    2.0f
#define POSITION_STALL_KI     0.0015f

static PI_Controller_t pi_speed;

volatile float debug_speed_error = 0.0f;
volatile float debug_speed_integral = 0.0f;
volatile float debug_speed_iq_ff = 0.0f;

void SpeedControl_Init(void)
{
    PI_Init(&pi_speed,
            SPEED_KP,
            SPEED_KI,
            SPEED_KAW,
            SPEED_DT,
            -SPEED_IQ_MAX,
             SPEED_IQ_MAX);
}

void SpeedControl_Reset(void)
{
    PI_Reset(&pi_speed);

    debug_speed_error = 0.0f;
}

/* 저속 값을 섞는 비율: 0이면 기본 값, 1이면 저속 값 */
static float SpeedControl_LowSpeedRatio(float reference)
{
    float ref_abs = fabsf(reference);

    if (ref_abs >= LOW_SPEED_END_RPM)
    {
        return 0.0f;
    }

    if (ref_abs > LOW_SPEED_FULL_RPM)
    {
        return (LOW_SPEED_END_RPM - ref_abs) /
               (LOW_SPEED_END_RPM - LOW_SPEED_FULL_RPM);
    }

    return fminf(ref_abs / 10.0f, 1.0f);
}

static float SpeedControl_UpdateInternal(float reference,
                                        float feedback,
                                        float dt,
                                        uint8_t position_mode)
{
    if (!isfinite(reference) ||
        !isfinite(feedback) ||
        !isfinite(dt) ||
        dt <= 0.0f ||
        dt > 0.05f)
    {
        SpeedControl_Reset();
        debug_speed_iq_ff = 0.0f;
        return 0.0f;
    }

    pi_speed.dt = dt;

    /* 기본 게인 */
    pi_speed.kp = SPEED_KP;
    pi_speed.ki = SPEED_KI;

    /* 위치 제어 중 저속 정지 상태의 적분 보상 */
    if (position_mode != 0U &&
        fabsf(reference) > 0.0f &&
        fabsf(reference) <= 10.0f &&
        fabsf(feedback) <= POSITION_STALL_RPM)
    {
        pi_speed.ki = POSITION_STALL_KI;
    }

    /* 속도 오차 계산 */
    debug_speed_error = reference - feedback;

    /* 마찰 보상 + 기동 보상 */
    float boost_ratio = 1.0f -
        fminf(fabsf(feedback) / SPEED_BOOST_RPM, 1.0f);

    float base_iq_ff = (position_mode != 0U) ?
        POSITION_IQ_FF : SPEED_IQ_FF;

    float iq_ff = (base_iq_ff +
                   SPEED_IQ_START_BOOST * boost_ratio)
                  * fminf(fabsf(reference) / 10.0f, 1.0f);

    /* 저속 속도 제어: 저속 값으로 섞기 */
    float low_speed_ratio = (position_mode == 0U) ?
        SpeedControl_LowSpeedRatio(reference) : 0.0f;

    if (low_speed_ratio > 0.0f)
    {
        float low_boost_ratio = 1.0f -
            fminf(fabsf(feedback) / LOW_SPEED_BOOST_RPM, 1.0f);

        float low_iq_ff = (SPEED_IQ_FF +
                           LOW_SPEED_IQ_START_BOOST * low_boost_ratio)
                          * fminf(fabsf(reference) / 10.0f, 1.0f);

        iq_ff += low_speed_ratio * (low_iq_ff - iq_ff);

        pi_speed.kp = SPEED_KP +
            low_speed_ratio * (LOW_SPEED_KP - SPEED_KP);
    }

    /* 위치 제어 전용 정지 마찰 보상 */
    if (position_mode != 0U && fabsf(reference) > 0.0f)
    {
        float ratio = 1.0f -
            fminf(
                fmaxf(
                    (fabsf(feedback) - POSITION_STALL_RPM) /
                    (SPEED_BOOST_RPM - POSITION_STALL_RPM),
                    0.0f
                ),
                1.0f
            );

        float iq_min = POSITION_STICTION_IQ * ratio;

        iq_ff = fmaxf(iq_ff, iq_min);
    }

    /* 방향 적용 */
    if (reference < 0.0f)
    {
        iq_ff = -iq_ff;
    }

    debug_speed_iq_ff = iq_ff;

    /* PI + Feedforward */
    float iq_raw = PI_CalculateRaw(&pi_speed,
                                   reference,
                                   feedback) + iq_ff;

    /* 전류 제한 */
    float iq_sat = fminf(fmaxf(iq_raw, -SPEED_IQ_MAX),
                         SPEED_IQ_MAX);

    /* Anti-windup */
    PI_UpdateIntegral(&pi_speed,
                      reference,
                      feedback,
                      iq_raw,
                      iq_sat);

    debug_speed_integral = pi_speed.integral;

    return iq_sat;
}

/* 속도 제어 */
float SpeedControl_Update(float reference,
                          float feedback,
                          float dt)
{
    return SpeedControl_UpdateInternal(reference,
                                       feedback,
                                       dt,
                                       0U);
}

/* 위치 제어 전용 */
float SpeedControl_UpdatePosition(float reference,
                                  float feedback,
                                  float dt)
{
    return SpeedControl_UpdateInternal(reference,
                                       feedback,
                                       dt,
                                       1U);
}
