/*
 * motor_safety.c
 *
 *  Created on: 2026. 12. 17.
 *      Author: Jung-JJ
 */


#include "motor_safety.h"
#include "motor_pwm.h"
#include "current_sensor.h"
#include <math.h>

#define MOTOR_CURRENT_LIMIT  4.0f

/* 자동 시험 중 평균 전류 보호
 * 순간값은 노이즈로 튀어서 약 10ms 평균으로 판단 */
#define AUTO_TEST_PHASE_AVG_LIMIT  0.6f
#define AUTO_TEST_AVG_ALPHA        0.005f   /* 50us / 10ms */

volatile uint8_t auto_test_current_guard = 0U;

static uint8_t auto_guard_active = 0U;
static float auto_avg_iu = 0.0f;
static float auto_avg_iv = 0.0f;

static volatile bool fault_latched = false;

volatile uint8_t debug_safety_reason = 255U;

bool MotorSafety_CheckMeasuredCurrent(void)
{
    float iu;
    float iv;

    /* 전류 측정 */
    if (CurrentSensor_GetCurrent(&iu, &iv) != HAL_OK)
    {
        debug_safety_reason = FAULT_ADC;

        fault_latched = true;

        Motor_SafeStop();

        return false;
    }

    return MotorSafety_CheckCurrent(iu, iv);
}

bool MotorSafety_CheckCurrent(float iu, float iv)
{
    float iw = -iu - iv;

    if (fault_latched)
    {
        debug_safety_reason = FAULT_LATCHED;

        return false;
    }

    if (!isfinite(iu) ||
        !isfinite(iv) ||
        !isfinite(iw) ||
        fabsf(iu) > MOTOR_CURRENT_LIMIT ||
        fabsf(iv) > MOTOR_CURRENT_LIMIT ||
        fabsf(iw) > MOTOR_CURRENT_LIMIT)
    {
        debug_safety_reason = FAULT_OVERCURRENT;

        fault_latched = true;

        Motor_SafeStop();

        return false;
    }

    debug_safety_reason = FAULT_NONE;

    return true;
}

static float Median3(float a, float b, float c)
{
    float temp;

    if (a > b)
    {
        temp = a;
        a = b;
        b = temp;
    }

    if (b > c)
    {
        temp = b;
        b = c;
        c = temp;
    }

    if (a > b)
    {
        temp = a;
        a = b;
        b = temp;
    }

    return b;
}

bool MotorSafety_CheckZeroCurrent(void)
{
    float iu[3];
    float iv[3];

    if (fault_latched)
    {
        debug_safety_reason = FAULT_LATCHED;
        return false;
    }

    for (uint8_t i = 0; i < 3; i++)
    {
        if (CurrentSensor_GetCurrent(&iu[i], &iv[i]) != HAL_OK)
        {
            debug_safety_reason = FAULT_ADC;
            fault_latched = true;
            Motor_SafeStop();
            return false;
        }

        if (!isfinite(iu[i]) || !isfinite(iv[i]))
        {
            debug_safety_reason = FAULT_OVERCURRENT;
            fault_latched = true;
            Motor_SafeStop();
            return false;
        }
    }

    /* 한 번 튄 값은 버리고 중앙값으로 검사 */
    return MotorSafety_CheckCurrent(Median3(iu[0], iu[1], iu[2]),
                                    Median3(iv[0], iv[1], iv[2]));
}

void MotorSafety_Trip(uint8_t reason)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    Motor_Driver_Disable();

    if (!fault_latched)
    {
        debug_safety_reason = reason;
        fault_latched = true;
    }

    __set_PRIMASK(primask);
}

bool MotorSafety_CheckCurrentISR(float iu, float iv)
{
    float iw;
    float peak_current;

    if (fault_latched)
    {
        return false;
    }

    iw = -(iu + iv);

    /* 전류 데이터 유효성 검사 */
    if (!isfinite(iu) ||
        !isfinite(iv) ||
        !isfinite(iw))
    {
        MotorSafety_Trip(FAULT_CURRENT_INVALID);
        return false;
    }

    /* 3상 전류 중 최대 절댓값 */
    peak_current = fmaxf(fabsf(iu), fabsf(iv));
    peak_current = fmaxf(peak_current, fabsf(iw));

    /* 자동 시험 중 평균 전류 보호 */
    if (auto_test_current_guard)
    {
        if (auto_guard_active == 0U)
        {
            auto_guard_active = 1U;
            auto_avg_iu = 0.0f;
            auto_avg_iv = 0.0f;
        }

        auto_avg_iu += AUTO_TEST_AVG_ALPHA * (iu - auto_avg_iu);
        auto_avg_iv += AUTO_TEST_AVG_ALPHA * (iv - auto_avg_iv);

        float avg_peak = fmaxf(fabsf(auto_avg_iu), fabsf(auto_avg_iv));
        avg_peak = fmaxf(avg_peak, fabsf(auto_avg_iu + auto_avg_iv));

        if (avg_peak > AUTO_TEST_PHASE_AVG_LIMIT)
        {
            MotorSafety_Trip(FAULT_AUTO_TEST_CURRENT);
            return false;
        }
    }
    else
    {
        auto_guard_active = 0U;
    }

    /* 순간 과전류 보호 */
    if (peak_current > MOTOR_CURRENT_LIMIT)
    {
        MotorSafety_Trip(FAULT_OVERCURRENT);
        return false;
    }

    debug_safety_reason = FAULT_NONE;

    return true;
}

bool MotorSafety_IsFaultLatched(void)
{
    return fault_latched;
}
