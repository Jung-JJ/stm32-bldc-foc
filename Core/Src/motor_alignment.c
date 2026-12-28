/*
 * motor_alignment.c
 *
 *  Created on: 2026. 12. 17.
 *      Author: Jung-JJ
 */


#include "motor_alignment.h"
#include "motor_pwm.h"
#include "motor_safety.h"
#include "current_sensor.h"
#include "foc_control.h"
#include "encoder.h"
#include "motor_config.h"

#define ALIGN_VD         3.0f
#define ALIGN_RAMP_MS    1000U
#define ALIGN_ROTATE_MS  2000U
#define ALIGN_HOLD_MS    2000U

#define ALIGN_TWO_PI     6.28318530718f

volatile uint8_t alignment_debug_step = 0;

static HAL_StatusTypeDef Motor_RotatingAlignment(void);
static HAL_StatusTypeDef Motor_CheckCurrentOffset(void);

HAL_StatusTypeDef Motor_Align(uint16_t *zero_raw)
{
    uint32_t start_tick;
    uint32_t elapsed;
    uint16_t raw;
    float vd;

    alignment_debug_step = 0;

    Motor_Driver_Disable();

    if (zero_raw == NULL)
    {
        return HAL_ERROR;
    }

    /* 엔코더 연결 확인 */
    alignment_debug_step = 1;

    if (Encoder_CheckConnection() != HAL_OK)
    {
        goto fail;
    }

    /* PWM 시작 */
    alignment_debug_step = 2;

    if (Motor_PWM_Start() != HAL_OK)
    {
        goto fail;
    }

    /* 초기 3상 전압 명령 0V */
    alignment_debug_step = 3;

    if (FOC_SetVoltageDQ(0.0f, 0.0f, 0.0f,
                         MOTOR_DC_BUS_VOLTAGE) != HAL_OK)
    {
        goto fail;
    }

    Motor_Driver_Disable();

    HAL_Delay(10);

    /* 하드웨어 트리거 ADC 활성화 */
    alignment_debug_step = 4;

    if (CurrentSensor_Start() != HAL_OK)
    {
        goto fail;
    }

    /* PWM 시작 후 전류 센서 Offset 보정 */
    alignment_debug_step = 5;

    if (CurrentSensor_Calibrate() != HAL_OK)
    {
        goto fail;
    }

    alignment_debug_step = 6;

    if (Motor_CheckCurrentOffset() != HAL_OK)
    {
        goto fail;
    }

    /* 드라이버 활성화 전 전류 검사 */
    alignment_debug_step = 7;

    if (!MotorSafety_CheckZeroCurrent())
    {
        goto fail;
    }

    /* 드라이버 활성화 */
    Motor_Driver_Enable();
    start_tick = HAL_GetTick();

    /* 강제 정렬 */
    alignment_debug_step = 8;

    while (1)
    {
        if (!MotorSafety_CheckMeasuredCurrent())
        {
            goto fail;
        }

        elapsed = HAL_GetTick() - start_tick;

        if (elapsed >= ALIGN_RAMP_MS)
        {
            break;
        }

        /* 정렬 전압 Ramp */
        vd = ALIGN_VD *
             ((float)elapsed / (float)ALIGN_RAMP_MS);

        /* 정렬 전압 인가 */
        if (FOC_SetVoltageDQ(vd, 0.0f, 0.0f,
                             MOTOR_DC_BUS_VOLTAGE) != HAL_OK)
        {
            goto fail;
        }
    }

    /* 회전 자기장 기반 정렬 */
    alignment_debug_step = 9;

    if (Motor_RotatingAlignment() != HAL_OK)
    {
        goto fail;
    }

    /* 정렬된 위치의 엔코더 측정 */
    alignment_debug_step = 10;

    if (Encoder_ReadRaw(&raw) != HAL_OK)
    {
        goto fail;
    }

    /* 최종 전류 검사 */
    alignment_debug_step = 11;

    if (!MotorSafety_CheckMeasuredCurrent())
    {
        goto fail;
    }

    /* 모터 정지 */
    alignment_debug_step = 12;

    HAL_StatusTypeDef motor_status = Motor_SafeStop();
    HAL_StatusTypeDef adc_status = CurrentSensor_Stop();

    if (motor_status != HAL_OK || adc_status != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* 전기각 Zero Offset 저장 */
    Encoder_SetElectricalZero(raw, MOTOR_POLE_PAIRS);

    *zero_raw = raw;

    alignment_debug_step = 100;

    return HAL_OK;

fail:

    Motor_SafeStop();
    CurrentSensor_Stop();

    return HAL_ERROR;
}

static HAL_StatusTypeDef Motor_RotatingAlignment(void)
{
    uint32_t start_tick;
    uint32_t elapsed;
    uint32_t last_update = UINT32_MAX;

    float theta;

    start_tick = HAL_GetTick();

    /* 회전 자기장 생성 */
    while (1)
    {
        if (!MotorSafety_CheckMeasuredCurrent())
        {
            return HAL_ERROR;
        }

        elapsed = HAL_GetTick() - start_tick;

        if (elapsed >= ALIGN_ROTATE_MS)
        {
            break;
        }

        if (elapsed != last_update)
        {
            last_update = elapsed;

            theta = ALIGN_TWO_PI *
                    ((float)elapsed / ALIGN_ROTATE_MS);

            if (FOC_SetVoltageDQ(ALIGN_VD,
                                 0.0f,
                                 theta,
                                 MOTOR_DC_BUS_VOLTAGE) != HAL_OK)
            {
                return HAL_ERROR;
            }
        }
    }

    /* 전기각 0도에 자기장 고정 */
    if (FOC_SetVoltageDQ(ALIGN_VD,
                         0.0f,
                         0.0f,
                         MOTOR_DC_BUS_VOLTAGE) != HAL_OK)
    {
        return HAL_ERROR;
    }

    /* 회전자 안정화 대기 */
    start_tick = HAL_GetTick();

    while ((HAL_GetTick() - start_tick) < ALIGN_HOLD_MS)
    {
        if (!MotorSafety_CheckMeasuredCurrent())
        {
            return HAL_ERROR;
        }
    }

    return HAL_OK;
}

/* 드라이버를 켜기 전 2초 동안 전류가 정상인지 확인 */
static HAL_StatusTypeDef Motor_CheckCurrentOffset(void)
{
    for (uint32_t i = 0; i < 2000U; i++)
    {
        if (!MotorSafety_CheckMeasuredCurrent())
        {
            return HAL_ERROR;
        }

        HAL_Delay(1);
    }

    return HAL_OK;
}
