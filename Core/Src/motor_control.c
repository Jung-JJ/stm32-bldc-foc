/*
 * motor_control.c
 *
 *  Created on: 2026. 12. 19.
 *      Author: Jung-JJ
 */


#include "motor_control.h"
#include "motor_pwm.h"
#include "motor_safety.h"
#include "current_control.h"
#include "encoder.h"
#include "current_sensor.h"

extern volatile uint8_t debug_alignment_done;

volatile uint8_t debug_motor_start_error = 0U;

HAL_StatusTypeDef Motor_Start(void)
{
    float angle;
    uint32_t adc_count;

    debug_motor_start_error = 0U;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    /* 1. Fault 검사 */
    if (MotorSafety_IsFaultLatched())
    {
        debug_motor_start_error = 1U;
        goto fail;
    }

    /* 2. 정렬 완료 검사 */
    if (debug_alignment_done == 0U)
    {
        debug_motor_start_error = 2U;
        goto fail;
    }

    /* 3. 전류 센서 Calibration 검사 */
    if (debug_calibration_done == 0U)
    {
        debug_motor_start_error = 3U;
        goto fail;
    }

    /* 4. 엔코더 유효성 검사 */
    if (!Encoder_GetControlAngle(&angle))
    {
        debug_motor_start_error = 4U;
        goto fail;
    }

    /* 이미 동작 중이면 반환 */
    if (current_control_enabled != 0U)
    {
        __set_PRIMASK(primask);
        return HAL_OK;
    }

    /* 5. 초기 상태 설정 */
    Motor_Driver_Disable();

    CurrentControl_Reset();

    current_id_ref = 0.0f;
    current_iq_ref = 0.0f;

    /* 6. PWM 초기 Duty 설정 */
    if (Motor_PWM_SetDuty(0.5f, 0.5f, 0.5f) != HAL_OK)
    {
        debug_motor_start_error = 6U;
        goto fail;
    }

    adc_count = debug_adc_irq_count;

    /* ADC 인터럽트 실행 허용 */
    __set_PRIMASK(primask);

    /* PWM Preload 반영 대기 */
    HAL_Delay(1);

    __disable_irq();

    /* 7. ADC 동작 확인 */
    if ((uint32_t)(debug_adc_irq_count - adc_count) < 2U)
    {
        debug_motor_start_error = 7U;
        goto fail;
    }

    if ((DWT->CYCCNT - debug_adc_last_cycle) >
        (SystemCoreClock / 10000U))
    {
        debug_motor_start_error = 7U;
        goto fail;
    }

    /* 8. 활성화 직전 상태 재검사 */
    if (MotorSafety_IsFaultLatched())
    {
        debug_motor_start_error = 1U;
        goto fail;
    }

    if (debug_calibration_done == 0U)
    {
        debug_motor_start_error = 3U;
        goto fail;
    }

    if (!Encoder_GetControlAngle(&angle))
    {
        debug_motor_start_error = 4U;
        goto fail;
    }

    /* 9. 실제 드라이버 활성화 */
    Motor_Driver_Enable();

    /* 10. 전류 폐루프 활성화 */
    current_control_enabled = 1U;

    __set_PRIMASK(primask);

    return HAL_OK;

fail:

    Motor_Stop();

    __set_PRIMASK(primask);

    return HAL_ERROR;
}

void Motor_Stop(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    Motor_Driver_Disable();

    current_control_enabled = 0U;

    current_id_ref = 0.0f;
    current_iq_ref = 0.0f;

    CurrentControl_Reset();

    Motor_PWM_SetDuty(0.5f, 0.5f, 0.5f);

    __set_PRIMASK(primask);
}
