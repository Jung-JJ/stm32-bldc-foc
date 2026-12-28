/*
 * motor_pwm.c
 *
 *  Created on: 2026. 12. 16.
 *      Author: Jung-JJ
 */

#include "motor_pwm.h"
#include "tim.h"
#include "motor_safety.h"

void Motor_Driver_Enable(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    if (!MotorSafety_IsFaultLatched())
    {
        HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port,
                          MOTOR_EN_Pin,
                          GPIO_PIN_SET);
    }

    __set_PRIMASK(primask);
}

void Motor_Driver_Disable(void)
{
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port,
                      MOTOR_EN_Pin,
                      GPIO_PIN_RESET);
}

HAL_StatusTypeDef Motor_PWM_Start(void)
{
    /* 드라이버 비활성화 상태에서 PWM 초기화 */
    Motor_Driver_Disable();

    /* 초기 Duty Cycle 0% 설정 */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);

    /* 초기 CCR 값 반영 */
    HAL_TIM_GenerateEvent(&htim1, TIM_EVENTSOURCE_UPDATE);

    /* 3상 PWM 출력 시작 */
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
    {
        Motor_SafeStop();
        return HAL_ERROR;
    }

    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK)
    {
        Motor_SafeStop();
        return HAL_ERROR;
    }

    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK)
    {
        Motor_SafeStop();
        return HAL_ERROR;
    }

    return HAL_OK;
}

HAL_StatusTypeDef Motor_PWM_SetDuty(float duty_u,
                                  float duty_v,
                                  float duty_w)
{
    uint32_t arr;

    /* Duty 범위 검사 */
    if (!(duty_u >= 0.0f && duty_u <= 1.0f) ||
        !(duty_v >= 0.0f && duty_v <= 1.0f) ||
        !(duty_w >= 0.0f && duty_w <= 1.0f))
    {
        return HAL_ERROR;
    }

    /* ARR 값 읽기 */
    arr = __HAL_TIM_GET_AUTORELOAD(&htim1);

    /* 각 상의 CCR 설정 */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1,
                          (uint32_t)(duty_u * arr));

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2,
                          (uint32_t)(duty_v * arr));

    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3,
                          (uint32_t)(duty_w * arr));

    return HAL_OK;
}

HAL_StatusTypeDef Motor_PWM_SetVoltage(float voltage_u,
                                     float voltage_v,
                                     float voltage_w,
                                     float vdc)
{
    float duty_u;
    float duty_v;
    float duty_w;

    /* DC Bus 전압 검사 */
    if (!(vdc > 0.0f))
    {
        return HAL_ERROR;
    }

    /* Voltage to Duty 변환 */
    duty_u = (voltage_u / vdc) + 0.5f;
    duty_v = (voltage_v / vdc) + 0.5f;
    duty_w = (voltage_w / vdc) + 0.5f;

    return Motor_PWM_SetDuty(duty_u, duty_v, duty_w);
}

HAL_StatusTypeDef Motor_PWM_Stop(void)
{
    HAL_StatusTypeDef status = HAL_OK;

    /* Stop PWM channels */
    if (HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1) != HAL_OK)
    {
        status = HAL_ERROR;
    }

    if (HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2) != HAL_OK)
    {
        status = HAL_ERROR;
    }

    if (HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3) != HAL_OK)
    {
        status = HAL_ERROR;
    }

    /* Reset CCR values */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);

    return status;
}

HAL_StatusTypeDef Motor_SafeStop(void)
{
    /* Disable motor driver first */
    Motor_Driver_Disable();

    /* Stop PWM generation */
    return Motor_PWM_Stop();
}
