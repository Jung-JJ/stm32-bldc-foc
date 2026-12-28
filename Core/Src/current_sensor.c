/*
 * current_sensor.c
 *
 *  Created on: 2026. 12. 16.
 *      Author: Jung-JJ
 */


#include "current_sensor.h"
#include "adc.h"
#include "moving_average.h"
#include "motor_safety.h"
#include "encoder.h"
#include "foc_math.h"
#include "current_control.h"
#include "motor_pwm.h"
#include "foc_control.h"
#include "motor_config.h"

#define CALIBRATION_SAMPLES 256U
#define CALIBRATION_ISR_SAMPLES 4096U

/* ACS712-05B: 185mV/A, 출력은 1/2 분압해서 ADC로 읽음 */
#define ADC_VREF            3.3f
#define ADC_MAX_VALUE       4095.0f
#define SENSOR_SENSITIVITY  0.185f
#define DIVIDER_RATIO       0.5f

/* 전류 0A일 때 정상 범위 (이론값 약 1551) */
#define ADC_OFFSET_MIN  1300.0f
#define ADC_OFFSET_MAX  1800.0f

#define CURRENT_SCALE \
    (ADC_VREF / (ADC_MAX_VALUE * SENSOR_SENSITIVITY * DIVIDER_RATIO))

/* 로그에 남기는 평균 전류: 1초 */
#define CURRENT_AVG_SAMPLES 20000U

static float offset1 = 0.0f;
static float offset2 = 0.0f;

static volatile uint8_t calibration_active = 0U;
static uint32_t calibration_sum1 = 0U;
static uint32_t calibration_sum2 = 0U;
static uint32_t calibration_count = 0U;

static MovingAverage_t filter_current1;
static MovingAverage_t filter_current2;

static float id_sum = 0.0f;
static float iq_sum = 0.0f;
static uint32_t current_avg_count = 0U;

/* Current PI Control */
volatile float current_id_ref = 0.0f;
volatile float current_iq_ref = 0.0f;
volatile uint8_t current_control_enabled = 0U;

/* Debug variables */
volatile uint8_t debug_calibration_done = 0U;
volatile float debug_offset1 = 0.0f;
volatile float debug_offset2 = 0.0f;

volatile uint32_t debug_adc_irq_count = 0U;
volatile uint32_t debug_adc_last_cycle = 0U;

volatile uint8_t debug_isr_encoder_valid = 0U;
volatile float debug_isr_electrical_angle = 0.0f;
volatile float debug_isr_id = 0.0f;
volatile float debug_isr_iq = 0.0f;
volatile float debug_isr_id_avg = 0.0f;
volatile float debug_isr_iq_avg = 0.0f;
volatile float debug_isr_vd = 0.0f;
volatile float debug_isr_vq = 0.0f;

static void CurrentSensor_UpdateStatistics(float id, float iq);
static void CurrentSensor_StopControl(void);

HAL_StatusTypeDef CurrentSensor_ReadRaw(uint16_t *raw1,
                                       uint16_t *raw2)
{
    uint32_t start_tick = HAL_GetTick();

    if (raw1 == NULL || raw2 == NULL)
    {
        return HAL_ERROR;
    }

    /* 이전 변환 완료 플래그 제거 */
    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOC);
    __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_JEOC);

    /* 두 ADC의 변환 완료 대기 */
    while ((__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_JEOC) == RESET) ||
           (__HAL_ADC_GET_FLAG(&hadc2, ADC_FLAG_JEOC) == RESET))
    {
        if ((HAL_GetTick() - start_tick) >= 10U)
        {
            return HAL_TIMEOUT;
        }
    }

    /* 두 ADC 결과 레지스터 연속 읽기 */
    *raw1 = (uint16_t)hadc1.Instance->JDR1;
    *raw2 = (uint16_t)hadc2.Instance->JDR1;

    return HAL_OK;
}

HAL_StatusTypeDef CurrentSensor_Calibrate(void)
{
    uint32_t sum1 = 0;
    uint32_t sum2 = 0;

    uint16_t raw1 = 0;
    uint16_t raw2 = 0;

    for (uint32_t i = 0; i < CALIBRATION_SAMPLES; i++)
    {
        if (CurrentSensor_ReadRaw(&raw1, &raw2) != HAL_OK)
        {
            return HAL_ERROR;
        }

        sum1 += raw1;
        sum2 += raw2;

        HAL_Delay(1);
    }

    offset1 = (float)sum1 / CALIBRATION_SAMPLES;
    offset2 = (float)sum2 / CALIBRATION_SAMPLES;

    debug_offset1 = offset1;
    debug_offset2 = offset2;

    return HAL_OK;
}

HAL_StatusTypeDef CurrentSensor_GetCurrent(float *current1,
                                          float *current2)
{
    uint16_t raw1 = 0;
    uint16_t raw2 = 0;

    HAL_StatusTypeDef status;

    status = CurrentSensor_ReadRaw(&raw1, &raw2);

    if (status != HAL_OK)
    {
        return status;
    }

    *current1 = ((float)raw1 - offset1) * CURRENT_SCALE;
    *current2 = ((float)raw2 - offset2) * CURRENT_SCALE;

    return HAL_OK;
}

HAL_StatusTypeDef CurrentSensor_Start(void)
{
    HAL_StatusTypeDef status;

    /* ADC2 Slave 활성화 */
    status = HAL_ADCEx_InjectedStart(&hadc2);

    if (status != HAL_OK)
    {
        return status;
    }

    /* ADC1 Master 활성화 */
    status = HAL_ADCEx_InjectedStart(&hadc1);

    if (status != HAL_OK)
    {
        HAL_ADCEx_InjectedStop(&hadc2);
    }

    return status;
}

HAL_StatusTypeDef CurrentSensor_Stop(void)
{
    HAL_StatusTypeDef status1;
    HAL_StatusTypeDef status2;

    status1 = HAL_ADCEx_InjectedStop(&hadc1);
    status2 = HAL_ADCEx_InjectedStop(&hadc2);

    if (status1 != HAL_OK || status2 != HAL_OK)
    {
        return HAL_ERROR;
    }

    return HAL_OK;
}

HAL_StatusTypeDef CurrentSensor_StartIT(void)
{
    HAL_StatusTypeDef status;

    debug_adc_irq_count = 0U;
    debug_adc_last_cycle = 0U;

    status = HAL_ADCEx_InjectedStart(&hadc2);

    if (status != HAL_OK)
    {
        return status;
    }

    status = HAL_ADCEx_InjectedStart_IT(&hadc1);

    if (status != HAL_OK)
    {
        HAL_ADCEx_InjectedStop(&hadc2);
    }

    return status;
}

/* 전류 제어 (20kHz, PWM에 동기된 ADC 변환 완료 인터럽트) */
void HAL_ADCEx_InjectedConvCpltCallback(
    ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC1)
    {
        return;
    }

    /* main의 ADC Watchdog에서 확인 */
    debug_adc_last_cycle = DWT->CYCCNT;
    debug_adc_irq_count++;

    /* ADC2 변환 완료 확인 */
    if (__HAL_ADC_GET_FLAG(&hadc2, ADC_FLAG_JEOC) == RESET)
    {
        MotorSafety_Trip(FAULT_ADC);

        CurrentSensor_StopControl();

        Motor_PWM_SetDuty(0.5f, 0.5f, 0.5f);

        return;
    }

    /* ADC 결과 읽기 */
    uint16_t raw1 = (uint16_t)hadc1.Instance->JDR1;
    uint16_t raw2 = (uint16_t)hadc2.Instance->JDR1;

    __HAL_ADC_CLEAR_FLAG(&hadc2, ADC_FLAG_JEOC);

    /* Offset Calibration */
    if (calibration_active != 0U)
    {
        calibration_sum1 += raw1;
        calibration_sum2 += raw2;

        calibration_count++;

        if (calibration_count >= CALIBRATION_ISR_SAMPLES)
        {
            offset1 = (float)calibration_sum1 /
                      CALIBRATION_ISR_SAMPLES;

            offset2 = (float)calibration_sum2 /
                      CALIBRATION_ISR_SAMPLES;

            debug_offset1 = offset1;
            debug_offset2 = offset2;

            calibration_active = 0U;

            /* Offset 범위 검사 */
            if (!(offset1 >= ADC_OFFSET_MIN &&
                  offset1 <= ADC_OFFSET_MAX) ||
                !(offset2 >= ADC_OFFSET_MIN &&
                  offset2 <= ADC_OFFSET_MAX))
            {
                MotorSafety_Trip(FAULT_OFFSET);

                return;
            }

            debug_calibration_done = 1U;
        }

        return;
    }

    /* Calibration 완료 여부 확인 */
    if (debug_calibration_done == 0U)
    {
        return;
    }

    /* 실제 전류 환산 */
    float current1 = ((float)raw1 - offset1) * CURRENT_SCALE;
    float current2 = ((float)raw2 - offset2) * CURRENT_SCALE;

    /* 과전류 보호는 필터 전 전류로 검사 */
    if (!MotorSafety_CheckCurrentISR(current1, current2))
    {
        CurrentSensor_StopControl();

        Motor_Driver_Disable();

        Motor_PWM_SetDuty(0.5f, 0.5f, 0.5f);

        return;
    }

    /* Moving Average Filter */
    float iu = MovingAverage_Update(&filter_current1, current1);
    float iv = MovingAverage_Update(&filter_current2, current2);

    /* 전기각 */
    float electrical_angle;

    if (!Encoder_GetControlAngle(&electrical_angle))
    {
        debug_isr_encoder_valid = 0U;

        if (current_control_enabled != 0U)
        {
            MotorSafety_Trip(FAULT_ENCODER);

            CurrentSensor_StopControl();

            Motor_PWM_SetDuty(0.5f, 0.5f, 0.5f);
        }

        return;
    }

    debug_isr_electrical_angle = electrical_angle;
    debug_isr_encoder_valid = 1U;

    float i_alpha;
    float i_beta;

    float id;
    float iq;

    /* Clarke Transform */
    FOC_Clarke(iu, iv, &i_alpha, &i_beta);

    /* Park Transform */
    FOC_Park(i_alpha, i_beta, electrical_angle, &id, &iq);

    debug_isr_id = id;
    debug_isr_iq = iq;

    CurrentSensor_UpdateStatistics(id, iq);

    if (current_control_enabled == 0U)
    {
        Motor_Driver_Disable();

        CurrentSensor_StopControl();

        Motor_PWM_SetDuty(0.5f, 0.5f, 0.5f);

        return;
    }

    /* Current PI */
    float vd;
    float vq;

    if (!CurrentControl_Update(current_id_ref,
                               current_iq_ref,
                               id,
                               iq,
                               &vd,
                               &vq))
    {
        CurrentSensor_StopControl();

        MotorSafety_Trip(FAULT_CURRENT_CONTROL);

        return;
    }

    debug_isr_vd = vd;
    debug_isr_vq = vq;

    /* Inverse Park / Clarke / PWM */
    if (FOC_SetVoltageDQ(vd,
                         vq,
                         electrical_angle,
                         MOTOR_DC_BUS_VOLTAGE) != HAL_OK)
    {
        CurrentSensor_StopControl();

        MotorSafety_Trip(FAULT_PWM);
    }
}

static void CurrentSensor_StopControl(void)
{
    current_control_enabled = 0U;

    CurrentControl_Reset();

    debug_isr_vd = 0.0f;
    debug_isr_vq = 0.0f;
}

void CurrentSensor_RequestCalibration(void)
{
    calibration_active = 0U;

    calibration_sum1 = 0U;
    calibration_sum2 = 0U;
    calibration_count = 0U;

    debug_calibration_done = 0U;

    MovingAverage_Init(&filter_current1);
    MovingAverage_Init(&filter_current2);

    calibration_active = 1U;
}

static void CurrentSensor_UpdateStatistics(float id, float iq)
{
    if (current_control_enabled == 0U)
    {
        id_sum = 0.0f;
        iq_sum = 0.0f;

        current_avg_count = 0U;

        return;
    }

    /* 전류 누적 */
    id_sum += id;
    iq_sum += iq;

    current_avg_count++;

    if (current_avg_count >= CURRENT_AVG_SAMPLES)
    {
        debug_isr_id_avg =
            id_sum / (float)current_avg_count;

        debug_isr_iq_avg =
            iq_sum / (float)current_avg_count;

        /* 다음 측정 구간 초기화 */
        id_sum = 0.0f;
        iq_sum = 0.0f;

        current_avg_count = 0U;
    }
}
