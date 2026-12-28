/*
 * encoder.c
 *
 *  Created on: 2026. 12. 16.
 *      Author: Jung-JJ
 */


#include "encoder.h"
#include "i2c.h"
#include "dwt_timer.h"
#include "motor_config.h"

#include <math.h>

/* AS5600 */
#define ENCODER_ADDRESS (0x36U << 1)
#define ENCODER_RAW_ANGLE_REG 0x0CU

#define ENCODER_RESOLUTION  4096
#define ENCODER_HALF_RANGE  2048
#define ENCODER_PI 3.14159265358979323846f
#define ENCODER_TIMEOUT_SEC  0.005f
#define ENCODER_SPEED_PERIOD_SEC  0.020f

static volatile EncoderSnapshot_t encoder_snapshot = {0};

static uint16_t previous_raw = 0U;
static uint32_t previous_timestamp = 0U;
static uint8_t encoder_initialized = 0U;
static int32_t speed_delta_sum = 0;
static float speed_dt_sum = 0.0f;
static float speed_velocity = 0.0f;
static float electrical_zero_offset = 0.0f;

volatile float debug_encoder_rpm = 0.0f;
volatile float debug_encoder_speed_dt = 0.0f;
volatile uint32_t debug_encoder_speed_update_count = 0U;

HAL_StatusTypeDef Encoder_CheckConnection(void)
{
    return HAL_I2C_IsDeviceReady(
        &hi2c1,
        ENCODER_ADDRESS,
        3,
        10
    );
}

HAL_StatusTypeDef Encoder_ReadRaw(uint16_t *raw_angle)
{
    uint8_t rx_data[2] = {0};

    HAL_StatusTypeDef status;

    status = HAL_I2C_Mem_Read(
        &hi2c1,
        ENCODER_ADDRESS,
        ENCODER_RAW_ANGLE_REG,
        I2C_MEMADD_SIZE_8BIT,
        rx_data,
        sizeof(rx_data),
        10
    );

    if (status != HAL_OK)
    {
        return status;
    }

    *raw_angle = ((uint16_t)(rx_data[0] & 0x0F) << 8)
                 | rx_data[1];

    return HAL_OK;
}

int32_t Encoder_GetDelta(uint16_t current_raw,
                         uint16_t previous_raw)
{
    int32_t delta;

    delta = (int32_t)current_raw - (int32_t)previous_raw;

    if (delta > ENCODER_HALF_RANGE)
    {
        delta -= ENCODER_RESOLUTION;
    }
    else if (delta < -ENCODER_HALF_RANGE)
    {
        delta += ENCODER_RESOLUTION;
    }

    return delta;
}

float Encoder_RawToRadian(uint16_t raw_angle)
{
    return (float)raw_angle *
           (2.0f * ENCODER_PI / ENCODER_RESOLUTION);
}

float Encoder_GetVelocity(int32_t delta, float dt)
{
    if (dt <= 0.0f)
    {
        return 0.0f;
    }

    return (float)delta *
           (2.0f * ENCODER_PI / ENCODER_RESOLUTION) / dt;
}

float Encoder_VelocityToRPM(float velocity)
{
    return velocity * (60.0f / (2.0f * ENCODER_PI));
}

float Encoder_GetElectricalAngle(uint16_t raw_angle,
                                 uint8_t pole_pairs)
{
    float mechanical_angle;
    float electrical_angle;

    mechanical_angle = Encoder_RawToRadian(raw_angle);

    electrical_angle = mechanical_angle * pole_pairs;

    electrical_angle = fmodf(electrical_angle, 2.0f * ENCODER_PI);

    return electrical_angle;
}

void Encoder_SetElectricalZero(uint16_t raw,
                               uint8_t pole_pairs)
{
    electrical_zero_offset = Encoder_GetElectricalAngle(raw, pole_pairs);
}

float Encoder_GetCorrectedElectricalAngle(uint16_t raw,
                                          uint8_t pole_pairs)
{
    float angle;

    angle = Encoder_GetElectricalAngle(raw, pole_pairs)
            - electrical_zero_offset;

    if (angle < 0.0f)
    {
        angle += 2.0f * ENCODER_PI;
    }

    return angle;
}

HAL_StatusTypeDef Encoder_Update(void)
{
    uint16_t raw;
    uint32_t timestamp;

    EncoderSnapshot_t next = {0};

    HAL_StatusTypeDef status;

    /* Encoder read */
    status = Encoder_ReadRaw(&raw);

    if (status != HAL_OK)
    {
        encoder_snapshot.valid = 0U;
        encoder_initialized = 0U;

        /* Reset velocity calculation */
        speed_delta_sum = 0;
        speed_dt_sum = 0.0f;
        speed_velocity = 0.0f;

        debug_encoder_rpm = 0.0f;

        return status;
    }

    timestamp = DWT_Timer_GetCycle();

    /* Velocity calculation */
    if (encoder_initialized != 0U)
    {
        float dt = DWT_Timer_GetElapsed(
            previous_timestamp,
            timestamp
        );

        int32_t delta =
            Encoder_GetDelta(raw, previous_raw);

        /* Accumulate encoder displacement */
        speed_delta_sum += delta;

        /* Accumulate elapsed time */
        speed_dt_sum += dt;

        /* Calculate velocity every 20ms */
        if (speed_dt_sum >= ENCODER_SPEED_PERIOD_SEC)
        {
            speed_velocity =
                Encoder_GetVelocity(
                    speed_delta_sum,
                    speed_dt_sum
                );

            debug_encoder_speed_dt = speed_dt_sum;

            debug_encoder_speed_update_count++;

            /* Reset accumulation */
            speed_delta_sum = 0;
            speed_dt_sum = 0.0f;
        }
    }

    previous_raw = raw;
    previous_timestamp = timestamp;

    encoder_initialized = 1U;

    /* Prepare new encoder data */
    next.raw = raw;

    next.mechanical_angle =
        Encoder_RawToRadian(raw);

    next.electrical_angle =
        Encoder_GetCorrectedElectricalAngle(
            raw,
            MOTOR_POLE_PAIRS
        );

    next.mechanical_velocity = speed_velocity;

    next.electrical_velocity =
        speed_velocity * MOTOR_POLE_PAIRS;

    next.timestamp = timestamp;

    next.valid = 1U;

    /* Atomic snapshot update */
    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    encoder_snapshot = next;

    __set_PRIMASK(primask);

    debug_encoder_rpm =
        Encoder_VelocityToRPM(speed_velocity);

    return HAL_OK;
}

EncoderSnapshot_t Encoder_GetSnapshot(void)
{
    EncoderSnapshot_t snapshot;

    uint32_t primask = __get_PRIMASK();

    __disable_irq();

    snapshot = encoder_snapshot;

    __set_PRIMASK(primask);

    return snapshot;
}

bool Encoder_GetControlAngle(float *angle)
{
    if (angle == NULL)
    {
        return false;
    }

    EncoderSnapshot_t snapshot = Encoder_GetSnapshot();

    if (snapshot.valid == 0U)
    {
        return false;
    }

    uint32_t now = DWT_Timer_GetCycle();

    float dt = DWT_Timer_GetElapsed(
        snapshot.timestamp,
        now
    );

    /* Timeout check */
    if (dt > ENCODER_TIMEOUT_SEC)
    {
        return false;
    }

    /* Angle validity check */
    if (!(snapshot.electrical_angle >= 0.0f &&
          snapshot.electrical_angle < 2.0f * ENCODER_PI))
    {
        return false;
    }

    /* 엔코더는 2ms마다 읽으므로 그 사이 각도는 속도로 예측 */
    float predicted_angle =
        snapshot.electrical_angle +
        snapshot.electrical_velocity * dt;

    if (!isfinite(predicted_angle))
    {
        return false;
    }

    /* 0 ~ 2PI 범위 정규화 */
    predicted_angle = fmodf(predicted_angle,
                            2.0f * ENCODER_PI);

    if (predicted_angle < 0.0f)
    {
        predicted_angle += 2.0f * ENCODER_PI;
    }

    *angle = predicted_angle;

    return true;
}
