/*
 * encoder.h
 *
 *  Created on: 2026. 12. 16.
 *      Author: Jung-JJ
 */

#ifndef INC_ENCODER_H_
#define INC_ENCODER_H_

#include "main.h"
#include <stdbool.h>

typedef struct
{
    uint16_t raw;

    float mechanical_angle;
    float electrical_angle;

    float mechanical_velocity;
    float electrical_velocity;

    uint32_t timestamp;

    uint8_t valid;

} EncoderSnapshot_t;

extern volatile float debug_encoder_rpm;
extern volatile float debug_encoder_speed_dt;
extern volatile uint32_t debug_encoder_speed_update_count;

HAL_StatusTypeDef Encoder_Update(void);

EncoderSnapshot_t Encoder_GetSnapshot(void);

HAL_StatusTypeDef Encoder_CheckConnection(void);

HAL_StatusTypeDef Encoder_ReadRaw(uint16_t *raw_angle);

float Encoder_RawToRadian(uint16_t raw_angle);

float Encoder_GetVelocity(int32_t delta, float dt);

float Encoder_VelocityToRPM(float velocity);

int32_t Encoder_GetDelta(uint16_t current_raw, uint16_t previous_raw);

float Encoder_GetElectricalAngle(uint16_t raw_angle,
                                 uint8_t pole_pairs);

void Encoder_SetElectricalZero(uint16_t raw,
                               uint8_t pole_pairs);

float Encoder_GetCorrectedElectricalAngle(uint16_t raw,
                                          uint8_t pole_pairs);

bool Encoder_GetControlAngle(float *angle);

#endif /* INC_ENCODER_H_ */
