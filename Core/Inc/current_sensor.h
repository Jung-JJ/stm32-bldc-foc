/*
 * current_sensor.h
 *
 *  Created on: 2026. 12. 16.
 *      Author: Jung-JJ
 */

#ifndef INC_CURRENT_SENSOR_H_
#define INC_CURRENT_SENSOR_H_

#include "main.h"
#include <stdint.h>

extern volatile float current_id_ref;
extern volatile float current_iq_ref;
extern volatile uint8_t current_control_enabled;

extern volatile uint8_t debug_calibration_done;

extern volatile uint32_t debug_adc_irq_count;
extern volatile uint32_t debug_adc_last_cycle;

extern volatile uint8_t debug_isr_encoder_valid;
extern volatile float debug_isr_electrical_angle;
extern volatile float debug_isr_id;
extern volatile float debug_isr_iq;
extern volatile float debug_isr_id_avg;
extern volatile float debug_isr_iq_avg;
extern volatile float debug_isr_vd;
extern volatile float debug_isr_vq;

void CurrentSensor_RequestCalibration(void);

HAL_StatusTypeDef CurrentSensor_Stop(void);

HAL_StatusTypeDef CurrentSensor_Start(void);

HAL_StatusTypeDef CurrentSensor_ReadRaw(uint16_t *raw1, uint16_t *raw2);

HAL_StatusTypeDef CurrentSensor_Calibrate(void);

HAL_StatusTypeDef CurrentSensor_GetCurrent(float *current1,
                                          float *current2);

HAL_StatusTypeDef CurrentSensor_StartIT(void);

#endif /* INC_CURRENT_SENSOR_H_ */
