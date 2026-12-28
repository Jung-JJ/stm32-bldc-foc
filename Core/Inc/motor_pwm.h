/*
 * motor_pwm.h
 *
 *  Created on: 2026. 12. 16.
 *      Author: Jung-JJ
 */

#ifndef INC_MOTOR_PWM_H_
#define INC_MOTOR_PWM_H_

#include "main.h"

HAL_StatusTypeDef Motor_PWM_Start(void);

void Motor_Driver_Enable(void);

void Motor_Driver_Disable(void);

HAL_StatusTypeDef Motor_PWM_Stop(void);

HAL_StatusTypeDef Motor_SafeStop(void);

HAL_StatusTypeDef Motor_PWM_SetDuty(float duty_u,
                                  float duty_v,
                                  float duty_w);

HAL_StatusTypeDef Motor_PWM_SetVoltage(float voltage_u,
                                     float voltage_v,
                                     float voltage_w,
                                     float vdc);

#endif /* INC_MOTOR_PWM_H_ */
