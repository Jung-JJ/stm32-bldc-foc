/*
 * motor_alignment.h
 *
 *  Created on: 2026. 12. 17.
 *      Author: Jung-JJ
 */

#ifndef INC_MOTOR_ALIGNMENT_H_
#define INC_MOTOR_ALIGNMENT_H_

#include "main.h"

extern volatile uint8_t alignment_debug_step;

HAL_StatusTypeDef Motor_Align(uint16_t *zero_raw);

#endif /* INC_MOTOR_ALIGNMENT_H_ */
