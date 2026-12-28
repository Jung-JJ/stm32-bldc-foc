/*
 * motor_safety.h
 *
 *  Created on: 2026. 12. 17.
 *      Author: Jung-JJ
 */

#ifndef INC_MOTOR_SAFETY_H_
#define INC_MOTOR_SAFETY_H_

#include <stdbool.h>
#include <stdint.h>

/* debug_safety_reason 값 */
typedef enum
{
    FAULT_NONE              = 0,
    FAULT_LATCHED           = 1,
    FAULT_OVERCURRENT       = 2,
    FAULT_ADC               = 3,
    FAULT_CURRENT_INVALID   = 5,
    FAULT_OFFSET            = 6,
    FAULT_CURRENT_CONTROL   = 7,
    FAULT_ENCODER           = 8,
    FAULT_PWM               = 9,
    FAULT_ADC_TIMEOUT       = 10,
    FAULT_AUTO_TEST_CURRENT = 11
} MotorFault_t;

extern volatile uint8_t debug_safety_reason;
extern volatile uint8_t auto_test_current_guard;

bool MotorSafety_IsFaultLatched(void);

bool MotorSafety_CheckCurrent(float iu, float iv);

bool MotorSafety_CheckMeasuredCurrent(void);

bool MotorSafety_CheckZeroCurrent(void);

bool MotorSafety_CheckCurrentISR(float iu, float iv);

void MotorSafety_Trip(uint8_t reason);

#endif /* INC_MOTOR_SAFETY_H_ */
