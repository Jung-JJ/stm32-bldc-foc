/*
 * dwt_timer.h
 *
 *  Created on: 2026. 12. 16.
 *      Author: Jung-JJ
 */

#ifndef INC_DWT_TIMER_H_
#define INC_DWT_TIMER_H_

#include "main.h"

void DWT_Timer_Init(void);

uint32_t DWT_Timer_GetCycle(void);

float DWT_Timer_GetElapsed(uint32_t start,
                           uint32_t end);

#endif /* INC_DWT_TIMER_H_ */
