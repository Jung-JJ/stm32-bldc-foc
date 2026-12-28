/*
 * foc_control.h
 *
 *  Created on: 2026. 12. 16.
 *      Author: Jung-JJ
 */

#ifndef INC_FOC_CONTROL_H_
#define INC_FOC_CONTROL_H_

#include "main.h"

HAL_StatusTypeDef FOC_SetVoltageDQ(float vd,
                                  float vq,
                                  float theta,
                                  float vdc);

#endif /* INC_FOC_CONTROL_H_ */
