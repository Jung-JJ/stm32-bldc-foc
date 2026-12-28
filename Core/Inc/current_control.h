/*
 * current_control.h
 *
 *  Created on: 2026. 12. 19.
 *      Author: Jung-JJ
 */

#ifndef INC_CURRENT_CONTROL_H_
#define INC_CURRENT_CONTROL_H_

#include <stdbool.h>

void CurrentControl_Init(void);

void CurrentControl_Reset(void);

bool CurrentControl_Update(float id_ref,
                           float iq_ref,
                           float id,
                           float iq,
                           float *vd,
                           float *vq);

#endif /* INC_CURRENT_CONTROL_H_ */
