/*
 * speed_control.h
 *
 *  Created on: 2026. 12. 19.
 *      Author: Jung-JJ
 */

#ifndef INC_SPEED_CONTROL_H_
#define INC_SPEED_CONTROL_H_

extern volatile float debug_speed_error;
extern volatile float debug_speed_integral;
extern volatile float debug_speed_iq_ff;

void SpeedControl_Init(void);
void SpeedControl_Reset(void);

/* 속도 제어 */
float SpeedControl_Update(float reference,
                          float feedback,
                          float dt);

/* 위치 제어 */
float SpeedControl_UpdatePosition(float reference,
                                  float feedback,
                                  float dt);

#endif /* INC_SPEED_CONTROL_H_ */
