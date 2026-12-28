/*
 * auto_test.h
 *
 *  Created on: 2026. 12. 27.
 *      Author: Jung-JJ
 */

#ifndef INC_AUTO_TEST_H_
#define INC_AUTO_TEST_H_

#include <stdint.h>

#define FOC_LOG_SIZE 512U

/* PC에서 80바이트 단위로 그대로 읽으므로
 * 순서를 바꾸면 run_tests.py의 RECORD도 같이 수정 */
typedef struct
{
    uint32_t timestamp;
    uint16_t raw_angle;

    float rpm;
    float iq_ref;

    float id;
    float iq;
    float electrical_angle;
    float vd;
    float vq;
    float rpm_ref;

    float id_avg;
    float iq_avg;
    float iq_ff;
    float speed_integral;
    float speed_error;
    float speed_dt;

    float position_ref;
    float position_deg;
    float position_error;
    float position_speed_ref;

} FOC_Log_t;

void AutoTest_Init(void);

/* main loop에서 계속 호출 */
void AutoTest_Poll(void);

/* 새 속도 측정값이 나올 때마다 호출 */
void AutoTest_OnSample(uint32_t now);

/* 시험 중 전류 명령이 정격을 넘으면 정지하고 0 반환 */
uint8_t AutoTest_CheckIq(float iq, uint32_t now);

#endif /* INC_AUTO_TEST_H_ */
