/*
 * auto_test.c
 *
 *  Created on: 2026. 12. 27.
 *      Author: Jung-JJ
 */

#include "auto_test.h"
#include "main.h"
#include "usart.h"
#include "motor_config.h"
#include "motor_control.h"
#include "motor_safety.h"
#include "current_sensor.h"
#include "speed_control.h"
#include "encoder.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/*
 * PC(run_tests.py)에서 명령을 받아 시험하고 로그를 보내는 코드
 * USART2, 115200 8N1
 *   HELLO : 준비 확인      RUN 1~8 : 시험 시작
 *   K     : 연결 유지      X       : 중단
 * 시험이 끝나면 모터를 끄고 DATA 헤더 + 로그 + CRC32 전송
 */

#define AUTO_HEARTBEAT_MS     1200U     /* PC 신호가 끊기면 정지 */
#define AUTO_STILL_MS         600U
#define AUTO_STILL_TIMEOUT_MS 12000U
#define AUTO_BASELINE_MS      500U
#define AUTO_BASELINE_TIMEOUT 3000U
#define AUTO_PREPOS_TIMEOUT   15000U
#define AUTO_CAPTURE_TIMEOUT  18000U
#define AUTO_STOP_TIMEOUT     10000U
#define AUTO_SPEED_LIMIT      350.0f
#define AUTO_IQ_LIMIT         MOTOR_RATED_CURRENT
#define AUTO_POSITION_LIMIT   130.0f
#define AUTO_POSITION_HALF    82.0f     /* 원점 기준 ±82도, 이동 164도 (6-Step과 같은 거리) */

_Static_assert(sizeof(FOC_Log_t) == 80U, "FOC_Log_t size");

/* main.c */
extern volatile uint8_t test_motor_start;
extern volatile uint8_t test_motor_stop;
extern volatile uint8_t test_offset_calibrate;
extern volatile float speed_ref_rpm;
extern volatile uint8_t position_mode;
extern volatile float position_ref_deg;

extern volatile uint8_t debug_system_ready;
extern volatile uint8_t position_initialized;
extern volatile float debug_speed_feedback;
extern volatile float debug_speed_control_dt;
extern volatile float debug_position_deg;

extern volatile FOC_Log_t foc_log[FOC_LOG_SIZE];
extern volatile uint32_t foc_log_count;
extern volatile uint8_t foc_log_enable;

typedef enum {
    AUTO_IDLE, AUTO_WAIT_STILL, AUTO_PREPOSITION,
    AUTO_BASELINE, AUTO_CAPTURE, AUTO_POSTSTOP, AUTO_TX
} AutoState_t;

typedef enum {
    AUTO_OK, AUTO_ABORT, AUTO_FAULT, AUTO_LINK, AUTO_START_FAIL,
    AUTO_STILL_FAIL, AUTO_PREPOS_FAIL, AUTO_OVERSPEED,
    AUTO_TRAVEL, AUTO_IQ_FAIL, AUTO_CONTROL_STOP, AUTO_TIMEOUT,
    AUTO_ENCODER, AUTO_UART, AUTO_STOP_FAIL
} AutoResult_t;

static const char *const auto_result_name[] = {
    "OK", "ABORT", "FAULT", "LINK_TIMEOUT", "START_FAIL",
    "STILL_TIMEOUT", "PREPOSITION_TIMEOUT", "OVERSPEED",
    "TRAVEL_LIMIT", "IQ_LIMIT", "CONTROL_STOP", "CAPTURE_TIMEOUT",
    "ENCODER", "UART_ERROR", "STOP_TIMEOUT"
};

/* 시험이 실패하면 auto_test_blocked = 1, 보드를 리셋해야 다시 시작 */
volatile AutoState_t auto_test_state = AUTO_IDLE;
volatile AutoResult_t auto_test_result = AUTO_OK;
volatile uint8_t auto_test_blocked = 0U;
volatile uint8_t auto_test_command = 0U;
volatile uint8_t auto_test_fault_reason = 0U;
static uint32_t auto_phase_tick, auto_keepalive_tick, auto_stable_tick;
static uint8_t auto_stable = 0U;
static float auto_still_position;
static float auto_origin, auto_target, auto_start_position;
static uint8_t auto_origin_valid = 0U;

/* UART 수신 링버퍼: ISR에서 쓰고 main loop에서 읽음 */
#define AUTO_RX_SIZE 128U
static volatile uint8_t auto_rx[AUTO_RX_SIZE];
static volatile uint8_t auto_rx_head, auto_rx_tail, auto_rx_error;
static uint8_t auto_rx_byte;
static char auto_line[32];
static uint8_t auto_line_len, auto_discard_line;

/* 로그 전송 */
static char auto_header[96];
static uint16_t auto_header_len, auto_header_pos;
static uint32_t auto_tx_count, auto_tx_pos, auto_crc;

static uint8_t AutoTest_IsMotionPhase(void)
{
    return auto_test_state >= AUTO_WAIT_STILL && auto_test_state <= AUTO_CAPTURE;
}

static void AutoTest_Enter(AutoState_t s, uint32_t now)
{
    auto_test_state = s;
    auto_phase_tick = now;
    auto_stable = 0U;
}

static void AutoTest_Reply(const char *s)
{
    if (current_control_enabled == 0U)
        (void)HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), 50U);
}

void AutoTest_Init(void)
{
    if (HAL_UART_Receive_IT(&huart2, &auto_rx_byte, 1U) != HAL_OK)
        auto_test_blocked = 1U;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart2) return;
    uint8_t next = (uint8_t)((auto_rx_head + 1U) & (AUTO_RX_SIZE - 1U));
    if (next == auto_rx_tail)
        auto_rx_error = 1U;
    else {
        auto_rx[auto_rx_head] = auto_rx_byte;
        auto_rx_head = next;
    }
    if (HAL_UART_Receive_IT(huart, &auto_rx_byte, 1U) != HAL_OK)
        auto_rx_error = 1U;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart2) return;
    auto_rx_error = 1U;
    if (huart->RxState == HAL_UART_STATE_READY &&
        HAL_UART_Receive_IT(huart, &auto_rx_byte, 1U) != HAL_OK)
        auto_rx_error = 1U;
}

static void AutoTest_End(AutoResult_t result, uint32_t now)
{
    /* 로그 전송은 모터를 끈 뒤에 시작 */
    foc_log_enable = 0U;
    Motor_Stop();
    auto_test_current_guard = 0U;
    SpeedControl_Reset();
    speed_ref_rpm = 0.0f;
    position_mode = 0U;
    position_ref_deg = debug_position_deg;
    test_motor_start = 0U;
    test_motor_stop = 0U;
    auto_test_result = result;
    auto_test_fault_reason = MotorSafety_IsFaultLatched() ? debug_safety_reason : 0U;
    if (result != AUTO_OK) auto_test_blocked = 1U;
    AutoTest_Enter(AUTO_POSTSTOP, now);
}

static uint8_t AutoTest_Ready(void)
{
    return !auto_test_blocked && debug_system_ready &&
           debug_calibration_done && debug_isr_encoder_valid &&
           position_initialized && !current_control_enabled &&
           !MotorSafety_IsFaultLatched() && !foc_log_enable &&
           Encoder_GetSnapshot().valid;
}

static void AutoTest_Command(const char *line, uint32_t now)
{
    if (strcmp(line, "K") == 0) {
        if (AutoTest_IsMotionPhase()) auto_keepalive_tick = now;
        return;
    }
    if (strcmp(line, "X") == 0) {
        if (AutoTest_IsMotionPhase()) AutoTest_End(AUTO_ABORT, now);
        else if (auto_test_state == AUTO_POSTSTOP && auto_test_result == AUTO_OK) {
            auto_test_result = AUTO_ABORT;
            auto_test_blocked = 1U;
        }
        return;
    }
    if (auto_test_state != AUTO_IDLE) return;
    if (strcmp(line, "HELLO") == 0) {
        AutoTest_Reply(AutoTest_Ready() ? "FOCAUTO 1 READY\n" : "FOCAUTO 1 NOT_READY\n");
        return;
    }
    if (strlen(line) != 5U || strncmp(line, "RUN ", 4U) != 0 ||
        line[4] < '1' || line[4] > '8') return;
    if (!AutoTest_Ready()) {
        AutoTest_Reply("REJECT NOT_READY\n");
        return;
    }
    auto_test_command = (uint8_t)(line[4] - '0');
    auto_test_result = AUTO_OK;
    auto_test_fault_reason = 0U;
    test_motor_start = 0U;
    test_motor_stop = 0U;
    test_offset_calibrate = 0U;
    speed_ref_rpm = 0.0f;
    position_mode = 0U;
    foc_log_enable = 0U;
    foc_log_count = 0U;
    if (auto_test_command <= 6U) {
        static const float speeds[6] = {30.0f,-30.0f,100.0f,-100.0f,200.0f,-200.0f};
        auto_target = speeds[auto_test_command - 1U];
        auto_origin_valid = 0U; /* 위치 시험 원점은 새로 잡음 */
        auto_origin = 0.0f;
    }
    auto_keepalive_tick = now;
    AutoTest_Enter(AUTO_WAIT_STILL, now);
}

/* 3RPM 이하, 1도 이내로 600ms 유지하면 정지로 판단 */
static uint8_t AutoTest_Still(uint32_t now, float rpm, float deg)
{
    if (!isfinite(rpm) || !isfinite(deg) || fabsf(rpm) > 3.0f) {
        auto_stable = 0U;
        return 0U;
    }
    if (!auto_stable || fabsf(deg - auto_still_position) > 1.0f) {
        auto_stable = 1U;
        auto_stable_tick = now;
        auto_still_position = deg;
    }
    return (now - auto_stable_tick) >= AUTO_STILL_MS;
}

static void AutoTest_BeginBaseline(uint32_t now)
{
    foc_log_count = 0U;
    foc_log_enable = 1U;
    AutoTest_Enter(AUTO_BASELINE, now);
}

static void AutoTest_PrepareFrame(void)
{
    auto_tx_count = foc_log_count;
    if (auto_tx_count > FOC_LOG_SIZE) auto_tx_count = FOC_LOG_SIZE;
    int32_t origin_md = (int32_t)lroundf(auto_origin * 1000.0f);
    int n = snprintf(auto_header, sizeof(auto_header),
                     "DATA %u %s %lu %ld %u\n",
                     (unsigned)auto_test_command, auto_result_name[auto_test_result],
                     (unsigned long)auto_tx_count, (long)origin_md,
                     (unsigned)auto_test_fault_reason);
    if (n <= 0 || n >= (int)sizeof(auto_header)) {
        auto_test_blocked = 1U;
        auto_test_state = AUTO_IDLE;
        return;
    }
    auto_header_len = (uint16_t)n;
    auto_header_pos = 0U;
    auto_tx_pos = 0U;
    auto_crc = 0xFFFFFFFFU;
    AutoTest_Enter(AUTO_TX, HAL_GetTick());
}

/* main loop를 막지 않도록 한 번에 1바이트씩 전송 */
static void AutoTest_Transmit(void)
{
    if (current_control_enabled) {
        Motor_Stop();
        auto_test_blocked = 1U;
        auto_test_state = AUTO_IDLE;
        return;
    }
    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_TXE) == RESET) return;
    uint8_t b;
    uint32_t bytes = auto_tx_count * sizeof(FOC_Log_t);
    if (auto_header_pos < auto_header_len) {
        b = (uint8_t)auto_header[auto_header_pos++];
    } else if (auto_tx_pos < bytes) {
        b = ((volatile const uint8_t *)foc_log)[auto_tx_pos++];
        auto_crc ^= b;
        for (uint8_t j = 0; j < 8U; j++)
            auto_crc = (auto_crc >> 1U) ^ (0xEDB88320U & (0U - (auto_crc & 1U)));
    } else if (auto_tx_pos < bytes + 4U) {
        b = (uint8_t)((auto_crc ^ 0xFFFFFFFFU) >> (8U * (auto_tx_pos++ - bytes)));
    } else {
        if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_TC) != RESET)
            auto_test_state = AUTO_IDLE;
        return;
    }
    huart2.Instance->DR = b;
}

void AutoTest_Poll(void)
{
    uint32_t now = HAL_GetTick();
    if (auto_rx_error) {
        auto_rx_error = 0U;
        auto_rx_tail = auto_rx_head;
        auto_line_len = 0U;
        auto_discard_line = 1U;
        auto_test_blocked = 1U;
        if (AutoTest_IsMotionPhase()) AutoTest_End(AUTO_UART, now);
    }
    for (uint32_t i = 0; i < 32U && auto_rx_tail != auto_rx_head; i++) {
        char ch = (char)auto_rx[auto_rx_tail];
        auto_rx_tail = (uint8_t)((auto_rx_tail + 1U) & (AUTO_RX_SIZE - 1U));
        if (ch == '\n') {
            if (!auto_discard_line) {
                auto_line[auto_line_len] = '\0';
                AutoTest_Command(auto_line, now);
            }
            auto_line_len = 0U;
            auto_discard_line = 0U;
        } else if (ch == '\r') {
            continue;
        } else if (auto_line_len < sizeof(auto_line)-1U && !auto_discard_line) {
            auto_line[auto_line_len++] = ch;
        } else {
            auto_discard_line = 1U;
        }
    }
    if (AutoTest_IsMotionPhase()) {
        if (MotorSafety_IsFaultLatched() || !debug_system_ready)
            AutoTest_End(AUTO_FAULT, now);
        else if (test_motor_stop)
            AutoTest_End(AUTO_ABORT, now);
        else if (now - auto_keepalive_tick >= AUTO_HEARTBEAT_MS)
            AutoTest_End(AUTO_LINK, now);
        else if (auto_test_state != AUTO_WAIT_STILL && !current_control_enabled)
            AutoTest_End(AUTO_CONTROL_STOP, now);
        else if (auto_test_state == AUTO_WAIT_STILL && now-auto_phase_tick >= AUTO_STILL_TIMEOUT_MS)
            AutoTest_End(AUTO_STILL_FAIL, now);
        else if (auto_test_state == AUTO_PREPOSITION && now-auto_phase_tick >= AUTO_PREPOS_TIMEOUT)
            AutoTest_End(AUTO_PREPOS_FAIL, now);
        else if (auto_test_state == AUTO_BASELINE && now-auto_phase_tick >= AUTO_BASELINE_TIMEOUT)
            AutoTest_End(AUTO_TIMEOUT, now);
        else if (auto_test_state == AUTO_CAPTURE && foc_log_count >= FOC_LOG_SIZE)
            AutoTest_End(AUTO_OK, now);
        else if (auto_test_state == AUTO_CAPTURE && now-auto_phase_tick >= AUTO_CAPTURE_TIMEOUT)
            AutoTest_End(AUTO_TIMEOUT, now);
    }
    if (auto_test_state == AUTO_POSTSTOP) {
        if (MotorSafety_IsFaultLatched() && auto_test_result == AUTO_OK) {
            auto_test_result = AUTO_FAULT;
            auto_test_fault_reason = debug_safety_reason;
            auto_test_blocked = 1U;
        }
        if (now-auto_phase_tick >= AUTO_STOP_TIMEOUT) {
            if (auto_test_result == AUTO_OK) auto_test_result = AUTO_STOP_FAIL;
            auto_test_blocked = 1U;
            AutoTest_PrepareFrame();
        }
    }
    if (auto_test_state == AUTO_TX) AutoTest_Transmit();
    if (auto_test_state != AUTO_IDLE) {
        /* 자동 시험 중에는 수동 명령 무시 */
        test_motor_start = 0U;
        test_motor_stop = 0U;
        test_offset_calibrate = 0U;
    }
}

void AutoTest_OnSample(uint32_t now)
{
    if (auto_test_state == AUTO_IDLE || auto_test_state == AUTO_TX) return;
    float rpm = debug_speed_feedback, pos = debug_position_deg;
    if (auto_test_state == AUTO_POSTSTOP) {
        if (AutoTest_Still(now, rpm, pos)) AutoTest_PrepareFrame();
        return;
    }
    if (!isfinite(rpm) || !isfinite(pos) || !debug_isr_encoder_valid ||
        !Encoder_GetSnapshot().valid || !isfinite(debug_speed_control_dt) ||
        debug_speed_control_dt <= 0.0f || debug_speed_control_dt > 0.05f) {
        AutoTest_End(AUTO_ENCODER, now);
        return;
    }
    if (fabsf(rpm) > AUTO_SPEED_LIMIT) {
        AutoTest_End(AUTO_OVERSPEED, now);
        return;
    }
    if (auto_test_command >= 7U && auto_origin_valid &&
        fabsf(pos-auto_origin) > AUTO_POSITION_LIMIT) {
        AutoTest_End(AUTO_TRAVEL, now);
        return;
    }
    switch (auto_test_state) {
    case AUTO_WAIT_STILL:
        if (!AutoTest_Still(now, rpm, pos)) break;
        SpeedControl_Reset();
        speed_ref_rpm = 0.0f;
        position_mode = 0U;
        auto_test_current_guard = 1U;
        if (Motor_Start() != HAL_OK) {
            AutoTest_End(AUTO_START_FAIL, now);
            break;
        }
        if (auto_test_command <= 6U) {
            auto_start_position = pos;
            AutoTest_BeginBaseline(now);
        } else {
            if (!auto_origin_valid) {
                auto_origin = pos;
                auto_origin_valid = 1U;
            }
            auto_start_position = auto_origin + (auto_test_command == 7U ? -AUTO_POSITION_HALF : AUTO_POSITION_HALF);
            auto_target = auto_origin + (auto_test_command == 7U ? AUTO_POSITION_HALF : -AUTO_POSITION_HALF);
            position_ref_deg = auto_start_position;
            position_mode = 1U;
            AutoTest_Enter(AUTO_PREPOSITION, now);
        }
        break;
    case AUTO_PREPOSITION:
        if (fabsf(pos-auto_start_position) <= 2.0f && fabsf(rpm) <= 5.0f) {
            if (!auto_stable) { auto_stable = 1U; auto_stable_tick = now; }
            if (now-auto_stable_tick >= 400U) AutoTest_BeginBaseline(now);
        } else auto_stable = 0U;
        break;
    case AUTO_BASELINE:
        if (now-auto_phase_tick >= AUTO_BASELINE_MS && foc_log_count >= 20U) {
            if (auto_test_command <= 6U) speed_ref_rpm = auto_target;
            else position_ref_deg = auto_target;
            AutoTest_Enter(AUTO_CAPTURE, now);
        }
        break;
    default:
        break;
    }
}

uint8_t AutoTest_CheckIq(float iq, uint32_t now)
{
    if (AutoTest_IsMotionPhase() && (!isfinite(iq) || fabsf(iq) > AUTO_IQ_LIMIT)) {
        AutoTest_End(AUTO_IQ_FAIL, now);
        return 0U;
    }
    return 1U;
}
