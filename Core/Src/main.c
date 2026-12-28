/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "current_sensor.h"
#include "encoder.h"
#include "dwt_timer.h"
#include "motor_pwm.h"
#include "motor_safety.h"
#include "motor_alignment.h"
#include "motor_control.h"
#include "current_control.h"
#include "speed_control.h"
#include "auto_test.h"

#include <math.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ENCODER_PERIOD_MS   2U
#define SPEED_REF_MAX       500.0f
#define POSITION_KP         1.2f
#define POSITION_RPM_MAX    1000.0f
#define POSITION_DEADBAND   1.0f      // deg
#define POSITION_DECEL      120.0f    // RPM/s
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Live Expressions에서 직접 바꾸는 명령 */
volatile uint8_t test_motor_start = 0U;
volatile uint8_t test_motor_stop = 0U;
volatile uint8_t test_offset_calibrate = 0U;

volatile float speed_ref_rpm = 0.0f;

volatile uint8_t position_mode = 0U;
volatile float position_ref_deg = 0.0f;

/* 상태 확인용 */
volatile uint8_t debug_init_step = 0U;
volatile uint8_t debug_system_ready = 0U;
volatile uint8_t debug_alignment_done = 0U;
volatile uint16_t debug_alignment_zero_raw = 0U;

volatile float debug_speed_feedback = 0.0f;
volatile float debug_speed_control_dt = 0.0f;

volatile float debug_position_deg = 0.0f;
volatile float debug_position_error = 0.0f;
volatile float debug_position_speed_ref = 0.0f;

static uint32_t last_speed_update_count = 0U;

volatile uint8_t position_initialized = 0U;
static uint16_t position_prev_raw = 0U;
static int32_t position_accum_count = 0;

volatile FOC_Log_t foc_log[FOC_LOG_SIZE];
volatile uint32_t foc_log_count = 0U;
volatile uint8_t foc_log_enable = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Init_Fail(void);
static float Position_Control(void);
static void FOC_Log_Save(float reference);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* 초기화 실패 처리 */
static void Init_Fail(void)
{
    Motor_Driver_Disable();

    debug_system_ready = 0U;

    Error_Handler();
}

/* 위치 P 제어: 목표 속도[RPM]를 반환 */
static float Position_Control(void)
{
    float reference;
    float error = position_ref_deg - debug_position_deg;

    debug_position_error = error;

    if (fabsf(error) <= POSITION_DEADBAND)
    {
        reference = 0.0f;
    }
    else
    {
        reference = POSITION_KP * error;

        /* 남은 거리에서 멈출 수 있는 속도로 제한
         * w^2 = 2*a*d 를 RPM, deg 단위로 바꾸면 rpm^2 = a*d/3 */
        float brake_rpm = sqrtf(
            POSITION_DECEL * fabsf(error) / 3.0f
        );

        if (fabsf(reference) > brake_rpm)
        {
            reference = copysignf(brake_rpm, reference);
        }
    }

    /* 최대 속도 제한 */
    if (reference > POSITION_RPM_MAX)
    {
        reference = POSITION_RPM_MAX;
    }
    else if (reference < -POSITION_RPM_MAX)
    {
        reference = -POSITION_RPM_MAX;
    }

    debug_position_speed_ref = reference;

    return reference;
}

static void FOC_Log_Save(float reference)
{
    if (foc_log_enable == 0U || foc_log_count >= FOC_LOG_SIZE)
    {
        return;
    }

    EncoderSnapshot_t snapshot = Encoder_GetSnapshot();

    volatile FOC_Log_t *log = &foc_log[foc_log_count];

    log->timestamp = snapshot.timestamp;
    log->raw_angle = snapshot.raw;

    log->rpm = debug_speed_feedback;
    log->rpm_ref = reference;

    log->iq_ff = debug_speed_iq_ff;
    log->speed_integral = debug_speed_integral;
    log->speed_error = debug_speed_error;
    log->speed_dt = debug_speed_control_dt;

    log->position_ref = position_ref_deg;
    log->position_deg = debug_position_deg;
    log->position_error = debug_position_error;
    log->position_speed_ref = debug_position_speed_ref;

    /* 전류 값은 같은 ISR에서 나온 것끼리 저장 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    log->iq_ref = current_iq_ref;

    log->id = debug_isr_id;
    log->iq = debug_isr_iq;

    log->id_avg = debug_isr_id_avg;
    log->iq_avg = debug_isr_iq_avg;

    log->electrical_angle = debug_isr_electrical_angle;

    log->vd = debug_isr_vd;
    log->vq = debug_isr_vq;

    __set_PRIMASK(primask);

    foc_log_count++;

    if (foc_log_count >= FOC_LOG_SIZE)
    {
        foc_log_enable = 0U;
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_I2C1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  Motor_Driver_Disable();

  debug_init_step = 1U;

  DWT_Timer_Init();
  CurrentControl_Init();
  SpeedControl_Init();

  uint16_t zero_raw = 0U;

  /* 1. 모터 정렬 */
  if (Motor_Align(&zero_raw) != HAL_OK)
  {
      Init_Fail();
  }

  debug_alignment_zero_raw = zero_raw;
  debug_alignment_done = 1U;

  debug_init_step = 2U;

  /* 2. PWM 시작 */
  if (Motor_PWM_Start() != HAL_OK)
  {
      Init_Fail();
  }

  if (Motor_PWM_SetDuty(0.5f, 0.5f, 0.5f) != HAL_OK)
  {
      Init_Fail();
  }

  debug_init_step = 3U;

  /* 3. 엔코더 초기 데이터 갱신 */
  if (Encoder_Update() != HAL_OK)
  {
      Init_Fail();
  }

  debug_init_step = 4U;

  /* 4. ADC 인터럽트 시작 */
  if (CurrentSensor_StartIT() != HAL_OK)
  {
      Init_Fail();
  }

  /* 드라이버 비활성화 및 안정화 대기 */
  Motor_Driver_Disable();
  HAL_Delay(500);

  /* 5. 전류 센서 Offset Calibration */
  CurrentSensor_RequestCalibration();

  debug_init_step = 5U;

  uint32_t start_tick = HAL_GetTick();

  while (debug_calibration_done == 0U ||
         debug_isr_encoder_valid == 0U)
  {
      if (MotorSafety_IsFaultLatched())
      {
          Init_Fail();
      }

      if ((HAL_GetTick() - start_tick) >= 1000U)
      {
          Init_Fail();
      }

      Encoder_Update();

      HAL_Delay(1);
  }

  /* 최종 Fault 확인 */
  if (MotorSafety_IsFaultLatched())
  {
      Init_Fail();
  }

  /* 6. 시스템 초기화 완료 */
  debug_init_step = 6U;
  debug_system_ready = 1U;

  uint32_t last_speed_tick = HAL_GetTick();

  AutoTest_Init();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
      /* 1. ADC Watchdog: 1ms 동안 ADC 인터럽트가 없으면 정지 */
      if (current_control_enabled != 0U)
      {
          uint32_t last_adc_cycle = debug_adc_last_cycle;

          uint32_t elapsed = DWT->CYCCNT - last_adc_cycle;

          if (elapsed > SystemCoreClock / 1000U)
          {
              MotorSafety_Trip(FAULT_ADC_TIMEOUT);
              Motor_Stop();
          }
      }

      /* 2. Fault 처리 */
      if (MotorSafety_IsFaultLatched())
      {
          Motor_Stop();
          SpeedControl_Reset();

          speed_ref_rpm = 0.0f;

          debug_system_ready = 0U;
          test_motor_start = 0U;
      }

      AutoTest_Poll();

      /* 3. 모터 정지 */
      if (test_motor_stop != 0U)
      {
          test_motor_stop = 0U;
          test_motor_start = 0U;

          Motor_Stop();
          SpeedControl_Reset();

          speed_ref_rpm = 0.0f;
      }

      /* 4. 전류 센서 수동 재보정 (정지 상태에서만) */
      if (test_offset_calibrate != 0U)
      {
          test_offset_calibrate = 0U;

          if (current_control_enabled == 0U &&
              !MotorSafety_IsFaultLatched() &&
              fabsf(debug_encoder_rpm) < 5.0f)
          {
              test_motor_start = 0U;

              Motor_Stop();
              SpeedControl_Reset();

              speed_ref_rpm = 0.0f;

              CurrentSensor_RequestCalibration();
          }
      }
      /* 5. 모터 시작 */
      else if (test_motor_start != 0U)
      {
          test_motor_start = 0U;

          SpeedControl_Reset();

          speed_ref_rpm = 0.0f;

          /* 이전 위치 명령 초기화 */
          position_mode = 0U;
          position_ref_deg = debug_position_deg;

          debug_position_error = 0.0f;
          debug_position_speed_ref = 0.0f;

          if (!MotorSafety_IsFaultLatched() &&
              debug_system_ready != 0U)
          {
              Motor_Start();
          }
      }

      /* 6. Encoder update : 2ms */
      uint32_t now = HAL_GetTick();

      if ((now - last_speed_tick) < ENCODER_PERIOD_MS)
      {
          continue;
      }

      last_speed_tick = now;

      if (Encoder_Update() != HAL_OK)
      {
          if (current_control_enabled != 0U)
          {
              MotorSafety_Trip(FAULT_ENCODER);
              Motor_Stop();
              SpeedControl_Reset();
          }

          continue;
      }

      /* Position Feedback */
      uint16_t position_raw = Encoder_GetSnapshot().raw;

      if (position_initialized == 0U)
      {
          position_accum_count = 0;
          position_initialized = 1U;
      }
      else
      {
          position_accum_count +=
              Encoder_GetDelta(position_raw, position_prev_raw);
      }

      position_prev_raw = position_raw;

      debug_position_deg =
          (float)position_accum_count * (360.0f / 4096.0f);

      /* 7. 새로운 속도 측정값이 나왔을 때만 제어 (약 20ms) */
      if (debug_encoder_speed_update_count ==
          last_speed_update_count)
      {
          continue;
      }

      last_speed_update_count =
          debug_encoder_speed_update_count;

      debug_speed_feedback = debug_encoder_rpm;
      debug_speed_control_dt = debug_encoder_speed_dt;

      AutoTest_OnSample(HAL_GetTick());

      if (current_control_enabled == 0U ||
          MotorSafety_IsFaultLatched())
      {
          continue;
      }

      float reference = speed_ref_rpm;
      float feedback = debug_speed_feedback;
      float dt = debug_speed_control_dt;

      /* Position P Control */
      if (position_mode != 0U)
      {
          reference = Position_Control();
      }
      else
      {
          debug_position_error = 0.0f;
          debug_position_speed_ref = 0.0f;
      }

      if (!isfinite(reference) ||
          !isfinite(feedback) ||
          !isfinite(dt) ||
          dt <= 0.0f ||
          dt > 0.05f)
      {
          Motor_Stop();
          SpeedControl_Reset();

          continue;
      }

      /* 목표 속도 제한 */
      if (reference > SPEED_REF_MAX)
      {
          reference = SPEED_REF_MAX;
      }
      else if (reference < -SPEED_REF_MAX)
      {
          reference = -SPEED_REF_MAX;
      }

      FOC_Log_Save(reference);

      /* Speed PI */
      float iq_ref;

      if (position_mode != 0U)
      {
          iq_ref = SpeedControl_UpdatePosition(
              reference, feedback, dt);
      }
      else
      {
          iq_ref = SpeedControl_Update(
              reference, feedback, dt);
      }

      if (!AutoTest_CheckIq(iq_ref, HAL_GetTick()))
      {
          continue;
      }

      if (!isfinite(iq_ref))
      {
          Motor_Stop();
          SpeedControl_Reset();

          speed_ref_rpm = 0.0f;

          continue;
      }

      /* 전류 명령 전달 */
      uint32_t primask = __get_PRIMASK();

      __disable_irq();

      if (current_control_enabled != 0U &&
          !MotorSafety_IsFaultLatched())
      {
          current_id_ref = 0.0f;
          current_iq_ref = iq_ref;
      }

      __set_PRIMASK(primask);

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
