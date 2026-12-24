/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.c
  * @brief   This file provides code for the configuration
  *          of the TIM instances.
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
#include "tim.h"

/* USER CODE BEGIN 0 */
#include <string.h>

typedef struct
{
  uint8_t current;
  uint8_t target;
  uint8_t move_start;
  uint8_t min_angle;
  uint8_t max_angle;
  uint8_t center_angle;
  uint16_t step_period_ms;
} ServoState;

typedef struct
{
  uint32_t magic;
  uint16_t version;
  uint16_t crc;
  uint8_t entries[SERVO_CHANNEL_COUNT][8];
} ServoCalibrationBlob;

_Static_assert(sizeof(ServoCalibrationBlob) == 40U, "unexpected calibration blob size");

/* Legacy v1 calibration blob (kept for backward-compatible loading). */
typedef struct
{
  uint32_t magic;
  uint16_t version;
  uint16_t crc;
  uint8_t entries[SERVO_CHANNEL_COUNT][4];
} ServoCalibrationBlobV1;

typedef struct
{
  uint16_t duration_ms;
  uint8_t raw_angles[SERVO_CHANNEL_COUNT];
} ServoTrajectoryPoint;

#define SERVO_CAL_MAGIC          0x4C414353UL /* "SCAL" */
#define SERVO_CAL_VERSION        2U
#define SERVO_CAL_VERSION_V1     1U
/* Last 128 KB Flash sector (sector 7), separate from the firmware image. */
#define SERVO_CAL_FLASH_ADDR     0x08060000UL
#define SERVO_CAL_FLASH_SECTOR   FLASH_SECTOR_7

static const uint32_t servo_channels[SERVO_CHANNEL_COUNT] = {
  TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4
};

static ServoState servos[SERVO_CHANNEL_COUNT];
static int8_t active_servo = -1;
static uint8_t next_servo_check = 0U;
static uint32_t last_step_tick = 0U;

static uint8_t self_test_running = 0U;
static uint8_t self_test_servo = 0U;
static uint8_t self_test_stage = 0U;
static uint8_t self_test_settling = 0U;
static uint32_t self_test_deadline = 0U;

static uint8_t link_seen = 0U;
static uint32_t last_link_tick = 0U;
static uint8_t link_timeout_fault = 0U;

static uint8_t emergency_stop_active = 0U;
static uint8_t pwm_disabled = 0U;
static uint8_t calibration_default = 1U;
static uint8_t calibration_mode = 0U;

static ServoTrajectoryPoint traj_points[SERVO_TRAJECTORY_MAX_POINTS];
static uint8_t traj_head = 0U;
static uint8_t traj_tail = 0U;
static uint8_t traj_count = 0U;
static uint8_t traj_running = 0U;
static uint32_t traj_point_tick = 0U;
static uint32_t traj_step_tick = 0U;
static uint16_t traj_duration_ms = 0U;
static uint8_t traj_start_angles[SERVO_CHANNEL_COUNT];
static uint8_t traj_target_angles[SERVO_CHANNEL_COUNT];
/* USER CODE END 0 */

TIM_HandleTypeDef htim1;

/* TIM1 init function */
void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_ACTIVE;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  __HAL_TIM_ENABLE_OCxPRELOAD(&htim1, TIM_CHANNEL_1);
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  __HAL_TIM_ENABLE_OCxPRELOAD(&htim1, TIM_CHANNEL_2);
  sConfigOC.OCMode = TIM_OCMODE_TIMING;
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef* tim_baseHandle)
{

  if(tim_baseHandle->Instance==TIM1)
  {
  /* USER CODE BEGIN TIM1_MspInit 0 */

  /* USER CODE END TIM1_MspInit 0 */
    /* TIM1 clock enable */
    __HAL_RCC_TIM1_CLK_ENABLE();
  /* USER CODE BEGIN TIM1_MspInit 1 */

  /* USER CODE END TIM1_MspInit 1 */
  }
}
void HAL_TIM_MspPostInit(TIM_HandleTypeDef* timHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(timHandle->Instance==TIM1)
  {
  /* USER CODE BEGIN TIM1_MspPostInit 0 */

  /* USER CODE END TIM1_MspPostInit 0 */

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**TIM1 GPIO Configuration
    PA8     ------> TIM1_CH1
    PA9     ------> TIM1_CH2
    PA10     ------> TIM1_CH3
    PA11     ------> TIM1_CH4
    */
    GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* USER CODE BEGIN TIM1_MspPostInit 1 */

  /* USER CODE END TIM1_MspPostInit 1 */
  }

}

void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef* tim_baseHandle)
{

  if(tim_baseHandle->Instance==TIM1)
  {
  /* USER CODE BEGIN TIM1_MspDeInit 0 */

  /* USER CODE END TIM1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM1_CLK_DISABLE();
  /* USER CODE BEGIN TIM1_MspDeInit 1 */

  /* USER CODE END TIM1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
static uint16_t Servo_Crc16Update(uint16_t crc, uint8_t byte)
{
  crc ^= (uint16_t)((uint16_t)byte << 8);
  for (uint8_t bit = 0U; bit < 8U; bit++)
  {
    if ((crc & 0x8000U) != 0U)
    {
      crc = (uint16_t)((crc << 1) ^ 0x1021U);
    }
    else
    {
      crc = (uint16_t)(crc << 1);
    }
  }
  return crc;
}

static uint16_t Servo_Crc16(const uint8_t *data, uint16_t length)
{
  uint16_t crc = 0xFFFFU;
  for (uint16_t i = 0U; i < length; i++)
  {
    crc = Servo_Crc16Update(crc, data[i]);
  }
  return crc;
}

static void Servo_SetDefaultCalibration(void)
{
  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    servos[i].min_angle = (uint8_t)SERVO_DEFAULT_MIN_ANGLE_DEG;
    servos[i].max_angle = (uint8_t)SERVO_DEFAULT_MAX_ANGLE_DEG;
    servos[i].center_angle = (uint8_t)SERVO_DEFAULT_CENTER_ANGLE_DEG;
  }
}

static uint8_t Servo_LoadCalibration(void)
{
  const ServoCalibrationBlob *blob = (const ServoCalibrationBlob *)SERVO_CAL_FLASH_ADDR;
  uint8_t values[SERVO_CHANNEL_COUNT][3];
  uint16_t speeds[SERVO_CHANNEL_COUNT];

  if (blob->magic == SERVO_CAL_MAGIC)
  {
    if (blob->version == SERVO_CAL_VERSION)
    {
      if (blob->crc != Servo_Crc16((const uint8_t *)blob->entries, (uint16_t)sizeof(blob->entries)))
      {
        return 0U;
      }
      for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
      {
        uint8_t min_deg = blob->entries[i][0];
        uint8_t max_deg = blob->entries[i][1];
        uint8_t center_deg = blob->entries[i][2];
        uint16_t period = (uint16_t)blob->entries[i][4] |
                          (uint16_t)((uint16_t)blob->entries[i][5] << 8);

        if ((max_deg > SERVO_MAX_ANGLE_DEG) ||
            (min_deg > center_deg) ||
            (center_deg > max_deg) ||
            (period < SERVO_MIN_STEP_PERIOD_MS) ||
            (period > SERVO_MAX_STEP_PERIOD_MS))
        {
          return 0U;
        }
        values[i][0] = min_deg;
        values[i][1] = max_deg;
        values[i][2] = center_deg;
        speeds[i] = period;
      }
    }
    else if (blob->version == SERVO_CAL_VERSION_V1)
    {
      const ServoCalibrationBlobV1 *v1 = (const ServoCalibrationBlobV1 *)SERVO_CAL_FLASH_ADDR;
      if (v1->crc != Servo_Crc16((const uint8_t *)v1->entries, (uint16_t)sizeof(v1->entries)))
      {
        return 0U;
      }
      for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
      {
        uint8_t min_deg = v1->entries[i][0];
        uint8_t max_deg = v1->entries[i][1];
        uint8_t center_deg = v1->entries[i][2];

        if ((max_deg > SERVO_MAX_ANGLE_DEG) ||
            (min_deg > center_deg) ||
            (center_deg > max_deg))
        {
          return 0U;
        }
        values[i][0] = min_deg;
        values[i][1] = max_deg;
        values[i][2] = center_deg;
        speeds[i] = (uint16_t)SERVO_DEFAULT_STEP_PERIOD_MS;
      }
    }
    else
    {
      return 0U;
    }
  }
  else
  {
    return 0U;
  }

  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    servos[i].min_angle = values[i][0];
    servos[i].max_angle = values[i][1];
    servos[i].center_angle = values[i][2];
    servos[i].step_period_ms = speeds[i];
  }
  return 1U;
}

static void Servo_WriteAngle(uint8_t servo_index, uint8_t angle_deg)
{
  uint32_t pulse_us;

  if (angle_deg > SERVO_MAX_ANGLE_DEG)
  {
    angle_deg = (uint8_t)SERVO_MAX_ANGLE_DEG;
  }

  pulse_us = SERVO_MIN_PULSE_US +
             ((uint32_t)angle_deg * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / SERVO_MAX_ANGLE_DEG;

  __HAL_TIM_SET_COMPARE(&htim1, servo_channels[servo_index], pulse_us);
}

static void Servo_SetRawTarget(uint8_t servo_index, uint8_t raw_angle)
{
  servos[servo_index].move_start = servos[servo_index].current;
  servos[servo_index].target = raw_angle;
}

static void Servo_ResetTrajectoryState(void)
{
  traj_head = 0U;
  traj_tail = 0U;
  traj_count = 0U;
  traj_running = 0U;
  traj_duration_ms = 0U;
  traj_point_tick = 0U;
  traj_step_tick = 0U;
}

static uint8_t Servo_LogicalToRaw(uint8_t servo_index, uint8_t logical_deg);

static uint16_t Servo_EffectivePeriodMs(const ServoState *servo)
{
  uint32_t elapsed = (servo->current >= servo->move_start)
                         ? (uint32_t)(servo->current - servo->move_start)
                         : (uint32_t)(servo->move_start - servo->current);
  uint32_t remaining = (servo->target >= servo->current)
                           ? (uint32_t)(servo->target - servo->current)
                           : (uint32_t)(servo->current - servo->target);
  uint32_t accel = (uint32_t)SERVO_ACCEL_DEG;
  uint32_t slow = (uint32_t)SERVO_ACCEL_SLOW_FACTOR;
  uint32_t factor_accel;
  uint32_t factor_decel;
  uint32_t factor;

  if (elapsed >= accel)
  {
    factor_accel = 1U;
  }
  else
  {
    factor_accel = slow - ((elapsed * (slow - 1U)) / accel);
  }

  if (remaining >= accel)
  {
    factor_decel = 1U;
  }
  else
  {
    factor_decel = slow - ((remaining * (slow - 1U)) / accel);
  }

  factor = (factor_accel > factor_decel) ? factor_accel : factor_decel;
  return (uint16_t)((uint32_t)servo->step_period_ms * factor);
}

static uint8_t Servo_UserToRaw(uint8_t servo_index, uint8_t angle_deg)
{
  if (calibration_mode != 0U)
  {
    return angle_deg;
  }
  return Servo_LogicalToRaw(servo_index, angle_deg);
}

static uint8_t Servo_SelfTestAngle(uint8_t servo_index, uint8_t stage)
{
  int16_t low = (int16_t)servos[servo_index].center_angle - (int16_t)SERVO_SELF_TEST_HALF_RANGE_DEG;
  int16_t high = (int16_t)servos[servo_index].center_angle + (int16_t)SERVO_SELF_TEST_HALF_RANGE_DEG;

  if (low < (int16_t)servos[servo_index].min_angle)
  {
    low = (int16_t)servos[servo_index].min_angle;
  }
  if (high > (int16_t)servos[servo_index].max_angle)
  {
    high = (int16_t)servos[servo_index].max_angle;
  }

  if (stage == 0U)
  {
    return (uint8_t)low;
  }
  if (stage == 1U)
  {
    return (uint8_t)high;
  }
  return servos[servo_index].center_angle;
}

/* Convert a user/logical angle (0..180) to a raw servo angle using calibrated
 * min/center/max. Logical 0 -> min, 90 -> center, 180 -> max. */
static uint8_t Servo_LogicalToRaw(uint8_t servo_index, uint8_t logical_deg)
{
  uint8_t min_deg = servos[servo_index].min_angle;
  uint8_t max_deg = servos[servo_index].max_angle;
  uint8_t center_deg = servos[servo_index].center_angle;

  if (logical_deg <= 90U)
  {
    uint32_t span = (uint32_t)(center_deg - min_deg);
    return (uint8_t)(min_deg + (((uint32_t)logical_deg * span) + 45U) / 90U);
  }
  else
  {
    uint32_t span = (uint32_t)(max_deg - center_deg);
    return (uint8_t)(center_deg + (((uint32_t)(logical_deg - 90U) * span) + 45U) / 90U);
  }
}

static uint8_t Servo_RawToLogical(uint8_t servo_index, uint8_t raw_deg)
{
  uint8_t min_deg = servos[servo_index].min_angle;
  uint8_t max_deg = servos[servo_index].max_angle;
  uint8_t center_deg = servos[servo_index].center_angle;

  if (raw_deg <= min_deg)
  {
    return 0U;
  }
  if (raw_deg >= max_deg)
  {
    return (uint8_t)SERVO_MAX_ANGLE_DEG;
  }
  if (raw_deg <= center_deg)
  {
    uint32_t span = (uint32_t)(center_deg - min_deg);
    if (span == 0U)
    {
      return 0U;
    }
    return (uint8_t)((((uint32_t)(raw_deg - min_deg) * 90U) + (span / 2U)) / span);
  }
  else
  {
    uint32_t span = (uint32_t)(max_deg - center_deg);
    if (span == 0U)
    {
      return (uint8_t)SERVO_MAX_ANGLE_DEG;
    }
    return (uint8_t)(90U + ((((uint32_t)(raw_deg - center_deg) * 90U) + (span / 2U)) / span));
  }
}

/**
  * @brief  Configure TIM1 CH1..CH4 (PA8..PA11) as 50 Hz PWM for SG90 servos.
  *         TIM1 clock = APB2 = 16 MHz (HSI, APB2 prescaler = 1):
  *         PSC = 15 -> 1 MHz (1 us/tick), ARR = 19999 -> 20 ms period.
  *         Call after MX_TIM1_Init().
  */
void Servo_Init(void)
{
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 15;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = (1000000U / SERVO_PWM_FREQ_HZ) - 1U;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  /* Start with no pulses; positions are applied by Servo_Task(). */
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;

  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }

  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    servos[i].step_period_ms = (uint16_t)SERVO_DEFAULT_STEP_PERIOD_MS;
  }

  if (Servo_LoadCalibration() != 0U)
  {
    calibration_default = 0U;
  }
  else
  {
    Servo_SetDefaultCalibration();
    calibration_default = 1U;
  }

  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    servos[i].current = servos[i].center_angle;
    servos[i].target = servos[i].center_angle;
    servos[i].move_start = servos[i].center_angle;
  }

  active_servo = -1;
  next_servo_check = 0U;
  last_step_tick = HAL_GetTick();
  self_test_running = 0U;
  self_test_settling = 0U;
  emergency_stop_active = 0U;
  pwm_disabled = 0U;
  calibration_mode = 0U;
  link_seen = 0U;
  last_link_tick = HAL_GetTick();
  link_timeout_fault = 0U;
  Servo_ResetTrajectoryState();
}

/**
  * @brief  Start a non-blocking startup self-test: move each servo one by one,
  *         starting from the last channel (CH4 -> CH1), through the calibrated
  *         test range and back to the center position.
  */
void Servo_StartSelfTest(void)
{
  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    servos[i].current = servos[i].center_angle;
    servos[i].target = servos[i].center_angle;
    servos[i].move_start = servos[i].center_angle;
  }
  active_servo = -1;
  next_servo_check = 0U;
  last_step_tick = HAL_GetTick();
  calibration_mode = 0U;

  self_test_running = 1U;
  self_test_servo = (uint8_t)(SERVO_CHANNEL_COUNT - 1U);
  self_test_stage = 0U;
  self_test_settling = 0U;
  link_seen = 0U;
  link_timeout_fault = 0U;
  Servo_ResetTrajectoryState();
  Servo_SetRawTarget(self_test_servo, Servo_SelfTestAngle(self_test_servo, 0U));
}

/**
  * @brief  Report valid protocol activity from the host (resets link timeout).
  */
void Servo_LinkActivity(void)
{
  link_seen = 1U;
  last_link_tick = HAL_GetTick();
}

uint8_t Servo_IsSelfTestRunning(void)
{
  return self_test_running;
}

uint8_t Servo_IsEmergencyStopped(void)
{
  return emergency_stop_active;
}

uint8_t Servo_IsCalibrationMode(void)
{
  return calibration_mode;
}

void Servo_SetCalibrationMode(uint8_t enable)
{
  calibration_mode = (enable != 0U) ? 1U : 0U;
  active_servo = -1;
  link_timeout_fault = 0U;
  Servo_ResetTrajectoryState();
  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    servos[i].target = servos[i].current;
    servos[i].move_start = servos[i].current;
  }
}

uint8_t Servo_GetStatusFlags(void)
{
  uint8_t flags = 0U;

  if (self_test_running != 0U)
  {
    flags |= SERVO_FLAG_SELF_TEST_RUNNING;
  }
  if (emergency_stop_active != 0U)
  {
    flags |= SERVO_FLAG_EMERGENCY_STOP;
  }
  if (link_timeout_fault != 0U)
  {
    flags |= SERVO_FLAG_LINK_TIMEOUT;
  }
  if (pwm_disabled != 0U)
  {
    flags |= SERVO_FLAG_PWM_DISABLED;
  }
  if (calibration_default != 0U)
  {
    flags |= SERVO_FLAG_CALIBRATION_DEFAULT;
  }
  if (calibration_mode != 0U)
  {
    flags |= SERVO_FLAG_CALIBRATION_MODE;
  }
  return flags;
}

uint8_t Servo_SetTargetAngle(uint8_t servo_index, uint8_t angle_deg)
{
  uint8_t raw_angle;

  if ((servo_index >= SERVO_CHANNEL_COUNT) ||
      (angle_deg > SERVO_MAX_ANGLE_DEG) ||
      (emergency_stop_active != 0U) ||
      (pwm_disabled != 0U))
  {
    return 0U;
  }

  if (calibration_mode != 0U)
  {
    /* Calibration mode: full raw 0..180 scale, bypassing calibration limits. */
    raw_angle = angle_deg;
  }
  else
  {
    /* Normal mode: full logical 0..180 scale mapped onto calibrated limits. */
    raw_angle = Servo_LogicalToRaw(servo_index, angle_deg);
  }

  Servo_SetRawTarget(servo_index, raw_angle);
  link_timeout_fault = 0U;
  return 1U;
}

uint8_t Servo_GetTargetAngle(uint8_t servo_index)
{
  if (servo_index >= SERVO_CHANNEL_COUNT)
  {
    return 0U;
  }
  if (calibration_mode != 0U)
  {
    return servos[servo_index].target;
  }
  return Servo_RawToLogical(servo_index, servos[servo_index].target);
}

uint8_t Servo_GetCurrentAngle(uint8_t servo_index)
{
  if (servo_index >= SERVO_CHANNEL_COUNT)
  {
    return 0U;
  }
  if (calibration_mode != 0U)
  {
    return servos[servo_index].current;
  }
  return Servo_RawToLogical(servo_index, servos[servo_index].current);
}

uint8_t Servo_SetSpeed(uint8_t servo_index, uint16_t step_period_ms)
{
  if ((servo_index >= SERVO_CHANNEL_COUNT) ||
      (step_period_ms < SERVO_MIN_STEP_PERIOD_MS) ||
      (step_period_ms > SERVO_MAX_STEP_PERIOD_MS))
  {
    return 0U;
  }

  servos[servo_index].step_period_ms = step_period_ms;
  return 1U;
}

uint16_t Servo_GetSpeed(uint8_t servo_index)
{
  if (servo_index >= SERVO_CHANNEL_COUNT)
  {
    return 0U;
  }
  return servos[servo_index].step_period_ms;
}

void Servo_Stop(void)
{
  self_test_running = 0U;
  self_test_settling = 0U;
  active_servo = -1;
  link_timeout_fault = 0U;
  Servo_ResetTrajectoryState();

  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    servos[i].target = servos[i].current;
    servos[i].move_start = servos[i].current;
    if (pwm_disabled == 0U)
    {
      Servo_WriteAngle((uint8_t)i, servos[i].current);
    }
  }
}

void Servo_EmergencyStop(void)
{
  self_test_running = 0U;
  self_test_settling = 0U;
  active_servo = -1;
  link_timeout_fault = 0U;
  emergency_stop_active = 1U;
  pwm_disabled = 1U;
  Servo_ResetTrajectoryState();

  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    servos[i].target = servos[i].current;
    servos[i].move_start = servos[i].current;
    __HAL_TIM_SET_COMPARE(&htim1, servo_channels[i], 0U);
  }
}

void Servo_ClearEmergencyStop(void)
{
  if ((emergency_stop_active != 0U) || (pwm_disabled != 0U))
  {
    emergency_stop_active = 0U;
    pwm_disabled = 0U;
    active_servo = -1;
    link_timeout_fault = 0U;
    Servo_ResetTrajectoryState();

    for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
    {
      servos[i].target = servos[i].current;
      servos[i].move_start = servos[i].current;
      Servo_WriteAngle((uint8_t)i, servos[i].current);
    }
  }
}

uint8_t Servo_SetCalibration(uint8_t servo_index,
                             uint8_t min_deg,
                             uint8_t max_deg,
                             uint8_t center_deg)
{
  if ((servo_index >= SERVO_CHANNEL_COUNT) ||
      (max_deg > SERVO_MAX_ANGLE_DEG) ||
      (min_deg > center_deg) ||
      (center_deg > max_deg))
  {
    return 0U;
  }

  servos[servo_index].min_angle = min_deg;
  servos[servo_index].max_angle = max_deg;
  servos[servo_index].center_angle = center_deg;

  if (servos[servo_index].current < min_deg)
  {
    servos[servo_index].current = min_deg;
  }
  if (servos[servo_index].current > max_deg)
  {
    servos[servo_index].current = max_deg;
  }
  if (servos[servo_index].target < min_deg)
  {
    servos[servo_index].target = min_deg;
  }
  if (servos[servo_index].target > max_deg)
  {
    servos[servo_index].target = max_deg;
  }
  servos[servo_index].move_start = servos[servo_index].current;

  if (pwm_disabled == 0U)
  {
    Servo_WriteAngle(servo_index, servos[servo_index].current);
  }
  return 1U;
}

void Servo_ResetCalibration(uint8_t servo_index)
{
  if (servo_index >= SERVO_CHANNEL_COUNT)
  {
    return;
  }
  servos[servo_index].min_angle = (uint8_t)SERVO_DEFAULT_MIN_ANGLE_DEG;
  servos[servo_index].max_angle = (uint8_t)SERVO_DEFAULT_MAX_ANGLE_DEG;
  servos[servo_index].center_angle = (uint8_t)SERVO_DEFAULT_CENTER_ANGLE_DEG;
}

uint8_t Servo_GetCalibration(uint8_t servo_index,
                             uint8_t *min_deg,
                             uint8_t *max_deg,
                             uint8_t *center_deg)
{
  if ((servo_index >= SERVO_CHANNEL_COUNT) ||
      (min_deg == NULL) || (max_deg == NULL) || (center_deg == NULL))
  {
    return 0U;
  }

  *min_deg = servos[servo_index].min_angle;
  *max_deg = servos[servo_index].max_angle;
  *center_deg = servos[servo_index].center_angle;
  return 1U;
}

uint8_t Servo_SaveCalibration(void)
{
  ServoCalibrationBlob blob;
  uint32_t words[sizeof(ServoCalibrationBlob) / sizeof(uint32_t)];
  FLASH_EraseInitTypeDef erase = {0};
  uint32_t sector_error = 0U;
  uint8_t ok = 1U;

  memset(&blob, 0, sizeof(blob));
  blob.magic = SERVO_CAL_MAGIC;
  blob.version = SERVO_CAL_VERSION;
  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    blob.entries[i][0] = servos[i].min_angle;
    blob.entries[i][1] = servos[i].max_angle;
    blob.entries[i][2] = servos[i].center_angle;
    blob.entries[i][3] = 0U;
    blob.entries[i][4] = (uint8_t)(servos[i].step_period_ms & 0xFFU);
    blob.entries[i][5] = (uint8_t)((servos[i].step_period_ms >> 8) & 0xFFU);
    blob.entries[i][6] = 0U;
    blob.entries[i][7] = 0U;
  }
  blob.crc = Servo_Crc16((const uint8_t *)blob.entries, (uint16_t)sizeof(blob.entries));
  memcpy(words, &blob, sizeof(blob));

  HAL_FLASH_Unlock();
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                         FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

  erase.TypeErase = FLASH_TYPEERASE_SECTORS;
  erase.VoltageRange = FLASH_VOLTAGE_RANGE_3;
  erase.Sector = SERVO_CAL_FLASH_SECTOR;
  erase.NbSectors = 1U;

  if (HAL_FLASHEx_Erase(&erase, &sector_error) != HAL_OK)
  {
    ok = 0U;
  }

  if (ok != 0U)
  {
    for (uint32_t i = 0U; i < (sizeof(words) / sizeof(words[0])); i++)
    {
      if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,
                            SERVO_CAL_FLASH_ADDR + (i * 4U),
                            (uint64_t)words[i]) != HAL_OK)
      {
        ok = 0U;
        break;
      }
    }
  }

  if (ok != 0U)
  {
    const uint32_t *stored = (const uint32_t *)SERVO_CAL_FLASH_ADDR;
    for (uint32_t i = 0U; i < (sizeof(words) / sizeof(words[0])); i++)
    {
      if (stored[i] != words[i])
      {
        ok = 0U;
        break;
      }
    }
  }

  HAL_FLASH_Lock();

  if (ok != 0U)
  {
    calibration_default = 0U;
  }
  return ok;
}

static void Servo_TrajectoryStartPoint(uint32_t now)
{
  ServoTrajectoryPoint *point = &traj_points[traj_head];

  traj_duration_ms = (point->duration_ms == 0U) ? 1U : point->duration_ms;
  traj_point_tick = now;
  traj_step_tick = now;
  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    traj_start_angles[i] = servos[i].current;
    traj_target_angles[i] = point->raw_angles[i];
    servos[i].move_start = servos[i].current;
    servos[i].target = point->raw_angles[i];
  }
}

uint8_t Servo_AppendTrajectoryPoint(uint16_t duration_ms,
                                    const uint8_t logical_angles[SERVO_CHANNEL_COUNT])
{
  ServoTrajectoryPoint *point;
  uint32_t i;

  if ((logical_angles == NULL) || (traj_running != 0U) ||
      (traj_count >= SERVO_TRAJECTORY_MAX_POINTS))
  {
    return 0U;
  }
  for (i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    if (logical_angles[i] > SERVO_MAX_ANGLE_DEG)
    {
      return 0U;
    }
  }

  point = &traj_points[traj_tail];
  point->duration_ms = duration_ms;
  for (i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    point->raw_angles[i] = Servo_UserToRaw((uint8_t)i, logical_angles[i]);
  }

  traj_tail = (uint8_t)((traj_tail + 1U) % SERVO_TRAJECTORY_MAX_POINTS);
  traj_count++;
  return 1U;
}

uint8_t Servo_StartTrajectory(void)
{
  if ((traj_running != 0U) || (traj_count == 0U) ||
      (self_test_running != 0U) || (emergency_stop_active != 0U) ||
      (pwm_disabled != 0U))
  {
    return 0U;
  }

  active_servo = -1;
  traj_running = 1U;
  link_timeout_fault = 0U;
  Servo_TrajectoryStartPoint(HAL_GetTick());
  return 1U;
}

uint8_t Servo_ClearTrajectory(void)
{
  Servo_ResetTrajectoryState();
  active_servo = -1;
  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    servos[i].target = servos[i].current;
    servos[i].move_start = servos[i].current;
  }
  return 1U;
}

uint8_t Servo_IsTrajectoryRunning(void)
{
  return traj_running;
}

/**
  * @brief  Non-blocking servo task. Moves at most one servo per step by
  *         1 degree with acceleration/deceleration, plays trajectory points,
  *         handles link timeout and advances the startup self-test.
  *         Call continuously from the main loop.
  */
void Servo_Task(void)
{
  uint32_t now = HAL_GetTick();

  if ((link_seen != 0U) && (self_test_running == 0U) &&
      ((uint32_t)(now - last_link_tick) >= SERVO_LINK_TIMEOUT_MS))
  {
    active_servo = -1;
    Servo_ResetTrajectoryState();
    for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
    {
      servos[i].target = servos[i].current;
      servos[i].move_start = servos[i].current;
    }
    link_timeout_fault = 1U;
  }

  if ((emergency_stop_active == 0U) && (pwm_disabled == 0U))
  {
    if (traj_running != 0U)
    {
      uint32_t elapsed = (uint32_t)(now - traj_point_tick);

      if ((elapsed >= traj_duration_ms) || (traj_duration_ms == 0U))
      {
        for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
        {
          servos[i].current = traj_target_angles[i];
          Servo_WriteAngle((uint8_t)i, servos[i].current);
        }

        traj_head = (uint8_t)((traj_head + 1U) % SERVO_TRAJECTORY_MAX_POINTS);
        if (traj_count > 0U)
        {
          traj_count--;
        }
        if (traj_count == 0U)
        {
          traj_running = 0U;
          for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
          {
            servos[i].target = servos[i].current;
            servos[i].move_start = servos[i].current;
          }
        }
        else
        {
          Servo_TrajectoryStartPoint(now);
        }
      }
      else if ((uint32_t)(now - traj_step_tick) >= SERVO_TRAJECTORY_TICK_MS)
      {
        for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
        {
          int32_t start = (int32_t)traj_start_angles[i];
          int32_t delta = (int32_t)traj_target_angles[i] - start;
          int32_t value = start + ((delta * (int32_t)elapsed) / (int32_t)traj_duration_ms);
          uint8_t angle;

          if (value < 0)
          {
            value = 0;
          }
          else if (value > (int32_t)SERVO_MAX_ANGLE_DEG)
          {
            value = (int32_t)SERVO_MAX_ANGLE_DEG;
          }
          angle = (uint8_t)value;
          if (angle != servos[i].current)
          {
            servos[i].current = angle;
            Servo_WriteAngle((uint8_t)i, angle);
          }
        }
        traj_step_tick = now;
      }
    }

    /* Advance at most one active servo by one degree per step period. */
    if (traj_running == 0U)
    {
      if (active_servo < 0)
      {
        for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
        {
          uint8_t index = (uint8_t)((next_servo_check + i) % SERVO_CHANNEL_COUNT);
          if (servos[index].current != servos[index].target)
          {
            active_servo = (int8_t)index;
            next_servo_check = (uint8_t)((index + 1U) % SERVO_CHANNEL_COUNT);
            break;
          }
        }
      }

      if (active_servo >= 0)
      {
        ServoState *servo = &servos[active_servo];

        if (servo->current == servo->target)
        {
          active_servo = -1;
        }
        else if ((uint32_t)(now - last_step_tick) >= Servo_EffectivePeriodMs(servo))
        {
          if (servo->current < servo->target)
          {
            servo->current++;
          }
          else
          {
            servo->current--;
          }
          Servo_WriteAngle((uint8_t)active_servo, servo->current);
          last_step_tick = now;

          if (servo->current == servo->target)
          {
            active_servo = -1;
          }
        }
      }
    }
  }

  /* Advance the startup self-test sequence. */
  if (self_test_running != 0U)
  {
    ServoState *servo = &servos[self_test_servo];

    if (self_test_settling == 0U)
    {
      if (servo->current == servo->target)
      {
        self_test_settling = 1U;
        self_test_deadline = now + SERVO_SELF_TEST_SETTLE_MS;
      }
    }
    else if ((int32_t)(now - self_test_deadline) >= 0)
    {
      self_test_settling = 0U;

      if (self_test_stage < 2U)
      {
        self_test_stage++;
      }
      else
      {
        self_test_stage = 0U;
        if (self_test_servo == 0U)
        {
          self_test_running = 0U;
          if (link_seen != 0U)
          {
            last_link_tick = now;
          }
          return;
        }
        self_test_servo--;
      }

      Servo_SetRawTarget(self_test_servo, Servo_SelfTestAngle(self_test_servo, self_test_stage));
    }
  }
}
/* USER CODE END 1 */

