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
#include <math.h>
#include <string.h>
#include "stepper.h"
#include "servo_logic.h"
#include "event_log.h"

typedef struct
{
  uint8_t current;
  uint8_t target;
  uint8_t min_angle;
  uint8_t max_angle;
  uint8_t center_angle;
  uint8_t move_active;
  uint8_t stop_requested;
  uint16_t step_period_ms;
  uint16_t pulse_us;
  float pos;
  float vel;
  float acc;
  ServoProfile profile;
} ServoState;

typedef struct
{
  uint32_t magic;
  uint16_t version;
  uint16_t crc;
  uint8_t entries[SERVO_CHANNEL_COUNT][8];
  uint16_t command_timeout_ms;
  uint16_t watchdog_timeout_ms;
  uint16_t stepper_step_period_ms;
  uint8_t max_active_channels;
  uint8_t stepper_restore_position;
  int32_t stepper_min_mdeg;
  int32_t stepper_max_mdeg;
  int32_t stepper_saved_pos_steps;
  uint16_t stepper_steps_per_rev;
  uint16_t reserved;
} ServoCalibrationBlobV4;

_Static_assert(sizeof(ServoCalibrationBlobV4) == 64U, "unexpected v4 blob size");

typedef struct
{
  uint32_t magic;
  uint16_t version;
  uint16_t crc;
  uint8_t entries[SERVO_CHANNEL_COUNT][8];
  uint16_t command_timeout_ms;
  uint16_t watchdog_timeout_ms;
  uint16_t stepper_step_period_ms;
  uint8_t max_active_channels;
  uint8_t stepper_restore_position;
  int32_t stepper_min_mdeg;
  int32_t stepper_max_mdeg;
  int32_t stepper_saved_pos_steps;
  uint16_t stepper_steps_per_rev;
  uint16_t reserved;
  uint8_t scene_servo[4][SERVO_CHANNEL_COUNT];
  int32_t scene_stepper_mdeg[4];
} ServoCalibrationBlobV5;

_Static_assert(sizeof(ServoCalibrationBlobV5) == 96U, "unexpected v5 blob size");

/* v3 blob (kept for backward-compatible loading). */
typedef struct
{
  uint32_t magic;
  uint16_t version;
  uint16_t crc;
  uint8_t entries[SERVO_CHANNEL_COUNT][8];
  uint16_t command_timeout_ms;
  uint16_t watchdog_timeout_ms;
  uint16_t stepper_step_period_ms;
  uint8_t max_active_channels;
  uint8_t reserved;
} ServoCalibrationBlobV3;

_Static_assert(sizeof(ServoCalibrationBlobV3) == 48U, "unexpected v3 blob size");

/* v2 blob (kept for backward-compatible loading). */
typedef struct
{
  uint32_t magic;
  uint16_t version;
  uint16_t crc;
  uint8_t entries[SERVO_CHANNEL_COUNT][8];
} ServoCalibrationBlobV2;

_Static_assert(sizeof(ServoCalibrationBlobV2) == 40U, "unexpected v2 blob size");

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
#define SERVO_CAL_VERSION        5U
#define SERVO_CAL_VERSION_V4     4U
#define SERVO_CAL_VERSION_V3     3U
#define SERVO_CAL_VERSION_V2     2U
#define SERVO_CAL_VERSION_V1     1U
#define SERVO_SCENE_COUNT        4U
#define SERVO_CAL_V5_CRC_LEN     (sizeof(ServoCalibrationBlobV5) - 8U)
#define SERVO_CAL_V4_CRC_LEN     (sizeof(ServoCalibrationBlobV4) - 8U)
#define SERVO_CAL_V3_CRC_LEN     (sizeof(ServoCalibrationBlobV3) - 8U)
/* Last 128 KB Flash sector (sector 7), separate from the firmware image. */
#define SERVO_CAL_FLASH_ADDR     0x08060000UL
#define SERVO_CAL_FLASH_SECTOR   FLASH_SECTOR_7

#define SERVO_TICK_DT_S          0.001f
#define SERVO_POS_EPS_DEG        0.0005f
#define SERVO_VEL_EPS_DPS        0.05f
#define SERVO_ACC_EPS_DPS2       0.5f
#define SERVO_MIN_PROFILE_S      0.02f

static const uint32_t servo_channels[SERVO_CHANNEL_COUNT] = {
  TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4
};

static ServoState servos[SERVO_CHANNEL_COUNT];
static volatile uint8_t max_active_channels = SERVO_DEFAULT_MAX_ACTIVE_CHANNELS;
static volatile uint32_t servo_tick_ms = 0U;

static volatile uint8_t self_test_running = 0U;
static uint8_t self_test_servo = 0U;
static uint8_t self_test_stage = 0U;
static uint8_t self_test_settling = 0U;
static uint8_t self_test_stepper_stage = 0U;
static uint32_t self_test_deadline = 0U;

static volatile uint8_t link_seen = 0U;
static volatile uint32_t last_link_tick = 0U;
static volatile uint8_t link_timeout_fault = 0U;
static volatile uint16_t command_timeout_ms = SERVO_LINK_TIMEOUT_MS;
static volatile uint16_t watchdog_timeout_ms = SERVO_WATCHDOG_TIMEOUT_MS;
static volatile uint8_t watchdog_tripped = 0U;

static volatile uint16_t link_timeout_count = 0U;
static volatile uint16_t watchdog_trip_count = 0U;
static volatile uint16_t estop_count = 0U;
static uint8_t reset_cause = 0U;
static uint8_t led_on = 0U;
static uint8_t fault_valid = 0U;
static uint32_t fault_pc = 0U;
static uint32_t fault_cfsr = 0U;
static uint32_t fault_bfar = 0U;
static uint32_t min_stack_ptr = 0xFFFFFFFFUL;
static uint64_t busy_cycles_acc = 0U;
static uint16_t cpu_load_permille = 0U;
static uint16_t perf_tick_count = 0U;
extern uint32_t _estack;

static volatile uint8_t emergency_stop_active = 0U;
static volatile uint8_t pwm_disabled = 0U;
static uint8_t calibration_default = 1U;
static volatile uint8_t calibration_mode = 0U;
static uint8_t scene_servo[SERVO_SCENE_COUNT][SERVO_CHANNEL_COUNT];
static int32_t scene_stepper_mdeg[SERVO_SCENE_COUNT];

static ServoTrajectoryPoint traj_points[SERVO_TRAJECTORY_MAX_POINTS];
static uint8_t traj_head = 0U;
static uint8_t traj_tail = 0U;
static uint8_t traj_count = 0U;
static volatile uint8_t traj_running = 0U;
static uint32_t traj_point_tick = 0U;
static uint32_t traj_step_tick = 0U;
static uint16_t traj_duration_ms = 0U;
static uint8_t traj_loop_remaining = 1U;
static uint8_t traj_loop_start = 0U;
static uint8_t traj_loop_size = 0U;
static float traj_start_angles[SERVO_CHANNEL_COUNT];
static float traj_target_angles[SERVO_CHANNEL_COUNT];

static TIM_HandleTypeDef htim3;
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
static uint32_t Servo_Lock(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

static void Servo_Unlock(uint32_t primask)
{
  __set_PRIMASK(primask);
}

static void Servo_SaturatingInc(volatile uint16_t *counter)
{
  if (*counter < 0xFFFFU)
  {
    (*counter)++;
  }
}

static void Servo_CaptureResetCause(void)
{
  uint32_t csr = RCC->CSR;
  uint8_t cause = 0U;

  if ((csr & RCC_CSR_IWDGRSTF) != 0U)
  {
    cause |= 0x01U;
  }
  if ((csr & RCC_CSR_WWDGRSTF) != 0U)
  {
    cause |= 0x02U;
  }
  if ((csr & RCC_CSR_SFTRSTF) != 0U)
  {
    cause |= 0x04U;
  }
  if ((csr & RCC_CSR_PORRSTF) != 0U)
  {
    cause |= 0x08U;
  }
  if ((csr & RCC_CSR_PINRSTF) != 0U)
  {
    cause |= 0x10U;
  }
  if ((csr & RCC_CSR_BORRSTF) != 0U)
  {
    cause |= 0x20U;
  }
  reset_cause = cause;
  __HAL_RCC_CLEAR_RESET_FLAGS();
}

void Servo_GetDiag(uint16_t *link_timeouts, uint16_t *watchdog_trips, uint16_t *estops)
{
  uint32_t primask = Servo_Lock();

  if (link_timeouts != NULL)
  {
    *link_timeouts = link_timeout_count;
  }
  if (watchdog_trips != NULL)
  {
    *watchdog_trips = watchdog_trip_count;
  }
  if (estops != NULL)
  {
    *estops = estop_count;
  }
  Servo_Unlock(primask);
}

uint8_t Servo_GetResetCause(void)
{
  return reset_cause;
}

void Servo_GetFault(uint8_t *valid, uint32_t *pc, uint32_t *cfsr, uint32_t *bfar)
{
  if (valid != NULL) { *valid = fault_valid; }
  if (pc != NULL) { *pc = fault_pc; }
  if (cfsr != NULL) { *cfsr = fault_cfsr; }
  if (bfar != NULL) { *bfar = fault_bfar; }
}

void Servo_GetPerf(uint16_t *stack_used, uint16_t *cpu_load_out, uint32_t *uptime_s)
{
  uint32_t primask = Servo_Lock();
  if (stack_used != NULL)
  {
    uint32_t used = 0U;
    if (min_stack_ptr != 0xFFFFFFFFUL)
    {
      used = (uint32_t)((uint32_t)(&_estack) - min_stack_ptr);
    }
    *stack_used = (used > 0xFFFFU) ? 0xFFFFU : (uint16_t)used;
  }
  if (cpu_load_out != NULL)
  {
    *cpu_load_out = cpu_load_permille;
  }
  if (uptime_s != NULL)
  {
    *uptime_s = servo_tick_ms / 1000U;
  }
  Servo_Unlock(primask);
}

static float Servo_MaxSpeedDps(const ServoState *servo)
{
  return 1000.0f / (float)servo->step_period_ms;
}

static float Servo_MaxAccelDps2(const ServoState *servo)
{
  return Servo_MaxSpeedDps(servo) / ((float)SERVO_ACCEL_TIME_MS * SERVO_TICK_DT_S);
}

static float Servo_MaxJerkDps3(const ServoState *servo)
{
  return Servo_MaxAccelDps2(servo) / ((float)SERVO_JERK_TIME_MS * SERVO_TICK_DT_S);
}

static uint8_t Servo_RoundAngle(float angle)
{
  if (angle <= 0.0f)
  {
    return 0U;
  }
  if (angle >= (float)SERVO_MAX_ANGLE_DEG)
  {
    return (uint8_t)SERVO_MAX_ANGLE_DEG;
  }
  return (uint8_t)(angle + 0.5f);
}

static float Servo_ClampAngle(float angle)
{
  if (angle < 0.0f)
  {
    return 0.0f;
  }
  if (angle > (float)SERVO_MAX_ANGLE_DEG)
  {
    return (float)SERVO_MAX_ANGLE_DEG;
  }
  return angle;
}

static uint16_t Servo_RawAngleToPulse(float raw_deg)
{
  float pulse;

  raw_deg = Servo_ClampAngle(raw_deg);
  pulse = (float)SERVO_MIN_PULSE_US +
          (raw_deg * (float)(SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) /
              (float)SERVO_MAX_ANGLE_DEG;
  return (uint16_t)(pulse + 0.5f);
}

static void Servo_ApplyPulse(uint8_t servo_index)
{
  uint16_t pulse = Servo_RawAngleToPulse(servos[servo_index].pos);

  if (pulse != servos[servo_index].pulse_us)
  {
    servos[servo_index].pulse_us = pulse;
    __HAL_TIM_SET_COMPARE(&htim1, servo_channels[servo_index], pulse);
  }
}

static void Servo_ForcePulse(uint8_t servo_index)
{
  uint16_t pulse = Servo_RawAngleToPulse(servos[servo_index].pos);

  servos[servo_index].pulse_us = pulse;
  __HAL_TIM_SET_COMPARE(&htim1, servo_channels[servo_index], pulse);
}

static void Servo_ResetProfile(ServoState *servo)
{
  servo->profile.active = 0U;
  servo->profile.t = 0.0f;
  servo->profile.T = 0.0f;
  servo->vel = 0.0f;
  servo->acc = 0.0f;
}

/* Build a quintic (C2 continuous, jerk-limited) trajectory from the current
 * position/velocity/acceleration to the target at rest. This is the S-curve
 * reference generator; the servo position is evaluated from the polynomial
 * every 1 ms by the timer interrupt. */
static void Servo_PlanProfile(ServoState *servo)
{
  float p0 = servo->pos;
  float v0 = servo->vel;
  float a0 = servo->acc;
  float delta = (float)servo->target - p0;
  float dist = fabsf(delta);

  if ((dist <= SERVO_POS_EPS_DEG) && (fabsf(v0) <= SERVO_VEL_EPS_DPS) &&
      (fabsf(a0) <= SERVO_ACC_EPS_DPS2))
  {
    servo->pos = (float)servo->target;
    servo->current = servo->target;
    Servo_ResetProfile(servo);
    return;
  }

  Servo_LogicProfilePlan(&servo->profile, p0, v0, a0, (float)servo->target,
                         Servo_MaxSpeedDps(servo),
                         Servo_MaxAccelDps2(servo),
                         Servo_MaxJerkDps3(servo));
}

/* Smoothly decelerate to zero velocity using the jerk-limited profile limits.
 * Used by the command-timeout handler so a lost link does not jerk the servos. */
static void Servo_UpdateStop(ServoState *servo, uint8_t servo_index)
{
  float amax = Servo_MaxAccelDps2(servo);
  float jmax = Servo_MaxJerkDps3(servo);
  float v = servo->vel;
  float dir;
  float a_des;
  float da;
  float da_max;

  if ((fabsf(v) <= SERVO_VEL_EPS_DPS) && (fabsf(servo->acc) <= SERVO_ACC_EPS_DPS2))
  {
    servo->current = Servo_RoundAngle(servo->pos);
    servo->pos = (float)servo->current;
    servo->target = servo->current;
    Servo_ResetProfile(servo);
    servo->stop_requested = 0U;
    servo->move_active = 0U;
    Servo_ApplyPulse(servo_index);
    return;
  }

  dir = (v >= 0.0f) ? 1.0f : -1.0f;
  a_des = -dir * amax;
  da = a_des - servo->acc;
  da_max = jmax * SERVO_TICK_DT_S;
  if (da > da_max) { da = da_max; }
  else if (da < -da_max) { da = -da_max; }
  servo->acc += da;
  if (servo->acc > amax) { servo->acc = amax; }
  else if (servo->acc < -amax) { servo->acc = -amax; }

  servo->vel += servo->acc * SERVO_TICK_DT_S;
  if (((v > 0.0f) && (servo->vel < 0.0f)) || ((v < 0.0f) && (servo->vel > 0.0f)))
  {
    servo->vel = 0.0f;
  }
  servo->pos = Servo_ClampAngle(servo->pos + servo->vel * SERVO_TICK_DT_S);
  servo->current = Servo_RoundAngle(servo->pos);
  servo->target = servo->current;
  Servo_ApplyPulse(servo_index);
}

static void Servo_EvalProfile(ServoState *servo, uint8_t servo_index)
{
  float pos;
  float vel;
  float acc;

  if (Servo_LogicProfileStep(&servo->profile, SERVO_TICK_DT_S, &pos, &vel, &acc) == 0U)
  {
    servo->pos = (float)servo->target;
    servo->current = servo->target;
    Servo_ResetProfile(servo);
    servo->move_active = 0U;
    Servo_ApplyPulse(servo_index);
    return;
  }

  servo->pos = Servo_ClampAngle(pos);
  servo->vel = vel;
  servo->acc = acc;
  servo->current = Servo_RoundAngle(servo->pos);
  Servo_ApplyPulse(servo_index);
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
  const ServoCalibrationBlobV5 *blob = (const ServoCalibrationBlobV5 *)SERVO_CAL_FLASH_ADDR;
  uint8_t values[SERVO_CHANNEL_COUNT][3];
  uint16_t speeds[SERVO_CHANNEL_COUNT];
  uint8_t load_settings = 0U;
  uint8_t load_stepper_v4 = 0U;
  uint8_t load_scenes = 0U;
  uint8_t loaded_scene_servo[SERVO_SCENE_COUNT][SERVO_CHANNEL_COUNT];
  int32_t loaded_scene_stepper[SERVO_SCENE_COUNT];
  uint16_t loaded_cmd_timeout = SERVO_LINK_TIMEOUT_MS;
  uint16_t loaded_wd_timeout = SERVO_WATCHDOG_TIMEOUT_MS;
  uint16_t loaded_stepper_period = STEPPER_DEFAULT_STEP_PERIOD_MS;
  uint8_t loaded_max_active = SERVO_DEFAULT_MAX_ACTIVE_CHANNELS;

  if (blob->magic == SERVO_CAL_MAGIC)
  {
    if ((blob->version == SERVO_CAL_VERSION) || (blob->version == SERVO_CAL_VERSION_V4))
    {
      uint16_t crc_len = (blob->version == SERVO_CAL_VERSION) ?
                             (uint16_t)SERVO_CAL_V5_CRC_LEN :
                             (uint16_t)SERVO_CAL_V4_CRC_LEN;
      if (blob->crc != Servo_LogicCrc16((const uint8_t *)blob->entries, crc_len))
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

      if (((blob->command_timeout_ms != 0U) &&
           (blob->command_timeout_ms < SERVO_MIN_TIMEOUT_MS)) ||
          ((blob->watchdog_timeout_ms != 0U) &&
           (blob->watchdog_timeout_ms < SERVO_MIN_TIMEOUT_MS)) ||
          (blob->max_active_channels < 1U) ||
          (blob->max_active_channels > SERVO_CHANNEL_COUNT) ||
          (blob->stepper_step_period_ms < STEPPER_MIN_STEP_PERIOD_MS) ||
          (blob->stepper_step_period_ms > STEPPER_MAX_STEP_PERIOD_MS) ||
          (blob->stepper_restore_position > 1U) ||
          (blob->stepper_min_mdeg < -STEPPER_MAX_LIMIT_MDEG) ||
          (blob->stepper_max_mdeg > STEPPER_MAX_LIMIT_MDEG) ||
          (blob->stepper_min_mdeg > blob->stepper_max_mdeg) ||
          (blob->stepper_steps_per_rev == 0U))
      {
        return 0U;
      }
      loaded_cmd_timeout = blob->command_timeout_ms;
      loaded_wd_timeout = blob->watchdog_timeout_ms;
      loaded_stepper_period = blob->stepper_step_period_ms;
      loaded_max_active = blob->max_active_channels;
      load_settings = 1U;
      load_stepper_v4 = 1U;

      if (blob->version == SERVO_CAL_VERSION)
      {
        for (uint32_t slot = 0U; slot < SERVO_SCENE_COUNT; slot++)
        {
          for (uint32_t ch = 0U; ch < SERVO_CHANNEL_COUNT; ch++)
          {
            if (blob->scene_servo[slot][ch] > SERVO_MAX_ANGLE_DEG)
            {
              return 0U;
            }
            loaded_scene_servo[slot][ch] = blob->scene_servo[slot][ch];
          }
          if ((blob->scene_stepper_mdeg[slot] < -STEPPER_MAX_LIMIT_MDEG) ||
              (blob->scene_stepper_mdeg[slot] > STEPPER_MAX_LIMIT_MDEG))
          {
            return 0U;
          }
          loaded_scene_stepper[slot] = blob->scene_stepper_mdeg[slot];
        }
        load_scenes = 1U;
      }
    }
    else if (blob->version == SERVO_CAL_VERSION_V3)
    {
      const ServoCalibrationBlobV3 *v3 = (const ServoCalibrationBlobV3 *)SERVO_CAL_FLASH_ADDR;
      if (v3->crc != Servo_LogicCrc16((const uint8_t *)v3->entries, (uint16_t)SERVO_CAL_V3_CRC_LEN))
      {
        return 0U;
      }
      for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
      {
        uint8_t min_deg = v3->entries[i][0];
        uint8_t max_deg = v3->entries[i][1];
        uint8_t center_deg = v3->entries[i][2];
        uint16_t period = (uint16_t)v3->entries[i][4] |
                          (uint16_t)((uint16_t)v3->entries[i][5] << 8);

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

      if (((v3->command_timeout_ms != 0U) &&
           (v3->command_timeout_ms < SERVO_MIN_TIMEOUT_MS)) ||
          ((v3->watchdog_timeout_ms != 0U) &&
           (v3->watchdog_timeout_ms < SERVO_MIN_TIMEOUT_MS)) ||
          (v3->max_active_channels < 1U) ||
          (v3->max_active_channels > SERVO_CHANNEL_COUNT) ||
          (v3->stepper_step_period_ms < STEPPER_MIN_STEP_PERIOD_MS) ||
          (v3->stepper_step_period_ms > STEPPER_MAX_STEP_PERIOD_MS))
      {
        return 0U;
      }
      loaded_cmd_timeout = v3->command_timeout_ms;
      loaded_wd_timeout = v3->watchdog_timeout_ms;
      loaded_stepper_period = v3->stepper_step_period_ms;
      loaded_max_active = v3->max_active_channels;
      load_settings = 1U;
    }
    else if (blob->version == SERVO_CAL_VERSION_V2)
    {
      const ServoCalibrationBlobV2 *v2 = (const ServoCalibrationBlobV2 *)SERVO_CAL_FLASH_ADDR;
      if (v2->crc != Servo_LogicCrc16((const uint8_t *)v2->entries, (uint16_t)sizeof(v2->entries)))
      {
        return 0U;
      }
      for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
      {
        uint8_t min_deg = v2->entries[i][0];
        uint8_t max_deg = v2->entries[i][1];
        uint8_t center_deg = v2->entries[i][2];
        uint16_t period = (uint16_t)v2->entries[i][4] |
                          (uint16_t)((uint16_t)v2->entries[i][5] << 8);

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
      if (v1->crc != Servo_LogicCrc16((const uint8_t *)v1->entries, (uint16_t)sizeof(v1->entries)))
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

  if (load_settings != 0U)
  {
    command_timeout_ms = loaded_cmd_timeout;
    watchdog_timeout_ms = loaded_wd_timeout;
    max_active_channels = loaded_max_active;
    (void)Stepper_SetSpeed(loaded_stepper_period);
  }

  if (load_stepper_v4 != 0U)
  {
    (void)Stepper_SetStepsPerRev(blob->stepper_steps_per_rev);
    (void)Stepper_SetLimits(blob->stepper_min_mdeg, blob->stepper_max_mdeg);
    (void)Stepper_SetRestorePosition(blob->stepper_restore_position);
    if (blob->stepper_restore_position != 0U)
    {
      int32_t min_steps = Servo_LogicMilliDegToSteps(blob->stepper_min_mdeg,
                                                     blob->stepper_steps_per_rev);
      int32_t max_steps = Servo_LogicMilliDegToSteps(blob->stepper_max_mdeg,
                                                     blob->stepper_steps_per_rev);
      if ((blob->stepper_saved_pos_steps >= min_steps) &&
          (blob->stepper_saved_pos_steps <= max_steps))
      {
        Stepper_RestorePosition(blob->stepper_saved_pos_steps);
      }
    }
  }

  if (load_scenes != 0U)
  {
    for (uint32_t slot = 0U; slot < SERVO_SCENE_COUNT; slot++)
    {
      for (uint32_t ch = 0U; ch < SERVO_CHANNEL_COUNT; ch++)
      {
        scene_servo[slot][ch] = loaded_scene_servo[slot][ch];
      }
      scene_stepper_mdeg[slot] = loaded_scene_stepper[slot];
    }
  }
  return 1U;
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
  traj_loop_remaining = 1U;
  traj_loop_start = 0U;
  traj_loop_size = 0U;
}

static uint8_t Servo_LogicalToRaw(uint8_t servo_index, uint8_t logical_deg);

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
  return Servo_LogicLogicalToRaw(logical_deg,
                                 servos[servo_index].min_angle,
                                 servos[servo_index].center_angle,
                                 servos[servo_index].max_angle);
}

static uint8_t Servo_RawToLogical(uint8_t servo_index, uint8_t raw_deg)
{
  return Servo_LogicRawToLogical(raw_deg,
                                 servos[servo_index].min_angle,
                                 servos[servo_index].center_angle,
                                 servos[servo_index].max_angle);
}

static void Servo_SetRawTargetInternal(uint8_t servo_index, uint8_t raw_angle)
{
  ServoState *servo = &servos[servo_index];

  if (raw_angle > SERVO_MAX_ANGLE_DEG)
  {
    raw_angle = (uint8_t)SERVO_MAX_ANGLE_DEG;
  }

  servo->stop_requested = 0U;
  servo->target = raw_angle;

  if (servo->move_active != 0U)
  {
    if (fabsf(servo->pos - (float)raw_angle) <= SERVO_POS_EPS_DEG)
    {
      if (fabsf(servo->vel) > SERVO_VEL_EPS_DPS)
      {
        servo->profile.active = 0U;
        servo->stop_requested = 1U;
      }
      else
      {
        servo->current = raw_angle;
        servo->pos = (float)raw_angle;
        Servo_ResetProfile(servo);
        servo->move_active = 0U;
      }
    }
    else
    {
      Servo_PlanProfile(servo);
    }
  }
}

static void Servo_TrajectoryStartPoint(uint32_t now)
{
  ServoTrajectoryPoint *point = &traj_points[traj_head];

  traj_duration_ms = (point->duration_ms == 0U) ? 1U : point->duration_ms;
  traj_point_tick = now;
  traj_step_tick = now;
  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    traj_start_angles[i] = servos[i].pos;
    traj_target_angles[i] = (float)point->raw_angles[i];
    servos[i].target = point->raw_angles[i];
    servos[i].profile.active = 0U;
    servos[i].move_active = 0U;
    servos[i].stop_requested = 0U;
    servos[i].vel = 0.0f;
    servos[i].acc = 0.0f;
  }
}

static void Servo_UpdateTrajectory(uint32_t now)
{
  uint32_t elapsed = (uint32_t)(now - traj_point_tick);

  if ((elapsed >= (uint32_t)traj_duration_ms) || (traj_duration_ms == 0U))
  {
    for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
    {
      servos[i].pos = (float)traj_target_angles[i];
      servos[i].current = traj_points[traj_head].raw_angles[i];
      servos[i].vel = 0.0f;
      servos[i].acc = 0.0f;
      Servo_ApplyPulse((uint8_t)i);
    }
    traj_head = (uint8_t)((traj_head + 1U) % SERVO_TRAJECTORY_MAX_POINTS);
    if (traj_count > 0U)
    {
      traj_count--;
    }
    if (traj_count == 0U)
    {
      if ((traj_loop_remaining > 1U) && (traj_loop_size > 0U))
      {
        traj_loop_remaining--;
        traj_head = traj_loop_start;
        traj_count = traj_loop_size;
        Servo_TrajectoryStartPoint(now);
      }
      else
      {
        traj_running = 0U;
        for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
        {
          servos[i].target = servos[i].current;
        }
      }
    }
    else
    {
      Servo_TrajectoryStartPoint(now);
    }
  }
  else if ((uint32_t)(now - traj_step_tick) >= SERVO_TRAJECTORY_TICK_MS)
  {
    float t = (float)elapsed / (float)traj_duration_ms;
    float s;

    if (t > 1.0f)
    {
      t = 1.0f;
    }
    /* Quintic ease: zero velocity and acceleration at both ends. */
    s = t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f);
    for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
    {
      float angle = traj_start_angles[i] +
                    ((traj_target_angles[i] - traj_start_angles[i]) * s);
      servos[i].pos = Servo_ClampAngle(angle);
      servos[i].current = Servo_RoundAngle(servos[i].pos);
      Servo_ApplyPulse((uint8_t)i);
    }
    traj_step_tick = now;
  }
}

static void Servo_UpdateNormalMotion(void)
{
  uint32_t active = 0U;

  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    if (servos[i].move_active != 0U)
    {
      active++;
    }
  }

  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    ServoState *servo = &servos[i];

    if ((servo->move_active == 0U) &&
        (fabsf(servo->pos - (float)servo->target) > SERVO_POS_EPS_DEG) &&
        (servo->stop_requested == 0U))
    {
      if (active < (uint32_t)max_active_channels)
      {
        servo->move_active = 1U;
        active++;
        Servo_PlanProfile(servo);
      }
    }

    if (servo->move_active != 0U)
    {
      if (servo->stop_requested != 0U)
      {
        Servo_UpdateStop(servo, (uint8_t)i);
      }
      else if (servo->profile.active == 0U)
      {
        if (fabsf(servo->pos - (float)servo->target) <= SERVO_POS_EPS_DEG)
        {
          servo->pos = (float)servo->target;
          servo->current = servo->target;
          Servo_ResetProfile(servo);
          servo->move_active = 0U;
          Servo_ApplyPulse((uint8_t)i);
        }
        else
        {
          Servo_PlanProfile(servo);
        }
      }
      else
      {
        Servo_EvalProfile(servo, (uint8_t)i);
      }
    }
  }
}

static void Servo_FinishSelfTest(uint32_t now)
{
  self_test_running = 0U;
  self_test_settling = 0U;
  self_test_stepper_stage = 0U;
  EventLog_Add(EVENT_SELF_TEST_DONE, 0U, 0U, HAL_GetTick());
  if (link_seen != 0U)
  {
    last_link_tick = now;
  }
}

static void Servo_UpdateSelfTest(uint32_t now)
{
  if (self_test_running == 0U)
  {
    return;
  }

  /* After all four servo channels, exercise the stepper: move away from the
   * zero position and back, then release the coils. */
  if (self_test_stepper_stage != 0U)
  {
    uint8_t busy = 0U;
    uint8_t enabled = 0U;
    int32_t pos_steps = 0;
    int32_t target_steps = 0;

    Stepper_GetStatus(&busy, &enabled, &pos_steps, &target_steps);
    if (busy == 0U)
    {
      if ((self_test_stepper_stage == 1U) &&
          (pos_steps == (int32_t)STEPPER_SELF_TEST_HALF_STEPS))
      {
        self_test_stepper_stage = 2U;
        (void)Stepper_MoveTo(0);
      }
      else if ((self_test_stepper_stage == 2U) && (pos_steps == 0))
      {
        Stepper_Stop();
        Servo_FinishSelfTest(now);
      }
    }
    return;
  }

  ServoState *servo = &servos[self_test_servo];

  if (self_test_settling == 0U)
  {
    if ((servo->pos == (float)servo->target) && (servo->vel == 0.0f) &&
        (servo->acc == 0.0f) && (servo->profile.active == 0U))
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
        self_test_stepper_stage = 1U;
        if (Stepper_MoveTo((int32_t)STEPPER_SELF_TEST_HALF_STEPS) == 0U)
        {
          Stepper_Stop();
          Servo_FinishSelfTest(now);
        }
        return;
      }
      self_test_servo--;
    }

    Servo_SetRawTargetInternal(self_test_servo,
                               Servo_SelfTestAngle(self_test_servo, self_test_stage));
  }
}

static void Servo_EmergencyStopInternal(uint8_t from_watchdog)
{
  self_test_running = 0U;
  self_test_settling = 0U;
  self_test_stepper_stage = 0U;
  emergency_stop_active = 1U;
  pwm_disabled = 1U;
  if (from_watchdog != 0U)
  {
    watchdog_tripped = 1U;
  }
  Stepper_EmergencyStop();
  Servo_ResetTrajectoryState();

  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    servos[i].current = Servo_RoundAngle(servos[i].pos);
    servos[i].target = servos[i].current;
    servos[i].pos = (float)servos[i].current;
    servos[i].move_active = 0U;
    servos[i].stop_requested = 0U;
    Servo_ResetProfile(&servos[i]);
    servos[i].pulse_us = 0U;
    __HAL_TIM_SET_COMPARE(&htim1, servo_channels[i], 0U);
  }
}

static void Servo_CheckLinkState(uint32_t now)
{
  uint32_t elapsed;

  if ((link_seen == 0U) || (self_test_running != 0U))
  {
    return;
  }

  elapsed = (uint32_t)(now - last_link_tick);

  if ((command_timeout_ms != 0U) && (elapsed >= (uint32_t)command_timeout_ms))
  {
    if (link_timeout_fault == 0U)
    {
      link_timeout_fault = 1U;
      Servo_SaturatingInc(&link_timeout_count);
      EventLog_Add(EVENT_LINK_TIMEOUT, 0U, 0U, HAL_GetTick());
      Stepper_LinkTimeoutStop();
      if (traj_running != 0U)
      {
        Servo_ResetTrajectoryState();
      }
      for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
      {
        ServoState *servo = &servos[i];

        if ((fabsf(servo->vel) > SERVO_VEL_EPS_DPS) ||
            (fabsf(servo->pos - (float)servo->target) > SERVO_POS_EPS_DEG))
        {
          servo->profile.active = 0U;
          servo->stop_requested = 1U;
          servo->move_active = 1U;
        }
        else
        {
          servo->current = Servo_RoundAngle(servo->pos);
          servo->pos = (float)servo->current;
          servo->target = servo->current;
        }
      }
    }
  }

  if ((watchdog_timeout_ms != 0U) && (elapsed >= (uint32_t)watchdog_timeout_ms))
  {
    if (emergency_stop_active == 0U)
    {
      link_timeout_fault = 1U;
      Servo_SaturatingInc(&watchdog_trip_count);
      EventLog_Add(EVENT_WATCHDOG_TRIP, 0U, 0U, HAL_GetTick());
      Servo_EmergencyStopInternal(1U);
    }
  }
}

/* On-board PC13 LED (Black Pill: active low).
 *   heartbeat 1 Hz : idle
 *   solid          : servos or stepper moving
 *   fast 10 Hz     : self-test running
 *   2 Hz           : link (command) timeout fault
 *   5 Hz           : emergency stop / watchdog fault */
static void Servo_UpdateLed(uint32_t now)
{
  uint8_t moving = 0U;
  uint8_t on;

  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    if (servos[i].move_active != 0U)
    {
      moving = 1U;
      break;
    }
  }
  if (Stepper_IsBusy() != 0U)
  {
    moving = 1U;
  }

  if ((emergency_stop_active != 0U) || (watchdog_tripped != 0U))
  {
    on = (((now / 100U) & 1U) == 0U) ? 1U : 0U;
  }
  else if (self_test_running != 0U)
  {
    on = (((now / 50U) & 1U) == 0U) ? 1U : 0U;
  }
  else if (link_timeout_fault != 0U)
  {
    on = (((now / 250U) & 1U) == 0U) ? 1U : 0U;
  }
  else if ((moving != 0U) || (traj_running != 0U))
  {
    on = 1U;
  }
  else
  {
    on = (((now / 500U) & 1U) == 0U) ? 1U : 0U;
  }

  if (on != led_on)
  {
    led_on = on;
    if (on != 0U)
    {
      GPIOC->BSRR = ((uint32_t)GPIO_PIN_13 << 16);
    }
    else
    {
      GPIOC->BSRR = GPIO_PIN_13;
    }
  }
}

static void Servo_Tick1ms(void)
{
  uint32_t now = ++servo_tick_ms;
  uint32_t start_cycles = DWT->CYCCNT;
  uint32_t sp = __get_MSP();

  if (sp < min_stack_ptr)
  {
    min_stack_ptr = sp;
  }

  Stepper_Tick1ms();
  Servo_CheckLinkState(now);

  if ((emergency_stop_active == 0U) && (pwm_disabled == 0U))
  {
    if (traj_running != 0U)
    {
      Servo_UpdateTrajectory(now);
    }
    else
    {
      Servo_UpdateNormalMotion();
    }
  }

  Servo_UpdateSelfTest(now);
  Servo_UpdateLed(now);

  busy_cycles_acc += (uint64_t)(DWT->CYCCNT - start_cycles);
  perf_tick_count++;
  if (perf_tick_count >= 1000U)
  {
    uint64_t load = (busy_cycles_acc * 1000U) / 96000000ULL;
    cpu_load_permille = (load > 0xFFFFU) ? 0xFFFFU : (uint16_t)load;
    busy_cycles_acc = 0U;
    perf_tick_count = 0U;
  }
}

static void Servo_InitTickTimer(void)
{
  uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
  uint32_t timer_clk = ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1)
                           ? pclk1
                           : (pclk1 * 2U);

  __HAL_RCC_TIM3_CLK_ENABLE();
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = (uint16_t)((timer_clk / 1000000U) - 1U);
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999U;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.RepetitionCounter = 0U;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_NVIC_SetPriority(TIM3_IRQn, 4U, 0U);
  HAL_NVIC_EnableIRQ(TIM3_IRQn);

  if (HAL_TIM_Base_Start_IT(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  TIM3 update interrupt at 1 kHz: runs the motion planner, S-curve
  *         generator, trajectory playback, link watchdog and self-test.
  */
void TIM3_IRQHandler(void)
{
  if ((__HAL_TIM_GET_FLAG(&htim3, TIM_FLAG_UPDATE) != RESET) &&
      (__HAL_TIM_GET_IT_SOURCE(&htim3, TIM_IT_UPDATE) != RESET))
  {
    __HAL_TIM_CLEAR_IT(&htim3, TIM_IT_UPDATE);
    Servo_Tick1ms();
  }
}

/**
  * @brief  Configure TIM1 CH1..CH4 (PA8..PA11) as 50 Hz PWM for SG90 servos.
  *         TIM1 is clocked from APB2 (96 MHz with APB2 prescaler = 1, or
  *         2x PCLK2 when the APB2 prescaler is not 1). The prescaler is
  *         derived from the actual clock so the timer always ticks at 1 MHz
  *         (1 us/tick), ARR = 19999 -> 20 ms period.
  *         Also starts the 1 kHz TIM3 motion scheduler.
  *         Call after MX_TIM1_Init().
  */
void Servo_Init(void)
{
  TIM_OC_InitTypeDef sConfigOC = {0};
  uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();
  uint32_t timer_clk = ((RCC->CFGR & RCC_CFGR_PPRE2) == RCC_CFGR_PPRE2_DIV1)
                           ? pclk2
                           : (pclk2 * 2U);

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = (uint16_t)((timer_clk / 1000000U) - 1U);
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
  /* Start with no pulses; positions are applied by the 1 ms motion task. */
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
    servos[i].pulse_us = 0U;
  }

  servo_tick_ms = 0U;
  max_active_channels = SERVO_DEFAULT_MAX_ACTIVE_CHANNELS;
  command_timeout_ms = SERVO_LINK_TIMEOUT_MS;
  watchdog_timeout_ms = SERVO_WATCHDOG_TIMEOUT_MS;
  watchdog_tripped = 0U;
  self_test_running = 0U;
  self_test_settling = 0U;
  self_test_stepper_stage = 0U;
  emergency_stop_active = 0U;
  pwm_disabled = 0U;
  calibration_mode = 0U;
  link_seen = 0U;
  last_link_tick = 0U;
  link_timeout_fault = 0U;
  link_timeout_count = 0U;
  watchdog_trip_count = 0U;
  estop_count = 0U;
  (void)Stepper_SetSpeed(STEPPER_DEFAULT_STEP_PERIOD_MS);
  (void)Stepper_SetStepsPerRev((uint16_t)STEPPER_HALF_STEPS_PER_REV);
  (void)Stepper_SetLimits(STEPPER_DEFAULT_MIN_MDEG, STEPPER_DEFAULT_MAX_MDEG);
  (void)Stepper_SetRestorePosition(0U);
  for (uint32_t slot = 0U; slot < SERVO_SCENE_COUNT; slot++)
  {
    for (uint32_t ch = 0U; ch < SERVO_CHANNEL_COUNT; ch++)
    {
      scene_servo[slot][ch] = 90U;
    }
    scene_stepper_mdeg[slot] = 0;
  }
  Servo_ResetTrajectoryState();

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
    servos[i].pos = (float)servos[i].center_angle;
    servos[i].move_active = 0U;
    servos[i].stop_requested = 0U;
    Servo_ResetProfile(&servos[i]);
  }

  Servo_CaptureResetCause();
  __HAL_RCC_PWR_CLK_ENABLE();
  HAL_PWR_EnableBkUpAccess();
  if (RTC->BKP0R == 0xFA17C0DEUL)
  {
    fault_valid = 1U;
    fault_pc = RTC->BKP1R;
    fault_cfsr = RTC->BKP2R;
    fault_bfar = RTC->BKP4R;
  }
  EventLog_Init();
  EventLog_Add(EVENT_BOOT, reset_cause, 0U, HAL_GetTick());
  if (fault_valid != 0U)
  {
    EventLog_Add(EVENT_FAULT, (uint8_t)(fault_cfsr & 0xFFU), 0U, HAL_GetTick());
  }
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  min_stack_ptr = __get_MSP();
  busy_cycles_acc = 0U;
  cpu_load_permille = 0U;
  perf_tick_count = 0U;
  Servo_InitTickTimer();
}

/**
  * @brief  Start a non-blocking startup self-test: move each servo one by one,
  *         starting from the last channel (CH4 -> CH1), through the calibrated
  *         test range and back to the center position.
  */
void Servo_StartSelfTest(void)
{
  uint32_t primask = Servo_Lock();

  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    servos[i].current = servos[i].center_angle;
    servos[i].target = servos[i].center_angle;
    servos[i].pos = (float)servos[i].center_angle;
    servos[i].move_active = 0U;
    servos[i].stop_requested = 0U;
    Servo_ResetProfile(&servos[i]);
  }
  calibration_mode = 0U;
  Stepper_Stop();
  (void)Stepper_SetZero();

  self_test_running = 1U;
  self_test_servo = (uint8_t)(SERVO_CHANNEL_COUNT - 1U);
  self_test_stage = 0U;
  self_test_settling = 0U;
  self_test_stepper_stage = 0U;
  link_seen = 0U;
  link_timeout_fault = 0U;
  Servo_ResetTrajectoryState();
  Servo_SetRawTargetInternal(self_test_servo, Servo_SelfTestAngle(self_test_servo, 0U));
  Servo_Unlock(primask);
}

/**
  * @brief  Report valid protocol activity from the host (resets link watchdog).
  */
void Servo_LinkActivity(void)
{
  uint32_t primask = Servo_Lock();

  link_seen = 1U;
  last_link_tick = servo_tick_ms;
  if ((watchdog_tripped == 0U) && (emergency_stop_active == 0U))
  {
    link_timeout_fault = 0U;
  }
  Servo_Unlock(primask);
}

uint8_t Servo_IsSelfTestRunning(void)
{
  uint32_t primask = Servo_Lock();
  uint8_t value = self_test_running;
  Servo_Unlock(primask);
  return value;
}

uint8_t Servo_IsEmergencyStopped(void)
{
  uint32_t primask = Servo_Lock();
  uint8_t value = emergency_stop_active;
  Servo_Unlock(primask);
  return value;
}

uint8_t Servo_IsCalibrationMode(void)
{
  uint32_t primask = Servo_Lock();
  uint8_t value = calibration_mode;
  Servo_Unlock(primask);
  return value;
}

void Servo_SetCalibrationMode(uint8_t enable)
{
  uint32_t primask = Servo_Lock();

  calibration_mode = (enable != 0U) ? 1U : 0U;
  link_timeout_fault = 0U;
  Servo_ResetTrajectoryState();
  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    ServoState *servo = &servos[i];
    uint8_t angle = Servo_RoundAngle(servo->pos);

    servo->current = angle;
    servo->target = angle;
    servo->pos = (float)angle;
    servo->move_active = 0U;
    servo->stop_requested = 0U;
    Servo_ResetProfile(servo);
    if (pwm_disabled == 0U)
    {
      Servo_ForcePulse((uint8_t)i);
    }
  }
  Servo_Unlock(primask);
}

uint8_t Servo_SetTimeouts(uint16_t command_timeout, uint16_t watchdog_timeout)
{
  uint32_t primask;

  if (((command_timeout != 0U) && (command_timeout < SERVO_MIN_TIMEOUT_MS)) ||
      ((watchdog_timeout != 0U) && (watchdog_timeout < SERVO_MIN_TIMEOUT_MS)))
  {
    return 0U;
  }

  primask = Servo_Lock();
  command_timeout_ms = command_timeout;
  watchdog_timeout_ms = watchdog_timeout;
  Servo_Unlock(primask);
  return 1U;
}

void Servo_GetTimeouts(uint16_t *command_timeout, uint16_t *watchdog_timeout)
{
  uint32_t primask = Servo_Lock();

  if (command_timeout != NULL)
  {
    *command_timeout = command_timeout_ms;
  }
  if (watchdog_timeout != NULL)
  {
    *watchdog_timeout = watchdog_timeout_ms;
  }
  Servo_Unlock(primask);
}

uint8_t Servo_SetMaxActiveChannels(uint8_t max_channels)
{
  uint32_t primask;

  if ((max_channels < 1U) || (max_channels > SERVO_CHANNEL_COUNT))
  {
    return 0U;
  }

  primask = Servo_Lock();
  max_active_channels = max_channels;
  Servo_Unlock(primask);
  return 1U;
}

uint8_t Servo_GetMaxActiveChannels(void)
{
  uint32_t primask = Servo_Lock();
  uint8_t value = max_active_channels;
  Servo_Unlock(primask);
  return value;
}

uint8_t Servo_GetStatusFlags(void)
{
  uint32_t primask = Servo_Lock();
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
  if (watchdog_tripped != 0U)
  {
    flags |= SERVO_FLAG_WATCHDOG_TIMEOUT;
  }
  Servo_Unlock(primask);
  return flags;
}

uint8_t Servo_SetTargetAngle(uint8_t servo_index, uint8_t angle_deg)
{
  uint8_t raw_angle;
  uint32_t primask;

  if ((servo_index >= SERVO_CHANNEL_COUNT) ||
      (angle_deg > SERVO_MAX_ANGLE_DEG) ||
      (emergency_stop_active != 0U) ||
      (pwm_disabled != 0U) ||
      (watchdog_tripped != 0U))
  {
    return 0U;
  }

  primask = Servo_Lock();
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

  Servo_SetRawTargetInternal(servo_index, raw_angle);
  link_timeout_fault = 0U;
  Servo_Unlock(primask);
  return 1U;
}

uint8_t Servo_GetTargetAngle(uint8_t servo_index)
{
  uint8_t value;

  if (servo_index >= SERVO_CHANNEL_COUNT)
  {
    return 0U;
  }
  uint32_t primask = Servo_Lock();
  if (calibration_mode != 0U)
  {
    value = servos[servo_index].target;
  }
  else
  {
    value = Servo_RawToLogical(servo_index, servos[servo_index].target);
  }
  Servo_Unlock(primask);
  return value;
}

uint8_t Servo_GetCurrentAngle(uint8_t servo_index)
{
  uint8_t value;

  if (servo_index >= SERVO_CHANNEL_COUNT)
  {
    return 0U;
  }
  uint32_t primask = Servo_Lock();
  if (calibration_mode != 0U)
  {
    value = servos[servo_index].current;
  }
  else
  {
    value = Servo_RawToLogical(servo_index, servos[servo_index].current);
  }
  Servo_Unlock(primask);
  return value;
}

uint8_t Servo_SetSpeed(uint8_t servo_index, uint16_t step_period_ms)
{
  uint32_t primask;

  if ((servo_index >= SERVO_CHANNEL_COUNT) ||
      (step_period_ms < SERVO_MIN_STEP_PERIOD_MS) ||
      (step_period_ms > SERVO_MAX_STEP_PERIOD_MS))
  {
    return 0U;
  }

  primask = Servo_Lock();
  servos[servo_index].step_period_ms = step_period_ms;
  if ((servos[servo_index].move_active != 0U) &&
      (servos[servo_index].profile.active != 0U))
  {
    Servo_PlanProfile(&servos[servo_index]);
  }
  Servo_Unlock(primask);
  return 1U;
}

uint16_t Servo_GetSpeed(uint8_t servo_index)
{
  uint16_t value;

  if (servo_index >= SERVO_CHANNEL_COUNT)
  {
    return 0U;
  }
  uint32_t primask = Servo_Lock();
  value = servos[servo_index].step_period_ms;
  Servo_Unlock(primask);
  return value;
}

void Servo_Stop(void)
{
  uint32_t primask = Servo_Lock();

  self_test_running = 0U;
  self_test_settling = 0U;
  self_test_stepper_stage = 0U;
  link_timeout_fault = 0U;
  Stepper_Stop();
  EventLog_Add(EVENT_STOP, 0U, 0U, HAL_GetTick());
  Servo_ResetTrajectoryState();

  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    ServoState *servo = &servos[i];
    uint8_t angle = Servo_RoundAngle(servo->pos);

    servo->current = angle;
    servo->target = angle;
    servo->pos = (float)angle;
    servo->move_active = 0U;
    servo->stop_requested = 0U;
    Servo_ResetProfile(servo);
    if (pwm_disabled == 0U)
    {
      Servo_ForcePulse((uint8_t)i);
    }
  }
  Servo_Unlock(primask);
}

void Servo_EmergencyStop(void)
{
  uint32_t primask = Servo_Lock();

  link_timeout_fault = 0U;
  Servo_SaturatingInc(&estop_count);
  EventLog_Add(EVENT_ESTOP, 0U, 0U, HAL_GetTick());
  Servo_EmergencyStopInternal(0U);
  Servo_Unlock(primask);
}

void Servo_ClearEmergencyStop(void)
{
  uint32_t primask = Servo_Lock();

  if ((emergency_stop_active != 0U) || (pwm_disabled != 0U))
  {
    emergency_stop_active = 0U;
    pwm_disabled = 0U;
    watchdog_tripped = 0U;
    link_timeout_fault = 0U;
    Stepper_ClearEmergencyStop();
    EventLog_Add(EVENT_CLEAR_ESTOP, 0U, 0U, HAL_GetTick());
    Servo_ResetTrajectoryState();

    for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
    {
      servos[i].target = servos[i].current;
      servos[i].pos = (float)servos[i].current;
      servos[i].move_active = 0U;
      servos[i].stop_requested = 0U;
      Servo_ResetProfile(&servos[i]);
      Servo_ForcePulse((uint8_t)i);
    }
  }
  Servo_Unlock(primask);
}

uint8_t Servo_SetCalibration(uint8_t servo_index,
                             uint8_t min_deg,
                             uint8_t max_deg,
                             uint8_t center_deg)
{
  uint32_t primask;

  if ((servo_index >= SERVO_CHANNEL_COUNT) ||
      (max_deg > SERVO_MAX_ANGLE_DEG) ||
      (min_deg > center_deg) ||
      (center_deg > max_deg))
  {
    return 0U;
  }

  primask = Servo_Lock();
  ServoState *servo = &servos[servo_index];

  servo->min_angle = min_deg;
  servo->max_angle = max_deg;
  servo->center_angle = center_deg;

  if (servo->pos < (float)min_deg)
  {
    servo->pos = (float)min_deg;
    servo->profile.active = 0U;
    servo->move_active = 0U;
    servo->stop_requested = 0U;
    servo->vel = 0.0f;
    servo->acc = 0.0f;
  }
  else if (servo->pos > (float)max_deg)
  {
    servo->pos = (float)max_deg;
    servo->profile.active = 0U;
    servo->move_active = 0U;
    servo->stop_requested = 0U;
    servo->vel = 0.0f;
    servo->acc = 0.0f;
  }

  if (servo->target < min_deg)
  {
    servo->target = min_deg;
  }
  else if (servo->target > max_deg)
  {
    servo->target = max_deg;
  }
  servo->current = Servo_RoundAngle(servo->pos);

  if ((servo->move_active != 0U) && (servo->stop_requested == 0U))
  {
    Servo_PlanProfile(servo);
  }

  if (pwm_disabled == 0U)
  {
    Servo_ForcePulse(servo_index);
  }
  Servo_Unlock(primask);
  return 1U;
}

void Servo_ResetCalibration(uint8_t servo_index)
{
  uint32_t primask;

  if (servo_index >= SERVO_CHANNEL_COUNT)
  {
    return;
  }
  primask = Servo_Lock();
  servos[servo_index].min_angle = (uint8_t)SERVO_DEFAULT_MIN_ANGLE_DEG;
  servos[servo_index].max_angle = (uint8_t)SERVO_DEFAULT_MAX_ANGLE_DEG;
  servos[servo_index].center_angle = (uint8_t)SERVO_DEFAULT_CENTER_ANGLE_DEG;
  Servo_Unlock(primask);
}

uint8_t Servo_GetCalibration(uint8_t servo_index,
                             uint8_t *min_deg,
                             uint8_t *max_deg,
                             uint8_t *center_deg)
{
  uint32_t primask;

  if ((servo_index >= SERVO_CHANNEL_COUNT) ||
      (min_deg == NULL) || (max_deg == NULL) || (center_deg == NULL))
  {
    return 0U;
  }

  primask = Servo_Lock();
  *min_deg = servos[servo_index].min_angle;
  *max_deg = servos[servo_index].max_angle;
  *center_deg = servos[servo_index].center_angle;
  Servo_Unlock(primask);
  return 1U;
}

uint8_t Servo_SaveCalibration(void)
{
  ServoCalibrationBlobV5 blob;
  uint32_t words[sizeof(ServoCalibrationBlobV5) / sizeof(uint32_t)];
  FLASH_EraseInitTypeDef erase = {0};
  uint32_t sector_error = 0U;
  uint8_t ok = 1U;
  uint32_t primask;

  memset(&blob, 0, sizeof(blob));
  blob.magic = SERVO_CAL_MAGIC;
  blob.version = SERVO_CAL_VERSION;
  primask = Servo_Lock();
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
  blob.command_timeout_ms = command_timeout_ms;
  blob.watchdog_timeout_ms = watchdog_timeout_ms;
  blob.stepper_step_period_ms = Stepper_GetSpeed();
  blob.max_active_channels = max_active_channels;
  blob.stepper_restore_position = Stepper_GetRestorePosition();
  Stepper_GetLimits(&blob.stepper_min_mdeg, &blob.stepper_max_mdeg);
  blob.stepper_saved_pos_steps = Stepper_GetPositionSteps();
  blob.stepper_steps_per_rev = Stepper_GetStepsPerRev();
  blob.reserved = 0U;
  for (uint32_t slot = 0U; slot < SERVO_SCENE_COUNT; slot++)
  {
    for (uint32_t ch = 0U; ch < SERVO_CHANNEL_COUNT; ch++)
    {
      blob.scene_servo[slot][ch] = scene_servo[slot][ch];
    }
    blob.scene_stepper_mdeg[slot] = scene_stepper_mdeg[slot];
  }
  Servo_Unlock(primask);
  blob.crc = Servo_LogicCrc16((const uint8_t *)blob.entries, (uint16_t)SERVO_CAL_V5_CRC_LEN);
  memcpy(words, &blob, sizeof(blob));

  {
    const uint8_t *stored_bytes = (const uint8_t *)SERVO_CAL_FLASH_ADDR;
    const uint8_t *new_bytes = (const uint8_t *)&blob;
    uint8_t identical = 1U;
    for (uint32_t i = 0U; i < sizeof(blob); i++)
    {
      if (stored_bytes[i] != new_bytes[i])
      {
        identical = 0U;
        break;
      }
    }
    if (identical != 0U)
    {
      calibration_default = 0U;
      return 1U;
    }
  }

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
    EventLog_Add(EVENT_CONFIG_SAVED, 0U, 0U, HAL_GetTick());
  }
  return ok;
}

uint8_t Servo_AppendTrajectoryPoint(uint16_t duration_ms,
                                    const uint8_t logical_angles[SERVO_CHANNEL_COUNT])
{
  ServoTrajectoryPoint *point;
  uint32_t i;
  uint32_t primask;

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

  primask = Servo_Lock();
  point = &traj_points[traj_tail];
  point->duration_ms = duration_ms;
  for (i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    point->raw_angles[i] = Servo_UserToRaw((uint8_t)i, logical_angles[i]);
  }

  traj_tail = (uint8_t)((traj_tail + 1U) % SERVO_TRAJECTORY_MAX_POINTS);
  traj_count++;
  Servo_Unlock(primask);
  return 1U;
}

uint8_t Servo_StartTrajectory(void)
{
  return Servo_StartTrajectoryLoops(1U);
}

uint8_t Servo_StartTrajectoryLoops(uint8_t loops)
{
  uint32_t primask = Servo_Lock();

  if ((loops == 0U) || (traj_running != 0U) || (traj_count == 0U) ||
      (self_test_running != 0U) || (emergency_stop_active != 0U) ||
      (pwm_disabled != 0U))
  {
    Servo_Unlock(primask);
    return 0U;
  }

  traj_running = 1U;
  link_timeout_fault = 0U;
  traj_loop_remaining = loops;
  traj_loop_start = traj_head;
  traj_loop_size = traj_count;
  Servo_TrajectoryStartPoint(servo_tick_ms);
  Servo_Unlock(primask);
  return 1U;
}

uint8_t Servo_SetScene(uint8_t slot,
                       const uint8_t angles[SERVO_CHANNEL_COUNT],
                       int32_t stepper_mdeg)
{
  uint32_t primask;

  if ((slot >= SERVO_SCENE_COUNT) || (angles == NULL) ||
      (stepper_mdeg < -STEPPER_MAX_LIMIT_MDEG) ||
      (stepper_mdeg > STEPPER_MAX_LIMIT_MDEG))
  {
    return 0U;
  }
  for (uint32_t ch = 0U; ch < SERVO_CHANNEL_COUNT; ch++)
  {
    if (angles[ch] > SERVO_MAX_ANGLE_DEG)
    {
      return 0U;
    }
  }

  primask = Servo_Lock();
  for (uint32_t ch = 0U; ch < SERVO_CHANNEL_COUNT; ch++)
  {
    scene_servo[slot][ch] = angles[ch];
  }
  scene_stepper_mdeg[slot] = stepper_mdeg;
  Servo_Unlock(primask);
  return 1U;
}

uint8_t Servo_GetScene(uint8_t slot,
                       uint8_t angles[SERVO_CHANNEL_COUNT],
                       int32_t *stepper_mdeg)
{
  uint32_t primask;

  if ((slot >= SERVO_SCENE_COUNT) || (angles == NULL) || (stepper_mdeg == NULL))
  {
    return 0U;
  }
  primask = Servo_Lock();
  for (uint32_t ch = 0U; ch < SERVO_CHANNEL_COUNT; ch++)
  {
    angles[ch] = scene_servo[slot][ch];
  }
  *stepper_mdeg = scene_stepper_mdeg[slot];
  Servo_Unlock(primask);
  return 1U;
}

uint8_t Servo_ClearTrajectory(void)
{
  uint32_t primask = Servo_Lock();

  Servo_ResetTrajectoryState();
  for (uint32_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    ServoState *servo = &servos[i];
    uint8_t angle = Servo_RoundAngle(servo->pos);

    servo->current = angle;
    servo->target = angle;
    servo->pos = (float)angle;
    servo->move_active = 0U;
    servo->stop_requested = 0U;
    Servo_ResetProfile(servo);
    if (pwm_disabled == 0U)
    {
      Servo_ForcePulse((uint8_t)i);
    }
  }
  Servo_Unlock(primask);
  return 1U;
}

uint8_t Servo_IsTrajectoryRunning(void)
{
  uint32_t primask = Servo_Lock();
  uint8_t value = traj_running;
  Servo_Unlock(primask);
  return value;
}
/* USER CODE END 1 */

