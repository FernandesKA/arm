/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.h
  * @brief   This file contains all the function prototypes for
  *          the tim.c file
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __TIM_H__
#define __TIM_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern TIM_HandleTypeDef htim1;

/* USER CODE BEGIN Private defines */
/* SG90 servo: 50 Hz PWM (20 ms), pulse 500..2500 us = 0..180 degrees */
#define SERVO_PWM_FREQ_HZ        50U
#define SERVO_MIN_PULSE_US       500U
#define SERVO_MAX_PULSE_US       2500U
#define SERVO_MAX_ANGLE_DEG      180U
#define SERVO_CHANNEL_COUNT      4U

#define SERVO_DEFAULT_MIN_ANGLE_DEG     0U
#define SERVO_DEFAULT_MAX_ANGLE_DEG     180U
#define SERVO_DEFAULT_CENTER_ANGLE_DEG  90U
#define SERVO_SELF_TEST_HALF_RANGE_DEG  45U

#define SERVO_DEFAULT_STEP_PERIOD_MS    5U
#define SERVO_MIN_STEP_PERIOD_MS        1U
#define SERVO_MAX_STEP_PERIOD_MS        1000U
#define SERVO_SELF_TEST_SETTLE_MS       100U

/* Jerk-limited S-curve motion profile (quintic trajectory).
 * Time to ramp speed 0 -> max, and time to ramp acceleration 0 -> max. */
#define SERVO_ACCEL_TIME_MS             150U
#define SERVO_JERK_TIME_MS              50U

/* Trajectory playback queue (quintic ease between points). */
#define SERVO_TRAJECTORY_MAX_POINTS     16U
#define SERVO_TRAJECTORY_TICK_MS        10U

/* Command timeout: if no valid command arrives, motion is smoothly stopped. */
#define SERVO_LINK_TIMEOUT_MS           3000U
/* Hard communication watchdog: disables PWM (e-stop) if still silent.
 * 0 disables the hard stage. Must be >= SERVO_MIN_TIMEOUT_MS or 0. */
#define SERVO_WATCHDOG_TIMEOUT_MS       10000U
#define SERVO_MIN_TIMEOUT_MS            100U

/* Maximum number of channels moving simultaneously (current/load limiting). */
#define SERVO_DEFAULT_MAX_ACTIVE_CHANNELS 1U

/* GET_STATUS flags */
#define SERVO_FLAG_SELF_TEST_RUNNING     0x01U
#define SERVO_FLAG_EMERGENCY_STOP        0x02U
#define SERVO_FLAG_LINK_TIMEOUT          0x04U
#define SERVO_FLAG_PWM_DISABLED          0x08U
#define SERVO_FLAG_CALIBRATION_DEFAULT   0x10U
#define SERVO_FLAG_CALIBRATION_MODE      0x20U
#define SERVO_FLAG_WATCHDOG_TIMEOUT      0x40U
/* USER CODE END Private defines */

void MX_TIM1_Init(void);

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* USER CODE BEGIN Prototypes */
void Servo_Init(void);
void Servo_StartSelfTest(void);
void Servo_LinkActivity(void);

uint8_t Servo_IsSelfTestRunning(void);
uint8_t Servo_IsEmergencyStopped(void);
uint8_t Servo_IsCalibrationMode(void);
uint8_t Servo_GetStatusFlags(void);
void Servo_SetCalibrationMode(uint8_t enable);

uint8_t Servo_SetTimeouts(uint16_t command_timeout_ms, uint16_t watchdog_timeout_ms);
void Servo_GetTimeouts(uint16_t *command_timeout_ms, uint16_t *watchdog_timeout_ms);
uint8_t Servo_SetMaxActiveChannels(uint8_t max_channels);
uint8_t Servo_GetMaxActiveChannels(void);

void Servo_GetDiag(uint16_t *link_timeouts, uint16_t *watchdog_trips, uint16_t *estops);
uint8_t Servo_GetResetCause(void);
void Servo_GetFault(uint8_t *valid, uint32_t *pc, uint32_t *cfsr, uint32_t *bfar);
void Servo_GetPerf(uint16_t *stack_used, uint16_t *cpu_load_permille, uint32_t *uptime_s);

uint8_t Servo_SetTargetAngle(uint8_t servo_index, uint8_t angle_deg);
uint8_t Servo_GetTargetAngle(uint8_t servo_index);
uint8_t Servo_GetCurrentAngle(uint8_t servo_index);
uint8_t Servo_SetSpeed(uint8_t servo_index, uint16_t step_period_ms);
uint16_t Servo_GetSpeed(uint8_t servo_index);

void Servo_Stop(void);
void Servo_EmergencyStop(void);
void Servo_ClearEmergencyStop(void);

uint8_t Servo_SetCalibration(uint8_t servo_index,
                             uint8_t min_deg,
                             uint8_t max_deg,
                             uint8_t center_deg);
uint8_t Servo_GetCalibration(uint8_t servo_index,
                             uint8_t *min_deg,
                             uint8_t *max_deg,
                             uint8_t *center_deg);
void Servo_ResetCalibration(uint8_t servo_index);
uint8_t Servo_SaveCalibration(void);

uint8_t Servo_AppendTrajectoryPoint(uint16_t duration_ms,
                                    const uint8_t logical_angles[SERVO_CHANNEL_COUNT]);
uint8_t Servo_StartTrajectory(void);
uint8_t Servo_StartTrajectoryLoops(uint8_t loops);

uint8_t Servo_SetScene(uint8_t slot,
                       const uint8_t angles[SERVO_CHANNEL_COUNT],
                       int32_t stepper_mdeg);
uint8_t Servo_GetScene(uint8_t slot,
                       uint8_t angles[SERVO_CHANNEL_COUNT],
                       int32_t *stepper_mdeg);
uint8_t Servo_ClearTrajectory(void);
uint8_t Servo_IsTrajectoryRunning(void);
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H__ */
