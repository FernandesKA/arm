/**
  ******************************************************************************
  * @file    stepper.h
  * @brief   4-phase unipolar stepper driver (ULN2003AN, e.g. 28BYJ-48).
  ******************************************************************************
  */

#ifndef __STEPPER_H
#define __STEPPER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ULN2003AN IN1..IN4 -> PA0..PA3 (see wiring notes in stepper.c). */
#define STEPPER_GPIO_PORT              GPIOA
#define STEPPER_PIN_IN1                GPIO_PIN_0
#define STEPPER_PIN_IN2                GPIO_PIN_1
#define STEPPER_PIN_IN3                GPIO_PIN_2
#define STEPPER_PIN_IN4                GPIO_PIN_3
#define STEPPER_PINS_MASK              (STEPPER_PIN_IN1 | STEPPER_PIN_IN2 | \
                                        STEPPER_PIN_IN3 | STEPPER_PIN_IN4)

/* Half-step mode: 8 phases per electrical cycle.
 * 28BYJ-48: 4096 half-steps per revolution of the output shaft
 * (32 full steps * 64:1 gearbox * 2 half-steps). */
#define STEPPER_HALF_STEPS_PER_REV     4096

#define STEPPER_DEFAULT_STEP_PERIOD_MS 3U
#define STEPPER_MIN_STEP_PERIOD_MS     1U
#define STEPPER_MAX_STEP_PERIOD_MS     1000U
/* Time to accelerate from standstill to max speed (and to brake back to 0). */
#define STEPPER_ACCEL_TIME_MS          120U

/* Software travel limits and maximum representable angle (milli-degrees).
 * Default limits are +/-1000 revolutions; 1 degree = 1000 mdeg = 360000/4096
 * half-steps for 28BYJ-48. */
#define STEPPER_MAX_LIMIT_MDEG         360000000
#define STEPPER_DEFAULT_MIN_MDEG       (-STEPPER_MAX_LIMIT_MDEG)
#define STEPPER_DEFAULT_MAX_MDEG       STEPPER_MAX_LIMIT_MDEG

/* Startup self-test: move this many half-steps away and back to zero. */
#define STEPPER_SELF_TEST_HALF_STEPS   256

void Stepper_Init(void);
void Stepper_Tick1ms(void);

uint8_t Stepper_MoveTo(int32_t target_steps);
uint8_t Stepper_MoveToMilliDeg(int32_t target_mdeg);
uint8_t Stepper_SetSpeed(uint16_t step_period_ms);
uint16_t Stepper_GetSpeed(void);
void Stepper_Stop(void);
uint8_t Stepper_SetEnabled(uint8_t enable);
uint8_t Stepper_SetZero(void);
void Stepper_GetStatus(uint8_t *busy,
                       uint8_t *enabled,
                       int32_t *pos_steps,
                       int32_t *target_steps);
void Stepper_GetAngleMilliDeg(int32_t *pos_mdeg, int32_t *target_mdeg);
uint16_t Stepper_GetStepsPerRev(void);
uint8_t Stepper_IsBusy(void);

uint8_t Stepper_SetStepsPerRev(uint16_t steps_per_rev);
uint8_t Stepper_SetLimits(int32_t min_mdeg, int32_t max_mdeg);
void Stepper_GetLimits(int32_t *min_mdeg, int32_t *max_mdeg);
uint8_t Stepper_SetRestorePosition(uint8_t enable);
uint8_t Stepper_GetRestorePosition(void);
void Stepper_RestorePosition(int32_t pos_steps);
int32_t Stepper_GetPositionSteps(void);

/* Hooks from the global safety state machine. */
void Stepper_EmergencyStop(void);
void Stepper_ClearEmergencyStop(void);
void Stepper_LinkTimeoutStop(void);

#ifdef __cplusplus
}
#endif

#endif /* __STEPPER_H */
