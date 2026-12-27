/**
  ******************************************************************************
  * @file    servo_logic.h
  * @brief   Pure (HAL-independent) helper logic shared by firmware and host tests.
  ******************************************************************************
  */

#ifndef __SERVO_LOGIC_H
#define __SERVO_LOGIC_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF). */
uint16_t Servo_LogicCrc16Update(uint16_t crc, uint8_t byte);
uint16_t Servo_LogicCrc16(const uint8_t *data, uint16_t length);

/* Map logical angle 0..180 to calibrated raw angle and back. */
uint8_t Servo_LogicLogicalToRaw(uint8_t logical_deg,
                                uint8_t min_deg,
                                uint8_t center_deg,
                                uint8_t max_deg);
uint8_t Servo_LogicRawToLogical(uint8_t raw_deg,
                                uint8_t min_deg,
                                uint8_t center_deg,
                                uint8_t max_deg);

/* Convert between stepper half-steps and milli-degrees. */
int32_t Servo_LogicMilliDegToSteps(int32_t milli_deg, uint16_t steps_per_rev);
int32_t Servo_LogicStepsToMilliDeg(int32_t steps, uint16_t steps_per_rev);

/* Quintic S-curve reference profile (C2 continuous, jerk-limited). */
typedef struct
{
  float c[6];
  float T;
  float t;
  uint8_t active;
} ServoProfile;

void Servo_LogicProfilePlan(ServoProfile *profile,
                            float p0,
                            float v0,
                            float a0,
                            float target,
                            float vmax,
                            float amax,
                            float jmax);
uint8_t Servo_LogicProfileStep(ServoProfile *profile,
                               float dt,
                               float *pos,
                               float *vel,
                               float *acc);

/* Trapezoidal stepper velocity profile (1 ms tick, returns step -1/0/+1). */
typedef struct
{
  float vel_steps_ms;
  float accum;
} StepperProfile;

int8_t Servo_LogicStepperStep(StepperProfile *profile,
                              int32_t remaining_steps,
                              float vmax_steps_ms,
                              float accel_steps_ms2);

#ifdef __cplusplus
}
#endif

#endif /* __SERVO_LOGIC_H */
