/**
  ******************************************************************************
  * @file    servo_logic.c
  * @brief   Pure (HAL-independent) helper logic shared by firmware and host tests.
  ******************************************************************************
  */

#include "servo_logic.h"

#include <math.h>
#include <stddef.h>

uint16_t Servo_LogicCrc16Update(uint16_t crc, uint8_t byte)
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

uint16_t Servo_LogicCrc16(const uint8_t *data, uint16_t length)
{
  uint16_t crc = 0xFFFFU;

  for (uint16_t i = 0U; i < length; i++)
  {
    crc = Servo_LogicCrc16Update(crc, data[i]);
  }
  return crc;
}

uint8_t Servo_LogicLogicalToRaw(uint8_t logical_deg,
                                uint8_t min_deg,
                                uint8_t center_deg,
                                uint8_t max_deg)
{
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

uint8_t Servo_LogicRawToLogical(uint8_t raw_deg,
                                uint8_t min_deg,
                                uint8_t center_deg,
                                uint8_t max_deg)
{
  if (raw_deg <= min_deg)
  {
    return 0U;
  }
  if (raw_deg >= max_deg)
  {
    return 180U;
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
      return 180U;
    }
    return (uint8_t)(90U + ((((uint32_t)(raw_deg - center_deg) * 90U) + (span / 2U)) / span));
  }
}

int32_t Servo_LogicMilliDegToSteps(int32_t milli_deg, uint16_t steps_per_rev)
{
  int64_t numerator = (int64_t)milli_deg * (int64_t)steps_per_rev;
  const int64_t half_den = 180000;

  if (steps_per_rev == 0U)
  {
    return 0;
  }
  if (numerator >= 0)
  {
    return (int32_t)((numerator + half_den) / 360000);
  }
  return (int32_t)((numerator - half_den) / 360000);
}

int32_t Servo_LogicStepsToMilliDeg(int32_t steps, uint16_t steps_per_rev)
{
  int64_t numerator = (int64_t)steps * 360000;
  const int64_t half_den = (int64_t)(steps_per_rev / 2U);

  if (steps_per_rev == 0U)
  {
    return 0;
  }
  if (numerator >= 0)
  {
    return (int32_t)((numerator + half_den) / (int64_t)steps_per_rev);
  }
  return (int32_t)((numerator - half_den) / (int64_t)steps_per_rev);
}

void Servo_LogicProfilePlan(ServoProfile *profile,
                            float p0,
                            float v0,
                            float a0,
                            float target,
                            float vmax,
                            float amax,
                            float jmax)
{
  float delta = target - p0;
  float dist = fabsf(delta);
  float tv = (1.875f * dist) / vmax;
  float ta = sqrtf((5.7735f * dist) / amax);
  float tj = cbrtf((60.0f * dist) / jmax);
  float tv0 = 2.0f * fabsf(v0) / amax;
  float ta0 = 2.0f * fabsf(a0) / jmax;
  float T = 0.02f;
  float T2;
  float T3;

  if (tv > T) { T = tv; }
  if (ta > T) { T = ta; }
  if (tj > T) { T = tj; }
  if (tv0 > T) { T = tv0; }
  if (ta0 > T) { T = ta0; }
  T *= 1.05f;

  T2 = T * T;
  T3 = T2 * T;
  profile->c[0] = p0;
  profile->c[1] = v0;
  profile->c[2] = 0.5f * a0;
  profile->c[3] = (20.0f * delta - 12.0f * v0 * T - 3.0f * a0 * T2) / (2.0f * T3);
  profile->c[4] = (-30.0f * delta + 16.0f * v0 * T + 3.0f * a0 * T2) / (2.0f * T2 * T2);
  profile->c[5] = (12.0f * delta - 6.0f * v0 * T - a0 * T2) / (2.0f * T2 * T3);
  profile->t = 0.0f;
  profile->T = T;
  profile->active = 1U;
}

uint8_t Servo_LogicProfileStep(ServoProfile *profile,
                               float dt,
                               float *pos,
                               float *vel,
                               float *acc)
{
  float *c = profile->c;
  float t = profile->t + dt;
  float p;
  float v;
  float a;

  if (t >= profile->T)
  {
    profile->t = profile->T;
    profile->active = 0U;
    return 0U;
  }

  profile->t = t;
  p = ((((c[5] * t + c[4]) * t + c[3]) * t + c[2]) * t + c[1]) * t + c[0];
  v = ((((5.0f * c[5] * t + 4.0f * c[4]) * t + 3.0f * c[3]) * t +
        2.0f * c[2]) * t) + c[1];
  a = (((20.0f * c[5] * t + 12.0f * c[4]) * t + 6.0f * c[3]) * t) + 2.0f * c[2];
  if (pos != NULL)
  {
    *pos = p;
  }
  if (vel != NULL)
  {
    *vel = v;
  }
  if (acc != NULL)
  {
    *acc = a;
  }
  return 1U;
}

int8_t Servo_LogicStepperStep(StepperProfile *profile,
                              int32_t remaining_steps,
                              float vmax_steps_ms,
                              float accel_steps_ms2)
{
  int32_t dir;
  float v;
  float abs_v;
  int32_t abs_remaining;
  float stop_steps;

  if (remaining_steps == 0)
  {
    profile->vel_steps_ms = 0.0f;
    profile->accum = 0.0f;
    return 0;
  }

  dir = (remaining_steps > 0) ? 1 : -1;
  v = profile->vel_steps_ms;

  if ((v * (float)dir) < -1e-6f)
  {
    v += (float)dir * accel_steps_ms2;
    if ((v * (float)dir) > 0.0f)
    {
      v = 0.0f;
    }
  }
  else
  {
    abs_v = (v >= 0.0f) ? v : -v;
    abs_remaining = (remaining_steps > 0) ? remaining_steps : -remaining_steps;
    stop_steps = (abs_v * abs_v) / (2.0f * accel_steps_ms2);

    if ((abs_v > 0.0f) && ((float)abs_remaining <= (stop_steps + 0.5f)))
    {
      v -= (float)dir * accel_steps_ms2;
      if ((v * (float)dir) < 0.0f)
      {
        v = 0.0f;
      }
    }
    else if (abs_v < vmax_steps_ms)
    {
      v += (float)dir * accel_steps_ms2;
      if (v > vmax_steps_ms)
      {
        v = vmax_steps_ms;
      }
      else if (v < -vmax_steps_ms)
      {
        v = -vmax_steps_ms;
      }
    }
    else
    {
      v = (float)dir * vmax_steps_ms;
    }
  }

  profile->vel_steps_ms = v;
  profile->accum += v;

  if (profile->accum >= 1.0f)
  {
    profile->accum -= 1.0f;
    return 1;
  }
  if (profile->accum <= -1.0f)
  {
    profile->accum += 1.0f;
    return -1;
  }
  return 0;
}
