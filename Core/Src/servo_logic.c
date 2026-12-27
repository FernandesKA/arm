/**
  ******************************************************************************
  * @file    servo_logic.c
  * @brief   Pure (HAL-independent) helper logic shared by firmware and host tests.
  ******************************************************************************
  */

#include "servo_logic.h"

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
