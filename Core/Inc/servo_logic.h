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

#ifdef __cplusplus
}
#endif

#endif /* __SERVO_LOGIC_H */
