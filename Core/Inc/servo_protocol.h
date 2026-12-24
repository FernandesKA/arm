/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    servo_protocol.h
  * @brief   Binary UART protocol for servo control (v2 with sequence numbers).
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __SERVO_PROTOCOL_H
#define __SERVO_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/*
 * Frame format (protocol version 2):
 *   [0]  0xAA sync0
 *   [1]  0x55 sync1
 *   [2]  command
 *   [3]  payload length (0..16)
 *   [4]  sequence number (echoed in response; used for retransmission)
 *   [5..5+len-1] payload
 *   [5+len]   CRC16-CCITT-FALSE low byte
 *   [6+len]   CRC16-CCITT-FALSE high byte
 *
 * CRC is calculated over command, length, sequence and payload bytes.
 * Response command = request command | 0x80, response sequence = request sequence.
 * The firmware caches recent responses and resends the cached response for a
 * repeated sequence number instead of executing the command twice.
 *
 * Commands:
 *   0x01 SET_TARGET       payload [ch 1..4, angle 0..180]           -> 0x81 [status]
 *   0x02 GET_TARGET       payload [ch 1..4]                         -> 0x82 [status, ch, target]
 *   0x03 PING             payload []                                -> 0x83 [status]
 *   0x04 GET_STATUS       payload []                                -> 0x84 [status, flags,
 *                                                                           cur[4], target[4]]
 *   0x05 STOP             payload []                                -> 0x85 [status]
 *   0x06 EMERGENCY_STOP   payload []                                -> 0x86 [status]
 *   0x07 CLEAR_ESTOP      payload []                                -> 0x87 [status]
 *   0x08 SET_SPEED        payload [ch, period_lo, period_hi]         -> 0x88 [status]
 *   0x09 GET_SPEED        payload [ch]                              -> 0x89 [status, ch,
 *                                                                           period_lo, period_hi]
 *   0x0A SET_CALIBRATION  payload [ch, min, max, center]            -> 0x8A [status]
 *   0x0B GET_CALIBRATION  payload [ch]                              -> 0x8B [status, ch,
 *                                                                           min, max, center]
 *   0x0C SET_CAL_MODE     payload [enable 0/1]                      -> 0x8C [status]
 *   0x0D GET_VERSION      payload []                                -> 0x8D [status,
 *                                                                           proto_ver,
 *                                                                           major, minor, patch,
 *                                                                           channels]
 *   0x0E MOVE_ALL         payload [ch1, ch2, ch3, ch4]              -> 0x8E [status]
 *   0x0F RESET_CALIB      payload [ch 0..4 (0 = all)]               -> 0x8F [status]
 *   0x10 TRAJ_POINT       payload [dur_lo, dur_hi, ch1..ch4]        -> 0x90 [status]
 *   0x11 TRAJ_START       payload []                                -> 0x91 [status]
 *   0x12 TRAJ_CLEAR       payload []                                -> 0x92 [status]
 *   0x13 SET_TELEMETRY    payload [interval_lo, interval_hi]        -> 0x93 [status]
 *   0x14 SAVE_CONFIG      payload []                                -> 0x94 [status]
 *
 * SET_SPEED period_ms is milliseconds per 1 degree; normal motion uses a
 * trapezoidal speed ramp (SERVO_ACCEL_DEG / SERVO_ACCEL_SLOW_FACTOR).
 *
 * Normal mode: logical 0..180 is scaled onto calibrated [min, center, max]
 * (0 -> min, 90 -> center, 180 -> max).
 * Calibration mode: target angle is raw servo 0..180 and bypasses calibration.
 *
 * Status codes:
 *   0x00 OK
 *   0x01 INVALID_CMD
 *   0x02 INVALID_LENGTH
 *   0x03 INVALID_CHANNEL
 *   0x04 INVALID_ANGLE
 *   0x05 BUSY (self-test or another motion is running)
 *   0x06 EMERGENCY_STOP_ACTIVE
 *   0x07 FLASH_ERROR
 *   0x08 INVALID_CALIBRATION
 *   0x09 INVALID_SPEED
 *   0x0A TRAJECTORY_EMPTY
 *   0x0B TRAJECTORY_FULL
 *   0x0C INVALID_VALUE
 *
 * GET_STATUS flags:
 *   0x01 self-test running
 *   0x02 emergency stop active
 *   0x04 link timeout fault
 *   0x08 PWM disabled
 *   0x10 calibration loaded from defaults (Flash invalid/empty)
 *   0x20 calibration mode active (raw 0..180)
 */

#define PROTO_SYNC0             0xAAU
#define PROTO_SYNC1             0x55U
#define PROTO_MAX_PAYLOAD       16U
#define PROTO_RESPONSE_FLAG     0x80U
#define PROTOCOL_VERSION        2U
#define FW_VERSION_MAJOR        0U
#define FW_VERSION_MINOR        3U
#define FW_VERSION_PATCH        0U

#define PROTO_CMD_SET_TARGET        0x01U
#define PROTO_CMD_GET_TARGET        0x02U
#define PROTO_CMD_PING              0x03U
#define PROTO_CMD_GET_STATUS        0x04U
#define PROTO_CMD_STOP              0x05U
#define PROTO_CMD_EMERGENCY_STOP    0x06U
#define PROTO_CMD_CLEAR_ESTOP       0x07U
#define PROTO_CMD_SET_SPEED         0x08U
#define PROTO_CMD_GET_SPEED         0x09U
#define PROTO_CMD_SET_CALIBRATION   0x0AU
#define PROTO_CMD_GET_CALIBRATION   0x0BU
#define PROTO_CMD_SET_CAL_MODE      0x0CU
#define PROTO_CMD_GET_VERSION       0x0DU
#define PROTO_CMD_MOVE_ALL          0x0EU
#define PROTO_CMD_RESET_CALIBRATION 0x0FU
#define PROTO_CMD_TRAJ_POINT        0x10U
#define PROTO_CMD_TRAJ_START        0x11U
#define PROTO_CMD_TRAJ_CLEAR        0x12U
#define PROTO_CMD_SET_TELEMETRY     0x13U
#define PROTO_CMD_SAVE_CONFIG       0x14U

#define PROTO_STATUS_OK                 0x00U
#define PROTO_STATUS_INVALID_CMD        0x01U
#define PROTO_STATUS_INVALID_LENGTH     0x02U
#define PROTO_STATUS_INVALID_CHANNEL    0x03U
#define PROTO_STATUS_INVALID_ANGLE      0x04U
#define PROTO_STATUS_BUSY               0x05U
#define PROTO_STATUS_EMERGENCY_STOP     0x06U
#define PROTO_STATUS_FLASH_ERROR        0x07U
#define PROTO_STATUS_INVALID_CALIBRATION 0x08U
#define PROTO_STATUS_INVALID_SPEED      0x09U
#define PROTO_STATUS_TRAJECTORY_EMPTY   0x0AU
#define PROTO_STATUS_TRAJECTORY_FULL    0x0BU
#define PROTO_STATUS_INVALID_VALUE      0x0CU

void Protocol_Init(void);
void Protocol_Task(void);

#ifdef __cplusplus
}
#endif

#endif /* __SERVO_PROTOCOL_H */
