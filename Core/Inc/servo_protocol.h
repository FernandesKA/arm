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
 *   0x15 SET_WATCHDOG     payload [cmd_lo, cmd_hi, wd_lo, wd_hi]    -> 0x95 [status]
 *   0x16 GET_WATCHDOG     payload []                                -> 0x96 [status,
 *                                                                           cmd_lo, cmd_hi,
 *                                                                           wd_lo, wd_hi]
 *   0x17 SET_LOAD_LIMIT   payload [max_active_channels 1..4]        -> 0x97 [status]
 *   0x18 GET_LOAD_LIMIT   payload []                                -> 0x98 [status,
 *                                                                           max_active_channels]
 *   0x19 STEPPER_TARGET   payload [pos int32 LE, half-steps]        -> 0x99 [status]
 *   0x1A STEPPER_GET_STATUS payload []                              -> 0x9A [status,
 *                                                                           busy, enabled,
 *                                                                           pos int32 LE,
 *                                                                           target int32 LE,
 *                                                                           period_ms u16 LE]
 *   0x1B STEPPER_SET_SPEED payload [period_ms u16 LE]               -> 0x9B [status]
 *   0x1C STEPPER_STOP     payload []                                -> 0x9C [status]
 *   0x1D STEPPER_ENABLE   payload [enable 0/1]                      -> 0x9D [status]
 *   0x1E STEPPER_SET_ZERO payload []                                -> 0x9E [status]
 *   0x1F STEPPER_TARGET_DEG payload [angle int32 LE, milli-deg]     -> 0x9F [status]
 *   0x20 STEPPER_GET_ANGLE  payload []                              -> 0xA0 [status,
 *                                                                           pos int32 LE, mdeg,
 *                                                                           target int32 LE, mdeg,
 *                                                                           steps_per_rev u16 LE]
 *   0x21 GET_DIAG         payload []                                -> 0xA1 [status,
 *                                                                           reset_cause,
 *                                                                           crc_errors u16,
 *                                                                           rx_overflow u16,
 *                                                                           tx_dropped u16,
 *                                                                           link_timeouts u16,
 *                                                                           watchdog_trips u16,
 *                                                                           estop_count u16]
 *
 *   0x22 STEPPER_SET_LIMITS payload [min_mdeg i32, max_mdeg i32]    -> 0xA2 [status]
 *   0x23 STEPPER_SET_STEPS_PER_REV payload [steps_per_rev u16]      -> 0xA3 [status]
 *   0x24 STEPPER_SET_RESTORE payload [enable 0/1]                   -> 0xA4 [status]
 *   0x25 STEPPER_GET_CONFIG payload []                             -> 0xA5 [status,
 *                                                                           steps_per_rev u16,
 *                                                                           min_mdeg i32,
 *                                                                           max_mdeg i32,
 *                                                                           restore 0/1]
 *   0x26 GET_EVENT_COUNT  payload []                                -> 0xA6 [status, count u16]
 *   0x27 GET_EVENT        payload [index u16 LE]                    -> 0xA7 [status,
 *                                                                           index u16 LE,
 *                                                                           tick u32 LE,
 *                                                                           type, arg0, arg1]
 *   0x28 CLEAR_EVENTS     payload []                                -> 0xA8 [status]
 *
 * Event types: 0x01 boot (arg0=reset cause), 0x02 self-test done,
 * 0x03 link timeout, 0x04 watchdog trip, 0x05 e-stop, 0x06 clear e-stop,
 * 0x07 calibration saved, 0x08 config saved, 0x09 stepper zero, 0x0A stop.
 * GET_STATUS flag 0x80 means the UART TX ring overflowed (dropped bytes).
 *
 *    0x29 OTA_ENTER        payload []                                -> 0xA9 [status]
 *    0x2A SCENE_SET        payload [slot 0..3, ch1..4, step_mdeg i32] -> 0xAA [status]
 *    0x2B SCENE_GET        payload [slot]                            -> 0xAB [status, slot,
 *                                                                           ch1..4,
 *                                                                           step_mdeg i32]
 *    0x2C SCENE_APPLY      payload [slot]                            -> 0xAC [status]
 *    0x2D GET_FAULT        payload []                                -> 0xAD [status, valid,
 *                                                                           pc u32, cfsr u32, bfar u32]
 *    0x2E GET_PERF         payload []                                -> 0xAE [status,
 *                                                                           stack_used u16,
 *                                                                           cpu_load_permille u16,
 *                                                                           uptime_s u32]
 * OTA_ENTER sets the RTC backup-register magic and resets into the bootloader
 * (bootloader lives at 0x08000000, application at 0x08008000).
 * TRAJ_START accepts empty payload (1 loop) or [loops 1..255].
 * SCENE_* store/apply 4 named scenes (servo logical angles + stepper target);
 * scenes are persisted by SAVE_CONFIG.
 *
 * GET_DIAG reset_cause bits: 0x01 IWDG, 0x02 WWDG, 0x04 software,
 * 0x08 power-on, 0x10 pin reset, 0x20 brown-out. Counters saturate at 65535.
 *
 * Stepper limits are in milli-degrees (inclusive, within +/-360000000 mdeg).
 * Targets outside the limits are rejected with INVALID_ANGLE. Restore
 * position: if enabled and SAVE_CONFIG is issued, the current half-step
 * position is stored and restored at power-up (valid only if the shaft is not
 * moved while unpowered).
 *
 * Stepper angle commands use milli-degrees on the wire (90 deg = 90000) and
 * convert to half-steps with STEPPER_HALF_STEPS_PER_REV. STEPPER_SET_ZERO
 * defines the current mechanical position as 0 deg (calibration of zero);
 * because the motor has no absolute encoder the reference is set at power-up
 * and must be calibrated again after a reboot if absolute angle is needed.
 *
 * Stepper (ULN2003AN + 4-phase 5-wire motor, e.g. 28BYJ-48):
 *   PA0..PA3 = IN1..IN4. Position is in half-steps relative to the zero
 *   point at power-up (or STEPPER_SET_ZERO); 4096 half-steps = one output
 *   shaft revolution for 28BYJ-48. STEPPER_STOP/ENABLE(0) releases coils;
 *   at the target the coils stay energized to hold position until released.
 *   The stepper is stopped and released on command timeout and e-stop.
 *
 * SET_SPEED period_ms is milliseconds per 1 degree; motion uses a
 * jerk-limited S-curve profile (SERVO_ACCEL_TIME_MS / SERVO_JERK_TIME_MS).
 *
 * SET_WATCHDOG: command_timeout_ms = time without valid frames before motion
 * is smoothly stopped (0 disables); watchdog_timeout_ms = time before hard
 * e-stop / PWM disable (0 disables). Non-zero values must be >= 100 ms.
 *
 * SET_LOAD_LIMIT: limits how many channels may move simultaneously (current
 * and power-rail load limiting); 1..4.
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
 *   0x40 communication watchdog tripped (hard e-stop)
 */

#define PROTO_SYNC0             0xAAU
#define PROTO_SYNC1             0x55U
#define PROTO_MAX_PAYLOAD       16U
#define PROTO_RESPONSE_FLAG     0x80U
#define PROTOCOL_VERSION        2U
#define FW_VERSION_MAJOR        0U
#define FW_VERSION_MINOR        11U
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
#define PROTO_CMD_SET_WATCHDOG      0x15U
#define PROTO_CMD_GET_WATCHDOG      0x16U
#define PROTO_CMD_SET_LOAD_LIMIT    0x17U
#define PROTO_CMD_GET_LOAD_LIMIT    0x18U
#define PROTO_CMD_STEPPER_TARGET    0x19U
#define PROTO_CMD_STEPPER_GET_STATUS 0x1AU
#define PROTO_CMD_STEPPER_SET_SPEED 0x1BU
#define PROTO_CMD_STEPPER_STOP      0x1CU
#define PROTO_CMD_STEPPER_ENABLE    0x1DU
#define PROTO_CMD_STEPPER_SET_ZERO  0x1EU
#define PROTO_CMD_STEPPER_TARGET_DEG 0x1FU
#define PROTO_CMD_STEPPER_GET_ANGLE 0x20U
#define PROTO_CMD_GET_DIAG          0x21U
#define PROTO_CMD_STEPPER_SET_LIMITS 0x22U
#define PROTO_CMD_STEPPER_SET_STEPS_PER_REV 0x23U
#define PROTO_CMD_STEPPER_SET_RESTORE 0x24U
#define PROTO_CMD_STEPPER_GET_CONFIG 0x25U
#define PROTO_CMD_GET_EVENT_COUNT   0x26U
#define PROTO_CMD_GET_EVENT         0x27U
#define PROTO_CMD_CLEAR_EVENTS      0x28U
#define PROTO_CMD_OTA_ENTER         0x29U
#define PROTO_CMD_SCENE_SET         0x2AU
#define PROTO_CMD_SCENE_GET         0x2BU
#define PROTO_CMD_SCENE_APPLY       0x2CU
#define PROTO_CMD_GET_FAULT         0x2DU
#define PROTO_CMD_GET_PERF          0x2EU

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
uint8_t Protocol_ConsumeResetRequest(void);

#ifdef __cplusplus
}
#endif

#endif /* __SERVO_PROTOCOL_H */
