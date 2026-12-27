/**
  ******************************************************************************
  * @file    servo_protocol.c
  * @brief   Binary UART protocol parser, sequence/retransmit handling and
  *          command dispatcher.
  ******************************************************************************
  */

#include "servo_protocol.h"
#include "tim.h"
#include "usart.h"
#include "stepper.h"
#include "servo_logic.h"
#include "event_log.h"

#define RESPONSE_CACHE_SIZE 8U
#define PROTO_FRAME_MAX_SIZE (7U + PROTO_MAX_PAYLOAD)

typedef enum
{
  PARSER_SYNC0 = 0,
  PARSER_SYNC1,
  PARSER_CMD,
  PARSER_LEN,
  PARSER_SEQ,
  PARSER_PAYLOAD,
  PARSER_CRC_LOW,
  PARSER_CRC_HIGH
} ParserState;

typedef struct
{
  uint8_t valid;
  uint8_t seq;
  uint8_t request_cmd;
  uint8_t length;
  uint8_t frame[PROTO_FRAME_MAX_SIZE];
} ResponseCacheEntry;

static ParserState parser_state = PARSER_SYNC0;
static uint8_t frame_cmd = 0U;
static uint8_t frame_len = 0U;
static uint8_t frame_seq = 0U;
static uint8_t frame_index = 0U;
static uint8_t frame_payload[PROTO_MAX_PAYLOAD];
static uint16_t frame_crc_rx = 0U;

static ResponseCacheEntry response_cache[RESPONSE_CACHE_SIZE];
static uint8_t response_cache_next = 0U;

static uint16_t telemetry_interval_ms = 0U;
static uint32_t telemetry_last_tick = 0U;
static uint8_t telemetry_seq = 0U;
static uint16_t crc_error_count = 0U;
static uint8_t ota_reset_requested = 0U;

static int32_t Protocol_ReadInt32LE(const uint8_t *data)
{
  uint32_t value = (uint32_t)data[0] |
                   ((uint32_t)data[1] << 8) |
                   ((uint32_t)data[2] << 16) |
                   ((uint32_t)data[3] << 24);
  return (int32_t)value;
}

static void Protocol_WriteInt32LE(uint8_t *data, int32_t value)
{
  uint32_t v = (uint32_t)value;
  data[0] = (uint8_t)(v & 0xFFU);
  data[1] = (uint8_t)((v >> 8) & 0xFFU);
  data[2] = (uint8_t)((v >> 16) & 0xFFU);
  data[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void Protocol_SendFrame(uint8_t cmd,
                               const uint8_t *payload,
                               uint8_t length,
                               uint8_t seq,
                               uint8_t cache_response)
{
  uint8_t frame[PROTO_FRAME_MAX_SIZE];
  uint16_t crc;
  uint8_t total_len;

  if (length > PROTO_MAX_PAYLOAD)
  {
    return;
  }

  frame[0] = PROTO_SYNC0;
  frame[1] = PROTO_SYNC1;
  frame[2] = cmd;
  frame[3] = length;
  frame[4] = seq;

  for (uint8_t i = 0U; i < length; i++)
  {
    frame[5U + i] = payload[i];
  }

  crc = Servo_LogicCrc16(&frame[2], (uint16_t)length + 3U);
  frame[5U + length] = (uint8_t)(crc & 0xFFU);
  frame[6U + length] = (uint8_t)((crc >> 8) & 0xFFU);
  total_len = (uint8_t)(length + 7U);

  if (cache_response != 0U)
  {
    ResponseCacheEntry *entry = &response_cache[response_cache_next];
    entry->valid = 1U;
    entry->seq = seq;
    entry->request_cmd = (uint8_t)(cmd & 0x7FU);
    entry->length = total_len;
    for (uint8_t i = 0U; i < total_len; i++)
    {
      entry->frame[i] = frame[i];
    }
    response_cache_next = (uint8_t)((response_cache_next + 1U) % RESPONSE_CACHE_SIZE);
  }

  Uart_Write(frame, total_len);
}

static void Protocol_SendStatus(uint8_t request_cmd, uint8_t status, uint8_t seq)
{
  uint8_t response_cmd = (uint8_t)(PROTO_RESPONSE_FLAG | (request_cmd & 0x7FU));
  Protocol_SendFrame(response_cmd, &status, 1U, seq, 1U);
}

static uint8_t Protocol_CheckMotionAllowed(uint8_t request_cmd, uint8_t seq)
{
  if (Servo_IsSelfTestRunning() != 0U)
  {
    Protocol_SendStatus(request_cmd, PROTO_STATUS_BUSY, seq);
    return 0U;
  }
  if (Servo_IsEmergencyStopped() != 0U)
  {
    Protocol_SendStatus(request_cmd, PROTO_STATUS_EMERGENCY_STOP, seq);
    return 0U;
  }
  if (Servo_IsTrajectoryRunning() != 0U)
  {
    Protocol_SendStatus(request_cmd, PROTO_STATUS_BUSY, seq);
    return 0U;
  }
  return 1U;
}

static void Protocol_BuildStatusPayload(uint8_t response[10])
{
  response[0] = PROTO_STATUS_OK;
  response[1] = Servo_GetStatusFlags();
  if (Uart_HasTxOverflow() != 0U)
  {
    response[1] |= 0x80U;
  }
  for (uint8_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    response[2U + i] = Servo_GetCurrentAngle(i);
  }
  for (uint8_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
  {
    response[6U + i] = Servo_GetTargetAngle(i);
  }
}

static void Protocol_HandleFrame(uint8_t cmd,
                                 const uint8_t *payload,
                                 uint8_t length,
                                 uint8_t seq)
{
  switch (cmd)
  {
    case PROTO_CMD_SET_TARGET:
    {
      uint8_t channel;
      uint8_t angle;

      if (length != 2U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }

      channel = payload[0];
      angle = payload[1];

      if ((channel < 1U) || (channel > SERVO_CHANNEL_COUNT))
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_CHANNEL, seq);
        return;
      }
      if (angle > SERVO_MAX_ANGLE_DEG)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_ANGLE, seq);
        return;
      }
      if (Protocol_CheckMotionAllowed(cmd, seq) == 0U)
      {
        return;
      }
      if (Servo_SetTargetAngle((uint8_t)(channel - 1U), angle) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_ANGLE, seq);
        return;
      }

      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_GET_TARGET:
    {
      uint8_t channel;
      uint8_t response[3];

      if (length != 1U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }

      channel = payload[0];
      if ((channel < 1U) || (channel > SERVO_CHANNEL_COUNT))
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_CHANNEL, seq);
        return;
      }

      response[0] = PROTO_STATUS_OK;
      response[1] = channel;
      response[2] = Servo_GetTargetAngle((uint8_t)(channel - 1U));
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | cmd), response, 3U, seq, 1U);
      return;
    }

    case PROTO_CMD_PING:
    {
      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }

      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_GET_STATUS:
    {
      uint8_t response[10];

      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }

      Protocol_BuildStatusPayload(response);
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | cmd), response, 10U, seq, 1U);
      return;
    }

    case PROTO_CMD_STOP:
    {
      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }

      Servo_Stop();
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_EMERGENCY_STOP:
    {
      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }

      Servo_EmergencyStop();
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_CLEAR_ESTOP:
    {
      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }

      Servo_ClearEmergencyStop();
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_SET_SPEED:
    {
      uint8_t channel;
      uint16_t period_ms;

      if (length != 3U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }

      channel = payload[0];
      period_ms = (uint16_t)payload[1] | (uint16_t)((uint16_t)payload[2] << 8);

      if ((channel < 1U) || (channel > SERVO_CHANNEL_COUNT))
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_CHANNEL, seq);
        return;
      }
      if (Protocol_CheckMotionAllowed(cmd, seq) == 0U)
      {
        return;
      }
      if (Servo_SetSpeed((uint8_t)(channel - 1U), period_ms) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_SPEED, seq);
        return;
      }

      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_GET_SPEED:
    {
      uint8_t channel;
      uint8_t response[4];
      uint16_t period_ms;

      if (length != 1U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }

      channel = payload[0];
      if ((channel < 1U) || (channel > SERVO_CHANNEL_COUNT))
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_CHANNEL, seq);
        return;
      }

      period_ms = Servo_GetSpeed((uint8_t)(channel - 1U));
      response[0] = PROTO_STATUS_OK;
      response[1] = channel;
      response[2] = (uint8_t)(period_ms & 0xFFU);
      response[3] = (uint8_t)((period_ms >> 8) & 0xFFU);
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | cmd), response, 4U, seq, 1U);
      return;
    }

    case PROTO_CMD_SET_CALIBRATION:
    {
      uint8_t channel;
      uint8_t min_deg;
      uint8_t max_deg;
      uint8_t center_deg;

      if (length != 4U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }

      channel = payload[0];
      min_deg = payload[1];
      max_deg = payload[2];
      center_deg = payload[3];

      if ((channel < 1U) || (channel > SERVO_CHANNEL_COUNT))
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_CHANNEL, seq);
        return;
      }
      if (Protocol_CheckMotionAllowed(cmd, seq) == 0U)
      {
        return;
      }
      if ((max_deg > SERVO_MAX_ANGLE_DEG) ||
          (min_deg > center_deg) ||
          (center_deg > max_deg))
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_CALIBRATION, seq);
        return;
      }
      if (Servo_SetCalibration((uint8_t)(channel - 1U),
                               min_deg, max_deg, center_deg) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_CALIBRATION, seq);
        return;
      }
      if (Servo_SaveCalibration() == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_FLASH_ERROR, seq);
        return;
      }
      EventLog_Add(EVENT_CALIBRATION_SAVED, (uint8_t)(channel - 1U), 0U, HAL_GetTick());

      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_GET_CALIBRATION:
    {
      uint8_t channel;
      uint8_t min_deg;
      uint8_t max_deg;
      uint8_t center_deg;
      uint8_t response[5];

      if (length != 1U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }

      channel = payload[0];
      if ((channel < 1U) || (channel > SERVO_CHANNEL_COUNT))
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_CHANNEL, seq);
        return;
      }
      if (Servo_GetCalibration((uint8_t)(channel - 1U),
                               &min_deg, &max_deg, &center_deg) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_CALIBRATION, seq);
        return;
      }

      response[0] = PROTO_STATUS_OK;
      response[1] = channel;
      response[2] = min_deg;
      response[3] = max_deg;
      response[4] = center_deg;
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | cmd), response, 5U, seq, 1U);
      return;
    }

    case PROTO_CMD_SET_CAL_MODE:
    {
      uint8_t enable;

      if (length != 1U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }

      enable = payload[0];
      if (enable > 1U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_VALUE, seq);
        return;
      }
      if (Protocol_CheckMotionAllowed(cmd, seq) == 0U)
      {
        return;
      }

      Servo_SetCalibrationMode(enable);
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_GET_VERSION:
    {
      uint8_t response[6];

      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }

      response[0] = PROTO_STATUS_OK;
      response[1] = PROTOCOL_VERSION;
      response[2] = FW_VERSION_MAJOR;
      response[3] = FW_VERSION_MINOR;
      response[4] = FW_VERSION_PATCH;
      response[5] = (uint8_t)SERVO_CHANNEL_COUNT;
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | cmd), response, 6U, seq, 1U);
      return;
    }

    case PROTO_CMD_MOVE_ALL:
    {
      if (length != SERVO_CHANNEL_COUNT)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      for (uint8_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
      {
        if (payload[i] > SERVO_MAX_ANGLE_DEG)
        {
          Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_ANGLE, seq);
          return;
        }
      }
      if (Protocol_CheckMotionAllowed(cmd, seq) == 0U)
      {
        return;
      }
      for (uint8_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
      {
        if (Servo_SetTargetAngle(i, payload[i]) == 0U)
        {
          Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_ANGLE, seq);
          return;
        }
      }
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_RESET_CALIBRATION:
    {
      uint8_t channel;

      if (length != 1U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      channel = payload[0];
      if (channel > SERVO_CHANNEL_COUNT)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_CHANNEL, seq);
        return;
      }
      if (Protocol_CheckMotionAllowed(cmd, seq) == 0U)
      {
        return;
      }

      if (channel == 0U)
      {
        for (uint8_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
        {
          Servo_ResetCalibration(i);
        }
      }
      else
      {
        Servo_ResetCalibration((uint8_t)(channel - 1U));
      }
      if (Servo_SaveCalibration() == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_FLASH_ERROR, seq);
        return;
      }
      EventLog_Add(EVENT_CALIBRATION_SAVED, channel, 1U, HAL_GetTick());
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_TRAJ_POINT:
    {
      uint16_t duration_ms;
      uint8_t angles[SERVO_CHANNEL_COUNT];

      if (length != (2U + SERVO_CHANNEL_COUNT))
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      duration_ms = (uint16_t)payload[0] | (uint16_t)((uint16_t)payload[1] << 8);
      for (uint8_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
      {
        angles[i] = payload[2U + i];
        if (angles[i] > SERVO_MAX_ANGLE_DEG)
        {
          Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_ANGLE, seq);
          return;
        }
      }
      if (Protocol_CheckMotionAllowed(cmd, seq) == 0U)
      {
        return;
      }
      if (Servo_IsTrajectoryRunning() != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_BUSY, seq);
        return;
      }
      if (Servo_AppendTrajectoryPoint(duration_ms, angles) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_TRAJECTORY_FULL, seq);
        return;
      }
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_TRAJ_START:
    {
      uint8_t loops = 1U;

      if ((length != 0U) && (length != 1U))
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      if (length == 1U)
      {
        loops = payload[0];
        if (loops == 0U)
        {
          Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_VALUE, seq);
          return;
        }
      }
      if (Protocol_CheckMotionAllowed(cmd, seq) == 0U)
      {
        return;
      }
      if (Servo_IsTrajectoryRunning() != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_BUSY, seq);
        return;
      }
      if (Servo_StartTrajectoryLoops(loops) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_TRAJECTORY_EMPTY, seq);
        return;
      }
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_TRAJ_CLEAR:
    {
      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      (void)Servo_ClearTrajectory();
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_SET_TELEMETRY:
    {
      uint16_t interval_ms;

      if (length != 2U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      interval_ms = (uint16_t)payload[0] | (uint16_t)((uint16_t)payload[1] << 8);
      telemetry_interval_ms = interval_ms;
      telemetry_last_tick = HAL_GetTick();
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_SAVE_CONFIG:
    {
      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      if (Protocol_CheckMotionAllowed(cmd, seq) == 0U)
      {
        return;
      }
      if (Servo_SaveCalibration() == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_FLASH_ERROR, seq);
        return;
      }
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_SET_WATCHDOG:
    {
      uint16_t command_timeout;
      uint16_t watchdog_timeout;

      if (length != 4U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      command_timeout = (uint16_t)payload[0] |
                        (uint16_t)((uint16_t)payload[1] << 8);
      watchdog_timeout = (uint16_t)payload[2] |
                         (uint16_t)((uint16_t)payload[3] << 8);
      if (Servo_SetTimeouts(command_timeout, watchdog_timeout) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_VALUE, seq);
        return;
      }
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_GET_WATCHDOG:
    {
      uint16_t command_timeout;
      uint16_t watchdog_timeout;
      uint8_t response[5];

      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      Servo_GetTimeouts(&command_timeout, &watchdog_timeout);
      response[0] = PROTO_STATUS_OK;
      response[1] = (uint8_t)(command_timeout & 0xFFU);
      response[2] = (uint8_t)((command_timeout >> 8) & 0xFFU);
      response[3] = (uint8_t)(watchdog_timeout & 0xFFU);
      response[4] = (uint8_t)((watchdog_timeout >> 8) & 0xFFU);
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | cmd), response, 5U, seq, 1U);
      return;
    }

    case PROTO_CMD_SET_LOAD_LIMIT:
    {
      if (length != 1U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      if (Servo_SetMaxActiveChannels(payload[0]) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_VALUE, seq);
        return;
      }
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_GET_LOAD_LIMIT:
    {
      uint8_t response[2];

      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      response[0] = PROTO_STATUS_OK;
      response[1] = Servo_GetMaxActiveChannels();
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | cmd), response, 2U, seq, 1U);
      return;
    }

    case PROTO_CMD_STEPPER_TARGET:
    {
      int32_t target_steps;

      if (length != 4U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      if (Protocol_CheckMotionAllowed(cmd, seq) == 0U)
      {
        return;
      }
      target_steps = Protocol_ReadInt32LE(payload);
      if (Stepper_MoveTo(target_steps) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_ANGLE, seq);
        return;
      }
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_STEPPER_GET_STATUS:
    {
      uint8_t response[13];
      uint8_t busy;
      uint8_t enabled;
      int32_t pos_steps;
      int32_t target_steps;
      uint16_t period_ms;

      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      Stepper_GetStatus(&busy, &enabled, &pos_steps, &target_steps);
      period_ms = Stepper_GetSpeed();
      response[0] = PROTO_STATUS_OK;
      response[1] = busy;
      response[2] = enabled;
      Protocol_WriteInt32LE(&response[3], pos_steps);
      Protocol_WriteInt32LE(&response[7], target_steps);
      response[11] = (uint8_t)(period_ms & 0xFFU);
      response[12] = (uint8_t)((period_ms >> 8) & 0xFFU);
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | cmd), response, 13U, seq, 1U);
      return;
    }

    case PROTO_CMD_STEPPER_SET_SPEED:
    {
      uint16_t period_ms;

      if (length != 2U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      period_ms = (uint16_t)payload[0] | (uint16_t)((uint16_t)payload[1] << 8);
      if (Stepper_SetSpeed(period_ms) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_SPEED, seq);
        return;
      }
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_STEPPER_STOP:
    {
      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      Stepper_Stop();
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_STEPPER_ENABLE:
    {
      uint8_t enable;

      if (length != 1U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      enable = payload[0];
      if (enable > 1U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_VALUE, seq);
        return;
      }
      if ((enable != 0U) && (Servo_IsEmergencyStopped() != 0U))
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_EMERGENCY_STOP, seq);
        return;
      }
      if (Stepper_SetEnabled(enable) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_EMERGENCY_STOP, seq);
        return;
      }
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_STEPPER_SET_ZERO:
    {
      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      if (Stepper_SetZero() == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_BUSY, seq);
        return;
      }
      EventLog_Add(EVENT_STEPPER_ZERO, 0U, 0U, HAL_GetTick());
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_STEPPER_TARGET_DEG:
    {
      int32_t target_mdeg;

      if (length != 4U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      if (Protocol_CheckMotionAllowed(cmd, seq) == 0U)
      {
        return;
      }
      target_mdeg = Protocol_ReadInt32LE(payload);
      if (Stepper_MoveToMilliDeg(target_mdeg) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_ANGLE, seq);
        return;
      }
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_STEPPER_GET_ANGLE:
    {
      uint8_t response[11];
      int32_t pos_mdeg;
      int32_t target_mdeg;
      uint16_t steps_per_rev;

      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      Stepper_GetAngleMilliDeg(&pos_mdeg, &target_mdeg);
      steps_per_rev = Stepper_GetStepsPerRev();
      response[0] = PROTO_STATUS_OK;
      Protocol_WriteInt32LE(&response[1], pos_mdeg);
      Protocol_WriteInt32LE(&response[5], target_mdeg);
      response[9] = (uint8_t)(steps_per_rev & 0xFFU);
      response[10] = (uint8_t)((steps_per_rev >> 8) & 0xFFU);
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | cmd), response, 11U, seq, 1U);
      return;
    }

    case PROTO_CMD_STEPPER_SET_LIMITS:
    {
      int32_t min_mdeg;
      int32_t max_mdeg;

      if (length != 8U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      min_mdeg = Protocol_ReadInt32LE(payload);
      max_mdeg = Protocol_ReadInt32LE(payload + 4U);
      if (Stepper_SetLimits(min_mdeg, max_mdeg) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_VALUE, seq);
        return;
      }
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_STEPPER_SET_STEPS_PER_REV:
    {
      uint16_t steps_per_rev;

      if (length != 2U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      steps_per_rev = (uint16_t)payload[0] | (uint16_t)((uint16_t)payload[1] << 8);
      if (Stepper_SetStepsPerRev(steps_per_rev) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_VALUE, seq);
        return;
      }
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_STEPPER_SET_RESTORE:
    {
      if (length != 1U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      if (Stepper_SetRestorePosition(payload[0]) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_VALUE, seq);
        return;
      }
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_STEPPER_GET_CONFIG:
    {
      uint8_t response[12];
      int32_t min_mdeg;
      int32_t max_mdeg;
      uint16_t steps_per_rev;

      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      steps_per_rev = Stepper_GetStepsPerRev();
      Stepper_GetLimits(&min_mdeg, &max_mdeg);
      response[0] = PROTO_STATUS_OK;
      response[1] = (uint8_t)(steps_per_rev & 0xFFU);
      response[2] = (uint8_t)((steps_per_rev >> 8) & 0xFFU);
      Protocol_WriteInt32LE(&response[3], min_mdeg);
      Protocol_WriteInt32LE(&response[7], max_mdeg);
      response[11] = Stepper_GetRestorePosition();
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | cmd), response, 12U, seq, 1U);
      return;
    }

    case PROTO_CMD_OTA_ENTER:
    {
      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      __HAL_RCC_PWR_CLK_ENABLE();
      HAL_PWR_EnableBkUpAccess();
      RTC->BKP0R = 0x4F544145UL; /* OTA_MAGIC */
      EventLog_Add(EVENT_BOOT, 0x80U, 0U, HAL_GetTick());
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      ota_reset_requested = 1U;
      return;
    }

    case PROTO_CMD_SCENE_SET:
    {
      uint8_t angles[SERVO_CHANNEL_COUNT];
      int32_t stepper_mdeg;

      if (length != 9U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      if (payload[0] >= 4U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_VALUE, seq);
        return;
      }
      for (uint8_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
      {
        angles[i] = payload[1U + i];
        if (angles[i] > SERVO_MAX_ANGLE_DEG)
        {
          Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_ANGLE, seq);
          return;
        }
      }
      stepper_mdeg = Protocol_ReadInt32LE(payload + 5U);
      if (Servo_SetScene(payload[0], angles, stepper_mdeg) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_VALUE, seq);
        return;
      }
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_SCENE_GET:
    {
      uint8_t response[10];
      uint8_t angles[SERVO_CHANNEL_COUNT];
      int32_t stepper_mdeg;

      if (length != 1U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      if ((payload[0] >= 4U) ||
          (Servo_GetScene(payload[0], angles, &stepper_mdeg) == 0U))
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_VALUE, seq);
        return;
      }
      response[0] = PROTO_STATUS_OK;
      response[1] = payload[0];
      for (uint8_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
      {
        response[2U + i] = angles[i];
      }
      Protocol_WriteInt32LE(&response[6], stepper_mdeg);
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | cmd), response, 10U, seq, 1U);
      return;
    }

    case PROTO_CMD_SCENE_APPLY:
    {
      uint8_t angles[SERVO_CHANNEL_COUNT];
      int32_t stepper_mdeg;

      if (length != 1U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      if ((payload[0] >= 4U) ||
          (Servo_GetScene(payload[0], angles, &stepper_mdeg) == 0U))
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_VALUE, seq);
        return;
      }
      if (Protocol_CheckMotionAllowed(cmd, seq) == 0U)
      {
        return;
      }
      for (uint8_t i = 0U; i < SERVO_CHANNEL_COUNT; i++)
      {
        if (Servo_SetTargetAngle(i, angles[i]) == 0U)
        {
          Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_ANGLE, seq);
          return;
        }
      }
      if (Stepper_MoveToMilliDeg(stepper_mdeg) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_ANGLE, seq);
        return;
      }
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_GET_EVENT_COUNT:
    {
      uint8_t response[3];
      uint16_t count;

      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      count = EventLog_Count();
      response[0] = PROTO_STATUS_OK;
      response[1] = (uint8_t)(count & 0xFFU);
      response[2] = (uint8_t)((count >> 8) & 0xFFU);
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | cmd), response, 3U, seq, 1U);
      return;
    }

    case PROTO_CMD_GET_EVENT:
    {
      uint8_t response[12];
      uint16_t index;
      uint32_t tick;
      uint8_t type = 0U;
      uint8_t arg0 = 0U;
      uint8_t arg1 = 0U;

      if (length != 2U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      index = (uint16_t)payload[0] | (uint16_t)((uint16_t)payload[1] << 8);
      if (EventLog_Get(index, &tick, &type, &arg0, &arg1) == 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_VALUE, seq);
        return;
      }
      response[0] = PROTO_STATUS_OK;
      response[1] = (uint8_t)(index & 0xFFU);
      response[2] = (uint8_t)((index >> 8) & 0xFFU);
      Protocol_WriteInt32LE(&response[3], (int32_t)tick);
      response[7] = type;
      response[8] = arg0;
      response[9] = arg1;
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | cmd), response, 10U, seq, 1U);
      return;
    }

    case PROTO_CMD_CLEAR_EVENTS:
    {
      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      EventLog_Clear();
      Protocol_SendStatus(cmd, PROTO_STATUS_OK, seq);
      return;
    }

    case PROTO_CMD_GET_FAULT:
    {
      uint8_t response[14];
      uint8_t valid;
      uint32_t pc;
      uint32_t cfsr;
      uint32_t bfar;

      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      Servo_GetFault(&valid, &pc, &cfsr, &bfar);
      response[0] = PROTO_STATUS_OK;
      response[1] = valid;
      Protocol_WriteInt32LE(&response[2], (int32_t)pc);
      Protocol_WriteInt32LE(&response[6], (int32_t)cfsr);
      Protocol_WriteInt32LE(&response[10], (int32_t)bfar);
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | cmd), response, 14U, seq, 1U);
      return;
    }

    case PROTO_CMD_GET_PERF:
    {
      uint8_t response[9];
      uint16_t stack_used;
      uint16_t cpu_load;
      uint32_t uptime;

      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      Servo_GetPerf(&stack_used, &cpu_load, &uptime);
      response[0] = PROTO_STATUS_OK;
      response[1] = (uint8_t)(stack_used & 0xFFU);
      response[2] = (uint8_t)((stack_used >> 8) & 0xFFU);
      response[3] = (uint8_t)(cpu_load & 0xFFU);
      response[4] = (uint8_t)((cpu_load >> 8) & 0xFFU);
      Protocol_WriteInt32LE(&response[5], (int32_t)uptime);
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | cmd), response, 9U, seq, 1U);
      return;
    }

    case PROTO_CMD_GET_DIAG:
    {
      uint8_t response[14];
      uint16_t rx_overflow;
      uint16_t tx_dropped;
      uint16_t link_timeouts;
      uint16_t watchdog_trips;
      uint16_t estops;

      if (length != 0U)
      {
        Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_LENGTH, seq);
        return;
      }
      Uart_GetCounters(&rx_overflow, &tx_dropped);
      Servo_GetDiag(&link_timeouts, &watchdog_trips, &estops);
      response[0] = PROTO_STATUS_OK;
      response[1] = Servo_GetResetCause();
      response[2] = (uint8_t)(crc_error_count & 0xFFU);
      response[3] = (uint8_t)((crc_error_count >> 8) & 0xFFU);
      response[4] = (uint8_t)(rx_overflow & 0xFFU);
      response[5] = (uint8_t)((rx_overflow >> 8) & 0xFFU);
      response[6] = (uint8_t)(tx_dropped & 0xFFU);
      response[7] = (uint8_t)((tx_dropped >> 8) & 0xFFU);
      response[8] = (uint8_t)(link_timeouts & 0xFFU);
      response[9] = (uint8_t)((link_timeouts >> 8) & 0xFFU);
      response[10] = (uint8_t)(watchdog_trips & 0xFFU);
      response[11] = (uint8_t)((watchdog_trips >> 8) & 0xFFU);
      response[12] = (uint8_t)(estops & 0xFFU);
      response[13] = (uint8_t)((estops >> 8) & 0xFFU);
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | cmd), response, 14U, seq, 1U);
      return;
    }

    default:
    {
      Protocol_SendStatus(cmd, PROTO_STATUS_INVALID_CMD, seq);
      return;
    }
  }
}

static void Protocol_HandleValidFrame(uint8_t cmd,
                                      const uint8_t *payload,
                                      uint8_t length,
                                      uint8_t seq)
{
  Servo_LinkActivity();

  for (uint8_t i = 0U; i < RESPONSE_CACHE_SIZE; i++)
  {
    ResponseCacheEntry *entry = &response_cache[i];
    if ((entry->valid != 0U) && (entry->seq == seq) && (entry->request_cmd == cmd))
    {
      Uart_Write(entry->frame, entry->length);
      return;
    }
  }

  Protocol_HandleFrame(cmd, payload, length, seq);
}

static void Protocol_ParseByte(uint8_t byte)
{
  switch (parser_state)
  {
    case PARSER_SYNC0:
      if (byte == PROTO_SYNC0)
      {
        parser_state = PARSER_SYNC1;
      }
      break;

    case PARSER_SYNC1:
      if (byte == PROTO_SYNC1)
      {
        parser_state = PARSER_CMD;
      }
      else if (byte != PROTO_SYNC0)
      {
        parser_state = PARSER_SYNC0;
      }
      break;

    case PARSER_CMD:
      frame_cmd = byte;
      parser_state = PARSER_LEN;
      break;

    case PARSER_LEN:
      if (byte > PROTO_MAX_PAYLOAD)
      {
        parser_state = (byte == PROTO_SYNC0) ? PARSER_SYNC1 : PARSER_SYNC0;
        break;
      }
      frame_len = byte;
      parser_state = PARSER_SEQ;
      break;

    case PARSER_SEQ:
      frame_seq = byte;
      frame_index = 0U;
      parser_state = (frame_len == 0U) ? PARSER_CRC_LOW : PARSER_PAYLOAD;
      break;

    case PARSER_PAYLOAD:
      frame_payload[frame_index++] = byte;
      if (frame_index >= frame_len)
      {
        parser_state = PARSER_CRC_LOW;
      }
      break;

    case PARSER_CRC_LOW:
      frame_crc_rx = (uint16_t)byte;
      parser_state = PARSER_CRC_HIGH;
      break;

    case PARSER_CRC_HIGH:
    {
      uint16_t crc_calc = 0xFFFFU;

      frame_crc_rx |= (uint16_t)((uint16_t)byte << 8);
      crc_calc = Servo_LogicCrc16Update(crc_calc, frame_cmd);
      crc_calc = Servo_LogicCrc16Update(crc_calc, frame_len);
      crc_calc = Servo_LogicCrc16Update(crc_calc, frame_seq);
      for (uint8_t i = 0U; i < frame_len; i++)
      {
        crc_calc = Servo_LogicCrc16Update(crc_calc, frame_payload[i]);
      }

      if (frame_crc_rx == crc_calc)
      {
        Protocol_HandleValidFrame(frame_cmd, frame_payload, frame_len, frame_seq);
      }
      else if (crc_error_count < 0xFFFFU)
      {
        crc_error_count++;
      }

      parser_state = PARSER_SYNC0;
      break;
    }

    default:
      parser_state = PARSER_SYNC0;
      break;
  }
}

void Protocol_Init(void)
{
  parser_state = PARSER_SYNC0;
  frame_cmd = 0U;
  frame_len = 0U;
  frame_seq = 0U;
  frame_index = 0U;
  frame_crc_rx = 0U;

  for (uint8_t i = 0U; i < RESPONSE_CACHE_SIZE; i++)
  {
    response_cache[i].valid = 0U;
  }
  response_cache_next = 0U;
  telemetry_interval_ms = 0U;
  telemetry_last_tick = 0U;
  telemetry_seq = 0U;
  crc_error_count = 0U;
  ota_reset_requested = 0U;
}

uint8_t Protocol_ConsumeResetRequest(void)
{
  if (ota_reset_requested != 0U)
  {
    ota_reset_requested = 0U;
    return 1U;
  }
  return 0U;
}

void Protocol_Task(void)
{
  uint8_t byte;

  while (Uart_ReadByte(&byte) != 0U)
  {
    Protocol_ParseByte(byte);
  }

  if (telemetry_interval_ms != 0U)
  {
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - telemetry_last_tick) >= (uint32_t)telemetry_interval_ms)
    {
      uint8_t response[10];
      telemetry_last_tick = now;
      Protocol_BuildStatusPayload(response);
      Protocol_SendFrame((uint8_t)(PROTO_RESPONSE_FLAG | PROTO_CMD_GET_STATUS),
                         response, 10U, telemetry_seq, 0U);
      telemetry_seq++;
    }
  }
}
