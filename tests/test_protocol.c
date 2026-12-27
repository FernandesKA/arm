#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "servo_protocol.h"
#include "servo_logic.h"
#include "tim.h"
#include "usart.h"
#include "stepper.h"
#include "event_log.h"

static int failures = 0;

#define CHECK(cond)                                                          \
  do                                                                         \
  {                                                                          \
    if (!(cond))                                                             \
    {                                                                        \
      fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
      failures++;                                                            \
    }                                                                        \
  } while (0)

uint32_t HAL_GetTick(void)
{
  return 123456U;
}

/* ---------------- UART mock ---------------- */
#define RX_QUEUE_SIZE 4096U
#define TX_BUF_SIZE   8192U

static uint8_t rx_queue[RX_QUEUE_SIZE];
static uint16_t rx_head = 0U;
static uint16_t rx_tail = 0U;
static uint8_t tx_buf[TX_BUF_SIZE];
static uint16_t tx_len = 0U;
static uint8_t mock_tx_overflow = 0U;

void Uart_Write(const uint8_t *data, uint16_t length)
{
  if ((uint32_t)tx_len + length > TX_BUF_SIZE)
  {
    mock_tx_overflow = 1U;
    return;
  }
  memcpy(&tx_buf[tx_len], data, length);
  tx_len = (uint16_t)(tx_len + length);
}

uint8_t Uart_ReadByte(uint8_t *byte)
{
  if (rx_tail == rx_head)
  {
    return 0U;
  }
  *byte = rx_queue[rx_tail];
  rx_tail = (uint16_t)((rx_tail + 1U) % RX_QUEUE_SIZE);
  return 1U;
}

void Uart_GetCounters(uint16_t *rx_overflow, uint16_t *tx_dropped)
{
  if (rx_overflow != NULL) { *rx_overflow = 0U; }
  if (tx_dropped != NULL) { *tx_dropped = mock_tx_overflow ? 1U : 0U; }
}

uint8_t Uart_HasTxOverflow(void)
{
  return mock_tx_overflow;
}

/* ---------------- Servo mock ---------------- */
static uint8_t mock_selftest = 0U;
static uint8_t mock_estop = 0U;
static uint8_t mock_traj = 0U;
static uint8_t mock_status_flags = 0U;
static uint8_t mock_current[4] = {10U, 20U, 30U, 40U};
static uint8_t mock_target[4] = {90U, 90U, 90U, 90U};
static uint16_t mock_speed[4] = {5U, 5U, 5U, 5U};
static uint8_t mock_min[4] = {0U, 0U, 0U, 0U};
static uint8_t mock_max[4] = {180U, 180U, 180U, 180U};
static uint8_t mock_center[4] = {90U, 90U, 90U, 90U};
static uint16_t mock_cmd_timeout = 3000U;
static uint16_t mock_wd_timeout = 10000U;
static uint8_t mock_max_active = 1U;
static uint8_t mock_cal_mode = 0U;
static uint16_t mock_link_timeouts = 2U;
static uint16_t mock_wd_trips = 3U;
static uint16_t mock_estops = 4U;
static uint8_t mock_reset_cause = 0x08U;
static uint8_t mock_link_activity = 0U;
static uint8_t mock_estop_calls = 0U;
static uint8_t mock_stop_calls = 0U;
static uint8_t mock_set_target_calls = 0U;
static uint8_t mock_set_cal_calls = 0U;
static uint8_t mock_save_cal_ok = 1U;
static uint8_t mock_set_speed_calls = 0U;
static uint8_t mock_clear_estop_calls = 0U;
static uint8_t mock_set_cal_mode_calls = 0U;
static uint8_t mock_reset_cal_calls = 0U;
static uint8_t mock_append_traj_calls = 0U;
static uint8_t mock_start_traj_calls = 0U;
static uint8_t mock_clear_traj_calls = 0U;

void Servo_LinkActivity(void) { mock_link_activity++; }
uint8_t Servo_IsSelfTestRunning(void) { return mock_selftest; }
uint8_t Servo_IsEmergencyStopped(void) { return mock_estop; }
uint8_t Servo_IsCalibrationMode(void) { return mock_cal_mode; }
uint8_t Servo_GetStatusFlags(void) { return mock_status_flags; }
void Servo_SetCalibrationMode(uint8_t enable) { mock_cal_mode = enable; mock_set_cal_mode_calls++; }
uint8_t Servo_SetTargetAngle(uint8_t idx, uint8_t angle)
{
  if (idx >= 4U || angle > 180U) { return 0U; }
  mock_target[idx] = angle;
  mock_set_target_calls++;
  return 1U;
}
uint8_t Servo_GetTargetAngle(uint8_t idx) { return (idx < 4U) ? mock_target[idx] : 0U; }
uint8_t Servo_GetCurrentAngle(uint8_t idx) { return (idx < 4U) ? mock_current[idx] : 0U; }
uint8_t Servo_SetSpeed(uint8_t idx, uint16_t period)
{
  if (idx >= 4U || period < 1U || period > 1000U) { return 0U; }
  mock_speed[idx] = period;
  mock_set_speed_calls++;
  return 1U;
}
uint16_t Servo_GetSpeed(uint8_t idx) { return (idx < 4U) ? mock_speed[idx] : 0U; }
void Servo_Stop(void) { mock_stop_calls++; }
void Servo_EmergencyStop(void) { mock_estop = 1U; mock_estop_calls++; }
void Servo_ClearEmergencyStop(void) { mock_estop = 0U; mock_clear_estop_calls++; }
uint8_t Servo_SetCalibration(uint8_t idx, uint8_t min_deg, uint8_t max_deg, uint8_t center_deg)
{
  if (idx >= 4U || min_deg > center_deg || center_deg > max_deg) { return 0U; }
  mock_min[idx] = min_deg; mock_max[idx] = max_deg; mock_center[idx] = center_deg;
  mock_set_cal_calls++;
  return 1U;
}
uint8_t Servo_GetCalibration(uint8_t idx, uint8_t *min_deg, uint8_t *max_deg, uint8_t *center_deg)
{
  if (idx >= 4U) { return 0U; }
  *min_deg = mock_min[idx]; *max_deg = mock_max[idx]; *center_deg = mock_center[idx];
  return 1U;
}
void Servo_ResetCalibration(uint8_t idx)
{
  if (idx < 4U) { mock_min[idx] = 0U; mock_max[idx] = 180U; mock_center[idx] = 90U; }
  mock_reset_cal_calls++;
}
uint8_t Servo_SaveCalibration(void) { return mock_save_cal_ok; }
uint8_t Servo_SetTimeouts(uint16_t cmd, uint16_t wd)
{
  if ((cmd != 0U && cmd < 100U) || (wd != 0U && wd < 100U)) { return 0U; }
  mock_cmd_timeout = cmd; mock_wd_timeout = wd;
  return 1U;
}
void Servo_GetTimeouts(uint16_t *cmd, uint16_t *wd)
{
  if (cmd != NULL) { *cmd = mock_cmd_timeout; }
  if (wd != NULL) { *wd = mock_wd_timeout; }
}
uint8_t Servo_SetMaxActiveChannels(uint8_t channels)
{
  if (channels < 1U || channels > 4U) { return 0U; }
  mock_max_active = channels;
  return 1U;
}
uint8_t Servo_GetMaxActiveChannels(void) { return mock_max_active; }
void Servo_GetDiag(uint16_t *lt, uint16_t *wt, uint16_t *es)
{
  if (lt != NULL) { *lt = mock_link_timeouts; }
  if (wt != NULL) { *wt = mock_wd_trips; }
  if (es != NULL) { *es = mock_estops; }
}
uint8_t Servo_GetResetCause(void) { return mock_reset_cause; }
static uint8_t mock_fault_valid = 0U;
static uint32_t mock_fault_pc = 0U;
static uint32_t mock_fault_cfsr = 0U;
static uint32_t mock_fault_bfar = 0U;
void Servo_GetFault(uint8_t *valid, uint32_t *pc, uint32_t *cfsr, uint32_t *bfar)
{
  if (valid != NULL) { *valid = mock_fault_valid; }
  if (pc != NULL) { *pc = mock_fault_pc; }
  if (cfsr != NULL) { *cfsr = mock_fault_cfsr; }
  if (bfar != NULL) { *bfar = mock_fault_bfar; }
}
void Servo_GetPerf(uint16_t *stack_used, uint16_t *cpu_load, uint32_t *uptime_s)
{
  if (stack_used != NULL) { *stack_used = 512U; }
  if (cpu_load != NULL) { *cpu_load = 25U; }
  if (uptime_s != NULL) { *uptime_s = 1234U; }
}
uint8_t Servo_AppendTrajectoryPoint(uint16_t duration_ms, const uint8_t angles[4])
{
  (void)duration_ms; (void)angles;
  mock_append_traj_calls++;
  return 1U;
}
uint8_t Servo_StartTrajectory(void) { mock_traj = 1U; mock_start_traj_calls++; return 1U; }
uint8_t Servo_StartTrajectoryLoops(uint8_t loops)
{
  if (loops == 0U) { return 0U; }
  mock_traj = 1U; mock_start_traj_calls++; return 1U;
}
static uint8_t mock_scene_servo[4][4];
static int32_t mock_scene_stepper[4];
uint8_t Servo_SetScene(uint8_t slot, const uint8_t angles[4], int32_t stepper_mdeg)
{
  if (slot >= 4U) { return 0U; }
  memcpy(mock_scene_servo[slot], angles, 4U);
  mock_scene_stepper[slot] = stepper_mdeg;
  return 1U;
}
uint8_t Servo_GetScene(uint8_t slot, uint8_t angles[4], int32_t *stepper_mdeg)
{
  if (slot >= 4U) { return 0U; }
  memcpy(angles, mock_scene_servo[slot], 4U);
  *stepper_mdeg = mock_scene_stepper[slot];
  return 1U;
}
uint8_t Servo_ClearTrajectory(void) { mock_traj = 0U; mock_clear_traj_calls++; return 1U; }
uint8_t Servo_IsTrajectoryRunning(void) { return mock_traj; }

/* ---------------- Stepper mock ---------------- */
static int32_t mock_stepper_pos = 0;
static int32_t mock_stepper_target = 0;
static uint16_t mock_stepper_speed = 3U;
static uint16_t mock_stepper_spr = 4096U;
static int32_t mock_stepper_min = -360000000;
static int32_t mock_stepper_max = 360000000;
static uint8_t mock_stepper_busy = 0U;
static uint8_t mock_stepper_enabled = 0U;
static uint8_t mock_stepper_restore = 0U;
static int32_t mock_stepper_min_limit = -360000000;
static int32_t mock_stepper_max_limit = 360000000;

uint8_t Stepper_MoveTo(int32_t target_steps)
{
  if (target_steps < mock_stepper_min_limit || target_steps > mock_stepper_max_limit) { return 0U; }
  mock_stepper_target = target_steps;
  mock_stepper_busy = (target_steps != mock_stepper_pos) ? 1U : 0U;
  mock_stepper_enabled = 1U;
  return 1U;
}
uint8_t Stepper_MoveToMilliDeg(int32_t target_mdeg)
{
  int32_t min_steps = Servo_LogicMilliDegToSteps(mock_stepper_min, mock_stepper_spr);
  int32_t max_steps = Servo_LogicMilliDegToSteps(mock_stepper_max, mock_stepper_spr);
  if (target_mdeg < mock_stepper_min || target_mdeg > mock_stepper_max) { return 0U; }
  return Stepper_MoveTo(Servo_LogicMilliDegToSteps(target_mdeg, mock_stepper_spr)) &&
         (min_steps <= max_steps);
}
uint8_t Stepper_SetSpeed(uint16_t period)
{
  if (period < 1U || period > 1000U) { return 0U; }
  mock_stepper_speed = period;
  return 1U;
}
uint16_t Stepper_GetSpeed(void) { return mock_stepper_speed; }
void Stepper_Stop(void) { mock_stepper_busy = 0U; mock_stepper_enabled = 0U; mock_stepper_target = mock_stepper_pos; }
uint8_t Stepper_SetEnabled(uint8_t enable) { mock_stepper_enabled = enable; return 1U; }
uint8_t Stepper_SetZero(void) { mock_stepper_pos = 0; mock_stepper_target = 0; return 1U; }
void Stepper_GetStatus(uint8_t *busy, uint8_t *enabled, int32_t *pos, int32_t *target)
{
  if (busy != NULL) { *busy = mock_stepper_busy; }
  if (enabled != NULL) { *enabled = mock_stepper_enabled; }
  if (pos != NULL) { *pos = mock_stepper_pos; }
  if (target != NULL) { *target = mock_stepper_target; }
}
void Stepper_GetAngleMilliDeg(int32_t *pos_mdeg, int32_t *target_mdeg)
{
  if (pos_mdeg != NULL) { *pos_mdeg = Servo_LogicStepsToMilliDeg(mock_stepper_pos, mock_stepper_spr); }
  if (target_mdeg != NULL) { *target_mdeg = Servo_LogicStepsToMilliDeg(mock_stepper_target, mock_stepper_spr); }
}
uint16_t Stepper_GetStepsPerRev(void) { return mock_stepper_spr; }
uint8_t Stepper_SetStepsPerRev(uint16_t spr) { if (spr == 0U) { return 0U; } mock_stepper_spr = spr; return 1U; }
uint8_t Stepper_SetLimits(int32_t min_mdeg, int32_t max_mdeg)
{
  if (min_mdeg > max_mdeg || min_mdeg < -360000000 || max_mdeg > 360000000) { return 0U; }
  mock_stepper_min = min_mdeg; mock_stepper_max = max_mdeg;
  mock_stepper_min_limit = Servo_LogicMilliDegToSteps(min_mdeg, mock_stepper_spr);
  mock_stepper_max_limit = Servo_LogicMilliDegToSteps(max_mdeg, mock_stepper_spr);
  return 1U;
}
void Stepper_GetLimits(int32_t *min_mdeg, int32_t *max_mdeg)
{
  if (min_mdeg != NULL) { *min_mdeg = mock_stepper_min; }
  if (max_mdeg != NULL) { *max_mdeg = mock_stepper_max; }
}
uint8_t Stepper_SetRestorePosition(uint8_t enable) { if (enable > 1U) { return 0U; } mock_stepper_restore = enable; return 1U; }
uint8_t Stepper_GetRestorePosition(void) { return mock_stepper_restore; }
uint8_t Stepper_IsBusy(void) { return mock_stepper_busy; }

/* ---------------- EventLog mock ---------------- */
typedef struct
{
  uint32_t tick;
  uint8_t type;
  uint8_t arg0;
  uint8_t arg1;
} MockEvent;
static MockEvent mock_events[8];
static uint16_t mock_event_count = 0U;
void EventLog_Init(void) { mock_event_count = 0U; }
void EventLog_Clear(void) { mock_event_count = 0U; }
void EventLog_Add(uint8_t type, uint8_t arg0, uint8_t arg1, uint32_t tick)
{
  if (mock_event_count < 8U)
  {
    mock_events[mock_event_count].tick = tick;
    mock_events[mock_event_count].type = type;
    mock_events[mock_event_count].arg0 = arg0;
    mock_events[mock_event_count].arg1 = arg1;
    mock_event_count++;
  }
}
uint16_t EventLog_Count(void) { return mock_event_count; }
uint8_t EventLog_Get(uint16_t index, uint32_t *tick, uint8_t *type, uint8_t *arg0, uint8_t *arg1)
{
  if (index >= mock_event_count) { return 0U; }
  if (tick != NULL) { *tick = mock_events[index].tick; }
  if (type != NULL) { *type = mock_events[index].type; }
  if (arg0 != NULL) { *arg0 = mock_events[index].arg0; }
  if (arg1 != NULL) { *arg1 = mock_events[index].arg1; }
  return 1U;
}

/* ---------------- Helpers ---------------- */
static void reset_mocks(void)
{
  rx_head = 0U;
  rx_tail = 0U;
  tx_len = 0U;
  mock_tx_overflow = 0U;
  mock_selftest = 0U;
  mock_estop = 0U;
  mock_traj = 0U;
  mock_status_flags = 0U;
  mock_set_target_calls = 0U;
  mock_set_speed_calls = 0U;
  mock_estop_calls = 0U;
  mock_stop_calls = 0U;
  mock_clear_estop_calls = 0U;
  mock_set_cal_mode_calls = 0U;
  mock_set_cal_calls = 0U;
  mock_reset_cal_calls = 0U;
  mock_save_cal_ok = 1U;
  mock_append_traj_calls = 0U;
  mock_start_traj_calls = 0U;
  mock_clear_traj_calls = 0U;
  mock_stepper_pos = 0;
  mock_stepper_target = 0;
  mock_stepper_speed = 3U;
  mock_stepper_spr = 4096U;
  mock_stepper_min = -360000000;
  mock_stepper_max = 360000000;
  mock_stepper_min_limit = -360000000;
  mock_stepper_max_limit = 360000000;
  mock_stepper_busy = 0U;
  mock_stepper_enabled = 0U;
  mock_stepper_restore = 0U;
  mock_event_count = 0U;
  Protocol_Init();
}

static void feed_frame(uint8_t cmd, const uint8_t *payload, uint8_t len, uint8_t seq)
{
  uint8_t frame[32];
  uint16_t crc;
  uint8_t i = 0U;

  frame[i++] = PROTO_SYNC0;
  frame[i++] = PROTO_SYNC1;
  frame[i++] = cmd;
  frame[i++] = len;
  frame[i++] = seq;
  for (uint8_t k = 0U; k < len; k++)
  {
    frame[i++] = payload[k];
  }
  crc = Servo_LogicCrc16(&frame[2], (uint16_t)(len + 3U));
  frame[i++] = (uint8_t)(crc & 0xFFU);
  frame[i++] = (uint8_t)(crc >> 8);
  for (uint16_t k = 0U; k < i; k++)
  {
    rx_queue[rx_head] = frame[k];
    rx_head = (uint16_t)((rx_head + 1U) % RX_QUEUE_SIZE);
  }
}

static int parse_one_response(uint8_t *out_cmd, uint8_t *out_seq, uint8_t *out_payload, uint8_t *out_len)
{
  if (tx_len < 7U)
  {
    return 0;
  }
  if (tx_buf[0] != PROTO_SYNC0 || tx_buf[1] != PROTO_SYNC1)
  {
    return 0;
  }
  *out_cmd = tx_buf[2];
  *out_len = tx_buf[3];
  *out_seq = tx_buf[4];
  if ((uint16_t)(*out_len + 7U) > tx_len)
  {
    return 0;
  }
  for (uint8_t i = 0U; i < *out_len; i++)
  {
    out_payload[i] = tx_buf[5U + i];
  }
  {
    uint16_t crc_rx = (uint16_t)tx_buf[5U + *out_len] |
                      (uint16_t)((uint16_t)tx_buf[6U + *out_len] << 8);
    uint16_t crc_calc = Servo_LogicCrc16(&tx_buf[2], (uint16_t)(*out_len + 3U));
    if (crc_rx != crc_calc)
    {
      return 0;
    }
  }
  tx_len = 0U;
  return 1;
}

static void test_ping_and_bad_crc(void)
{
  uint8_t cmd, seq, len, payload[32];

  reset_mocks();
  feed_frame(PROTO_CMD_PING, NULL, 0U, 0x11U);
  Protocol_Task();
  CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1);
  CHECK(cmd == (PROTO_RESPONSE_FLAG | PROTO_CMD_PING));
  CHECK(seq == 0x11U);
  CHECK(len == 1U && payload[0] == PROTO_STATUS_OK);

  /* Corrupted CRC must be ignored and counted. */
  feed_frame(PROTO_CMD_PING, NULL, 0U, 0x12U);
  rx_queue[(rx_head + RX_QUEUE_SIZE - 1U) % RX_QUEUE_SIZE] ^= 0xFFU;
  Protocol_Task();
  CHECK(tx_len == 0U);

  feed_frame(PROTO_CMD_GET_DIAG, NULL, 0U, 0x13U);
  Protocol_Task();
  CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1);
  CHECK(cmd == (PROTO_RESPONSE_FLAG | PROTO_CMD_GET_DIAG));
  CHECK(len == 14U && payload[0] == PROTO_STATUS_OK);
  CHECK((payload[2] | (payload[3] << 8)) == 1U);
}

static void test_sequence_cache_and_validation(void)
{
  uint8_t cmd, seq, len, payload[32];
  uint8_t target[2] = {1U, 45U};

  reset_mocks();
  feed_frame(PROTO_CMD_SET_TARGET, target, 2U, 0x20U);
  Protocol_Task();
  CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1);
  CHECK(cmd == (PROTO_RESPONSE_FLAG | PROTO_CMD_SET_TARGET));
  CHECK(payload[0] == PROTO_STATUS_OK);
  CHECK(mock_set_target_calls == 1U);
  CHECK(mock_target[0] == 45U);

  /* Same seq + cmd must resend cached response without re-executing. */
  feed_frame(PROTO_CMD_SET_TARGET, target, 2U, 0x20U);
  Protocol_Task();
  CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1);
  CHECK(cmd == (PROTO_RESPONSE_FLAG | PROTO_CMD_SET_TARGET));
  CHECK(seq == 0x20U && payload[0] == PROTO_STATUS_OK);
  CHECK(mock_set_target_calls == 1U);

  /* New seq executes again. */
  feed_frame(PROTO_CMD_SET_TARGET, target, 2U, 0x21U);
  Protocol_Task();
  CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1);
  CHECK(mock_set_target_calls == 2U);

  /* Invalid length / channel / angle. */
  reset_mocks();
  feed_frame(PROTO_CMD_SET_TARGET, target, 1U, 0x22U);
  Protocol_Task();
  CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1 && payload[0] == PROTO_STATUS_INVALID_LENGTH);
  {
    uint8_t bad_ch[2] = {5U, 90U};
    feed_frame(PROTO_CMD_SET_TARGET, bad_ch, 2U, 0x23U);
    Protocol_Task();
    CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1 && payload[0] == PROTO_STATUS_INVALID_CHANNEL);
  }
  {
    uint8_t bad_angle[2] = {1U, 181U};
    feed_frame(PROTO_CMD_SET_TARGET, bad_angle, 2U, 0x24U);
    Protocol_Task();
    CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1 && payload[0] == PROTO_STATUS_INVALID_ANGLE);
  }
  feed_frame(0x7FU, NULL, 0U, 0x25U);
  Protocol_Task();
  CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1 && payload[0] == PROTO_STATUS_INVALID_CMD);
}

static void test_busy_estop_and_flags(void)
{
  uint8_t cmd, seq, len, payload[32];
  uint8_t target[2] = {1U, 60U};

  reset_mocks();
  mock_selftest = 1U;
  feed_frame(PROTO_CMD_SET_TARGET, target, 2U, 0x30U);
  Protocol_Task();
  CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1 && payload[0] == PROTO_STATUS_BUSY);
  CHECK(mock_set_target_calls == 0U);

  reset_mocks();
  mock_estop = 1U;
  feed_frame(PROTO_CMD_STEPPER_TARGET_DEG, (uint8_t[4]){0x50, 0xC3, 0x00, 0x00}, 4U, 0x31U);
  Protocol_Task();
  CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1 && payload[0] == PROTO_STATUS_EMERGENCY_STOP);

  reset_mocks();
  mock_tx_overflow = 1U;
  feed_frame(PROTO_CMD_GET_STATUS, NULL, 0U, 0x32U);
  Protocol_Task();
  CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1);
  CHECK(cmd == (PROTO_RESPONSE_FLAG | PROTO_CMD_GET_STATUS));
  CHECK(len == 10U && payload[0] == PROTO_STATUS_OK);
  CHECK((payload[1] & 0x80U) != 0U);
  CHECK(payload[2] == 10U && payload[5] == 40U && payload[9] == 90U);
}

static void test_stepper_limits_and_config(void)
{
  uint8_t cmd, seq, len, payload[32];

  reset_mocks();
  {
    uint8_t limits[8] = {
      0xC0, 0x5C, 0xFF, 0xFF, /* -42000000? actually -90000 -> 0xFFFFA010 */
      0x00, 0x00, 0x00, 0x00
    };
    /* Use helper-built values instead of hand-encoded limits. */
    int32_t min_mdeg = -90000;
    int32_t max_mdeg = 90000;
    memcpy(&limits[0], &min_mdeg, 4);
    memcpy(&limits[4], &max_mdeg, 4);
    feed_frame(PROTO_CMD_STEPPER_SET_LIMITS, limits, 8U, 0x40U);
    Protocol_Task();
    CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1 && payload[0] == PROTO_STATUS_OK);
  }
  /* Target inside limits works, outside rejected. */
  {
    int32_t inside = 90000;
    int32_t outside = 90001;
    uint8_t p[4];
    memcpy(p, &inside, 4);
    feed_frame(PROTO_CMD_STEPPER_TARGET_DEG, p, 4U, 0x41U);
    Protocol_Task();
    CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1 && payload[0] == PROTO_STATUS_OK);
    memcpy(p, &outside, 4);
    feed_frame(PROTO_CMD_STEPPER_TARGET_DEG, p, 4U, 0x42U);
    Protocol_Task();
    CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1 && payload[0] == PROTO_STATUS_INVALID_ANGLE);
  }
  feed_frame(PROTO_CMD_STEPPER_GET_CONFIG, NULL, 0U, 0x43U);
  Protocol_Task();
  CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1);
  CHECK(len == 12U && payload[0] == PROTO_STATUS_OK);
  CHECK((payload[1] | (payload[2] << 8)) == 4096U);
}

static void test_events_and_diag(void)
{
  uint8_t cmd, seq, len, payload[32];
  uint8_t index[2];

  reset_mocks();
  EventLog_Add(EVENT_BOOT, 0x08U, 0U, 1234U);
  EventLog_Add(EVENT_ESTOP, 0U, 0U, 2345U);
  feed_frame(PROTO_CMD_GET_EVENT_COUNT, NULL, 0U, 0x50U);
  Protocol_Task();
  CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1);
  CHECK(cmd == (PROTO_RESPONSE_FLAG | PROTO_CMD_GET_EVENT_COUNT));
  CHECK(len == 3U && (payload[1] | (payload[2] << 8)) == 2U);

  index[0] = 1U;
  index[1] = 0U;
  feed_frame(PROTO_CMD_GET_EVENT, index, 2U, 0x51U);
  Protocol_Task();
  CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1);
  CHECK(cmd == (PROTO_RESPONSE_FLAG | PROTO_CMD_GET_EVENT));
  CHECK(len == 10U && payload[7] == EVENT_ESTOP);
  CHECK((payload[3] | (payload[4] << 8) | (payload[5] << 16) | (payload[6] << 24)) == 2345U);

  feed_frame(PROTO_CMD_CLEAR_EVENTS, NULL, 0U, 0x52U);
  Protocol_Task();
  CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1 && payload[0] == PROTO_STATUS_OK);
  CHECK(EventLog_Count() == 0U);

  feed_frame(PROTO_CMD_GET_DIAG, NULL, 0U, 0x53U);
  Protocol_Task();
  CHECK(parse_one_response(&cmd, &seq, payload, &len) == 1);
  CHECK(len == 14U && payload[1] == 0x08U);
  CHECK((payload[8] | (payload[9] << 8)) == 2U);
  CHECK((payload[10] | (payload[11] << 8)) == 3U);
  CHECK((payload[12] | (payload[13] << 8)) == 4U);
}

static void test_stress_many_frames(void)
{
  static uint8_t payload[2] = {1U, 90U};
  uint8_t cmd, seq, len, resp[32];

  reset_mocks();
  for (uint16_t i = 0U; i < 200U; i++)
  {
    feed_frame(PROTO_CMD_SET_TARGET, payload, 2U, (uint8_t)(i & 0xFFU));
    Protocol_Task();
    CHECK(parse_one_response(&cmd, &seq, resp, &len) == 1);
    CHECK(resp[0] == PROTO_STATUS_OK);
  }
  CHECK(mock_set_target_calls == 200U);

  /* Rapid telemetry requests must not break parser framing. */
  reset_mocks();
  for (uint16_t i = 0U; i < 100U; i++)
  {
    feed_frame(PROTO_CMD_GET_STATUS, NULL, 0U, (uint8_t)(0x80U + (i & 0x3FU)));
    Protocol_Task();
    CHECK(parse_one_response(&cmd, &seq, resp, &len) == 1);
    CHECK(len == 10U && resp[0] == PROTO_STATUS_OK);
  }
}

int main(void)
{
  test_ping_and_bad_crc();
  test_sequence_cache_and_validation();
  test_busy_estop_and_flags();
  test_stepper_limits_and_config();
  test_events_and_diag();
  test_stress_many_frames();

  if (failures != 0)
  {
    fprintf(stderr, "%d test(s) failed\n", failures);
    return 1;
  }
  printf("test_protocol: all tests passed\n");
  return 0;
}
