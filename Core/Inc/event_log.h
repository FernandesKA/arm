/**
  ******************************************************************************
  * @file    event_log.h
  * @brief   Ring buffer of recent system events for diagnostics.
  ******************************************************************************
  */

#ifndef __EVENT_LOG_H
#define __EVENT_LOG_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define EVENT_LOG_CAPACITY 32U

#define EVENT_BOOT              0x01U
#define EVENT_SELF_TEST_DONE    0x02U
#define EVENT_LINK_TIMEOUT      0x03U
#define EVENT_WATCHDOG_TRIP     0x04U
#define EVENT_ESTOP             0x05U
#define EVENT_CLEAR_ESTOP       0x06U
#define EVENT_CALIBRATION_SAVED 0x07U
#define EVENT_CONFIG_SAVED      0x08U
#define EVENT_STEPPER_ZERO      0x09U
#define EVENT_STOP              0x0AU
#define EVENT_FAULT             0x0BU

void EventLog_Init(void);
void EventLog_Clear(void);
void EventLog_Add(uint8_t type, uint8_t arg0, uint8_t arg1, uint32_t tick);
uint16_t EventLog_Count(void);
uint8_t EventLog_Get(uint16_t index,
                     uint32_t *tick,
                     uint8_t *type,
                     uint8_t *arg0,
                     uint8_t *arg1);

#ifdef __cplusplus
}
#endif

#endif /* __EVENT_LOG_H */
