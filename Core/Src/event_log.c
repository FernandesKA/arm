#include "event_log.h"

#include "main.h"

typedef struct
{
  uint32_t tick;
  uint8_t type;
  uint8_t arg0;
  uint8_t arg1;
  uint8_t reserved;
} EventLogEntry;

static EventLogEntry events[EVENT_LOG_CAPACITY];
static uint16_t event_head = 0U;
static uint16_t event_count = 0U;

static uint32_t EventLog_Lock(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

static void EventLog_Unlock(uint32_t primask)
{
  __set_PRIMASK(primask);
}

void EventLog_Init(void)
{
  EventLog_Clear();
}

void EventLog_Clear(void)
{
  uint32_t primask = EventLog_Lock();

  event_head = 0U;
  event_count = 0U;
  EventLog_Unlock(primask);
}

void EventLog_Add(uint8_t type, uint8_t arg0, uint8_t arg1, uint32_t tick)
{
  uint32_t primask = EventLog_Lock();

  events[event_head].tick = tick;
  events[event_head].type = type;
  events[event_head].arg0 = arg0;
  events[event_head].arg1 = arg1;
  events[event_head].reserved = 0U;
  event_head = (uint16_t)((event_head + 1U) % EVENT_LOG_CAPACITY);
  if (event_count < EVENT_LOG_CAPACITY)
  {
    event_count++;
  }
  EventLog_Unlock(primask);
}

uint16_t EventLog_Count(void)
{
  uint32_t primask = EventLog_Lock();
  uint16_t count = event_count;
  EventLog_Unlock(primask);
  return count;
}

uint8_t EventLog_Get(uint16_t index,
                     uint32_t *tick,
                     uint8_t *type,
                     uint8_t *arg0,
                     uint8_t *arg1)
{
  uint32_t primask = EventLog_Lock();
  uint16_t oldest;
  uint16_t pos;

  if (index >= event_count)
  {
    EventLog_Unlock(primask);
    return 0U;
  }
  oldest = (uint16_t)((event_head + EVENT_LOG_CAPACITY - event_count) % EVENT_LOG_CAPACITY);
  pos = (uint16_t)((oldest + index) % EVENT_LOG_CAPACITY);
  if (tick != NULL)
  {
    *tick = events[pos].tick;
  }
  if (type != NULL)
  {
    *type = events[pos].type;
  }
  if (arg0 != NULL)
  {
    *arg0 = events[pos].arg0;
  }
  if (arg1 != NULL)
  {
    *arg1 = events[pos].arg1;
  }
  EventLog_Unlock(primask);
  return 1U;
}
