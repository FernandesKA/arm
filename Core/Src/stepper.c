/**
  ******************************************************************************
  * @file    stepper.c
  * @brief   Non-blocking 4-phase unipolar stepper control (ULN2003AN driver).
  *
  * Wiring (ULN2003AN board with 5-wire 28BYJ-48 / 24BYJ-48 stepper):
  *   PA0 -> IN1
  *   PA1 -> IN2
  *   PA2 -> IN3
  *   PA3 -> IN4
  *   GND -> GND (common ground with STM32 board)
  *   5V  -> +5V supply for the ULN2003 board (do NOT power the motor from
  *          the 3.3V rail; share GND with the MCU board)
  *   The 5-wire motor connector plugs into the 5-pin header of the ULN2003
  *   board (red wire to the +5V/common pin). Do not connect the motor directly
  *   to the MCU pins.
  *
  * The driver uses 8-phase half-step sequencing for smoother rotation.
  * Each channel is moved by a 1 kHz scheduler tick from the TIM3 interrupt;
  * the API is non-blocking and safe to call from the main loop.
  ******************************************************************************
  */

#include "stepper.h"

/* Half-step phase patterns: bit0 = IN1 (A) ... bit3 = IN4 (D). */
static const uint8_t stepper_half_step_seq[8] = {
  0x01U, /* A     */
  0x03U, /* A + B */
  0x02U, /* B     */
  0x06U, /* B + C */
  0x04U, /* C     */
  0x0CU, /* C + D */
  0x08U, /* D     */
  0x09U  /* D + A */
};

static const uint16_t stepper_pins[4] = {
  STEPPER_PIN_IN1, STEPPER_PIN_IN2, STEPPER_PIN_IN3, STEPPER_PIN_IN4
};

static int32_t stepper_pos = 0;
static int32_t stepper_target = 0;
static uint16_t stepper_step_period_ms = STEPPER_DEFAULT_STEP_PERIOD_MS;
static uint16_t stepper_wait_ms = 0U;
static uint8_t stepper_phase = 0U;
static volatile uint8_t stepper_busy = 0U;
static volatile uint8_t stepper_enabled = 0U;
static volatile uint8_t stepper_emergency = 0U;

static uint32_t Stepper_Lock(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

static void Stepper_Unlock(uint32_t primask)
{
  __set_PRIMASK(primask);
}

static void Stepper_AllOff(void)
{
  STEPPER_GPIO_PORT->BSRR = ((uint32_t)STEPPER_PINS_MASK << 16);
}

static void Stepper_ApplyPhase(void)
{
  uint8_t pattern = stepper_half_step_seq[stepper_phase & 7U];
  uint32_t set = 0U;
  uint32_t reset = 0U;

  for (uint32_t i = 0U; i < 4U; i++)
  {
    if ((pattern & (uint8_t)(1U << i)) != 0U)
    {
      set |= stepper_pins[i];
    }
    else
    {
      reset |= stepper_pins[i];
    }
  }
  STEPPER_GPIO_PORT->BSRR = set | (reset << 16);
}

void Stepper_Init(void)
{
  GPIO_InitTypeDef init = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  Stepper_AllOff();

  init.Pin = STEPPER_PINS_MASK;
  init.Mode = GPIO_MODE_OUTPUT_PP;
  init.Pull = GPIO_NOPULL;
  init.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(STEPPER_GPIO_PORT, &init);

  stepper_pos = 0;
  stepper_target = 0;
  stepper_step_period_ms = STEPPER_DEFAULT_STEP_PERIOD_MS;
  stepper_wait_ms = 0U;
  stepper_phase = 0U;
  stepper_busy = 0U;
  stepper_enabled = 0U;
  stepper_emergency = 0U;
}

void Stepper_Tick1ms(void)
{
  int32_t diff;

  if ((stepper_busy == 0U) || (stepper_enabled == 0U) ||
      (stepper_emergency != 0U))
  {
    return;
  }

  if (stepper_wait_ms > 0U)
  {
    stepper_wait_ms--;
    return;
  }

  diff = stepper_target - stepper_pos;
  if (diff == 0)
  {
    stepper_busy = 0U;
    return;
  }

  if (diff > 0)
  {
    stepper_phase = (uint8_t)((stepper_phase + 1U) & 7U);
    stepper_pos++;
  }
  else
  {
    stepper_phase = (uint8_t)((stepper_phase + 7U) & 7U);
    stepper_pos--;
  }
  Stepper_ApplyPhase();

  if (stepper_pos == stepper_target)
  {
    stepper_busy = 0U;
  }
  stepper_wait_ms = (uint16_t)(stepper_step_period_ms - 1U);
}

uint8_t Stepper_MoveTo(int32_t target_steps)
{
  uint32_t primask = Stepper_Lock();

  if (stepper_emergency != 0U)
  {
    Stepper_Unlock(primask);
    return 0U;
  }

  stepper_target = target_steps;
  if (target_steps == stepper_pos)
  {
    stepper_busy = 0U;
  }
  else
  {
    if (stepper_enabled == 0U)
    {
      stepper_enabled = 1U;
      Stepper_ApplyPhase();
    }
    stepper_busy = 1U;
    stepper_wait_ms = 0U;
  }
  Stepper_Unlock(primask);
  return 1U;
}

static int32_t Stepper_MilliDegToSteps(int32_t milli_deg)
{
  int64_t numerator = (int64_t)milli_deg * (int64_t)STEPPER_HALF_STEPS_PER_REV;
  const int64_t half_den = (int64_t)(360000U / 2U);

  if (numerator >= 0)
  {
    return (int32_t)((numerator + half_den) / 360000);
  }
  return (int32_t)((numerator - half_den) / 360000);
}

static int32_t Stepper_StepsToMilliDeg(int32_t steps)
{
  int64_t numerator = (int64_t)steps * 360000;
  const int64_t half_den = (int64_t)(STEPPER_HALF_STEPS_PER_REV / 2U);

  if (numerator >= 0)
  {
    return (int32_t)((numerator + half_den) / (int64_t)STEPPER_HALF_STEPS_PER_REV);
  }
  return (int32_t)((numerator - half_den) / (int64_t)STEPPER_HALF_STEPS_PER_REV);
}

uint8_t Stepper_MoveToMilliDeg(int32_t target_mdeg)
{
  return Stepper_MoveTo(Stepper_MilliDegToSteps(target_mdeg));
}

void Stepper_GetAngleMilliDeg(int32_t *pos_mdeg, int32_t *target_mdeg)
{
  uint32_t primask = Stepper_Lock();

  if (pos_mdeg != NULL)
  {
    *pos_mdeg = Stepper_StepsToMilliDeg(stepper_pos);
  }
  if (target_mdeg != NULL)
  {
    *target_mdeg = Stepper_StepsToMilliDeg(stepper_target);
  }
  Stepper_Unlock(primask);
}

uint16_t Stepper_GetStepsPerRev(void)
{
  return (uint16_t)STEPPER_HALF_STEPS_PER_REV;
}

uint8_t Stepper_SetSpeed(uint16_t step_period_ms)
{
  uint32_t primask;

  if ((step_period_ms < STEPPER_MIN_STEP_PERIOD_MS) ||
      (step_period_ms > STEPPER_MAX_STEP_PERIOD_MS))
  {
    return 0U;
  }

  primask = Stepper_Lock();
  stepper_step_period_ms = step_period_ms;
  if (stepper_wait_ms >= step_period_ms)
  {
    stepper_wait_ms = (uint16_t)(step_period_ms - 1U);
  }
  Stepper_Unlock(primask);
  return 1U;
}

uint16_t Stepper_GetSpeed(void)
{
  uint32_t primask = Stepper_Lock();
  uint16_t value = stepper_step_period_ms;
  Stepper_Unlock(primask);
  return value;
}

void Stepper_Stop(void)
{
  uint32_t primask = Stepper_Lock();

  stepper_busy = 0U;
  stepper_wait_ms = 0U;
  stepper_enabled = 0U;
  stepper_target = stepper_pos;
  Stepper_AllOff();
  Stepper_Unlock(primask);
}

uint8_t Stepper_SetEnabled(uint8_t enable)
{
  uint32_t primask = Stepper_Lock();

  if (enable == 0U)
  {
    stepper_busy = 0U;
    stepper_wait_ms = 0U;
    stepper_enabled = 0U;
    stepper_target = stepper_pos;
    Stepper_AllOff();
    Stepper_Unlock(primask);
    return 1U;
  }

  if (stepper_emergency != 0U)
  {
    Stepper_Unlock(primask);
    return 0U;
  }

  stepper_enabled = 1U;
  Stepper_ApplyPhase();
  Stepper_Unlock(primask);
  return 1U;
}

uint8_t Stepper_SetZero(void)
{
  uint32_t primask = Stepper_Lock();

  if (stepper_busy != 0U)
  {
    Stepper_Unlock(primask);
    return 0U;
  }
  stepper_pos = 0;
  stepper_target = 0;
  Stepper_Unlock(primask);
  return 1U;
}

void Stepper_GetStatus(uint8_t *busy,
                       uint8_t *enabled,
                       int32_t *pos_steps,
                       int32_t *target_steps)
{
  uint32_t primask = Stepper_Lock();

  if (busy != NULL)
  {
    *busy = stepper_busy;
  }
  if (enabled != NULL)
  {
    *enabled = stepper_enabled;
  }
  if (pos_steps != NULL)
  {
    *pos_steps = stepper_pos;
  }
  if (target_steps != NULL)
  {
    *target_steps = stepper_target;
  }
  Stepper_Unlock(primask);
}

void Stepper_EmergencyStop(void)
{
  uint32_t primask = Stepper_Lock();

  stepper_emergency = 1U;
  stepper_busy = 0U;
  stepper_wait_ms = 0U;
  stepper_enabled = 0U;
  stepper_target = stepper_pos;
  Stepper_AllOff();
  Stepper_Unlock(primask);
}

void Stepper_ClearEmergencyStop(void)
{
  uint32_t primask = Stepper_Lock();

  stepper_emergency = 0U;
  Stepper_Unlock(primask);
}

void Stepper_LinkTimeoutStop(void)
{
  Stepper_Stop();
}
