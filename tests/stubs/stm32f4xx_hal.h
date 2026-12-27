#ifndef __STM32F4xx_HAL_H
#define __STM32F4xx_HAL_H

#include <stddef.h>
#include <stdint.h>

typedef struct
{
  int dummy;
} TIM_HandleTypeDef;

typedef struct
{
  int dummy;
} UART_HandleTypeDef;

typedef struct
{
  volatile uint32_t BKP0R;
} RTC_TypeDef;

uint32_t HAL_GetTick(void);
#define __HAL_RCC_PWR_CLK_ENABLE() ((void)0)
#define HAL_PWR_EnableBkUpAccess() ((void)0)
#define RTC ((RTC_TypeDef *)0x40002850UL)

#endif /* __STM32F4xx_HAL_H */
