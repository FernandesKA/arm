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

uint32_t HAL_GetTick(void);

#endif /* __STM32F4xx_HAL_H */
