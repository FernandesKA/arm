#include "stm32f4xx.h"

void SystemInit(void)
{
  SCB->VTOR = 0x08000000UL;
}
