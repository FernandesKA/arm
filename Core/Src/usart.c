/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   This file provides code for the configuration
  *          of the USART instances.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "usart.h"

/* USER CODE BEGIN 0 */
#define UART_RX_RING_SIZE 256U
#define UART_RX_RING_MASK (UART_RX_RING_SIZE - 1U)
#define UART_TX_RING_SIZE 256U
#define UART_TX_RING_MASK (UART_TX_RING_SIZE - 1U)

static uint8_t uart_rx_ring[UART_RX_RING_SIZE];
static volatile uint16_t uart_rx_head = 0U;
static volatile uint16_t uart_rx_tail = 0U;
static uint8_t uart_rx_byte = 0U;

static uint8_t uart_tx_ring[UART_TX_RING_SIZE];
static volatile uint16_t uart_tx_head = 0U;
static volatile uint16_t uart_tx_tail = 0U;
static volatile uint8_t uart_tx_busy = 0U;
static uint8_t uart_tx_byte = 0U;
static volatile uint16_t uart_rx_overflow_count = 0U;
static volatile uint16_t uart_tx_drop_count = 0U;
/* USER CODE END 0 */

UART_HandleTypeDef huart1;

/* USART1 init function */

void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspInit 0 */

  /* USER CODE END USART1_MspInit 0 */
    /* USART1 clock enable */
    __HAL_RCC_USART1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**USART1 GPIO Configuration
    PA15     ------> USART1_TX
    PB3     ------> USART1_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_15;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN USART1_MspInit 1 */

  /* USER CODE END USART1_MspInit 1 */
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{

  if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspDeInit 0 */

  /* USER CODE END USART1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART1_CLK_DISABLE();

    /**USART1 GPIO Configuration
    PA15     ------> USART1_TX
    PB3     ------> USART1_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_15);

    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_3);

  /* USER CODE BEGIN USART1_MspDeInit 1 */

  /* USER CODE END USART1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
static void Uart_TryStartTx(void)
{
  if ((uart_tx_busy == 0U) && (uart_tx_tail != uart_tx_head))
  {
    uart_tx_byte = uart_tx_ring[uart_tx_tail];
    uart_tx_busy = 1U;
    if (HAL_UART_Transmit_IT(&huart1, &uart_tx_byte, 1U) != HAL_OK)
    {
      uart_tx_busy = 0U;
    }
  }
}

/**
  * @brief  Start interrupt-driven reception and transmission and enable USART1 IRQ.
  */
void Uart_StartReception(void)
{
  uart_rx_head = 0U;
  uart_rx_tail = 0U;
  uart_tx_head = 0U;
  uart_tx_tail = 0U;
  uart_tx_busy = 0U;

  HAL_NVIC_SetPriority(USART1_IRQn, 5U, 0U);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
  (void)HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1U);
}

/**
  * @brief  Pop one received byte from the ring buffer without blocking.
  * @retval 1 if a byte was read, 0 if the buffer is empty.
  */
uint8_t Uart_ReadByte(uint8_t *byte)
{
  if (byte == NULL)
  {
    return 0U;
  }

  if (uart_rx_tail == uart_rx_head)
  {
    return 0U;
  }

  *byte = uart_rx_ring[uart_rx_tail];
  uart_rx_tail = (uint16_t)((uart_rx_tail + 1U) & UART_RX_RING_MASK);
  return 1U;
}

/**
  * @brief  Queue bytes for interrupt-driven USART1 transmission.
  *         Does not block; bytes that do not fit in the TX ring are dropped.
  */
void Uart_Write(const uint8_t *data, uint16_t length)
{
  if ((data == NULL) || (length == 0U))
  {
    return;
  }

  for (uint16_t i = 0U; i < length; i++)
  {
    uint16_t next = (uint16_t)((uart_tx_head + 1U) & UART_TX_RING_MASK);
    if (next == uart_tx_tail)
    {
      uint16_t dropped = (uint16_t)(length - i);
      if ((uint32_t)uart_tx_drop_count + dropped > 0xFFFFU)
      {
        uart_tx_drop_count = 0xFFFFU;
      }
      else
      {
        uart_tx_drop_count = (uint16_t)(uart_tx_drop_count + dropped);
      }
      break;
    }
    uart_tx_ring[uart_tx_head] = data[i];
    uart_tx_head = next;
  }

  __disable_irq();
  Uart_TryStartTx();
  __enable_irq();
}

void Uart_GetCounters(uint16_t *rx_overflow, uint16_t *tx_dropped)
{
  if (rx_overflow != NULL)
  {
    *rx_overflow = uart_rx_overflow_count;
  }
  if (tx_dropped != NULL)
  {
    *tx_dropped = uart_tx_drop_count;
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart1)
  {
    uart_tx_tail = (uint16_t)((uart_tx_tail + 1U) & UART_TX_RING_MASK);
    uart_tx_busy = 0U;
    Uart_TryStartTx();
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart1)
  {
    uint16_t next = (uint16_t)((uart_rx_head + 1U) & UART_RX_RING_MASK);
    if (next != uart_rx_tail)
    {
      uart_rx_ring[uart_rx_head] = uart_rx_byte;
      uart_rx_head = next;
    }
    else if (uart_rx_overflow_count < 0xFFFFU)
    {
      uart_rx_overflow_count++;
    }
    (void)HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1U);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart1)
  {
    __HAL_UART_CLEAR_OREFLAG(huart);
    (void)HAL_UART_Receive_IT(&huart1, &uart_rx_byte, 1U);
  }
}
/* USER CODE END 1 */

