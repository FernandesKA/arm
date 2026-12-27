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
#define UART_RX_DMA_SIZE  128U

static uint8_t uart_rx_ring[UART_RX_RING_SIZE];
static volatile uint16_t uart_rx_head = 0U;
static volatile uint16_t uart_rx_tail = 0U;

static uint8_t uart_rx_dma_buf[UART_RX_DMA_SIZE];
static uint16_t uart_rx_dma_prev_pos = 0U;

static uint8_t uart_tx_ring[UART_TX_RING_SIZE];
static volatile uint16_t uart_tx_head = 0U;
static volatile uint16_t uart_tx_tail = 0U;
static volatile uint8_t uart_tx_busy = 0U;
static volatile uint16_t uart_tx_dma_len = 0U;

static DMA_HandleTypeDef hdma_usart1_rx;
static DMA_HandleTypeDef hdma_usart1_tx;
static uint8_t uart_dma_initialized = 0U;

static volatile uint16_t uart_rx_overflow_count = 0U;
static volatile uint16_t uart_tx_drop_count = 0U;
static volatile uint8_t uart_tx_overflow_flag = 0U;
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
static void Uart_InitDma(void)
{
  __HAL_RCC_DMA2_CLK_ENABLE();

  hdma_usart1_rx.Instance = DMA2_Stream2;
  hdma_usart1_rx.Init.Channel = DMA_CHANNEL_4;
  hdma_usart1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
  hdma_usart1_rx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_usart1_rx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_usart1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_usart1_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_usart1_rx.Init.Mode = DMA_CIRCULAR;
  hdma_usart1_rx.Init.Priority = DMA_PRIORITY_HIGH;
  hdma_usart1_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_usart1_rx) != HAL_OK)
  {
    Error_Handler();
  }
  __HAL_LINKDMA(&huart1, hdmarx, hdma_usart1_rx);

  hdma_usart1_tx.Instance = DMA2_Stream7;
  hdma_usart1_tx.Init.Channel = DMA_CHANNEL_4;
  hdma_usart1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_usart1_tx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_usart1_tx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_usart1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_usart1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_usart1_tx.Init.Mode = DMA_NORMAL;
  hdma_usart1_tx.Init.Priority = DMA_PRIORITY_MEDIUM;
  hdma_usart1_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_usart1_tx) != HAL_OK)
  {
    Error_Handler();
  }
  __HAL_LINKDMA(&huart1, hdmatx, hdma_usart1_tx);

  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 5U, 0U);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);
  HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 6U, 0U);
  HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);
  uart_dma_initialized = 1U;
}

static void Uart_TryStartTx(void)
{
  uint16_t length;

  if ((uart_tx_busy != 0U) || (uart_tx_tail == uart_tx_head))
  {
    return;
  }

  if (uart_tx_head >= uart_tx_tail)
  {
    length = (uint16_t)(uart_tx_head - uart_tx_tail);
  }
  else
  {
    length = (uint16_t)(UART_TX_RING_SIZE - uart_tx_tail);
  }
  if (length == 0U)
  {
    return;
  }

  uart_tx_dma_len = length;
  uart_tx_busy = 1U;
  if (HAL_UART_Transmit_DMA(&huart1, &uart_tx_ring[uart_tx_tail], length) != HAL_OK)
  {
    uart_tx_busy = 0U;
    uart_tx_dma_len = 0U;
  }
}

/**
  * @brief  Start DMA reception (circular + IDLE line) and DMA transmission.
  */
void Uart_StartReception(void)
{
  uart_rx_head = 0U;
  uart_rx_tail = 0U;
  uart_rx_dma_prev_pos = 0U;
  uart_tx_head = 0U;
  uart_tx_tail = 0U;
  uart_tx_busy = 0U;
  uart_tx_dma_len = 0U;
  uart_tx_overflow_flag = 0U;

  if (uart_dma_initialized == 0U)
  {
    Uart_InitDma();
  }

  HAL_NVIC_SetPriority(USART1_IRQn, 5U, 0U);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
  (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart1, uart_rx_dma_buf, UART_RX_DMA_SIZE);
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
  * @brief  Queue bytes for DMA-driven USART1 transmission.
  *         Does not block; bytes that do not fit in the TX ring are dropped
  *         and counted (sticky overflow flag reported in GET_STATUS/GET_DIAG).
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
      uart_tx_overflow_flag = 1U;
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

uint8_t Uart_HasTxOverflow(void)
{
  return uart_tx_overflow_flag;
}

uint8_t Uart_IsTxIdle(void)
{
  return ((uart_tx_tail == uart_tx_head) && (uart_tx_busy == 0U) &&
          ((USART1->SR & USART_SR_TC) != 0U)) ? 1U : 0U;
}

static void Uart_PushRxByte(uint8_t byte)
{
  uint16_t next = (uint16_t)((uart_rx_head + 1U) & UART_RX_RING_MASK);
  if (next != uart_rx_tail)
  {
    uart_rx_ring[uart_rx_head] = byte;
    uart_rx_head = next;
  }
  else if (uart_rx_overflow_count < 0xFFFFU)
  {
    uart_rx_overflow_count++;
  }
}

static void Uart_CopyDmaRx(uint16_t position)
{
  uint16_t prev = uart_rx_dma_prev_pos;
  uint16_t pos = position;
  uint16_t delta;

  if (pos >= UART_RX_DMA_SIZE)
  {
    pos = 0U;
    delta = (prev == 0U) ? 0U : (uint16_t)(UART_RX_DMA_SIZE - prev);
  }
  else if (pos >= prev)
  {
    delta = (uint16_t)(pos - prev);
  }
  else
  {
    delta = (uint16_t)((UART_RX_DMA_SIZE - prev) + pos);
  }

  uint16_t idx = prev;
  for (uint16_t i = 0U; i < delta; i++)
  {
    Uart_PushRxByte(uart_rx_dma_buf[idx]);
    idx++;
    if (idx >= UART_RX_DMA_SIZE)
    {
      idx = 0U;
    }
  }
  uart_rx_dma_prev_pos = pos;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart == &huart1)
  {
    Uart_CopyDmaRx(Size);
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart1)
  {
    uart_tx_tail = (uint16_t)((uart_tx_tail + uart_tx_dma_len) & UART_TX_RING_MASK);
    uart_tx_busy = 0U;
    uart_tx_dma_len = 0U;
    Uart_TryStartTx();
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart1)
  {
    __HAL_UART_CLEAR_OREFLAG(huart);
    if (huart->RxState == HAL_UART_STATE_READY)
    {
      uart_rx_dma_prev_pos = 0U;
      (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart1, uart_rx_dma_buf, UART_RX_DMA_SIZE);
    }
  }
}

void DMA2_Stream2_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_usart1_rx);
}

void DMA2_Stream7_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_usart1_tx);
}
/* USER CODE END 1 */

