/* Minimal UART bootloader for STM32F411CEU6.
 * Lives in sectors 0-1 (0x08000000..0x08007FFF), jumps to the application
 * at 0x08008000 (sectors 2-6, up to 352 KB). Sector 7 holds app config.
 * Entered when RTC backup register BKP0R contains OTA_MAGIC.
 * Protocol uses the same AA 55 frame + CRC16 as the application.
 */
#include "stm32f4xx.h"
#include <stdint.h>

#define APP_BASE          0x08008000UL
#define APP_MAX_SIZE      0x00058000UL
#define OTA_MAGIC         0x4F544145UL /* "OTAE" */
#define PROTO_MAX_PAYLOAD 16U

static uint8_t frame_payload[PROTO_MAX_PAYLOAD];
static uint8_t f_cmd, f_len, f_seq, f_idx;
static uint8_t f_state;
static uint16_t f_crc_rx;
static uint32_t ota_size, ota_crc, ota_written;
static uint8_t ota_active, ota_done;

static uint16_t crc16_update(uint16_t crc, uint8_t byte)
{
  crc ^= (uint16_t)byte << 8;
  for (uint8_t i = 0; i < 8U; i++)
  {
    crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U) : (uint16_t)(crc << 1);
  }
  return crc;
}

static uint32_t crc32_flash(uint32_t addr, uint32_t len)
{
  uint32_t crc = 0xFFFFFFFFUL;
  const volatile uint8_t *p = (const volatile uint8_t *)addr;
  for (uint32_t i = 0; i < len; i++)
  {
    crc ^= p[i];
    for (uint8_t b = 0; b < 8U; b++)
    {
      crc = (crc & 1U) ? ((crc >> 1) ^ 0xEDB88320UL) : (crc >> 1);
    }
  }
  return crc ^ 0xFFFFFFFFUL;
}

static void backup_write(uint32_t value)
{
  RCC->APB1ENR |= RCC_APB1ENR_PWREN;
  PWR->CR |= PWR_CR_DBP;
  RTC->BKP0R = value;
}

static uint32_t backup_read(void)
{
  RCC->APB1ENR |= RCC_APB1ENR_PWREN;
  PWR->CR |= PWR_CR_DBP;
  return RTC->BKP0R;
}

static void uart_init(void)
{
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
  RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
  /* PA15 = USART1_TX (AF7), PB3 = USART1_RX (AF7) */
  GPIOA->MODER = (GPIOA->MODER & ~(3UL << 30)) | (2UL << 30);
  GPIOA->AFR[1] = (GPIOA->AFR[1] & ~(0xFUL << 28)) | (7UL << 28);
  GPIOB->MODER = (GPIOB->MODER & ~(3UL << 6)) | (2UL << 6);
  GPIOB->AFR[0] = (GPIOB->AFR[0] & ~(0xFUL << 12)) | (7UL << 12);
  /* HSI 16 MHz, 115200 baud, OVER8=0: 16e6/115200 = 138.78 -> BRR=139 */
  USART1->BRR = (16000000UL + 57600UL) / 115200UL;
  USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

static void uart_tx_byte(uint8_t byte)
{
  while ((USART1->SR & USART_SR_TXE) == 0U) { }
  USART1->DR = byte;
}

static uint8_t uart_rx_byte(void)
{
  while ((USART1->SR & USART_SR_RXNE) == 0U) { }
  return (uint8_t)USART1->DR;
}

static void send_frame(uint8_t cmd, const uint8_t *payload, uint8_t len, uint8_t seq)
{
  uint8_t frame[24];
  uint8_t n = 0U;
  uint16_t crc;
  frame[n++] = 0xAAU;
  frame[n++] = 0x55U;
  frame[n++] = cmd;
  frame[n++] = len;
  frame[n++] = seq;
  for (uint8_t i = 0U; i < len; i++)
  {
    frame[n++] = payload[i];
  }
  crc = 0xFFFFU;
  for (uint8_t i = 2U; i < n; i++)
  {
    crc = crc16_update(crc, frame[i]);
  }
  frame[n++] = (uint8_t)(crc & 0xFFU);
  frame[n++] = (uint8_t)(crc >> 8);
  for (uint8_t i = 0U; i < n; i++)
  {
    uart_tx_byte(frame[i]);
  }
  while ((USART1->SR & USART_SR_TC) == 0U) { }
}

static void send_status(uint8_t cmd, uint8_t status, uint8_t seq)
{
  send_frame((uint8_t)(0x80U | cmd), &status, 1U, seq);
}

static uint32_t read_u32(const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint8_t flash_wait(void)
{
  while ((FLASH->SR & FLASH_SR_BSY) != 0U) { }
  if ((FLASH->SR & (FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_PGPERR |
                    FLASH_SR_PGSERR | FLASH_SR_OPERR)) != 0U)
  {
    FLASH->SR = FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_PGPERR |
                FLASH_SR_PGSERR | FLASH_SR_OPERR;
    return 0U;
  }
  return 1U;
}

static uint8_t flash_unlock(void)
{
  if ((FLASH->CR & FLASH_CR_LOCK) != 0U)
  {
    FLASH->KEYR = 0x45670123UL;
    FLASH->KEYR = 0xCDEF89ABUL;
  }
  return (FLASH->CR & FLASH_CR_LOCK) == 0U;
}

static uint8_t flash_erase_app(void)
{
  uint8_t ok = 1U;
  if (flash_unlock() == 0U)
  {
    return 0U;
  }
  FLASH->SR = FLASH_SR_EOP | FLASH_SR_WRPERR | FLASH_SR_PGAERR |
              FLASH_SR_PGPERR | FLASH_SR_PGSERR | FLASH_SR_OPERR;
  for (uint32_t sector = 2U; sector <= 6U && ok != 0U; sector++)
  {
    FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_SER | (sector << 3);
    FLASH->CR |= FLASH_CR_STRT;
    ok = flash_wait();
  }
  FLASH->CR &= ~FLASH_CR_SER;
  FLASH->CR |= FLASH_CR_LOCK;
  return ok;
}

static uint8_t flash_program(uint32_t addr, const uint8_t *data, uint16_t len)
{
  uint8_t ok = 1U;
  if (((addr & 3UL) != 0U) || ((len & 3U) != 0U) || flash_unlock() == 0U)
  {
    return 0U;
  }
  FLASH->CR = (FLASH->CR & ~FLASH_CR_PSIZE) | FLASH_CR_PSIZE_1 | FLASH_CR_PG;
  for (uint16_t i = 0U; i < len && ok != 0U; i += 4U)
  {
    uint32_t word = (uint32_t)data[i] | ((uint32_t)data[i + 1U] << 8) |
                    ((uint32_t)data[i + 2U] << 16) | ((uint32_t)data[i + 3U] << 24);
    *(__IO uint32_t *)(addr + i) = word;
    ok = flash_wait();
  }
  FLASH->CR &= ~FLASH_CR_PG;
  FLASH->CR |= FLASH_CR_LOCK;
  return ok;
}

static void jump_to_app(void)
{
  uint32_t sp = *(volatile uint32_t *)APP_BASE;
  uint32_t reset = *(volatile uint32_t *)(APP_BASE + 4UL);
  if ((sp < 0x20000000UL) || (sp > 0x20020000UL) ||
      (reset < (APP_BASE + 4UL)) || (reset >= (APP_BASE + APP_MAX_SIZE)) ||
      ((reset & 1UL) == 0U))
  {
    return;
  }
  backup_write(0U);
  __disable_irq();
  SysTick->CTRL = 0U;
  SysTick->LOAD = 0U;
  SysTick->VAL = 0U;
  SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
  SCB->VTOR = APP_BASE;
  __DSB();
  __ISB();
  __enable_irq();
  __set_MSP(sp);
  ((void (*)(void))reset)();
  while (1) { }
}

static void handle_frame(uint8_t cmd, const uint8_t *p, uint8_t len, uint8_t seq)
{
  switch (cmd)
  {
    case 0x01U: /* GET_INFO */
    {
      uint8_t r[6] = {0U, 1U, 1U, 0U, 0U, 12U};
      if (len != 0U) { send_status(cmd, 0x02U, seq); return; }
      send_frame((uint8_t)(0x80U | cmd), r, 6U, seq);
      return;
    }
    case 0x02U: /* OTA_BEGIN [size u32, crc32 u32] */
      if (len != 8U) { send_status(cmd, 0x02U, seq); return; }
      ota_size = read_u32(p);
      ota_crc = read_u32(p + 4U);
      ota_written = 0U;
      ota_active = 0U;
      ota_done = 0U;
      if ((ota_size == 0U) || (ota_size > APP_MAX_SIZE) || ((ota_size & 3UL) != 0U))
      {
        send_status(cmd, 0x0CU, seq);
        return;
      }
      if (flash_erase_app() == 0U) { send_status(cmd, 0x07U, seq); return; }
      ota_active = 1U;
      send_status(cmd, 0x00U, seq);
      return;

    case 0x03U: /* OTA_DATA [offset u32, data] */
    {
      uint32_t offset;
      if (len < 5U) { send_status(cmd, 0x02U, seq); return; }
      if (ota_active == 0U) { send_status(cmd, 0x0CU, seq); return; }
      offset = read_u32(p);
      if ((offset != ota_written) || ((offset & 3UL) != 0U) ||
          (((uint16_t)(len - 4U) & 3U) != 0U) ||
          (offset + (uint32_t)(len - 4U) > ota_size))
      {
        send_status(cmd, 0x0CU, seq);
        return;
      }
      if (flash_program(APP_BASE + offset, p + 4U, (uint16_t)(len - 4U)) == 0U)
      {
        send_status(cmd, 0x07U, seq);
        return;
      }
      ota_written += (uint32_t)(len - 4U);
      send_status(cmd, 0x00U, seq);
      return;
    }
    case 0x04U: /* OTA_END */
      if (len != 0U) { send_status(cmd, 0x02U, seq); return; }
      if ((ota_active == 0U) || (ota_written != ota_size))
      {
        send_status(cmd, 0x0CU, seq);
        return;
      }
      if (crc32_flash(APP_BASE, ota_size) != ota_crc)
      {
        send_status(cmd, 0x0DU, seq);
        return;
      }
      ota_active = 0U;
      ota_done = 1U;
      send_status(cmd, 0x00U, seq);
      return;

    case 0x05U: /* OTA_EXIT / RESET */
      if (len != 0U) { send_status(cmd, 0x02U, seq); return; }
      send_status(cmd, 0x00U, seq);
      if (ota_active == 0U)
      {
        backup_write(0U);
        NVIC_SystemReset();
      }
      return;

    default:
      send_status(cmd, 0x01U, seq);
      return;
  }
}

static void process_byte(uint8_t byte)
{
  uint16_t crc;
  switch (f_state)
  {
    case 0U: if (byte == 0xAAU) { f_state = 1U; } break;
    case 1U:
      if (byte == 0x55U) { f_state = 2U; }
      else if (byte != 0xAAU) { f_state = 0U; }
      break;
    case 2U: f_cmd = byte; f_state = 3U; break;
    case 3U:
      if (byte > PROTO_MAX_PAYLOAD) { f_state = 0U; break; }
      f_len = byte; f_state = 4U; break;
    case 4U: f_seq = byte; f_idx = 0U; f_state = (f_len == 0U) ? 6U : 5U; break;
    case 5U:
      frame_payload[f_idx++] = byte;
      if (f_idx >= f_len) { f_state = 6U; }
      break;
    case 6U: f_crc_rx = byte; f_state = 7U; break;
    case 7U:
      f_crc_rx |= (uint16_t)((uint16_t)byte << 8);
      crc = 0xFFFFU;
      crc = crc16_update(crc, f_cmd);
      crc = crc16_update(crc, f_len);
      crc = crc16_update(crc, f_seq);
      for (uint8_t i = 0; i < f_len; i++)
      {
        crc = crc16_update(crc, frame_payload[i]);
      }
      if (crc == f_crc_rx)
      {
        handle_frame(f_cmd, frame_payload, f_len, f_seq);
      }
      f_state = 0U;
      break;
    default: f_state = 0U; break;
  }
}

int main(void)
{
  uart_init();
  if (backup_read() != OTA_MAGIC)
  {
    jump_to_app();
  }
  for (;;)
  {
    process_byte(uart_rx_byte());
  }
}
