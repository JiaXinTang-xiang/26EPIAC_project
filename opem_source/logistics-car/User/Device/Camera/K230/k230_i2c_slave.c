#include "k230_i2c_slave.h"

#include "main.h"
#include "Camera_revice.h"

#include <stdio.h>
#include <string.h>

/*
 * K230 is the I2C master. PC11 is SCL and PC12 is SDA. The K230 board
 * provides the pull-ups, so the STM32 only drives SDA low for ACK/data.
 * The accepted QR payloads are the two formats supported by
 * Camera_Revice_ParseQrText(): 12 digits or ddd+ddd+ddd+ddd (15 bytes).
 */
typedef enum
{
  K230_I2C_PHASE_IDLE = 0,
  K230_I2C_PHASE_RX_ADDRESS,
  K230_I2C_PHASE_ADDRESS_ACK,
  K230_I2C_PHASE_ADDRESS_ACK_HOLD,
  K230_I2C_PHASE_RX_DATA,
  K230_I2C_PHASE_DATA_ACK,
  K230_I2C_PHASE_DATA_ACK_HOLD
} K230_I2cPhase_t;

static volatile K230_I2cPhase_t k230_phase;
static volatile uint8_t k230_bit_count;
static volatile uint8_t k230_shift_reg;
static volatile uint8_t k230_address_ack;
static volatile uint8_t k230_data_ack;
static volatile uint8_t k230_sda_driven_low;
static volatile uint8_t k230_ignore_sda_edge;
static volatile uint8_t k230_rx_length;
static volatile uint8_t k230_rx_buffer[K230_I2C_RX_BUFFER_SIZE];
static volatile uint8_t k230_pending_length;
static volatile uint8_t k230_pending;
static volatile uint8_t k230_pending_buffer[K230_I2C_RX_BUFFER_SIZE];
static volatile uint32_t k230_scl_rising_count;
static volatile uint32_t k230_scl_falling_count;
static volatile uint32_t k230_sda_rising_count;
static volatile uint32_t k230_sda_falling_count;
static volatile uint32_t k230_start_count;
static volatile uint32_t k230_address_count;
static volatile uint32_t k230_address_match_count;
static volatile uint32_t k230_byte_count;
static volatile uint32_t k230_invalid_frame_count;
static uint32_t k230_last_debug_tick;

#define K230_I2C_SDA_MODER_SHIFT (12U * 2U)

static void K230_I2C_SdaRelease(void)
{
  /* Input mode is the released/open-drain state. */
  GPIOC->MODER &= ~(3UL << K230_I2C_SDA_MODER_SHIFT);
  k230_sda_driven_low = 0U;
}

static void K230_I2C_SdaLow(void)
{
  GPIOC->BSRR = ((uint32_t)K230_I2C_SDA_Pin << 16U);
  GPIOC->MODER = (GPIOC->MODER & ~(3UL << K230_I2C_SDA_MODER_SHIFT)) |
                 (1UL << K230_I2C_SDA_MODER_SHIFT);
  k230_sda_driven_low = 1U;
}

static uint8_t K230_I2C_SdaRead(void)
{
  return HAL_GPIO_ReadPin(K230_I2C_SDA_GPIO_Port, K230_I2C_SDA_Pin) == GPIO_PIN_SET;
}

static uint8_t K230_I2C_SclRead(void)
{
  return HAL_GPIO_ReadPin(K230_I2C_SCL_GPIO_Port, K230_I2C_SCL_Pin) == GPIO_PIN_SET;
}

static void K230_I2C_ResetTransaction(void)
{
  k230_phase = K230_I2C_PHASE_RX_ADDRESS;
  k230_bit_count = 0U;
  k230_shift_reg = 0U;
  k230_address_ack = 0U;
  k230_data_ack = 0U;
  k230_rx_length = 0U;
  K230_I2C_SdaRelease();
}

static uint8_t K230_I2C_IsQrLength(uint8_t length)
{
  return (length == 12U) || (length == 15U);
}

static void K230_I2C_PublishFrameIfComplete(void)
{
  uint8_t index;

  if (!K230_I2C_IsQrLength(k230_rx_length) || (k230_pending != 0U))
  {
    return;
  }

  for (index = 0U; index < k230_rx_length; index++)
  {
    uint8_t byte = k230_rx_buffer[index];
    if ((byte < (uint8_t)'0') || (byte > (uint8_t)'9'))
    {
      if ((k230_rx_length != 15U) ||
          ((index != 3U) && (index != 7U) && (index != 11U)) ||
          (byte != (uint8_t)'+'))
      {
        return;
      }
    }
  }

  memcpy((void *)k230_pending_buffer, (const void *)k230_rx_buffer, k230_rx_length);
  k230_pending_length = k230_rx_length;
  k230_pending = 1U;
}

static void K230_I2C_OnSclRising(void)
{
  k230_scl_rising_count++;
  if ((k230_phase == K230_I2C_PHASE_RX_ADDRESS) ||
      (k230_phase == K230_I2C_PHASE_RX_DATA))
  {
    k230_shift_reg = (uint8_t)((k230_shift_reg << 1U) | K230_I2C_SdaRead());
    k230_bit_count++;
    if (k230_bit_count >= 8U)
    {
      k230_bit_count = 0U;
      k230_phase = (k230_phase == K230_I2C_PHASE_RX_ADDRESS)
                     ? K230_I2C_PHASE_ADDRESS_ACK
                     : K230_I2C_PHASE_DATA_ACK;
    }
  }
  else if (k230_phase == K230_I2C_PHASE_ADDRESS_ACK_HOLD)
  {
    /* Keep ACK asserted while the master samples the ninth high clock. */
  }
  else if (k230_phase == K230_I2C_PHASE_DATA_ACK_HOLD)
  {
    /* Keep ACK asserted while the master samples the ninth high clock. */
  }
}

static void K230_I2C_OnSclFalling(void)
{
  k230_scl_falling_count++;
  if (k230_ignore_sda_edge != 0U)
  {
    k230_ignore_sda_edge = 0U;
  }

  if (k230_phase == K230_I2C_PHASE_ADDRESS_ACK)
  {
    k230_address_count++;
    k230_address_ack = (uint8_t)(((k230_shift_reg >> 1U) == K230_I2C_SLAVE_ADDRESS) &&
                                 ((k230_shift_reg & 1U) == 0U));
    if (k230_address_ack != 0U)
    {
      k230_address_match_count++;
      K230_I2C_SdaLow();
      k230_phase = K230_I2C_PHASE_ADDRESS_ACK_HOLD;
    }
    else
    {
      K230_I2C_SdaRelease();
    }
  }
  else if (k230_phase == K230_I2C_PHASE_DATA_ACK)
  {
    if (k230_rx_length < K230_I2C_RX_BUFFER_SIZE)
    {
      k230_rx_buffer[k230_rx_length++] = k230_shift_reg;
      k230_byte_count++;
      k230_data_ack = 1U;
      K230_I2C_SdaLow();
      k230_phase = K230_I2C_PHASE_DATA_ACK_HOLD;
    }
    else
    {
      k230_data_ack = 0U;
      K230_I2C_SdaRelease();
    }
  }
  else if (k230_phase == K230_I2C_PHASE_ADDRESS_ACK_HOLD)
  {
    K230_I2C_SdaRelease();
    k230_phase = (k230_address_ack != 0U) ? K230_I2C_PHASE_RX_DATA
                                          : K230_I2C_PHASE_IDLE;
    k230_shift_reg = 0U;
  }
  else if (k230_phase == K230_I2C_PHASE_DATA_ACK_HOLD)
  {
    K230_I2C_SdaRelease();
    if (k230_data_ack != 0U)
    {
      K230_I2C_PublishFrameIfComplete();
      k230_phase = K230_I2C_PHASE_RX_DATA;
      k230_shift_reg = 0U;
    }
    else
    {
      k230_phase = K230_I2C_PHASE_IDLE;
    }
  }
}

void K230_I2C_Slave_Init(void)
{
  GPIOC->OTYPER |= K230_I2C_SDA_Pin;
  k230_phase = K230_I2C_PHASE_IDLE;
  k230_bit_count = 0U;
  k230_shift_reg = 0U;
  k230_rx_length = 0U;
  k230_pending = 0U;
  k230_ignore_sda_edge = 0U;
  k230_scl_rising_count = 0U;
  k230_scl_falling_count = 0U;
  k230_sda_rising_count = 0U;
  k230_sda_falling_count = 0U;
  k230_start_count = 0U;
  k230_address_count = 0U;
  k230_address_match_count = 0U;
  k230_byte_count = 0U;
  k230_invalid_frame_count = 0U;
  k230_last_debug_tick = HAL_GetTick();
  K230_I2C_SdaRelease();
}

void K230_I2C_Slave_ExtiCallback(uint16_t gpio_pin)
{
  if (gpio_pin == K230_I2C_SDA_Pin)
  {
    if (K230_I2C_SdaRead() != 0U)
    {
      k230_sda_rising_count++;
    }
    else
    {
      k230_sda_falling_count++;
    }
    if (k230_ignore_sda_edge != 0U)
    {
      k230_ignore_sda_edge = 0U;
      return;
    }
    if ((K230_I2C_SclRead() != 0U) && (K230_I2C_SdaRead() == 0U))
    {
      k230_start_count++;
      K230_I2C_ResetTransaction();
    }
    return;
  }

  if (gpio_pin == K230_I2C_SCL_Pin)
  {
    if (K230_I2C_SclRead() != 0U)
    {
      K230_I2C_OnSclRising();
    }
    else
    {
      K230_I2C_OnSclFalling();
    }
  }
}

void K230_I2C_Slave_Process(void)
{
  uint8_t buffer[K230_I2C_RX_BUFFER_SIZE + 1U];
  uint8_t length;
  uint32_t now = HAL_GetTick();

  if ((uint32_t)(now - k230_last_debug_tick) >= 1000U)
  {
    printf("K230 I2C DBG: SCL=%u SDA=%u SR=%lu SF=%lu DR=%lu DF=%lu START=%lu ADDR=%lu MATCH=%lu BYTE=%lu BAD=%lu PH=%u\r\n",
           (unsigned)K230_I2C_SclRead(),
           (unsigned)K230_I2C_SdaRead(),
           (unsigned long)k230_sda_rising_count,
           (unsigned long)k230_sda_falling_count,
           (unsigned long)k230_scl_rising_count,
           (unsigned long)k230_scl_falling_count,
           (unsigned long)k230_start_count,
           (unsigned long)k230_address_count,
           (unsigned long)k230_address_match_count,
           (unsigned long)k230_byte_count,
           (unsigned long)k230_invalid_frame_count,
           (unsigned)k230_phase);
    k230_last_debug_tick = now;
  }

  if (k230_pending == 0U)
  {
    return;
  }

  __disable_irq();
  length = k230_pending_length;
  memcpy(buffer, (const void *)k230_pending_buffer, length);
  k230_pending = 0U;
  __enable_irq();

  buffer[length] = '\0';
  {
    uint8_t accepted = Camera_Revice_ParseQrText((const char *)buffer) ? 1U : 0U;
    printf("K230 I2C RX: %s (%s)\r\n", (const char *)buffer,
           accepted != 0U ? "OK" : "INVALID");
  }
}
