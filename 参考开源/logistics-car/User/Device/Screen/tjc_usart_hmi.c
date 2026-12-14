#include "communication_config.h"
#include "tjc_usart_hmi.h"

#define TJC_HMI_BUTTON_FRAME_HEAD   0xA5U
#define TJC_HMI_BUTTON_FRAME_TYPE   0x01U
#define TJC_HMI_BUTTON_FORWARD     0x01U
#define TJC_HMI_BUTTON_BACKWARD    0x02U
#define TJC_HMI_BUTTON_FRAME_TAIL  0x5AU

/* UART10 接收状态：等待帧头、类型、按键编号和帧尾。 */
typedef enum
{
  TJC_HMI_RX_WAIT_HEAD = 0U,
  TJC_HMI_RX_WAIT_TYPE,
  TJC_HMI_RX_WAIT_BUTTON,
  TJC_HMI_RX_WAIT_BUTTON1_TAIL,
  TJC_HMI_RX_WAIT_BUTTON2_TAIL
} tjc_hmi_rx_state_t;

static uint8_t tjc_hmi_rx_byte;
static tjc_hmi_rx_state_t tjc_hmi_rx_state;
static char tjc_hmi_ascii_buffer[TJC_HMI_ASCII_BUFFER_SIZE];
static uint8_t tjc_hmi_ascii_length;
static volatile bool tjc_hmi_button1_pending;
static volatile bool tjc_hmi_button2_pending;

static bool TJC_HMI_Is_Number_Command(const char *command)
{
  uint8_t index;

  if ((command == NULL) || (strlen(command) != 15U))
  {
    return false;
  }

  for (index = 0U; index < 15U; index++)
  {
    if ((index == 3U) || (index == 7U) || (index == 11U))
    {
      if (command[index] != '+')
      {
        return false;
      }
    }
    else if ((command[index] < '0') || (command[index] > '9'))
    {
      return false;
    }
  }

  return true;
}

static bool TJC_HMI_Send_Text(const char *object_name, const char *text)
{
  static const uint8_t suffix[] = {0xFFU, 0xFFU, 0xFFU};
  char prefix[32];
  size_t object_length;
  uint16_t prefix_length;

  if ((object_name == NULL) || (text == NULL))
  {
    return false;
  }

  object_length = strlen(object_name);
  if ((object_length == 0U) || (object_length + 6U >= sizeof(prefix)))
  {
    return false;
  }

  memcpy(prefix, object_name, object_length);
  memcpy(&prefix[object_length], ".txt=\"", 6U);
  prefix_length = (uint16_t)(object_length + 6U);

  if (HAL_UART_Transmit(&huart10, (uint8_t *)prefix, prefix_length,
                        TJC_HMI_TX_TIMEOUT_MS) != HAL_OK)
  {
    return false;
  }

  if (HAL_UART_Transmit(&huart10, (uint8_t *)text, (uint16_t)strlen(text),
                        TJC_HMI_TX_TIMEOUT_MS) != HAL_OK)
  {
    return false;
  }

  if (HAL_UART_Transmit(&huart10, (uint8_t *)"\"", 1U,
                        TJC_HMI_TX_TIMEOUT_MS) != HAL_OK)
  {
    return false;
  }

  return HAL_UART_Transmit(&huart10, (uint8_t *)suffix, sizeof(suffix),
                           TJC_HMI_TX_TIMEOUT_MS) == HAL_OK;
}

static void TJC_HMI_Consume_Ascii_Byte(uint8_t byte)
{
  if ((byte == '\r') || (byte == '\n') || (byte == 0xFFU) ||
      (byte < 0x20U) || (byte > 0x7EU))
  {
    tjc_hmi_ascii_length = 0U;
    tjc_hmi_ascii_buffer[0] = '\0';
    return;
  }

  if (tjc_hmi_ascii_length < (TJC_HMI_ASCII_BUFFER_SIZE - 1U))
  {
    tjc_hmi_ascii_buffer[tjc_hmi_ascii_length++] = (char)byte;
    tjc_hmi_ascii_buffer[tjc_hmi_ascii_length] = '\0';
  }

  /* 调试通道直接发送字符 1/2 时，也视为按键一/二事件。 */
  if (strcmp(tjc_hmi_ascii_buffer, "1") == 0)
  {
    tjc_hmi_button1_pending = true;
    tjc_hmi_ascii_length = 0U;
    tjc_hmi_ascii_buffer[0] = '\0';
  }
  else if (strcmp(tjc_hmi_ascii_buffer, "2") == 0)
  {
    tjc_hmi_button2_pending = true;
    tjc_hmi_ascii_length = 0U;
    tjc_hmi_ascii_buffer[0] = '\0';
  }

  if (tjc_hmi_ascii_length >= (TJC_HMI_ASCII_BUFFER_SIZE - 1U))
  {
    tjc_hmi_ascii_length = 0U;
    tjc_hmi_ascii_buffer[0] = '\0';
  }
}

void TJC_HMI_Start(void)
{
  tjc_hmi_rx_state = TJC_HMI_RX_WAIT_HEAD;
  tjc_hmi_ascii_length = 0U;
  tjc_hmi_ascii_buffer[0] = '\0';
  tjc_hmi_button1_pending = false;
  tjc_hmi_button2_pending = false;
  (void)HAL_UART_Receive_IT(&huart10, &tjc_hmi_rx_byte, 1U);
}

void TJC_HMI_RxCpltCallback(void)
{
  TJC_HMI_Consume_Ascii_Byte(tjc_hmi_rx_byte);

  switch (tjc_hmi_rx_state)
  {
    case TJC_HMI_RX_WAIT_HEAD:
      tjc_hmi_rx_state = (tjc_hmi_rx_byte == TJC_HMI_BUTTON_FRAME_HEAD)
                           ? TJC_HMI_RX_WAIT_TYPE : TJC_HMI_RX_WAIT_HEAD;
      break;

    case TJC_HMI_RX_WAIT_TYPE:
      tjc_hmi_rx_state = (tjc_hmi_rx_byte == TJC_HMI_BUTTON_FRAME_TYPE)
                           ? TJC_HMI_RX_WAIT_BUTTON : TJC_HMI_RX_WAIT_HEAD;
      break;

    case TJC_HMI_RX_WAIT_BUTTON:
      if (tjc_hmi_rx_byte == TJC_HMI_BUTTON_FORWARD)
      {
        tjc_hmi_rx_state = TJC_HMI_RX_WAIT_BUTTON1_TAIL;
      }
      else if (tjc_hmi_rx_byte == TJC_HMI_BUTTON_BACKWARD)
      {
        tjc_hmi_rx_state = TJC_HMI_RX_WAIT_BUTTON2_TAIL;
      }
      else
      {
        tjc_hmi_rx_state = TJC_HMI_RX_WAIT_HEAD;
      }
      break;

    case TJC_HMI_RX_WAIT_BUTTON1_TAIL:
      if (tjc_hmi_rx_byte == TJC_HMI_BUTTON_FRAME_TAIL)
      {
        tjc_hmi_button1_pending = true;
      }
      tjc_hmi_rx_state = TJC_HMI_RX_WAIT_HEAD;
      break;

    case TJC_HMI_RX_WAIT_BUTTON2_TAIL:
      if (tjc_hmi_rx_byte == TJC_HMI_BUTTON_FRAME_TAIL)
      {
        tjc_hmi_button2_pending = true;
      }
      tjc_hmi_rx_state = TJC_HMI_RX_WAIT_HEAD;
      break;

    default:
      tjc_hmi_rx_state = TJC_HMI_RX_WAIT_HEAD;
      break;
  }

  (void)HAL_UART_Receive_IT(&huart10, &tjc_hmi_rx_byte, 1U);
}

bool TJC_HMI_Take_Button1_Event(void)
{
  bool pending = tjc_hmi_button1_pending;
  tjc_hmi_button1_pending = false;
  return pending;
}

bool TJC_HMI_Take_Button2_Event(void)
{
  bool pending = tjc_hmi_button2_pending;
  tjc_hmi_button2_pending = false;
  return pending;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart10)
  {
    TJC_HMI_RxCpltCallback();
  }
}

bool TJC_HMI_Handle_Debug_Command(const char *command)
{
  return TJC_HMI_Is_Number_Command(command) &&
         TJC_HMI_Send_Text("t0", command);
}

bool TJC_HMI_Show_Qr_Text(const char *text)
{
  return TJC_HMI_Handle_Debug_Command(text);
}
