#include "communication_config.h"
#include "debug_config.h"
#include "runtime_config.h"
#include "mission_config.h"
#include "rx_service.h"
#include "health_monitor.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Camera_revice.h"
#include "mission_parser.h"
#include <stdio.h>

#define CAMERA_REVICE_SYNC_0 0xA5U
#define CAMERA_REVICE_SYNC_1 0x5AU
#define CAMERA_REVICE_VERSION 0x01U
#define CAMERA_REVICE_HEADER_SIZE 6U
#define CAMERA_REVICE_TRAILER_SIZE 2U

/*
 * 摄像头通信层职责：
 * 1. UART7 DMA 接收并缓存字节；
 * 2. 在 RxTask 中按帧头、长度和 CRC16 组帧；
 * 3. 在控制任务应用完整消息，保存结果并交给区域动作执行器消费；
 * 4. 提供统一的模式/目标颜色发送接口。
 * 本文件不直接驱动底盘、机械臂或串口屏。
 */
static uint8_t camera_revice_dma_buffer[CAMERA_REVICE_DMA_BUFFER_SIZE]
  __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t camera_revice_rx_queue[CAMERA_REVICE_QUEUE_SIZE];
static uint32_t camera_rx_ticks[CAMERA_REVICE_QUEUE_SIZE] __attribute__((section(".rx_buffer")));
static uint32_t camera_rx_generations[CAMERA_REVICE_QUEUE_SIZE] __attribute__((section(".rx_buffer")));
static RxStream_t camera_stream = {
  .bytes = camera_revice_rx_queue, .ticks = camera_rx_ticks,
  .generations = camera_rx_generations, .capacity = CAMERA_REVICE_QUEUE_SIZE
};
static volatile uint32_t camera_generation;
static uint32_t camera_frame_generation;
static uint32_t camera_frame_tick;
static uint8_t camera_dispatch_type, camera_dispatch_sequence, camera_dispatch_length;
static uint8_t camera_dispatch_payload[CAMERA_REVICE_MAX_PAYLOAD_SIZE];
static uint32_t camera_dispatch_tick;
static volatile bool camera_decoder_reset;
static uint32_t camera_crc_errors;
static uint16_t camera_revice_dma_read_position;
static uint8_t camera_revice_tx_sequence;
static bool camera_revice_target_color_ack_waiting;
static bool camera_revice_target_color_ack_pending;
static uint8_t camera_revice_target_color_ack_sequence;
static uint8_t camera_revice_target_color_ack_status;
static bool camera_revice_set_mode_ack_waiting;
static bool camera_revice_set_mode_ack_pending;
static uint8_t camera_revice_set_mode_ack_sequence;
static uint8_t camera_revice_set_mode_ack_mode;
static uint8_t camera_revice_set_mode_ack_status;
static uint8_t camera_revice_parser_state;
static uint8_t camera_revice_message_type;
static uint8_t camera_revice_message_sequence;
static uint8_t camera_revice_payload_length;
static uint8_t camera_revice_payload_index;
static uint8_t camera_revice_payload[CAMERA_REVICE_MAX_PAYLOAD_SIZE];
static uint16_t camera_revice_received_crc;
static uint32_t camera_revice_last_speed_tick;
static uint8_t camera_revice_speed_sequence;
static bool camera_revice_ring_speed_paired;
static uint32_t camera_revice_last_position_tick;
static uint8_t camera_revice_last_error;
static volatile bool camera_revice_rx_recovery_pending;
static bool camera_revice_rx_recovery_attempted;
static uint32_t camera_revice_rx_recovery_tick;
static volatile uint32_t camera_revice_rx_error_code;
static volatile uint32_t camera_revice_rx_error_count;
static volatile uint32_t camera_revice_rx_bytes;
static uint32_t camera_revice_frames;
static uint32_t camera_revice_crc_errors;
static uint32_t camera_revice_qr_results;
static uint32_t camera_revice_qr_invalid;
static uint32_t camera_revice_diagnostic_tick;
static bool camera_revice_qr_diagnostic_active;
static bool camera_revice_qr_pending;
static bool camera_revice_grab_pending;

static Camera_Revice_QrTask_t camera_revice_qr_task;
static Camera_Revice_Speed_t camera_revice_speed;
static Camera_Revice_Position_t camera_revice_position;
static Camera_Revice_GrabReady_t camera_revice_grab_ready;
static Camera_Revice_RingResult_t camera_revice_ring_result;

typedef struct
{
  bool prepared;
  bool waiting;
  bool pending;
  uint8_t type;
  uint8_t sequence;
  uint8_t length;
  uint8_t payload[8];
  uint8_t status;
} Camera_Revice_ReliableCommand_t;

static Camera_Revice_ReliableCommand_t camera_revice_batch_start;
static Camera_Revice_ReliableCommand_t camera_revice_item_result;
static Camera_Revice_ReliableCommand_t camera_revice_batch_idle;
static uint16_t camera_revice_batch_session;
static uint8_t camera_revice_batch_index;
static uint8_t camera_revice_batch_color;
static uint32_t camera_revice_batch_position_tick;
static bool camera_revice_batch_position_seen;
static bool camera_revice_batch_grab_pending;
static Camera_Revice_Position_t camera_revice_batch_position;
static Camera_Revice_GrabReady_t camera_revice_batch_ready;

static bool Camera_Revice_Send(uint8_t type, const uint8_t *payload,
                               uint8_t length);

static uint16_t Camera_Revice_Crc16(const uint8_t *data, uint16_t length)
{
  uint16_t crc = 0xFFFFU;
  uint16_t i;
  uint8_t bit;

  for (i = 0U; i < length; i++)
  {
    crc ^= (uint16_t)data[i] << 8U;
    for (bit = 0U; bit < 8U; bit++)
    {
      crc = (crc & 0x8000U) != 0U ? (uint16_t)((crc << 1U) ^ 0x1021U)
                                  : (uint16_t)(crc << 1U);
    }
  }
  return crc;
}

static uint16_t Camera_Revice_Read_Le16(const uint8_t *data)
{
  return (uint16_t)data[0] | ((uint16_t)data[1] << 8U);
}

static int16_t Camera_Revice_Read_LeI16(const uint8_t *data)
{
  return (int16_t)Camera_Revice_Read_Le16(data);
}

static void Camera_Revice_Queue_Push(uint8_t byte)
{
  RxStream_Push(&camera_stream, byte, HAL_GetTick(), camera_generation);
}

static void Camera_Revice_Copy_Dma_Data(uint16_t size)
{
  if (size == 0U || size > CAMERA_REVICE_DMA_BUFFER_SIZE) return;
  uint16_t count;
  if (size == CAMERA_REVICE_DMA_BUFFER_SIZE && camera_revice_dma_read_position == size &&
      HAL_UARTEx_GetRxEventType(&huart7) == HAL_UART_RXEVENT_TC)
    count = CAMERA_REVICE_DMA_BUFFER_SIZE;
  else if (size >= camera_revice_dma_read_position) count = (uint16_t)(size - camera_revice_dma_read_position);
  else count = (uint16_t)(CAMERA_REVICE_DMA_BUFFER_SIZE - camera_revice_dma_read_position + size);
  uint16_t index = (uint16_t)(camera_revice_dma_read_position % CAMERA_REVICE_DMA_BUFFER_SIZE);
  while (count-- != 0U)
  {
    Camera_Revice_Queue_Push(camera_revice_dma_buffer[index]);
    camera_revice_rx_bytes++;
    index = (uint16_t)((index + 1U) % CAMERA_REVICE_DMA_BUFFER_SIZE);
  }
  camera_revice_dma_read_position = size;
}

void Camera_Revice_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
  /* 中断只搬运数据，避免在中断中执行复杂解析或运动控制。 */
  if (huart != &huart7) return;
  Camera_Revice_Copy_Dma_Data(size);
  /* UART7 RX DMA is configured as circular.  ReceiveToIdle_DMA keeps the
   * transfer running after an IDLE event, so retain the cursor and let the
   * next callback copy the newly written range. */
}

void Camera_Revice_ErrorCallback(UART_HandleTypeDef *huart)
{
  /* 区域动作执行器可通过 GetLastError() 发现通信异常并执行停车/复位。 */
  if (huart == &huart7)
  {
    camera_revice_last_error = 1U;
    camera_revice_rx_error_code = huart->ErrorCode;
    camera_revice_rx_error_count++;
    HealthMonitor_LinkError(RX_PORT_CAMERA, huart->ErrorCode);
    camera_revice_rx_recovery_pending = true;
  }
}

/* HAL stops RX DMA after UART errors. Sending SET_MODE again alone cannot
 * restore reception. Recover only in the control loop; preserve parsed QR
 * and command ACK caches, but discard incomplete bytes from the broken RX. */
void Camera_Revice_RequestRxRecovery(void)
{
  camera_revice_rx_recovery_pending = true;
}

static void Camera_Revice_RecoverRx(void)
{
  uint32_t now = HAL_GetTick();
  HAL_StatusTypeDef status;

  if (huart7.RxState != HAL_UART_STATE_BUSY_RX)
    camera_revice_rx_recovery_pending = true;
  if (!camera_revice_rx_recovery_pending ||
      (camera_revice_rx_recovery_attempted &&
       (uint32_t)(now - camera_revice_rx_recovery_tick) < CAMERA_REVICE_RX_RETRY_MS))
    return;
  camera_revice_rx_recovery_attempted = true;
  camera_revice_rx_recovery_tick = now;
  status = HAL_UART_AbortReceive(&huart7);
  if (status == HAL_OK && huart7.hdmarx != NULL &&
      huart7.hdmarx->State != HAL_DMA_STATE_READY)
    status = HAL_DMA_Init(huart7.hdmarx);
  if (status == HAL_OK)
  {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    camera_revice_dma_read_position = 0U;
    RxStream_Reset(&camera_stream);
    camera_decoder_reset = true;
    camera_revice_rx_recovery_pending = false;
    __HAL_UART_CLEAR_PEFLAG(&huart7);
    __HAL_UART_CLEAR_FEFLAG(&huart7);
    __HAL_UART_CLEAR_NEFLAG(&huart7);
    __HAL_UART_CLEAR_OREFLAG(&huart7);
    __HAL_UART_CLEAR_IDLEFLAG(&huart7);
    __HAL_UART_SEND_REQ(&huart7, UART_RXDATA_FLUSH_REQUEST);
    __set_PRIMASK(primask);
    status = HAL_UARTEx_ReceiveToIdle_DMA(&huart7, camera_revice_dma_buffer,
                                          CAMERA_REVICE_DMA_BUFFER_SIZE);
  }
  if (status != HAL_OK || huart7.RxState != HAL_UART_STATE_BUSY_RX)
    camera_revice_rx_recovery_pending = true;
  else if (huart7.hdmarx != NULL)
    __HAL_DMA_DISABLE_IT(huart7.hdmarx, DMA_IT_HT);
  HealthMonitor_LinkRecovery(RX_PORT_CAMERA, !camera_revice_rx_recovery_pending, camera_revice_rx_error_code);
  RxService_Notify(RX_PORT_CAMERA);
  if (!camera_revice_rx_recovery_pending ||
      (uint32_t)(now - camera_revice_diagnostic_tick) >= CAMERA_REVICE_DIAGNOSTIC_INTERVAL_MS)
  {
    camera_revice_diagnostic_tick = now;
    printf("[CAM RX] error=0x%08lX errors=%lu recover=%s hal=%u\r\n",
           (unsigned long)camera_revice_rx_error_code,
           (unsigned long)camera_revice_rx_error_count,
           camera_revice_rx_recovery_pending ? "retry" : "ok", (unsigned)status);
  }
}

static void Camera_Revice_Dispatch(void)
{
  const uint8_t *p = camera_dispatch_payload;
  camera_revice_frames++;
  camera_revice_last_error = 0U;
  if ((camera_dispatch_type == CAMERA_REVICE_MSG_ACK) &&
      (camera_dispatch_length == 3U))
  {
    Camera_Revice_ReliableCommand_t *commands[] = {
      &camera_revice_batch_start, &camera_revice_item_result, &camera_revice_batch_idle
    };
    uint8_t i;
    for (i = 0U; i < 3U; ++i)
    {
      Camera_Revice_ReliableCommand_t *command = commands[i];
      if (command->prepared && command->waiting && p[0] == command->type &&
          p[1] == command->sequence)
      {
        command->status = p[2]; command->pending = true; command->waiting = false;
      }
    }
    if ((camera_dispatch_payload[0] == CAMERA_REVICE_MSG_TARGET_COLOR) &&
        camera_revice_target_color_ack_waiting &&
        (camera_dispatch_payload[1] == camera_revice_target_color_ack_sequence))
    {
      camera_revice_target_color_ack_status = camera_dispatch_payload[2];
      camera_revice_target_color_ack_pending = true;
      camera_revice_target_color_ack_waiting = false;
    }
    if ((camera_dispatch_payload[0] == CAMERA_REVICE_MSG_SET_MODE) &&
        camera_revice_set_mode_ack_waiting &&
        (camera_dispatch_payload[1] == camera_revice_set_mode_ack_sequence))
    {
      camera_revice_set_mode_ack_status = camera_dispatch_payload[2];
      camera_revice_set_mode_ack_pending = true;
      camera_revice_set_mode_ack_waiting = false;
      if (camera_revice_qr_diagnostic_active)
        printf("[CAM QR] mode_ack mode=%u status=%u seq=%u\r\n",
               camera_revice_set_mode_ack_mode, camera_revice_set_mode_ack_status,
               camera_revice_set_mode_ack_sequence);
    }
    return;
  }

  if (camera_dispatch_type == CAMERA_REVICE_MSG_BATCH_POSITION ||
      camera_dispatch_type == CAMERA_REVICE_MSG_BATCH_GRAB_READY)
  {
    bool position = camera_dispatch_type == CAMERA_REVICE_MSG_BATCH_POSITION;
    if (camera_dispatch_length != (position ? 11U : 14U) ||
        p[0] != 1U || camera_revice_batch_session == 0U ||
        Camera_Revice_Read_Le16(&p[1]) != camera_revice_batch_session ||
        p[3] != camera_revice_batch_index || p[3] > 2U || p[4] > 1U)
    {
      return;
    }
    if (position)
    {
      if (p[9] > 100U) return;
      camera_revice_batch_position.valid = p[4];
      camera_revice_batch_position.x_error_mm = Camera_Revice_Read_LeI16(&p[5]);
      camera_revice_batch_position.y_error_mm = Camera_Revice_Read_LeI16(&p[7]);
      camera_revice_batch_position.confidence = p[9];
      camera_revice_batch_position.flags = p[10];
      camera_revice_batch_position_tick = camera_dispatch_tick;
      camera_revice_batch_position_seen = true;
    }
    else
    {
      if (p[5] != camera_revice_batch_color || p[12] > 100U) return;
      camera_revice_batch_ready.valid = p[4]; camera_revice_batch_ready.color = p[5];
      camera_revice_batch_ready.distance_mm = Camera_Revice_Read_Le16(&p[6]);
      camera_revice_batch_ready.ex_px = Camera_Revice_Read_LeI16(&p[8]);
      camera_revice_batch_ready.ey_px = Camera_Revice_Read_LeI16(&p[10]);
      camera_revice_batch_ready.confidence = p[12]; camera_revice_batch_ready.flags = p[13];
      camera_revice_batch_grab_pending = true;
    }
    return;
  }

  /* 三圆环结果：valid + 三组 int16 XY + confidence + stability(0.1 pixel)。 */
  if ((camera_dispatch_type == CAMERA_REVICE_MSG_RING_RESULT) &&
      (camera_dispatch_length == 16U))
  {
    uint8_t i;
    if (p[0] > 1U || p[13] > 100U) return;
    camera_revice_ring_result.valid = p[0] != 0U;
    for (i = 0U; i < 3U; ++i)
    {
      camera_revice_ring_result.x_px[i] = Camera_Revice_Read_LeI16(&p[1U + i * 4U]);
      camera_revice_ring_result.y_px[i] = Camera_Revice_Read_LeI16(&p[3U + i * 4U]);
    }
    camera_revice_ring_result.confidence = p[13];
    camera_revice_ring_result.stability_01px = Camera_Revice_Read_Le16(&p[14]);
    camera_revice_ring_result.tick = camera_dispatch_tick;
    return;
  }

  /* QR payload: 颜色1[3] + 圆环1[3] + 颜色2[3] + 圆环2[3]。 */
  if ((camera_dispatch_type == CAMERA_REVICE_MSG_QR_RESULT) && (camera_dispatch_length == 12U))
  {
    Camera_Revice_QrTask_t task;
    bool task_valid;

    memcpy(task.color_batch1, &p[0], 3U);
    memcpy(task.position_batch1, &p[3], 3U);
    memcpy(task.color_batch2, &p[6], 3U);
    memcpy(task.position_batch2, &p[9], 3U);
    task_valid = MissionTask_IsValid(&task);
    camera_revice_qr_results++;
    if (task_valid)
    {
      camera_revice_qr_task = task;
      camera_revice_qr_pending = true;
    }
    else
    {
      camera_revice_qr_pending = false;
      camera_revice_last_error = 4U;
      camera_revice_qr_invalid++;
    }

    /* 摄像头会等待 ACK；非法任务返回失败且不写入任务缓存。 */
    {
      uint8_t ack[3];
      ack[0] = CAMERA_REVICE_MSG_QR_RESULT;
      ack[1] = camera_dispatch_sequence;
      ack[2] = task_valid ? 0U : 1U;
      bool ack_sent = Camera_Revice_Send(CAMERA_REVICE_MSG_ACK, ack, 3U);
      printf("[CAM QR] result seq=%u valid=%u ack_tx=%u\r\n",
             camera_dispatch_sequence, task_valid ? 1U : 0U,
             ack_sent ? 1U : 0U);
    }
  }
  else if (camera_dispatch_type == CAMERA_REVICE_MSG_QR_RESULT)
  {
    camera_revice_qr_invalid++;
    camera_revice_last_error = 4U;
    printf("[CAM QR] invalid_length=%u expected=12\r\n", camera_dispatch_length);
  }
  /* 物块识别时，摄像头连续发送底盘微调速度。 */
  else if ((camera_dispatch_type == CAMERA_REVICE_MSG_CHASSIS_SPEED) && (camera_dispatch_length == 9U))
  {
    camera_revice_speed.valid = p[0];
    camera_revice_speed.vx_mm_s = Camera_Revice_Read_LeI16(&p[1]);
    camera_revice_speed.vy_mm_s = Camera_Revice_Read_LeI16(&p[3]);
    camera_revice_speed.vw_mrad_s = Camera_Revice_Read_LeI16(&p[5]);
    camera_revice_speed.confidence = p[7];
    camera_revice_speed.flags = p[8];
    camera_revice_last_speed_tick = camera_dispatch_tick;
    camera_revice_speed_sequence = camera_dispatch_sequence;
    camera_revice_ring_speed_paired = false;
  }
  /* 位置误差 payload：valid + x_error + y_error + confidence + flags。 */
  else if ((camera_dispatch_type == CAMERA_REVICE_MSG_CHASSIS_POSITION) &&
           (camera_dispatch_length == 7U))
  {
    camera_revice_position.valid = p[0];
    camera_revice_position.x_error_mm = Camera_Revice_Read_LeI16(&p[1]);
    camera_revice_position.y_error_mm = Camera_Revice_Read_LeI16(&p[3]);
    camera_revice_position.confidence = p[5];
    camera_revice_position.flags = p[6];
    camera_revice_last_position_tick = camera_dispatch_tick;
    camera_revice_ring_speed_paired =
        (uint8_t)(camera_revice_speed_sequence + 1U) == camera_dispatch_sequence;
  }
  /* 摄像头判断位置合适后发送 GRAB_READY，区域动作执行器读取后执行夹取。 */
  else if ((camera_dispatch_type == CAMERA_REVICE_MSG_GRAB_READY) && (camera_dispatch_length == 10U))
  {
    camera_revice_grab_ready.valid = p[0];
    camera_revice_grab_ready.color = p[1];
    camera_revice_grab_ready.distance_mm = Camera_Revice_Read_Le16(&p[2]);
    camera_revice_grab_ready.ex_px = Camera_Revice_Read_LeI16(&p[4]);
    camera_revice_grab_ready.ey_px = Camera_Revice_Read_LeI16(&p[6]);
    camera_revice_grab_ready.confidence = p[8];
    camera_revice_grab_ready.flags = p[9];
    camera_revice_grab_pending = true;
  }
}

static void Camera_Revice_Parse_Byte(uint8_t byte)
{
  /* 解析顺序：A5 5A -> version -> type -> length -> sequence -> payload -> CRC16。 */
  switch (camera_revice_parser_state)
  {
    case 0U: camera_revice_parser_state = byte == CAMERA_REVICE_SYNC_0 ? 1U : 0U; break;
    case 1U: camera_revice_parser_state = byte == CAMERA_REVICE_SYNC_1 ? 2U : 0U; break;
    case 2U: camera_revice_parser_state = byte == CAMERA_REVICE_VERSION ? 3U : 0U; break;
    case 3U: camera_revice_message_type = byte; camera_revice_parser_state = 4U; break;
    case 4U:
      camera_revice_payload_length = byte;
      camera_revice_parser_state = byte <= CAMERA_REVICE_MAX_PAYLOAD_SIZE ? 5U : 0U;
      break;
    case 5U:
      camera_revice_message_sequence = byte;
      camera_revice_payload_index = 0U;
      camera_revice_parser_state = camera_revice_payload_length == 0U ? 7U : 6U;
      break;
    case 6U:
      camera_revice_payload[camera_revice_payload_index++] = byte;
      if (camera_revice_payload_index >= camera_revice_payload_length) camera_revice_parser_state = 7U;
      break;
    case 7U: camera_revice_received_crc = byte; camera_revice_parser_state = 8U; break;
    case 8U:
    {
      uint8_t data[4U + CAMERA_REVICE_MAX_PAYLOAD_SIZE];
      uint16_t crc;
      data[0] = CAMERA_REVICE_VERSION; data[1] = camera_revice_message_type; data[2] = camera_revice_payload_length; data[3] = camera_revice_message_sequence;
      memcpy(&data[4], camera_revice_payload, camera_revice_payload_length);
      crc = Camera_Revice_Crc16(data, (uint16_t)(4U + camera_revice_payload_length));
      camera_revice_received_crc |= (uint16_t)byte << 8U;
      camera_revice_parser_state = 0U;
      if (crc == camera_revice_received_crc)
      {
        HealthMonitor_LinkFrame(RX_PORT_CAMERA, camera_frame_tick);
        RxFrame_t frame = {0};
        frame.type = camera_revice_message_type;
        frame.sequence = camera_revice_message_sequence;
        frame.length = camera_revice_payload_length;
        frame.tick = camera_frame_tick;
        frame.generation = camera_frame_generation;
        memcpy(frame.payload, camera_revice_payload, frame.length);
        (void)RxService_PostFrame(RX_PORT_CAMERA, &frame);
      }
      else camera_crc_errors++;
      break;
    }
    default: camera_revice_parser_state = 0U; break;
  }
}

void Camera_Revice_Start(void)
{
  HAL_StatusTypeDef rx_status;
  Camera_Revice_EndPickBatch();
  /* 上电时清掉上一次任务和事件，防止自动流程误读旧二维码。 */
  RxStream_Reset(&camera_stream);
  camera_revice_dma_read_position = 0U;
  camera_stream.dropped_bytes = 0U;
  memset(&camera_revice_ring_result, 0, sizeof(camera_revice_ring_result));
  camera_revice_rx_recovery_pending = false;
  camera_revice_rx_recovery_attempted = false;
  camera_revice_rx_error_code = 0U; camera_revice_rx_error_count = 0U;
  camera_revice_rx_bytes = 0U; camera_revice_frames = 0U;
  camera_revice_crc_errors = 0U; camera_revice_qr_results = 0U;
  camera_revice_qr_invalid = 0U;
  camera_revice_qr_diagnostic_active = false;
  camera_revice_diagnostic_tick = HAL_GetTick();
  camera_revice_tx_sequence = 0U; camera_revice_parser_state = 0U; camera_revice_last_error = 0U;
  camera_revice_ring_speed_paired = false;
  camera_revice_speed_sequence = 0U;
  camera_revice_target_color_ack_waiting = false;
  camera_revice_target_color_ack_pending = false;
  camera_revice_target_color_ack_sequence = 0U;
  camera_revice_target_color_ack_status = 0U;
  camera_revice_set_mode_ack_waiting = false;
  camera_revice_set_mode_ack_pending = false;
  camera_revice_set_mode_ack_sequence = 0U;
  camera_revice_set_mode_ack_mode = 0U;
  camera_revice_set_mode_ack_status = 0U;
  camera_revice_last_speed_tick = HAL_GetTick(); camera_revice_last_position_tick = HAL_GetTick(); camera_revice_qr_pending = false; camera_revice_grab_pending = false;
  memset(&camera_revice_qr_task, 0, sizeof(camera_revice_qr_task)); memset(&camera_revice_speed, 0, sizeof(camera_revice_speed)); memset(&camera_revice_position, 0, sizeof(camera_revice_position)); memset(&camera_revice_grab_ready, 0, sizeof(camera_revice_grab_ready));
  rx_status = HAL_UARTEx_ReceiveToIdle_DMA(&huart7, camera_revice_dma_buffer, CAMERA_REVICE_DMA_BUFFER_SIZE);
  if (rx_status != HAL_OK)
  {
    camera_revice_rx_recovery_pending = true;
    printf("[CAM RX] initial_start_failed hal=%u\r\n", (unsigned)rx_status);
  }
  if (huart7.hdmarx != NULL) __HAL_DMA_DISABLE_IT(huart7.hdmarx, DMA_IT_HT);
}

void Camera_Revice_Process(void)
{
  Camera_Revice_RecoverRx();
  if (!RxService_IsStarted()) (void)Camera_Revice_ReceiveProcess(RX_TASK_BYTES_PER_PORT);
  RxFrame_t frame;
  if (RxService_TakeOverflow(RX_PORT_CAMERA)) camera_revice_last_error = 3U;
  for (unsigned count = 0U; count < RX_CONTROL_FRAMES_PER_PORT &&
       RxService_TakeFrame(RX_PORT_CAMERA, &frame); ++count)
  {
    /* ACK 按命令/序号匹配；清理观测缓存不应丢弃仍在等待的命令应答。 */
    if (frame.type != CAMERA_REVICE_MSG_ACK && frame.generation != camera_generation) continue;
    bool observation = frame.type != CAMERA_REVICE_MSG_ACK && frame.type != CAMERA_REVICE_MSG_QR_RESULT;
    /* 保留区域原有时效：圆环运动门禁仍在 GetRingSpeed 中检查 250 ms，
     * 普通原料观测沿用原料停车阈值，不能在传输层额外收紧。 */
    if (observation && (uint32_t)(HAL_GetTick() - frame.tick) > MISSION_RAW_POSITION_STOP_TIMEOUT_MS) continue;
    camera_dispatch_type = frame.type;
    camera_dispatch_sequence = frame.sequence;
    camera_dispatch_length = (uint8_t)frame.length;
    camera_dispatch_tick = frame.tick;
    memcpy(camera_dispatch_payload, frame.payload, frame.length);
    Camera_Revice_Dispatch();
  }
  camera_revice_crc_errors = camera_crc_errors;
  if (camera_revice_qr_diagnostic_active &&
      (uint32_t)(HAL_GetTick() - camera_revice_diagnostic_tick) >= CAMERA_REVICE_DIAGNOSTIC_INTERVAL_MS)
  {
    camera_revice_diagnostic_tick = HAL_GetTick();
    printf("[CAM QR] rx=%lu frames=%lu crc_bad=%lu qr=%lu invalid=%lu pending=%u mode_ack_wait=%u rx_state=%lu overflow=%lu\r\n",
           (unsigned long)camera_revice_rx_bytes, (unsigned long)camera_revice_frames,
           (unsigned long)camera_revice_crc_errors, (unsigned long)camera_revice_qr_results,
           (unsigned long)camera_revice_qr_invalid, camera_revice_qr_pending ? 1U : 0U,
           camera_revice_set_mode_ack_waiting ? 1U : 0U,
           (unsigned long)huart7.RxState, (unsigned long)camera_stream.dropped_bytes);
  }
}

bool Camera_Revice_ParseQrText(const char *text)
{
  MissionTask_t parsed_task;

  if (MissionTask_ParseQrText(text, &parsed_task))
  {
    camera_revice_qr_task = parsed_task;
    camera_revice_qr_pending = true;
    return true;
  }

  Camera_Revice_QrTask_t task;
  uint8_t digits[12];
  uint8_t i;
  uint8_t digit_index = 0U;
  /* 允许 "156+123+516+231"，也允许不带 '+' 的连续12位数字。 */
  if (text == NULL) return false;
  for (i = 0U; text[i] != '\0'; i++)
  {
    if (text[i] == '+') continue;
    if ((text[i] < '0') || (text[i] > '9') || (digit_index >= 12U)) return false;
    digits[digit_index++] = (uint8_t)(text[i] - '0');
  }
  if (digit_index != 12U) return false;
  memcpy(task.color_batch1, &digits[0], 3U); memcpy(task.position_batch1, &digits[3], 3U); memcpy(task.color_batch2, &digits[6], 3U); memcpy(task.position_batch2, &digits[9], 3U);
  for (i = 0U; i < 3U; i++)
  {
    if ((task.color_batch1[i] < 1U) || (task.color_batch1[i] > 6U) || (task.color_batch2[i] < 1U) || (task.color_batch2[i] > 6U) || (task.position_batch1[i] < 1U) || (task.position_batch1[i] > 3U) || (task.position_batch2[i] < 1U) || (task.position_batch2[i] > 3U)) return false;
  }
  camera_revice_qr_task = task; camera_revice_qr_pending = true; return true;
}

/* Take 接口读取一次即清除事件，避免同一二维码/夹取通知被重复执行。 */
bool Camera_Revice_TakeQrTask(Camera_Revice_QrTask_t *task) { if ((task == NULL) || !camera_revice_qr_pending) return false; *task = camera_revice_qr_task; camera_revice_qr_pending = false; return true; }
void Camera_Revice_ClearQrTask(void) { camera_generation++; camera_revice_qr_pending = false; memset(&camera_revice_qr_task, 0, sizeof(camera_revice_qr_task)); }
bool Camera_Revice_TakeGrabReady(Camera_Revice_GrabReady_t *ready) { if ((ready == NULL) || !camera_revice_grab_pending) return false; *ready = camera_revice_grab_ready; camera_revice_grab_pending = false; return true; }
void Camera_Revice_ClearGrabReady(void) { camera_generation++; camera_revice_grab_pending = false; }
void Camera_Revice_ClearPosition(void)
{
  camera_generation++;
  camera_revice_ring_speed_paired = false;
  camera_revice_position.valid = 0U;
  camera_revice_position.x_error_mm = 0;
  camera_revice_position.y_error_mm = 0;
  camera_revice_position.confidence = 0U;
  camera_revice_position.flags = 0U;
  camera_revice_last_position_tick = HAL_GetTick();
}
bool Camera_Revice_GetSpeed(Camera_Revice_Speed_t *speed) { if (speed == NULL) return false; *speed = camera_revice_speed; return true; }
bool Camera_Revice_GetRingSpeed(const Camera_Revice_Position_t *position,
                               Camera_Revice_Speed_t *speed)
{
  if (speed == NULL) return false;
  memset(speed, 0, sizeof(*speed));
  if (position == NULL || !position->valid || position->confidence < 80U ||
      !(position->flags & CAMERA_REVICE_RING_FLAG_STAGED) ||
      !camera_revice_ring_speed_paired || !camera_revice_speed.valid ||
      camera_revice_speed.confidence < 80U ||
      camera_revice_speed.flags != position->flags ||
      Camera_Revice_PositionTimedOut(CAMERA_REVICE_RING_MOTION_TIMEOUT_MS) ||
      Camera_Revice_SpeedTimedOut(CAMERA_REVICE_RING_MOTION_TIMEOUT_MS) ||
      camera_revice_speed.vx_mm_s < -CAMERA_REVICE_RING_MAX_LINEAR_MM_S ||
      camera_revice_speed.vx_mm_s > CAMERA_REVICE_RING_MAX_LINEAR_MM_S ||
      camera_revice_speed.vy_mm_s < -CAMERA_REVICE_RING_MAX_LINEAR_MM_S ||
      camera_revice_speed.vy_mm_s > CAMERA_REVICE_RING_MAX_LINEAR_MM_S ||
      camera_revice_speed.vw_mrad_s < -CAMERA_REVICE_RING_MAX_ANGULAR_MRAD_S ||
      camera_revice_speed.vw_mrad_s > CAMERA_REVICE_RING_MAX_ANGULAR_MRAD_S)
  {
    return false;
  }
  if ((position->flags & 1U) &&
      (camera_revice_speed.vx_mm_s || camera_revice_speed.vy_mm_s ||
       camera_revice_speed.vw_mrad_s)) return false;
  *speed = camera_revice_speed;
  return true;
}
bool Camera_Revice_SpeedTimedOut(uint32_t timeout_ms) { return (uint32_t)(HAL_GetTick() - camera_revice_last_speed_tick) > timeout_ms; }
bool Camera_Revice_GetPosition(Camera_Revice_Position_t *position) { if (position == NULL) return false; *position = camera_revice_position; return true; }
bool Camera_Revice_TakePosition(Camera_Revice_Position_t *position) { return Camera_Revice_GetPosition(position); }
bool Camera_Revice_GetRingResult(Camera_Revice_RingResult_t *result)
{
  if (result == NULL) return false;
  *result = camera_revice_ring_result;
  return result->valid;
}
bool Camera_Revice_PositionTimedOut(uint32_t timeout_ms) { return (uint32_t)(HAL_GetTick() - camera_revice_last_position_tick) > timeout_ms; }
bool Camera_Revice_PositionWarnTimedOut(uint32_t timeout_ms) { return Camera_Revice_PositionTimedOut(timeout_ms); }
bool Camera_Revice_PositionRetryTimedOut(uint32_t timeout_ms) { return Camera_Revice_PositionTimedOut(timeout_ms); }
bool Camera_Revice_GetLastError(uint8_t *error_code) { if (error_code == NULL) return false; *error_code = camera_revice_last_error; return true; }
uint32_t Camera_Revice_GetQueueOverflowCount(void) { return camera_stream.dropped_bytes; }

static bool Camera_Revice_SendSequence(uint8_t type, const uint8_t *payload,
                                      uint8_t length, uint8_t sequence)
{
  uint8_t frame[CAMERA_REVICE_HEADER_SIZE + CAMERA_REVICE_MAX_PAYLOAD_SIZE + CAMERA_REVICE_TRAILER_SIZE];
  uint16_t crc;
  uint8_t i;
  /* 下位机发送帧统一使用同一 CRC，摄像头可按 sequence 匹配应答。 */
  if ((payload == NULL) && (length != 0U)) return false;
  frame[0] = CAMERA_REVICE_SYNC_0; frame[1] = CAMERA_REVICE_SYNC_1; frame[2] = CAMERA_REVICE_VERSION; frame[3] = type; frame[4] = length; frame[5] = sequence;
  for (i = 0U; i < length; i++) frame[CAMERA_REVICE_HEADER_SIZE + i] = payload[i];
  crc = Camera_Revice_Crc16(&frame[2], (uint16_t)(4U + length));
  frame[CAMERA_REVICE_HEADER_SIZE + length] = (uint8_t)crc; frame[CAMERA_REVICE_HEADER_SIZE + length + 1U] = (uint8_t)(crc >> 8U);
  return HAL_UART_Transmit(&huart7, frame, (uint16_t)(CAMERA_REVICE_HEADER_SIZE + length + CAMERA_REVICE_TRAILER_SIZE), CAMERA_REVICE_UART_TIMEOUT_MS) == HAL_OK;
}

static bool Camera_Revice_Send(uint8_t type, const uint8_t *payload, uint8_t length)
{
  return Camera_Revice_SendSequence(type, payload, length, camera_revice_tx_sequence++);
}

static void Camera_Revice_PrepareReliable(Camera_Revice_ReliableCommand_t *command,
                                         uint8_t type, const uint8_t *payload, uint8_t length)
{
  if (command->prepared && command->type == type && command->length == length &&
      memcmp(command->payload, payload, length) == 0) return;
  memset(command, 0, sizeof(*command)); command->prepared = true;
  command->type = type; command->sequence = camera_revice_tx_sequence++;
  command->length = length; memcpy(command->payload, payload, length);
}

static bool Camera_Revice_SendReliable(Camera_Revice_ReliableCommand_t *command)
{
  bool sent;
  if (!command->prepared) return false;
  /* Arm ACK matching before UART transmit; a fast response may arrive inside it. */
  command->waiting = true;
  sent = Camera_Revice_SendSequence(command->type, command->payload,
                                   command->length, command->sequence);
  if (!sent) command->waiting = false;
  return sent;
}

static bool Camera_Revice_TakeReliableAck(Camera_Revice_ReliableCommand_t *command,
                                         uint8_t *status)
{
  if (status == NULL || !command->pending) return false;
  *status = command->status; command->pending = false; return true;
}

void Camera_Revice_EndPickBatch(void)
{
  camera_generation++;
  camera_revice_batch_session = 0U; camera_revice_batch_position_seen = false;
  camera_revice_batch_grab_pending = false;
  memset(&camera_revice_batch_start, 0, sizeof(camera_revice_batch_start));
  memset(&camera_revice_item_result, 0, sizeof(camera_revice_item_result));
  memset(&camera_revice_batch_idle, 0, sizeof(camera_revice_batch_idle));
}

bool Camera_Revice_SelectBatchItem(uint16_t session, uint8_t index, uint8_t color)
{
  if (!session || session != camera_revice_batch_session || index > 2U ||
      color < 1U || color > 6U) return false;
  camera_generation++;
  camera_revice_batch_index = index; camera_revice_batch_color = color;
  camera_revice_batch_position_tick = HAL_GetTick();
  camera_revice_batch_position_seen = false; camera_revice_batch_grab_pending = false;
  memset(&camera_revice_batch_position, 0, sizeof(camera_revice_batch_position));
  memset(&camera_revice_batch_ready, 0, sizeof(camera_revice_batch_ready));
  return true;
}

bool Camera_Revice_PreparePickBatch(uint16_t session, uint8_t batch, const uint8_t colors[3])
{
  uint8_t p[8]; uint8_t i;
  if (!session || !colors || batch < 1U || batch > 2U) return false;
  for (i = 0U; i < 3U; ++i) if (colors[i] < 1U || colors[i] > 6U) return false;
  Camera_Revice_EndPickBatch(); camera_revice_batch_session = session;
  p[0] = 1U; p[1] = (uint8_t)session; p[2] = (uint8_t)(session >> 8U);
  p[3] = batch; p[4] = 3U; memcpy(&p[5], colors, 3U);
  Camera_Revice_PrepareReliable(&camera_revice_batch_start, CAMERA_REVICE_MSG_PICK_BATCH_START, p, 8U);
  return Camera_Revice_SelectBatchItem(session, 0U, colors[0]);
}

bool Camera_Revice_SendPickBatchStart(void) { return Camera_Revice_SendReliable(&camera_revice_batch_start); }
bool Camera_Revice_TakePickBatchStartAck(uint8_t *status) { return Camera_Revice_TakeReliableAck(&camera_revice_batch_start, status); }
bool Camera_Revice_SendPickItemResult(uint16_t session, uint8_t index, uint8_t result)
{
  uint8_t p[5] = {1U, (uint8_t)session, (uint8_t)(session >> 8U), index, result};
  if (!session || session != camera_revice_batch_session || index > 2U || result > 1U) return false;
  Camera_Revice_PrepareReliable(&camera_revice_item_result, CAMERA_REVICE_MSG_PICK_ITEM_RESULT, p, 5U);
  return Camera_Revice_SendReliable(&camera_revice_item_result);
}
bool Camera_Revice_TakePickItemResultAck(uint8_t *status) { return Camera_Revice_TakeReliableAck(&camera_revice_item_result, status); }
bool Camera_Revice_SendPickBatchIdle(void)
{
  const uint8_t mode = 0U;
  Camera_Revice_PrepareReliable(&camera_revice_batch_idle, CAMERA_REVICE_MSG_SET_MODE, &mode, 1U);
  return Camera_Revice_SendReliable(&camera_revice_batch_idle);
}
bool Camera_Revice_TakePickBatchIdleAck(uint8_t *status) { return Camera_Revice_TakeReliableAck(&camera_revice_batch_idle, status); }
bool Camera_Revice_GetBatchPosition(Camera_Revice_Position_t *position)
{
  if (!position || !camera_revice_batch_session || !camera_revice_batch_position_seen) return false;
  *position = camera_revice_batch_position; return true;
}
bool Camera_Revice_TakeBatchGrabReady(Camera_Revice_GrabReady_t *ready)
{
  if (!ready || !camera_revice_batch_session || !camera_revice_batch_grab_pending) return false;
  *ready = camera_revice_batch_ready; camera_revice_batch_grab_pending = false; return true;
}
bool Camera_Revice_BatchPositionTimedOut(uint32_t timeout_ms)
{
  return (uint32_t)(HAL_GetTick() - camera_revice_batch_position_tick) >= timeout_ms;
}

bool Camera_Revice_SendSetMode(uint8_t mode)
{
  camera_generation++;
  bool sent;

  if (mode == 1U && !camera_revice_qr_diagnostic_active)
  {
    camera_revice_diagnostic_tick = HAL_GetTick();
    printf("[CAM QR] request_mode=1\r\n");
  }
  camera_revice_qr_diagnostic_active = mode == 1U;

  camera_revice_set_mode_ack_pending = false;
  camera_revice_set_mode_ack_waiting = true;
  camera_revice_set_mode_ack_mode = mode;
  camera_revice_set_mode_ack_sequence = camera_revice_tx_sequence;
  sent = Camera_Revice_Send(CAMERA_REVICE_MSG_SET_MODE, &mode, 1U);
  if (!sent)
  {
    camera_revice_set_mode_ack_waiting = false;
  }
  return sent;
}

bool Camera_Revice_TakeSetModeAck(uint8_t *mode, uint8_t *status)
{
  if ((mode == NULL) || (status == NULL) || !camera_revice_set_mode_ack_pending)
  {
    return false;
  }
  *mode = camera_revice_set_mode_ack_mode;
  *status = camera_revice_set_mode_ack_status;
  camera_revice_set_mode_ack_pending = false;
  return true;
}
bool Camera_Revice_SendTargetColor(uint8_t color)
{
  bool sent;

  /* 在发送前锁定本次序号，避免摄像头快速回复 ACK 时错过匹配窗口。 */
  camera_revice_target_color_ack_pending = false;
  camera_revice_target_color_ack_waiting = true;
  camera_revice_target_color_ack_sequence = camera_revice_tx_sequence;
  sent = Camera_Revice_Send(CAMERA_REVICE_MSG_TARGET_COLOR, &color, 1U);
  if (!sent) camera_revice_target_color_ack_waiting = false;
  return sent;
}
bool Camera_Revice_TakeTargetColorAck(uint8_t *status)
{
  if ((status == NULL) || !camera_revice_target_color_ack_pending) return false;
  *status = camera_revice_target_color_ack_status;
  camera_revice_target_color_ack_pending = false;
  return true;
}
bool Camera_Revice_SendReset(void) { return Camera_Revice_Send(CAMERA_REVICE_MSG_RESET, NULL, 0U); }

/* 解帧拥有独立状态，不读写当前业务模式、批次或 ACK 等待状态。 */
bool Camera_Revice_ReceiveProcess(uint16_t budget)
{
  if (camera_revice_rx_recovery_pending) return false;
  uint8_t byte;
  uint32_t tick, generation;
  taskENTER_CRITICAL();
  bool reset = camera_decoder_reset;
  camera_decoder_reset = false;
  taskEXIT_CRITICAL();
  if (RxStream_RecoverOverflow(&camera_stream)) reset = true;
  if (reset) camera_revice_parser_state = 0U;
  while (budget-- != 0U && !camera_revice_rx_recovery_pending && RxStream_Pop(&camera_stream, &byte, &tick, &generation))
  {
    if (camera_revice_parser_state != 0U && generation != camera_frame_generation)
      camera_revice_parser_state = 0U;
    if (camera_revice_parser_state == 0U) camera_frame_generation = generation;
    camera_frame_tick = tick;
    Camera_Revice_Parse_Byte(byte);
  }
  return RxStream_HasData(&camera_stream);
}
