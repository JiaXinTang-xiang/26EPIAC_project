#include "communication_config.h"
#include "debug_config.h"
#include "runtime_config.h"
#include "rx_service.h"
#include "health_monitor.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Emm_Transport.h"
#include <stdio.h>
/*============================== EMM 固定协议和总线拓扑 ==============================*/
#define EMM_TRANSPORT_FEEDBACK_FRAME_SIZE 31U
#define EMM_TRANSPORT_MOTOR_COUNT 6U
#define EMM_TRANSPORT_CHASSIS_MOTOR_COUNT 4U

/* UART8、UART9 分别使用独立发送缓存，避免异步 DMA 发送期间源数据被覆盖。 */
static uint8_t uart8_tx_buffer[EMM_TRANSPORT_BUFFER_SIZE]
    __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t uart9_tx_buffer[EMM_TRANSPORT_BUFFER_SIZE]
    __attribute__((section(".dma_buffer"), aligned(32)));

/* 循环 DMA 持续接收，RxTask 组帧，控制任务应用完整反馈。 */
static uint8_t uart8_rx_dma_buffer[EMM_TRANSPORT_RX_DMA_SIZE]
    __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t uart9_rx_dma_buffer[EMM_TRANSPORT_RX_DMA_SIZE]
    __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t uart8_rx_queue[EMM_TRANSPORT_RX_QUEUE_SIZE];
static uint8_t uart9_rx_queue[EMM_TRANSPORT_RX_QUEUE_SIZE];
static uint32_t uart8_rx_ticks[EMM_TRANSPORT_RX_QUEUE_SIZE] __attribute__((section(".rx_buffer")));
static uint32_t uart9_rx_ticks[EMM_TRANSPORT_RX_QUEUE_SIZE] __attribute__((section(".rx_buffer")));
static RxStream_t motor_streams[2] = {
  {.bytes = uart8_rx_queue, .ticks = uart8_rx_ticks, .capacity = EMM_TRANSPORT_RX_QUEUE_SIZE},
  {.bytes = uart9_rx_queue, .ticks = uart9_rx_ticks, .capacity = EMM_TRANSPORT_RX_QUEUE_SIZE}
};
static volatile bool motor_decoder_reset[2];
static uint8_t motor_decode_frames[2][EMM_TRANSPORT_FEEDBACK_FRAME_SIZE];
static uint8_t motor_decode_lengths[2];
static uint16_t uart8_rx_dma_read_position;
static uint16_t uart9_rx_dma_read_position;

/* 两条 UART 各自保存正在拼接的帧，解析成功后按电机地址更新反馈缓存。 */
static Emm_Motor_Feedback_t emm_motor_feedback[EMM_TRANSPORT_MOTOR_COUNT];
static uint32_t emm_motor_feedback_taken_sequence[EMM_TRANSPORT_MOTOR_COUNT];
static Emm_Motor_Response_t emm_motor_response[EMM_TRANSPORT_MOTOR_COUNT];
static uint32_t emm_motor_response_taken_sequence[EMM_TRANSPORT_MOTOR_COUNT];
static Emm_Transport_Stats_t emm_transport_stats;
static bool emm_position_poll_enabled;
static bool emm_position_poll_waiting;
static uint8_t emm_position_poll_waiting_motor_id;
static uint8_t emm_position_poll_next_motor_id;
static uint16_t emm_position_poll_interval_ms;
static uint16_t emm_position_poll_response_timeout_ms;
static uint32_t emm_position_poll_request_tick;
static uint32_t emm_position_poll_last_send_tick;
typedef struct
{
  volatile bool pending;
  volatile uint32_t error_code;
  volatile uint32_t error_count;
  volatile uint32_t error_tick;
  uint32_t last_attempt_tick;
  uint32_t last_log_tick;
  bool attempted;
  bool logged;
} Emm_Rx_Recovery_t;
static Emm_Rx_Recovery_t uart8_rx_recovery;
static Emm_Rx_Recovery_t uart9_rx_recovery;
static volatile bool emm_transport_initialized;

/*====================================================命令发送功能====================================================*/
/**
 * @brief 等待指定 UART 的发送状态就绪。
 * @param huart 要检查的 UART 句柄。
 * @return UART 在规定时间内就绪时返回 true，超时返回 false。
 */
static bool Emm_Transport_WaitReady(UART_HandleTypeDef *huart)
{
  uint32_t start_tick = HAL_GetTick();

  while ((huart->gState != HAL_UART_STATE_READY) &&
         ((uint32_t)(HAL_GetTick() - start_tick) < EMM_TRANSPORT_READY_TIMEOUT_MS))
  {
  }

  return huart->gState == HAL_UART_STATE_READY;
}

/**
 * @brief 确保 UART 可以开始下一次发送。
 * @param huart 要检查的 UART 句柄。
 * @return UART 最终恢复就绪时返回 true，否则返回 false。
 *
 * 若首次等待超时，则终止可能残留的发送任务，再重新等待一次。
 */
static bool Emm_Transport_EnsureReady(UART_HandleTypeDef *huart)
{
  if (Emm_Transport_WaitReady(huart))
  {
    return true;
  }

  (void)HAL_UART_AbortTransmit(huart);
  return Emm_Transport_WaitReady(huart);
}

/**
 * @brief 使用阻塞方式发送一条电机命令。
 * @param huart 发送命令所使用的 UART。
 * @param data 待发送的命令数据。
 * @param length 待发送的字节数。
 * @return 发送成功时返回 true。
 */
static bool Emm_Transport_SendBlocking(UART_HandleTypeDef *huart,
                                       const uint8_t *data,
                                       uint16_t length)
{
  if (!Emm_Transport_EnsureReady(huart))
  {
    return false;
  }

  return HAL_UART_Transmit(huart, (uint8_t *)data, length,
                           EMM_TRANSPORT_READY_TIMEOUT_MS) == HAL_OK;
}

/**
 * @brief 使用独立 DMA 缓冲区发送，DMA 启动失败时回退到阻塞发送。
 * @param huart 发送命令所使用的 UART。
 * @param tx_buffer 该 UART DMA 专用的发送缓冲区。
 * @param data 待发送的命令数据。
 * @param length 待发送的字节数。
 * @return DMA 或阻塞发送成功时返回 true。
 */
static bool Emm_Transport_SendDma(UART_HandleTypeDef *huart,
                                  uint8_t *tx_buffer,
                                  const uint8_t *data,
                                  uint16_t length)
{
  if (!Emm_Transport_EnsureReady(huart))
  {
    return false;
  }

  /* DMA 为异步发送，必须复制到该 UART 的独立缓存中。 */
  memcpy(tx_buffer, data, length);

  if (HAL_UART_Transmit_DMA(huart, tx_buffer, length) == HAL_OK)
  {
    return true;
  }

  (void)HAL_UART_AbortTransmit(huart);
  return HAL_UART_Transmit(huart, (uint8_t *)data, length,
                           EMM_TRANSPORT_READY_TIMEOUT_MS) == HAL_OK;
}

/**
 * @brief 避开上一条位置查询的串口返回窗口，防止其他电机同时应答。
 */
static void Emm_Transport_Wait_Position_Response_Guard(void)
{
  while (emm_position_poll_waiting &&
         ((uint32_t)(HAL_GetTick() - emm_position_poll_request_tick) <
          EMM_TRANSPORT_POSITION_RESPONSE_GUARD_MS))
  {
  }
}

/**
 * @brief 根据电机地址选择 UART8、UART9，或同时向两条总线广播命令。
 * @param data 命令缓冲区，第 0 字节为电机地址。
 * @param length 命令字节数。
 * @return 目标发送通道全部发送成功时返回 true。
 */
bool Emm_Transport_Send(const uint8_t *data, uint16_t length)
{
  uint8_t motor_id;
  bool uart8_ok;
  bool uart9_ok;

  if ((data == NULL) || (length == 0U) ||
      (length > EMM_TRANSPORT_BUFFER_SIZE))
  {
    return false;
  }

  motor_id = data[0];
  if (motor_id <= EMM_TRANSPORT_CHASSIS_MOTOR_COUNT)
  {
    Emm_Transport_Wait_Position_Response_Guard();
  }

  if (motor_id == 0U)
  {
    /* 地址 0 为广播地址，需要同时发送到两条电机总线。 */
    uart8_ok = Emm_Transport_SendDma(&huart8, uart8_tx_buffer, data, length);
    uart9_ok = Emm_Transport_SendDma(&huart9, uart9_tx_buffer, data, length);
    return uart8_ok && uart9_ok;
  }
  else if (motor_id <= 4U)
  {
    /* 电机 1~4 接在 UART8。 */
    return Emm_Transport_SendDma(&huart8, uart8_tx_buffer, data, length);
  }
  else if (motor_id <= 6U)
  {
    /* 电机 5~6 接在 UART9。 */
    return Emm_Transport_SendBlocking(&huart9, data, length);
  }

  return false;
}

/**
 * @brief 判断两条电机 UART 发送通道是否都已就绪。
 * @return UART8、UART9 均为空闲状态时返回 true。
 */
bool Emm_Transport_AllReady(void)
{
  return (huart8.gState == HAL_UART_STATE_READY) && (huart9.gState == HAL_UART_STATE_READY);
}

/*==================================================反馈数据接收功能==================================================*/
/**
 * @brief 向软件环形队列写入一个接收字节。
 * @param queue 环形队列缓冲区。
 * @param head 队列写入下标。
 * @param tail 队列读取下标。
 * @param byte 待写入的字节。
 *
 * 队列满时丢弃新字节，避免中断回调阻塞等待主循环。
 */
static void Emm_Transport_Copy_Dma_Data(
    UART_HandleTypeDef *huart,
    uint8_t *dma_buffer,
    uint16_t *read_position,
    RxStream_t *stream,
    uint16_t size)
{
  uint16_t read_index;
  uint16_t available;

  if ((size == 0U) || (size > EMM_TRANSPORT_RX_DMA_SIZE))
  {
    return;
  }

  /* 保留 HAL 的 1..256 写入位置：TC(256) 后的 IDLE(256) 不是新数据。
   * 连续两次 TC(256) 则代表真实的新一圈，不能误丢弃。 */
  if ((size == EMM_TRANSPORT_RX_DMA_SIZE) && (*read_position == size) &&
      (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_TC))
  {
    available = EMM_TRANSPORT_RX_DMA_SIZE;
  }
  else if (size >= *read_position)
  {
    available = (uint16_t)(size - *read_position);
  }
  else
  {
    available = (uint16_t)(EMM_TRANSPORT_RX_DMA_SIZE - *read_position +
                           size);
  }

  read_index = (uint16_t)(*read_position % EMM_TRANSPORT_RX_DMA_SIZE);
  while (available > 0U)
  {
    uint32_t before = stream->dropped_bytes;
    RxStream_Push(stream, dma_buffer[read_index], HAL_GetTick(), 0U);
    emm_transport_stats.queue_overflow_count += stream->dropped_bytes - before;
    emm_transport_stats.rx_byte_count++;
    read_index = (uint16_t)((read_index + 1U) % EMM_TRANSPORT_RX_DMA_SIZE);
    available--;
  }
  *read_position = size;
}

/**
 * @brief 清除热复位期间可能积累的 UART 接收错误和残留字节。
 */
static void Emm_Transport_Reset_Uart_Rx(UART_HandleTypeDef *huart)
{
  __HAL_UART_CLEAR_PEFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  __HAL_UART_CLEAR_OREFLAG(huart);
  __HAL_UART_CLEAR_IDLEFLAG(huart);
  __HAL_UART_SEND_REQ(huart, UART_RXDATA_FLUSH_REQUEST);
}

static void Emm_Transport_Clear_Rx_State(bool uart8)
{
  if (uart8)
  {
    RxStream_Reset(&motor_streams[0]);
    motor_decoder_reset[0] = true;
    uart8_rx_dma_read_position = 0U;
  }
  else
  {
    RxStream_Reset(&motor_streams[1]);
    motor_decoder_reset[1] = true;
    uart9_rx_dma_read_position = 0U;
  }
}

void Emm_Transport_RequestRxRecovery(bool uart8)
{
  if (!emm_transport_initialized) return;
  if (uart8) uart8_rx_recovery.pending = true;
  else uart9_rx_recovery.pending = true;
}

static void Emm_Transport_Recover_Rx(bool uart8)
{
  UART_HandleTypeDef *huart = uart8 ? &huart8 : &huart9;
  uint8_t *buffer = uart8 ? uart8_rx_dma_buffer : uart9_rx_dma_buffer;
  Emm_Rx_Recovery_t *recovery = uart8 ? &uart8_rx_recovery : &uart9_rx_recovery;
  uint32_t now = HAL_GetTick();
  uint32_t primask;
  HAL_StatusTypeDef status;

  if (!emm_transport_initialized)
  {
    return;
  }
  /* HAL 错误回调通常已经结束 RX；兼顾未触发回调的启动失败/停止。 */
  if (huart->RxState != HAL_UART_STATE_BUSY_RX)
  {
    recovery->pending = true;
  }
  if (!recovery->pending ||
      (recovery->attempted &&
       ((uint32_t)(now - recovery->last_attempt_tick) < EMM_TRANSPORT_RX_RECOVERY_RETRY_MS)))
  {
    return;
  }
  recovery->attempted = true;
  recovery->last_attempt_tick = now;
  /* 只中止接收，不影响正在发送的底盘停车/机械臂命令。
   * TX DMA 错误也可能结束 RX 状态但留下 RX DMA stream，必须先清理它。 */
  status = HAL_UART_AbortReceive(huart);
  /* HAL 的 DMA abort 超时会留下 ERROR handle，下一次 UART abort 因
   * DMAR 已清零而不再处理它。沿用该 RX DMA 的原配置重新初始化；HAL
   * 会先等待 stream 真正停止，失败仍走限频重试，绝不直接伪造 READY。 */
  if ((status == HAL_OK) && (huart->hdmarx != NULL) &&
      (huart->hdmarx->State != HAL_DMA_STATE_READY))
  {
    status = HAL_DMA_Init(huart->hdmarx);
  }
  if (status == HAL_OK)
  {
    primask = __get_PRIMASK();
    __disable_irq();
    Emm_Transport_Clear_Rx_State(uart8);
    /* 在重新使能 DMA 前清掉旧请求；重启中再次报错会保留新的 pending。 */
    recovery->pending = false;
    if (uart8)
    {
      emm_position_poll_waiting = false;
      emm_position_poll_waiting_motor_id = 0U;
    }
    Emm_Transport_Reset_Uart_Rx(huart);
    __set_PRIMASK(primask);
    status = HAL_UARTEx_ReceiveToIdle_DMA(huart, buffer, EMM_TRANSPORT_RX_DMA_SIZE);
  }
  if ((status == HAL_OK) && !recovery->pending &&
      (huart->RxState == HAL_UART_STATE_BUSY_RX))
  {
    if (huart->hdmarx != NULL)
    {
      __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
    }
    if (uart8) emm_transport_stats.uart8_recovery_count++;
    else emm_transport_stats.uart9_recovery_count++;
  }
  else
  {
    recovery->pending = true;
    if (uart8) emm_transport_stats.uart8_recovery_fail_count++;
    else emm_transport_stats.uart9_recovery_fail_count++;
  }
  HealthMonitor_LinkRecovery(uart8 ? RX_PORT_MOTOR8 : RX_PORT_MOTOR9, !recovery->pending, recovery->error_code);
  RxService_Notify(uart8 ? RX_PORT_MOTOR8 : RX_PORT_MOTOR9);
  /* 仅控制任务输出，持续异常每条总线最多一秒一行。真实错误码保留在统计中。 */
  if (!recovery->logged ||
      ((uint32_t)(now - recovery->last_log_tick) >= EMM_TRANSPORT_RX_LOG_INTERVAL_MS))
  {
    uint32_t error_code, error_count, error_tick;
    recovery->logged = true;
    recovery->last_log_tick = now;
    primask = __get_PRIMASK();
    __disable_irq();
    error_code = recovery->error_code;
    error_count = recovery->error_count;
    error_tick = recovery->error_tick;
    __set_PRIMASK(primask);
    printf("[EMM RX] UART%u error=0x%08lX errors=%lu error_tick=%lu recover=%s hal=%u tick=%lu\r\n",
           uart8 ? 8U : 9U,
           (unsigned long)error_code,
           (unsigned long)error_count,
           (unsigned long)error_tick,
           recovery->pending ? "retry" : "ok",
           (unsigned)status, (unsigned long)now);
  }
}

/**
 * @brief 初始化两条电机接收通道，并清空历史反馈缓存。
 * @return UART8、UART9 的 DMA 接收均启动成功时返回 true。
 */
bool Emm_Transport_Init(void)
{
  HAL_StatusTypeDef uart8_status;
  HAL_StatusTypeDef uart9_status;

  emm_transport_initialized = false;
  RxStream_Reset(&motor_streams[0]);
  RxStream_Reset(&motor_streams[1]);
  uart8_rx_dma_read_position = 0U;
  uart9_rx_dma_read_position = 0U;
  memset(emm_motor_feedback, 0, sizeof(emm_motor_feedback));
  memset(emm_motor_feedback_taken_sequence, 0,
         sizeof(emm_motor_feedback_taken_sequence));
  memset(emm_motor_response, 0, sizeof(emm_motor_response));
  memset(emm_motor_response_taken_sequence, 0,
         sizeof(emm_motor_response_taken_sequence));
  memset(&emm_transport_stats, 0, sizeof(emm_transport_stats));
  emm_position_poll_enabled = false;
  emm_position_poll_waiting = false;
  emm_position_poll_waiting_motor_id = 0U;
  emm_position_poll_next_motor_id = 1U;
  emm_position_poll_interval_ms = 0U;
  emm_position_poll_response_timeout_ms = 0U;
  emm_position_poll_request_tick = 0U;
  emm_position_poll_last_send_tick = 0U;
  memset(&uart8_rx_recovery, 0, sizeof(uart8_rx_recovery));
  memset(&uart9_rx_recovery, 0, sizeof(uart9_rx_recovery));
  emm_transport_initialized = true;

  Emm_Transport_Reset_Uart_Rx(&huart8);
  Emm_Transport_Reset_Uart_Rx(&huart9);
  uart8_status = HAL_UARTEx_ReceiveToIdle_DMA(&huart8, uart8_rx_dma_buffer, EMM_TRANSPORT_RX_DMA_SIZE);
  uart9_status = HAL_UARTEx_ReceiveToIdle_DMA(&huart9, uart9_rx_dma_buffer, EMM_TRANSPORT_RX_DMA_SIZE);
  if (uart8_status != HAL_OK) uart8_rx_recovery.pending = true;
  if (uart9_status != HAL_OK) uart9_rx_recovery.pending = true;

  /* 只使用空闲事件和传输完成事件，减少无用的半传输回调。 */
  if (huart8.hdmarx != NULL)
  {
    __HAL_DMA_DISABLE_IT(huart8.hdmarx, DMA_IT_HT);
  }
  if (huart9.hdmarx != NULL)
  {
    __HAL_DMA_DISABLE_IT(huart9.hdmarx, DMA_IT_HT);
  }

  return (uart8_status == HAL_OK) && (uart9_status == HAL_OK);
}

void Emm_Transport_ErrorCallback(UART_HandleTypeDef *huart)
{
  Emm_Rx_Recovery_t *recovery;
  if (!emm_transport_initialized) return;
  if (huart == &huart8) recovery = &uart8_rx_recovery;
  else if (huart == &huart9) recovery = &uart9_rx_recovery;
  else return;
  recovery->error_code = huart->ErrorCode;
  recovery->error_tick = HAL_GetTick();
  recovery->error_count++;
  HealthMonitor_LinkError(huart == &huart8 ? RX_PORT_MOTOR8 : RX_PORT_MOTOR9, huart->ErrorCode);
  recovery->pending = true;
}

/**
 * @brief 处理 UART8/UART9 的空闲接收回调。
 * @param huart 产生回调的 UART 句柄。
 * @param size DMA 当前写入位置。
 *
 * 此函数在中断上下文中只搬运数据，不直接执行反馈帧解析。
 */
void Emm_Transport_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
  if ((huart == &huart8) && !uart8_rx_recovery.pending)
  {
    Emm_Transport_Copy_Dma_Data(huart, uart8_rx_dma_buffer,
                                &uart8_rx_dma_read_position,
                                &motor_streams[0],
                                size);
  }
  else if ((huart == &huart9) && !uart9_rx_recovery.pending)
  {
    Emm_Transport_Copy_Dma_Data(huart, uart9_rx_dma_buffer,
                                &uart9_rx_dma_read_position,
                                &motor_streams[1],
                                size);
  }
}

/*==================================================反馈帧解析功能==================================================*/
/**
 * @brief 从数据帧中读取一个大端序无符号 16 位数。
 * @param data 数值最高字节的地址。
 * @return 转换后的 16 位数值。
 */
static uint16_t Emm_Transport_Read_U16(const uint8_t *data)
{
  return (uint16_t)(((uint16_t)data[0] << 8U) | data[1]);
}

/**
 * @brief 读取 EMM 帧中的“符号字节+大端数值”格式数据。
 * @param sign 符号字节地址，0 表示正数，1 表示负数。
 * @param magnitude 数值最高字节的地址。
 * @param magnitude_length 数值部分的字节数，可为 2 或 4。
 * @return 转换后的有符号数值。
 */
static int64_t Emm_Transport_Read_Signed(const uint8_t *sign,
                                         const uint8_t *magnitude,
                                         uint8_t magnitude_length)
{
  uint32_t value = 0U;
  uint8_t index;

  for (index = 0U; index < magnitude_length; index++)
  {
    value = (value << 8U) | magnitude[index];
  }

  return (*sign == 0U) ? (int64_t)value : -(int64_t)value;
}

/**
 * @brief 判断一个字节是否为电机通用应答状态。
 */
static bool Emm_Transport_Is_Response_Status(uint8_t status)
{
  return (status == 0x02U) || (status == 0x12U) ||
         (status == 0x22U) || (status == 0xE2U) ||
         (status == 0xEEU) || (status == 0x9FU);
}

/**
 * @brief 根据已收到的帧头判断完整帧长度。
 * @return 0 表示还需继续接收，0xFF 表示当前帧头无效。
 */
static uint8_t Emm_Transport_Get_Expected_Frame_Length(const uint8_t *frame,
                                                       uint8_t frame_length)
{
  if (frame_length < 3U)
  {
    return 0U;
  }

  if (Emm_Transport_Is_Response_Status(frame[2]))
  {
    return 4U;
  }

  if (frame[1] == 0x36U)
  {
    return (frame[2] <= 1U) ? 8U : 0xFFU;
  }

  if (frame[1] == 0x43U)
  {
    return (frame[2] == EMM_TRANSPORT_FEEDBACK_FRAME_SIZE)
               ? EMM_TRANSPORT_FEEDBACK_FRAME_SIZE
               : 0xFFU;
  }

  if ((frame[1] == 0x11U) && (frame[2] == 0x6BU))
  {
    return 3U;
  }

  return 0xFFU;
}

/**
 * @brief 解析 0x36 电机实时位置响应。
 */
static bool Emm_Transport_Parse_Position_Frame(const uint8_t *data,
                                                uint16_t length,
                                                Emm_Motor_Feedback_t *feedback)
{
  if ((data == NULL) || (feedback == NULL) || (length != 8U) ||
      (data[0] == 0U) || (data[0] > EMM_TRANSPORT_MOTOR_COUNT) ||
      (data[1] != 0x36U) || (data[2] > 1U) || (data[7] != 0x6BU))
  {
    return false;
  }

  *feedback = emm_motor_feedback[data[0] - 1U];
  feedback->motor_id = data[0];
  feedback->position_counts = Emm_Transport_Read_Signed(&data[2], &data[3], 4U);
  feedback->update_tick = HAL_GetTick();
  feedback->sequence++;
  feedback->valid = true;
  return true;
}

/**
 * @brief 从候选帧头部丢弃指定数量的字节。
 */
static void Emm_Transport_Drop_Frame_Bytes(uint8_t *frame,
                                           uint8_t *frame_length,
                                           uint8_t drop_length)
{
  if (drop_length >= *frame_length)
  {
    *frame_length = 0U;
    return;
  }

  memmove(frame, &frame[drop_length], (size_t)(*frame_length - drop_length));
  *frame_length = (uint8_t)(*frame_length - drop_length);
}

/**
 * @brief 保存一条通过校验的四字节控制应答。
 */
static void Emm_Transport_Store_Response(const uint8_t *frame, uint32_t receive_tick)
{
  Emm_Motor_Response_t *response = &emm_motor_response[frame[0] - 1U];

  response->motor_id = frame[0];
  response->function_code = frame[1];
  response->status = frame[2];
  response->update_tick = receive_tick;
  response->sequence++;
  response->valid = true;
}

static void Emm_Transport_Complete_Position_Poll(uint8_t motor_id, uint32_t receive_tick)
{
  if (emm_position_poll_waiting &&
      (motor_id == emm_position_poll_waiting_motor_id) &&
      (int32_t)(receive_tick - emm_position_poll_request_tick) >= 0)
  {
    emm_position_poll_waiting = false;
    emm_position_poll_waiting_motor_id = 0U;
  }
}

/**
 * @brief 校验并解析一帧 EMM 0x43 系统状态响应。
 * @param data 完整的 31 字节响应帧。
 * @param length data 中的字节数。
 * @param feedback 用于保存解析结果的反馈结构体。
 * @return 帧头、符号字节和结束字节均正确时返回 true。
 */
bool Emm_Transport_Parse_Feedback_Frame(const uint8_t *data,
                                        uint16_t length,
                                        Emm_Motor_Feedback_t *feedback)
{
  if ((data == NULL) || (feedback == NULL) ||
      (length != EMM_TRANSPORT_FEEDBACK_FRAME_SIZE) ||
      (data[0] == 0U) || (data[0] > EMM_TRANSPORT_MOTOR_COUNT) ||
      (data[1] != 0x43U) || (data[2] != 0x1FU) ||
      (data[3] != 0x09U) || (data[10] > 1U) || (data[15] > 1U) ||
      (data[18] > 1U) || (data[23] > 1U) || (data[30] != 0x6BU))
  {
    return false;
  }

  memset(feedback, 0, sizeof(*feedback));
  feedback->motor_id = data[0];
  feedback->bus_voltage_mv = Emm_Transport_Read_U16(&data[4]);
  feedback->phase_current_ma = Emm_Transport_Read_U16(&data[6]);
  feedback->linear_encoder_value = Emm_Transport_Read_U16(&data[8]);
  feedback->target_position_counts =
      Emm_Transport_Read_Signed(&data[10], &data[11], 4U);
  feedback->velocity_rpm =
      (int32_t)Emm_Transport_Read_Signed(&data[15], &data[16], 2U);
  feedback->position_counts =
      Emm_Transport_Read_Signed(&data[18], &data[19], 4U);
  feedback->position_error_counts =
      Emm_Transport_Read_Signed(&data[23], &data[24], 4U);
  feedback->homing_status = data[28];
  feedback->motor_status = data[29];
  feedback->update_tick = HAL_GetTick();
  feedback->valid = true;
  return true;
}

/* 仅控制任务应用完整帧；无需再次逐字节扫描或共享解帧状态。 */
static void Emm_Transport_ApplyFrame(const RxFrame_t *message)
{
  const uint8_t *frame = message->payload;
  uint16_t length = message->length;
  Emm_Motor_Feedback_t feedback;
  if (length == EMM_TRANSPORT_FEEDBACK_FRAME_SIZE &&
      Emm_Transport_Parse_Feedback_Frame(frame, length, &feedback))
  {
    feedback.update_tick = message->tick;
    feedback.sequence = emm_motor_feedback[feedback.motor_id - 1U].sequence + 1U;
    emm_motor_feedback[feedback.motor_id - 1U] = feedback;
    emm_transport_stats.system_state_frame_count++;
  }
  else if (length == 8U &&
           Emm_Transport_Parse_Position_Frame(frame, length, &feedback))
  {
    feedback.update_tick = message->tick;
    emm_motor_feedback[feedback.motor_id - 1U] = feedback;
    emm_transport_stats.position_frame_count++;
    Emm_Transport_Complete_Position_Poll(feedback.motor_id, message->tick);
  }
  else if (length == 4U && frame[0] >= 1U &&
           frame[0] <= EMM_TRANSPORT_MOTOR_COUNT &&
           Emm_Transport_Is_Response_Status(frame[2]) && frame[3] == 0x6BU)
  {
    Emm_Transport_Store_Response(frame, message->tick);
    emm_transport_stats.response_frame_count++;
    if (frame[1] == 0x36U)
      Emm_Transport_Complete_Position_Poll(frame[0], message->tick);
  }
  else if (!(length == 3U && frame[1] == 0x11U && frame[2] == 0x6BU))
  {
    emm_transport_stats.invalid_frame_count++;
  }
}

/* RxTask 每轮按预算组帧，不改反馈缓存或轮询状态。 */
bool Emm_Transport_ReceiveProcess(bool uart8, uint16_t budget)
{
  if (uart8 ? uart8_rx_recovery.pending : uart9_rx_recovery.pending) return false;
  unsigned bus = uart8 ? 0U : 1U;
  RxStream_t *stream = &motor_streams[bus];
  uint8_t *bytes = motor_decode_frames[bus];
  uint8_t *length = &motor_decode_lengths[bus];
  uint8_t byte;
  uint32_t tick, generation;
  taskENTER_CRITICAL();
  bool reset = motor_decoder_reset[bus];
  motor_decoder_reset[bus] = false;
  taskEXIT_CRITICAL();
  if (RxStream_RecoverOverflow(stream)) reset = true;
  if (reset) *length = 0U;
  while (budget-- != 0U && !(uart8 ? uart8_rx_recovery.pending : uart9_rx_recovery.pending) && RxStream_Pop(stream, &byte, &tick, &generation))
  {
    if (*length >= EMM_TRANSPORT_FEEDBACK_FRAME_SIZE)
      Emm_Transport_Drop_Frame_Bytes(bytes, length, 1U);
    bytes[(*length)++] = byte;
    while (*length != 0U)
    {
      if (bytes[0] == 0U || bytes[0] > EMM_TRANSPORT_MOTOR_COUNT ||
          (uart8 ? bytes[0] > 4U : bytes[0] < 5U))
      { Emm_Transport_Drop_Frame_Bytes(bytes, length, 1U); continue; }
      uint8_t expected = Emm_Transport_Get_Expected_Frame_Length(bytes, *length);
      if (expected == 0U) break;
      if (expected == 0xFFU)
      { Emm_Transport_Drop_Frame_Bytes(bytes, length, 1U); continue; }
      if (*length < expected) break;
      if (bytes[expected - 1U] == 0x6BU)
      {
        RxFrame_t frame = {0};
        frame.length = expected;
        frame.tick = tick;
        memcpy(frame.payload, bytes, expected);
        HealthMonitor_LinkFrame(uart8 ? RX_PORT_MOTOR8 : RX_PORT_MOTOR9, tick);
        (void)RxService_PostFrame(uart8 ? RX_PORT_MOTOR8 : RX_PORT_MOTOR9, &frame);
        Emm_Transport_Drop_Frame_Bytes(bytes, length, expected);
      }
      else Emm_Transport_Drop_Frame_Bytes(bytes, length, 1U);
    }
  }
  return RxStream_HasData(stream);
}

/* 完整反馈只由控制任务应用，定位/机械读取不会与解析任务交叉写入。 */
void Emm_Transport_Process(void)
{
  RxFrame_t frame;
  Emm_Transport_Recover_Rx(true);
  Emm_Transport_Recover_Rx(false);
  if (!RxService_IsStarted())
  {
    (void)Emm_Transport_ReceiveProcess(true, RX_TASK_BYTES_PER_PORT);
    (void)Emm_Transport_ReceiveProcess(false, RX_TASK_BYTES_PER_PORT);
  }
  for (unsigned bus = 0U; bus < 2U; ++bus)
  {
    RxPort_t port = bus == 0U ? RX_PORT_MOTOR8 : RX_PORT_MOTOR9;
    (void)RxService_TakeOverflow(port);
    for (unsigned count = 0U; count < RX_CONTROL_FRAMES_PER_PORT &&
         RxService_TakeFrame(port, &frame); ++count)
    {
      Emm_Transport_ApplyFrame(&frame);
    }
  }
}

/**
 * @brief 读取指定电机最近一次解析成功的反馈数据。
 * @param motor_id 电机地址，范围 1~6。
 * @param feedback 用于保存反馈数据的目标结构体。
 * @return 已收到过该电机的有效反馈帧时返回 true。
 */
bool Emm_Transport_Get_Feedback(uint8_t motor_id,
                                Emm_Motor_Feedback_t *feedback)
{
  if ((feedback == NULL) || (motor_id == 0U) ||
      (motor_id > EMM_TRANSPORT_MOTOR_COUNT) ||
      !emm_motor_feedback[motor_id - 1U].valid)
  {
    return false;
  }

  *feedback = emm_motor_feedback[motor_id - 1U];
  return true;
}

bool Emm_Transport_Take_Feedback(uint8_t motor_id,
                                 Emm_Motor_Feedback_t *feedback)
{
  uint8_t index;

  if ((feedback == NULL) || (motor_id == 0U) ||
      (motor_id > EMM_TRANSPORT_MOTOR_COUNT))
  {
    return false;
  }

  index = (uint8_t)(motor_id - 1U);
  if (!emm_motor_feedback[index].valid ||
      (emm_motor_feedback_taken_sequence[index] ==
       emm_motor_feedback[index].sequence))
  {
    return false;
  }

  *feedback = emm_motor_feedback[index];
  emm_motor_feedback_taken_sequence[index] = feedback->sequence;
  return true;
}

bool Emm_Transport_Feedback_Is_Stale(uint8_t motor_id,
                                     uint32_t timeout_ms)
{
  uint8_t index;

  if ((motor_id == 0U) || (motor_id > EMM_TRANSPORT_MOTOR_COUNT))
  {
    return true;
  }

  index = (uint8_t)(motor_id - 1U);
  if (!emm_motor_feedback[index].valid)
  {
    return true;
  }

  return (uint32_t)(HAL_GetTick() - emm_motor_feedback[index].update_tick) >
         timeout_ms;
}

bool Emm_Transport_Take_Response(uint8_t motor_id,
                                 Emm_Motor_Response_t *response)
{
  uint8_t index;

  if ((response == NULL) || (motor_id == 0U) ||
      (motor_id > EMM_TRANSPORT_MOTOR_COUNT))
  {
    return false;
  }

  index = (uint8_t)(motor_id - 1U);
  if (!emm_motor_response[index].valid ||
      (emm_motor_response_taken_sequence[index] ==
       emm_motor_response[index].sequence))
  {
    return false;
  }

  *response = emm_motor_response[index];
  emm_motor_response_taken_sequence[index] = response->sequence;
  return true;
}

void Emm_Transport_Get_Stats(Emm_Transport_Stats_t *stats)
{
  if (stats != NULL)
  {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *stats = emm_transport_stats;
    stats->uart8_error_count = uart8_rx_recovery.error_count;
    stats->uart9_error_count = uart9_rx_recovery.error_count;
    stats->uart8_last_error = uart8_rx_recovery.error_code;
    stats->uart9_last_error = uart9_rx_recovery.error_code;
    stats->uart8_last_error_tick = uart8_rx_recovery.error_tick;
    stats->uart9_last_error_tick = uart9_rx_recovery.error_tick;
    __set_PRIMASK(primask);
  }
}

bool Emm_Transport_Start_Position_Polling(uint16_t interval_ms,
                                          uint16_t response_timeout_ms)
{
  uint32_t now;

  if ((interval_ms == 0U) || (response_timeout_ms == 0U))
  {
    return false;
  }

  now = HAL_GetTick();
  emm_position_poll_interval_ms = interval_ms;
  emm_position_poll_response_timeout_ms = response_timeout_ms;
  emm_position_poll_waiting = false;
  emm_position_poll_waiting_motor_id = 0U;
  emm_position_poll_next_motor_id = 1U;
  emm_position_poll_last_send_tick = now - interval_ms;
  emm_position_poll_enabled = true;
  return true;
}

void Emm_Transport_Stop_Position_Polling(void)
{
  emm_position_poll_enabled = false;
  emm_position_poll_waiting = false;
  emm_position_poll_waiting_motor_id = 0U;
}

void Emm_Transport_Position_Poll_Process(void)
{
  uint8_t command[3];
  uint32_t now;

  if (!emm_position_poll_enabled)
  {
    return;
  }

  now = HAL_GetTick();
  if (emm_position_poll_waiting)
  {
    if ((uint32_t)(now - emm_position_poll_request_tick) <=
        emm_position_poll_response_timeout_ms)
    {
      return;
    }

    emm_position_poll_waiting = false;
    emm_position_poll_waiting_motor_id = 0U;
    emm_transport_stats.response_timeout_count++;
  }

  if ((uint32_t)(now - emm_position_poll_last_send_tick) <
      emm_position_poll_interval_ms)
  {
    return;
  }
  if (!Emm_Transport_AllReady() || uart8_rx_recovery.pending ||
      (huart8.RxState != HAL_UART_STATE_BUSY_RX))
  {
    return;
  }

  command[0] = emm_position_poll_next_motor_id;
  command[1] = 0x36U;
  command[2] = 0x6BU;
  if (!Emm_Transport_Send(command, sizeof(command)))
  {
    return;
  }

  emm_position_poll_waiting = true;
  emm_position_poll_waiting_motor_id = command[0];
  emm_position_poll_request_tick = now;
  emm_position_poll_last_send_tick = now;
  emm_position_poll_next_motor_id++;
  if (emm_position_poll_next_motor_id > EMM_TRANSPORT_CHASSIS_MOTOR_COUNT)
  {
    emm_position_poll_next_motor_id = 1U;
  }
}
