#include "Command_control.h"
#include "mission_route_protocol.h"
#include "motor_service.h"
#include "mission_area_action_runner.h"
#include "mission_config.h"
#include "debug_config.h"
#include "runtime_config.h"
#include "rx_service.h"
#include "tx_service.h"
#include "health_monitor.h"
#include "health_control.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>

static uint8_t command_control_dma_buffer[COMMAND_CONTROL_DMA_BUFFER_SIZE] __attribute__((section(".dma_buffer"), aligned(32)));
static uint8_t command_control_rx_queue[COMMAND_CONTROL_QUEUE_SIZE];
static uint32_t command_control_rx_ticks[COMMAND_CONTROL_QUEUE_SIZE] __attribute__((section(".rx_buffer")));
static RxStream_t command_stream = {
  .bytes = command_control_rx_queue, .ticks = command_control_rx_ticks,
  .capacity = COMMAND_CONTROL_QUEUE_SIZE
};
static volatile bool command_decoder_reset;
static uint32_t command_frame_tick;
static bool command_discard_line;
static bool command_decoder_dirty;
static uint16_t command_control_dma_read_position;
static volatile bool command_control_rx_started;                // 已请求启动接收；初始化前不自动恢复
static volatile bool command_control_rx_recovery_pending;       // 中断只置位，控制任务负责恢复 RX
static bool command_control_rx_recovery_attempted;              // 是否已有启动/恢复尝试，用于限频
static uint32_t command_control_rx_recovery_tick;               // 最近尝试的 HAL tick，单位 ms
static volatile uint32_t command_control_rx_error_code;         // 最近一次 HAL 错误，恢复后仍保留
static volatile uint32_t command_control_rx_error_count;        // 累计 USART1 错误回调次数
static bool command_control_rx_log_valid;                       // 是否已输出过恢复诊断
static uint32_t command_control_rx_log_tick;                    // 最近恢复日志时刻，单位 ms
static char command_control_command[COMMAND_CONTROL_COMMAND_SIZE];
static uint16_t command_control_command_length;
static bool command_control_command_overflow;
static bool command_control_debug_navigation_pending;
static bool command_control_debug_navigation_auto_ready;
static uint8_t command_control_debug_navigation_action;
static uint8_t command_control_debug_navigation_ring;
static uint8_t command_control_debug_navigation_batch;


static void Command_Control_Queue_Push(uint8_t byte);
static void Command_Control_Copy_Dma_Data(uint16_t size);
static void Command_Control_Reset_Command(void);
static void Command_Control_Finish_Command(void);
static bool Command_Control_Parse_Value(const char *text, float *value);
static bool Command_Control_Parse_Signed_Pulses(const char *text, int32_t *pulse_delta);
static bool Command_Control_Execute_Command(char *command);
static void Command_Control_Process_Debug_Navigation(void);
static bool Command_Control_Recover_Rx(void);

static uint16_t Command_Control_Route_Crc16(const uint8_t *data,
                                            uint16_t length)
{
  uint16_t crc = 0xFFFFU;
  uint16_t index;
  uint8_t bit;

  for (index = 0U; index < length; index++)
  {
    crc ^= data[index];
    for (bit = 0U; bit < 8U; bit++)
    {
      crc = (crc & 1U) ? (uint16_t)((crc >> 1U) ^ 0xA001U)
                       : (uint16_t)(crc >> 1U);
    }
  }
  return crc;
}

bool Command_Control_Send_Route_Frame(uint8_t message_type,
                                      const uint8_t *payload,
                                      uint16_t payload_length)
{
  uint8_t frame[2U + 1U + 2U + 192U + 2U];
  uint16_t crc;
  uint16_t index;

  if ((payload == NULL) || (payload_length > 192U))
  {
    return false;
  }
  frame[0] = 0xAAU;
  frame[1] = 0x55U;
  frame[2] = message_type;
  frame[3] = (uint8_t)payload_length;
  frame[4] = (uint8_t)(payload_length >> 8U);
  for (index = 0U; index < payload_length; index++)
  {
    frame[5U + index] = payload[index];
  }
  crc = Command_Control_Route_Crc16(&frame[2],
                                    (uint16_t)(3U + payload_length));
  frame[5U + payload_length] = (uint8_t)crc;
  frame[6U + payload_length] = (uint8_t)(crc >> 8U);
  return TxService_SubmitProtocol(frame, (uint16_t)(7U + payload_length), NULL) == TX_SUBMIT_ACCEPTED;
}

void Command_Control_Send_Dm_Start_Frame(void)
{
  MotorService_SendDmStartFrame();
}

bool Command_Control_Set_Dm_Target_Position(float target_position)
{
  return MotorService_SetDmTarget(target_position);
}

void Command_Control_Stop_Dm_Ramp(void)
{
  MotorService_StopDmRamp();
}

/**
 * @brief 通过 USART1 给电脑串口助手回复命令执行结果。
 * @param success true 表示命令已接受/底层调用成功，不表示机械动作已完成。
 */
static void Command_Control_Send_Reply(bool success)
{
  const char *reply = success ? "OK\r\n" : "ERR\r\n";
  (void)TxService_SubmitProtocol(reply, success ? 4U : 5U, NULL);
}

/**
 * @brief 把一个字节放入接收环形队列。
 * @param byte 待保存的字节。
 *
 * 队列满时丢弃新字节，避免在串口中断中阻塞等待。
 */
static void Command_Control_Queue_Push(uint8_t byte)
{
  RxStream_Push(&command_stream, byte, HAL_GetTick(), 0U);
}

/**
 * @brief 把 DMA 缓冲区中新收到的字节搬运到软件环形队列。
 * @param size HAL 回调报告的 DMA 当前写入位置。
 *
 * size 等于缓冲区长度时，表示 DMA 正好回绕到 0 位置。
 */
static void Command_Control_Copy_Dma_Data(uint16_t size)
{
  if (size == 0U || size > COMMAND_CONTROL_DMA_BUFFER_SIZE) return;
  uint16_t count;
  if (size == COMMAND_CONTROL_DMA_BUFFER_SIZE && command_control_dma_read_position == size &&
      HAL_UARTEx_GetRxEventType(&huart1) == HAL_UART_RXEVENT_TC)
    count = COMMAND_CONTROL_DMA_BUFFER_SIZE;
  else if (size >= command_control_dma_read_position)
    count = (uint16_t)(size - command_control_dma_read_position);
  else count = (uint16_t)(COMMAND_CONTROL_DMA_BUFFER_SIZE - command_control_dma_read_position + size);
  uint16_t index = (uint16_t)(command_control_dma_read_position % COMMAND_CONTROL_DMA_BUFFER_SIZE);
  while (count-- != 0U)
  {
    Command_Control_Queue_Push(command_control_dma_buffer[index]);
    index = (uint16_t)((index + 1U) % COMMAND_CONTROL_DMA_BUFFER_SIZE);
  }
  command_control_dma_read_position = size;
}

/**
 * @brief USART1 接收事件入口，由 Core/Src/usart.c 的 HAL 回调调用。
 * @param size DMA 当前写入位置；这里只搬运数据，不执行动作。
 */
void Command_Control_RxEventCallback(uint16_t size)
{
  if (command_control_rx_started && !command_control_rx_recovery_pending)
  {
    Command_Control_Copy_Dma_Data(size);
  }
}

/** USART1 错误中断只保存现场；不得在回调内重启 DMA 或执行命令。 */
void Command_Control_ErrorCallback(void)
{
  command_control_rx_error_code = huart1.ErrorCode;
  command_control_rx_error_count++;
  HealthMonitor_LinkError(RX_PORT_COMMAND, huart1.ErrorCode);
  command_control_rx_recovery_pending = true;
}

/** 清理受损接收并重启 DMA；true 仅表示当前可接收，不表示命令已执行。 */
static bool Command_Control_Recover_Rx(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t primask;
  HAL_StatusTypeDef status;
  bool initial_start;

  if (!command_control_rx_started)
  {
    return false;
  }
  /* 兼顾首次启动失败、HAL 错误中断与未触发回调的 RX 意外停止。 */
  if (huart1.RxState != HAL_UART_STATE_BUSY_RX)
  {
    command_control_rx_recovery_pending = true;
  }
  if (!command_control_rx_recovery_pending)
  {
    return true;
  }
  if (command_control_rx_recovery_attempted &&
      (uint32_t)(now - command_control_rx_recovery_tick) < COMMAND_CONTROL_RX_RETRY_MS)
  {
    return false;
  }
  initial_start = !command_control_rx_recovery_attempted;
  command_control_rx_recovery_attempted = true;
  command_control_rx_recovery_tick = now;
  /* 只停止接收，避免打断路线回复或其他 USART1 发送。 */
  status = HAL_UART_AbortReceive(&huart1);
  if ((status == HAL_OK) && (huart1.hdmarx != NULL) &&
      (huart1.hdmarx->State != HAL_DMA_STATE_READY))
  {
    status = HAL_DMA_Init(huart1.hdmarx);
  }
  if ((status == HAL_OK) && (huart1.hdmarx == NULL))
  {
    status = HAL_ERROR;
  }
  if (status == HAL_OK)
  {
    primask = __get_PRIMASK();
    __disable_irq();
    RxStream_Reset(&command_stream);
    command_control_dma_read_position = 0U;
    command_decoder_reset = true;
    /* 只重置二进制组帧，不能清掉已提交路线、上传事务或正在执行的任务。 */
    command_control_rx_recovery_pending = false;
    __HAL_UART_CLEAR_PEFLAG(&huart1);
    __HAL_UART_CLEAR_FEFLAG(&huart1);
    __HAL_UART_CLEAR_NEFLAG(&huart1);
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    __HAL_UART_CLEAR_IDLEFLAG(&huart1);
    __HAL_UART_SEND_REQ(&huart1, UART_RXDATA_FLUSH_REQUEST);
    __set_PRIMASK(primask);
    status = HAL_UARTEx_ReceiveToIdle_DMA(&huart1, command_control_dma_buffer,
                                          COMMAND_CONTROL_DMA_BUFFER_SIZE);
  }
  /* 重启中若再次进入错误回调，不能用 HAL_OK 覆盖新产生的恢复请求。 */
  if ((status == HAL_OK) && !command_control_rx_recovery_pending &&
      (huart1.RxState == HAL_UART_STATE_BUSY_RX))
  {
    __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
  }
  else
  {
    command_control_rx_recovery_pending = true;
  }
  HealthMonitor_LinkRecovery(RX_PORT_COMMAND, !command_control_rx_recovery_pending, command_control_rx_error_code);
  RxService_Notify(RX_PORT_COMMAND);
  /* 正常首次启动不打印；出现故障后首次记录，持续故障按间隔限频。 */
  if ((!initial_start || command_control_rx_error_count != 0U ||
       command_control_rx_recovery_pending) &&
      (!command_control_rx_log_valid || !command_control_rx_recovery_pending ||
       (uint32_t)(now - command_control_rx_log_tick) >= COMMAND_CONTROL_RX_LOG_INTERVAL_MS))
  {
    command_control_rx_log_valid = true;
    command_control_rx_log_tick = now;
    printf("[CMD RX] error=0x%08lX errors=%lu recover=%s hal=%u\r\n",
           (unsigned long)command_control_rx_error_code,
           (unsigned long)command_control_rx_error_count,
           command_control_rx_recovery_pending ? "retry" : "ok", (unsigned)status);
  }
  return !command_control_rx_recovery_pending;
}

/**
 * @brief 初始化 USART1 软件队列与路线协议，须在开启接收前调用。
 */
void Command_Control_Init(void)
{
  RxStream_Reset(&command_stream);
  command_control_dma_read_position = 0U;
  command_control_rx_started = false;
  command_control_rx_recovery_pending = false;
  command_control_rx_recovery_attempted = false;
  command_control_rx_recovery_tick = 0U;
  command_control_rx_error_code = 0U;
  command_control_rx_error_count = 0U;
  command_control_rx_log_valid = false;
  command_control_rx_log_tick = 0U;
  command_control_debug_navigation_pending = false;
  command_control_debug_navigation_auto_ready = false;
  command_control_debug_navigation_action = MISSION_AREA_ACTION_NONE;
  command_control_debug_navigation_ring = 0U;
  command_control_debug_navigation_batch = 0U;
  Command_Control_Reset_Command();
  MissionRouteProtocol_Init(Command_Control_Send_Route_Frame);
}

/* 只由控制任务请求；恢复不取消路线上传事务或已提交路线。 */
void Command_Control_RequestRxRecovery(void)
{
  if (command_control_rx_started)
  {
    command_control_rx_recovery_pending = true;
  }
}

/**
 * @brief 启动 USART1 DMA 接收，电机初始化由 App_Init 提前完成。
 */
void Command_Control_Start(void)
{
  if (!command_control_rx_started)
  {
    command_control_rx_started = true;
    command_control_rx_recovery_pending = true;
  }
  (void)Command_Control_Recover_Rx();
}

/**
 * @brief 清空当前正在拼接的命令帧。
 */
static void Command_Control_Reset_Command(void)
{
  command_control_command_length = 0U;
  command_control_command_overflow = false;
}

/**
 * @brief 收到 CR/LF 后解析并执行一条完整命令，然后回复结果。
 */
static void Command_Control_Finish_Command(void)
{
  if (command_control_command_length != 0U || command_control_command_overflow)
  {
    RxFrame_t frame = {0};
    frame.tick = command_frame_tick;
    frame.kind = command_control_command_overflow ? RX_FRAME_COMMAND_ERROR : RX_FRAME_ASCII;
    frame.length = command_control_command_length;
    memcpy(frame.payload, command_control_command, frame.length);
    HealthMonitor_LinkFrame(RX_PORT_COMMAND, frame.tick);
    (void)RxService_PostFrame(RX_PORT_COMMAND, &frame);
  }
  Command_Control_Reset_Command();
}

/**
 * @brief 在主循环中取出接收字节，按 CR/LF 组帧并执行命令。
 *
 * 电脑串口助手发送的命令格式示例：
 * F,100\r\n、B,100\r\n、CW,90\r\n、S,100,50\r\n。
 */
void Command_Control_Process(void)
{
  RxFrame_t frame;
  Command_Control_Process_Debug_Navigation();
  bool ready = Command_Control_Recover_Rx();
  if (RxService_TakeOverflow(RX_PORT_COMMAND))
    Command_Control_Send_Reply(false);
  for (unsigned count = 0U; count < RX_CONTROL_FRAMES_PER_PORT &&
       RxService_TakeFrame(RX_PORT_COMMAND, &frame); ++count)
  {
    if (frame.kind == RX_FRAME_ASCII)
    {
      char command[COMMAND_CONTROL_COMMAND_SIZE];
      if (frame.length >= sizeof(command)) { Command_Control_Send_Reply(false); continue; }
      memcpy(command, frame.payload, frame.length);
      command[frame.length] = '\0';
      /* 回复先预留整批资源；发送拥塞不跳过既有业务命令（尤其取消/停车）。
       * 无容量时仍执行命令，提交失败已统计，不伪造 OK 或回滚业务。 */
      bool reply_reserved = TxService_ReplyBegin() == TX_SUBMIT_ACCEPTED;
      bool accepted = Command_Control_Execute_Command(command);
      if (reply_reserved) (void)TxService_ReplyEnd(accepted);
    }
    else if (frame.kind == RX_FRAME_COMMAND_ERROR) Command_Control_Send_Reply(false);
    else if (frame.kind == RX_FRAME_PROTOCOL)
      MissionRouteProtocol_ApplyFrame(frame.type, frame.payload, frame.length);
  }
  if (ready && !RxService_IsStarted()) (void)Command_Control_ReceiveProcess(RX_TASK_BYTES_PER_PORT);
}

bool Command_Control_ReceiveProcess(uint16_t budget)
{
  if (command_control_rx_recovery_pending) return false;
  uint8_t received_byte;
  uint32_t tick, generation;
  taskENTER_CRITICAL();
  bool reset = command_decoder_reset;
  command_decoder_reset = false;
  taskEXIT_CRITICAL();
  bool overflow = RxStream_RecoverOverflow(&command_stream);
  if (overflow) reset = true;
  if (reset)
  {
    command_discard_line = command_decoder_dirty || overflow;
    command_decoder_dirty = false;
    Command_Control_Reset_Command();
    MissionRouteProtocol_ResetRx();
  }
  while (budget-- != 0U && !command_control_rx_recovery_pending && RxStream_Pop(&command_stream, &received_byte, &tick, &generation))
  {
    if (command_discard_line)
    {
      if (received_byte == 0xAAU) command_discard_line = false;
      else
      {
        if (received_byte == '\r' || received_byte == '\n') command_discard_line = false;
        continue;
      }
    }
    command_frame_tick = tick;
    if (MissionRouteProtocol_ProcessByte(received_byte, tick))
    {
      command_decoder_dirty = command_control_command_length != 0U ||
                              MissionRouteProtocol_RxIsPartial();
      continue;
    }
    if (received_byte == '\r' || received_byte == '\n')
    {
      Command_Control_Finish_Command();
      command_decoder_dirty = false;
    }
    else if (!command_control_command_overflow)
    {
      command_decoder_dirty = true;
      if (command_control_command_length < COMMAND_CONTROL_COMMAND_SIZE - 1U)
        command_control_command[command_control_command_length++] = (char)received_byte;
      else command_control_command_overflow = true;
    }
  }
  return RxStream_HasData(&command_stream);
}

/**
 * @brief 推进点位测试 GO 的达妙交接。
 *
 * GO 接受时目标设为 3.0 rad 并启动底盘导航；导航进入 DONE、FAULT 或
 * 被取消回到 IDLE 后才切回 0.0 rad。GO_READY 在 DONE 后继续启动区域
 * READY 状态机。该状态只属于调试命令，不影响正式路线。
 */
static void Command_Control_Process_Debug_Navigation(void)
{
  FieldNavigationState_t navigation_state;

  if (!command_control_debug_navigation_pending)
  {
    return;
  }

  navigation_state = FieldNavigation_GetState();
  if ((navigation_state == FIELD_NAV_DONE) ||
      (navigation_state == FIELD_NAV_FAULT) ||
      (navigation_state == FIELD_NAV_IDLE))
  {
    if (Command_Control_Set_Dm_Target_Position(
            MISSION_DEBUG_NAVIGATION_DM_RESET_POSITION))
    {
      if ((navigation_state == FIELD_NAV_DONE) &&
          command_control_debug_navigation_auto_ready)
      {
        if (MissionAreaAction_StartDebugReady(
                command_control_debug_navigation_action,
                command_control_debug_navigation_ring,
                command_control_debug_navigation_batch))
        {
          command_control_debug_navigation_pending = false;
          command_control_debug_navigation_auto_ready = false;
        }
      }
      else
      {
        command_control_debug_navigation_pending = false;
        command_control_debug_navigation_auto_ready = false;
      }
    }
  }
}

/*==============================================================================================================*/
/* 命令解析部分放在文件末尾，便于从串口格式直接对应到底盘底层动作。 */

/**
 * @brief 把命令中的 ASCII 数字转换为浮点数。
 * @param text 待解析的数字字符串，可带正负号和小数点。
 * @param value 输出的浮点数。
 * @return 格式正确且数值有限时返回 true。
 */
static bool Command_Control_Parse_Value(const char *text, float *value)
{
  float result = 0.0f;
  float decimal_scale = 0.1f;
  bool negative = false;
  bool has_digit = false;
  bool has_decimal_point = false;

  if ((text == NULL) || (value == NULL) || (*text == '\0'))
  {
    return false;
  }

  if ((*text == '+') || (*text == '-'))
  {
    negative = (*text == '-');
    text++;
  }

  while (*text != '\0')
  {
    if ((*text >= '0') && (*text <= '9'))
    {
      float digit = (float)(*text - '0');

      has_digit = true;
      if (has_decimal_point)
      {
        result += digit * decimal_scale;
        decimal_scale *= 0.1f;
      }
      else
      {
        result = result * 10.0f + digit;
      }
    }
    else if ((*text == '.') && !has_decimal_point)
    {
      has_decimal_point = true;
    }
    else
    {
      return false;
    }

    text++;
  }

  if (!has_digit)
  {
    return false;
  }

  *value = negative ? -result : result;
  return isfinite(*value) != 0;
}

static bool Command_Control_Parse_Signed_Pulses(const char *text,
                                                int32_t *pulse_delta)
{
  bool negative = false;
  bool has_digit = false;
  uint32_t magnitude = 0U;
  uint32_t limit;

  if ((text == NULL) || (pulse_delta == NULL) || (*text == '\0'))
  {
    return false;
  }

  if ((*text == '+') || (*text == '-'))
  {
    negative = (*text == '-');
    text++;
  }

  limit = negative ? 2147483648U : 2147483647U;
  while (*text != '\0')
  {
    uint32_t digit;

    if ((*text < '0') || (*text > '9'))
    {
      return false;
    }

    digit = (uint32_t)(*text - '0');
    if (magnitude > ((limit - digit) / 10U))
    {
      return false;
    }

    magnitude = (magnitude * 10U) + digit;
    has_digit = true;
    text++;
  }

  if (!has_digit)
  {
    return false;
  }

  if (negative)
  {
    *pulse_delta = (magnitude == 2147483648U)
                     ? INT32_MIN
                     : -(int32_t)magnitude;
  }
  else
  {
    *pulse_delta = (int32_t)magnitude;
  }

  return true;
}

/*============================== USART1 串口命令总览 ==============================*/
/**
 * @brief 识别一条文本命令，并调用对应动作；调试命令统一在此查阅。
 * @param command 已去除 CR/LF 的可修改命令字符串。
 * @return 命令被接受或底层调用成功时返回 true；并非机械动作完成反馈。
 *
 * 文本命令区分大小写，逗号使用半角，不带空格，以 CR 或 LF 结束。
 * 回复 OK/ERR；高级动作忙碌时拒绝本表所有文本命令（包括 End）。
 * 该忙碌检查未统一覆盖路线/导航控制权，手动调试前先停止自动任务。
 * N 的 dx/dy 是地图坐标增量；需要完整转一圈可用 N,0,0,360。
 * 动作参数入口：User/Config/action_config.h、arm_config.h、motor_config.h。
 * 达妙软件斜坡到达目标不等于机械反馈到位；升降/伸缩等待也可能是时间保护。
 * Command_Rt_M / Command_Rg_Final 等为内部 C 接口，没有同名串口命令。
 *
 */

/*============================== 底盘直接位移：相对车身，不经过地图导航 ==============================*/
/*
 *   F,x                         -> Chassis_Forward(x)                         // 前进 x mm；x > 0
 *   B,x                         -> Chassis_Backward(x)                        // 后退 x mm；x > 0
 *   L,x                         -> Chassis_Move_Left(x)                       // 左移 x mm；x > 0
 *   R,x                         -> Chassis_Move_Right(x)                      // 右移 x mm；x > 0
 *   CW,x                        -> Chassis_Rotate_CW(x)                       // 顺时针旋转 x deg；x > 0
 *   CCW,x                       -> Chassis_Rotate_CCW(x)                      // 逆时针旋转 x deg；x > 0
 *   S,x,y                       -> Chassis_Move_Slope(x, y)                   // 斜向位移，单位 mm；x 正前负后，y 正左负右
 *
 */

/*============================== 地图定位与导航：位置 mm，航向 deg ==============================*/
/*
 *   N,dx,dy,dyaw                -> FieldNavigation_SetRelativeTarget(...)     // 当前地图坐标加 dx/dy，当前累计航向加 dyaw；到达后停车
 *   G,x,y,yaw                   -> FieldNavigation_SetPointTestTarget(...)    // 点位测试慢速导航到地图绝对目标；yaw 取当前累计航向附近等效角
 *   BASE,x,y,yaw                -> Localization_Rebase_Pose(x, y, yaw)        // 把当前实车位置绑定到地图基准；执行前停车并核准朝向
 *   test                        -> FieldNavigation_StartSquareTest()          // 依次执行 1000/1900 mm 两组方形闭环导航测试
 *   POSE?                       -> Localization_Get_Pose()                    // 只读回当前世界坐标和航向，不消费事件、不启动动作
 *
 */

/*============================== 区域实车标定调试：导航、预备姿态和动作分离 ==============================*/
/*
 *   AREA,ROUGH,2,READY          -> MissionAreaAction_StartDebugReady(...)     // 粗加工预备姿态；环号1..3，默认批次1；不启动放置
 *   AREA,STORAGE,2,READY        -> MissionAreaAction_StartDebugReady(...)     // 暂存预备姿态；环号1..3，默认批次1；不启动堆叠
 *   AREA,RAW,0,READY            -> MissionAreaAction_StartDebugReady(...)     // 原料识别预备姿态；批次1；不启动抓取
 *   AREA,ROUGH,2,DO,1           -> MissionAreaAction_StartDebugAction(...)    // 使用已缓存二维码任务执行第一批粗加工；锚点环为2
 *   AREA,STORAGE,2,DO,1         -> MissionAreaAction_StartDebugAction(...)    // 使用已缓存二维码任务执行第一批暂存；锚点环为2
 *   AREA,ROUGH|STORAGE,2,GO,x,y,yaw -> 达妙设为 3.0 rad 后启动 FieldNavigation_SetPointTestTarget(...)
 *                                    // 到达 DONE/FAULT 后由后台切回 0.0 rad；x/y 单位 mm，yaw 单位 deg
 *                                    // 当前 Ring2 上位机标定：ROUGH=(285,1200,-90)，STORAGE=(1190,2070,180)；与区域重定位同步
 *   AREA,ROUGH|STORAGE,2,GO_READY,x,y,yaw -> 导航到等待位并在 DONE 后自动执行 READY
 *   AREA,RAW,0,GO_READY,x,y,yaw          -> 导航到原料等待位并在 DONE 后自动执行 READY
 *
 * READY/DO 仅在导航停止且高级机械动作空闲时接受；OK 只表示已接受，不能替代完成/到位反馈。
 */

/*============================== 机械基础动作：位置及范围见 arm_config.h / motor_config.h ==============================*/
/*
 *   Up,x                        -> Arm_Lift_To(x)                             // 升降到绝对脉冲位置；整数 0..ARM_LIFT_MAX_PULSES
 *   Pu,x                        -> Arm_Extend_To(x)                           // 伸缩到绝对脉冲位置；整数 0..ARM_EXTEND_MAX_PULSES
 *   Dm,x                        -> Command_Control_Set_Dm_Target_Position(x)  // 设置达妙后台斜坡目标，单位 rad；范围见 COMMAND_CONTROL_DM_POSITION_MIN/MAX
 *   Open                        -> Steer_Claw_Open()                          // 夹爪完全张开
 *   Close                       -> Steer_Claw_Close()                         // 夹爪闭合
 *   HEALTH?                     -> HealthControl_PrintStatus()                  // 只读任务/设备健康与恢复计数；机械忙时仍可查询
 *   light,on                    -> Light_On()                                 // 打开照明
 *   light,close                 -> Light_Close()                              // 关闭照明
 *   1                           -> Steer_Turntable_One()                      // 转盘切换至舵机状态 1；并非物料槽号
 *   2                           -> Steer_Turntable_Two()                      // 转盘切换至舵机状态 2；并非物料槽号
 *
 */

/*============================== 基础组合动作：姿态、升降高度及等待参数见 action_config.h ==============================*/
/*
 *   Claw,g                      -> Command_Claw_g()                           // 按 g 抓取参数执行张爪、下降、闭爪、上升
 *   Claw,p                      -> Command_Claw_p()                           // 按 p 抓取参数执行张爪、下降、闭爪、上升
 *   pp,1                        -> Command_Pp_1()                             // 把当前夹持物放到自身转盘槽 1，再安全收尾
 *   pp,2                        -> Command_Pp_2()                             // 把当前夹持物放到自身转盘槽 2，再安全收尾
 *   pp,3                        -> Command_Pp_3()                             // 把当前夹持物放到自身转盘槽 3，再安全收尾
 *   gp,1                        -> Command_Gp_1()                             // 从自身转盘槽 1 取物，再执行达妙/伸缩复位，末尾完全张爪
 *   gp,2                        -> Command_Gp_2()                             // 从自身转盘槽 2 取物，再执行达妙/伸缩复位，末尾完全张爪
 *   gp,3                        -> Command_Gp_3()                             // 从自身转盘槽 3 取物，再执行达妙/伸缩复位，末尾完全张爪
 *
 */

/*============================== gp 追加放置：g/m 选择不同下降高度，两者都会释放物料并回升 ==============================*/
/*
 *   gp1,g                       -> Command_Gp_1_G()                           // 槽 1 取物及复位后，追加伸缩、g 高度下降、工作张爪、回升、完全张爪
 *   gp1,m                       -> Command_Gp_1_M()                           // 槽 1 取物及复位后，追加伸缩、m 高度下降、工作张爪、回升、完全张爪
 *   gp2,g                       -> Command_Gp_2_G()                           // 槽 2 取物及复位后，追加伸缩、g 高度下降、工作张爪、回升、完全张爪
 *   gp2,m                       -> Command_Gp_2_M()                           // 槽 2 取物及复位后，追加伸缩、m 高度下降、工作张爪、回升、完全张爪
 *   gp3,g                       -> Command_Gp_3_G()                           // 槽 3 取物及复位后，追加伸缩、g 高度下降、工作张爪、回升、完全张爪
 *   gp3,m                       -> Command_Gp_3_M()                           // 槽 3 取物及复位后，追加伸缩、m 高度下降、工作张爪、回升、完全张爪
 *
 */

/*============================== 转盘与场地圆环之间的搬运 ==============================*/
/*
 *   Ring1,g                     -> Command_Ring_1_G()                         // 从转盘槽 1 取物，按圆环 1 姿态及 g 高度放置，再收尾
 *   Ring1,m                     -> Command_Ring_1_M()                         // 从转盘槽 1 取物，按圆环 1 姿态及 m 高度放置，再收尾
 *   Ring2,g                     -> Command_Ring_2_G()                         // 从转盘槽 2 取物，按圆环 2 姿态及 g 高度放置，再收尾
 *   Ring2,m                     -> Command_Ring_2_M()                         // 从转盘槽 2 取物，按圆环 2 姿态及 m 高度放置，再收尾
 *   Ring3,g                     -> Command_Ring_3_G()                         // 从转盘槽 3 取物，按圆环 3 姿态及 g 高度放置，再收尾
 *   Ring3,m                     -> Command_Ring_3_M()                         // 从转盘槽 3 取物，按圆环 3 姿态及 m 高度放置，再收尾
 *   rt,source_slot,target_ring  -> Command_Rt(source_slot, target_ring)       // 转盘源槽取物→目标圆环释放；两个序号分别指定，均为整数 1..3
 *   rg,source_ring,target_slot  -> Command_Rg(source_ring, target_slot)       // 源圆环取物→目标转盘槽放置；两个序号分别指定，均为整数 1..3
 *   gr,1                        -> Command_Gr_1()                             // 按圆环 1 姿态从地面抓取，再用 pp,1 放回转盘槽 1
 *   gr,2                        -> Command_Gr_2()                             // 按圆环 2 姿态从地面抓取，再用 pp,2 放回转盘槽 2
 *   gr,3                        -> Command_Gr_3()                             // 按圆环 3 姿态从地面抓取，再用 pp,3 放回转盘槽 3
 *
 */

/*============================== 抓取并存入自身转盘，以及结束动作 ==============================*/
/*
 *   p1                          -> Command_P1()                               // Claw,p 抓取→pp,1 放到转盘槽 1
 *   p2                          -> Command_P2()                               // Claw,p 抓取→pp,2 放到转盘槽 2
 *   p3                          -> Command_P3()                               // Claw,p 抓取→pp,3 放到转盘槽 3
 *   g1                          -> Command_G1()                               // Claw,g 抓取→pp,1 放到转盘槽 1
 *   g2                          -> Command_G2()                               // Claw,g 抓取→pp,2 放到转盘槽 2
 *   g3                          -> Command_G3()                               // Claw,g 抓取→pp,3 放到转盘槽 3
 *   End                         -> Command_End()                              // 设置达妙收尾目标→升降收尾→伸缩收尾→完全张爪；不是急停命令
 *
 */

/*============================== QR 任务与串口屏调试文本：先尝试任务解析，再尝试屏幕显示 ==============================*/
/*
 *   dddddddddddd                -> Camera_Revice_ParseQrText()                // 连续 12 位任务：第一批颜色/位置、第二批颜色/位置，各 3 位
 *   ddd+ddd+ddd+ddd             -> Camera_Revice_ParseQrText()                // 同上，允许 + 分隔；颜色 1..6、位置 1..3；只写任务缓存，不启动路线
 *   ddd+ddd+ddd+ddd             -> TJC_HMI_Handle_Debug_Command()             // 未通过 QR 校验时，仍可作为 15 字符数字文本显示到屏幕 t0
 *
 */

/*============================== 二进制路线协议：同一 USART1，以 AA 55 开头，不追加 CR/LF ==============================*/
/*
 *   0x30 BEGIN                  -> MissionRouteProtocol_ProcessByte()         // v1普通20字节/v4圆角24字节/v5入口移动旋转28字节；载荷含路线ID、航点/分块数量与CRC
 *   0x31 CHUNK                  -> MissionRouteProtocol_ProcessByte()         // 分块接收航点；尚不开始行驶
 *   0x32 COMMIT                 -> MissionRouteProtocol_ProcessByte()         // 校验并提交完整路线到运行器；尚不开始行驶
 *   0x33 START                  -> MissionRoute_Runtime_Start()               // 启动已提交路线；须满足路线标识和屏幕起点准备条件
 *   0x34 CANCEL                 -> MissionRoute_Runtime_Cancel()              // 取消指定路线并执行导航/区域停止清理
 *   0x35 STATUS_REQUEST         -> RouteProtocol_SendStatus()                 // 查询路线、位姿、区域阶段/等待耗时及清理前首次故障
 *   0x36 ACK / 0x37 NACK        -> Command_Control_Send_Route_Frame()         // 下位机发送的协议成功/失败回复
 *   0x38 STATUS                 -> Command_Control_Send_Route_Frame()         // 状态回复137字节；原71字节保留，末尾追加区域现场；详见第九阶段诊断说明
 * 正式路线按相邻航点的名义几何判断直线，实际横向误差独立约束前瞻/保速；
 * 偏出走廊撤销本目标前瞻，动作、转向、折线和航向变化仍结束前瞻。同坐标转向
 * 前的普通经过点收紧到转向径向容差，复用已有减速增益平滑逼近；转向仍检查停车。
 * 普通前进/倒车保留原比例/巡航；横移在两种模式下均限速220mm/s、400mm/s²起步，
 * 取消前瞻并停车，10mm到位和200ms新鲜定位确认后才离开；横移前普通直线也停车。
 * 粗加工路线可先在安全点转向，完成后预备并平移到动作点。
 * 字段、动作码和 STATUS 布局未变；[NAV TIME] / [NAV PROFILE] 返回耗时及有效导航
 * 约束（control=legacy/profile 区分模式），不增加线协议字段或启动命令。
 * 通用圆角：flags=0x80(PIVOT_BR_CW兼容名称)|0x01，另可组合0x08倒车；
 * FieldNavigation_SetCornerTarget()按v4出口、半径及CCW转角连续推进，支持左右转和多弯。
 * 扫码稳定弯保持R240及330/400mm/s，起转最多提前18mm，普通直行基线保持。
 * 弯前接近恢复普通巡航上限、按400mm/s²距离制动；切线航向误差超过10度逐步减小平移。
 * 正式入口默认到安全点后位置转向；原料容差10mm，粗加工25mm，工作航向完成后才预备。
 * 独立STOP后的作业入口仍先完成固定平移，再停车授权；同坐标动作启动后也显式授权，避免双方互等。
 * 扫码后北向转身先按10mm对位；新增通行圆角增加20mm/±20deg动态扫掠候选检查，稳定扫码右弯不变。
 * 大角度位置转向等待按max(2600ms,角度/60deg/s+等待/稳定)有界预算；只改等待，不改变旋转速度。
 * 移动旋转保留显式试验；不同轴滞后可触发实体保护，总耗时需含接近/末端对位比较。
 * [NAV ENTRY FAULT] reason区分entry_body_keepout/cross_track/exit_overrun/before_start/yaw_track；故障码不变。
 * 入口移动旋转仅v5：0x40|PASS_THROUGH，显式entry_length_mm及CCW转角，
 * FieldNavigation_SetEntryRotationTarget()沿通道平移并转工作航向；完成后APPROACH才准备机械。
 * BEGIN接收v1/v4/v5，拒绝旧v2/v3；v1禁止0x80，旧0x40不重解释。
 * v4每点24字节，在原20字节后追加半径u16mm及转角i16cdeg，对应JSON v3；
 * v5每点28字节再追加entry_length_mm u16及零保留u16，对应JSON v4。旧专用圆角须重新生成。
 * STATUS字段和故障编号5保持；实体保护覆盖固定四块、暂存长条和场界。
 * [NAV TIME] kind=pivot_br及[NAV PIVOT] phase=approach/arc/exit/handoff记录圆角事件；
 * [NAV PIVOT VEL]限流记录xy/yaw/rate/vx/vy/vw，strategy=round确认新控制策略。
 * [NAV VEL]追加lateral=0/1及v=(vx,vy)，方便核对全程侧移包络；STATUS二进制布局保持。
 * 扫码直达合并浅斜线，封路绕行按实际通道转弯；lateral以侧向主导(约45度)判定，前向斜线不套220限速。
 * 圆角接近解除整段600mm/s封顶，按400mm/s²和120ms距离预算降到330入弯；横移仍停车再交接。
 * 25mm为减速纠回软门槛，90mm严重脱轨或45度切向航向偏差仍停车；硬限值不授权跨禁行区。
 * 当前270×260mm实体矩形对标准场地四块禁行区、暂存长条和场界做独立5mm附加保护；地图变更回退原路线。
 * 弯末在300mm出口范围内边前进边校正，航向5度、实测角速度25度/s和横偏25mm内交接。
 * [NAV PIVOT FAULT]保留fault/phase/pose_valid/pose/rate/xy/stop_ok，停车失败必须传播。
 * reason=body_keepout实体保护、approach_lost接近丢失、path_lost_or_exit严重脱轨/出口越限、
 * path_heading航向异常，以及pose_invalid/chassis_command/timeout；strategy=round仅为诊断文本。
 */
/*============================== TEB 轨迹流协议命令总表补充 ==============================
 * 0x39 BEGIN / 0x3A CHUNK / 0x3B COMMIT -> MissionTrajectory_*()
 * 0x3C START / 0x3D CANCEL -> MissionTrajectory_Start/Cancel()
 * 0x3E STATUS_REQUEST / 0x40 STATUS -> 只读轨迹状态查询，不消费样本
 * 0x3F ACK -> Command_Control_Send_Route_Frame()，payload 为 message/status/session
 */
/* TX?：只读发送统计，不清故障；与 HEALTH?/POSE? 一样允许机械忙时查询。 */
static bool Command_Control_Execute_Command(char *command)
{
  char *separator;
  char *second_separator;
  float first_value;
  float second_value;
  float third_value;
  int32_t pulse_delta;

  if (command == NULL)
  {
    return false;
  }

  if (strcmp(command, "HEALTH?") == 0)
  {
    return HealthControl_PrintStatus();
  }

  if (strcmp(command, "TX?") == 0)
  {
    return TxService_PrintStats();
  }

  /* 只读位姿查询：输出当前地图坐标；随后仍按文本协议回复 OK。 */
  if (strcmp(command, "POSE?") == 0)
  {
    field_pose_t pose;
    if (!Localization_Get_Pose(&pose) || !pose.valid)
    {
      return false;
    }
    return TxService_ReplyPrintf("POSE,%.1f,%.1f,%.1f\r\n",
                                 (double)pose.x_mm, (double)pose.y_mm,
                                 (double)pose.yaw_deg) >= 0;
  }

  /* 高级命令执行期间拒绝新的串口命令，避免基础动作打乱当前状态机。 */
  if (Command_Pro_Is_Busy())
  {
    return false;
  }

  /* test：依次执行 1000 mm 和 1900 mm 两组绝对航向方形测试。 */
  if (strcmp(command, "test") == 0)
  {
    return FieldNavigation_StartSquareTest();
  }

  /*
   * 区域调试命令：AREA,ROUGH|STORAGE,2,READY 或
   * AREA,ROUGH|STORAGE,2,DO,1。GO/GO_READY 由上位机带入坐标；移动期间达妙为 3.0 rad，
   * 导航完成或故障后后台切回 0.0 rad；
   * READY 只进入机械工作姿态，DO 才启动现有区域状态机。
   */
  if (strncmp(command, "AREA,", 5) == 0)
  {
    char *area = command + 5;
    char *ring_text = strchr(area, ',');
    char *operation;
    char *batch_text;
    float ring_value;
    float batch_value = 1.0f;
    uint8_t action;

    /* AREA 调试动作不能覆盖正在运行的自动导航；先停车再发送 READY/DO。 */
    if (FieldNavigation_IsActive())
    {
      return false;
    }

    if (ring_text == NULL)
    {
      return false;
    }
    *ring_text = '\0';
    operation = strchr(ring_text + 1, ',');
    if (operation == NULL)
    {
      return false;
    }
    *operation = '\0';
    batch_text = strchr(operation + 1, ',');
    if (!Command_Control_Parse_Value(ring_text + 1, &ring_value) ||
        ring_value < 0.0f || ring_value > 3.0f ||
        ring_value != (float)(uint8_t)ring_value ||
        ((strcmp(area, "ROUGH") == 0 || strcmp(area, "STORAGE") == 0) &&
         (ring_value < 1.0f)) ||
        ((strcmp(area, "RAW") == 0 || strcmp(area, "QR") == 0) &&
         (ring_value != 0.0f)) ||
        (strcmp(area, "ROUGH") != 0 && strcmp(area, "STORAGE") != 0 &&
         strcmp(area, "RAW") != 0 && strcmp(area, "QR") != 0))
    {
      return false;
    }
    if (batch_text != NULL)
    {
      char *go_values = batch_text + 1;
      char *y_text;
      char *yaw_text;

      /* GO 的第四字段同时是坐标起点；先截断操作名，避免比较
       * "GO,x,y,yaw"，再按三个浮点字段解析坐标。 */
      *batch_text = '\0';
      if ((strcmp(operation + 1, "GO") == 0) ||
          (strcmp(operation + 1, "GO_READY") == 0))
      {
        y_text = strchr(go_values, ',');
        if (y_text == NULL)
        {
          return false;
        }
        *y_text = '\0';
        yaw_text = strchr(y_text + 1, ',');
        if ((yaw_text == NULL) || (strchr(yaw_text + 1, ',') != NULL))
        {
          return false;
        }
        *yaw_text = '\0';
        if (!Command_Control_Parse_Value(go_values, &first_value) ||
            !Command_Control_Parse_Value(y_text + 1, &second_value) ||
            !Command_Control_Parse_Value(yaw_text + 1, &third_value))
        {
          return false;
        }
        if ((strcmp(operation + 1, "GO_READY") == 0) &&
            (strcmp(area, "ROUGH") != 0) &&
            (strcmp(area, "STORAGE") != 0) &&
            (strcmp(area, "RAW") != 0))
        {
          return false;
        }
        if (command_control_debug_navigation_pending ||
            !Command_Control_Set_Dm_Target_Position(
                MISSION_DEBUG_NAVIGATION_DM_POSITION))
        {
          return false;
        }
        if (!FieldNavigation_SetPointTestTarget(first_value, second_value,
                                                third_value, 0U))
        {
          (void)Command_Control_Set_Dm_Target_Position(
              MISSION_DEBUG_NAVIGATION_DM_RESET_POSITION);
          return false;
        }
        command_control_debug_navigation_pending = true;
        command_control_debug_navigation_auto_ready =
            strcmp(operation + 1, "GO_READY") == 0;
        if (command_control_debug_navigation_auto_ready)
        {
          command_control_debug_navigation_action =
              strcmp(area, "ROUGH") == 0
                  ? MISSION_AREA_ACTION_PLACE_ROUGH
                  : (strcmp(area, "STORAGE") == 0
                      ? MISSION_AREA_ACTION_PLACE_STORAGE
                      : MISSION_AREA_ACTION_PICK_RAW);
          command_control_debug_navigation_ring = (uint8_t)ring_value;
          command_control_debug_navigation_batch = 1U;
        }
        return true;
      }
    }
    if (batch_text != NULL)
    {
      *batch_text = '\0';
      if (!Command_Control_Parse_Value(batch_text + 1, &batch_value) ||
          batch_value < 1.0f || batch_value > 2.0f ||
          batch_value != (float)(uint8_t)batch_value)
      {
        return false;
      }
    }
    if (!Command_Control_Parse_Value(ring_text + 1, &ring_value) ||
        ring_value != (float)(uint8_t)ring_value ||
        ((strcmp(area, "RAW") == 0) && ring_value != 0.0f) ||
        ((strcmp(area, "RAW") != 0) &&
         (ring_value < 1.0f || ring_value > 3.0f)) ||
        (batch_text != NULL && strchr(batch_text + 1, ',') != NULL))
    {
      return false;
    }
    if (strcmp(area, "ROUGH") == 0)
    {
      action = MISSION_AREA_ACTION_PLACE_ROUGH;
    }
    else if (strcmp(area, "STORAGE") == 0)
    {
      action = MISSION_AREA_ACTION_PLACE_STORAGE;
    }
    else if (strcmp(area, "RAW") == 0)
    {
      action = MISSION_AREA_ACTION_PICK_RAW;
    }
    else
    {
      return false;
    }
    if (strcmp(operation + 1, "READY") == 0)
    {
      return MissionAreaAction_StartDebugReady(action,
                                               (uint8_t)ring_value,
                                               (uint8_t)batch_value);
    }
    if (strcmp(operation + 1, "DO") == 0 && batch_text != NULL &&
        action != MISSION_AREA_ACTION_PICK_RAW)
    {
      return MissionAreaAction_StartDebugAction(action,
                                                (uint8_t)ring_value,
                                                (uint8_t)batch_value);
    }
    return false;
  }

  /* 将当前小车所在的实测位置绑定到上位机地图坐标。执行前必须让车
   * 静止，并确认车头方向与 yaw 一致；例如启停区2中心发送 BASE,150,150,0。 */
  if (strncmp(command, "BASE,", 5) == 0)
  {
    separator = strchr(command + 5, ',');
    if (separator == NULL)
    {
      return false;
    }
    second_separator = strchr(separator + 1, ',');
    if ((second_separator == NULL) ||
        (strchr(second_separator + 1, ',') != NULL))
    {
      return false;
    }
    *separator = '\0';
    *second_separator = '\0';
    if (!Command_Control_Parse_Value(command + 5, &first_value) ||
        !Command_Control_Parse_Value(separator + 1, &second_value) ||
        !Command_Control_Parse_Value(second_separator + 1, &third_value))
    {
      return false;
    }
    return Localization_Rebase_Pose(first_value, second_value, third_value);
  }

  /* 导航命令格式：
   * N,dx,dy,dyaw：相对目标，dx/dy 单位 mm，dyaw 单位 deg，
   *                 相对于发送命令时的当前位置和航向。
   * G,x,y,yaw：    绝对地图目标，x/y 单位 mm，yaw 单位 deg。
   * G 的 yaw 会选择当前累计航向附近的等效角度；若要完整旋转 360 deg，
   * 使用 N,0,0,360。两种命令均由速度闭环 Navigation 模块执行并自动停车。 */
  if ((strncmp(command, "N,", 2) == 0) ||
      (strncmp(command, "G,", 2) == 0))
  {
    /* 两类导航命令都严格要求三个数值参数；解析前先拆出两个逗号。 */
    separator = strchr(command + 2, ',');
    if (separator == NULL)
    {
      return false;
    }
    second_separator = strchr(separator + 1, ',');
    if ((second_separator == NULL) ||
        (strchr(second_separator + 1, ',') != NULL))
    {
      return false;
    }
    *separator = '\0';
    *second_separator = '\0';
    if (!Command_Control_Parse_Value(command + 2, &first_value) ||
        !Command_Control_Parse_Value(separator + 1, &second_value) ||
        !Command_Control_Parse_Value(second_separator + 1, &third_value))
    {
      return false;
    }
    if (command[0] == 'N')
    {
      return FieldNavigation_SetRelativeTarget(first_value,
                                                second_value,
                                                third_value,
                                                0U);
    }
    return FieldNavigation_SetPointTestTarget(first_value,
                                               second_value,
                                               third_value,
                                               0U);
  }

  /*
   * 串口助手输入的 QR 任务与摄像头扫码共用同一个任务缓存。
   * 支持连续 12 位数字和 ddd+ddd+ddd+ddd 两种格式；这里只缓存任务，
   * 是否消费由当前区域/旧流程状态决定，不会自动启动路线。
   */
  if (Camera_Revice_ParseQrText(command))
  {
    return true;
  }

  /* 其他符合串口屏格式的调试文本仍交给 HMI 显示。 */
  if (TJC_HMI_Handle_Debug_Command(command))
  {
    return true;
  }

  if (strcmp(command, "Open") == 0)
  {
    Steer_Claw_Open();
    return true;
  }

  if (strcmp(command, "Close") == 0)
  {
    Steer_Claw_Close();
    return true;
  }

  if (strcmp(command, "light,on") == 0)
  {
    Light_On();
    return true;
  }

  if (strcmp(command, "light,close") == 0)
  {
    Light_Close();
    return true;
  }

  if (strcmp(command, "1") == 0)
  {
    Steer_Turntable_One();
    return true;
  }

  if (strcmp(command, "2") == 0)
  {
    Steer_Turntable_Two();
    return true;
  }

  /* 高级命令没有参数，直接启动对应的动作流程。 */
  if (strcmp(command, "Claw,g") == 0)
  {
    return Command_Claw_g();
  }

  if (strcmp(command, "Claw,p") == 0)
  {
    return Command_Claw_p();
  }

  /* pp,1/2/3 使用逗号分隔，但第二段是动作编号而不是数字参数。 */
  if (strcmp(command, "pp,1") == 0)
  {
    return Command_Pp_1();
  }

  if (strcmp(command, "pp,2") == 0)
  {
    return Command_Pp_2();
  }

  if (strcmp(command, "pp,3") == 0)
  {
    return Command_Pp_3();
  }

  /* gp,1/2/3 使用逗号分隔，但第二段是动作编号而不是数字参数。 */
  if (strcmp(command, "gp,1") == 0)
  {
    return Command_Gp_1();
  }

  if (strcmp(command, "gp,2") == 0)
  {
    return Command_Gp_2();
  }

  if (strcmp(command, "gp,3") == 0)
  {
    return Command_Gp_3();
  }

  /* gp1/2/3,g/m 是独立高级命令，不再拼接其他高级命令。 */
  if (strcmp(command, "gp1,g") == 0)
  {
    return Command_Gp_1_G();
  }

  if (strcmp(command, "gp1,m") == 0)
  {
    return Command_Gp_1_M();
  }

  if (strcmp(command, "gp2,g") == 0)
  {
    return Command_Gp_2_G();
  }

  if (strcmp(command, "gp2,m") == 0)
  {
    return Command_Gp_2_M();
  }

  if (strcmp(command, "gp3,g") == 0)
  {
    return Command_Gp_3_G();
  }

  if (strcmp(command, "gp3,m") == 0)
  {
    return Command_Gp_3_M();
  }

  /* Ring1/2/3,g/m 分别执行对应圆环姿态的取物和释放动作。 */
  if (strcmp(command, "Ring1,g") == 0)
  {
    return Command_Ring_1_G();
  }

  if (strcmp(command, "Ring1,m") == 0)
  {
    return Command_Ring_1_M();
  }

  if (strcmp(command, "Ring2,g") == 0)
  {
    return Command_Ring_2_G();
  }

  if (strcmp(command, "Ring2,m") == 0)
  {
    return Command_Ring_2_M();
  }

  if (strcmp(command, "Ring3,g") == 0)
  {
    return Command_Ring_3_G();
  }

  if (strcmp(command, "Ring3,m") == 0)
  {
    return Command_Ring_3_M();
  }

  /* gr,1/2/3 使用圆环对应取物姿态从地面夹取，再放回自身转盘位置。 */
  /* rt,source_slot,target_ring / rg,source_ring,target_slot */
  if (strncmp(command, "rt,", 3) == 0 || strncmp(command, "rg,", 3) == 0)
  {
    char *transfer_separator = strchr(command + 3, ',');
    float source_value;
    float target_value;
    if ((transfer_separator == NULL) ||
        (strchr(transfer_separator + 1, ',') != NULL))
    {
      return false;
    }
    *transfer_separator = '\0';
    if (!Command_Control_Parse_Value(command + 3, &source_value) ||
        !Command_Control_Parse_Value(transfer_separator + 1, &target_value) ||
        source_value < 1.0f || source_value > 3.0f ||
        target_value < 1.0f || target_value > 3.0f ||
        source_value != (float)(uint8_t)source_value ||
        target_value != (float)(uint8_t)target_value)
    {
      return false;
    }
    return (command[1] == 't')
        ? Command_Rt((uint8_t)source_value, (uint8_t)target_value)
        : Command_Rg((uint8_t)source_value, (uint8_t)target_value);
  }

  if (strcmp(command, "gr,1") == 0)
  {
    return Command_Gr_1();
  }

  if (strcmp(command, "gr,2") == 0)
  {
    return Command_Gr_2();
  }

  if (strcmp(command, "gr,3") == 0)
  {
    return Command_Gr_3();
  }

  /* p1/p2/p3 分别执行 Claw,p 后再执行对应的 pp 命令。 */
  if (strcmp(command, "p1") == 0)
  {
    return Command_P1();
  }

  if (strcmp(command, "p2") == 0)
  {
    return Command_P2();
  }

  if (strcmp(command, "p3") == 0)
  {
    return Command_P3();
  }

  /* g1/g2/g3 分别执行 Claw,g 后再执行对应的 pp 命令。 */
  if (strcmp(command, "g1") == 0)
  {
    return Command_G1();
  }

  if (strcmp(command, "g2") == 0)
  {
    return Command_G2();
  }

  if (strcmp(command, "g3") == 0)
  {
    return Command_G3();
  }
  
  if(strcmp(command, "End") == 0)
  {
    return Command_End();
  }

  separator = strchr(command, ',');
  if ((separator == NULL) ||(separator == command) ||(*(separator + 1) == '\0'))
  {
    return false;
  }

  *separator = '\0';

  /* S,x,y 是斜线位移：x 为前后方向，y 为左右方向。 */
  if (strcmp(command, "S") == 0)
  {
    second_separator = strchr(separator + 1, ',');
    if ((second_separator == NULL) ||(second_separator == separator + 1) ||(*(second_separator + 1) == '\0') ||(strchr(second_separator + 1, ',') != NULL))
    {
      return false;
    }

    *second_separator = '\0';
    if (!Command_Control_Parse_Value(separator + 1, &first_value) ||!Command_Control_Parse_Value(second_separator + 1, &second_value))
    {
      return false;
    }

    return Chassis_Move_Slope(first_value, second_value);
  }

  if (strcmp(command, "Up") == 0)
  {
    if (!Command_Control_Parse_Signed_Pulses(separator + 1, &pulse_delta))
    {
      return false;
    }

    if ((*(separator + 1) == '-') || (pulse_delta < 0))
    {
      return false;
    }

    return Arm_Lift_To((uint32_t)pulse_delta);
  }

  if (strcmp(command, "Pu") == 0)
  {
    if (!Command_Control_Parse_Signed_Pulses(separator + 1, &pulse_delta))
    {
      return false;
    }

    if ((*(separator + 1) == '-') || (pulse_delta < 0))
    {
      return false;
    }

    return Arm_Extend_To((uint32_t)pulse_delta);
  }

  if (strcmp(command, "Dm") == 0)
  {
    if ((strchr(separator + 1, ',') != NULL) ||
        !Command_Control_Parse_Value(separator + 1, &first_value) ||
        (first_value < COMMAND_CONTROL_DM_POSITION_MIN) ||
        (first_value > COMMAND_CONTROL_DM_POSITION_MAX))
    {
      return false;
    }

    return Command_Control_Set_Dm_Target_Position(first_value);
  }

  /* 普通单参数命令不允许再出现第二个逗号。 */
  if (strchr(separator + 1, ',') != NULL ||!Command_Control_Parse_Value(separator + 1, &first_value) ||(first_value <= 0.0f))
  {
    return false;
  }

  /* 每个分支都直接对应一个底盘动作，便于从协议追到底层函数。 */
  if (strcmp(command, "F") == 0)
  {
    return Chassis_Forward(first_value);
  }
  if (strcmp(command, "B") == 0)
  {
    return Chassis_Backward(first_value);
  }
  if (strcmp(command, "L") == 0)
  {
    return Chassis_Move_Left(first_value);
  }
  if (strcmp(command, "R") == 0)
  {
    return Chassis_Move_Right(first_value);
  }
  if (strcmp(command, "CW") == 0)
  {
    return Chassis_Rotate_CW(first_value);
  }
  if (strcmp(command, "CCW") == 0)
  {
    return Chassis_Rotate_CCW(first_value);
  }
  
  return false;
}
