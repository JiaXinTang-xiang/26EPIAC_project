#ifndef _CAMERA_REVICE_H_
#define _CAMERA_REVICE_H_

#include "communication_config.h"
#include "stm32h7xx_hal.h"
#include "usart.h"
#include "mission_data.h"
#include "ring_target_mapper.h"

#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#define CAMERA_REVICE_MAX_PAYLOAD_SIZE 128U
#define CAMERA_REVICE_RING_FLAG_STAGED 0x02U

typedef enum
{
  CAMERA_REVICE_MSG_HEARTBEAT = 0x01U,
  CAMERA_REVICE_MSG_ACK = 0x02U,
  CAMERA_REVICE_MSG_QR_RESULT = 0x10U,
  CAMERA_REVICE_MSG_CHASSIS_SPEED = 0x22U,
  CAMERA_REVICE_MSG_GRAB_READY = 0x23U,
  CAMERA_REVICE_MSG_CHASSIS_POSITION = 0x24U,
  CAMERA_REVICE_MSG_BATCH_GRAB_READY = 0x25U,
  CAMERA_REVICE_MSG_BATCH_POSITION = 0x26U,
  CAMERA_REVICE_MSG_RING_RESULT = 0x30U,
  CAMERA_REVICE_MSG_SET_MODE = 0x80U,
  CAMERA_REVICE_MSG_TARGET_COLOR = 0x81U,
  CAMERA_REVICE_MSG_RESET = 0x83U,
  CAMERA_REVICE_MSG_PICK_BATCH_START = 0x86U,
  CAMERA_REVICE_MSG_PICK_ITEM_RESULT = 0x87U
} Camera_Revice_MessageType_t;

typedef MissionTask_t Camera_Revice_QrTask_t;

typedef struct
{
  uint8_t valid;
  int16_t vx_mm_s;
  int16_t vy_mm_s;
  int16_t vw_mrad_s;
  uint8_t confidence;
  uint8_t flags;
} Camera_Revice_Speed_t;

/* 摄像头输出的底盘位置误差，单位 mm；下位机负责将误差转换为速度。 */
typedef struct
{
  uint8_t valid;
  int16_t x_error_mm;
  int16_t y_error_mm;
  uint8_t confidence;
  uint8_t flags;
} Camera_Revice_Position_t;

typedef RingTargetVisionSample_t Camera_Revice_RingResult_t;

typedef struct
{
  uint8_t valid;
  uint8_t color;
  uint16_t distance_mm;
  int16_t ex_px;
  int16_t ey_px;
  uint8_t confidence;
  uint8_t flags;
} Camera_Revice_GrabReady_t;

/* 启动/处理：UART7 DMA 中断只入队，RxTask 组帧，控制任务调用 Process 应用完整消息。 */
void Camera_Revice_Start(void);
void Camera_Revice_Process(void);
void Camera_Revice_RequestRxRecovery(void);  // 仅控制任务调用，不重置相机会话或机构
bool Camera_Revice_ReceiveProcess(uint16_t budget);
void Camera_Revice_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size);
void Camera_Revice_ErrorCallback(UART_HandleTypeDef *huart);
uint32_t Camera_Revice_GetQueueOverflowCount(void);

/* 解析串口屏或调试通道传来的 156+123+516+231 格式二维码。 */
bool Camera_Revice_ParseQrText(const char *text);
bool Camera_Revice_TakeQrTask(Camera_Revice_QrTask_t *task);
void Camera_Revice_ClearQrTask(void);
bool Camera_Revice_TakeGrabReady(Camera_Revice_GrabReady_t *ready);
void Camera_Revice_ClearGrabReady(void);
void Camera_Revice_ClearPosition(void);
bool Camera_Revice_GetSpeed(Camera_Revice_Speed_t *speed);
/* Staged ring motion is a matched 0x22 speed + 0x24 position pair. */
bool Camera_Revice_GetRingSpeed(const Camera_Revice_Position_t *position,
                               Camera_Revice_Speed_t *speed);
bool Camera_Revice_SpeedTimedOut(uint32_t timeout_ms);
bool Camera_Revice_GetPosition(Camera_Revice_Position_t *position);
/* Read the latest ring alignment frame without consuming the continuous cache. */
bool Camera_Revice_TakePosition(Camera_Revice_Position_t *position);
bool Camera_Revice_PositionTimedOut(uint32_t timeout_ms);
bool Camera_Revice_PositionWarnTimedOut(uint32_t timeout_ms);
bool Camera_Revice_PositionRetryTimedOut(uint32_t timeout_ms);
/* 读取最近一帧三圆环像素中心；查询不消费缓存，调用方负责检查新鲜度。 */
bool Camera_Revice_GetRingResult(Camera_Revice_RingResult_t *result);

/* 下位机通知摄像头：0 空闲，1 二维码，2 物块识别。 */
bool Camera_Revice_SendSetMode(uint8_t mode);
bool Camera_Revice_TakeSetModeAck(uint8_t *mode, uint8_t *status);
bool Camera_Revice_SendTargetColor(uint8_t color);
bool Camera_Revice_TakeTargetColorAck(uint8_t *status);
bool Camera_Revice_SendReset(void);

/* Batch caches never consume legacy ring/stack observations. Prepare/select
 * establish freshness once; retransmitting a command preserves its sequence. */
bool Camera_Revice_PreparePickBatch(uint16_t session, uint8_t batch,
                                   const uint8_t colors[3]);
bool Camera_Revice_SelectBatchItem(uint16_t session, uint8_t index, uint8_t color);
void Camera_Revice_EndPickBatch(void);
bool Camera_Revice_SendPickBatchStart(void);
bool Camera_Revice_TakePickBatchStartAck(uint8_t *status);
bool Camera_Revice_SendPickItemResult(uint16_t session, uint8_t index, uint8_t result);
bool Camera_Revice_TakePickItemResultAck(uint8_t *status);
bool Camera_Revice_SendPickBatchIdle(void);
bool Camera_Revice_TakePickBatchIdleAck(uint8_t *status);
bool Camera_Revice_GetBatchPosition(Camera_Revice_Position_t *position);
bool Camera_Revice_TakeBatchGrabReady(Camera_Revice_GrabReady_t *ready);
bool Camera_Revice_BatchPositionTimedOut(uint32_t timeout_ms);

bool Camera_Revice_GetLastError(uint8_t *error_code);

#endif
