/*
 * can_driver.h
 * 简单的 CAN 发送封装，支持标准帧/扩展帧、遥控帧、数据帧，超过 8 字节自动拆包
 */
#ifndef __CAN_DRIVER_H__
#define __CAN_DRIVER_H__

#include "main.h"
#include <stdint.h>

/* 调度器启动前调用一次；创建优先级继承互斥锁，保护整条多包发送。 */
HAL_StatusTypeDef CAN_Driver_InitTxMutex(void);

/* 在任务或启动初始化中调用，不能在中断中等待发送。
 * HAL_OK 表示所有分包已发送成功，不代表驱动器已执行，仍要核对应答。
 * 超时返回 HAL_TIMEOUT，失败返回 HAL_ERROR；不在长临界区内调用。 */

// 发送标准数据帧（11 位 ID）。len 任意长度，会自动拆分为多个 8 字节包。
HAL_StatusTypeDef CAN_Driver_SendStandardData(uint16_t stdId, const uint8_t *data, uint32_t len, uint32_t timeout_ms);

// 发送扩展数据帧（29 位 ID）。len 任意长度，会自动拆分为多个 8 字节包。
HAL_StatusTypeDef CAN_Driver_SendExtendedData(uint32_t extId, const uint8_t *data, uint32_t len, uint32_t timeout_ms);

// 发送标准遥控帧（RTR），len 指定请求的数据长度（会拆分每帧最多 8）。
HAL_StatusTypeDef CAN_Driver_SendStandardRemote(uint16_t stdId, uint32_t len, uint32_t timeout_ms);

// 发送扩展遥控帧（RTR），len 指定请求的数据长度（会拆分每帧最多 8）。
HAL_StatusTypeDef CAN_Driver_SendExtendedRemote(uint32_t extId, uint32_t len, uint32_t timeout_ms);

// ============ 初始化和高层接口 ============

// 初始化 CAN（环回模式、启动、配置过滤器接收所有 ID）
HAL_StatusTypeDef CAN_Driver_Init(void);

// 结构体：接收的 CAN 消息
typedef struct {
  uint32_t id;           // 11 位标准 ID 或 29 位扩展 ID
  uint8_t is_extended;   // 1 表示扩展帧，0 表示标准帧
  uint8_t is_remote;     // 1 表示遥控帧
  uint8_t dlc;           // 数据长度（0-8）
  uint8_t data[8];       // 数据（最多 8 字节）
} CAN_Message_t;

// 从接收 FIFO 读取一条消息（无阻塞，返回 HAL_OK 表示有数据，HAL_BUSY 表示 FIFO 空）
HAL_StatusTypeDef CAN_Driver_GetRxMessage(CAN_Message_t *pmsg);

// 周期性处理：执行周期发送检查（每 100ms 发送一次测试帧）
void CAN_Driver_Process(void);

// 注册接收消息回调（可选，若不需要回调则无需调用）
typedef void (*CAN_RxCallback)(const CAN_Message_t *msg);
void CAN_Driver_SetRxCallback(CAN_RxCallback callback);

#endif // __CAN_DRIVER_H__
