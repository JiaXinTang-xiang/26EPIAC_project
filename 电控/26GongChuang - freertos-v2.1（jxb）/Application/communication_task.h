#ifndef COMMUNICATION_TASK_H
#define COMMUNICATION_TASK_H

#include "bsp.h"

/* UART DMA回调只复制接收数据，通信任务负责解释指令。 */
void ArmLink_ChassisRx(uint8_t *buffer, uint16_t size);
void ArmLink_ScreenRx(uint8_t *buffer, uint16_t size);
void ArmLink_HostRx(uint8_t *buffer, uint16_t size);
void Communication_task(void *pvParameters);
void My_UART_Callback(uint8_t *Buffer, uint16_t Length);

#endif

