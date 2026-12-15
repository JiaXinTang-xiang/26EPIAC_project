#ifndef COMMUNICATION_TASK_H
#define COMMUNICATION_TASK_H

#include "bsp.h"

void Communication_task(void *pvParameters);
/* 每10ms由唯一通信任务非阻塞调用；回调只复制数据，不调用RTOS FromISR接口。
 * USART1保持原115200/8N1及IRQ优先级，发送帧缓存由通信模块持有到DMA完成。 */
void Communication_Process(void);
void My_UART_Callback(uint8_t *Buffer, uint16_t Length);

#endif

