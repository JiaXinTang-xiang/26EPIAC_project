#ifndef CHASSIS_ARM_LINK_TASK_H
#define CHASSIS_ARM_LINK_TASK_H
#include <stdint.h>
/* USART1 DMA回调只搬数据。任务解析并向Runmap投递请求。 */
void ChassisArmLink_Rx(uint8_t *buffer, uint16_t size);
void ChassisArmLink_Task(void *argument);

/* IMU任务读取最新的机械臂就绪心跳，不等待串口。过期或收到未就绪时返回0。 */
uint8_t ChassisArmLink_IsArmReady(void);
#endif
