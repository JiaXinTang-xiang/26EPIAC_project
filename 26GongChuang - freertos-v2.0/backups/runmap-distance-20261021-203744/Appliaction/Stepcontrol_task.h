/**
 * @file    Stepcontrol_task.h
 * @brief   步进电机控制任务（后续所有步进电机相关控制逻辑都写在这里）
 */

#ifndef STEPCONTROL_TASK_H
#define STEPCONTROL_TASK_H

#include "bsp.h"
#include "can_driver.h"   // CAN_Message_t（Stepcontrol_RxHandle 的参数类型）

#define STEP_MOTOR_COUNT 4
extern int16_t speed_rpm[STEP_MOTOR_COUNT];
extern int32_t position[STEP_MOTOR_COUNT]; 
extern volatile uint32_t stepctrl_overrun_count;

void StepMotor_Callback(Struct_CAN_Rx_Buffer *rx_buf);

/**
 * @brief  步进电机控制任务入口（由 freertos_start 创建，20ms 周期）
 * @note   当前功能：轮询读取 4 台电机的转速/位置并显示到 OLED
 */
void Stepcontrol_task(void *pvParameters);

#if ROSE_DEBUG_OLED
/* 只能由OLED刷新任务调用，保证屏幕GRAM只有一个运行期写入者。 */
void Stepcontrol_OLED_Render(void);
#endif

/**
 * @brief  CAN 接收回调（Communication_task.c 的 StepMotor_Callback）分发的扩展帧入口
 * @param  msg 一条完整的扩展帧 CAN 消息
 * @note   当前把帧交给 StepMotor_ParseReply() 解析电机应答；
 *         以后有其它经 CAN 收发的步进电机数据，在这里扩展分派
 */
void Stepcontrol_RxHandle(const CAN_Message_t *msg);

#endif
