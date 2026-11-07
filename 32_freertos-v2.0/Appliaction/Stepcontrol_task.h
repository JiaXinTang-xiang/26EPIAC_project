/**
 * @file    Stepcontrol_task.h
 * @brief   步进电机反馈采集任务；运动流程统一写在Runmap_task.c
 */

#ifndef STEPCONTROL_TASK_H
#define STEPCONTROL_TASK_H

#include "bsp.h"
#include "can_driver.h"   // CAN_Message_t（Stepcontrol_RxHandle 的参数类型）

#define STEP_MOTOR_COUNT 4
extern int16_t speed_rpm[STEP_MOTOR_COUNT];
extern int32_t position[STEP_MOTOR_COUNT]; 
extern volatile uint32_t stepctrl_overrun_count;

/* 收齐一轮四个新位置后发布；是依次查询，不是硬件同时采样。 */
typedef struct {
    int32_t position[STEP_MOTOR_COUNT];
    uint32_t number;
    uint32_t started_tick;   // 本批ID1查询发出时刻；用于确认整批均在本段待发之后采集
    uint32_t completed_tick; // 收齐四轮完整位置的时刻；不是四轮同时采样
} StepcontrolPositionBatch;
HAL_StatusTypeDef Stepcontrol_GetPositionBatch(StepcontrolPositionBatch *batch);
void Stepcontrol_FeedbackPoll(void); // 一次只保留一台未完成的位置查询

void StepMotor_Callback(Struct_CAN_Rx_Buffer *rx_buf);

/**
 * @brief  步进电机反馈任务入口，每2ms推进一次请求/完整应答
 * @note   只采集位置，不在这里发送运动指令或刷新OLED
 */
void Stepcontrol_task(void *pvParameters);

#if ROSE_DEBUG_OLED
/* 只能由OLED刷新任务调用，保证屏幕GRAM只有一个运行期写入者。 */
void Stepcontrol_OLED_Render(void);
#endif

/**
 * @brief  CAN 接收回调（Stepcontrol_task.c 的 StepMotor_Callback）分发的扩展帧入口
 * @param  msg 一条完整的扩展帧 CAN 消息
 * @note   当前把帧交给 StepMotor_ParseReply() 解析电机应答；
 *         以后有其它经 CAN 收发的步进电机数据，在这里扩展分派
 */
void Stepcontrol_RxHandle(const CAN_Message_t *msg);

#endif
