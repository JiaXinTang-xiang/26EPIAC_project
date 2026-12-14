/**
 * @file    stepper_feedback_task.h
 * @brief   两轴速度、位置后台反馈及CAN接收分派
 */
#ifndef STEPPER_FEEDBACK_TASK_H
#define STEPPER_FEEDBACK_TASK_H

#include "bsp.h"
#include "can_driver.h"

#define STEP_MOTOR_COUNT 2
extern int16_t speed_rpm[STEP_MOTOR_COUNT];
extern int32_t position[STEP_MOTOR_COUNT];

/* CAN中断入口，将电机扩展帧交给反馈解析。 */
void StepMotor_Callback(Struct_CAN_Rx_Buffer *rx_buf);

/* 仅回零完成后每20ms发送一条速度或位置查询，两轴一轮80ms。 */
void StepperFeedback_Task(void *pvParameters);

/* 完整扩展帧入口，由底层解析应答并更新反馈缓存。 */
void StepperFeedback_Receive(const CAN_Message_t *msg);

#endif
