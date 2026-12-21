/**
 * @file    servo_control.h
 * @brief   夹爪与物料盘的 180° 位置舵机接口。
 * @note    使用前完成 MX_TIM4_Init()；该模块不创建 FreeRTOS 任务。
 */
#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include "stm32f4xx_hal.h"
#include "arm_config.h"

/* 夹爪使用 Servo4（PD15/TIM4_CH4），开合角度均为绝对目标值，由 arm_config.h 设置。 */

/* 最近一次成功设置的夹爪目标；不是舵机实际位置或到位反馈。 */
typedef enum {
    CLAW_STATE_UNKNOWN = 0,  /* 本次上电后尚无成功的开合指令 */
    CLAW_STATE_OPEN,         /* 最近一次成功设置为张开目标 */
    CLAW_STATE_CLOSED        /* 最近一次成功设置为闭合目标 */
} ClawState_t;

/* 设置张开/闭合目标；HAL_OK 表示指令已设置，不代表舵机已实际到位。 */
HAL_StatusTypeDef Claw_Open(void);
HAL_StatusTypeDef Claw_Close(void);

/* 按最近一次成功的指令切换；无有效指令时选择张开。
   上电自动张开指令成功时，第一次切换将选择闭合。 */
HAL_StatusTypeDef Claw_Toggle(void);

/* 读取最近一次成功的夹爪目标；上电会重新初始化，不保存到 Flash。 */
ClawState_t Claw_GetState(void);

/* 物料盘使用 Servo1（PD12/TIM4_CH1）。
   相对目标范围 -180~0°，顺时针为正。0° 对应上电的舵机 0° 端点。
   预期舵机指令角增加时转盘逆时针转动，实际方向需安装后确认。
   HAL_OK 表示目标已下发，PWM 持续输出以保持位置。 */
HAL_StatusTypeDef Tray_MoveTo(int16_t relative_deg);

/* 将 1、2、3 号仓转到取放口，分别对应原料调试从上电开始的三次入仓位置。
   调用前收起机械臂，成功后等待 TRAY_AFTER_PLACE_WAIT_MS 再伸出。 */
HAL_StatusTypeDef Tray_SelectSlot(uint8_t slot);

/* 从当前指令角走90度，下一步超出舵机行程时反向。 */
HAL_StatusTypeDef Tray_Step90(void);

/* 每次放置完且夹爪已抬升缩回后调用，目标依次为 -90°、-180°、0°。
   仅下发成功才推进工位。调用方负责留出转盘到位时间。
   当前目标无效或不在上述三个工位时返回 HAL_ERROR。 */
HAL_StatusTypeDef Tray_AdvanceAfterPick(void);

#endif /* SERVO_CONTROL_H */
