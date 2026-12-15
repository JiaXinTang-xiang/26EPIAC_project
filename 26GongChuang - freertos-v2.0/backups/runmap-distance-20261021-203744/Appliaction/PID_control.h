/**
 * @file    PID_control.h
 * @brief   PID 控制层 —— 后续所有 PID 相关的底层控制代码都写在这里
 *
 * 麦轮电机地址（俯视图）：
 *   04 左上        01 右上
 *   03 左下        02 右下
 *
 */
 
#ifndef PID_CONTROL_H
#define PID_CONTROL_H

#include "bsp.h"
#include "pid.h"

/* 麦轮电机地址（对应 stepmotor 的 addr 参数） */
#define MOTOR_FR 0x01   // 右上
#define MOTOR_RR 0x02   // 右下
#define MOTOR_RL 0x03   // 左下
#define MOTOR_FL 0x04   // 左上

extern int Run;
extern pid_type_def imu_pid;
extern float imu_params[3];
extern pid_type_def heading_hold_pid;     // 直行航向环，格式与imu_pid一致
extern float heading_hold_params[3];     // 航向环的{Kp, Ki, Kd}，在PID_control.c中集中调参
extern float Yaw_now;

void PID_Ctrl_Init(void);
static void Motor_Turn_Drive(fp32 out);
void Motor_Stop(void);
/**
 * @brief  麦轮原地转弯（角度环闭环）
 * @param  Turn_angle 旋转度数 -180° ~ +180°（正负与实际转向的对应关系以实测为准）
 * @retval 0 = 转弯中，需要继续周期调用；1 = 本次转弯完成
 *
 * @用法
 *   Run = 0;                                          	  // 发起新转弯前先清标志
 *   while/if (Motor_Turn(90) == 0) { vTaskDelay(10); }   // 原地转 90°（周期 ≥ 10ms）
 *
 */
int Motor_Turn(float Turn_angle);

/* 航向保持的初始保守参数：20ms周期调用，先低速架空验证修正方向。 */
#define HEADING_HOLD_MAX_TURN_RPM        30.0f  // 单侧最大差速修正量（RPM）
#define HEADING_HOLD_MAX_FORWARD_RPM    100.0f // 初次测试的前进速度上限（RPM）
#define HEADING_HOLD_DEADBAND_DEG        0.1f  // 航向误差绝对值<=0.1度时不修正；不是精度保证
#define HEADING_HOLD_IMU_TIMEOUT_MS     200U  // 角度帧超过此时间视为失联

/**
 * @brief  锁定绝对目标航向（当前实测JY62顺时针减小、逆时针增大），开始新的直行航向控制段
 * @note   与Motor_Turn()分开使用，不能与原跑图的位置模式同时下发电机指令。
 */
HAL_StatusTypeDef HeadingHold_Start(float target_yaw_deg);

/* 以当前车头朝向作为目标航向，适合首次低速直行标定。 */
HAL_StatusTypeDef HeadingHold_StartCurrent(void);

/**
 * @brief  每20ms调用一次：根据航向误差修正左右轮转速并发送CAN速度指令
 * @param  forward_rpm 前进基础转速，0~HEADING_HOLD_MAX_FORWARD_RPM；不处理横移/倒车
 * @retval HAL_OK 已将四轮速度指令送入CAN发送队列；其余值表示无法继续控制
 */
HAL_StatusTypeDef HeadingHold_UpdateForward(float forward_rpm);

/* 停止航向控制并向四轮发送零速；软件停轮不能代替硬件急停。 */
void HeadingHold_Stop(void);

/* 读取上一次航向误差，单位为度，正值表示需要逆时针修正。 */
float HeadingHold_GetError(void);

/* 最终单侧差速修正量U，单位RPM；正值对应顺时针修正，停车后为0。 */
float HeadingHold_GetCorrection(void);

/* OLED调试用：右侧ID1/2、左侧ID3/4的下发目标RPM，两指针均须有效；非实测值。 */
void HeadingHold_GetWheelTargets(float *right_rpm, float *left_rpm);

#endif
