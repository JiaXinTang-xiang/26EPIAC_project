/**
 * @file    pid_control.h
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

#endif
