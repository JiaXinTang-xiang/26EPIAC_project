/**
 * @file alg_pid.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief PID算法
 * @version 0.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2026-09-21 0.2 修改成纯C(类改为结构体, 方法改为函数, 首个参数传入结构体指针)
 *
 * @copyright USTC-RoboWalker (c) 2023
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_pid.h"
#include <string.h>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief PID初始化
 *
 * @param self PID结构体指针
 * @param __K_P P值
 * @param __K_I I值
 * @param __K_D D值
 * @param __K_F 前馈
 * @param __I_Out_Max 积分限幅
 * @param __Out_Max 输出限幅
 * @param __D_T 时间片长度
 * @param __Dead_Zone 死区误差阈值
 * @param __I_Variable_Speed_A 变速积分误差阈值A
 * @param __I_Variable_Speed_B 变速积分误差阈值B
 * @param __I_Separate_Threshold 积分分离误差阈值
 * @param __D_First 是否开启微分先行
 */
void PID_Init(Struct_PID *self, float __K_P, float __K_I, float __K_D, float __K_F, float __I_Out_Max, float __Out_Max, float __D_T, float __Dead_Zone, float __I_Variable_Speed_A, float __I_Variable_Speed_B, float __I_Separate_Threshold, Enum_PID_D_First __D_First)
{
    // 成员默认初始化(原C++类内初始化)
    memset(self, 0, sizeof(Struct_PID));

    self->K_P = __K_P;
    self->K_I = __K_I;
    self->K_D = __K_D;
    self->K_F = __K_F;
    self->I_Out_Max = __I_Out_Max;
    self->Out_Max = __Out_Max;
    self->D_T = __D_T;
    self->Dead_Zone = __Dead_Zone;
    self->I_Variable_Speed_A = __I_Variable_Speed_A;
    self->I_Variable_Speed_B = __I_Variable_Speed_B;
    self->I_Separate_Threshold = __I_Separate_Threshold;
    self->D_First = __D_First;
}

/**
 * @brief PID调整值, 计算周期与D_T相同
 *
 * @param self PID结构体指针
 * @return float 输出值
 */
void PID_TIM_Calculate_PeriodElapsedCallback(Struct_PID *self)
{
    // P输出
    float p_out = 0.0f;
    // I输出
    float i_out = 0.0f;
    // D输出
    float d_out = 0.0f;
    // F输出
    float f_out = 0.0f;
    // 误差
    float error;
    // 绝对值误差
    float abs_error;
    // 线性变速积分
    float speed_ratio;

    error = self->Target - self->Now;
    abs_error = Math_Abs(error);

    // 判断死区
    if (abs_error < self->Dead_Zone)
    {
        self->Target = self->Now;
        error = 0.0f;
        abs_error = 0.0f;
    }
    else if (error > 0.0f && abs_error > self->Dead_Zone)
    {
        error -= self->Dead_Zone;
    }
    else if (error < 0.0f && abs_error > self->Dead_Zone)
    {
        error += self->Dead_Zone;
    }

    // 计算p项

    p_out = self->K_P * error;

    // 计算i项

    if (self->I_Variable_Speed_A == 0.0f && self->I_Variable_Speed_B == 0.0f)
    {
        // 非变速积分
        speed_ratio = 1.0f;
    }
    else
    {
        // 变速积分
        if (abs_error <= self->I_Variable_Speed_A)
        {
            speed_ratio = 1.0f;
        }
        else if (self->I_Variable_Speed_A < abs_error && abs_error < self->I_Variable_Speed_B)
        {
            speed_ratio = (self->I_Variable_Speed_B - abs_error) / (self->I_Variable_Speed_B - self->I_Variable_Speed_A);
        }
        else if (abs_error >= self->I_Variable_Speed_B)
        {
            speed_ratio = 0.0f;
        }
    }
    // 积分限幅
    if (self->I_Out_Max != 0.0f)
    {
        Math_Constrain(&self->Integral_Error, -self->I_Out_Max / self->K_I, self->I_Out_Max / self->K_I);
    }
    if (self->I_Separate_Threshold == 0.0f)
    {
        // 没有积分分离
        self->Integral_Error += speed_ratio * self->D_T * error;
        i_out = self->K_I * self->Integral_Error;
    }
    else
    {
        // 有积分分离
        if (abs_error < self->I_Separate_Threshold)
        {
            // 不在积分分离区间上
            self->Integral_Error += speed_ratio * self->D_T * error;
            i_out = self->K_I * self->Integral_Error;
        }
        else
        {
            // 在积分分离区间上
            self->Integral_Error = 0.0f;
            i_out = 0.0f;
        }
    }

    // 计算d项

    if (self->D_First == PID_D_First_DISABLE)
    {
        // 没有微分先行
        d_out = self->K_D * (error - self->Pre_Error) / self->D_T;
    }
    else
    {
        // 微分先行使能
        d_out = -self->K_D * (self->Now - self->Pre_Now) / self->D_T;
    }

    // 计算前馈

    f_out = (self->Target - self->Pre_Target) * self->K_F;

    // 计算输出

    self->Out = p_out + i_out + d_out + f_out;

    // 输出限幅
    if (self->Out_Max != 0.0f)
    {
        Math_Constrain(&self->Out, -self->Out_Max, self->Out_Max);
    }

    // 善后工作
    self->Pre_Now = self->Now;
    self->Pre_Target = self->Target;
    self->Pre_Out = self->Out;
    self->Pre_Error = error;
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
