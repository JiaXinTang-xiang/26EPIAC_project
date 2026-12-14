/**
 * @file alg_pid.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief PID算法
 * @version 0.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2026-09-21 0.2 修改成纯C(类改为结构体, 方法改为函数, 首个参数传入结构体指针)
 *
 * @copyright USTC-RoboWalker (c) 2023
 *
 */

#ifndef ALG_PID_H
#define ALG_PID_H

/* Includes ------------------------------------------------------------------*/

#include "tool_math.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 微分先行
 *
 */
typedef enum Enum_PID_D_First
{
    PID_D_First_DISABLE = 0,
    PID_D_First_ENABLE,
} Enum_PID_D_First;

/**
 * @brief Reusable, PID算法
 *
 */
typedef struct Struct_PID
{
    // 初始化相关常量

    // PID计时器周期, s
    float D_T;
    // 死区, Error在其绝对值内不输出
    float Dead_Zone;
    // 微分先行
    Enum_PID_D_First D_First;

    // 常量

    // 内部变量

    // 之前的当前值
    float Pre_Now;
    // 之前的目标值
    float Pre_Target;
    // 之前的输出值
    float Pre_Out;
    // 前向误差
    float Pre_Error;

    // 读变量

    // 输出值
    float Out;

    // 写变量

    // PID的P
    float K_P;
    // PID的I
    float K_I;
    // PID的D
    float K_D;
    // 前馈
    float K_F;

    // 积分限幅, 0为不限制
    float I_Out_Max;
    // 输出限幅, 0为不限制
    float Out_Max;

    // 变速积分定速内段阈值, 0为不限制
    float I_Variable_Speed_A;
    // 变速积分变速区间, 0为不限制
    float I_Variable_Speed_B;
    // 积分分离阈值, 需为正数, 0为不限制
    float I_Separate_Threshold;

    // 目标值
    float Target;
    // 当前值
    float Now;

    // 读写变量

    // 积分值
    float Integral_Error;

    // 内部函数
} Struct_PID;

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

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
void PID_Init(Struct_PID *self, float __K_P, float __K_I, float __K_D, float __K_F, float __I_Out_Max, float __Out_Max, float __D_T, float __Dead_Zone, float __I_Variable_Speed_A, float __I_Variable_Speed_B, float __I_Separate_Threshold, Enum_PID_D_First __D_First);

/**
 * @brief 获取积分值
 *
 * @param self PID结构体指针
 * @return float 积分值
 */
static inline float PID_Get_Integral_Error(Struct_PID *self)
{
    return (self->Integral_Error);
}

/**
 * @brief 获取输出值
 *
 * @param self PID结构体指针
 * @return float 输出值
 */
static inline float PID_Get_Out(Struct_PID *self)
{
    return (self->Out);
}

/**
 * @brief 设定PID的P
 *
 * @param self PID结构体指针
 * @param __K_P PID的P
 */
static inline void PID_Set_K_P(Struct_PID *self, float __K_P)
{
    self->K_P = __K_P;
}

/**
 * @brief 设定PID的I
 *
 * @param self PID结构体指针
 * @param __K_I PID的I
 */
static inline void PID_Set_K_I(Struct_PID *self, float __K_I)
{
    self->K_I = __K_I;
}

/**
 * @brief 设定PID的D
 *
 * @param self PID结构体指针
 * @param __K_D PID的D
 */
static inline void PID_Set_K_D(Struct_PID *self, float __K_D)
{
    self->K_D = __K_D;
}

/**
 * @brief 设定前馈
 *
 * @param self PID结构体指针
 * @param __K_F 前馈
 */
static inline void PID_Set_K_F(Struct_PID *self, float __K_F)
{
    self->K_F = __K_F;
}

/**
 * @brief 设定积分限幅, 0为不限制
 *
 * @param self PID结构体指针
 * @param __I_Out_Max 积分限幅, 0为不限制
 */
static inline void PID_Set_I_Out_Max(Struct_PID *self, float __I_Out_Max)
{
    self->I_Out_Max = __I_Out_Max;
}

/**
 * @brief 设定输出限幅, 0为不限制
 *
 * @param self PID结构体指针
 * @param __Out_Max 输出限幅, 0为不限制
 */
static inline void PID_Set_Out_Max(Struct_PID *self, float __Out_Max)
{
    self->Out_Max = __Out_Max;
}

/**
 * @brief 设定定速内段阈值, 0为不限制
 *
 * @param self PID结构体指针
 * @param __I_Variable_Speed_A 定速内段阈值, 0为不限制
 */
static inline void PID_Set_I_Variable_Speed_A(Struct_PID *self, float __I_Variable_Speed_A)
{
    self->I_Variable_Speed_A = __I_Variable_Speed_A;
}

/**
 * @brief 设定变速区间, 0为不限制
 *
 * @param self PID结构体指针
 * @param __I_Variable_Speed_B 变速区间, 0为不限制
 */
static inline void PID_Set_I_Variable_Speed_B(Struct_PID *self, float __I_Variable_Speed_B)
{
    self->I_Variable_Speed_B = __I_Variable_Speed_B;
}

/**
 * @brief 设定积分分离阈值, 需为正数, 0为不限制
 *
 * @param self PID结构体指针
 * @param __I_Separate_Threshold 积分分离阈值, 需为正数, 0为不限制
 */
static inline void PID_Set_I_Separate_Threshold(Struct_PID *self, float __I_Separate_Threshold)
{
    self->I_Separate_Threshold = __I_Separate_Threshold;
}

/**
 * @brief 设定目标值
 *
 * @param self PID结构体指针
 * @param __Target 目标值
 */
static inline void PID_Set_Target(Struct_PID *self, float __Target)
{
    self->Target = __Target;
}

/**
 * @brief 设定当前值
 *
 * @param self PID结构体指针
 * @param __Now 当前值
 */
static inline void PID_Set_Now(Struct_PID *self, float __Now)
{
    self->Now = __Now;
}

/**
 * @brief 设定积分, 一般用于积分清零
 *
 * @param self PID结构体指针
 * @param __Set_Integral_Error 积分值
 */
static inline void PID_Set_Integral_Error(Struct_PID *self, float __Integral_Error)
{
    self->Integral_Error = __Integral_Error;
}

/**
 * @brief PID调整值, 计算周期与D_T相同
 *
 * @param self PID结构体指针
 */
void PID_TIM_Calculate_PeriodElapsedCallback(Struct_PID *self);

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
