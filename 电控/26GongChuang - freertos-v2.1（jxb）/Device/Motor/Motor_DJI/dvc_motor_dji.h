/**
 * @file dvc_motor_dji.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 大疆电机配置与操作
 * @version 1.2
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2024-01-01 1.1 官方6020驱动更新, 适配电压控制与电流控制
 * @date 2024-03-07 1.2 新增功率控制接口与相关函数
 * @date 2026-09-21 1.3 修改成纯C(类改为结构体, 方法改为函数, 首个参数传入结构体指针)
 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 */

#ifndef DVC_MOTOR_DJI_H
#define DVC_MOTOR_DJI_H

/* Includes ------------------------------------------------------------------*/

#include "alg_pid.h"
#include "drv_can.h"

/* Exported macros -----------------------------------------------------------*/

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 大疆状态
 *
 */
typedef enum Enum_Motor_DJI_Status
{
    Motor_DJI_Status_DISABLE = 0,
    Motor_DJI_Status_ENABLE,
} Enum_Motor_DJI_Status;

/**
 * @brief 大疆电机的ID枚举类型
 *
 */
typedef enum Enum_Motor_DJI_ID
{
    Motor_DJI_ID_0x201 = 1,
    Motor_DJI_ID_0x202,
    Motor_DJI_ID_0x203,
    Motor_DJI_ID_0x204,
    Motor_DJI_ID_0x205,
    Motor_DJI_ID_0x206,
    Motor_DJI_ID_0x207,
    Motor_DJI_ID_0x208,
    Motor_DJI_ID_0x209,
    Motor_DJI_ID_0x20A,
    Motor_DJI_ID_0x20B,
} Enum_Motor_DJI_ID;

/**
 * @brief 大疆电机控制方式
 *
 */
typedef enum Enum_Motor_DJI_Control_Method
{
    Motor_DJI_Control_Method_VOLTAGE = 0,
    Motor_DJI_Control_Method_CURRENT,
    Motor_DJI_Control_Method_TORQUE,
    Motor_DJI_Control_Method_OMEGA,
    Motor_DJI_Control_Method_ANGLE,
} Enum_Motor_DJI_Control_Method;

/**
 * @brief 大疆电机驱动版本, 影响GM6020电机驱动方式
 *
 */
typedef enum Enum_Motor_DJI_GM6020_Driver_Version
{
    Motor_DJI_GM6020_Driver_Version_DEFAULT = 0,
    Motor_DJI_GM6020_Driver_Version_2023,
} Enum_Motor_DJI_GM6020_Driver_Version;

/**
 * @brief 是否开启功率控制, 此时电机须电流作为输出模式, 不可电压控制
 *
 */
typedef enum Enum_Motor_DJI_Power_Limit_Status
{
    Motor_DJI_Power_Limit_Status_DISABLE = 0,
    Motor_DJI_Power_Limit_Status_ENABLE,
} Enum_Motor_DJI_Power_Limit_Status;

/**
 * @brief 大疆电机源数据
 *
 */
typedef struct Struct_Motor_DJI_CAN_Rx_Data
{
    uint16_t Encoder_Reverse;   //编码器反向, 处理大小端后为uint16_t
    int16_t Omega_Reverse;      //角速度反向, 处理大小端后为int16_t
    int16_t Current_Reverse;    //电流反向, 处理大小端后为int16_t
    uint8_t Temperature;        //温度
    uint8_t Reserved;           //保留
} __attribute__((packed)) Struct_Motor_DJI_CAN_Rx_Data;

/**
 * @brief 大疆电机经过处理的数据
 *
 */
typedef struct Struct_Motor_DJI_Rx_Data
{
    float Now_Angle;
    float Now_Omega;
    float Now_Current;
    float Now_Temperature;
    float Now_Power;
    uint32_t Pre_Encoder;
    int32_t Total_Encoder;
    int32_t Total_Round;
} Struct_Motor_DJI_Rx_Data;

/**
 * @brief Reusable, GM6020无刷电机, 单片机控制输出电压, 新驱动支持电流
 *
 */
typedef struct Struct_Motor_DJI_GM6020
{
    // PID角度环控制
    Struct_PID PID_Angle;
    // PID角速度环控制
    Struct_PID PID_Omega;
    // PID电流环控制
    Struct_PID PID_Current;

    // 初始化相关变量

    // 绑定的CAN
    Struct_CAN_Manage_Object *CAN_Manage_Object;
    // 收数据绑定的CAN ID, C6系列0x201~0x208, GM系列0x205~0x20b
    Enum_Motor_DJI_ID CAN_Rx_ID;
    // 发送缓存区
    uint8_t *Tx_Data;
    // 编码器偏移
    int32_t Encoder_Offset;
    // 电机驱动方式
    Enum_Motor_DJI_GM6020_Driver_Version Driver_Version;
    // 是否开启功率控制
    Enum_Motor_DJI_Power_Limit_Status Power_Limit_Status;
    // 最大电压
    float Voltage_Max;
    // 最大电流
    float Current_Max;

    // 常量

    // 功率计算系数
    float Power_K_0;
    float Power_K_1;
    float Power_K_2;
    float Power_A;

    // 一圈编码器刻度
    uint16_t Encoder_Num_Per_Round;

    // 电压到输出的转化系数
    float Voltage_To_Out;
    // 电流到输出的转化系数
    float Current_To_Out;
    // 理论最大输出电压
    float Theoretical_Output_Voltage_Max;
    // 理论最大输出电流
    float Theoretical_Output_Current_Max;

    // 内部变量

    // 当前时刻的电机接收flag
    uint32_t Flag;
    // 前一时刻的电机接收flag
    uint32_t Pre_Flag;
    // 输出量
    float Out;

    // 读变量

    // 电机状态
    Enum_Motor_DJI_Status Motor_DJI_Status;
    // 电机对外接口信息
    Struct_Motor_DJI_Rx_Data Rx_Data;
    // 下一时刻的功率估计值, W
    float Power_Estimate;

    // 写变量

    // 读写变量

    // 电机控制方式
    Enum_Motor_DJI_Control_Method Motor_DJI_Control_Method;
    // 目标的角度, rad
    float Target_Angle;
    // 目标的速度, rad/s
    float Target_Omega;
    // 目标的电流, A
    float Target_Current;
    // 目标的电压, V
    float Target_Voltage;
    // 前馈的速度, rad/s
    float Feedforward_Omega;
    // 前馈的电流, A
    float Feedforward_Current;
    // 前馈的电压, V
    float Feedforward_Voltage;

    // 功率衰减因数
    float Power_Factor;
} Struct_Motor_DJI_GM6020;

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 电机初始化
 *
 * @param self 电机结构体指针
 * @param hcan 绑定的CAN总线
 * @param __CAN_Rx_ID 绑定的CAN ID
 * @param __Motor_DJI_Control_Method 电机控制方式
 * @param __Encoder_Offset 编码器偏移
 * @param __Driver_Version 6020电机驱动方式
 * @param __Power_Limit_Status 是否开启功率控制
 * @param __Voltage_Max 最大速度, 需根据不同负载测量后赋值, 也就开环输出用得到, 不过我感觉应该没有奇葩喜欢开环输出这玩意
 * @param __Current_Max 最大电流
 */
void Motor_DJI_GM6020_Init(Struct_Motor_DJI_GM6020 *self, CAN_HandleTypeDef *hcan, Enum_Motor_DJI_ID __CAN_Rx_ID, Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method, int32_t __Encoder_Offset, Enum_Motor_DJI_GM6020_Driver_Version __Driver_Version, Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status, float __Voltage_Max, float __Current_Max);

/**
 * @brief 获取最大电压
 *
 * @param self 电机结构体指针
 * @return float 最大电压
 */
static inline float Motor_DJI_GM6020_Get_Voltage_Max(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Voltage_Max);
}

/**
 * @brief 获取最大电流
 *
 * @param self 电机结构体指针
 * @return float 最大电流
 */
static inline float Motor_DJI_GM6020_Get_Current_Max(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Current_Max);
}

/**
 * @brief 获取理论最大输出电压
 *
 * @param self 电机结构体指针
 * @return float 理论最大输出电压
 */
static inline float Motor_DJI_GM6020_Get_Theoretical_Output_Voltage_Max(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Theoretical_Output_Voltage_Max);
}

/**
 * @brief 获取理论最大输出电流
 *
 * @param self 电机结构体指针
 * @return float 理论最大输出电流
 */
static inline float Motor_DJI_GM6020_Get_Theoretical_Output_Current_Max(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Theoretical_Output_Current_Max);
}

/**
 * @brief 获取电机状态
 *
 * @param self 电机结构体指针
 * @return Enum_Motor_DJI_Status 电机状态
 */
static inline Enum_Motor_DJI_Status Motor_DJI_GM6020_Get_Status(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Motor_DJI_Status);
}

/**
 * @brief 获取当前的角度, rad
 *
 * @param self 电机结构体指针
 * @return float 当前的角度, rad
 */
static inline float Motor_DJI_GM6020_Get_Now_Angle(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Rx_Data.Now_Angle);
}

/**
 * @brief 获取当前的速度, rad/s
 *
 * @param self 电机结构体指针
 * @return float 当前的速度, rad/s
 */
static inline float Motor_DJI_GM6020_Get_Now_Omega(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Rx_Data.Now_Omega);
}

/**
 * @brief 获取当前的电流, A
 *
 * @param self 电机结构体指针
 * @return float 当前的电流, A
 */
static inline float Motor_DJI_GM6020_Get_Now_Current(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Rx_Data.Now_Current);
}

/**
 * @brief 获取当前的温度, K
 *
 * @param self 电机结构体指针
 * @return float 当前的温度, K
 */
static inline float Motor_DJI_GM6020_Get_Now_Temperature(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Rx_Data.Now_Temperature);
}

/**
 * @brief 获取当前的功率, W
 *
 * @param self 电机结构体指针
 * @return float 当前的功率, W
 */
static inline float Motor_DJI_GM6020_Get_Now_Power(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Rx_Data.Now_Power);
}

/**
 * @brief 获取下一时刻的功率估计值, W
 *
 * @param self 电机结构体指针
 * @return float 下一时刻的功率估计值, W
 */
static inline float Motor_DJI_GM6020_Get_Power_Estimate(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Power_Estimate);
}

/**
 * @brief 获取电机控制方式
 *
 * @param self 电机结构体指针
 * @return Enum_Motor_DJI_Control_Method 电机控制方式
 */
static inline Enum_Motor_DJI_Control_Method Motor_DJI_GM6020_Get_Control_Method(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Motor_DJI_Control_Method);
}

/**
 * @brief 获取目标的角度, rad
 *
 * @param self 电机结构体指针
 * @return float 目标的角度, rad
 */
static inline float Motor_DJI_GM6020_Get_Target_Angle(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Target_Angle);
}

/**
 * @brief 获取目标的速度, rad/s
 *
 * @param self 电机结构体指针
 * @return float 目标的速度, rad/s
 */
static inline float Motor_DJI_GM6020_Get_Target_Omega(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Target_Omega);
}

/**
 * @brief 获取目标的电流
 *
 * @param self 电机结构体指针
 * @return float 目标的电流
 */
static inline float Motor_DJI_GM6020_Get_Target_Current(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Target_Current);
}

/**
 * @brief 获取输出量
 *
 * @param self 电机结构体指针
 * @return float 输出量
 */
static inline float Motor_DJI_GM6020_Get_Target_Voltage(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Target_Voltage);
}

/**
 * @brief 获取前馈的速度, rad/s
 *
 * @param self 电机结构体指针
 * @return float 前馈的速度, rad/s
 */
static inline float Motor_DJI_GM6020_Get_Feedforward_Omega(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Feedforward_Omega);
}

/**
 * @brief 获取前馈的电流, A
 *
 * @param self 电机结构体指针
 * @return float 前馈的电流, A
 */
static inline float Motor_DJI_GM6020_Get_Feedforward_Current(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Feedforward_Current);
}

/**
 * @brief 获取前馈的电压, V
 *
 * @param self 电机结构体指针
 * @return float 前馈的电压, V
 */
static inline float Motor_DJI_GM6020_Get_Feedforward_Voltage(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Feedforward_Voltage);
}

/**
 * @brief 获取功率衰减因数
 *
 * @param self 电机结构体指针
 * @return float 功率衰减因数
 */
static inline float Motor_DJI_GM6020_Get_Power_Factor(Struct_Motor_DJI_GM6020 *self)
{
    return (self->Power_Factor);
}

/**
 * @brief 设定电机控制方式
 *
 * @param self 电机结构体指针
 * @param __Motor_DJI_Control_Method 电机控制方式
 */
static inline void Motor_DJI_GM6020_Set_Control_Method(Struct_Motor_DJI_GM6020 *self, Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method)
{
    self->Motor_DJI_Control_Method = __Motor_DJI_Control_Method;
}

/**
 * @brief 设定目标的角度, rad
 *
 * @param self 电机结构体指针
 * @param __Target_Angle 目标的角度, rad
 */
static inline void Motor_DJI_GM6020_Set_Target_Angle(Struct_Motor_DJI_GM6020 *self, float __Target_Angle)
{
    self->Target_Angle = __Target_Angle;
}

/**
 * @brief 设定目标的速度, rad/s
 *
 * @param self 电机结构体指针
 * @param __Target_Omega 目标的速度, rad/s
 */
static inline void Motor_DJI_GM6020_Set_Target_Omega(Struct_Motor_DJI_GM6020 *self, float __Target_Omega)
{
    self->Target_Omega = __Target_Omega;
}

/**
 * @brief 设定目标的电流
 *
 * @param self 电机结构体指针
 * @param __Target_Current 目标的电流
 */
static inline void Motor_DJI_GM6020_Set_Target_Current(Struct_Motor_DJI_GM6020 *self, float __Target_Current)
{
    self->Target_Current = __Target_Current;
}

/**
 * @brief 设定输出量
 *
 * @param self 电机结构体指针
 * @param __Voltage 输出量
 */
static inline void Motor_DJI_GM6020_Set_Target_Voltage(Struct_Motor_DJI_GM6020 *self, float __Voltage)
{
    self->Target_Voltage = __Voltage;
}

/**
 * @brief 设定前馈的速度, rad/s
 *
 * @param self 电机结构体指针
 * @param __Feedforward_Omega 前馈的速度, rad/s
 */
static inline void Motor_DJI_GM6020_Set_Feedforward_Omega(Struct_Motor_DJI_GM6020 *self, float __Feedforward_Omega)
{
    self->Feedforward_Omega = __Feedforward_Omega;
}

/**
 * @brief 设定前馈的电流, A
 *
 * @param self 电机结构体指针
 * @param __Feedforward_Current 前馈的电流, A
 */
static inline void Motor_DJI_GM6020_Set_Feedforward_Current(Struct_Motor_DJI_GM6020 *self, float __Feedforward_Current)
{
    self->Feedforward_Current = __Feedforward_Current;
}

/**
 * @brief 设定前馈的电压, V
 *
 * @param self 电机结构体指针
 * @param __Feedforward_Voltage 前馈的电压, V
 */
static inline void Motor_DJI_GM6020_Set_Feedforward_Voltage(Struct_Motor_DJI_GM6020 *self, float __Feedforward_Voltage)
{
    self->Feedforward_Voltage = __Feedforward_Voltage;
}

/**
 * @brief 设定功率衰减因数
 *
 * @param self 电机结构体指针
 * @param __Power_Factor 功率衰减因数
 */
static inline void Motor_DJI_GM6020_Set_Power_Factor(Struct_Motor_DJI_GM6020 *self, float __Power_Factor)
{
    self->Power_Factor = __Power_Factor;
}

/**
 * @brief CAN通信接收回调函数
 *
 * @param self 电机结构体指针
 * @param Rx_Data 接收的数据
 */
void Motor_DJI_GM6020_CAN_RxCpltCallback(Struct_Motor_DJI_GM6020 *self, uint8_t *Rx_Data);

/**
 * @brief TIM定时器中断定期检测电机是否存活
 *
 * @param self 电机结构体指针
 */
void Motor_DJI_GM6020_TIM_100ms_Alive_PeriodElapsedCallback(Struct_Motor_DJI_GM6020 *self);

/**
 * @brief TIM定时器中断计算回调函数, 计算周期取决于电机反馈周期
 *
 * @param self 电机结构体指针
 */
void Motor_DJI_GM6020_TIM_Calculate_PeriodElapsedCallback(Struct_Motor_DJI_GM6020 *self);

/**
 * @brief TIM定时器中断功率控制善后计算回调函数, 计算周期取决于电机反馈周期
 *
 * @param self 电机结构体指针
 */
void Motor_DJI_GM6020_TIM_Power_Limit_After_Calculate_PeriodElapsedCallback(Struct_Motor_DJI_GM6020 *self);

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
