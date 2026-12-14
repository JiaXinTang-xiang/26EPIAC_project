/**
 * @file dvc_motor_dji.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief 大疆电机配置与操作
 * @version 1.2
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2024-01-01 1.1 官方6020驱动更新, 适配电压控制与电流控制
 * @date 2024-03-07 1.2 新增功率控制接口与相关函数, 24赛季定稿
 * @date 2026-09-21 1.3 修改成纯C(类改为结构体, 方法改为函数, 首个参数传入结构体指针)
 *
 * @copyright USTC-RoboWalker (c) 2023-2024
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "dvc_motor_dji.h"
#include <string.h>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

static void Data_Process(Struct_Motor_DJI_GM6020 *self);

static void PID_Calculate(Struct_Motor_DJI_GM6020 *self);

static void Power_Limit_Control(Struct_Motor_DJI_GM6020 *self);

static void Output(Struct_Motor_DJI_GM6020 *self);

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 分配CAN发送缓冲区
 *
 * @param hcan CAN编号
 * @param __CAN_ID CAN ID
 * @param __DJI_Motor_Driver_Version 大疆驱动版本, 当且仅当当前被分配电机为6020, 且是电流驱动新版本时选2023, 否则都是default
 * @return uint8_t* 缓冲区指针
 */
static uint8_t *allocate_tx_data(CAN_HandleTypeDef *hcan, Enum_Motor_DJI_ID __CAN_ID, Enum_Motor_DJI_GM6020_Driver_Version __DJI_Motor_Driver_Version)
{
    uint8_t *tmp_tx_data_ptr;
    if (hcan == &hcan1)
    {
        switch (__CAN_ID)
        {
        case (Motor_DJI_ID_0x201):
        {
            tmp_tx_data_ptr = &(CAN1_0x200_Tx_Data[0]);

            break;
        }
        case (Motor_DJI_ID_0x202):
        {
            tmp_tx_data_ptr = &(CAN1_0x200_Tx_Data[2]);

            break;
        }
        case (Motor_DJI_ID_0x203):
        {
            tmp_tx_data_ptr = &(CAN1_0x200_Tx_Data[4]);

            break;
        }
        case (Motor_DJI_ID_0x204):
        {
            tmp_tx_data_ptr = &(CAN1_0x200_Tx_Data[6]);

            break;
        }
        case (Motor_DJI_ID_0x205):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN1_0x1ff_Tx_Data[0]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN1_0x1fe_Tx_Data[0]);
            }

            break;
        }
        case (Motor_DJI_ID_0x206):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN1_0x1ff_Tx_Data[2]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN1_0x1fe_Tx_Data[2]);
            }

            break;
        }
        case (Motor_DJI_ID_0x207):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN1_0x1ff_Tx_Data[4]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN1_0x1fe_Tx_Data[4]);
            }

            break;
        }
        case (Motor_DJI_ID_0x208):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN1_0x1ff_Tx_Data[6]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN1_0x1fe_Tx_Data[6]);
            }

            break;
        }
        case (Motor_DJI_ID_0x209):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN1_0x2ff_Tx_Data[0]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN1_0x2fe_Tx_Data[0]);
            }

            break;
        }
        case (Motor_DJI_ID_0x20A):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN1_0x2ff_Tx_Data[2]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN1_0x2fe_Tx_Data[2]);
            }

            break;
        }
        case (Motor_DJI_ID_0x20B):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN1_0x2ff_Tx_Data[4]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN1_0x2fe_Tx_Data[4]);
            }

            break;
        }
        }
    }
    else if (hcan == &hcan2)
    {
        switch (__CAN_ID)
        {
        case (Motor_DJI_ID_0x201):
        {
            tmp_tx_data_ptr = &(CAN2_0x200_Tx_Data[0]);

            break;
        }
        case (Motor_DJI_ID_0x202):
        {
            tmp_tx_data_ptr = &(CAN2_0x200_Tx_Data[2]);

            break;
        }
        case (Motor_DJI_ID_0x203):
        {
            tmp_tx_data_ptr = &(CAN2_0x200_Tx_Data[4]);

            break;
        }
        case (Motor_DJI_ID_0x204):
        {
            tmp_tx_data_ptr = &(CAN2_0x200_Tx_Data[6]);

            break;
        }
        case (Motor_DJI_ID_0x205):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN2_0x1ff_Tx_Data[0]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN2_0x1fe_Tx_Data[0]);
            }

            break;
        }
        case (Motor_DJI_ID_0x206):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN2_0x1ff_Tx_Data[2]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN2_0x1fe_Tx_Data[2]);
            }

            break;
        }
        case (Motor_DJI_ID_0x207):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN2_0x1ff_Tx_Data[4]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN2_0x1fe_Tx_Data[4]);
            }

            break;
        }
        case (Motor_DJI_ID_0x208):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN2_0x1ff_Tx_Data[6]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN2_0x1fe_Tx_Data[6]);
            }

            break;
        }
        case (Motor_DJI_ID_0x209):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN2_0x2ff_Tx_Data[0]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN2_0x2fe_Tx_Data[0]);
            }

            break;
        }
        case (Motor_DJI_ID_0x20A):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN2_0x2ff_Tx_Data[2]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN2_0x2fe_Tx_Data[2]);
            }

            break;
        }
        case (Motor_DJI_ID_0x20B):
        {
            if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
            {
                tmp_tx_data_ptr = &(CAN2_0x2ff_Tx_Data[4]);
            }
            else if (__DJI_Motor_Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
            {
                tmp_tx_data_ptr = &(CAN2_0x2fe_Tx_Data[4]);
            }

            break;
        }
        }
    }
    return (tmp_tx_data_ptr);
}

/**
 * @brief 估计功率值
 *
 * @param K_0 电机建模系数
 * @param K_1 电机建模系数
 * @param K_2 电机建模系数
 * @param A 电机建模系数
 * @param Current 电流
 * @param Omega 角速度
 * @return
 */
static float power_calculate(float K_0, float K_1, float K_2, float A, float Current, float Omega)
{
    return (K_0 * Current * Omega + K_1 * Omega * Omega + K_2 * Current * Current + A);
}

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
void Motor_DJI_GM6020_Init(Struct_Motor_DJI_GM6020 *self, CAN_HandleTypeDef *hcan, Enum_Motor_DJI_ID __CAN_Rx_ID, Enum_Motor_DJI_Control_Method __Motor_DJI_Control_Method, int32_t __Encoder_Offset, Enum_Motor_DJI_GM6020_Driver_Version __Driver_Version, Enum_Motor_DJI_Power_Limit_Status __Power_Limit_Status, float __Voltage_Max, float __Current_Max)
{
    // 成员默认初始化(原C++类内初始化)
    memset(self, 0, sizeof(Struct_Motor_DJI_GM6020));

    // 功率计算系数
    self->Power_K_0 = 0.8130f;
    self->Power_K_1 = -0.0005f;
    self->Power_K_2 = 6.0021f;
    self->Power_A = 1.3715f;

    // 一圈编码器刻度
    self->Encoder_Num_Per_Round = 8192;

    // 电压到输出的转化系数
    self->Voltage_To_Out = 25000.0f / 24.0f;
    // 电流到输出的转化系数
    self->Current_To_Out = 16384.0f / 3.0f;
    // 理论最大输出电压
    self->Theoretical_Output_Voltage_Max = 24.0f;
    // 理论最大输出电流
    self->Theoretical_Output_Current_Max = 3.0f;

    // 电机状态
    self->Motor_DJI_Status = Motor_DJI_Status_DISABLE;
    // 电机控制方式
    self->Motor_DJI_Control_Method = Motor_DJI_Control_Method_ANGLE;
    // 功率衰减因数
    self->Power_Factor = 1.0f;

    if (hcan->Instance == CAN1)
    {
        self->CAN_Manage_Object = &CAN1_Manage_Object;
    }
    else if (hcan->Instance == CAN2)
    {
        self->CAN_Manage_Object = &CAN2_Manage_Object;
    }
    self->CAN_Rx_ID = __CAN_Rx_ID;
    self->Motor_DJI_Control_Method = __Motor_DJI_Control_Method;
    self->Encoder_Offset = __Encoder_Offset;
    self->Driver_Version = __Driver_Version;
    self->Power_Limit_Status = __Power_Limit_Status;
    self->Voltage_Max = __Voltage_Max;
    self->Current_Max = __Current_Max;
    self->Tx_Data = allocate_tx_data(hcan, __CAN_Rx_ID, __Driver_Version);
}

/**
 * @brief CAN通信接收回调函数
 *
 * @param self 电机结构体指针
 * @param Rx_Data 接收的数据
 */
void Motor_DJI_GM6020_CAN_RxCpltCallback(Struct_Motor_DJI_GM6020 *self, uint8_t *Rx_Data)
{
    // 滑动窗口, 判断电机是否在线
    self->Flag += 1;

    Data_Process(self);
}

/**
 * @brief TIM定时器中断定期检测电机是否存活
 *
 * @param self 电机结构体指针
 */
void Motor_DJI_GM6020_TIM_100ms_Alive_PeriodElapsedCallback(Struct_Motor_DJI_GM6020 *self)
{
    // 判断该时间段内是否接收过电机数据
    if (self->Flag == self->Pre_Flag)
    {
        // 电机断开连接
        self->Motor_DJI_Status = Motor_DJI_Status_DISABLE;
        PID_Set_Integral_Error(&self->PID_Angle, 0.0f);
        PID_Set_Integral_Error(&self->PID_Omega, 0.0f);
        PID_Set_Integral_Error(&self->PID_Current, 0.0f);
    }
    else
    {
        // 电机保持连接
        self->Motor_DJI_Status = Motor_DJI_Status_ENABLE;
    }
    self->Pre_Flag = self->Flag;
}

/**
 * @brief TIM定时器中断计算回调函数, 计算周期取决于电机反馈周期
 *
 * @param self 电机结构体指针
 */
void Motor_DJI_GM6020_TIM_Calculate_PeriodElapsedCallback(Struct_Motor_DJI_GM6020 *self)
{
    PID_Calculate(self);

    if (self->Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
    {
        float tmp_value = self->Target_Voltage + self->Feedforward_Voltage;
        Math_Constrain(&tmp_value, -self->Voltage_Max, self->Voltage_Max);
        self->Out = tmp_value * self->Voltage_To_Out;
    }
    else if (self->Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
    {
        float tmp_value = self->Target_Current + self->Feedforward_Current;
        Math_Constrain(&tmp_value, -self->Current_Max, self->Current_Max);
        self->Out = tmp_value * self->Current_To_Out;
    }

    Output(self);

    if (self->Power_Limit_Status == Motor_DJI_Power_Limit_Status_DISABLE)
    {
        self->Feedforward_Voltage = 0.0f;
        self->Feedforward_Current = 0.0f;
        self->Feedforward_Omega = 0.0f;
    }
}

/**
 * @brief TIM定时器中断功率控制善后计算回调函数, 计算周期取决于电机反馈周期
 *
 * @param self 电机结构体指针
 */
void Motor_DJI_GM6020_TIM_Power_Limit_After_Calculate_PeriodElapsedCallback(Struct_Motor_DJI_GM6020 *self)
{
    if (self->Power_Limit_Status == Motor_DJI_Power_Limit_Status_ENABLE)
    {
        Power_Limit_Control(self);
    }

    if (self->Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
    {
        float tmp_value = self->Target_Voltage + self->Feedforward_Voltage;
        Math_Constrain(&tmp_value, -self->Voltage_Max, self->Voltage_Max);
        self->Out = tmp_value * self->Voltage_To_Out;
    }
    else if (self->Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
    {
        float tmp_value = self->Target_Current + self->Feedforward_Current;
        Math_Constrain(&tmp_value, -self->Current_Max, self->Current_Max);
        self->Out = tmp_value * self->Current_To_Out;
    }

    Output(self);

    self->Feedforward_Voltage = 0.0f;
    self->Feedforward_Current = 0.0f;
    self->Feedforward_Omega = 0.0f;
}

/**
 * @brief 数据处理过程
 *
 * @param self 电机结构体指针
 */
static void Data_Process(Struct_Motor_DJI_GM6020 *self)
{
    // 数据处理过程
    int16_t delta_encoder;
    uint16_t tmp_encoder;
    int16_t tmp_omega, tmp_current;
    Struct_Motor_DJI_CAN_Rx_Data *tmp_buffer = (Struct_Motor_DJI_CAN_Rx_Data *) self->CAN_Manage_Object->Rx_Buffer.Data;

    // 处理大小端
    Math_Endian_Reverse_16_To((void *) &tmp_buffer->Encoder_Reverse, (void *) &tmp_encoder);
    Math_Endian_Reverse_16_To((void *) &tmp_buffer->Omega_Reverse, (void *) &tmp_omega);
    Math_Endian_Reverse_16_To((void *) &tmp_buffer->Current_Reverse, (void *) &tmp_current);

    // 计算圈数与总编码器值
    delta_encoder = tmp_encoder - self->Rx_Data.Pre_Encoder;
    if (delta_encoder < -self->Encoder_Num_Per_Round / 2)
    {
        // 正方向转过了一圈
        self->Rx_Data.Total_Round++;
    }
    else if (delta_encoder > self->Encoder_Num_Per_Round / 2)
    {
        // 反方向转过了一圈
        self->Rx_Data.Total_Round--;
    }
    self->Rx_Data.Total_Encoder = self->Rx_Data.Total_Round * self->Encoder_Num_Per_Round + tmp_encoder + self->Encoder_Offset;

    // 计算电机本身信息
    self->Rx_Data.Now_Angle = (float) self->Rx_Data.Total_Encoder / (float) self->Encoder_Num_Per_Round * 2.0f * PI;
    self->Rx_Data.Now_Omega = (float) tmp_omega * RPM_TO_RADPS;
    self->Rx_Data.Now_Current = tmp_current / self->Current_To_Out;
    self->Rx_Data.Now_Temperature = tmp_buffer->Temperature + CELSIUS_TO_KELVIN;
    self->Rx_Data.Now_Power = power_calculate(self->Power_K_0, self->Power_K_1, self->Power_K_2, self->Power_A, self->Rx_Data.Now_Current, self->Rx_Data.Now_Omega);

    // 存储预备信息
    self->Rx_Data.Pre_Encoder = tmp_encoder;
}

/**
 * @brief 计算PID
 *
 * @param self 电机结构体指针
 */
static void PID_Calculate(Struct_Motor_DJI_GM6020 *self)
{
    switch (self->Motor_DJI_Control_Method)
    {
    case (Motor_DJI_Control_Method_VOLTAGE):
    {
        if (self->Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {

        }
        else if (self->Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            self->Target_Voltage = 0.0f;
            self->Target_Current = 0.0f;
        }

        break;
    }
    case (Motor_DJI_Control_Method_CURRENT):
    {
        if (self->Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {
            PID_Set_Target(&self->PID_Current, self->Target_Current + self->Feedforward_Current);
            PID_Set_Now(&self->PID_Current, self->Rx_Data.Now_Current);
            PID_TIM_Calculate_PeriodElapsedCallback(&self->PID_Current);

            self->Target_Voltage = PID_Get_Out(&self->PID_Current);
        }
        else if (self->Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {

        }

        break;
    }
    case (Motor_DJI_Control_Method_OMEGA):
    {
        if (self->Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {
            PID_Set_Target(&self->PID_Omega, self->Target_Omega + self->Feedforward_Omega);
            PID_Set_Now(&self->PID_Omega, self->Rx_Data.Now_Omega);
            PID_TIM_Calculate_PeriodElapsedCallback(&self->PID_Omega);

            self->Target_Current = PID_Get_Out(&self->PID_Omega);

            PID_Set_Target(&self->PID_Current, self->Target_Current + self->Feedforward_Current);
            PID_Set_Now(&self->PID_Current, self->Rx_Data.Now_Current);
            PID_TIM_Calculate_PeriodElapsedCallback(&self->PID_Current);

            self->Target_Voltage = PID_Get_Out(&self->PID_Current);
        }
        else if (self->Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            PID_Set_Target(&self->PID_Omega, self->Target_Omega + self->Feedforward_Omega);
            PID_Set_Now(&self->PID_Omega, self->Rx_Data.Now_Omega);
            PID_TIM_Calculate_PeriodElapsedCallback(&self->PID_Omega);

            self->Target_Current = PID_Get_Out(&self->PID_Omega);
        }

        break;
    }
    case (Motor_DJI_Control_Method_ANGLE):
    {
        if (self->Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {
            PID_Set_Target(&self->PID_Angle, self->Target_Angle);
            PID_Set_Now(&self->PID_Angle, self->Rx_Data.Now_Angle);
            PID_TIM_Calculate_PeriodElapsedCallback(&self->PID_Angle);

            self->Target_Omega = PID_Get_Out(&self->PID_Angle);

            PID_Set_Target(&self->PID_Omega, self->Target_Omega + self->Feedforward_Omega);
            PID_Set_Now(&self->PID_Omega, self->Rx_Data.Now_Omega);
            PID_TIM_Calculate_PeriodElapsedCallback(&self->PID_Omega);

            self->Target_Current = PID_Get_Out(&self->PID_Omega);

            PID_Set_Target(&self->PID_Current, self->Target_Current + self->Feedforward_Current);
            PID_Set_Now(&self->PID_Current, self->Rx_Data.Now_Current);
            PID_TIM_Calculate_PeriodElapsedCallback(&self->PID_Current);

            self->Target_Voltage = PID_Get_Out(&self->PID_Current);
        }
        else if (self->Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            PID_Set_Target(&self->PID_Angle, self->Target_Angle);
            PID_Set_Now(&self->PID_Angle, self->Rx_Data.Now_Angle);
            PID_TIM_Calculate_PeriodElapsedCallback(&self->PID_Angle);

            self->Target_Omega = PID_Get_Out(&self->PID_Angle);

            PID_Set_Target(&self->PID_Omega, self->Target_Omega + self->Feedforward_Omega);
            PID_Set_Now(&self->PID_Omega, self->Rx_Data.Now_Omega);
            PID_TIM_Calculate_PeriodElapsedCallback(&self->PID_Omega);

            self->Target_Current = PID_Get_Out(&self->PID_Omega);
        }

        break;
    }
    default:
    {
        if (self->Driver_Version == Motor_DJI_GM6020_Driver_Version_DEFAULT)
        {
            self->Target_Voltage = 0.0f;
        }
        else if (self->Driver_Version == Motor_DJI_GM6020_Driver_Version_2023)
        {
            self->Target_Current = 0.0f;
        }

        break;
    }
    }
}

/**
 * @brief 功率控制算法, 修改电流目标值
 *
 * @param self 电机结构体指针
 */
static void Power_Limit_Control(Struct_Motor_DJI_GM6020 *self)
{
    // 计算功率估计值
    self->Power_Estimate = power_calculate(self->Power_K_0, self->Power_K_1, self->Power_K_2, self->Power_A, self->Target_Current, self->Rx_Data.Now_Omega);

    // 若功率为正则考虑功率控制限制
    if (self->Power_Estimate > 0.0f)
    {
        if (self->Power_Factor >= 1.0f)
        {
            // 无需功率控制
        }
        else
        {
            // 需要功率控制

            // 根据功率估计公式解一元二次方程求电流值
            float a = self->Power_K_2;
            float b = self->Power_K_0 * self->Rx_Data.Now_Omega;
            float c = self->Power_A + self->Power_K_1 * self->Rx_Data.Now_Omega * self->Rx_Data.Now_Omega - self->Power_Factor * self->Power_Estimate;
            float delta, h;
            delta = b * b - 4 * a * c;
            if (delta < 0.0f)
            {
                // 无解
                self->Target_Current = 0.0f;
            }
            else
            {
                arm_sqrt_f32(delta, &h);
                float result_1, result_2;
                result_1 = (-b + h) / (2.0f * a);
                result_2 = (-b - h) / (2.0f * a);

                // 两个潜在的可行电流值, 取绝对值最小的那个
                if ((result_1 > 0.0f && result_2 < 0.0f) || (result_1 < 0.0f && result_2 > 0.0f))
                {
                    if ((self->Target_Current > 0.0f && result_1 > 0.0f) || (self->Target_Current < 0.0f && result_1 < 0.0f))
                    {
                        self->Target_Current = result_1;
                    }
                    else
                    {
                        self->Target_Current = result_2;
                    }
                }
                else
                {
                    if (Math_Abs(result_1) < Math_Abs(result_2))
                    {
                        self->Target_Current = result_1;
                    }
                    else
                    {
                        self->Target_Current = result_2;
                    }
                }
            }
        }
    }
}

/**
 * @brief 电机数据输出到CAN总线发送缓冲区
 *
 * @param self 电机结构体指针
 */
static void Output(Struct_Motor_DJI_GM6020 *self)
{
    self->Tx_Data[0] = (int16_t) self->Out >> 8;
    self->Tx_Data[1] = (int16_t) self->Out;
}



/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
