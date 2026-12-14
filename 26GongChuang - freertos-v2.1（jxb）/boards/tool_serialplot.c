/**
 * @file dvc_motor.c
 * @author yssickjgd (1345578933@qq.com)
 * @brief 串口绘图
 * @version 0.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2026-09-19 0.2 修改成纯C
 *
 * @copyright USTC-RoboWalker (c) 2023
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "tool_serialplot.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

static void Serialplot_Data_Process(Struct_Serialplot *self, uint16_t Length);

static uint8_t Serialplot_Judge_Variable_Name(Struct_Serialplot *self, uint16_t Length);

static void Serialplot_Judge_Variable_Value(Struct_Serialplot *self, uint16_t Length, int flag);

static void Serialplot_Output(Struct_Serialplot *self);

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 串口绘图初始化
 *
 * @param self 串口绘图结构体指针
 * @param huart 指定的UART
 * @param Checksum_8 是否开启校验和
 * @param Rx_Variable_Assignment_Num 接收指令字典的数量
 * @param Rx_Variable_Assignment_List 接收指令字典列表
 * @param Data_Type 传输数据类型, 默认float
 * @param Frame_Header 帧头标识符
 */
void Serialplot_Init(Struct_Serialplot *self, UART_HandleTypeDef *huart, Enum_Serialplot_Checksum_8 Checksum_8, uint8_t Rx_Variable_Assignment_Num, char **Rx_Variable_Assignment_List, Enum_Serialplot_Data_Type Data_Type, uint8_t Frame_Header)
{
    if (huart->Instance == USART1)
    {
        self->UART_Manage_Object = &UART1_Manage_Object;
    }
    else if (huart->Instance == USART2)
    {
        self->UART_Manage_Object = &UART2_Manage_Object;
    }
    else if (huart->Instance == USART3)
    {
        self->UART_Manage_Object = &UART3_Manage_Object;
    }
    else if (huart->Instance == UART4)
    {
        self->UART_Manage_Object = &UART4_Manage_Object;
    }
    else if (huart->Instance == UART5)
    {
        self->UART_Manage_Object = &UART5_Manage_Object;
    }
    else if (huart->Instance == USART6)
    {
        self->UART_Manage_Object = &UART6_Manage_Object;
    }
//    else if (huart->Instance == UART7)
//    {
//        self->UART_Manage_Object = &UART7_Manage_Object;
//    }
//    else if (huart->Instance == UART8)
//    {
//        self->UART_Manage_Object = &UART8_Manage_Object;
//    }

    self->Checksum_8 = Checksum_8;
    self->Rx_Variable_Num = Rx_Variable_Assignment_Num;
    self->Rx_Variable_List = Rx_Variable_Assignment_List;
    self->Tx_Data_Type = Data_Type;
    self->Frame_Header = Frame_Header;

    self->Data_Number = 0;
    self->Variable_Index = 0;
    self->Variable_Value = 0.0f;

    self->UART_Manage_Object->Tx_Buffer[0] = Frame_Header;
}

/**
 * @brief UART通信接收回调函数
 *
 * @param self 串口绘图结构体指针
 * @param Rx_Data 接收的数据
 * @param Length 长度
 */
void Serialplot_UART_RxCpltCallback(Struct_Serialplot *self, uint8_t *Rx_Data, uint16_t Length)
{
    (void) Rx_Data;
    Serialplot_Data_Process(self, Length);
}

/**
 * @brief TIM定时器中断增加数据到发送缓冲区
 *
 * @param self 串口绘图结构体指针
 */
void Serialplot_TIM_1ms_Write_PeriodElapsedCallback(Struct_Serialplot *self)
{
    Serialplot_Output(self);

    size_t data_length = 1;
    if (self->Checksum_8 == Serialplot_Checksum_8_ENABLE)
    {
        data_length++;
    }

    switch (self->Tx_Data_Type)
    {
    case (Serialplot_Data_Type_UINT8):
    {
        data_length += self->Data_Number * sizeof(uint8_t);

        break;
    }
    case (Serialplot_Data_Type_UINT16):
    {
        data_length += self->Data_Number * sizeof(uint16_t);

        break;
    }
    case (Serialplot_Data_Type_UINT32):
    {
        data_length += self->Data_Number * sizeof(uint32_t);

        break;
    }
    case (Serialplot_Data_Type_INT8):
    {
        data_length += self->Data_Number * sizeof(int8_t);

        break;
    }
    case (Serialplot_Data_Type_INT16):
    {
        data_length += self->Data_Number * sizeof(int16_t);

        break;
    }
    case (Serialplot_Data_Type_INT32):
    {
        data_length += self->Data_Number * sizeof(int32_t);

        break;
    }
    case (Serialplot_Data_Type_FLOAT):
    {
        data_length += self->Data_Number * sizeof(float);

        break;
    }
    case (Serialplot_Data_Type_DOUBLE):
    {
        data_length += self->Data_Number * sizeof(double);

        break;
    }
    }

    // 没开DMA所以要用IT
    HAL_UART_Transmit_IT(self->UART_Manage_Object->UART_Handler, self->UART_Manage_Object->Tx_Buffer, data_length);
}

/**
 * @brief 数据处理过程
 *
 * @param self 串口绘图结构体指针
 * @param Length 接收数据长度
 */
static void Serialplot_Data_Process(Struct_Serialplot *self, uint16_t Length)
{
    int flag;
    flag = Serialplot_Judge_Variable_Name(self, Length);
    Serialplot_Judge_Variable_Value(self, Length, flag);
}

/**
 * @brief 判断指令变量名
 *
 * @param self 串口绘图结构体指针
 * @param Length 接收数据长度
 * @return uint8_t 指令数值位置的指针, 也就是"variable=value#"中v的坐标
 */
static uint8_t Serialplot_Judge_Variable_Name(Struct_Serialplot *self, uint16_t Length)
{
    // 临时存储变量名
    char tmp_variable_name[SERIALPLOT_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH];
    // 等号位置标记
    int flag;
    int i;

    // 记录变量名并标记等号位置
    for (flag = 0; self->UART_Manage_Object->Rx_Buffer[flag] != '=' && flag < Length && self->UART_Manage_Object->Rx_Buffer[flag] != 0; flag++)
    {
        tmp_variable_name[flag] = self->UART_Manage_Object->Rx_Buffer[flag];
    }
    tmp_variable_name[flag] = 0;

    // 比对是否在列表中
    for (i = 0; i < self->Rx_Variable_Num; i++)
    {
        // 如果在则标记变量名编号
        if (strcmp(tmp_variable_name, (char *) ((int) self->Rx_Variable_List + SERIALPLOT_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH * i)) == 0)
        {
            self->Variable_Index = i;
            return (flag + 1);
        }
    }
    // 如果变量名不在则-1
    self->Variable_Index = -1;
    return (flag + 1);
}

/**
 * @brief 判断指令变量数值
 *
 * @param self 串口绘图结构体指针
 * @param Length 接收数据长度
 * @param flag 指令数值位置的指针
 */
static void Serialplot_Judge_Variable_Value(Struct_Serialplot *self, uint16_t Length, int flag)
{
    // 小数点位置, 是否有负号
    int tmp_dot_flag, tmp_sign_coefficient, i;

    tmp_dot_flag = 0;
    tmp_sign_coefficient = 1;
    self->Variable_Value = 0.0f;

    // 列表里没有, 没必要比对直接返回
    if (self->Variable_Index == -1)
    {
        return;
    }

    // 判断是否有负号
    if (self->UART_Manage_Object->Rx_Buffer[flag] == '-')
    {
        tmp_sign_coefficient = -1;
        flag++;
    }

    // 计算值并注意小数点是否存在及其位置
    for (i = flag; self->UART_Manage_Object->Rx_Buffer[i] != '#' && i < Length && self->UART_Manage_Object->Rx_Buffer[flag] != 0; i++)
    {
        if (self->UART_Manage_Object->Rx_Buffer[i] == '.')
        {
            tmp_dot_flag = i;
        }
        else
        {
            self->Variable_Value = self->Variable_Value * 10.0f + (self->UART_Manage_Object->Rx_Buffer[i] - '0');
        }
    }

    // 如果有小数点则考虑
    if (tmp_dot_flag != 0)
    {
        self->Variable_Value /= pow(10.0f, i - tmp_dot_flag - 1.0f);
    }

    self->Variable_Value *= tmp_sign_coefficient;
}

/**
 * @brief 串口绘图数据输出到UART发送缓冲区
 *
 * @param self 串口绘图结构体指针
 */
static void Serialplot_Output(Struct_Serialplot *self)
{
    uint8_t *tmp_buffer = self->UART_Manage_Object->Tx_Buffer;
    int i;

    memset(tmp_buffer, 0, UART_BUFFER_SIZE);

    // 放置帧头
    tmp_buffer[0] = self->Frame_Header;

    // 填充数据
    if (self->Tx_Data_Type == Serialplot_Data_Type_UINT8 || self->Tx_Data_Type == Serialplot_Data_Type_INT8)
    {
        for (i = 0; i < self->Data_Number; i++)
        {
            memcpy(tmp_buffer + i * sizeof(uint8_t) + 1, self->Data[i], sizeof(uint8_t));
        }

        if (self->Checksum_8 != Serialplot_Checksum_8_DISABLE)
        {
            tmp_buffer[1 + self->Data_Number * sizeof(uint8_t)] = Math_Sum_8(tmp_buffer + 1, self->Data_Number * sizeof(uint8_t));
        }
    }
    else if (self->Tx_Data_Type == Serialplot_Data_Type_UINT16 || self->Tx_Data_Type == Serialplot_Data_Type_INT16)
    {
        for (i = 0; i < self->Data_Number; i++)
        {
            memcpy(tmp_buffer + i * sizeof(uint16_t) + 1, self->Data[i], sizeof(uint16_t));
        }

        if (self->Checksum_8 != Serialplot_Checksum_8_DISABLE)
        {
            tmp_buffer[1 + self->Data_Number * sizeof(uint16_t)] = Math_Sum_8(tmp_buffer + 1, self->Data_Number * sizeof(uint16_t));
        }
    }
    else if (self->Tx_Data_Type == Serialplot_Data_Type_UINT32 || self->Tx_Data_Type == Serialplot_Data_Type_INT32 || self->Tx_Data_Type == Serialplot_Data_Type_FLOAT)
    {
        for (i = 0; i < self->Data_Number; i++)
        {
            memcpy(tmp_buffer + i * sizeof(uint32_t) + 1, self->Data[i], sizeof(uint32_t));
        }

        if (self->Checksum_8 != Serialplot_Checksum_8_DISABLE)
        {
            tmp_buffer[1 + self->Data_Number * sizeof(uint32_t)] = Math_Sum_8(tmp_buffer + 1, self->Data_Number * sizeof(uint32_t));
        }
    }
    else if (self->Tx_Data_Type == Serialplot_Data_Type_DOUBLE)
    {
        for (i = 0; i < self->Data_Number; i++)
        {
            memcpy(tmp_buffer + i * sizeof(uint64_t) + 1, self->Data[i], sizeof(uint64_t));
        }

        if (self->Checksum_8 != Serialplot_Checksum_8_DISABLE)
        {
            tmp_buffer[1 + self->Data_Number * sizeof(uint64_t)] = Math_Sum_8(tmp_buffer + 1, self->Data_Number * sizeof(uint64_t));
        }
    }
}

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
