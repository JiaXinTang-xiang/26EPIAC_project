/**
 * @file dvc_motor.h
 * @author yssickjgd (1345578933@qq.com)
 * @brief 串口绘图
 * @version 0.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2026-09-19 0.2 修改成纯C(类改为结构体, 方法改为函数, 首个参数传入结构体指针)
 *
 * @copyright USTC-RoboWalker (c) 2023
 *
 */

#ifndef BSP_SERIALPLOT_H
#define BSP_SERIALPLOT_H

/* Includes ------------------------------------------------------------------*/

#include "drv_uart.h"
#include "tool_math.h"
#include <stdarg.h>

/* Exported macros -----------------------------------------------------------*/

// 串口绘图单条指令最大长度
#define SERIALPLOT_RX_VARIABLE_ASSIGNMENT_MAX_LENGTH (100)

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 是否开启校验和
 *
 */
typedef enum Enum_Serialplot_Checksum_8
{
    Serialplot_Checksum_8_DISABLE = 0,
    Serialplot_Checksum_8_ENABLE,
} Enum_Serialplot_Checksum_8;

/**
 * @brief 串口绘图传输数据类型
 *
 */
typedef enum Enum_Serialplot_Data_Type
{
    Serialplot_Data_Type_UINT8 = 0,
    Serialplot_Data_Type_UINT16,
    Serialplot_Data_Type_UINT32,
    Serialplot_Data_Type_INT8,
    Serialplot_Data_Type_INT16,
    Serialplot_Data_Type_INT32,
    Serialplot_Data_Type_FLOAT,
    Serialplot_Data_Type_DOUBLE,
} Enum_Serialplot_Data_Type;

/**
 * @brief Specialized, 串口绘图工具, 最多支持12个通道
 *
 */
typedef struct Struct_Serialplot
{
    // 绑定的UART
    Struct_UART_Manage_Object *UART_Manage_Object;
    // 是否开启校验和
    Enum_Serialplot_Checksum_8 Checksum_8;
    // 接收指令字典的数量
    uint8_t Rx_Variable_Num;
    // 接收指令字典列表指针
    char **Rx_Variable_List;
    // 串口绘图数据类型
    Enum_Serialplot_Data_Type Tx_Data_Type;
    // 数据包头标
    uint8_t Frame_Header;

    // 需要绘图的各个变量数据地址
    const void *Data[25];
    // 当前发送的数据长度, 等价于新数据偏移量
    uint8_t Data_Number;
    // 当前接收的指令在指令字典中的编号
    int8_t Variable_Index;
    // 当前接收的指令在指令字典中的值
    float Variable_Value;
} Struct_Serialplot;

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

void Serialplot_Init(Struct_Serialplot *self, UART_HandleTypeDef *huart, Enum_Serialplot_Checksum_8 Checksum_8, uint8_t Rx_Variable_Assignment_Num, char **Rx_Variable_Assignment_List, Enum_Serialplot_Data_Type Data_Type, uint8_t Frame_Header);

/**
 * @brief 获取当前接收的指令在指令字典中的编号
 *
 * @param self 串口绘图结构体指针
 * @return int8_t 当前接收的指令在指令字典中的编号
 */
static inline int8_t Serialplot_Get_Variable_Index(Struct_Serialplot *self)
{
    return (self->Variable_Index);
}

/**
 * @brief 获取当前接收的指令在指令字典中的值
 *
 * @param self 串口绘图结构体指针
 * @return float 当前接收的指令在指令字典中的值
 */
static inline float Serialplot_Get_Variable_Value(Struct_Serialplot *self)
{
    return (self->Variable_Value);
}

/**
 * @brief 添加被发送的数据
 *
 * @param self 串口绘图结构体指针
 * @param Number 添加的数据数量
 * @param ... 每个数据的指针
 */
static inline void Serialplot_Set_Data(Struct_Serialplot *self, uint8_t Number, ...)
{
    va_list data_ptr;
    int i;

    va_start(data_ptr, Number);
    for (i = 0; i < Number; i++)
    {
        self->Data[i] = (void *) va_arg(data_ptr, int);
    }
    va_end(data_ptr);
    self->Data_Number = Number;
}

void Serialplot_UART_RxCpltCallback(Struct_Serialplot *self, uint8_t *Rx_Data, uint16_t Length);

void Serialplot_TIM_1ms_Write_PeriodElapsedCallback(Struct_Serialplot *self);

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
