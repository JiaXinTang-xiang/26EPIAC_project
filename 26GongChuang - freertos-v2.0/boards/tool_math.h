/**
 * @file drv_math.h
 * @author yssickjgd 1345578933@qq.com
 * @brief 一些数学
 * @version 1.1
 * @date 2023-08-29 0.1 23赛季定稿
 * @date 2023-11-10 1.1 修改成cpp
 * @date 2026-09-19 1.2 修改成纯C(模板改为宏, 重载函数改名)
 *
 * @copyright Copyright (c) 2023
 *
 */

#ifndef TOOL_MATH_H
#define TOOL_MATH_H

/* Includes ------------------------------------------------------------------*/

#include "stm32f4xx_hal.h"
#include "arm_math.h"
#include <float.h>
#include <math.h>
#include <stdbool.h>

/* Exported macros -----------------------------------------------------------*/

// rpm换算到rad/s
#define RPM_TO_RADPS (2.0f * PI / 60.0f)
// deg换算到rad
#define DEG_TO_RAD (PI / 180.0f)
// 摄氏度换算到开氏度
#define CELSIUS_TO_KELVIN (273.15f)

// 限幅(替代原C++模板, 保持 Math_Constrain(&x, Min, Max) 调用方式, 注意Min/Max会被求值两次, 不要传入带副作用的表达式)
#define Math_Constrain(x, Min, Max) (((*(x)) < (Min)) ? (*(x) = (Min)) : (((*(x)) > (Max)) ? (*(x) = (Max)) : (*(x))))

// 求绝对值(替代原C++模板, 适用于所有数值类型)
#define Math_Abs(x) (((x) > 0) ? (x) : (-(x)))

/* Exported types ------------------------------------------------------------*/

/* Exported variables --------------------------------------------------------*/

/* Exported function declarations --------------------------------------------*/

void Math_Boolean_Logical_Not(bool *Value);

void Math_Endian_Reverse_16(void *Address);

uint16_t Math_Endian_Reverse_16_To(void *Source, void *Destination);

void Math_Endian_Reverse_32(void *Address);

uint32_t Math_Endian_Reverse_32_To(void *Source, void *Destination);

uint8_t Math_Sum_8(uint8_t *Address, uint32_t Length);

uint16_t Math_Sum_16(uint16_t *Address, uint32_t Length);

uint32_t Math_Sum_32(uint32_t *Address, uint32_t Length);

float Math_Sinc(float x);

int32_t Math_Float_To_Int(float x, float Float_1, float Float_2, int32_t Int_1, int32_t Int_2);

float Math_Int_To_Float(int32_t x, int32_t Int_1, int32_t Int_2, float Float_1, float Float_2);

/**
 * @brief 求取模归化
 *
 * @param x 传入数据
 * @param modulus 模数
 * @return float 返回的归化数, 介于 ±modulus / 2 之间
 */
float Math_Modulus_Normalization(float x, float modulus);

#endif

/************************ COPYRIGHT(C) USTC-ROBOWALKER **************************/
