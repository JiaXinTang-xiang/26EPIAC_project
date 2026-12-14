/**
 * @brief BSP 全称: Board Support Package
 * @note 中文释义: 板级支持包，嵌入式行业标准术语
 * @function 
 *  核心作用:
 *  1. 封装开发板所有硬件底层驱动
 *  2. 隔离芯片寄存器、GPIO、外设原始操作
 *  3. 上层业务逻辑无需直接操作寄存器，仅调用BSP对外接口函数
 * @author 小雨
 */

#ifndef BSP_H
#define BSP_H

/******************系统头文件***************/
#include "main.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include "stm32f4xx_hal.h"
/*******************************************/
#define u8 unsigned char
#define u32 unsigned int
#define u16  uint16_t
#define fp32 float
#define fp64 double
#ifndef bool_t
typedef uint8_t bool_t;
#endif
/******************用户自定义头文件*********/

/* board（板卡驱动层） */
#include "drv_can.h"
#include "drv_uart.h"
#include "bsp_key.h"
#include "bsp_led.h"
#include "bsp_buzzer.h"
#include "tool_debug.h"
#include "tool_delay.h"
#include "tool_math.h"
#include "tool_serialplot.h"

/* application（应用层） */
#include "Basic_task.h"
#include "Runmap_task.h"
#include "PID_control.h"
#include "IMU_task.h"
#include "Stepcontrol_task.h"

/* Algorithm（算法层） */
#include "pid.h"

/* Hardware（其它硬件类） */
#include "oled.h"
#include "Servo.h"
#include "RC_SBUS.h"
#include "can_driver.h"

/* Motor（电机类） */
#include "stepmotor.h"

/* FreeRTOS（实时操作系统） */
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include "semphr.h"
#include "event_groups.h"

/*******************************************/
#endif


