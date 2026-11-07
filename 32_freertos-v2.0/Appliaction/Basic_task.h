#ifndef __BASIC_TASK_H
#define __BASIC_TASK_H

/* 调试版为1：启用OLED；比赛版改为0：不创建显示任务，也不初始化屏幕。 */
#define ROSE_DEBUG_OLED 0

/* KEY1短按松手启动起点2；持续按住本时长启动起点1，一次长按不会再触发短按。 */
#define KEY1_ROUTE_LONG_PRESS_MS 1000U

#include "bsp.h"

/* 故障码供Keil Watch查看：1~6为对应任务创建失败，7为调度器返回，
 * 8为运行期堆分配失败，9为任务栈溢出，10为电源任务创建失败。 */
extern volatile uint8_t app_fault_code;
extern volatile uint32_t oled_overrun_count;

void freertos_start(void);

#endif

