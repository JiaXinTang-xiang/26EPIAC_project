#ifndef __BASIC_TASK_H
#define __BASIC_TASK_H

/* 调试版为1：启用OLED；比赛版改为0：不创建显示任务，也不初始化屏幕。 */
#define ROSE_DEBUG_OLED 1

#include "bsp.h"

/* 故障码供Keil Watch查看：2、3、5、6、10、11为对应任务创建失败，
 * 7为调度器返回，8为运行期堆分配失败，9为任务栈溢出。 */
extern volatile uint8_t app_fault_code;
extern volatile uint32_t oled_overrun_count;

void freertos_start(void);

#endif

