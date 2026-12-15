#ifndef HEADING_TEST_TASK_H
#define HEADING_TEST_TASK_H

#include "bsp.h"

/* 1=独立航向测试且不创建原跑图任务；0=恢复原跑图。 */
#define HEADING_TEST_ENABLE       1
#define HEADING_TEST_SPEED_RPM   70.0f // 基础转速RPM；持续前进，用KEY2主动停轮
#define HEADING_TEST_PERIOD_MS   20U   // 航向控制周期ms

/* KEY1开始/重新测试，KEY2停轮。 */
#define HEADING_TEST_CMD_START 1U
#define HEADING_TEST_CMD_STOP  2U

/* 简单状态供OLED显示，不设置距离结束或运动超时。 */
#define HEADING_TEST_READY     0U
#define HEADING_TEST_RUNNING   1U
#define HEADING_TEST_STOPPED   3U

/* 保留旧编号，供Keil Watch查看STOP原因，不显示报警页。 */
#define HEADING_TEST_FAULT_NONE 0U
#define HEADING_TEST_FAULT_IMU  2U // 起步时无有效角度
#define HEADING_TEST_FAULT_CTRL 3U // IMU/CAN/速度参数导致更新失败

extern volatile uint8_t heading_test_command;
extern volatile uint8_t heading_test_state;
extern volatile uint8_t heading_test_fault;
extern volatile float heading_test_target_yaw;

void HeadingTest_task(void *pvParameters);

#endif
