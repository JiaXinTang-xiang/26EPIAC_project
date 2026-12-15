#ifndef HEADING_TEST_TASK_H
#define HEADING_TEST_TASK_H

#include "bsp.h"

/* 独立航向调参测试：1=创建测试任务且不创建原跑图任务；0=恢复原跑图。 */
#define HEADING_TEST_ENABLE             1
/* 每次测试只需改这两个条件；保留你当前的50RPM、2000mm设置。 */
#define HEADING_TEST_SPEED_RPM          50.0f // 前进基础转速，单位RPM
#define HEADING_TEST_DISTANCE_MM       2000U // 目标估算位移，单位mm

/* 以下为控制周期和已确认的硬件换算参数，通常不用改。 */
#define HEADING_TEST_PERIOD_MS         20U
#define HEADING_TEST_WHEEL_DIAMETER_MM  80U
#define HEADING_TEST_COUNTS_PER_REV  51200U
/* 停轮指令发出后继续轮询位置400ms，再锁存显示值；不是驱动器停稳确认。 */
#define HEADING_TEST_FINAL_SETTLE_MS   400U

#define HEADING_TEST_DISTANCE_WAIT        0U
#define HEADING_TEST_DISTANCE_SETTLING    1U
#define HEADING_TEST_DISTANCE_READY       2U
#define HEADING_TEST_DISTANCE_UNAVAILABLE 3U

/* KEY1开始、KEY2停轮；停车结果采集结束后可再次KEY1，不用复位。 */
#define HEADING_TEST_CMD_START 1U
#define HEADING_TEST_CMD_STOP  2U

/* 四种简单状态供OLED显示；无运动超时、无10度偏航退出条件。 */
#define HEADING_TEST_READY       0U
#define HEADING_TEST_RUNNING     1U
#define HEADING_TEST_DONE        2U
#define HEADING_TEST_STOPPED     3U

/* 只供Keil Watch排查STOP原因，不增加屏幕报警或调参条件。 */
#define HEADING_TEST_FAULT_NONE  0U
#define HEADING_TEST_FAULT_POS   1U // 尚无电机位置反馈
#define HEADING_TEST_FAULT_IMU   2U // 启动时无有效角度
#define HEADING_TEST_FAULT_CTRL  3U // 控制更新失败，检查IMU/CAN/速度范围

extern volatile uint8_t heading_test_command;
extern volatile uint8_t heading_test_state;
extern volatile uint8_t heading_test_fault;
extern volatile uint8_t heading_test_error_id;
extern volatile uint32_t heading_test_distance_mm;
extern volatile uint8_t heading_test_distance_status;
extern volatile float heading_test_target_yaw;

void HeadingTest_task(void *pvParameters);

#endif
