#ifndef HEADING_TEST_TASK_H
#define HEADING_TEST_TASK_H

#include "bsp.h"

/* 独立航向调参测试：1=创建测试任务且不创建原跑图任务；0=恢复原跑图。 */
#define HEADING_TEST_ENABLE             1
#define HEADING_TEST_PERIOD_MS         20U
#define HEADING_TEST_SPEED_RPM          50.0f
#define HEADING_TEST_DISTANCE_MM       2000U
#define HEADING_TEST_WHEEL_DIAMETER_MM  80U
#define HEADING_TEST_COUNTS_PER_REV  51200U
#define HEADING_TEST_MAX_YAW_ERROR_DEG  10.0f
/* 停轮指令发出后继续轮询位置400ms，再锁存显示值；不是驱动器停稳确认。 */
#define HEADING_TEST_FINAL_SETTLE_MS   400U

#define HEADING_TEST_DISTANCE_WAIT        0U
#define HEADING_TEST_DISTANCE_SETTLING    1U
#define HEADING_TEST_DISTANCE_READY       2U
#define HEADING_TEST_DISTANCE_UNAVAILABLE 3U

/* KEY1启动一次测试，KEY2请求软件停轮；上电不会自动发车。 */
#define HEADING_TEST_CMD_START 1U
#define HEADING_TEST_CMD_STOP  2U

/* 状态供OLED显示：一次测试结束后需复位板子才能重新开始。 */
#define HEADING_TEST_READY       0U
#define HEADING_TEST_RUNNING     1U
#define HEADING_TEST_DONE        2U
#define HEADING_TEST_STOPPED     3U
#define HEADING_TEST_NO_IMU      4U
#define HEADING_TEST_NO_POS      5U
#define HEADING_TEST_CTRL_ERROR  6U
#define HEADING_TEST_YAW_ERROR   7U

extern volatile uint8_t heading_test_command;
extern volatile uint8_t heading_test_state;
extern volatile uint8_t heading_test_error_id;
extern volatile uint32_t heading_test_distance_mm;
extern volatile uint8_t heading_test_distance_status;
extern volatile float heading_test_target_yaw;
/* 统计20ms控制任务是否超期，供Keil Watch判断CAN发送是否挤占OLED。 */
extern volatile uint32_t heading_test_overrun_count;
extern volatile uint32_t heading_test_max_cycle_ms;

void HeadingTest_task(void *pvParameters);

#endif
