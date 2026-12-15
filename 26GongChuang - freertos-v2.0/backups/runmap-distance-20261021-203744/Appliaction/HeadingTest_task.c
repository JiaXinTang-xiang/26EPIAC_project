/**
 * @file    HeadingTest_task.c
 * @brief   持续直行航向测试：KEY1锁定朝向开始，KEY2停止，不按距离自动停车。
 */
#include "HeadingTest_task.h"

volatile uint8_t heading_test_command = 0U;
volatile uint8_t heading_test_state = HEADING_TEST_READY;
volatile uint8_t heading_test_fault = HEADING_TEST_FAULT_NONE;
volatile float heading_test_target_yaw = 0.0f;

/**
 * @brief 每20ms更新航向控制；停车后可再次KEY1，不依赖位置反馈。
 * @note  只有本任务控制测试运动，没有运动超时和距离结束条件。
 */
void HeadingTest_task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    (void)pvParameters;

    for (;;)
    {
        uint8_t command;

        /* 取出并清空按键命令，按一次只执行一次。 */
        taskENTER_CRITICAL();
        command = heading_test_command;
        heading_test_command = 0U;
        taskEXIT_CRITICAL();

        if (command == HEADING_TEST_CMD_STOP)
        {
            HeadingHold_Stop();
            heading_test_state = HEADING_TEST_STOPPED;
        }
        else if (command == HEADING_TEST_CMD_START &&
                 heading_test_state != HEADING_TEST_RUNNING)
        {
            /* 每次起步锁定当前朝向；运行中再按KEY1不改变目标。 */
            heading_test_target_yaw = Xreadangle.Yaw;
            heading_test_fault = HEADING_TEST_FAULT_NONE;
            if (HeadingHold_Start(heading_test_target_yaw) == HAL_OK)
                heading_test_state = HEADING_TEST_RUNNING;
            else
            {
                heading_test_fault = HEADING_TEST_FAULT_IMU;
                HeadingHold_Stop();
                heading_test_state = HEADING_TEST_STOPPED;
            }
        }

        if (heading_test_state == HEADING_TEST_RUNNING &&
            HeadingHold_UpdateForward(HEADING_TEST_SPEED_RPM) != HAL_OK)
        {
            /* 控制器已尝试停轮；原因仅留在Watch，不增加复杂报警页。 */
            heading_test_fault = HEADING_TEST_FAULT_CTRL;
            heading_test_state = HEADING_TEST_STOPPED;
        }

        /* 超期不连续补跑，给OLED、IMU和通信任务留运行机会。 */
        if ((xTaskGetTickCount() - last_wake) >= pdMS_TO_TICKS(HEADING_TEST_PERIOD_MS))
            last_wake = xTaskGetTickCount();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(HEADING_TEST_PERIOD_MS));
    }
}
