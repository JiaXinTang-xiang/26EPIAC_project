/**
 * @file    HeadingTest_task.c
 * @brief   独立低速直线测试：用四轮速度模式验证航向保持PID
 */
#include "HeadingTest_task.h"

volatile uint8_t heading_test_command = 0U;
volatile uint8_t heading_test_state = HEADING_TEST_READY;
volatile uint8_t heading_test_error_id = 0U;
volatile uint32_t heading_test_distance_mm = 0U;
volatile uint8_t heading_test_distance_status = HEADING_TEST_DISTANCE_WAIT;
volatile float heading_test_target_yaw = 0.0f;
volatile uint32_t heading_test_overrun_count = 0U;
volatile uint32_t heading_test_max_cycle_ms = 0U;

/* 由轮径和51200计数/圈换算目标电机计数；此值不是地面实测距离。 */
static uint32_t HeadingTest_TargetCounts(void)
{
    const uint64_t denominator = (uint64_t)HEADING_TEST_WHEEL_DIAMETER_MM * 314159U;
    return (uint32_t)(((uint64_t)HEADING_TEST_DISTANCE_MM *
                       HEADING_TEST_COUNTS_PER_REV * 100000U + denominator / 2U) / denominator);
}

/* 将四轮平均电机位移计数换算为显示用的理论位移毫米。 */
static uint32_t HeadingTest_CountsToMm(uint32_t counts)
{
    return (uint32_t)(((uint64_t)counts * HEADING_TEST_WHEEL_DIAMETER_MM * 314159U +
                       (uint64_t)HEADING_TEST_COUNTS_PER_REV * 50000U) /
                      ((uint64_t)HEADING_TEST_COUNTS_PER_REV * 100000U));
}

/**
 * @brief  KEY1启动、KEY2停止；20ms周期刷新F1速度指令并监测位移/偏航
 * @note   原跑图任务在测试模式下不创建，避免位置模式与速度模式争夺电机。
 */
void HeadingTest_task(void *pvParameters)
{
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t stop_tick = 0;
    int32_t start_position[4] = {0};
    uint8_t was_running = 0U;
    const uint32_t target_counts = HeadingTest_TargetCounts();

    (void)pvParameters;
    for (;;)
    {
        TickType_t cycle_start = xTaskGetTickCount();
        uint8_t command;
        uint8_t i;

        /* 与按键任务共享命令：取出后清零，防止一个按键动作被重复执行。 */
        taskENTER_CRITICAL();
        command = heading_test_command;
        heading_test_command = 0U;
        taskEXIT_CRITICAL();

        if (command == HEADING_TEST_CMD_STOP)
        {
            if (heading_test_state == HEADING_TEST_RUNNING)
            {
                HeadingHold_Stop();
                heading_test_state = HEADING_TEST_STOPPED;
            }
        }
        else if (command == HEADING_TEST_CMD_START && heading_test_state == HEADING_TEST_READY)
        {
            /* 无有效角度帧或缺少任一电机位置反馈时，禁止发车。 */
            heading_test_error_id = 0U;
            for (i = 0; i < 4; i++)
            {
                if (StepMotor_GetPosition((u8)(i + 1U), &start_position[i]) != HAL_OK)
                {
                    heading_test_error_id = (uint8_t)(i + 1U);
                    break;
                }
            }
            if (heading_test_error_id != 0U)
                heading_test_state = HEADING_TEST_NO_POS;
            else if (HeadingHold_StartCurrent() != HAL_OK)
                heading_test_state = HEADING_TEST_NO_IMU;
            else
            {
                heading_test_target_yaw = Xreadangle.Yaw;
                heading_test_distance_mm = 0U;
                heading_test_distance_status = HEADING_TEST_DISTANCE_WAIT;
                was_running = 1U;
                heading_test_state = HEADING_TEST_RUNNING;
            }
        }

        if (heading_test_state == HEADING_TEST_RUNNING)
        {
            uint64_t sum_counts = 0U;
            uint8_t feedback_ok = 1U;
            uint32_t average_counts;

            /* 每台都取相对起点的位移；符号不同不影响前进距离的粗略估算。 */
            for (i = 0; i < 4; i++)
            {
                int32_t current_position;
                int64_t delta;
                if (StepMotor_GetPosition((u8)(i + 1U), &current_position) != HAL_OK)
                {
                    heading_test_error_id = (uint8_t)(i + 1U);
                    feedback_ok = 0U;
                    break;
                }
                delta = (int64_t)current_position - start_position[i];
                sum_counts += (uint64_t)(delta < 0 ? -delta : delta);
            }

            if (feedback_ok == 0U)
            {
                HeadingHold_Stop();
                heading_test_state = HEADING_TEST_NO_POS;
            }
            else
            {
                float yaw_error;
                average_counts = (uint32_t)(sum_counts / 4U);
                /* 运行时只用计数判断是否到点；D不再每周期更新给OLED。 */
                yaw_error = heading_test_target_yaw - Xreadangle.Yaw;
                if (yaw_error > 180.0f) yaw_error -= 360.0f;
                else if (yaw_error < -180.0f) yaw_error += 360.0f;

                if (average_counts >= target_counts)
                {
                    HeadingHold_Stop();
                    heading_test_state = HEADING_TEST_DONE;
                }
                else if (fabsf(yaw_error) > HEADING_TEST_MAX_YAW_ERROR_DEG)
                {
                    /* 先检查偏航，再决定是否发送新的速度指令。 */
                    HeadingHold_Stop();
                    heading_test_state = HEADING_TEST_YAW_ERROR;
                }
                else if (HeadingHold_UpdateForward(HEADING_TEST_SPEED_RPM) != HAL_OK)
                {
                    /* 更新函数遇到IMU过期或CAN入队失败时已尝试发零速。 */
                    heading_test_state = HEADING_TEST_CTRL_ERROR;
                }
            }
        }

        if (was_running != 0U && heading_test_state != HEADING_TEST_RUNNING &&
            heading_test_distance_status == HEADING_TEST_DISTANCE_WAIT)
        {
            /* 已发停轮指令；位置反馈仍会轮询，延后一次读取作为最终结果。 */
            stop_tick = xTaskGetTickCount();
            heading_test_distance_status = (heading_test_state == HEADING_TEST_NO_POS ||
                                            heading_test_state == HEADING_TEST_CTRL_ERROR) ?
                                           HEADING_TEST_DISTANCE_UNAVAILABLE :
                                           HEADING_TEST_DISTANCE_SETTLING;
        }

        if (heading_test_distance_status == HEADING_TEST_DISTANCE_SETTLING &&
            (xTaskGetTickCount() - stop_tick) >= pdMS_TO_TICKS(HEADING_TEST_FINAL_SETTLE_MS))
        {
            uint64_t final_sum_counts = 0U;
            uint8_t final_ok = 1U;
            for (i = 0U; i < 4U; i++)
            {
                int32_t final_position;
                int64_t delta;
                if (StepMotor_GetPosition((u8)(i + 1U), &final_position) != HAL_OK)
                {
                    final_ok = 0U;
                    heading_test_error_id = (uint8_t)(i + 1U);
                    break;
                }
                delta = (int64_t)final_position - start_position[i];
                final_sum_counts += (uint64_t)(delta < 0 ? -delta : delta);
            }
            if (final_ok != 0U)
            {
                heading_test_distance_mm = HeadingTest_CountsToMm((uint32_t)(final_sum_counts / 4U));
                heading_test_distance_status = HEADING_TEST_DISTANCE_READY;
            }
            else
            {
                /* 缺少位置反馈就不把旧缓存值冒充为停车后的结果。 */
                heading_test_distance_status = HEADING_TEST_DISTANCE_UNAVAILABLE;
            }
        }

        {
            TickType_t now = xTaskGetTickCount();
            uint32_t cycle_ms = (uint32_t)(now - cycle_start);
            if (cycle_ms > heading_test_max_cycle_ms)
                heading_test_max_cycle_ms = cycle_ms;
            if ((now - last_wake) >= pdMS_TO_TICKS(HEADING_TEST_PERIOD_MS))
            {
                /* CAN发送超过周期时跳过失约的节拍，避免控制任务连续补跑饿死OLED。 */
                heading_test_overrun_count++;
                last_wake = now;
            }
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(HEADING_TEST_PERIOD_MS));
    }
}
