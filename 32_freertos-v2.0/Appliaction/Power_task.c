#include "Power_task.h"
#include "bsp_buzzer.h"
#include "bsp.h"

volatile float power_voltage_v = 0.0f;
volatile uint8_t power_voltage_valid = 0U;
volatile uint8_t power_low_alarm = 0U;

/* 持续低压才报警，避免电机启动瞬间的压降触发长鸣。 */
void Power_Update(void)
{
    static uint8_t low_pending = 0U;
    static uint32_t low_started_ms;
    float voltage;
    uint32_t now;

    if (BSP_Power_ReadVoltage(&voltage) != HAL_OK)
    {
        power_voltage_valid = 0U;
        low_pending = 0U;
        return;
    }

    power_voltage_v = voltage;
    power_voltage_valid = 1U;
    if (power_low_alarm)
        return;

    if (voltage >= POWER_LOW_VOLTAGE_V)
    {
        low_pending = 0U;
        return;
    }

    now = HAL_GetTick();
    if (!low_pending)
    {
        low_pending = 1U;
        low_started_ms = now;
        return;
    }

    /* 无符号时间差兼容毫秒计数回绕。报警锁存，避免停车回压后消音。 */
    if ((uint32_t)(now - low_started_ms) >= 1000U)
    {
        power_low_alarm = 1U;
        Buzzer_on();
    }
}

/* 低优先级定期采样，通过休眠把CPU留给运动、按键和电机反馈。 */
void Power_task(void *argument)
{
    TickType_t last_wake = xTaskGetTickCount();
    (void)argument;
    Buzzer_off();

    for (;;)
    {
        Power_Update();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(100U));
    }
}
