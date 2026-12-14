/* 编译真实采样和报警代码，通过模拟ADC验证，电脑运行。 */
#include "Power_task.h"
#include "bsp.h"

ADC_HandleTypeDef hadc1;
static uint32_t tick, adc_value = 1400U;
static unsigned failures, reads, stops, buzzes;
static HAL_StatusTypeDef adc_result = HAL_OK;

uint32_t HAL_GetTick(void) { return tick; }
TickType_t xTaskGetTickCount(void) { return tick; }
void vTaskDelayUntil(TickType_t *last, TickType_t period) { *last += period; tick = *last; }
void Buzzer_on(void) { buzzes++; }
void Buzzer_off(void) { }
HAL_StatusTypeDef HAL_ADC_Start(ADC_HandleTypeDef *adc) { (void)adc; return HAL_OK; }
HAL_StatusTypeDef HAL_ADC_PollForConversion(ADC_HandleTypeDef *adc, uint32_t timeout)
{ (void)adc; (void)timeout; return adc_result; }
uint32_t HAL_ADC_GetValue(ADC_HandleTypeDef *adc) { (void)adc; reads++; return adc_value; }
HAL_StatusTypeDef HAL_ADC_Stop(ADC_HandleTypeDef *adc) { (void)adc; stops++; return HAL_OK; }

static void check(int condition, const char *message)
{
    if (!condition) { failures++; printf("FAIL %s\n", message); }
}

int main(void)
{
    float voltage = -1.0f;
    check(BSP_Power_ReadVoltage(NULL) == HAL_ERROR, "null output rejected");
    check(BSP_Power_ReadVoltage(&voltage) == HAL_OK && reads == 8U && stops == 8U,
          "eight ADC conversions are read and stopped");
    check(fabsf(voltage - 1400.0f * POWER_ADC_REFERENCE_V * 11.0f / 4095.0f) < 0.001f,
          "divider and reference conversion");
    adc_result = HAL_TIMEOUT;
    check(BSP_Power_ReadVoltage(&voltage) == HAL_TIMEOUT && stops == 9U,
          "failed conversion is stopped");
    adc_result = HAL_OK;
    adc_value = 1100U;
    Power_Update();
    tick = 900U; Power_Update();
    check(!power_low_alarm && !buzzes, "brief low voltage does not alarm");
    adc_value = 1400U; Power_Update();
    adc_value = 1100U; tick = 1000U; Power_Update();
    tick = 1900U; adc_result = HAL_TIMEOUT; Power_Update();
    check(!power_voltage_valid && power_voltage_v > 0.0f && !power_low_alarm,
          "failed sample preserves voltage and clears low confirmation");
    adc_result = HAL_OK;
    tick = UINT32_MAX - 499U; Power_Update();
    tick += 999U; Power_Update();
    check(!power_low_alarm, "wrap-safe confirmation waits a full second");
    tick++; Power_Update();
    check(power_low_alarm && buzzes == 1U, "persistent low voltage latches buzzer");
    adc_value = 1400U; tick += 100U; Power_Update();
    check(power_low_alarm && power_voltage_valid && buzzes == 1U,
          "voltage rebound keeps alarm latched");
    printf("Power sampling and alarm checks, %u failures\n", failures);
    return failures ? 1 : 0;
}
