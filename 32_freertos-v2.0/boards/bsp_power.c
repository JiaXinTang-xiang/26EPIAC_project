#include "bsp_power.h"

/* 电池电压变化较慢，短时间取平均以减小电机干扰。
 * R25为10kΩ、R26为1kΩ，电池电压是ADC引脚电压的11倍。
 */
HAL_StatusTypeDef BSP_Power_ReadVoltage(float *voltage)
{
    uint32_t sum = 0U;
    uint32_t sample;
    HAL_StatusTypeDef result;
    HAL_StatusTypeDef stop_result;

    if (voltage == NULL)
        return HAL_ERROR;

    for (sample = 0U; sample < 8U; sample++)
    {
        result = HAL_ADC_Start(&hadc1);
        if (result != HAL_OK)
            return result;

        result = HAL_ADC_PollForConversion(&hadc1, 1U);
        if (result == HAL_OK)
            sum += HAL_ADC_GetValue(&hadc1);

        /* 即使等待失败也结束本次转换，下一周期可重新采样。 */
        stop_result = HAL_ADC_Stop(&hadc1);
        if (result != HAL_OK)
            return result;
        if (stop_result != HAL_OK)
            return stop_result;
    }

    *voltage = ((float)sum / 8.0f) * POWER_ADC_REFERENCE_V * 11.0f / 4095.0f;
    return HAL_OK;
}
