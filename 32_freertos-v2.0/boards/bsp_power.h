#ifndef BSP_POWER_H
#define BSP_POWER_H

#include "adc.h"

/* 用万用表测量板上3.3V后填写，影响电池电压换算。 */
#define POWER_ADC_REFERENCE_V 3.3f

/* 读取PC5上的8次ADC平均值并换算为电池电压，单位V。
 * 须先调用MX_ADC1_Init，仅由电源任务使用ADC1。
 * 成功返回HAL_OK；失败时保留调用者原来的电压值。
 * 示例：float voltage; if (BSP_Power_ReadVoltage(&voltage) == HAL_OK) { ... }
 */
HAL_StatusTypeDef BSP_Power_ReadVoltage(float *voltage);

#endif
