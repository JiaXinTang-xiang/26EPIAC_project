#ifndef POWER_TASK_H
#define POWER_TASK_H

#include "bsp_power.h"

/* 三串锂电池的提前充电提醒值，需结合电芯规格及实际负载验证。 */
#define POWER_LOW_VOLTAGE_V 10.8f

/* 供Keil Watch读取：电压单位V；valid表示最近一次采样成功；
 * low_alarm为锁存报警，上电初值为0，触发后保持1直到重新上电。
 */
extern volatile float power_voltage_v;
extern volatile uint8_t power_voltage_valid;
extern volatile uint8_t power_low_alarm;

/* 每100ms由唯一电源任务调用；采样失败会重新开始低压确认。
 * 例如观察power_voltage_v与万用表读数，再测试低压持续1秒是否长鸣。
 */
void Power_Update(void);

/* 已初始化ADC1和蜂鸣器GPIO后创建此任务，内部周期为100ms。 */
void Power_task(void *argument);

#endif
