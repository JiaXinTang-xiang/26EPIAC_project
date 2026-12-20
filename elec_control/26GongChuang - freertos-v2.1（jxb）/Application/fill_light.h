#ifndef FILL_LIGHT_H
#define FILL_LIGHT_H

#include "stm32f4xx_hal.h"

/* 初始化 Servo2（PD13）补光灯输出。由 main 在任务启动前调用一次。
 * 返回HAL_OK表示初始化成功，否则表示硬件资源初始化失败。 */
HAL_StatusTypeDef FillLight_Init(void);
/* 统一设置所有灯珠的颜色和亮度，red、green、blue、brightness均为0~255。
 * brightness为0时全部熄灭；在任务上下文调用，等待DMA发送及灯珠锁存。
 * HAL_BUSY表示已有调用正在发送，HAL_OK表示本次数据发送完成。 */
HAL_StatusTypeDef FillLight_SetColor(uint8_t red, uint8_t green, uint8_t blue, uint8_t brightness);
/* 按arm_config.h中的默认RGB和亮度点亮补光灯。 */
HAL_StatusTypeDef FillLight_On(void);
/* 使用相同的暖白色，亮度取 0～255。 */
HAL_StatusTypeDef FillLight_SetBrightness(uint8_t brightness);
/* 发送全零颜色数据，关闭全部灯珠；后续可再次调用FillLight_On恢复默认补光。 */
HAL_StatusTypeDef FillLight_Off(void);

#endif
