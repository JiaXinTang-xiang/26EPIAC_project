#ifndef COMMUNICATION_UART_MOCK_H
#define COMMUNICATION_UART_MOCK_H
/* 仅电脑替身，不入Keil；UART DMA完成由用例手动推进，控制器仍链接工程原源码。 */
#include "main.h"
typedef struct { volatile uint32_t gState; } UART_HandleTypeDef;
#define HAL_UART_STATE_READY 0x20U
#define HAL_UART_STATE_BUSY_TX 0x21U
extern UART_HandleTypeDef huart1;
uint8_t UART_Send_Data(UART_HandleTypeDef *uart, uint8_t *data, uint16_t length);
#define __DMB() ((void)0)
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(x) ((void)(x))
#endif
