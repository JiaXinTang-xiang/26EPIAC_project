#ifndef RUNMAP_HOST_MAIN_H
#define RUNMAP_HOST_MAIN_H
#include <stdint.h>
#include <stddef.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { int dummy; } CAN_HandleTypeDef;
typedef struct { int dummy; } UART_HandleTypeDef;
extern UART_HandleTypeDef huart6;
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, const uint8_t *bytes,
                                   uint16_t size, uint32_t timeout);
typedef struct { uint32_t IDE, ExtId, StdId, DLC, RTR; } CAN_RxHeaderTypeDef;
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);
/* 电脑替身：板上由CMSIS提供PRIMASK寄存器操作。 */
static inline uint32_t __get_PRIMASK(void) { return 0U; }
static inline void __disable_irq(void) { }
static inline void __set_PRIMASK(uint32_t value) { (void)value; }
#define CAN_IT_RX_FIFO0_MSG_PENDING 1U
#define CAN_RX_FIFO0 0U
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_CAN_DeactivateNotification(CAN_HandleTypeDef *h, uint32_t value);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h, uint32_t value);
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *h, uint32_t fifo);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h, uint32_t fifo,
                                      CAN_RxHeaderTypeDef *header, uint8_t *data);
#endif
