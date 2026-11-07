#ifndef OLED_HOST_BSP_H
#define OLED_HOST_BSP_H

/* 电脑测试用HAL替身；不加入Keil工程，不参与板子固件。 */
#include <stdint.h>
#include <stddef.h>

typedef struct { int unused; } I2C_HandleTypeDef;
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef *handle,
                                        uint16_t address, uint8_t *data,
                                        uint16_t size, uint32_t timeout);
#endif
