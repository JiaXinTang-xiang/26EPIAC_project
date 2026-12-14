#ifndef HWT101_I2C_H
#define HWT101_I2C_H

#include <stdint.h>

void HWT101_I2C_Init(void);
int32_t HWT101_I2C_ReadBytes(uint8_t dev,
                             uint8_t reg,
                             uint8_t *data,
                             uint32_t length);
int32_t HWT101_I2C_WriteBytes(uint8_t dev,
                              uint8_t reg,
                              uint8_t *data,
                              uint32_t length);

#endif
