#ifndef K230_I2C_SLAVE_H
#define K230_I2C_SLAVE_H

#include <stdint.h>

void K230_I2C_Slave_Init(void);
void K230_I2C_Slave_ExtiCallback(uint16_t gpio_pin);
void K230_I2C_Slave_Process(void);

#endif
