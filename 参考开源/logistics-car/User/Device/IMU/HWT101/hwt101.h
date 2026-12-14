#ifndef HWT101_H
#define HWT101_H

#include <string.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

#include "hwt101_i2c.h"
#include "wit_c_sdk.h"

typedef struct
{
    float acceleration[3];
    float angular_velocity[3];
    float angle[3];
    int16_t magnetic[3];
    int16_t temperature_raw;
} hwt101_data_t;

uint8_t HWT101_Init(void);
uint8_t HWT101_Read(hwt101_data_t *data);
uint8_t HWT101_IsReady(void);

#endif
