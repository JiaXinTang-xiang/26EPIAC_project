#include "hwt101.h"



#define HWT101_I2C_ADDRESS  0x50U

static uint8_t hwt101_ready;

static void HWT101_OnRegisterUpdate(uint32_t reg, uint32_t count)
{
    (void)reg;
    (void)count;
}

static void HWT101_DelayMs(uint16_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

uint8_t HWT101_Init(void)
{
    HWT101_I2C_Init();
    if (WitInit(WIT_PROTOCOL_I2C, HWT101_I2C_ADDRESS) != WIT_HAL_OK)
    {
        hwt101_ready = 0U;
        return 0U;
    }
    if (WitI2cFuncRegister(HWT101_I2C_WriteBytes, HWT101_I2C_ReadBytes) != WIT_HAL_OK)
    {
        hwt101_ready = 0U;
        return 0U;
    }
    if (WitRegisterCallBack(HWT101_OnRegisterUpdate) != WIT_HAL_OK)
    {
        hwt101_ready = 0U;
        return 0U;
    }
    (void)WitDelayMsRegister(HWT101_DelayMs);
    hwt101_ready = 1U;
    return 1U;
}

uint8_t HWT101_Read(hwt101_data_t *data)
{
    uint8_t index;

    if ((data == NULL) || (hwt101_ready == 0U))
    {
        return 0U;
    }

    if (WitReadReg(AX, 13U) != WIT_HAL_OK)
    {
        return 0U;
    }

    for (index = 0U; index < 3U; index++)
    {
        data->acceleration[index] = (float)sReg[AX + index] / 32768.0f * 16.0f;
        data->angular_velocity[index] = (float)sReg[GX + index] / 32768.0f * 2000.0f;
        data->angle[index] = (float)sReg[Roll + index] / 32768.0f * 180.0f;
        data->magnetic[index] = sReg[HX + index];
    }
    data->temperature_raw = sReg[TEMP];
    return 1U;
}

uint8_t HWT101_IsReady(void)
{
    return hwt101_ready;
}
