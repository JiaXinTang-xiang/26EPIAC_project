#include "hwt101_i2c.h"

#include "main.h"

#define HWT101_I2C_DELAY_US       2U
#define HWT101_I2C_TIMEOUT_LOOPS  1000U

static void HWT101_I2C_DelayUs(uint32_t us)
{
    uint32_t start;
    uint32_t cycles;

    if (us == 0U)
    {
        return;
    }

    if ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) == 0U)
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0U;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }

    cycles = (SystemCoreClock / 1000000U) * us;
    start = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles)
    {
    }
}

static void HWT101_I2C_SdaOutput(void)
{
    GPIO_InitTypeDef gpio = {0};

    gpio.Pin = HWT101_SDA_Pin;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(HWT101_SDA_GPIO_Port, &gpio);
}

static void HWT101_I2C_SdaInput(void)
{
    GPIO_InitTypeDef gpio = {0};

    gpio.Pin = HWT101_SDA_Pin;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(HWT101_SDA_GPIO_Port, &gpio);
}

static void HWT101_I2C_SclLow(void)
{
    HAL_GPIO_WritePin(HWT101_SCL_GPIO_Port, HWT101_SCL_Pin, GPIO_PIN_RESET);
}

static void HWT101_I2C_SclRelease(void)
{
    HAL_GPIO_WritePin(HWT101_SCL_GPIO_Port, HWT101_SCL_Pin, GPIO_PIN_SET);
}

static void HWT101_I2C_SdaLow(void)
{
    HWT101_I2C_SdaOutput();
    HAL_GPIO_WritePin(HWT101_SDA_GPIO_Port, HWT101_SDA_Pin, GPIO_PIN_RESET);
}

static void HWT101_I2C_SdaRelease(void)
{
    HWT101_I2C_SdaOutput();
    HAL_GPIO_WritePin(HWT101_SDA_GPIO_Port, HWT101_SDA_Pin, GPIO_PIN_SET);
}

static GPIO_PinState HWT101_I2C_SdaRead(void)
{
    return HAL_GPIO_ReadPin(HWT101_SDA_GPIO_Port, HWT101_SDA_Pin);
}

static int32_t HWT101_I2C_WaitSclHigh(void)
{
    uint32_t timeout = HWT101_I2C_TIMEOUT_LOOPS;

    HWT101_I2C_SclRelease();
    while ((HAL_GPIO_ReadPin(HWT101_SCL_GPIO_Port, HWT101_SCL_Pin) == GPIO_PIN_RESET) &&
           (timeout > 0U))
    {
        timeout--;
        HWT101_I2C_DelayUs(1U);
    }

    return (timeout == 0U) ? 0 : 1;
}

static void HWT101_I2C_Start(void)
{
    HWT101_I2C_SdaRelease();
    (void)HWT101_I2C_WaitSclHigh();
    HWT101_I2C_DelayUs(HWT101_I2C_DELAY_US);
    HWT101_I2C_SdaLow();
    HWT101_I2C_DelayUs(HWT101_I2C_DELAY_US);
    HWT101_I2C_SclLow();
}

static void HWT101_I2C_Stop(void)
{
    HWT101_I2C_SdaLow();
    HWT101_I2C_DelayUs(HWT101_I2C_DELAY_US);
    (void)HWT101_I2C_WaitSclHigh();
    HWT101_I2C_DelayUs(HWT101_I2C_DELAY_US);
    HWT101_I2C_SdaRelease();
    HWT101_I2C_DelayUs(HWT101_I2C_DELAY_US);
}

static void HWT101_I2C_WriteBit(uint8_t bit)
{
    if (bit != 0U)
    {
        HWT101_I2C_SdaRelease();
    }
    else
    {
        HWT101_I2C_SdaLow();
    }

    HWT101_I2C_DelayUs(HWT101_I2C_DELAY_US);
    (void)HWT101_I2C_WaitSclHigh();
    HWT101_I2C_DelayUs(HWT101_I2C_DELAY_US);
    HWT101_I2C_SclLow();
}

static uint8_t HWT101_I2C_ReadBit(void)
{
    uint8_t bit;

    HWT101_I2C_SdaInput();
    HWT101_I2C_DelayUs(HWT101_I2C_DELAY_US);
    (void)HWT101_I2C_WaitSclHigh();
    HWT101_I2C_DelayUs(HWT101_I2C_DELAY_US);
    bit = (HWT101_I2C_SdaRead() == GPIO_PIN_SET) ? 1U : 0U;
    HWT101_I2C_SclLow();
    return bit;
}

static void HWT101_I2C_WriteByte(uint8_t value)
{
    uint8_t bit;

    for (bit = 0U; bit < 8U; bit++)
    {
        HWT101_I2C_WriteBit((uint8_t)((value & 0x80U) != 0U));
        value <<= 1U;
    }
}

static uint8_t HWT101_I2C_ReadByte(uint8_t ack)
{
    uint8_t bit;
    uint8_t value = 0U;

    for (bit = 0U; bit < 8U; bit++)
    {
        value = (uint8_t)((value << 1U) | HWT101_I2C_ReadBit());
    }
    HWT101_I2C_WriteBit((ack != 0U) ? 0U : 1U);
    return value;
}

static int32_t HWT101_I2C_WaitAck(void)
{
    uint8_t ack;

    HWT101_I2C_SdaInput();
    HWT101_I2C_DelayUs(HWT101_I2C_DELAY_US);
    if (!HWT101_I2C_WaitSclHigh())
    {
        HWT101_I2C_Stop();
        return 0;
    }

    HWT101_I2C_DelayUs(HWT101_I2C_DELAY_US);
    ack = (HWT101_I2C_SdaRead() == GPIO_PIN_RESET) ? 1U : 0U;
    HWT101_I2C_SclLow();
    return (ack != 0U) ? 1 : 0;
}

static int32_t HWT101_I2C_SendByteChecked(uint8_t value)
{
    HWT101_I2C_WriteByte(value);
    return HWT101_I2C_WaitAck();
}

void HWT101_I2C_Init(void)
{
    HWT101_I2C_SdaOutput();
    HWT101_I2C_SdaRelease();
    HWT101_I2C_SclRelease();
    HWT101_I2C_DelayUs(HWT101_I2C_DELAY_US);
}

int32_t HWT101_I2C_ReadBytes(uint8_t dev,
                             uint8_t reg,
                             uint8_t *data,
                             uint32_t length)
{
    uint32_t index;

    if ((data == NULL) || (length == 0U))
    {
        return 0;
    }

    HWT101_I2C_Start();
    if (!HWT101_I2C_SendByteChecked(dev) ||
        !HWT101_I2C_SendByteChecked(reg))
    {
        HWT101_I2C_Stop();
        return 0;
    }

    HWT101_I2C_Start();
    if (!HWT101_I2C_SendByteChecked((uint8_t)(dev | 0x01U)))
    {
        HWT101_I2C_Stop();
        return 0;
    }

    for (index = 0U; index < length; index++)
    {
        data[index] = HWT101_I2C_ReadByte((index + 1U < length) ? 1U : 0U);
    }

    HWT101_I2C_Stop();
    return 1;
}

int32_t HWT101_I2C_WriteBytes(uint8_t dev,
                              uint8_t reg,
                              uint8_t *data,
                              uint32_t length)
{
    uint32_t index;

    if ((data == NULL) && (length != 0U))
    {
        return 0;
    }

    HWT101_I2C_Start();
    if (!HWT101_I2C_SendByteChecked(dev) ||
        !HWT101_I2C_SendByteChecked(reg))
    {
        HWT101_I2C_Stop();
        return 0;
    }

    for (index = 0U; index < length; index++)
    {
        if (!HWT101_I2C_SendByteChecked(data[index]))
        {
            HWT101_I2C_Stop();
            return 0;
        }
    }

    HWT101_I2C_Stop();
    return 1;
}
