#include "bmi088.h"

static const bmi088_reg_config_t BMI088_Accel_Config[] =
{
    {BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE,             BMI088_ACC_PWR_CTRL_ERROR},
    {BMI088_ACC_PWR_CONF, BMI088_ACC_ACTIVE_MODE,        BMI088_ACC_PWR_CONF_ERROR},
    {BMI088_ACC_CONF,     BMI088_ACC_NORMAL_800_HZ,      BMI088_ACC_CONF_ERROR},
    {BMI088_ACC_RANGE,    BMI088_ACC_RANGE_3G,           BMI088_ACC_RANGE_ERROR},
    {BMI088_INT1_IO_CTRL, BMI088_ACC_INT1_ENABLE_LOW_PP, BMI088_INT1_IO_CTRL_ERROR},
    {BMI088_INT_MAP_DATA, BMI088_ACC_DRDY_TO_INT1,       BMI088_INT_MAP_DATA_ERROR},
};

static const bmi088_reg_config_t BMI088_Gyro_Config[] =
{
    {BMI088_GYRO_RANGE,     BMI088_GYRO_RANGE_500_DPS, BMI088_GYRO_RANGE_ERROR},
    {BMI088_GYRO_BANDWIDTH, BMI088_GYRO_1000_116_HZ,    BMI088_GYRO_BANDWIDTH_ERROR},
    {BMI088_GYRO_LPM1,      BMI088_GYRO_NORMAL_MODE,     BMI088_GYRO_LPM1_ERROR},
    {BMI088_GYRO_CTRL,      BMI088_GYRO_DRDY_ENABLE,     BMI088_GYRO_CTRL_ERROR},
    {BMI088_GYRO_IO_CONF,   BMI088_GYRO_INT3_LOW_PP,     BMI088_GYRO_IO_CONF_ERROR},
    {BMI088_GYRO_IO_MAP,    BMI088_GYRO_DRDY_TO_INT3,    BMI088_GYRO_IO_MAP_ERROR},
};

/*---------------------------------------------------------------DWT微秒延时初始化---------------------------------------------------------------*/
static void BMI088_DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/*-------------------------------------------------------------------微秒延时-------------------------------------------------------------------*/
static void BMI088_Delay_us(uint32_t delay_us)
{
    uint32_t start;
    uint32_t cycles;

    if (delay_us == 0U)
    {
        return;
    }

    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        BMI088_DWT_Init();
    }

    cycles = (uint32_t)(((uint64_t)SystemCoreClock * delay_us) / 1000000ULL);
    start = DWT->CYCCNT;

    while ((uint32_t)(DWT->CYCCNT - start) < cycles)
    {
    }
}

/*-----------------------------------------------------------------SPI字节收发-----------------------------------------------------------------*/
static uint8_t BMI088_SPI_Transmit_Byte(uint8_t transmit_data, uint8_t *receive_data)
{
    uint8_t data = 0U;

    if (HAL_SPI_TransmitReceive(&hspi2, &transmit_data, &data, 1U, BMI088_SPI_TIMEOUT_MS) != HAL_OK)
    {
        return BMI088_SPI_ERROR;
    }

    if (receive_data != NULL)
    {
        *receive_data = data;
    }

    return BMI088_OK;
}

/*-------------------------------------------------------------加速度计写单个寄存器-------------------------------------------------------------*/
static uint8_t BMI088_Accel_Write_Single_Reg(uint8_t reg, uint8_t data)
{
    uint8_t error;

    HAL_GPIO_WritePin(BMI088_ACC_CS_GPIO_Port, BMI088_ACC_CS_Pin, GPIO_PIN_RESET);
    error = BMI088_SPI_Transmit_Byte(reg, NULL);
    if (error == BMI088_OK)
    {
        error = BMI088_SPI_Transmit_Byte(data, NULL);
    }
    HAL_GPIO_WritePin(BMI088_ACC_CS_GPIO_Port, BMI088_ACC_CS_Pin, GPIO_PIN_SET);

    return error;
}

/*-------------------------------------------------------------加速度计读单个寄存器-------------------------------------------------------------*/
static uint8_t BMI088_Accel_Read_Single_Reg(uint8_t reg, uint8_t *data)
{
    uint8_t error;

    if (data == NULL)
    {
        return BMI088_BAD_ARGUMENT;
    }

    HAL_GPIO_WritePin(BMI088_ACC_CS_GPIO_Port, BMI088_ACC_CS_Pin, GPIO_PIN_RESET);
    error = BMI088_SPI_Transmit_Byte((uint8_t)(reg | BMI088_SPI_READ), NULL);
    if (error == BMI088_OK)
    {
        error = BMI088_SPI_Transmit_Byte(BMI088_SPI_DUMMY, NULL);
    }
    if (error == BMI088_OK)
    {
        error = BMI088_SPI_Transmit_Byte(BMI088_SPI_DUMMY, data);
    }
    HAL_GPIO_WritePin(BMI088_ACC_CS_GPIO_Port, BMI088_ACC_CS_Pin, GPIO_PIN_SET);

    return error;
}

/*-------------------------------------------------------------加速度计连续读取寄存器-------------------------------------------------------------*/
static uint8_t BMI088_Accel_Read_Multi_Reg(uint8_t reg, uint8_t *data, uint8_t length)
{
    uint8_t error;
    uint8_t index;

    if ((data == NULL) || (length == 0U))
    {
        return BMI088_BAD_ARGUMENT;
    }

    HAL_GPIO_WritePin(BMI088_ACC_CS_GPIO_Port, BMI088_ACC_CS_Pin, GPIO_PIN_RESET);
    error = BMI088_SPI_Transmit_Byte((uint8_t)(reg | BMI088_SPI_READ), NULL);
    if (error == BMI088_OK)
    {
        error = BMI088_SPI_Transmit_Byte(BMI088_SPI_DUMMY, NULL);
    }

    for (index = 0U; (index < length) && (error == BMI088_OK); index++)
    {
        error = BMI088_SPI_Transmit_Byte(BMI088_SPI_DUMMY, &data[index]);
    }
    HAL_GPIO_WritePin(BMI088_ACC_CS_GPIO_Port, BMI088_ACC_CS_Pin, GPIO_PIN_SET);

    return error;
}

/*---------------------------------------------------------------陀螺仪写单个寄存器---------------------------------------------------------------*/
static uint8_t BMI088_Gyro_Write_Single_Reg(uint8_t reg, uint8_t data)
{
    uint8_t error;

    HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port, BMI088_GYRO_CS_Pin, GPIO_PIN_RESET);
    error = BMI088_SPI_Transmit_Byte(reg, NULL);
    if (error == BMI088_OK)
    {
        error = BMI088_SPI_Transmit_Byte(data, NULL);
    }
    HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port, BMI088_GYRO_CS_Pin, GPIO_PIN_SET);

    return error;
}

/*---------------------------------------------------------------陀螺仪读单个寄存器---------------------------------------------------------------*/
static uint8_t BMI088_Gyro_Read_Single_Reg(uint8_t reg, uint8_t *data)
{
    uint8_t error;

    if (data == NULL)
    {
        return BMI088_BAD_ARGUMENT;
    }

    HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port, BMI088_GYRO_CS_Pin, GPIO_PIN_RESET);
    error = BMI088_SPI_Transmit_Byte((uint8_t)(reg | BMI088_SPI_READ), NULL);
    if (error == BMI088_OK)
    {
        error = BMI088_SPI_Transmit_Byte(BMI088_SPI_DUMMY, data);
    }
    HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port, BMI088_GYRO_CS_Pin, GPIO_PIN_SET);

    return error;
}

/*---------------------------------------------------------------陀螺仪连续读取寄存器---------------------------------------------------------------*/
static uint8_t BMI088_Gyro_Read_Multi_Reg(uint8_t reg, uint8_t *data, uint8_t length)
{
    uint8_t error;
    uint8_t index;

    if ((data == NULL) || (length == 0U))
    {
        return BMI088_BAD_ARGUMENT;
    }

    HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port, BMI088_GYRO_CS_Pin, GPIO_PIN_RESET);
    error = BMI088_SPI_Transmit_Byte((uint8_t)(reg | BMI088_SPI_READ), NULL);
    for (index = 0U; (index < length) && (error == BMI088_OK); index++)
    {
        error = BMI088_SPI_Transmit_Byte(BMI088_SPI_DUMMY, &data[index]);
    }
    HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port, BMI088_GYRO_CS_Pin, GPIO_PIN_SET);

    return error;
}

/*---------------------------------------------------------------BMI088加速度计初始化---------------------------------------------------------------*/
static uint8_t BMI088_Accel_Init(void)
{
    uint8_t register_data;
    uint8_t error;
    size_t index;

    /* 官方例程连续读取两次Chip ID，以使加速度计SPI通信进入正常状态。 */
    error = BMI088_Accel_Read_Single_Reg(BMI088_ACC_CHIP_ID, &register_data);
    if (error != BMI088_OK)
    {
        return error;
    }
    BMI088_Delay_us(BMI088_COM_WAIT_US);

    error = BMI088_Accel_Read_Single_Reg(BMI088_ACC_CHIP_ID, &register_data);
    if (error != BMI088_OK)
    {
        return error;
    }
    BMI088_Delay_us(BMI088_COM_WAIT_US);

    error = BMI088_Accel_Write_Single_Reg(BMI088_ACC_SOFTRESET, BMI088_SOFTRESET_VALUE);
    if (error != BMI088_OK)
    {
        return error;
    }
    HAL_Delay(BMI088_RESET_WAIT_MS);

    error = BMI088_Accel_Read_Single_Reg(BMI088_ACC_CHIP_ID, &register_data);
    if (error != BMI088_OK)
    {
        return error;
    }
    BMI088_Delay_us(BMI088_COM_WAIT_US);

    error = BMI088_Accel_Read_Single_Reg(BMI088_ACC_CHIP_ID, &register_data);
    if (error != BMI088_OK)
    {
        return error;
    }
    BMI088_Delay_us(BMI088_COM_WAIT_US);

    if (register_data != BMI088_ACC_CHIP_ID_VALUE)
    {
        return BMI088_NO_SENSOR;
    }

    for (index = 0U; index < (sizeof(BMI088_Accel_Config) / sizeof(BMI088_Accel_Config[0])); index++)
    {
        error = BMI088_Accel_Write_Single_Reg(BMI088_Accel_Config[index].reg,
                                              BMI088_Accel_Config[index].value);
        if (error != BMI088_OK)
        {
            return error;
        }
        BMI088_Delay_us(BMI088_COM_WAIT_US);

        error = BMI088_Accel_Read_Single_Reg(BMI088_Accel_Config[index].reg, &register_data);
        if (error != BMI088_OK)
        {
            return error;
        }
        BMI088_Delay_us(BMI088_COM_WAIT_US);

        if (register_data != BMI088_Accel_Config[index].value)
        {
            return BMI088_Accel_Config[index].error;
        }
    }

    return BMI088_OK;
}

/*----------------------------------------------------------------BMI088陀螺仪初始化----------------------------------------------------------------*/
static uint8_t BMI088_Gyro_Init(void)
{
    uint8_t register_data;
    uint8_t error;
    size_t index;

    error = BMI088_Gyro_Read_Single_Reg(BMI088_GYRO_CHIP_ID, &register_data);
    if (error != BMI088_OK)
    {
        return error;
    }
    BMI088_Delay_us(BMI088_COM_WAIT_US);

    error = BMI088_Gyro_Read_Single_Reg(BMI088_GYRO_CHIP_ID, &register_data);
    if (error != BMI088_OK)
    {
        return error;
    }
    BMI088_Delay_us(BMI088_COM_WAIT_US);

    error = BMI088_Gyro_Write_Single_Reg(BMI088_GYRO_SOFTRESET, BMI088_SOFTRESET_VALUE);
    if (error != BMI088_OK)
    {
        return error;
    }
    HAL_Delay(BMI088_RESET_WAIT_MS);

    error = BMI088_Gyro_Read_Single_Reg(BMI088_GYRO_CHIP_ID, &register_data);
    if (error != BMI088_OK)
    {
        return error;
    }
    BMI088_Delay_us(BMI088_COM_WAIT_US);

    error = BMI088_Gyro_Read_Single_Reg(BMI088_GYRO_CHIP_ID, &register_data);
    if (error != BMI088_OK)
    {
        return error;
    }
    BMI088_Delay_us(BMI088_COM_WAIT_US);

    if (register_data != BMI088_GYRO_CHIP_ID_VALUE)
    {
        return BMI088_NO_SENSOR;
    }

    for (index = 0U; index < (sizeof(BMI088_Gyro_Config) / sizeof(BMI088_Gyro_Config[0])); index++)
    {
        error = BMI088_Gyro_Write_Single_Reg(BMI088_Gyro_Config[index].reg,
                                             BMI088_Gyro_Config[index].value);
        if (error != BMI088_OK)
        {
            return error;
        }
        BMI088_Delay_us(BMI088_COM_WAIT_US);

        error = BMI088_Gyro_Read_Single_Reg(BMI088_Gyro_Config[index].reg, &register_data);
        if (error != BMI088_OK)
        {
            return error;
        }
        BMI088_Delay_us(BMI088_COM_WAIT_US);

        if (register_data != BMI088_Gyro_Config[index].value)
        {
            return BMI088_Gyro_Config[index].error;
        }
    }

    return BMI088_OK;
}

/*------------------------------------------------------------------BMI088初始化------------------------------------------------------------------*/
uint8_t BMI088_Init(void)
{
    uint8_t error;

    BMI088_DWT_Init();
    HAL_GPIO_WritePin(BMI088_ACC_CS_GPIO_Port, BMI088_ACC_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BMI088_GYRO_CS_GPIO_Port, BMI088_GYRO_CS_Pin, GPIO_PIN_SET);
    BMI088_Delay_us(BMI088_COM_WAIT_US);

    error = BMI088_Accel_Init();
    if (error != BMI088_OK)
    {
        return error;
    }

    return BMI088_Gyro_Init();
}

/*---------------------------------------------------------------读取BMI088原始数据---------------------------------------------------------------*/
uint8_t BMI088_ReadRaw(int16_t gyro[3], int16_t accel[3], int16_t *temperature_raw)
{
    uint8_t accel_buffer[6];
    uint8_t gyro_buffer[8];
    uint8_t temperature_buffer[2];
    uint8_t error;
    int16_t raw_temperature;

    if ((gyro == NULL) || (accel == NULL) || (temperature_raw == NULL))
    {
        return BMI088_BAD_ARGUMENT;
    }

    error = BMI088_Accel_Read_Multi_Reg(BMI088_ACC_X_L, accel_buffer, sizeof(accel_buffer));
    if (error != BMI088_OK)
    {
        return error;
    }

    error = BMI088_Gyro_Read_Multi_Reg(BMI088_GYRO_CHIP_ID, gyro_buffer, sizeof(gyro_buffer));
    if (error != BMI088_OK)
    {
        return error;
    }
    if (gyro_buffer[0] != BMI088_GYRO_CHIP_ID_VALUE)
    {
        return BMI088_NO_SENSOR;
    }

    error = BMI088_Accel_Read_Multi_Reg(BMI088_TEMP_M, temperature_buffer, sizeof(temperature_buffer));
    if (error != BMI088_OK)
    {
        return error;
    }

    accel[0] = (int16_t)(((uint16_t)accel_buffer[1] << 8) | accel_buffer[0]);
    accel[1] = (int16_t)(((uint16_t)accel_buffer[3] << 8) | accel_buffer[2]);
    accel[2] = (int16_t)(((uint16_t)accel_buffer[5] << 8) | accel_buffer[4]);

    gyro[0] = (int16_t)(((uint16_t)gyro_buffer[3] << 8) | gyro_buffer[2]);
    gyro[1] = (int16_t)(((uint16_t)gyro_buffer[5] << 8) | gyro_buffer[4]);
    gyro[2] = (int16_t)(((uint16_t)gyro_buffer[7] << 8) | gyro_buffer[6]);

    raw_temperature = (int16_t)(((uint16_t)temperature_buffer[0] << 3) |
                                (temperature_buffer[1] >> 5));
    if (raw_temperature > 1023)
    {
        raw_temperature -= 2048;
    }
    *temperature_raw = raw_temperature;

    return BMI088_OK;
}

/*---------------------------------------------------------------读取BMI088解析数据---------------------------------------------------------------*/
uint8_t BMI088_Read(float gyro[3], float accel[3], float *temperature_c)
{
    int16_t raw_gyro[3];
    int16_t raw_accel[3];
    int16_t raw_temperature;
    uint8_t error;
    uint8_t index;

    if ((gyro == NULL) || (accel == NULL) || (temperature_c == NULL))
    {
        return BMI088_BAD_ARGUMENT;
    }

    error = BMI088_ReadRaw(raw_gyro, raw_accel, &raw_temperature);
    if (error != BMI088_OK)
    {
        return error;
    }

    for (index = 0U; index < 3U; index++)
    {
        gyro[index] = raw_gyro[index] * BMI088_GYRO_500_SENSITIVITY;
        accel[index] = raw_accel[index] * BMI088_ACCEL_3G_SENSITIVITY;
    }
    *temperature_c = raw_temperature * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;

    return BMI088_OK;
}
