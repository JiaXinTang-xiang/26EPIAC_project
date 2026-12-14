#ifndef _BMI088_H
#define _BMI088_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "main.h"
#include "spi.h"

#define BMI088_OK                         0x00U
#define BMI088_ACC_PWR_CTRL_ERROR         0x01U
#define BMI088_ACC_PWR_CONF_ERROR         0x02U
#define BMI088_ACC_CONF_ERROR             0x03U
#define BMI088_ACC_RANGE_ERROR            0x05U
#define BMI088_INT1_IO_CTRL_ERROR         0x06U
#define BMI088_INT_MAP_DATA_ERROR         0x07U
#define BMI088_GYRO_RANGE_ERROR           0x08U
#define BMI088_GYRO_BANDWIDTH_ERROR       0x09U
#define BMI088_GYRO_LPM1_ERROR            0x0AU
#define BMI088_GYRO_CTRL_ERROR            0x0BU
#define BMI088_GYRO_IO_CONF_ERROR         0x0CU
#define BMI088_GYRO_IO_MAP_ERROR          0x0DU
#define BMI088_SPI_ERROR                  0xFDU
#define BMI088_BAD_ARGUMENT               0xFEU
#define BMI088_NO_SENSOR                  0xFFU

#define BMI088_SPI_TIMEOUT_MS             10U
#define BMI088_COM_WAIT_US                150U
#define BMI088_RESET_WAIT_MS              80U
#define BMI088_SPI_READ                   0x80U
#define BMI088_SPI_DUMMY                  0x55U

#define BMI088_ACC_CHIP_ID                0x00U
#define BMI088_ACC_CHIP_ID_VALUE          0x1EU
#define BMI088_ACC_X_L                    0x12U
#define BMI088_TEMP_M                     0x22U
#define BMI088_ACC_CONF                   0x40U
#define BMI088_ACC_RANGE                  0x41U
#define BMI088_INT1_IO_CTRL               0x53U
#define BMI088_INT_MAP_DATA               0x58U
#define BMI088_ACC_PWR_CONF               0x7CU
#define BMI088_ACC_PWR_CTRL               0x7DU
#define BMI088_ACC_SOFTRESET              0x7EU

#define BMI088_ACC_ENABLE                 0x04U
#define BMI088_ACC_ACTIVE_MODE            0x00U
#define BMI088_ACC_NORMAL_800_HZ          0xABU
#define BMI088_ACC_RANGE_3G               0x00U
#define BMI088_ACC_INT1_ENABLE_LOW_PP     0x08U
#define BMI088_ACC_DRDY_TO_INT1           0x04U
#define BMI088_SOFTRESET_VALUE            0xB6U

#define BMI088_GYRO_CHIP_ID               0x00U
#define BMI088_GYRO_CHIP_ID_VALUE         0x0FU
#define BMI088_GYRO_RANGE                 0x0FU
#define BMI088_GYRO_BANDWIDTH             0x10U
#define BMI088_GYRO_LPM1                  0x11U
#define BMI088_GYRO_SOFTRESET             0x14U
#define BMI088_GYRO_CTRL                  0x15U
#define BMI088_GYRO_IO_CONF               0x16U
#define BMI088_GYRO_IO_MAP                0x18U

#define BMI088_GYRO_RANGE_500_DPS         0x02U
#define BMI088_GYRO_1000_116_HZ           0x82U
#define BMI088_GYRO_NORMAL_MODE           0x00U
#define BMI088_GYRO_DRDY_ENABLE           0x80U
#define BMI088_GYRO_INT3_LOW_PP           0x00U
#define BMI088_GYRO_DRDY_TO_INT3          0x01U

#define BMI088_ACCEL_3G_SENSITIVITY       0.0008974358974f
#define BMI088_GYRO_500_SENSITIVITY       0.0002663161090f
#define BMI088_TEMP_FACTOR                0.125f
#define BMI088_TEMP_OFFSET                23.0f

typedef enum
{
    BMI088_DEVICE_ACCEL = 0,
    BMI088_DEVICE_GYRO
} bmi088_device_t;

typedef struct
{
    uint8_t reg;
    uint8_t value;
    uint8_t error;
} bmi088_reg_config_t;

uint8_t BMI088_Init(void);
uint8_t BMI088_ReadRaw(int16_t gyro[3], int16_t accel[3], int16_t *temperature_raw);
uint8_t BMI088_Read(float gyro[3], float accel[3], float *temperature_c);

#endif

