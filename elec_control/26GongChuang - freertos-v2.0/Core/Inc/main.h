/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define Motor1_DIR_Pin GPIO_PIN_2
#define Motor1_DIR_GPIO_Port GPIOE
#define Motor2_EN_Pin GPIO_PIN_3
#define Motor2_EN_GPIO_Port GPIOE
#define Motor2_DIR_Pin GPIO_PIN_4
#define Motor2_DIR_GPIO_Port GPIOE
#define Motor1_STP_Pin GPIO_PIN_5
#define Motor1_STP_GPIO_Port GPIOE
#define Motor2_STP_Pin GPIO_PIN_6
#define Motor2_STP_GPIO_Port GPIOE
#define SPI2_CS_Pin GPIO_PIN_1
#define SPI2_CS_GPIO_Port GPIOC
#define SPI1_CS_Pin GPIO_PIN_4
#define SPI1_CS_GPIO_Port GPIOA
#define POWER_ADC_Pin GPIO_PIN_5
#define POWER_ADC_GPIO_Port GPIOC
#define IO1_Pin GPIO_PIN_0
#define IO1_GPIO_Port GPIOB
#define IO2_Pin GPIO_PIN_1
#define IO2_GPIO_Port GPIOB
#define IO3_Pin GPIO_PIN_7
#define IO3_GPIO_Port GPIOE
#define LED1_Pin GPIO_PIN_8
#define LED1_GPIO_Port GPIOE
#define LED2_Pin GPIO_PIN_9
#define LED2_GPIO_Port GPIOE
#define LED3_Pin GPIO_PIN_10
#define LED3_GPIO_Port GPIOE
#define IO4_Pin GPIO_PIN_11
#define IO4_GPIO_Port GPIOE
#define IO5_Pin GPIO_PIN_12
#define IO5_GPIO_Port GPIOE
#define IO6_Pin GPIO_PIN_13
#define IO6_GPIO_Port GPIOE
#define IO7_Pin GPIO_PIN_14
#define IO7_GPIO_Port GPIOE
#define IO8_Pin GPIO_PIN_15
#define IO8_GPIO_Port GPIOE
#define BUZZER_Pin GPIO_PIN_14
#define BUZZER_GPIO_Port GPIOB
#define KEY1_Pin GPIO_PIN_10
#define KEY1_GPIO_Port GPIOD
#define KEY2_Pin GPIO_PIN_11
#define KEY2_GPIO_Port GPIOD
#define Servo1_Pin GPIO_PIN_12
#define Servo1_GPIO_Port GPIOD
#define Servo2_Pin GPIO_PIN_13
#define Servo2_GPIO_Port GPIOD
#define Servo3_Pin GPIO_PIN_14
#define Servo3_GPIO_Port GPIOD
#define Servo4_Pin GPIO_PIN_15
#define Servo4_GPIO_Port GPIOD
#define Motor3_EN_Pin GPIO_PIN_4
#define Motor3_EN_GPIO_Port GPIOD
#define Motor3_DIR_Pin GPIO_PIN_5
#define Motor3_DIR_GPIO_Port GPIOD
#define Motor4_EN_Pin GPIO_PIN_6
#define Motor4_EN_GPIO_Port GPIOD
#define Motor4_DIR_Pin GPIO_PIN_7
#define Motor4_DIR_GPIO_Port GPIOD
#define Motor3_STP_Pin GPIO_PIN_4
#define Motor3_STP_GPIO_Port GPIOB
#define Motor4_STP_Pin GPIO_PIN_5
#define Motor4_STP_GPIO_Port GPIOB
#define Motor1_EN_Pin GPIO_PIN_1
#define Motor1_EN_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
