/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "Emm_V5.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* 用户常用参数：修改后重新编译、下载程序。 */
#define MOTOR_DIRECTION              0U       /* 方向：0 顺时针 CW，1 逆时针 CCW */
#define MOTOR_INTERVAL_MS            5000U    /* 上电及每次到位后，等待 3 秒再转动 */
#define MOTOR_ROTATION_ANGLE_DEG      120.0f   /* 每次转动角度，单位：度，取正数 */
#define MOTOR_UNIFORM_SPEED          1U       /* 1：匀速转动后定时停止（角度估算）；0：位置控制（脉冲角度） */
#define MOTOR_USE_FEEDBACK           0U       /* 0：单向控制，不要求回复；1：回读确认，需接驱动 TX 并开启回复 */
#define MOTOR_SETTLE_MS              200U     /* 单向控制时，理论运动时间后额外等待 200ms 稳定 */
#define MOTOR_SPEED_RPM              10U       /* 转动速度，单位：RPM，设置为 60 RPM，使三次 120° 连续转动约 1 秒 */

/* 电机及驱动参数：默认 1.8° 电机（200 整步/圈），无减速机构。 */
#define MOTOR_ADDRESS                1U       /* X42 串口地址，必须与驱动地址一致 */
#define MOTOR_STEPS_PER_REV          200U     /* 1.8° 电机填 200，0.9° 电机填 400 */
#define MOTOR_MICROSTEP              16U      /* 恢复 16 细分；请将驱动菜单也设为 16，保证角度换算一致 */
#define MOTOR_ACCELERATION           10U       /* 0：直接按固定速度运行；匀速模式不使用加减速 */
#define MOTOR_RAMP_MARGIN_MS         0U     /* 位置模式的额外等待余量；匀速模式不使用 */
#define MOTOR_ARRIVAL_TIMEOUT_MS     2000U    /* 理论运动时间后，最多再等待到位 2 秒 */
#define MOTOR_REPLY_TIMEOUT_MS       100U     /* 单次状态查询回复超时 */

/* 角度换算为整数脉冲，四舍五入；16 细分下，120° -> 1067 脉冲，约 120.0375°。 */
#define MOTOR_PULSES_PER_REV         (MOTOR_STEPS_PER_REV * MOTOR_MICROSTEP)
#define MOTOR_MOVE_PULSES_VALUE      (MOTOR_ROTATION_ANGLE_DEG * MOTOR_PULSES_PER_REV / 360.0f + 0.5f)
#define MOTOR_MOVE_PULSES            ((uint32_t)MOTOR_MOVE_PULSES_VALUE)
/* 向上取整得到匀速段理论时间；非零加减速时另加 MOTOR_RAMP_MARGIN_MS。 */
#define MOTOR_MOVE_TIME_MS           ((uint32_t)(((uint64_t)MOTOR_MOVE_PULSES * 60000U +                                       MOTOR_PULSES_PER_REV * MOTOR_SPEED_RPM - 1U) /                                       (MOTOR_PULSES_PER_REV * MOTOR_SPEED_RPM)))

/* 匀速时间 = 角度 / 360 × 60000 / RPM；默认 120°、60 RPM 对应约 333ms。
   时间控制不测量实际角度，启动、停止和串口延迟会带来角度误差。 */
#define MOTOR_UNIFORM_RUN_TIME_MS    ((uint32_t)(MOTOR_ROTATION_ANGLE_DEG * 60000.0f / (360.0f * MOTOR_SPEED_RPM) + 0.5f))

#if MOTOR_DIRECTION > 1U || MOTOR_SPEED_RPM < 1U || MOTOR_SPEED_RPM > 5000U || MOTOR_ACCELERATION > 255U
#error "Invalid motor direction or speed"
#endif
#if MOTOR_STEPS_PER_REV < 1U || MOTOR_MICROSTEP < 1U || MOTOR_MICROSTEP > 255U
#error "Invalid motor step or microstep configuration"
#endif

  /* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

#if MOTOR_USE_FEEDBACK
/* 等待命令成功回执，避免命令被拒绝后误用上一轮的到位状态。
   回执格式：地址 + 功能码 + 0x02（成功）+ 0x6B。 */
static bool Motor_WaitForCommand(uint8_t command)
{
  uint32_t start = HAL_GetTick();
  while ((uint32_t)(HAL_GetTick() - start) < MOTOR_REPLY_TIMEOUT_MS)
  {
    if (rxFrameFlag)
    {
      rxFrameFlag = false;
      if (rxCount == 4U && rxCmd[0] == MOTOR_ADDRESS &&
          rxCmd[1] == command && rxCmd[3] == 0x6BU)
      {
        return rxCmd[2] == 0x02U;
      }
    }
    HAL_Delay(1);
  }
  return false;
}

#if !MOTOR_UNIFORM_SPEED
/* 查询 X42 到位标志：回复格式为 地址 + 0x3A + 状态字 + 0x6B。
   状态字 bit1 表示位置到达；通信超时、未使能或堵转时不开始下一轮。 */
static bool Motor_WaitForArrival(void)
{
  uint32_t start = HAL_GetTick();
  while ((uint32_t)(HAL_GetTick() - start) < MOTOR_ARRIVAL_TIMEOUT_MS)
  {
    uint32_t queryStart;
    rxFrameFlag = false;
    Emm_V5_Read_Sys_Params(MOTOR_ADDRESS, S_FLAG);
    queryStart = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - queryStart) < MOTOR_REPLY_TIMEOUT_MS)
    {
      if (rxFrameFlag)
      {
        rxFrameFlag = false;
        if (rxCount == 4U && rxCmd[0] == MOTOR_ADDRESS &&
            rxCmd[1] == 0x3AU && rxCmd[3] == 0x6BU)
        {
          /* bit0 为使能；bit2/bit3 为堵转及堵转保护状态。 */
          if ((rxCmd[2] & 0x01U) == 0U || (rxCmd[2] & 0x0CU) != 0U)
          {
            return false;
          }
          if ((rxCmd[2] & 0x02U) != 0U)
          {
            return true;
          }
          break;
        }
      }
      HAL_Delay(1);
    }
    HAL_Delay(20); /* 给串口和驱动留出处理时间，再查询一次。 */
  }
  return false;
}

#endif /* !MOTOR_UNIFORM_SPEED */
#endif /* MOTOR_USE_FEEDBACK */

/* 单次循环：默认匀速转约指定角度 -> 明确停止 -> 等待完整 3 秒。
   正常停止不关闭使能；等待期间不再发送位置或速度命令。 */
static void Motor_RunCycle(void)
{
  rxFrameFlag = false;
  #if MOTOR_UNIFORM_SPEED
  /* 只发送一次匀速命令，随后连续运行，不分段反复启停。 */
  Emm_V5_Vel_Control(MOTOR_ADDRESS, MOTOR_DIRECTION, MOTOR_SPEED_RPM, 0, false);
  #else
  Emm_V5_Pos_Control(MOTOR_ADDRESS, MOTOR_DIRECTION, MOTOR_SPEED_RPM,
                     MOTOR_ACCELERATION, MOTOR_MOVE_PULSES, 0, false);
  #endif
  #if MOTOR_USE_FEEDBACK
  if (!Motor_WaitForCommand(MOTOR_UNIFORM_SPEED ? 0xF6U : 0xFDU))
  {
    Emm_V5_Stop_Now(MOTOR_ADDRESS, false);
    HAL_Delay(20);
    Error_Handler();
  }
  #endif

  #if MOTOR_UNIFORM_SPEED
  HAL_Delay(MOTOR_UNIFORM_RUN_TIME_MS); /* 默认固定速度转约 333ms，约 120°。 */
  #else
  HAL_Delay(MOTOR_MOVE_TIME_MS + (MOTOR_ACCELERATION ? MOTOR_RAMP_MARGIN_MS : 0U));
  #if MOTOR_USE_FEEDBACK
  if (!Motor_WaitForArrival())
  {
    Emm_V5_Stop_Now(MOTOR_ADDRESS, false);
    HAL_Delay(20);
    Error_Handler();
  }
  #else
  HAL_Delay(MOTOR_SETTLE_MS);
  #endif
  #endif

  /* 明确停止本次转动；保持使能，再完整停顿 3 秒。 */
  Emm_V5_Stop_Now(MOTOR_ADDRESS, false);
  HAL_Delay(20);
  HAL_Delay(MOTOR_INTERVAL_MS);
}

  /* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */
  

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  /* 保留串口接收；只有 MOTOR_USE_FEEDBACK=1 时才依赖驱动回复。 */
  __HAL_UART_CLEAR_IDLEFLAG(&huart1);
  __HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);
  HAL_UART_Receive_DMA(&huart1, (uint8_t *)rxCmd, CMD_LEN);

  /* 防止角度无效或转换后脉冲超出 uint32_t 范围。 */
  if (!(MOTOR_ROTATION_ANGLE_DEG > 0.0f) ||
      !(MOTOR_MOVE_PULSES_VALUE >= 1.0f && MOTOR_MOVE_PULSES_VALUE < 4294967296.0f))
  {
    Error_Handler();
  }

  HAL_Delay(500); /* 等待 X42 上电初始化。 */
  #if !MOTOR_UNIFORM_SPEED
  rxFrameFlag = false;
  Emm_V5_Modify_MicroStep(MOTOR_ADDRESS, false, MOTOR_MICROSTEP);
  #if MOTOR_USE_FEEDBACK
  if (!Motor_WaitForCommand(0x84U))
  {
    Error_Handler(); /* 回读模式下，设置失败时不开始运动。 */
  }
  #endif
  HAL_Delay(20);  /* 位置模式设置细分；匀速模式不依赖脉冲角度换算。 */
  #endif
  rxFrameFlag = false;
  Emm_V5_En_Control(MOTOR_ADDRESS, true, false);
  #if MOTOR_USE_FEEDBACK
  if (!Motor_WaitForCommand(0xF3U))
  {
    Error_Handler(); /* 回读模式下，设置失败时不开始运动。 */
  }
  #endif
  HAL_Delay(20);  /* 等待使能命令发完。 */
  Emm_V5_Stop_Now(MOTOR_ADDRESS, false);
  HAL_Delay(20);  /* 清除此前连续转动状态，确保第一次等待期间静止。 */
  HAL_Delay(MOTOR_INTERVAL_MS); /* 上电后也先停顿 3 秒，再执行第一次转动。 */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Motor_RunCycle(); /* 转 120° -> 停止并保持 -> 停顿 3 秒 -> 下一轮。 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage 
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  /** Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB busses clocks 
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
	while(1);

  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{ 
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
