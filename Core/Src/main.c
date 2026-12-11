/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Transport-Car 应用入口与受控配置选择。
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

#include "main.h"
#if APP_PROFILE_CM_ROUTE_TEST
#include "chassis_app.h"
#else
#include "bench.h"
#endif
static void SystemClock_Config(void);
static void MX_GPIO_Init(void);
/** Read-only image marker used by the existing diagnostic tool. */
volatile uint32_t app_runtime_profile_marker = 0U;
#define APP_CM_ROUTE_TEST_MARKER 0x434D5231U
/** @brief Initialize the board and advance exactly one selected application. */
int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
#if APP_PROFILE_CM_ROUTE_TEST
    if (ChassisApp_Init() == 0U) Error_Handler();
    app_runtime_profile_marker = APP_CM_ROUTE_TEST_MARKER;
#else
    if (Bench_Init() == 0U) Error_Handler();
#endif
    while (1)
    {
#if APP_PROFILE_CM_ROUTE_TEST
        ChassisApp_Service();
#else
        Bench_Service();
#endif
        HAL_Delay(1U);
    }
}
/**
 * @brief 配置 HSI 直驱的系统时钟，提供脉冲模块可查询的 APB1 时钟来源。
 *
 * 电机模块自行根据实际 APB1 时钟计算预分频；本函数不包含任何电机引脚、
 * 定时器或运动策略。时钟配置失败时立即进入 Error_Handler，不能启动电机。
 * @return 无。
  */
static void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
 * @brief 初始化与应用无关的安全 GPIO 默认状态。
 *
 * PD14受外部电路控制，启动时保持低电平；脉冲测试的STEP/DIR/EN由专用驱动
 * 模块初始化，避免把板级细节耦合进组合入口。
 */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);

  gpio.Pin = GPIO_PIN_14;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &gpio);
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief 关闭中断并永久停机，防止初始化失败后继续进入任何测试流程。
  * @return 无；该函数不返回。
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief 预留 HAL 参数断言的诊断入口；默认不改变执行器状态或输出串口信息。
  * @param file 触发断言的源码文件名。
  * @param line 触发断言的源码行号。
  * @retval 无。
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
