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

/**
 * @brief 当前PBRoBot构建的应用配置。
 *
 * 所有运行档中必须且只能选一个。默认X+20cm路线试跑，单段调试档可另选。
 * 被动视觉报告档只初始化K230链路与UART4
 * 报告，绝不初始化任何底盘或电机；厘米路线测试用数据表描述单段或多段命令，
 * 不按物理方向派生profile；已实物通过的四路脉冲档、IMU短回归档和恒速
 * HOLD档保留为回归配置。
 */
#define APP_PROFILE_STEP_TEST             0U
#define APP_PROFILE_IMU_SHORT_REGRESSION  0U
#define APP_PROFILE_CONSTANT_HEADING_HOLD 0U
#define APP_PROFILE_CHASSIS_SINGLE_SEGMENT 0U
#define APP_PROFILE_CM_ROUTE_TEST         1U
#define APP_PROFILE_VISION_DISTANCE_ALIGN 0U
#define APP_PROFILE_PASSIVE_VISION_REPORT 0U
#define APP_PROFILE_ARM_TUNE              0U
#define APP_PROFILE_ARM_GRASP_CAPTURE     0U

#if (APP_PROFILE_STEP_TEST + APP_PROFILE_IMU_SHORT_REGRESSION + \
     APP_PROFILE_CONSTANT_HEADING_HOLD + APP_PROFILE_CHASSIS_SINGLE_SEGMENT + \
     APP_PROFILE_CM_ROUTE_TEST + \
     APP_PROFILE_VISION_DISTANCE_ALIGN + \
     APP_PROFILE_PASSIVE_VISION_REPORT + \
     APP_PROFILE_ARM_TUNE + \
     APP_PROFILE_ARM_GRASP_CAPTURE) != 1U
#error "Exactly one PBRoBot application profile must be selected"
#endif

/* 底盘执行仅使用当前 STEP/DIR/EN；运行档互斥检查独立保留。 */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
/**
  * @brief 关闭中断并永久停机；仅用于不可恢复的初始化或时钟配置失败。
  * @return 无；该函数不返回。
  */
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
