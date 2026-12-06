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
#include "stm32h7xx_hal.h"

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
#define power_5v_en_Pin GPIO_PIN_15
#define power_5v_en_GPIO_Port GPIOC
#define imu_accl_cs_Pin GPIO_PIN_0
#define imu_accl_cs_GPIO_Port GPIOC
#define imu_gyro_cs_Pin GPIO_PIN_3
#define imu_gyro_cs_GPIO_Port GPIOC
#define steer3_Pin GPIO_PIN_0
#define steer3_GPIO_Port GPIOA
#define steer2_Pin GPIO_PIN_2
#define steer2_GPIO_Port GPIOA
#define steer1_Pin GPIO_PIN_9
#define steer1_GPIO_Port GPIOE
#define imu_accl_int_Pin GPIO_PIN_10
#define imu_accl_int_GPIO_Port GPIOE
#define imu_accl_int_EXTI_IRQn EXTI15_10_IRQn
#define imu_gyro_int_Pin GPIO_PIN_12
#define imu_gyro_int_GPIO_Port GPIOE
#define imu_gyro_int_EXTI_IRQn EXTI15_10_IRQn
#define steer0_Pin GPIO_PIN_13
#define steer0_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
