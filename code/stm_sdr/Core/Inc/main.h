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
#include "stm32g4xx_hal.h"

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
#define RIGHT_BTN_Pin GPIO_PIN_13
#define RIGHT_BTN_GPIO_Port GPIOC
#define I_OUT_Pin GPIO_PIN_3
#define I_OUT_GPIO_Port GPIOA
#define Q_OUT_Pin GPIO_PIN_4
#define Q_OUT_GPIO_Port GPIOA
#define AUDIO_SIG_Pin GPIO_PIN_5
#define AUDIO_SIG_GPIO_Port GPIOA
#define SELECT_BPF_0_Pin GPIO_PIN_0
#define SELECT_BPF_0_GPIO_Port GPIOB
#define SELECT_BPF_1_Pin GPIO_PIN_1
#define SELECT_BPF_1_GPIO_Port GPIOB
#define TFT_RST_Pin GPIO_PIN_10
#define TFT_RST_GPIO_Port GPIOB
#define TFT_DC_Pin GPIO_PIN_11
#define TFT_DC_GPIO_Port GPIOB
#define TFT_CS_Pin GPIO_PIN_12
#define TFT_CS_GPIO_Port GPIOB
#define SCK_Pin GPIO_PIN_13
#define SCK_GPIO_Port GPIOB
#define MOSI_Pin GPIO_PIN_15
#define MOSI_GPIO_Port GPIOB
#define EC11_A_Pin GPIO_PIN_6
#define EC11_A_GPIO_Port GPIOC
#define EC11_B_Pin GPIO_PIN_7
#define EC11_B_GPIO_Port GPIOC
#define EC11_SW_Pin GPIO_PIN_8
#define EC11_SW_GPIO_Port GPIOC
#define TFT_LITE_Pin GPIO_PIN_8
#define TFT_LITE_GPIO_Port GPIOA
#define LEFT_BTN_Pin GPIO_PIN_12
#define LEFT_BTN_GPIO_Port GPIOC
#define LED_RED_Pin GPIO_PIN_5
#define LED_RED_GPIO_Port GPIOB
#define LED_BLUE_Pin GPIO_PIN_9
#define LED_BLUE_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
