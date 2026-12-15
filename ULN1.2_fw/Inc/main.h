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

#include "motorcontrol.h"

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

void HAL_HRTIM_MspPostInit(HRTIM_HandleTypeDef *hhrtim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define MCU_STB_Pin GPIO_PIN_13
#define MCU_STB_GPIO_Port GPIOC
#define TP4_PC15_Pin GPIO_PIN_15
#define TP4_PC15_GPIO_Port GPIOC
#define TP3_PF1_Pin GPIO_PIN_1
#define TP3_PF1_GPIO_Port GPIOF
#define ADC_U_IA_Pin GPIO_PIN_0
#define ADC_U_IA_GPIO_Port GPIOA
#define ADC_V_IA_Pin GPIO_PIN_1
#define ADC_V_IA_GPIO_Port GPIOA
#define ADC_U_TEMP_Pin GPIO_PIN_2
#define ADC_U_TEMP_GPIO_Port GPIOA
#define ADC_V_TEMP_Pin GPIO_PIN_3
#define ADC_V_TEMP_GPIO_Port GPIOA
#define ADC_W_TEMP_Pin GPIO_PIN_4
#define ADC_W_TEMP_GPIO_Port GPIOA
#define ADC_BUS_IA_Pin GPIO_PIN_0
#define ADC_BUS_IA_GPIO_Port GPIOB
#define ADC_BUS_V_Pin GPIO_PIN_1
#define ADC_BUS_V_GPIO_Port GPIOB
#define ADC_MOTOR_TEMP_Pin GPIO_PIN_2
#define ADC_MOTOR_TEMP_GPIO_Port GPIOB
#define M1_EN_DRIVER_Pin GPIO_PIN_4
#define M1_EN_DRIVER_GPIO_Port GPIOB
#define UART_TX_Pin GPIO_PIN_6
#define UART_TX_GPIO_Port GPIOB
#define UART_RX_Pin GPIO_PIN_7
#define UART_RX_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
