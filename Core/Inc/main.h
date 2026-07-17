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
extern CRC_HandleTypeDef hcrc;
extern I2C_HandleTypeDef hi2c1;
extern IWDG_HandleTypeDef hiwdg;
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern TIM_HandleTypeDef htim6;
/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define DI_WATER_LOW_N_Pin GPIO_PIN_13
#define DI_WATER_LOW_N_GPIO_Port GPIOC
#define DI_AIR_OK_N_Pin GPIO_PIN_14
#define DI_AIR_OK_N_GPIO_Port GPIOC
#define DI_GUARD_CLOSED_N_Pin GPIO_PIN_15
#define DI_GUARD_CLOSED_N_GPIO_Port GPIOC
#define DI_PLATE_PRESENT_N_Pin GPIO_PIN_0
#define DI_PLATE_PRESENT_N_GPIO_Port GPIOA
#define DI_ARM_HOME_N_Pin GPIO_PIN_1
#define DI_ARM_HOME_N_GPIO_Port GPIOA
#define DI_ARM_WASH_N_Pin GPIO_PIN_2
#define DI_ARM_WASH_N_GPIO_Port GPIOA
#define DI_SPINDLE_STOP_N_Pin GPIO_PIN_3
#define DI_SPINDLE_STOP_N_GPIO_Port GPIOA
#define SAFETY_OK_Pin GPIO_PIN_4
#define SAFETY_OK_GPIO_Port GPIOA
#define OUT_OE_N_Pin GPIO_PIN_5
#define OUT_OE_N_GPIO_Port GPIOA
#define ACT_ENABLE_Pin GPIO_PIN_6
#define ACT_ENABLE_GPIO_Port GPIOA
#define SR_LATCH_Pin GPIO_PIN_7
#define SR_LATCH_GPIO_Port GPIOA
#define ENC_PRESS_A_Pin GPIO_PIN_0
#define ENC_PRESS_A_GPIO_Port GPIOB
#define ENC_PRESS_B_Pin GPIO_PIN_1
#define ENC_PRESS_B_GPIO_Port GPIOB
#define I2C1_SCL_Pin GPIO_PIN_6
#define I2C1_SCL_GPIO_Port GPIOB
#define PUMP_RELAY_Pin GPIO_PIN_2
#define PUMP_RELAY_GPIO_Port GPIOB
#define SR_CLK_Pin GPIO_PIN_10
#define SR_CLK_GPIO_Port GPIOB
#define ADS_DOUT_FL_Pin GPIO_PIN_12
#define ADS_DOUT_FL_GPIO_Port GPIOB
#define ADS_DOUT_RL_Pin GPIO_PIN_11
#define ADS_DOUT_RL_GPIO_Port GPIOB
#define ADS_SCK_Pin GPIO_PIN_13
#define ADS_SCK_GPIO_Port GPIOB
#define ADS_DOUT_FR_Pin GPIO_PIN_14
#define ADS_DOUT_FR_GPIO_Port GPIOB
#define ADS_DOUT_RR_Pin GPIO_PIN_15
#define ADS_DOUT_RR_GPIO_Port GPIOB
#define RS485_DE_Pin GPIO_PIN_8
#define RS485_DE_GPIO_Port GPIOA
#define DI_KEY_PRESS_N_Pin GPIO_PIN_11
#define DI_KEY_PRESS_N_GPIO_Port GPIOA
#define DI_KEY_WASH_N_Pin GPIO_PIN_12
#define DI_KEY_WASH_N_GPIO_Port GPIOA
#define SR_DATA_Pin GPIO_PIN_15
#define SR_DATA_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
