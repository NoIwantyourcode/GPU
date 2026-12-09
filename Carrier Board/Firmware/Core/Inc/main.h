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
typedef uint8_t (*GPU_UsbTransmitFn)(uint8_t *buffer, uint16_t length);
typedef uint8_t (*GPU_UsbArmRxFn)(void);

void GPU_CDC_BindTransport(GPU_UsbTransmitFn transmit, GPU_UsbArmRxFn arm_rx);
int8_t GPU_USB_OnRx(const uint8_t *buffer, uint32_t length);
void GPU_USB_OnTxComplete(void);
void Select_M2_Chip(uint8_t slot_index, uint8_t chip_index);

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */
#define GPU_ADDR0_Pin         GPIO_PIN_0
#define GPU_ADDR0_GPIO_Port   GPIOC
#define GPU_ADDR1_Pin         GPIO_PIN_1
#define GPU_ADDR1_GPIO_Port   GPIOC
#define GPU_ADDR2_Pin         GPIO_PIN_2
#define GPU_ADDR2_GPIO_Port   GPIOC

#define GPU_DEC_ALL_Pins      (GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | \
                               GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | \
                               GPIO_PIN_11 | GPIO_PIN_12)
#define GPU_DEC_GPIO_Port     GPIOC

#define GPU_LED_Pin           GPIO_PIN_2
#define GPU_LED_GPIO_Port     GPIOD
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
