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

/* USER CODE BEGIN Private defines */
/* MCUA schematic. M1 is left and M2 is right. */
#define LPWM_Pin GPIO_PIN_15
#define LPWM_GPIO_Port GPIOA
#define RPWM_Pin GPIO_PIN_3
#define RPWM_GPIO_Port GPIOB
#define LIN1_Pin GPIO_PIN_11
#define LIN2_Pin GPIO_PIN_10
#define LEFT_DIR_GPIO_Port GPIOA
#define RIN1_Pin GPIO_PIN_4
#define RIN2_Pin GPIO_PIN_5
#define RIGHT_DIR_GPIO_Port GPIOB

/* Left encoder on PB6/PB7 (TIM4), right encoder on PA8/PA9 (TIM1). */
#define LEA_Pin GPIO_PIN_6
#define LEB_Pin GPIO_PIN_7
#define LEFT_ENCODER_GPIO_Port GPIOB
#define REA_Pin GPIO_PIN_8
#define REB_Pin GPIO_PIN_9
#define RIGHT_ENCODER_GPIO_Port GPIOA

/* SS1..SS7 are PA1..PA7, sampled in order on ADC1_IN1..IN7. */
#define SS1_Pin GPIO_PIN_1
#define SS2_Pin GPIO_PIN_2
#define SS3_Pin GPIO_PIN_3
#define SS4_Pin GPIO_PIN_4
#define SS5_Pin GPIO_PIN_5
#define SS6_Pin GPIO_PIN_6
#define SS7_Pin GPIO_PIN_7
#define LINE_SENSOR_GPIO_Port GPIOA
#define LINE_SENSOR_FIRST_CHANNEL 1U

/* HX711 connections labeled DT and SCK on the schematic. */
#define HX711_DOUT_PIN GPIO_PIN_1
#define HX711_SCK_PIN GPIO_PIN_0
#define HX711_GPIO_Port GPIOB

/* 16 MHz HSI, APB1 divider 1: 16 MHz / (3199 + 1) = 5 kHz. */
#define MOTOR_PWM_PERIOD 3199U

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

