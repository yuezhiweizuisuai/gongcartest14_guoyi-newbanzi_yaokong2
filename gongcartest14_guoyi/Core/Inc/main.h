/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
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
#define L_CENTER_Pin GPIO_PIN_6
#define L_CENTER_GPIO_Port GPIOE
#define L_LEFT_Pin GPIO_PIN_13
#define L_LEFT_GPIO_Port GPIOC
#define L_DOWN_Pin GPIO_PIN_14
#define L_DOWN_GPIO_Port GPIOC
#define L_RIGHT_Pin GPIO_PIN_15
#define L_RIGHT_GPIO_Port GPIOC
#define L_UP_Pin GPIO_PIN_1
#define L_UP_GPIO_Port GPIOC
#define R_CENTER_Pin GPIO_PIN_2
#define R_CENTER_GPIO_Port GPIOC
#define R_LEFT_Pin GPIO_PIN_3
#define R_LEFT_GPIO_Port GPIOC
#define R_RIGHT_Pin GPIO_PIN_4
#define R_RIGHT_GPIO_Port GPIOC
#define R_DOWN_Pin GPIO_PIN_5
#define R_DOWN_GPIO_Port GPIOC
#define R_UP_Pin GPIO_PIN_2
#define R_UP_GPIO_Port GPIOB
#define MOTOR_L_IN1_Pin GPIO_PIN_10
#define MOTOR_L_IN1_GPIO_Port GPIOD
#define MOTOR_L_IN2_Pin GPIO_PIN_11
#define MOTOR_L_IN2_GPIO_Port GPIOD
#define MOTOR_R_IN1_Pin GPIO_PIN_8
#define MOTOR_R_IN1_GPIO_Port GPIOC
#define MOTOR_R_IN2_Pin GPIO_PIN_9
#define MOTOR_R_IN2_GPIO_Port GPIOC
#define OLED_CS_Pin GPIO_PIN_12
#define OLED_CS_GPIO_Port GPIOC
#define OLED_RS_Pin GPIO_PIN_2
#define OLED_RS_GPIO_Port GPIOD
#define OLED_RST_Pin GPIO_PIN_4
#define OLED_RST_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
#define direction_left 0
#define direction_right 1
#define safe_up 0
#define safe_down 1
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
