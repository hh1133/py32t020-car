/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    uart.c
  * @brief   This file provides code for the configuration
  *          of all used UART.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 Puya Semiconductor Co.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by Puya under BSD 3-Clause license,
  * the License ; You may not use this file except in compliance with the
  * License.You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2016 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "uart.h"
/* USER CODE BEGIN Includes */
#include "voice.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN Define */

/* USER CODE END Define */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN Macro */

/* USER CODE END Macro */

/* Public variables ---------------------------------------------------------*/
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
/* USER CODE BEGIN PV */
/* USER CODE END PV */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Private */

/* USER CODE END Private */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* External variables --------------------------------------------------------*/
/* USER CODE BEGIN EV */

/* USER CODE END EV */

/***************************************
 * @brief UART2 Init
 **************************************/
void Studio_UART2_Init(void)
{
  /* USER CODE BEGIN Studio_UART2_Init 0 */

  /* USER CODE END Studio_UART2_Init 0 */

  huart2.Instance = UART2;
  /* ASR-PRO 语音模块固定 9600 8N1。 */
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.MsbFirst = UART_MSB_FIRST_DISABLE;

  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN Studio_UART2_Init 1 */

  /* USER CODE END Studio_UART2_Init 1 */
}

/***************************************
 * @brief UART3 Init
 **************************************/
void Studio_UART3_Init(void)
{
  /* USER CODE BEGIN Studio_UART3_Init 0 */

  /* USER CODE END Studio_UART3_Init 0 */

  huart3.Instance = UART3;
  huart3.Init.BaudRate = 9600;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.MsbFirst = UART_MSB_FIRST_DISABLE;

  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN Studio_UART3_Init 1 */

  /* USER CODE END Studio_UART3_Init 1 */
}

void HAL_UART_MspInit(UART_HandleTypeDef* huart)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  if (huart->Instance == UART2)
  {
  /* USER CODE BEGIN UART2_MspInit 0 */

  /* USER CODE END UART2_MspInit 0 */

    __HAL_RCC_UART2_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**UART2 GPIO Configuration
    *PA0     ------> UART2_TX
    *PA1     ------> UART2_RX
    */

    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF3_UART2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(UART2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(UART2_IRQn);
  /* USER CODE BEGIN UART2_MspInit 1 */

  /* USER CODE END UART2_MspInit 1 */
  }
  if (huart->Instance == UART3)
  {
  /* USER CODE BEGIN UART3_MspInit 0 */

  /* USER CODE END UART3_MspInit 0 */

    __HAL_RCC_UART3_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**UART3 GPIO Configuration
    *PA14     ------> UART3_TX
    *PA15     ------> UART3_RX
    */

    GPIO_InitStruct.Pin = GPIO_PIN_14|GPIO_PIN_15;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF1_UART3;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(UART3_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(UART3_IRQn);
  /* USER CODE BEGIN UART3_MspInit 1 */

  /* USER CODE END UART3_MspInit 1 */
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* huart)
{
  if (huart->Instance == UART2)
  {
  /* USER CODE BEGIN UART2_MspDeInit 0 */

  /* USER CODE END UART2_MspDeInit 0 */

    __HAL_RCC_UART2_CLK_DISABLE();

    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_0|GPIO_PIN_1);
    /* UART2 interrupt Deinit */
    HAL_NVIC_DisableIRQ(UART2_IRQn);
  /* USER CODE BEGIN UART2_MspDeInit 1 */

  /* USER CODE END UART2_MspDeInit 1 */
  }
  if (huart->Instance == UART3)
  {
  /* USER CODE BEGIN UART3_MspDeInit 0 */

  /* USER CODE END UART3_MspDeInit 0 */

    __HAL_RCC_UART3_CLK_DISABLE();

    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_14|GPIO_PIN_15);
    /* UART3 interrupt Deinit */
    HAL_NVIC_DisableIRQ(UART3_IRQn);
  /* USER CODE BEGIN UART3_MspDeInit 1 */

  /* USER CODE END UART3_MspDeInit 1 */
  }
}

/* USER CODE BEGIN ExternalFunctions */

/* USER CODE END ExternalFunctions */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* USER CODE BEGIN 1 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == UART2)
  {
    Voice_RxIsr();
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == UART2)
  {
    Voice_ErrIsr();
  }
}
/* USER CODE END 1 */
