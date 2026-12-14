/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    main.c
  * @brief   This file provides code for the configuration
  *          of all used MAIN.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 Puya Semiconductor Co.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by Mcu Studio under BSD 3-Clause license,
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
#include "main.h"
#include "rcc.h"
#include "gpio.h"
#include "tim.h"
#include "uart.h"
#include "adc.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include "line.h"
#include "voice.h"
#include "mode.h"
#include "ultrasonic.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */
static uint16_t Debug_PutText(char *buf, uint16_t pos, const char *text);
static uint16_t Debug_PutU16(char *buf, uint16_t pos, uint16_t value);
static void Debug_SendStatus(void);
/* USER CODE END PFP */

/* External functions --------------------------------------------------------*/
/* USER CODE BEGIN ExternalFunctions */

/* USER CODE END ExternalFunctions */

/* USER CODE BEGIN 0 */
/* 架空后再上电。顺序：前进、停、后退、停、左转、停、右转、停。
 * 方向已经确认，默认关掉。要再测时改成 1。 */
#define MOTOR_SELFTEST  0

#if MOTOR_SELFTEST
static void Motor_SelfTest(void)
{
  const int16_t speed = 500;

  HAL_Delay(1500U);

  Motor_Set(speed, speed);
  HAL_Delay(1000U);
  Motor_Stop();
  HAL_Delay(400U);

  Motor_Set((int16_t)(-speed), (int16_t)(-speed));
  HAL_Delay(1000U);
  Motor_Stop();
  HAL_Delay(400U);

  Motor_Set((int16_t)(-speed / 2), (int16_t)(speed / 2));
  HAL_Delay(1000U);
  Motor_Stop();
  HAL_Delay(400U);

  Motor_Set((int16_t)(speed / 2), (int16_t)(-speed / 2));
  HAL_Delay(1000U);
  Motor_Stop();
}
#endif
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  Studio_RCC_Init();
  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  Studio_GPIO_Init();
  Studio_TIM1_Init();
  Studio_TIM14_Init();
  Studio_UART2_Init();
  Studio_UART3_Init();
  Studio_ADC1_Init();
  /* USER CODE BEGIN 2 */
  Motor_Init();
  Line_Init();
  Voice_Init();
  Mode_Init();
#if MOTOR_SELFTEST
  Motor_SelfTest();
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while(1)
  {
    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
    Voice_Id_t id;
    uint32_t now = HAL_GetTick();
    static uint32_t tick_ctrl = 0U;
    static uint32_t tick_debug = 0U;

    /* 超声波测量靠主循环高频轮询 ECHO，不能只放在 10ms 任务里。 */
    Ultrasonic_Update();
    HAL_GPIO_WritePin(
      GPIOF, GPIO_PIN_5,
      ((Mode_IsAvoidEnabled() != 0U) &&
       (Ultrasonic_IsValid() != 0U) &&
       (Ultrasonic_GetDistanceMm() <= MODE_AVOID_TRIGGER_MM))
        ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* 语音命令随时收，不等到控制节拍。 */
    while (Voice_Pop(&id) != 0U)
    {
      Mode_HandleVoice(id);
    }

    /* 10ms：模式调度、循迹采样、刹车超时释放。 */
    if ((now - tick_ctrl) >= 10U)
    {
      tick_ctrl = now;
      Mode_Update();
      Line_Update();
      Motor_Update();
    }

    /* UART3 接蓝牙/串口，非阻塞打印距离，方便先校准测距和舵机。 */
    if ((now - tick_debug) >= 250U)
    {
      tick_debug = now;
      Debug_SendStatus();
    }
  }
  /* USER CODE END 3 */
}

/* USER CODE BEGIN 4 */
static uint16_t Debug_PutText(char *buf, uint16_t pos, const char *text)
{
  while (*text != '\0')
  {
    buf[pos++] = *text++;
  }
  return pos;
}

static uint16_t Debug_PutU16(char *buf, uint16_t pos, uint16_t value)
{
  char tmp[5];
  uint8_t n = 0U;

  if (value == 0U)
  {
    buf[pos++] = '0';
    return pos;
  }

  while ((value > 0U) && (n < 5U))
  {
    tmp[n++] = (char)('0' + (value % 10U));
    value = (uint16_t)(value / 10U);
  }
  while (n > 0U)
  {
    buf[pos++] = tmp[--n];
  }
  return pos;
}

static void Debug_SendStatus(void)
{
  static char s_buf[64];
  uint16_t n = 0U;

  if (huart3.gState != HAL_UART_STATE_READY)
  {
    return;
  }

  n = Debug_PutText(s_buf, n, "us f=");
  n = Debug_PutU16(s_buf, n, Ultrasonic_GetDistanceMm());
  n = Debug_PutText(s_buf, n, " n=");
  n = Debug_PutU16(s_buf, n, (uint16_t)Ultrasonic_GetSampleCount());
  n = Debug_PutText(s_buf, n, " l=");
  n = Debug_PutU16(s_buf, n, Mode_GetAvoidLeftMm());
  n = Debug_PutText(s_buf, n, " r=");
  n = Debug_PutU16(s_buf, n, Mode_GetAvoidRightMm());
  n = Debug_PutText(s_buf, n, " m=");
  n = Debug_PutU16(s_buf, n, (uint16_t)Mode_Get());
  n = Debug_PutText(s_buf, n, " a=");
  n = Debug_PutU16(s_buf, n, (uint16_t)Mode_GetAvoidState());
  n = Debug_PutText(s_buf, n, " e=");
  n = Debug_PutU16(s_buf, n, (uint16_t)Mode_IsAvoidEnabled());
  n = Debug_PutText(s_buf, n, " v=");
  n = Debug_PutU16(s_buf, n, (uint16_t)Servo_GetAngle());
  n = Debug_PutText(s_buf, n, " ok=");
  n = Debug_PutU16(s_buf, n, (uint16_t)Ultrasonic_IsValid());
  s_buf[n++] = '\r';
  s_buf[n++] = '\n';

  (void)HAL_UART_Transmit_IT(&huart3, (uint8_t *)s_buf, n);
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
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

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
