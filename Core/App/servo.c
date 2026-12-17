#include "servo.h"

#include "main.h"
#include "tim.h"

static uint8_t s_started;

static uint16_t servo_angle_to_pulse(uint8_t deg)
{
  uint32_t span = (uint32_t)SERVO_MAX_US - (uint32_t)SERVO_MIN_US;
  return (uint16_t)(SERVO_MIN_US +
                    (((uint32_t)deg * span + 90U) / 180U));
}

void Servo_Init(void)
{
  __HAL_TIM_SET_COMPARE(&htim14, TIM_CHANNEL_1,
                        servo_angle_to_pulse(SERVO_CENTER_DEG));
  s_started = 0U;

  /*
   * 上电不启动 PWM：语音模块和舵机共用 +5V，模式初始化时立即让 SG90
   * 上电保持会额外吃掉数百 mA，可能把语音模块拉到掉电/功放关断。
   * 只有第一次真正要转舵机时才在 Servo_SetAngle() 里启动定时器。
   */
}

void Servo_SetAngle(uint8_t deg)
{
  uint8_t output_deg;

  if (deg > 180U)
  {
    deg = 180U;
  }

  output_deg = deg;
#if (SERVO_REVERSE != 0U)
  output_deg = (uint8_t)(180U - output_deg);
#endif

  __HAL_TIM_SET_COMPARE(&htim14, TIM_CHANNEL_1,
                        servo_angle_to_pulse(output_deg));

  if (s_started == 0U)
  {
    (void)HAL_TIM_PWM_Start(&htim14, TIM_CHANNEL_1);
    s_started = 1U;
  }
}

void Servo_Center(void)
{
  Servo_SetAngle(SERVO_CENTER_DEG);
}
