#include "motor.h"

#include "main.h"
#include "tim.h"

/* TIM1 的 ARR = 2399，比较值 2400 是 100% 占空比 */
#define MOTOR_PWM_FULL      2400U
#define MOTOR_OUT_MAX       1000

/* 左右轮装反时改成 1，不用改线 */
#define MOTOR_SWAP_LR       0

/* 右轮正方向和左轮相反，取反后两轮同号才是一起前进或后退 */
#define MOTOR_INVERT_RIGHT  1

static void Motor_Apply(int16_t speed,
                        uint32_t channel,
                        GPIO_TypeDef *in1_port, uint16_t in1_pin,
                        GPIO_TypeDef *in2_port, uint16_t in2_pin)
{
  int32_t mag = (speed < 0) ? -(int32_t)speed : (int32_t)speed;
  uint32_t pulse;

  if (mag > MOTOR_OUT_MAX)
  {
    mag = MOTOR_OUT_MAX;
  }
  pulse = (uint32_t)mag * MOTOR_PWM_FULL / (uint32_t)MOTOR_OUT_MAX;

  if (mag == 0)
  {
    HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim1, channel, 0U);
    return;
  }

  if (speed > 0)
  {
    HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_RESET);
  }
  else
  {
    HAL_GPIO_WritePin(in1_port, in1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(in2_port, in2_pin, GPIO_PIN_SET);
  }

  __HAL_TIM_SET_COMPARE(&htim1, channel, pulse);
}

void Motor_Init(void)
{
  Motor_Stop();
  (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
}

void Motor_Set(int16_t left, int16_t right)
{
#if MOTOR_SWAP_LR
  int16_t tmp = left;
  left = right;
  right = tmp;
#endif

#if MOTOR_INVERT_RIGHT
  right = (int16_t)(-right);
#endif

  Motor_Apply(left, TIM_CHANNEL_1, GPIOA, GPIO_PIN_4, GPIOA, GPIO_PIN_6);
  Motor_Apply(right, TIM_CHANNEL_2, GPIOA, GPIO_PIN_7, GPIOB, GPIO_PIN_3);
}

void Motor_Stop(void)
{
  Motor_Set(0, 0);
}

void Motor_Brake(void)
{
  /* IN1 = IN2 = 1 且 PWM 为高时，TB6612 短路刹车 */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, MOTOR_PWM_FULL);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, MOTOR_PWM_FULL);
}
