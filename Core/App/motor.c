#include "motor.h"

#include "main.h"
#include "tim.h"

typedef struct
{
  GPIO_TypeDef *in1_port;
  uint16_t in1_pin;
  GPIO_TypeDef *in2_port;
  uint16_t in2_pin;
  uint32_t channel;
  uint8_t invert;
} motor_hw_t;

/* index 0 = 左轮，index 1 = 右轮 */
static const motor_hw_t s_hw[2] =
{
  { GPIOA, GPIO_PIN_4, GPIOA, GPIO_PIN_6, TIM_CHANNEL_1, 0 },
  { GPIOA, GPIO_PIN_7, GPIOB, GPIO_PIN_3, TIM_CHANNEL_2, MOTOR_RIGHT_INVERT }
};

#define DIR_COAST  ((int8_t)0)
#define DIR_FWD    ((int8_t)1)
#define DIR_REV    ((int8_t)-1)
#define DIR_BRAKE  ((int8_t)2)

static int8_t s_dir_l;
static int8_t s_dir_r;
static uint8_t s_brake;
static uint32_t s_brake_tick;

static int16_t clamp_speed(int32_t value)
{
  if (value > MOTOR_SPEED_MAX)
  {
    return (int16_t)MOTOR_SPEED_MAX;
  }
  if (value < -MOTOR_SPEED_MAX)
  {
    return (int16_t)-MOTOR_SPEED_MAX;
  }
  return (int16_t)value;
}

static uint16_t duty_from_speed(int16_t speed)
{
  int32_t mag = (speed < 0) ? -(int32_t)speed : (int32_t)speed;
  int32_t ccr = (mag * (int32_t)MOTOR_PWM_FULL) / (int32_t)MOTOR_SPEED_MAX;

  if (ccr > (int32_t)MOTOR_PWM_FULL)
  {
    ccr = (int32_t)MOTOR_PWM_FULL;
  }
  if (ccr < 0)
  {
    ccr = 0;
  }
  return (uint16_t)ccr;
}

/*
 * 先写方向、再写占空比。方向变化时先把 CCR 拉到 0，避免旧占空比
 * 落在新方向上，造成一次反向冲击。
 */
static void motor_write_channel(const motor_hw_t *hw, int8_t *dir_state,
                                int16_t speed, uint8_t brake)
{
  int16_t signed_speed = (hw->invert != 0U) ? (int16_t)(-speed) : speed;
  int8_t dir;

  if (brake != 0U)
  {
    dir = DIR_BRAKE;
  }
  else if (signed_speed > 0)
  {
    dir = DIR_FWD;
  }
  else if (signed_speed < 0)
  {
    dir = DIR_REV;
  }
  else
  {
    dir = DIR_COAST;
  }

  if (dir != *dir_state)
  {
    __HAL_TIM_SET_COMPARE(&htim1, hw->channel, 0U);

    if (dir == DIR_BRAKE)
    {
      HAL_GPIO_WritePin(hw->in1_port, hw->in1_pin, GPIO_PIN_SET);
      HAL_GPIO_WritePin(hw->in2_port, hw->in2_pin, GPIO_PIN_SET);
    }
    else if (dir == DIR_FWD)
    {
      HAL_GPIO_WritePin(hw->in1_port, hw->in1_pin, GPIO_PIN_SET);
      HAL_GPIO_WritePin(hw->in2_port, hw->in2_pin, GPIO_PIN_RESET);
    }
    else if (dir == DIR_REV)
    {
      HAL_GPIO_WritePin(hw->in1_port, hw->in1_pin, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(hw->in2_port, hw->in2_pin, GPIO_PIN_SET);
    }
    else
    {
      HAL_GPIO_WritePin(hw->in1_port, hw->in1_pin, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(hw->in2_port, hw->in2_pin, GPIO_PIN_RESET);
    }

    *dir_state = dir;
  }

  __HAL_TIM_SET_COMPARE(&htim1, hw->channel,
                        (brake != 0U) ? 0U : duty_from_speed(signed_speed));
}

static void motor_write_all(int16_t left, int16_t right)
{
  motor_write_channel(&s_hw[0], &s_dir_l, left, s_brake);
  motor_write_channel(&s_hw[1], &s_dir_r, right, s_brake);
}

void Motor_Init(void)
{
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_6, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_7, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);

  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);

  (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);

  /* TIM1 是高级定时器，主输出不打开时 PA8/PA5 没有波形。 */
  __HAL_TIM_MOE_ENABLE(&htim1);

  s_dir_l = DIR_COAST;
  s_dir_r = DIR_COAST;
  s_brake = 0U;
  s_brake_tick = HAL_GetTick();
}

void Motor_Set(int16_t left, int16_t right)
{
  s_brake = 0U;
  motor_write_all(clamp_speed(left), clamp_speed(right));
}

void Motor_Drive(int16_t speed, int16_t turn)
{
  int32_t left = (int32_t)speed + (int32_t)turn;
  int32_t right = (int32_t)speed - (int32_t)turn;

  Motor_Set((int16_t)left, (int16_t)right);
}

void Motor_Stop(void)
{
  s_brake = 0U;
  motor_write_all(0, 0);
}

void Motor_Brake(void)
{
  s_brake = 1U;
  s_brake_tick = HAL_GetTick();
  motor_write_all(0, 0);
}

void Motor_Update(void)
{
  if ((s_brake != 0U) &&
      ((uint32_t)(HAL_GetTick() - s_brake_tick) >= MOTOR_BRAKE_HOLD_MS))
  {
    /* 不能一直把绕组短路，120ms 后回到滑行。 */
    s_brake = 0U;
    motor_write_all(0, 0);
  }
}
