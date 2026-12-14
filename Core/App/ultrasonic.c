#include "ultrasonic.h"

#include "main.h"
#include "tim.h"

typedef enum
{
  ULTRA_IDLE = 0,
  ULTRA_TRIGGER_HIGH,
  ULTRA_WAIT_RISE,
  ULTRA_WAIT_FALL
} ultra_state_t;

static ultra_state_t s_state;
static uint32_t s_trigger_us;
static uint32_t s_rise_us;
static uint32_t s_last_start_us;
static uint32_t s_sample_count;
static uint16_t s_distance_mm;
static uint8_t s_valid;
static uint8_t s_servo_angle;

/*
 * HAL_GetTick() 只有 1ms 分辨率。再读取 SysTick 当前计数值，扩展成
 * 1us 级时间戳，足够测 HC-SR04 的回波宽度。
 */
static uint32_t ultrasonic_now_us(void)
{
  uint32_t tick_before;
  uint32_t tick_after;
  uint32_t value;
  uint32_t reload;
  uint32_t elapsed;

  do
  {
    tick_before = HAL_GetTick();
    value = SysTick->VAL;
    tick_after = HAL_GetTick();
  } while (tick_before != tick_after);

  reload = SysTick->LOAD + 1U;
  elapsed = reload - value;
  if (elapsed >= reload)
  {
    elapsed = 0U;
  }

  return (tick_before * 1000U) + ((elapsed * 1000U) / reload);
}

static void ultrasonic_finish(uint16_t distance_mm, uint8_t valid)
{
  s_distance_mm = distance_mm;
  s_valid = valid;
  s_sample_count++;
  s_state = ULTRA_IDLE;
}

void Ultrasonic_Init(void)
{
  HAL_GPIO_WritePin(ULTRA_TRIG_PORT, ULTRA_TRIG_PIN, GPIO_PIN_RESET);
  s_state = ULTRA_IDLE;
  s_trigger_us = ultrasonic_now_us();
  s_rise_us = s_trigger_us;
  s_last_start_us = s_trigger_us - (ULTRA_PERIOD_MS * 1000U);
  s_sample_count = 0U;
  s_distance_mm = ULTRA_NO_ECHO_MM;
  s_valid = 1U;
  s_servo_angle = SERVO_CENTER_ANGLE;

  __HAL_TIM_SET_COMPARE(&htim14, TIM_CHANNEL_1, 1500U);
  (void)HAL_TIM_PWM_Start(&htim14, TIM_CHANNEL_1);
}

uint8_t Ultrasonic_Request(void)
{
  uint32_t now;

  if (s_state != ULTRA_IDLE)
  {
    return 0U;
  }

  /* 上一次 ECHO 还没有结束时不启动新的测量。 */
  if (HAL_GPIO_ReadPin(ULTRA_ECHO_PORT, ULTRA_ECHO_PIN) != GPIO_PIN_RESET)
  {
    return 0U;
  }

  now = ultrasonic_now_us();
  HAL_GPIO_WritePin(ULTRA_TRIG_PORT, ULTRA_TRIG_PIN, GPIO_PIN_SET);
  s_trigger_us = now;
  s_last_start_us = now;
  s_state = ULTRA_TRIGGER_HIGH;
  return 1U;
}

void Ultrasonic_Update(void)
{
  uint32_t now = ultrasonic_now_us();
  uint32_t width_us;
  uint32_t distance_mm;

  switch (s_state)
  {
    case ULTRA_IDLE:
      if ((uint32_t)(now - s_last_start_us) >= (ULTRA_PERIOD_MS * 1000U))
      {
        (void)Ultrasonic_Request();
      }
      break;

    case ULTRA_TRIGGER_HIGH:
      if ((uint32_t)(now - s_trigger_us) >= ULTRA_TRIGGER_US)
      {
        HAL_GPIO_WritePin(ULTRA_TRIG_PORT, ULTRA_TRIG_PIN, GPIO_PIN_RESET);
        s_state = ULTRA_WAIT_RISE;
      }
      break;

    case ULTRA_WAIT_RISE:
      if (HAL_GPIO_ReadPin(ULTRA_ECHO_PORT, ULTRA_ECHO_PIN) != GPIO_PIN_RESET)
      {
        s_rise_us = now;
        s_state = ULTRA_WAIT_FALL;
      }
      else if ((uint32_t)(now - s_trigger_us) >= ULTRA_ECHO_TIMEOUT_US)
      {
        /* 前方超出量程或没有反射物。 */
        ultrasonic_finish(ULTRA_NO_ECHO_MM, 0U);
      }
      break;

    case ULTRA_WAIT_FALL:
      if (HAL_GPIO_ReadPin(ULTRA_ECHO_PORT, ULTRA_ECHO_PIN) == GPIO_PIN_RESET)
      {
        width_us = (uint32_t)(now - s_rise_us);
        if ((width_us < 80U) || (width_us > ULTRA_ECHO_TIMEOUT_US))
        {
          ultrasonic_finish(ULTRA_NO_ECHO_MM, 0U);
        }
        else
        {
          distance_mm = (width_us * 343U) / 2000U;
          if (distance_mm > ULTRA_NO_ECHO_MM)
          {
            distance_mm = ULTRA_NO_ECHO_MM;
          }
          ultrasonic_finish((uint16_t)distance_mm, 1U);
        }
      }
      else if ((uint32_t)(now - s_trigger_us) >= ULTRA_ECHO_TIMEOUT_US)
      {
        ultrasonic_finish(ULTRA_NO_ECHO_MM, 0U);
      }
      break;

    default:
      s_state = ULTRA_IDLE;
      break;
  }
}

uint8_t Ultrasonic_IsBusy(void)
{
  return (s_state != ULTRA_IDLE) ? 1U : 0U;
}

uint8_t Ultrasonic_IsValid(void)
{
  return s_valid;
}

uint16_t Ultrasonic_GetDistanceMm(void)
{
  return s_distance_mm;
}

uint32_t Ultrasonic_GetSampleCount(void)
{
  return s_sample_count;
}

void Servo_SetAngle(uint8_t angle)
{
  uint32_t pulse_us;

  if (angle > 180U)
  {
    angle = 180U;
  }

  pulse_us = 500U + ((uint32_t)angle * 2000U) / 180U;
  __HAL_TIM_SET_COMPARE(&htim14, TIM_CHANNEL_1, pulse_us);
  s_servo_angle = angle;
}

uint8_t Servo_GetAngle(void)
{
  return s_servo_angle;
}
