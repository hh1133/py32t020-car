#include "line.h"

#include "main.h"
#include "motor.h"

static const uint16_t s_pin[4] =
{
  GPIO_PIN_9,   /* X1 PA9  */
  GPIO_PIN_10,  /* X2 PA10 */
  GPIO_PIN_0,   /* X3 PB0  */
  GPIO_PIN_1    /* X4 PB1  */
};

#if LINE_X1_IS_LEFT
static const int8_t s_weight[4] = { -3, -1, +1, +3 };
#else
static const int8_t s_weight[4] = { +3, +1, -1, -3 };
#endif

/* 档位 0=居中，1=轻微偏，2=中等偏，3=最外侧。 */
static const int16_t s_speed_by_level[4] =
{
  LINE_SPEED_STRAIGHT,
  LINE_SPEED_SMALL,
  LINE_SPEED_MID,
  LINE_SPEED_LARGE
};

static uint8_t s_mask;
static uint8_t s_candidate;
static uint8_t s_count;
static int8_t s_error;
static line_state_t s_state;

static uint8_t s_running;
static uint8_t s_waiting;
static uint8_t s_recover;
static uint8_t s_recover_center_count;
static uint32_t s_recover_start;
static int16_t s_turn;
static uint32_t s_tick_lost;

static GPIO_TypeDef *line_port(uint8_t i)
{
  return (i < 2U) ? GPIOA : GPIOB;
}

uint8_t Line_GetMask(void)
{
  return s_mask;
}

int8_t Line_GetError(void)
{
  return s_error;
}

line_state_t Line_GetState(void)
{
  return s_state;
}

static uint8_t line_read_instant(void)
{
  uint8_t raw = 0U;
  uint8_t i;

  for (i = 0U; i < 4U; i++)
  {
    if (HAL_GPIO_ReadPin(line_port(i), s_pin[i]) != GPIO_PIN_RESET)
    {
      raw |= (uint8_t)(1U << i);
    }
  }

  /* 归一化后，置位 bit 永远表示“这一路看到黑线”。 */
#if LINE_BLACK_IS_LOW
  return (uint8_t)((~raw) & 0x0FU);
#else
  return (uint8_t)(raw & 0x0FU);
#endif
}

static int8_t line_error_from_mask(uint8_t mask)
{
  int16_t sum = 0;
  uint8_t n = 0U;
  uint8_t i;

  for (i = 0U; i < 4U; i++)
  {
    if ((mask & (uint8_t)(1U << i)) != 0U)
    {
      sum = (int16_t)(sum + s_weight[i]);
      n++;
    }
  }

  if (n == 0U)
  {
    return 0;
  }

  return (int8_t)((sum * 10) / (int16_t)n);
}

static line_state_t line_state_from_mask(uint8_t mask)
{
  int8_t err;

  if (mask == 0x00U)
  {
    return LINE_LOST;
  }
  if (mask == 0x0FU)
  {
    return LINE_FULL;
  }

  err = line_error_from_mask(mask);

  if (err == 0)
  {
    return LINE_STRAIGHT;
  }
  if (err <= -20)
  {
    return LINE_SHARP_LEFT;
  }
  if (err < 0)
  {
    return LINE_LEFT;
  }
  if (err >= 20)
  {
    return LINE_SHARP_RIGHT;
  }
  return LINE_RIGHT;
}

/*
 * 两段式映射：小偏差给很小的差速，大偏差才给大差速。
 * error 的实际档位只有 0 / ±10 / ±20 / ±30。
 */
static int16_t line_turn_from_error(int8_t err)
{
  int16_t mag;
  int16_t turn;

  if (err == 0)
  {
    return 0;
  }

  mag = (err < 0) ? (int16_t)(-err) : (int16_t)err;

  if (mag <= 10)
  {
    turn = LINE_TURN_SMALL;
  }
  else if (mag <= 20)
  {
    turn = LINE_TURN_MID;
  }
  else
  {
    turn = LINE_TURN_LARGE;
  }

  return (err < 0) ? (int16_t)(-turn) : turn;
}

void Line_Init(void)
{
  s_mask = 0U;
  s_candidate = 0U;
  s_count = 0U;
  s_error = 0;
  s_state = LINE_LOST;
  s_running = 0U;
  s_waiting = 0U;
  s_recover = 0U;
  s_recover_center_count = 0U;
  s_recover_start = 0U;
  s_turn = 0;
  s_tick_lost = HAL_GetTick();
}

void Line_Start(void)
{
  s_running = 1U;
  s_waiting = 0U;
  s_recover = 0U;
  s_recover_center_count = 0U;
  s_turn = 0;
  s_tick_lost = HAL_GetTick();
  Motor_Stop();
}

void Line_Stop(void)
{
  s_running = 0U;
  s_waiting = 0U;
  s_recover = 0U;
  s_recover_center_count = 0U;
  s_turn = 0;
  Motor_Stop();
}

void Line_Update(void)
{
  uint8_t now_mask = line_read_instant();
  uint8_t level = 0U;
  int8_t mag;
  int16_t turn = 0;
  int16_t speed = LINE_SPEED_STRAIGHT;
  int16_t max_turn;
  uint32_t now;

  if (now_mask == s_candidate)
  {
    if (s_count < 0xFFU)
    {
      s_count++;
    }
  }
  else
  {
    s_candidate = now_mask;
    s_count = 1U;
  }

  if (s_count >= LINE_DEBOUNCE_SAMPLES)
  {
    s_mask = s_candidate;
  }

  s_error = line_error_from_mask(s_mask);
  s_state = line_state_from_mask(s_mask);
  now = HAL_GetTick();

  if (s_running == 0U)
  {
    return;
  }

  /* 等待状态：看到线后不要直接恢复巡航，而是先进入低速强转。 */
  if (s_waiting != 0U)
  {
    if (s_state == LINE_LOST)
    {
      Motor_Stop();
      return;
    }

    s_waiting = 0U;
    s_recover = 1U;
    s_recover_start = now;
    s_recover_center_count = 0U;
    s_tick_lost = now;
  }

  /*
   * RECOVER：
   *   速度 180，按当前灯位给 ±100 的强转向。
   *   先把车头带回黑线，连续 3 次接近居中后才恢复正常速度。
   *   恢复中再次丢线 -> 停车等待；超过 400ms 仍未居中 -> 停车等待。
   */
  if (s_recover != 0U)
  {
    if (s_state == LINE_LOST)
    {
      s_recover = 0U;
      s_waiting = 1U;
      s_turn = 0;
      Motor_Stop();
      return;
    }

    if ((uint32_t)(now - s_recover_start) >= LINE_RECOVER_MAX_MS)
    {
      s_recover = 0U;
      s_waiting = 1U;
      s_turn = 0;
      Motor_Stop();
      return;
    }

    s_tick_lost = now;

    if (s_state == LINE_FULL)
    {
      s_recover_center_count = 0U;
      Motor_Drive(LINE_RECOVER_SPEED, 0);
      return;
    }

    if (s_error > 0)
    {
      turn = LINE_RECOVER_TURN;
    }
    else if (s_error < 0)
    {
      turn = (int16_t)(-LINE_RECOVER_TURN);
    }
    else
    {
      turn = 0;
    }

    max_turn = (int16_t)(LINE_RECOVER_SPEED - LINE_MIN_WHEEL_SPEED);
    if (max_turn < 0)
    {
      max_turn = 0;
    }
    if (turn > max_turn)
    {
      turn = max_turn;
    }
    else if (turn < -max_turn)
    {
      turn = (int16_t)(-max_turn);
    }

    s_turn = turn;
    Motor_Drive(LINE_RECOVER_SPEED, turn);

    mag = (s_error < 0) ? (int8_t)(-s_error) : s_error;
    if (mag <= 10)
    {
      if (s_recover_center_count < 0xFFU)
      {
        s_recover_center_count++;
      }
    }
    else
    {
      s_recover_center_count = 0U;
    }

    if (s_recover_center_count >= LINE_RECOVER_CENTER_SAMPLES)
    {
      s_recover = 0U;
      s_recover_center_count = 0U;
      s_tick_lost = now;
    }
    return;
  }

  if (s_state != LINE_LOST)
  {
    s_tick_lost = now;
  }

  switch (s_state)
  {
    case LINE_LOST:
      if ((uint32_t)(now - s_tick_lost) >= LINE_LOST_HOLD_MS)
      {
        /* 停车等待，但不解除循迹模式；线一回来先进 RECOVER。 */
        s_waiting = 1U;
        s_recover = 0U;
        s_turn = 0;
        Motor_Stop();
        return;
      }
      turn = s_turn;
      Motor_Drive(LINE_SEARCH_SPEED, turn);
      return;

    case LINE_FULL:
      s_turn = 0;
      Motor_Drive(LINE_CROSS_SPEED, 0);
      return;

    default:
      turn = line_turn_from_error(s_error);

      mag = (s_error < 0) ? (int8_t)(-s_error) : s_error;
      level = (uint8_t)(mag / 10);
      if (level > 3U)
      {
        level = 3U;
      }
      speed = s_speed_by_level[level];

      /*
       * 内侧轮至少保留 LINE_MIN_WHEEL_SPEED。
       * 例如最外侧 error=30、speed=220、turn 目标 220 时，
       * 实际 turn 被限到 140，轮速 360/80，仍然是平滑弧线。
       */
      max_turn = (int16_t)(speed - LINE_MIN_WHEEL_SPEED);
      if (max_turn < 0)
      {
        max_turn = 0;
      }
      if (turn > max_turn)
      {
        turn = max_turn;
      }
      else if (turn < -max_turn)
      {
        turn = (int16_t)(-max_turn);
      }

      s_turn = turn;
      Motor_Drive(speed, s_turn);
      return;
  }
}
