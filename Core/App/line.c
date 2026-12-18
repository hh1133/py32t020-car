#include "line.h"

#include "main.h"
#include "motor.h"
#include "voice.h"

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
static uint8_t s_paused;
static uint8_t s_lost_active;
static uint8_t s_recover;
static uint8_t s_recover_center_count;
static int8_t s_curve_side;
static uint8_t s_curve_count;
static int16_t s_last_speed;
static uint32_t s_lost_since;
static uint32_t s_recover_start;
static int16_t s_turn;
static uint16_t s_lap_count;
static uint8_t s_lap_latched;
static uint8_t s_lap_ref_set;
static uint8_t s_lap_cross_count;

static GPIO_TypeDef *line_port(uint8_t i)
{
  return (i < 2U) ? GPIOA : GPIOB;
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
  s_paused = 0U;
  s_lost_active = 0U;
  s_recover = 0U;
  s_recover_center_count = 0U;
  s_curve_side = 0;
  s_curve_count = 0U;
  s_last_speed = LINE_SPEED_STRAIGHT;
  s_lost_since = 0U;
  s_recover_start = 0U;
  s_turn = 0;
  s_lap_count = 0U;
  s_lap_latched = 0U;
  s_lap_ref_set = 0U;
  s_lap_cross_count = 0U;
}

void Line_Start(void)
{
  uint8_t raw = line_read_instant();

  s_running = 1U;
  s_paused = 0U;
  s_lost_active = 0U;
  s_recover = 0U;
  s_recover_center_count = 0U;
  s_curve_side = 0;
  s_curve_count = 0U;
  s_last_speed = LINE_SPEED_STRAIGHT;
  s_lost_since = 0U;
  s_turn = 0;
  s_lap_count = 0U;
  s_lap_cross_count = 0U;

  /*
   * 起步就在十字上：把当前位置直接作为参考点。
   * 起步不在十字上：第一次遇到的全黑十字会在 Line_Update() 里设为参考点。
   */
  s_lap_latched = (raw == 0x0FU) ? 1U : 0U;
  s_lap_ref_set = (raw == 0x0FU) ? 1U : 0U;
  Motor_Stop();
}

void Line_Stop(void)
{
  s_running = 0U;
  s_paused = 0U;
  s_lost_active = 0U;
  s_recover = 0U;
  s_recover_center_count = 0U;
  s_curve_side = 0;
  s_curve_count = 0U;
  s_last_speed = LINE_SPEED_STRAIGHT;
  s_lost_since = 0U;
  s_turn = 0;
  s_lap_latched = 0U;
  s_lap_ref_set = 0U;
  s_lap_cross_count = 0U;
  Motor_Stop();
}

void Line_PauseDrive(void)
{
  s_paused = 1U;
  Motor_Stop();
}

void Line_ResumeDrive(void)
{
  s_paused = 0U;

  /*
   * 避障结束刚碰到黑线时，车头通常与黑线有明显夹角。复用循迹模块的
   * RECOVER：先低速强转，连续几次接近居中后才恢复正常速度。
   */
  s_recover = 1U;
  s_recover_start = HAL_GetTick();
  s_recover_center_count = 0U;
}

line_state_t Line_GetState(void)
{
  return s_state;
}

void Line_Update(void)
{
  uint8_t now_mask = line_read_instant();
  uint8_t level = 0U;
  int8_t mag;
  int16_t turn = 0;
  int16_t speed = LINE_SPEED_STRAIGHT;
  int16_t max_turn;
  int16_t hold_speed;
  int16_t hold_turn;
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

  if (s_state == LINE_LOST)
  {
    s_curve_side = 0;
    s_curve_count = 0U;
  }

  if ((s_running == 0U) || (s_paused != 0U))
  {
    return;
  }

  /*
   * 记圈只看去抖后的 LINE_FULL。第一次全黑只同步参考十字，不计圈；
   * 之后每两次全黑计一圈。压在十字上继续走时保持 latched，不重复累加。
   */
  if (s_state == LINE_FULL)
  {
    if (s_lap_latched == 0U)
    {
      s_lap_latched = 1U;

      if (s_lap_ref_set == 0U)
      {
        /* 第一个遇到的十字只作参考，不播报。 */
        s_lap_ref_set = 1U;
        s_lap_cross_count = 0U;
      }
      else
      {
        s_lap_cross_count++;
        if (s_lap_cross_count >= 2U)
        {
          s_lap_cross_count = 0U;
          s_lap_count++;
          Voice_SpeakLap(s_lap_count);
        }
      }
    }
  }
  else
  {
    s_lap_latched = 0U;
  }

  if (s_state != LINE_LOST)
  {
    s_lost_since = 0U;

    if (s_lost_active != 0U)
    {
      s_lost_active = 0U;
      s_recover = 1U;
      s_recover_start = now;
      s_recover_center_count = 0U;
    }
  }
  else
  {
    /*
     * 四灯全灭：前 80ms 先保持最后一次正常动作（忽略瞬间盲区）；
     * 超过 80ms 仍全白，继续保持最后正常的速度和转向量；
     * 速度上限 260，turn 按比例缩放，避免急弯被换成很弱的小试探。
     */
    s_recover = 0U;
    s_recover_center_count = 0U;

    if (s_lost_active == 0U)
    {
      if (s_lost_since == 0U)
      {
        s_lost_since = now;
        if (s_lost_since == 0U)
        {
          s_lost_since = 1U;
        }
      }

      if ((uint32_t)(now - s_lost_since) < LINE_LOST_IGNORE_MS)
      {
        Motor_Drive(s_last_speed, s_turn);
        return;
      }

      s_lost_active = 1U;
    }

    hold_speed = s_last_speed;
    hold_turn = s_turn;
    if (hold_speed > LINE_LOST_MAX_SPEED)
    {
      /* 降速时按比例缩 turn，保持原来的转弯曲率。 */
      hold_turn = (int16_t)(((int32_t)hold_turn * LINE_LOST_MAX_SPEED) /
                            hold_speed);
      hold_speed = LINE_LOST_MAX_SPEED;
    }

    /* 丢线后没有反馈，适当放大最后一次转向，避免小试探找不到线。 */
    hold_turn = (int16_t)(((int32_t)hold_turn * LINE_LOST_TURN_GAIN) / 100);
    if ((hold_turn > 0) && (hold_turn < LINE_LOST_MIN_TURN))
    {
      hold_turn = LINE_LOST_MIN_TURN;
    }
    else if ((hold_turn < 0) && (hold_turn > -LINE_LOST_MIN_TURN))
    {
      hold_turn = (int16_t)(-LINE_LOST_MIN_TURN);
    }

    max_turn = (int16_t)(hold_speed - LINE_MIN_WHEEL_SPEED);
    if (max_turn < 0)
    {
      max_turn = 0;
    }
    if (hold_turn > max_turn)
    {
      hold_turn = max_turn;
    }
    else if (hold_turn < -max_turn)
    {
      hold_turn = (int16_t)(-max_turn);
    }

    Motor_Drive(hold_speed, hold_turn);
    return;
  }

  /*
   * RECOVER：
   *   速度 180，按当前灯位给 ±100 的强转向。
   *   先把车头带回黑线，连续 3 次接近居中后才恢复正常速度。
   *   超时后直接回正常控制；丢线会走上面的持续低速保持。
   */
  if (s_recover != 0U)
  {
    if ((uint32_t)(now - s_recover_start) >= LINE_RECOVER_MAX_MS)
    {
      s_recover = 0U;
      s_recover_center_count = 0U;
    }
    else
    {
      if (s_state == LINE_FULL)
      {
        s_recover_center_count = 0U;
        s_turn = 0;
        s_last_speed = LINE_RECOVER_SPEED;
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
      s_last_speed = LINE_RECOVER_SPEED;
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
      }
      return;
    }
  }

  switch (s_state)
  {
    case LINE_LOST:
      /* 不会到这里；全白已在上面 return。 */
      Motor_Stop();
      return;

    case LINE_FULL:
      s_turn = 0;
      s_last_speed = LINE_CROSS_SPEED;
      Motor_Drive(LINE_CROSS_SPEED, 0);
      return;

    default:
      turn = line_turn_from_error(s_error);

      /*
       * 只看 |error| >= 20 的持续弯道：
       * 直道上 ±10 的轻微摆动不触发，避免直道变得更硬。
       */
      if (s_error >= 20)
      {
        if (s_curve_side > 0)
        {
          if (s_curve_count < 0xFFU)
          {
            s_curve_count++;
          }
        }
        else
        {
          s_curve_side = 1;
          s_curve_count = 1U;
        }
      }
      else if (s_error <= -20)
      {
        if (s_curve_side < 0)
        {
          if (s_curve_count < 0xFFU)
          {
            s_curve_count++;
          }
        }
        else
        {
          s_curve_side = -1;
          s_curve_count = 1U;
        }
      }
      else
      {
        s_curve_side = 0;
        s_curve_count = 0U;
      }

      if ((s_curve_side != 0) &&
          (s_curve_count >= LINE_CURVE_CONFIRM))
      {
        if (s_curve_side > 0)
        {
          turn += LINE_CURVE_BOOST;
        }
        else
        {
          turn -= LINE_CURVE_BOOST;
        }
      }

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
      s_last_speed = speed;
      Motor_Drive(speed, s_turn);
      return;
  }
}

uint16_t Line_GetLapCount(void)
{
  return s_lap_count;
}
