#include "ultrasonic.h"

#include "main.h"

typedef enum
{
  ULTRA_IDLE = 0,
  ULTRA_TRIGGER_HIGH,
  ULTRA_WAIT_RISE,
  ULTRA_WAIT_FALL
} ultra_state_t;

typedef enum
{
  ULTRA_OWNER_NONE = 0,
  ULTRA_OWNER_MODE,
  ULTRA_OWNER_DEBUG
} ultra_owner_t;

typedef enum
{
  ULTRA_DEBUG_ARMED = 0,
  ULTRA_DEBUG_LATCHED
} ultra_debug_state_t;

static ultra_state_t s_state;
static ultra_owner_t s_owner;
static uint32_t s_trigger_us;
static uint32_t s_rise_us;
static uint32_t s_last_start_us;
static uint32_t s_sample_count;
static uint16_t s_distance_mm;
static uint8_t s_valid;

static uint8_t s_debug_enabled;
static ultra_debug_state_t s_debug_state;
static uint8_t s_debug_near_samples;
static uint8_t s_debug_clear_active;
static uint32_t s_debug_clear_since_ms;
static uint32_t s_debug_last_alert_ms;
static uint32_t s_debug_sample_seen;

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
  s_owner = ULTRA_OWNER_NONE;
}

void Ultrasonic_Init(void)
{
  HAL_GPIO_WritePin(ULTRA_TRIG_PORT, ULTRA_TRIG_PIN, GPIO_PIN_RESET);
  s_state = ULTRA_IDLE;
  s_owner = ULTRA_OWNER_NONE;
  s_trigger_us = ultrasonic_now_us();
  s_rise_us = s_trigger_us;
  s_last_start_us = s_trigger_us - (ULTRA_PERIOD_MS * 1000U);
  s_sample_count = 0U;
  s_distance_mm = ULTRA_NO_ECHO_MM;
  s_valid = 0U;
  s_debug_enabled = 0U;
  s_debug_state = ULTRA_DEBUG_ARMED;
  s_debug_near_samples = 0U;
  s_debug_clear_active = 0U;
  s_debug_clear_since_ms = 0U;
  s_debug_last_alert_ms = 0U;
  s_debug_sample_seen = 0U;
}

static uint8_t ultrasonic_request(ultra_owner_t owner)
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
  if ((uint32_t)(now - s_last_start_us) < (ULTRA_PERIOD_MS * 1000U))
  {
    return 0U;
  }

  HAL_GPIO_WritePin(ULTRA_TRIG_PORT, ULTRA_TRIG_PIN, GPIO_PIN_SET);
  s_trigger_us = now;
  s_last_start_us = now;
  s_state = ULTRA_TRIGGER_HIGH;
  s_owner = owner;
  return 1U;
}

uint8_t Ultrasonic_Request(void)
{
  return ultrasonic_request(ULTRA_OWNER_MODE);
}

void Ultrasonic_Update(void)
{
  uint32_t now = ultrasonic_now_us();
  uint32_t width_us;
  uint32_t distance_mm;

  switch (s_state)
  {
    case ULTRA_IDLE:
      /* 由方向跟随按扫描节拍调用 Ultrasonic_Request()。 */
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
      s_owner = ULTRA_OWNER_NONE;
      break;
  }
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

void Ultrasonic_CancelDebugRequest(void)
{
  if ((s_state != ULTRA_IDLE) && (s_owner == ULTRA_OWNER_DEBUG))
  {
    /* 取消时 TRIG 可能仍为高电平，先拉低；回波若仍在途由后续请求等待结束。 */
    HAL_GPIO_WritePin(ULTRA_TRIG_PORT, ULTRA_TRIG_PIN, GPIO_PIN_RESET);
    s_state = ULTRA_IDLE;
    s_owner = ULTRA_OWNER_NONE;
  }
}

void Ultrasonic_DebugSetEnabled(uint8_t enabled)
{
  if (enabled != 0U)
  {
    if (s_debug_enabled == 0U)
    {
      /* 从下一次完成的样本开始判断，不复用开关前的旧距离。 */
      s_debug_enabled = 1U;
      s_debug_state = ULTRA_DEBUG_ARMED;
      s_debug_near_samples = 0U;
      s_debug_clear_active = 0U;
      s_debug_sample_seen = s_sample_count;
    }
  }
  else
  {
    s_debug_enabled = 0U;
    s_debug_state = ULTRA_DEBUG_ARMED;
    s_debug_near_samples = 0U;
    s_debug_clear_active = 0U;
    Ultrasonic_CancelDebugRequest();
  }
}

uint8_t Ultrasonic_DebugIsEnabled(void)
{
  return s_debug_enabled;
}

uint8_t Ultrasonic_DebugUpdate(uint8_t mode_uses_ultrasonic)
{
  uint8_t alert = 0U;
  uint32_t now;

  if (s_debug_enabled == 0U)
  {
    return 0U;
  }

  if (s_sample_count != s_debug_sample_seen)
  {
    s_debug_sample_seen = s_sample_count;
    now = HAL_GetTick();

    /*
     * 触发后锁存，不因距离在 20～30 cm 之间抖动而重新武装。
     * 必须连续有效测到 >= 30 cm 满 0.5 s，并且距上一声满 1 s，才解除锁存。
     * 无回波既不触发，也不解除锁存；它会中断连续确认和远离计时。
     */
    if (s_debug_state == ULTRA_DEBUG_ARMED)
    {
      s_debug_clear_active = 0U;

      if (s_valid != 0U)
      {
        if (s_distance_mm <= ULTRA_DEBUG_TRIGGER_MM)
        {
          if (s_debug_near_samples < 0xFFU)
          {
            s_debug_near_samples++;
          }

          if (s_debug_near_samples >= ULTRA_DEBUG_CONFIRM_SAMPLES)
          {
            s_debug_state = ULTRA_DEBUG_LATCHED;
            s_debug_near_samples = 0U;
            s_debug_last_alert_ms = now;
            alert = 1U;
          }
        }
        else
        {
          s_debug_near_samples = 0U;
        }
      }
      else
      {
        s_debug_near_samples = 0U;
      }
    }
    else
    {
      if ((s_valid != 0U) &&
          (s_distance_mm >= ULTRA_DEBUG_CLEAR_MM))
      {
        if (s_debug_clear_active == 0U)
        {
          s_debug_clear_active = 1U;
          s_debug_clear_since_ms = now;
        }
        else if (((uint32_t)(now - s_debug_clear_since_ms) >=
                  ULTRA_DEBUG_CLEAR_MS) &&
                 ((uint32_t)(now - s_debug_last_alert_ms) >=
                  ULTRA_DEBUG_MIN_INTERVAL_MS))
        {
          s_debug_state = ULTRA_DEBUG_ARMED;
          s_debug_clear_active = 0U;
        }
      }
      else
      {
        s_debug_clear_active = 0U;
      }
    }
  }

  /*
   * 即将播报时不启动下一轮测量。HAL_UART_Transmit 是阻塞发送，先发 TRIG
   * 会在播报期间错过短回波；由主循环播报结束后再次调用本函数开始下一轮。
   */
  if ((alert == 0U) && (mode_uses_ultrasonic == 0U))
  {
    (void)ultrasonic_request(ULTRA_OWNER_DEBUG);
  }

  return alert;
}
