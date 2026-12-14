#include "mode.h"

#include "main.h"
#include "motor.h"
#include "line.h"
#include "ultrasonic.h"

typedef enum
{
  AVOID_IDLE = 0,
  AVOID_BRAKE,
  AVOID_SCAN_LEFT_SETTLE,
  AVOID_SCAN_LEFT_WAIT,
  AVOID_SCAN_RIGHT_SETTLE,
  AVOID_SCAN_RIGHT_WAIT,
  AVOID_CENTER_SETTLE,
  AVOID_BACKUP,
  AVOID_TURN,
  AVOID_PASS,
  AVOID_REJOIN
} avoid_state_t;

static Car_Mode_t s_mode;
static uint8_t s_gear;
static int8_t s_dir;
static int8_t s_steer;
static int8_t s_arc_dir;
static uint32_t s_arc_start;
static uint8_t s_avoid_enabled;
static avoid_state_t s_avoid_state;
static uint32_t s_avoid_since;
static uint32_t s_avoid_sample_mark;
static uint16_t s_avoid_left_mm;
static uint16_t s_avoid_right_mm;
static int8_t s_avoid_turn_dir;
static uint8_t s_avoid_scan_only;
static Car_Mode_t s_avoid_resume_mode;
static int8_t s_avoid_resume_dir;
static int8_t s_avoid_resume_steer;
static uint32_t s_obstacle_sample_seen;
static uint8_t s_obstacle_count;
static uint8_t s_avoid_cooldown;
static uint32_t s_avoid_cooldown_since;

static int16_t mode_gear_speed(uint8_t gear)
{
  int32_t span = (int32_t)MODE_SPEED_MAX - (int32_t)MODE_SPEED_MIN;
  int32_t speed = (int32_t)MODE_SPEED_MIN +
                  (span * (int32_t)(gear - 1U)) / 8;

  return (int16_t)speed;
}

static void mode_drive_manual(void)
{
  int16_t speed = mode_gear_speed(s_gear);
  int16_t turn = 0;

  if (s_steer > 0)
  {
    turn = MODE_TURN_RATE;
  }
  else if (s_steer < 0)
  {
    turn = -(int16_t)MODE_TURN_RATE;
  }

  /* 后退时转向也要镜像，否则“后退+左转”会原地打转。 */
  if (s_dir < 0)
  {
    speed = (int16_t)(-speed);
    turn = (int16_t)(-turn);
  }

  Motor_Drive(speed, turn);
}

static uint16_t mode_scan_distance(void)
{
  if (Ultrasonic_IsValid() == 0U)
  {
    return 0U;
  }
  return Ultrasonic_GetDistanceMm();
}

static void mode_start_avoid(uint32_t now)
{
  s_avoid_resume_mode = s_mode;
  s_avoid_resume_dir = s_dir;
  s_avoid_resume_steer = s_steer;

  if (s_mode == MODE_LINE)
  {
    Line_Stop();
  }

  s_mode = MODE_AVOID;
  s_avoid_state = AVOID_BRAKE;
  s_avoid_since = now;
  s_avoid_left_mm = ULTRA_NO_ECHO_MM;
  s_avoid_right_mm = ULTRA_NO_ECHO_MM;
  s_avoid_turn_dir = 1;
  s_avoid_scan_only = 0U;
  s_obstacle_count = 0U;

  Motor_Brake();
  Servo_SetAngle(SERVO_CENTER_ANGLE);
}

/*
 * 每次收到“打开避障”都做一次无移动扫描，方便确认语音和云台。
 * 扫描结束后回到 IDLE，轮子保持停止。
 */
static void mode_start_scan_only(uint32_t now)
{
  if (s_mode == MODE_LINE)
  {
    Line_Stop();
  }
  else
  {
    Motor_Stop();
  }

  s_mode = MODE_AVOID;
  s_dir = 0;
  s_steer = 0;
  s_avoid_state = AVOID_SCAN_LEFT_SETTLE;
  s_avoid_since = now;
  s_avoid_sample_mark = Ultrasonic_GetSampleCount();
  s_avoid_left_mm = ULTRA_NO_ECHO_MM;
  s_avoid_right_mm = ULTRA_NO_ECHO_MM;
  s_avoid_turn_dir = 1;
  s_avoid_scan_only = 1U;
  s_avoid_resume_mode = MODE_IDLE;

  Servo_SetAngle(SERVO_SCAN_LEFT_ANGLE);
}

static void mode_resume_after_avoid(uint32_t now)
{
  Car_Mode_t resume_mode = s_avoid_resume_mode;
  int8_t resume_dir = s_avoid_resume_dir;
  int8_t resume_steer = s_avoid_resume_steer;

  s_avoid_state = AVOID_IDLE;
  s_avoid_scan_only = 0U;
  Servo_SetAngle(SERVO_CENTER_ANGLE);
  Motor_Stop();

  if (resume_mode == MODE_LINE)
  {
    s_mode = MODE_LINE;
    Line_Start();
  }
  else if (resume_mode == MODE_MANUAL)
  {
    s_mode = MODE_MANUAL;
    s_dir = resume_dir;
    s_steer = resume_steer;
  }
  else
  {
    s_mode = MODE_IDLE;
  }

  s_obstacle_sample_seen = Ultrasonic_GetSampleCount();
  s_obstacle_count = 0U;
  s_avoid_cooldown = 1U;
  s_avoid_cooldown_since = now;
}

static void mode_update_obstacle(uint32_t now)
{
  uint32_t sample;
  uint16_t distance_mm;

  if ((s_avoid_enabled == 0U) ||
      ((s_mode != MODE_MANUAL) && (s_mode != MODE_LINE)) ||
      ((s_mode == MODE_MANUAL) && (s_dir < 0)))
  {
    s_obstacle_count = 0U;
    return;
  }

  if ((s_avoid_cooldown != 0U) &&
      ((uint32_t)(now - s_avoid_cooldown_since) < MODE_AVOID_COOLDOWN_MS))
  {
    s_obstacle_count = 0U;
    return;
  }
  s_avoid_cooldown = 0U;

  sample = Ultrasonic_GetSampleCount();
  if (sample == s_obstacle_sample_seen)
  {
    return;
  }
  s_obstacle_sample_seen = sample;

  distance_mm = Ultrasonic_GetDistanceMm();
  if ((Ultrasonic_IsValid() != 0U) &&
      (distance_mm <= MODE_AVOID_TRIGGER_MM))
  {
    if (s_obstacle_count < 0xFFU)
    {
      s_obstacle_count++;
    }
  }
  else
  {
    s_obstacle_count = 0U;
  }

  if (s_obstacle_count >= MODE_AVOID_CONFIRM_SAMPLES)
  {
    mode_start_avoid(now);
  }
}

static void mode_update_avoid(uint32_t now)
{
  uint32_t elapsed = (uint32_t)(now - s_avoid_since);
  uint16_t best_mm;

  switch (s_avoid_state)
  {
    case AVOID_BRAKE:
      if (elapsed >= MODE_AVOID_BRAKE_MS)
      {
        Servo_SetAngle(SERVO_SCAN_LEFT_ANGLE);
        s_avoid_since = now;
        s_avoid_state = AVOID_SCAN_LEFT_SETTLE;
      }
      break;

    case AVOID_SCAN_LEFT_SETTLE:
      if (elapsed >= MODE_AVOID_SERVO_MS)
      {
        if (Ultrasonic_Request() != 0U)
        {
          s_avoid_sample_mark = Ultrasonic_GetSampleCount();
          s_avoid_since = now;
          s_avoid_state = AVOID_SCAN_LEFT_WAIT;
        }
        else if (elapsed >= (MODE_AVOID_SERVO_MS +
                             MODE_AVOID_SAMPLE_TIMEOUT_MS))
        {
          s_avoid_left_mm = 0U;
          Servo_SetAngle(SERVO_SCAN_RIGHT_ANGLE);
          s_avoid_since = now;
          s_avoid_state = AVOID_SCAN_RIGHT_SETTLE;
        }
      }
      break;

    case AVOID_SCAN_LEFT_WAIT:
      if (Ultrasonic_GetSampleCount() != s_avoid_sample_mark)
      {
        s_avoid_left_mm = mode_scan_distance();
        Servo_SetAngle(SERVO_SCAN_RIGHT_ANGLE);
        s_avoid_since = now;
        s_avoid_state = AVOID_SCAN_RIGHT_SETTLE;
      }
      else if (elapsed >= MODE_AVOID_SAMPLE_TIMEOUT_MS)
      {
        s_avoid_left_mm = 0U;
        Servo_SetAngle(SERVO_SCAN_RIGHT_ANGLE);
        s_avoid_since = now;
        s_avoid_state = AVOID_SCAN_RIGHT_SETTLE;
      }
      break;

    case AVOID_SCAN_RIGHT_SETTLE:
      if (elapsed >= MODE_AVOID_SERVO_MS)
      {
        if (Ultrasonic_Request() != 0U)
        {
          s_avoid_sample_mark = Ultrasonic_GetSampleCount();
          s_avoid_since = now;
          s_avoid_state = AVOID_SCAN_RIGHT_WAIT;
        }
        else if (elapsed >= (MODE_AVOID_SERVO_MS +
                             MODE_AVOID_SAMPLE_TIMEOUT_MS))
        {
          s_avoid_right_mm = 0U;
          Servo_SetAngle(SERVO_CENTER_ANGLE);
          s_avoid_since = now;
          s_avoid_state = AVOID_CENTER_SETTLE;
        }
      }
      break;

    case AVOID_SCAN_RIGHT_WAIT:
      if (Ultrasonic_GetSampleCount() != s_avoid_sample_mark)
      {
        s_avoid_right_mm = mode_scan_distance();
        Servo_SetAngle(SERVO_CENTER_ANGLE);
        s_avoid_since = now;
        s_avoid_state = AVOID_CENTER_SETTLE;
      }
      else if (elapsed >= MODE_AVOID_SAMPLE_TIMEOUT_MS)
      {
        s_avoid_right_mm = 0U;
        Servo_SetAngle(SERVO_CENTER_ANGLE);
        s_avoid_since = now;
        s_avoid_state = AVOID_CENTER_SETTLE;
      }
      break;

    case AVOID_CENTER_SETTLE:
      if (elapsed >= MODE_AVOID_SERVO_MS)
      {
        if (s_avoid_scan_only != 0U)
        {
          mode_resume_after_avoid(now);
          break;
        }

        best_mm = (s_avoid_left_mm > s_avoid_right_mm)
                  ? s_avoid_left_mm : s_avoid_right_mm;

        if (best_mm < MODE_AVOID_MIN_CLEAR_MM)
        {
          s_avoid_turn_dir = 1;
          s_avoid_since = now;
          s_avoid_state = AVOID_BACKUP;
          Motor_Set((int16_t)(-MODE_AVOID_BACK_SPEED),
                    (int16_t)(-MODE_AVOID_BACK_SPEED));
        }
        else if (s_avoid_left_mm >= s_avoid_right_mm)
        {
          s_avoid_turn_dir = -1;
          s_avoid_since = now;
          s_avoid_state = AVOID_TURN;
          Motor_Drive(MODE_AVOID_TURN_SPEED,
                      (int16_t)(s_avoid_turn_dir * MODE_AVOID_TURN_RATE));
        }
        else
        {
          s_avoid_turn_dir = 1;
          s_avoid_since = now;
          s_avoid_state = AVOID_TURN;
          Motor_Drive(MODE_AVOID_TURN_SPEED,
                      (int16_t)(s_avoid_turn_dir * MODE_AVOID_TURN_RATE));
        }
      }
      break;

    case AVOID_BACKUP:
      if (elapsed >= MODE_AVOID_BACK_MS)
      {
        s_avoid_since = now;
        s_avoid_state = AVOID_TURN;
        Motor_Drive(MODE_AVOID_TURN_SPEED,
                    (int16_t)(s_avoid_turn_dir * MODE_AVOID_TURN_RATE));
      }
      break;

    case AVOID_TURN:
      if (elapsed >= MODE_AVOID_TURN_MS)
      {
        s_avoid_since = now;
        s_avoid_state = AVOID_PASS;
        Motor_Drive(MODE_AVOID_PASS_SPEED, 0);
      }
      break;

    case AVOID_PASS:
      if (elapsed >= MODE_AVOID_PASS_MS)
      {
        Motor_Stop();
        s_avoid_since = now;
        s_avoid_state = AVOID_REJOIN;
      }
      break;

    case AVOID_REJOIN:
      if (elapsed >= MODE_AVOID_REJOIN_MS)
      {
        mode_resume_after_avoid(now);
      }
      break;

    case AVOID_IDLE:
    default:
      s_avoid_state = AVOID_IDLE;
      break;
  }
}

void Mode_Init(void)
{
  s_mode = MODE_IDLE;
  s_gear = MODE_DEFAULT_GEAR;
  s_dir = 1;
  s_steer = 0;
  s_arc_dir = 0;
  s_arc_start = 0U;
  s_avoid_enabled = 0U;
  s_avoid_state = AVOID_IDLE;
  s_avoid_since = 0U;
  s_avoid_sample_mark = 0U;
  s_avoid_left_mm = ULTRA_NO_ECHO_MM;
  s_avoid_right_mm = ULTRA_NO_ECHO_MM;
  s_avoid_turn_dir = 1;
  s_avoid_scan_only = 0U;
  s_avoid_resume_mode = MODE_IDLE;
  s_avoid_resume_dir = 1;
  s_avoid_resume_steer = 0;
  s_obstacle_sample_seen = 0U;
  s_obstacle_count = 0U;
  s_avoid_cooldown = 0U;
  s_avoid_cooldown_since = 0U;

  Ultrasonic_Init();
  Motor_Stop();
}

void Mode_Set(Car_Mode_t mode)
{
  if (mode >= MODE_COUNT)
  {
    return;
  }

  /* 先拆掉旧模式，保证同一时刻只有一个模块碰电机。 */
  if (s_mode == MODE_LINE)
  {
    Line_Stop();
  }
  else if (s_mode == MODE_AVOID)
  {
    Motor_Stop();
  }

  s_mode = mode;
  s_avoid_state = AVOID_IDLE;
  s_avoid_scan_only = 0U;
  s_obstacle_count = 0U;
  s_obstacle_sample_seen = Ultrasonic_GetSampleCount();
  Servo_SetAngle(SERVO_CENTER_ANGLE);

  switch (mode)
  {
    case MODE_IDLE:
      Motor_Stop();
      break;

    case MODE_MANUAL:
      s_dir = 1;
      s_steer = 0;
      break;

    case MODE_LINE:
      Line_Start();
      break;

    case MODE_ARC:
      s_arc_start = HAL_GetTick();
      Motor_Stop();
      break;

    default:
      Motor_Stop();
      break;
  }
}

Car_Mode_t Mode_Get(void)
{
  return s_mode;
}

void Mode_Update(void)
{
  switch (s_mode)
  {
    case MODE_IDLE:
      Motor_Stop();
      break;

    case MODE_MANUAL:
      mode_drive_manual();
      break;

    case MODE_LINE:
      /* Line_Update() 在 main 里统一调用，这里不要重复驱动。 */
      break;

    case MODE_ARC:
      if ((uint32_t)(HAL_GetTick() - s_arc_start) >= MODE_ARC_MS)
      {
        Mode_Set(MODE_IDLE);
        return;
      }
      Motor_Drive(MODE_ARC_SPEED, (int16_t)(s_arc_dir * MODE_ARC_TURN));
      break;

    case MODE_AVOID:
      mode_update_avoid(HAL_GetTick());
      break;

    default:
      Motor_Stop();
      break;
  }

  if (s_mode != MODE_AVOID)
  {
    mode_update_obstacle(HAL_GetTick());
  }
}

void Mode_HandleVoice(Voice_Id_t id)
{
  switch (id)
  {
    case VOICE_WAKE:
      /* 模块自己播“我在”，主控不用做事。 */
      break;

    case VOICE_LINE_ON:
      Mode_Set(MODE_LINE);
      break;

    case VOICE_STOP:
      Mode_Set(MODE_IDLE);
      break;

    case VOICE_FWD:
      Mode_Set(MODE_MANUAL);
      s_dir = 1;
      s_steer = 0;
      break;

    case VOICE_BACK:
      Mode_Set(MODE_MANUAL);
      s_dir = -1;
      s_steer = 0;
      break;

    case VOICE_LEFT:
      s_arc_dir = -1;
      Mode_Set(MODE_ARC);
      break;

    case VOICE_RIGHT:
      s_arc_dir = 1;
      Mode_Set(MODE_ARC);
      break;

    case VOICE_FASTER:
      Mode_SetGear((uint8_t)(s_gear + 1U));
      break;

    case VOICE_SLOWER:
      if (s_gear > 1U)
      {
        Mode_SetGear((uint8_t)(s_gear - 1U));
      }
      break;

    case VOICE_SPEED_RESET:
      Mode_SetGear(MODE_DEFAULT_GEAR);
      break;

    case VOICE_AVOID_ON:
      s_avoid_enabled = 1U;
      s_obstacle_count = 0U;
      s_obstacle_sample_seen = Ultrasonic_GetSampleCount();
      s_avoid_cooldown = 0U;
      if (s_mode != MODE_AVOID)
      {
        mode_start_scan_only(HAL_GetTick());
      }
      break;

    case VOICE_AVOID_OFF:
      s_avoid_enabled = 0U;
      s_obstacle_count = 0U;
      if (s_mode == MODE_AVOID)
      {
        Mode_Set(MODE_IDLE);
      }
      break;

    case VOICE_SPEED_ON:
    case VOICE_SPEED_OFF:
      /* 测速下一步再接。 */
      break;

    default:
      break;
  }
}

void Mode_SetGear(uint8_t gear)
{
  if (gear < 1U)
  {
    gear = 1U;
  }
  if (gear > 9U)
  {
    gear = 9U;
  }
  s_gear = gear;
}

uint8_t Mode_GetGear(void)
{
  return s_gear;
}

int16_t Mode_GetGearSpeed(void)
{
  return mode_gear_speed(s_gear);
}

uint8_t Mode_IsAvoidEnabled(void)
{
  return s_avoid_enabled;
}

uint16_t Mode_GetAvoidLeftMm(void)
{
  return s_avoid_left_mm;
}

uint16_t Mode_GetAvoidRightMm(void)
{
  return s_avoid_right_mm;
}

uint8_t Mode_GetAvoidState(void)
{
  return (uint8_t)s_avoid_state;
}
