#include "mode.h"

#include "main.h"
#include "motor.h"
#include "line.h"

static Car_Mode_t s_mode;
static uint8_t s_gear;
static int8_t s_dir;
static int8_t s_steer;
static int8_t s_arc_dir;
static uint32_t s_arc_start;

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

void Mode_Init(void)
{
  s_mode = MODE_IDLE;
  s_gear = MODE_DEFAULT_GEAR;
  s_dir = 1;
  s_steer = 0;
  s_arc_dir = 0;
  s_arc_start = 0U;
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

  s_mode = mode;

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

    default:
      Motor_Stop();
      break;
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
    case VOICE_AVOID_OFF:
    case VOICE_SPEED_ON:
    case VOICE_SPEED_OFF:
      /* 超声波/测速下一步再接。 */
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
