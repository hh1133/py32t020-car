#include "mode.h"

#include "main.h"
#include "motor.h"
#include "line.h"
#include "ultrasonic.h"
#include "servo.h"

/* 工程 Flash 余量很小；模式调度只在原有 10 ms 节拍运行，启用常规优化。 */
#pragma O2

typedef enum
{
  FOLLOW_DIR_SETTLE = 0,
  FOLLOW_DIR_MEASURE
} follow_dir_phase_t;

typedef enum
{
  FOLLOW_DIST_SETTLE = 0,
  FOLLOW_DIST_ACTIVE
} follow_dist_phase_t;

typedef enum
{
  AVOID_START = 0,
  AVOID_DRIVE,
  AVOID_SCAN_SETTLE,
  AVOID_SCAN_MEASURE,
  AVOID_TURN_OUT,
  AVOID_PASS,
  AVOID_TURN_BACK,
  AVOID_CLEAR_SETTLE,
  AVOID_CLEAR_CHECK,
  AVOID_RETURN_TURN,
  AVOID_RETURN_RUN,
  AVOID_RETURN_STRAIGHTEN,
  AVOID_FIND_LINE
} avoid_state_t;

typedef enum
{
  ORBIT_APPROACH_DRIVE = 0,
  ORBIT_APPROACH_SETTLE,
  ORBIT_APPROACH_CHECK,
  ORBIT_ENTRY_TURN,
  ORBIT_ENTRY_CROSS,
  ORBIT_ENTRY_ALIGN_TURN,
  ORBIT_SIDE,
  ORBIT_CORNER_TURN,
  ORBIT_EXIT_GAP,
  ORBIT_EXIT_TURN,
  ORBIT_EXIT_SETTLE,
  ORBIT_EXIT_DRIVE,
  ORBIT_FAULT
} orbit_state_t;

typedef enum
{
  PARK_FORWARD = 0,
  PARK_REVERSE_SETTLE,
  PARK_REVERSE_ARC,
  PARK_REVERSE_STRAIGHT,
  PARK_HOLD,
  PARK_SPEAK_WAIT,
  PARK_EXIT_FORWARD,
  PARK_EXIT_ARC,
  PARK_EXIT_STRAIGHT
} park_state_t;

typedef struct
{
  uint16_t distance_mm;
  uint8_t valid;
} follow_dir_sample_t;

static Car_Mode_t s_mode;
static uint8_t s_gear;
static int8_t s_dir;
static int8_t s_arc_dir;
static uint32_t s_arc_start;

static follow_dir_phase_t s_fdir_phase;
static follow_dir_sample_t s_fdir_samples[MODE_FOLLOW_DIR_SCAN_POINTS];
static uint8_t s_fdir_pos;
static int8_t s_fdir_scan_dir;
static uint8_t s_fdir_sweep_count;
static uint32_t s_fdir_phase_ms;
static uint32_t s_fdir_sample_before;
static uint8_t s_fdir_driving;
static uint8_t s_fdir_reversing;
static int16_t s_fdir_turn;

static follow_dist_phase_t s_fdist_phase;
static uint32_t s_fdist_phase_ms;
static uint32_t s_fdist_sample_seen;
static uint32_t s_fdist_last_valid_ms;
static uint16_t s_fdist_distance_mm;
static uint8_t s_fdist_have_distance;
static int16_t s_fdist_speed;
static uint8_t s_fdist_prompt_latched;
static uint8_t s_fdist_normal_active;
static uint32_t s_fdist_normal_since_ms;
static uint32_t s_fdist_prompt_last_ms;

static avoid_state_t s_favoid_state;
static uint32_t s_favoid_phase_ms;
static uint32_t s_favoid_sample_seen;
static uint8_t s_favoid_obstacle_count;
static uint8_t s_favoid_scan_index;
static uint16_t s_favoid_left_mm;
static uint16_t s_favoid_right_mm;
static int8_t s_favoid_dir;
static int8_t s_favoid_last_dir;
static uint8_t s_favoid_clear_far_count;

static orbit_state_t s_forbit_state;
static uint32_t s_forbit_phase_ms;
static uint32_t s_forbit_sample_seen;
static uint8_t s_forbit_obstacle_count;
static uint8_t s_forbit_close_count;
static uint8_t s_forbit_approach_check_tries;
static uint8_t s_forbit_corner_count;
static uint8_t s_forbit_leg;
static uint8_t s_forbit_inner_seen;
static uint8_t s_forbit_inner_lost_count;
static uint32_t s_forbit_inner_lost_ms;

static park_state_t s_fpark_state;
static uint32_t s_fpark_phase_ms;

static const uint16_t s_orbit_side_ms[4] =
{
  MODE_ORBIT_SIDE_MS_FIRST,
  MODE_ORBIT_SIDE_MS_SECOND,
  MODE_ORBIT_SIDE_MS_THIRD,
  MODE_ORBIT_SIDE_MS_FOURTH
};

static uint16_t mode_orbit_corner_turn_ms(uint8_t corner_index)
{
  switch (corner_index)
  {
    case 0U:
      return (uint16_t)MODE_ORBIT_CORNER1_TURN_MS;

    case 1U:
      return (uint16_t)MODE_ORBIT_CORNER2_TURN_MS;

    case 2U:
      return (uint16_t)MODE_ORBIT_CORNER3_TURN_MS;

    default:
      return (uint16_t)MODE_ORBIT_CORNER4_TURN_MS;
  }
}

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

  if (s_dir < 0)
  {
    speed = (int16_t)(-speed);
  }

  Motor_Drive(speed, 0);
}

static uint8_t mode_follow_dir_angle(uint8_t pos)
{
  uint16_t offset =
    (uint16_t)pos * (uint16_t)MODE_FOLLOW_DIR_SCAN_STEP_DEG;

#if (MODE_FOLLOW_DIR_SCAN_START_DEG >= MODE_FOLLOW_DIR_SCAN_END_DEG)
  return (uint8_t)((uint16_t)MODE_FOLLOW_DIR_SCAN_START_DEG - offset);
#else
  return (uint8_t)((uint16_t)MODE_FOLLOW_DIR_SCAN_START_DEG + offset);
#endif
}

static int16_t mode_follow_dir_turn(uint8_t angle)
{
  int16_t bearing =
    (int16_t)MODE_FOLLOW_DIR_CENTER_DEG - (int16_t)angle;
  int32_t turn;

#if (MODE_FOLLOW_DIR_BEARING_REVERSE != 0U)
  bearing = (int16_t)(-bearing);
#endif

  if ((bearing >= -(int16_t)MODE_FOLLOW_DIR_TURN_DEADBAND_DEG) &&
      (bearing <= (int16_t)MODE_FOLLOW_DIR_TURN_DEADBAND_DEG))
  {
    return 0;
  }

  turn = (int32_t)bearing * (int32_t)MODE_FOLLOW_DIR_TURN_PER_DEG;
  if (turn > (int32_t)MODE_FOLLOW_DIR_TURN_MAX)
  {
    turn = (int32_t)MODE_FOLLOW_DIR_TURN_MAX;
  }
  else if (turn < -(int32_t)MODE_FOLLOW_DIR_TURN_MAX)
  {
    turn = -(int32_t)MODE_FOLLOW_DIR_TURN_MAX;
  }

  return (int16_t)turn;
}

static void mode_follow_dir_apply_drive(void)
{
  if (s_fdir_reversing != 0U)
  {
    Motor_Drive(-(int16_t)MODE_FOLLOW_DIR_REVERSE_SPEED, 0);
  }
  else if (s_fdir_driving == 0U)
  {
    Motor_Stop();
  }
  else
  {
    Motor_Drive((int16_t)MODE_FOLLOW_DIR_BASE_SPEED, s_fdir_turn);
  }
}

static void mode_follow_dir_stop(void)
{
  s_fdir_driving = 0U;
  s_fdir_reversing = 0U;
  s_fdir_turn = 0;

  Motor_Stop();
  Servo_Center();
}

static void mode_follow_dir_finish_sweep(void)
{
  uint8_t i;
  uint8_t found = 0U;
  uint8_t best_pos = 0U;
  uint16_t best_mm = 0U;
  uint16_t distance_mm;

  for (i = 0U; i < MODE_FOLLOW_DIR_SCAN_POINTS; i++)
  {
    distance_mm = s_fdir_samples[i].distance_mm;
    if ((s_fdir_samples[i].valid != 0U) &&
        (distance_mm >= MODE_FOLLOW_DIR_TARGET_MIN_MM) &&
        (distance_mm <= MODE_FOLLOW_DIR_TARGET_MAX_MM))
    {
      if ((found == 0U) || (distance_mm < best_mm))
      {
        found = 1U;
        best_pos = i;
        best_mm = distance_mm;
      }
    }
  }

  if (found == 0U)
  {
    s_fdir_driving = 0U;
    s_fdir_reversing = 0U;
    s_fdir_turn = 0;
    return;
  }

  /* 5～10 cm 果断后退；一旦触发，要退到 15 cm 以上才解除。 */
  if (best_mm <= MODE_FOLLOW_DIR_REVERSE_AT_MM)
  {
    s_fdir_reversing = 1U;
    s_fdir_driving = 0U;
  }
  else if ((s_fdir_reversing != 0U) &&
           (best_mm >= MODE_FOLLOW_DIR_REVERSE_UNTIL_MM))
  {
    s_fdir_reversing = 0U;
  }

  if (s_fdir_reversing != 0U)
  {
    s_fdir_turn = 0;
    return;
  }

  /*
   * 回差为 15～20 cm：低于 15 cm 停车，回到 20 cm 以上恢复。
   * 处于行进状态时允许连续跟随；低于 15 cm 就停车，不后退。
   */
  if (s_fdir_driving == 0U)
  {
    if (best_mm >= MODE_FOLLOW_DIR_RESUME_ABOVE_MM)
    {
      s_fdir_driving = 1U;
    }
  }
  else if (best_mm < MODE_FOLLOW_DIR_STOP_BELOW_MM)
  {
    s_fdir_driving = 0U;
  }

  s_fdir_turn = mode_follow_dir_turn(mode_follow_dir_angle(best_pos));
}

static void mode_follow_dir_begin_step(uint32_t now)
{
  Servo_SetAngle(mode_follow_dir_angle(s_fdir_pos));
  s_fdir_phase = FOLLOW_DIR_SETTLE;
  s_fdir_phase_ms = now;
}

static void mode_follow_dir_advance(void)
{
  if ((s_fdir_pos == (uint8_t)(MODE_FOLLOW_DIR_SCAN_POINTS - 1U)) &&
      (s_fdir_scan_dir > 0))
  {
    /* 到右端后掉头，下一个采样仍取右端，再向左扫。 */
    s_fdir_scan_dir = -1;
  }
  else if ((s_fdir_pos == 0U) && (s_fdir_scan_dir < 0))
  {
    /* 到左端后掉头，下一个采样仍取左端，再向右扫。 */
    s_fdir_scan_dir = 1;
  }
  else
  {
    s_fdir_pos = (uint8_t)((int16_t)s_fdir_pos +
                           (int16_t)s_fdir_scan_dir);
  }
}

static void mode_follow_dir_record(uint8_t valid, uint16_t distance_mm,
                                   uint32_t now)
{
  s_fdir_samples[s_fdir_pos].valid = valid;
  s_fdir_samples[s_fdir_pos].distance_mm = distance_mm;
  s_fdir_sweep_count++;

  mode_follow_dir_advance();

  if (s_fdir_sweep_count >= MODE_FOLLOW_DIR_SCAN_POINTS)
  {
    s_fdir_sweep_count = 0U;
    mode_follow_dir_finish_sweep();
  }

  mode_follow_dir_begin_step(now);
}

static void mode_follow_dir_start(uint32_t now)
{
  uint8_t i;

  for (i = 0U; i < MODE_FOLLOW_DIR_SCAN_POINTS; i++)
  {
    s_fdir_samples[i].valid = 0U;
    s_fdir_samples[i].distance_mm = ULTRA_NO_ECHO_MM;
  }

  s_fdir_driving = 0U;
  s_fdir_reversing = 0U;
  s_fdir_turn = 0;
  s_fdir_pos = 0U;
  s_fdir_scan_dir = 1;
  s_fdir_sweep_count = 0U;
  s_fdir_sample_before = Ultrasonic_GetSampleCount();

  Motor_Stop();
  mode_follow_dir_begin_step(now);
}

static void mode_follow_dir_update(uint32_t now)
{
  uint8_t valid;
  uint16_t distance_mm;

  if (s_fdir_phase == FOLLOW_DIR_SETTLE)
  {
    if ((uint32_t)(now - s_fdir_phase_ms) >=
        MODE_FOLLOW_DIR_SETTLE_MS)
    {
      s_fdir_sample_before = Ultrasonic_GetSampleCount();
      if (Ultrasonic_Request() != 0U)
      {
        s_fdir_phase = FOLLOW_DIR_MEASURE;
        s_fdir_phase_ms = now;
      }
    }
  }
  else
  {
    if (Ultrasonic_GetSampleCount() != s_fdir_sample_before)
    {
      valid = Ultrasonic_IsValid();
      distance_mm = Ultrasonic_GetDistanceMm();
      mode_follow_dir_record(valid, distance_mm, now);
    }
    else if ((uint32_t)(now - s_fdir_phase_ms) >=
             MODE_FOLLOW_DIR_SAMPLE_TIMEOUT_MS)
    {
      /* 正常应由超声波模块在 40 ms 内结束；这里兜底，防止状态卡死。 */
      mode_follow_dir_record(0U, ULTRA_NO_ECHO_MM, now);
    }
  }

  mode_follow_dir_apply_drive();
}

static int16_t mode_follow_dist_speed(uint16_t distance_mm)
{
  int32_t error_mm =
    (int32_t)distance_mm - (int32_t)MODE_FOLLOW_DIST_TARGET_MM;
  int32_t speed;
  int32_t extra_mm;

  if (error_mm > (int32_t)MODE_FOLLOW_DIST_DEADBAND_MM)
  {
    /* 50 cm 内用正常速度；超过 50 cm 后随距离逐步提速。 */
    if (distance_mm <= MODE_FOLLOW_DIST_NORMAL_FROM_MM)
    {
      return (int16_t)MODE_FOLLOW_DIST_NORMAL_SPEED;
    }

    extra_mm =
      (int32_t)distance_mm - (int32_t)MODE_FOLLOW_DIST_NORMAL_FROM_MM;
    if (extra_mm >= (int32_t)MODE_FOLLOW_DIST_RAMP_MM)
    {
      return (int16_t)MODE_FOLLOW_DIST_FAST_SPEED;
    }

    speed = (int32_t)MODE_FOLLOW_DIST_NORMAL_SPEED +
            (extra_mm *
             ((int32_t)MODE_FOLLOW_DIST_FAST_SPEED -
              (int32_t)MODE_FOLLOW_DIST_NORMAL_SPEED)) /
              (int32_t)MODE_FOLLOW_DIST_RAMP_MM;
    return (int16_t)speed;
  }

  if (error_mm < -(int32_t)MODE_FOLLOW_DIST_DEADBAND_MM)
  {
    /* 比 27 cm 更近：后退让开，越近退得越快。 */
    speed = (int32_t)MODE_FOLLOW_DIST_REVERSE_MIN_SPEED +
            (((int32_t)MODE_FOLLOW_DIST_TARGET_MM -
              (int32_t)MODE_FOLLOW_DIST_DEADBAND_MM) -
             (int32_t)distance_mm) / 2;
    if (speed > (int32_t)MODE_FOLLOW_DIST_REVERSE_MAX_SPEED)
    {
      speed = (int32_t)MODE_FOLLOW_DIST_REVERSE_MAX_SPEED;
    }
    return (int16_t)(-speed);
  }

  return 0;
}

static void mode_follow_dist_apply_drive(void)
{
  if ((s_fdist_have_distance == 0U) || (s_fdist_speed == 0))
  {
    Motor_Stop();
  }
  else
  {
    Motor_Drive(s_fdist_speed, 0);
  }
}

static void mode_follow_dist_update_prompt(uint32_t now)
{
  if (s_fdist_speed > (int16_t)MODE_FOLLOW_DIST_NORMAL_SPEED)
  {
    s_fdist_normal_active = 0U;

    if ((s_fdist_prompt_latched == 0U) &&
        ((uint32_t)(now - s_fdist_prompt_last_ms) >=
         MODE_FOLLOW_DIST_PROMPT_MIN_INTERVAL_MS))
    {
      Voice_SpeakFollowFast();
      s_fdist_prompt_latched = 1U;
      s_fdist_prompt_last_ms = now;
    }
    return;
  }

  if (s_fdist_prompt_latched != 0U)
  {
    if (s_fdist_normal_active == 0U)
    {
      s_fdist_normal_active = 1U;
      s_fdist_normal_since_ms = now;
    }
    else if (((uint32_t)(now - s_fdist_normal_since_ms) >=
              MODE_FOLLOW_DIST_PROMPT_NORMAL_MS) &&
             ((uint32_t)(now - s_fdist_prompt_last_ms) >=
              MODE_FOLLOW_DIST_PROMPT_MIN_INTERVAL_MS))
    {
      s_fdist_prompt_latched = 0U;
      s_fdist_normal_active = 0U;
    }
  }
}

static void mode_follow_dist_stop(void)
{
  s_fdist_have_distance = 0U;
  s_fdist_speed = 0;
  Motor_Stop();
}

static void mode_follow_dist_handle_sample(uint8_t valid,
                                           uint16_t distance_mm,
                                           uint32_t now)
{
  uint16_t delta_mm;

  if (valid == 0U)
  {
    /*
     * 回波突然消失时不能沿用上一次的前进命令，尤其在目标贴近时。
     * 先停车；短暂丢波后回波恢复会直接续跟，超过 LOST_MS 才清滤波。
     */
    s_fdist_speed = 0;
    return;
  }

  if ((distance_mm < MODE_FOLLOW_DIST_MIN_MM) ||
      (distance_mm > MODE_FOLLOW_DIST_MAX_MM))
  {
    /* 超过上限或近到盲区：不继续追，立即停车等待下一帧。 */
    s_fdist_have_distance = 0U;
    s_fdist_speed = 0;
    return;
  }

  if (s_fdist_have_distance == 0U)
  {
    s_fdist_distance_mm = distance_mm;
  }
  else
  {
    delta_mm = (distance_mm > s_fdist_distance_mm)
               ? (uint16_t)(distance_mm - s_fdist_distance_mm)
               : (uint16_t)(s_fdist_distance_mm - distance_mm);

    /*
     * 目标靠近时立即采用更小的距离，避免滤波滞后导致贴近了还继续前进；
     * 目标拉开时仍做平滑，变化超过 50 cm 时直接跟随新值。
     */
    if ((distance_mm < s_fdist_distance_mm) || (delta_mm > 500U))
    {
      s_fdist_distance_mm = distance_mm;
    }
    else
    {
      s_fdist_distance_mm =
        (uint16_t)(((uint32_t)s_fdist_distance_mm * 3U + distance_mm) / 4U);
    }
  }

  s_fdist_have_distance = 1U;
  s_fdist_last_valid_ms = now;
  s_fdist_speed = mode_follow_dist_speed(s_fdist_distance_mm);
}

static void mode_follow_dist_start(uint32_t now)
{
  s_fdist_phase = FOLLOW_DIST_SETTLE;
  s_fdist_phase_ms = now;
  s_fdist_sample_seen = Ultrasonic_GetSampleCount();
  s_fdist_last_valid_ms = now;
  s_fdist_distance_mm = ULTRA_NO_ECHO_MM;
  s_fdist_have_distance = 0U;
  s_fdist_speed = 0;
  s_fdist_prompt_latched = 0U;
  s_fdist_normal_active = 0U;
  s_fdist_normal_since_ms = now;
  s_fdist_prompt_last_ms =
    now - MODE_FOLLOW_DIST_PROMPT_MIN_INTERVAL_MS;

  Motor_Stop();
  Servo_Center();
}

static void mode_follow_dist_update(uint32_t now)
{
  if (s_fdist_phase == FOLLOW_DIST_SETTLE)
  {
    if ((uint32_t)(now - s_fdist_phase_ms) >=
        MODE_FOLLOW_DIST_SETTLE_MS)
    {
      /* 丢掉进入本模式前可能还在途的旧回波，再开始主动测距。 */
      s_fdist_sample_seen = Ultrasonic_GetSampleCount();
      s_fdist_last_valid_ms = now;
      s_fdist_phase = FOLLOW_DIST_ACTIVE;
    }
    mode_follow_dist_apply_drive();
    return;
  }

  if (Ultrasonic_GetSampleCount() != s_fdist_sample_seen)
  {
    s_fdist_sample_seen = Ultrasonic_GetSampleCount();
    mode_follow_dist_handle_sample(Ultrasonic_IsValid(),
                                   Ultrasonic_GetDistanceMm(), now);
  }

  if ((s_fdist_have_distance != 0U) &&
      ((uint32_t)(now - s_fdist_last_valid_ms) >=
       MODE_FOLLOW_DIST_LOST_MS))
  {
    s_fdist_have_distance = 0U;
    s_fdist_speed = 0;
  }

  mode_follow_dist_apply_drive();
  mode_follow_dist_update_prompt(now);
  (void)Ultrasonic_Request();
}

static uint8_t mode_avoid_scan_angle(uint8_t index)
{
  return (index == 0U) ? (uint8_t)MODE_AVOID_SCAN_LEFT_DEG
                       : (uint8_t)MODE_AVOID_SCAN_RIGHT_DEG;
}

static void mode_avoid_resume_drive(uint32_t now)
{
  s_favoid_state = AVOID_DRIVE;
  s_favoid_phase_ms = now;
  s_favoid_sample_seen = Ultrasonic_GetSampleCount();
  s_favoid_obstacle_count = 0U;
}

static void mode_avoid_begin_clear_check(uint32_t now)
{
  /*
   * 向左绕完后纸箱在右边，应看右侧；向右绕则看左侧。
   * 先停稳舵机，再慢速直行并观察纸箱何时离开内侧视野。
   */
  Servo_SetAngle((s_favoid_dir < 0)
                 ? (uint8_t)MODE_AVOID_SCAN_RIGHT_DEG
                 : (uint8_t)MODE_AVOID_SCAN_LEFT_DEG);
  Motor_Stop();
  s_favoid_clear_far_count = 0U;
  s_favoid_sample_seen = Ultrasonic_GetSampleCount();
  s_favoid_state = AVOID_CLEAR_SETTLE;
  s_favoid_phase_ms = now;
}

static void mode_avoid_begin_return(uint32_t now)
{
  Servo_Center();

  /* 循迹中避障去主动找黑线；独立避障保持原来的小角度回摆。 */
  s_favoid_state = (s_mode == MODE_LINE_AVOID)
                   ? AVOID_FIND_LINE : AVOID_RETURN_TURN;

  s_favoid_phase_ms = now;
}

static void mode_avoid_choose_side(uint32_t now)
{
  int32_t left = (int32_t)s_favoid_left_mm;
  int32_t right = (int32_t)s_favoid_right_mm;

  if (left > (right + (int32_t)MODE_AVOID_SIDE_MARGIN_MM))
  {
    s_favoid_dir = -1;
  }
  else if (right > (left + (int32_t)MODE_AVOID_SIDE_MARGIN_MM))
  {
    s_favoid_dir = 1;
  }
  else
  {
    /* 两侧差不多空时左右交替，避免每次都被同一个边缘卡住。 */
    s_favoid_dir = (s_favoid_last_dir >= 0) ? -1 : 1;
  }

  s_favoid_last_dir = s_favoid_dir;
  Servo_Center();
  s_favoid_state = AVOID_TURN_OUT;
  s_favoid_phase_ms = now;
}

static void mode_avoid_begin_scan(uint32_t now)
{
  s_favoid_obstacle_count = 0U;
  s_favoid_scan_index = 0U;
  s_favoid_left_mm = MODE_AVOID_OPEN_MM;
  s_favoid_right_mm = MODE_AVOID_OPEN_MM;

  Motor_Stop();
  Servo_SetAngle(mode_avoid_scan_angle(0U));
  s_favoid_state = AVOID_SCAN_SETTLE;
  s_favoid_phase_ms = now;
}

static void mode_avoid_finish_sample(uint8_t valid, uint16_t distance_mm,
                                     uint32_t now)
{
  uint16_t result_mm = MODE_AVOID_OPEN_MM;

  if ((valid != 0U) && (distance_mm < MODE_AVOID_OPEN_MM))
  {
    result_mm = distance_mm;
  }

  if (s_favoid_scan_index == 0U)
  {
    s_favoid_left_mm = result_mm;
    s_favoid_scan_index = 1U;
    Servo_SetAngle(mode_avoid_scan_angle(1U));
    s_favoid_state = AVOID_SCAN_SETTLE;
    s_favoid_phase_ms = now;
  }
  else
  {
    s_favoid_right_mm = result_mm;
    mode_avoid_choose_side(now);
  }
}

static void mode_avoid_start(uint32_t now)
{
  s_favoid_state = AVOID_START;
  s_favoid_phase_ms = now;
  s_favoid_sample_seen = Ultrasonic_GetSampleCount();
  s_favoid_obstacle_count = 0U;
  s_favoid_scan_index = 0U;
  s_favoid_left_mm = MODE_AVOID_OPEN_MM;
  s_favoid_right_mm = MODE_AVOID_OPEN_MM;
  s_favoid_dir = 1;
  s_favoid_last_dir = 1;
  s_favoid_clear_far_count = 0U;

  Motor_Stop();
  Servo_Center();
}

static void mode_avoid_stop(void)
{
  s_favoid_state = AVOID_START;
  s_favoid_phase_ms = 0U;
  s_favoid_sample_seen = 0U;
  s_favoid_obstacle_count = 0U;
  s_favoid_scan_index = 0U;
  s_favoid_dir = 1;
  s_favoid_last_dir = 1;
  s_favoid_clear_far_count = 0U;

  Motor_Stop();
  Servo_Center();
}

static void mode_avoid_update(uint32_t now)
{
  uint8_t valid;
  uint16_t distance_mm;

  switch (s_favoid_state)
  {
    case AVOID_START:
      Motor_Stop();
      if ((uint32_t)(now - s_favoid_phase_ms) >= MODE_AVOID_SETTLE_MS)
      {
        mode_avoid_resume_drive(now);
      }
      break;

    case AVOID_DRIVE:
      /*
       * 独立避障照常直行接近。循迹避障也复用本状态监测前方，但不驱动
       * 电机，正常跟线仍由后面的 Line_Update() 独占控制。
       */
      if (s_mode != MODE_LINE_AVOID)
      {
        Motor_Drive((int16_t)MODE_AVOID_DRIVE_SPEED, 0);
      }

      if (Ultrasonic_GetSampleCount() != s_favoid_sample_seen)
      {
        s_favoid_sample_seen = Ultrasonic_GetSampleCount();
        valid = Ultrasonic_IsValid();
        distance_mm = Ultrasonic_GetDistanceMm();

        if ((valid != 0U) &&
            (distance_mm <= MODE_AVOID_TRIGGER_MM))
        {
          if (s_favoid_obstacle_count < 0xFFU)
          {
            s_favoid_obstacle_count++;
          }
        }
        else
        {
          s_favoid_obstacle_count = 0U;
        }

        if (s_favoid_obstacle_count >= MODE_AVOID_CONFIRM_SAMPLES)
        {
          if (s_mode == MODE_LINE_AVOID)
          {
            /* 避障期间黑线仍由 Line_Update() 采样，只是不驱动电机。 */
            Line_PauseDrive();
          }
          mode_avoid_begin_scan(now);
          break;
        }
      }
      (void)Ultrasonic_Request();
      break;

    case AVOID_SCAN_SETTLE:
      Motor_Stop();
      if ((uint32_t)(now - s_favoid_phase_ms) >= MODE_AVOID_SETTLE_MS)
      {
        s_favoid_sample_seen = Ultrasonic_GetSampleCount();
        if (Ultrasonic_Request() != 0U)
        {
          s_favoid_state = AVOID_SCAN_MEASURE;
          s_favoid_phase_ms = now;
        }
      }
      break;

    case AVOID_SCAN_MEASURE:
      Motor_Stop();
      if (Ultrasonic_GetSampleCount() != s_favoid_sample_seen)
      {
        s_favoid_sample_seen = Ultrasonic_GetSampleCount();
        mode_avoid_finish_sample(Ultrasonic_IsValid(),
                                 Ultrasonic_GetDistanceMm(), now);
      }
      else if ((uint32_t)(now - s_favoid_phase_ms) >=
               MODE_AVOID_SAMPLE_TIMEOUT_MS)
      {
        mode_avoid_finish_sample(0U, ULTRA_NO_ECHO_MM, now);
      }
      break;

    case AVOID_TURN_OUT:
      /*
       * 两个轮子都向前，只靠差速转弯；比单轮反转的原地转更不容易卡住，
       * 也能让“转出去”和后面的“转回来”更明显。
       */
      Motor_Drive((int16_t)MODE_AVOID_TURN_SPEED,
                  (int16_t)(s_favoid_dir * MODE_AVOID_TURN_RATE));
      if ((uint32_t)(now - s_favoid_phase_ms) >= MODE_AVOID_TURN_MS)
      {
        s_favoid_state = AVOID_PASS;
        s_favoid_phase_ms = now;
        s_favoid_sample_seen = Ultrasonic_GetSampleCount();
        s_favoid_clear_far_count = 0U;

        /* 向左绕出时纸箱在右侧；向右绕出时纸箱在左侧。 */
        Servo_SetAngle((s_favoid_dir < 0)
                       ? (uint8_t)MODE_AVOID_SCAN_RIGHT_DEG
                       : (uint8_t)MODE_AVOID_SCAN_LEFT_DEG);
      }
      break;

    case AVOID_PASS:
      Motor_Drive((int16_t)MODE_AVOID_PASS_SPEED, 0);

      /* 先让舵机在朝向纸箱内侧的位置停稳，再开始采信测距。 */
      if ((uint32_t)(now - s_favoid_phase_ms) < MODE_AVOID_SETTLE_MS)
      {
        break;
      }

      if (Ultrasonic_GetSampleCount() != s_favoid_sample_seen)
      {
        s_favoid_sample_seen = Ultrasonic_GetSampleCount();

        if ((Ultrasonic_IsValid() != 0U) &&
            (Ultrasonic_GetDistanceMm() <= MODE_AVOID_INNER_NEAR_MM))
        {
          /* 内侧仍能看到近处纸箱，不能转回。 */
          s_favoid_clear_far_count = 0U;
        }
        else
        {
          s_favoid_clear_far_count++;
        }
      }

      if ((((uint32_t)(now - s_favoid_phase_ms) >=
            MODE_AVOID_PASS_MIN_MS) &&
           (s_favoid_clear_far_count >=
            MODE_AVOID_CLEAR_CONFIRM_SAMPLES)) ||
          ((uint32_t)(now - s_favoid_phase_ms) >=
           MODE_AVOID_PASS_MS))
      {
        s_favoid_state = AVOID_TURN_BACK;
        s_favoid_phase_ms = now;
      }
      else
      {
        (void)Ultrasonic_Request();
      }
      break;

    case AVOID_TURN_BACK:
      /* 必须执行的另一侧弧线转弯，把车头转回与原来大致平行的方向。 */
      Motor_Drive((int16_t)MODE_AVOID_TURN_SPEED,
                  (int16_t)(-s_favoid_dir * MODE_AVOID_TURN_RATE));
      if ((uint32_t)(now - s_favoid_phase_ms) >= MODE_AVOID_TURN_MS)
      {
        mode_avoid_begin_clear_check(now);
      }
      break;

    case AVOID_CLEAR_SETTLE:
      Motor_Stop();
      if ((uint32_t)(now - s_favoid_phase_ms) >= MODE_AVOID_SETTLE_MS)
      {
        s_favoid_sample_seen = Ultrasonic_GetSampleCount();
        s_favoid_clear_far_count = 0U;
        s_favoid_state = AVOID_CLEAR_CHECK;
        s_favoid_phase_ms = now;
      }
      break;

    case AVOID_CLEAR_CHECK:
      Motor_Drive((int16_t)MODE_AVOID_CLEAR_SPEED, 0);

      if (Ultrasonic_GetSampleCount() != s_favoid_sample_seen)
      {
        s_favoid_sample_seen = Ultrasonic_GetSampleCount();
        valid = Ultrasonic_IsValid();
        distance_mm = Ultrasonic_GetDistanceMm();

        if ((valid != 0U) && (distance_mm <= MODE_AVOID_INNER_NEAR_MM))
        {
          s_favoid_clear_far_count = 0U;
        }
        else if (s_favoid_clear_far_count < 0xFFU)
        {
          s_favoid_clear_far_count++;
        }
      }

      if ((((uint32_t)(now - s_favoid_phase_ms) >=
            MODE_AVOID_CLEAR_MIN_MS) &&
           (s_favoid_clear_far_count >=
            MODE_AVOID_CLEAR_CONFIRM_SAMPLES)) ||
          ((uint32_t)(now - s_favoid_phase_ms) >=
           MODE_AVOID_CLEAR_MAX_MS))
      {
        mode_avoid_begin_return(now);
      }
      else
      {
        (void)Ultrasonic_Request();
      }
      break;

    case AVOID_RETURN_TURN:
      /* 向原车道小角度转回。 */
      Motor_Drive((int16_t)MODE_AVOID_TURN_SPEED,
                  (int16_t)(-s_favoid_dir * MODE_AVOID_TURN_RATE));
      if ((uint32_t)(now - s_favoid_phase_ms) >=
          MODE_AVOID_RETURN_TURN_MS)
      {
        s_favoid_state = AVOID_RETURN_RUN;
        s_favoid_phase_ms = now;
      }
      break;

    case AVOID_RETURN_RUN:
      Motor_Drive((int16_t)MODE_AVOID_RETURN_SPEED, 0);
      if ((uint32_t)(now - s_favoid_phase_ms) >=
          MODE_AVOID_RETURN_RUN_MS)
      {
        s_favoid_state = AVOID_RETURN_STRAIGHTEN;
        s_favoid_phase_ms = now;
      }
      break;

    case AVOID_RETURN_STRAIGHTEN:
      /* 与回摆相同的时长反向转回，恢复直线行驶。 */
      Motor_Drive((int16_t)MODE_AVOID_TURN_SPEED,
                  (int16_t)(s_favoid_dir * MODE_AVOID_TURN_RATE));
      if ((uint32_t)(now - s_favoid_phase_ms) >=
          MODE_AVOID_RETURN_TURN_MS)
      {
        mode_avoid_resume_drive(now);
      }
      break;

    case AVOID_FIND_LINE:
      /*
       * 只由 MODE_LINE_AVOID 进入。避障时偏到纸箱外侧，原黑线就在
       * 绕行方向的反侧；低速朝 -s_favoid_dir 画弧，横越原线时四路
       * 红外会重新看到黑色。Line_Update() 在暂停驱动期间仍持续采样，
       * 所以这里读到的是去抖后的最新状态。
       */
      if (Line_GetState() != LINE_LOST)
      {
        /* 保持避障辅助已开启；回到正常循迹后继续监测下一个障碍。 */
        mode_avoid_resume_drive(now);
        Line_ResumeDrive();
        break;
      }

      if ((uint32_t)(now - s_favoid_phase_ms) >=
          MODE_LINE_AVOID_FIND_TIMEOUT_MS)
      {
        /* 找不到线时不能继续盲跑；切回空闲，由驾驶员重新摆车。 */
        Line_Stop();
        s_mode = MODE_IDLE;
        break;
      }

      Motor_Drive((int16_t)MODE_LINE_AVOID_SEARCH_SPEED,
                  (int16_t)(-s_favoid_dir *
                            MODE_LINE_AVOID_SEARCH_TURN_RATE));
      break;

    default:
      s_favoid_state = AVOID_START;
      s_favoid_phase_ms = now;
      Motor_Stop();
      break;
  }
}

static void mode_orbit_stop(void)
{
  s_forbit_state = ORBIT_APPROACH_DRIVE;
  s_forbit_phase_ms = 0U;
  s_forbit_sample_seen = 0U;
  s_forbit_obstacle_count = 0U;
  s_forbit_close_count = 0U;
  s_forbit_approach_check_tries = 0U;
  s_forbit_corner_count = 0U;
  s_forbit_leg = 0U;
  s_forbit_inner_seen = 0U;
  s_forbit_inner_lost_count = 0U;
  s_forbit_inner_lost_ms = 0U;

  s_fpark_state = PARK_FORWARD;
  s_fpark_phase_ms = 0U;
  s_forbit_inner_seen = 0U;
  s_forbit_inner_lost_count = 0U;
  s_forbit_inner_lost_ms = 0U;

  Motor_Stop();
  Servo_Center();
}

static void mode_orbit_start(uint32_t now)
{
  mode_orbit_stop();
  s_forbit_state = ORBIT_APPROACH_DRIVE;
  s_forbit_phase_ms = now;
  s_forbit_sample_seen = Ultrasonic_GetSampleCount();
}

static void mode_orbit_fault(uint32_t now)
{
  s_forbit_state = ORBIT_FAULT;
  s_forbit_phase_ms = now;
  s_forbit_obstacle_count = 0U;
  s_forbit_close_count = 0U;

  Motor_Stop();
  Servo_Center();
}

static void mode_orbit_begin_side(uint8_t leg, uint32_t now)
{
  if (leg >= 4U)
  {
    leg = 3U;
  }

  s_forbit_state = ORBIT_SIDE;
  s_forbit_phase_ms = now;
  s_forbit_leg = leg;
  s_forbit_sample_seen = Ultrasonic_GetSampleCount();
  s_forbit_close_count = 0U;
  s_forbit_inner_seen = 0U;
  s_forbit_inner_lost_count = 0U;
  s_forbit_inner_lost_ms = 0U;

  Servo_SetAngle((uint8_t)MODE_ORBIT_INNER_LEFT_DEG);
  Motor_Stop();
}

static void mode_orbit_begin_corner(uint32_t now)
{
  s_forbit_state = ORBIT_CORNER_TURN;
  s_forbit_phase_ms = now;
  s_forbit_close_count = 0U;

  Servo_SetAngle((uint8_t)MODE_ORBIT_INNER_LEFT_DEG);
}

static void mode_orbit_begin_exit(uint32_t now)
{
  s_forbit_state = ORBIT_EXIT_TURN;
  s_forbit_phase_ms = now;
  s_forbit_close_count = 0U;

  Motor_Stop();
  Servo_Center();
}

static void mode_orbit_begin_exit_gap(uint32_t now)
{
  s_forbit_state = ORBIT_EXIT_GAP;
  s_forbit_phase_ms = now;
  s_forbit_sample_seen = Ultrasonic_GetSampleCount();
  s_forbit_close_count = 0U;

  Motor_Stop();
}

static void mode_orbit_finish_approach_check(uint8_t valid,
                                             uint16_t distance_mm,
                                             uint32_t now)
{
  if ((valid != 0U) &&
      (distance_mm < (uint16_t)MODE_ORBIT_ENTRY_SAFE_MIN_MM))
  {
    mode_orbit_fault(now);
    return;
  }

  if ((valid != 0U) &&
      (distance_mm <= (uint16_t)MODE_ORBIT_ENTRY_MAX_MM))
  {
    s_forbit_approach_check_tries = 0U;
    s_forbit_corner_count = 0U;
    s_forbit_state = ORBIT_ENTRY_TURN;
    s_forbit_phase_ms = now;
    Servo_SetAngle((uint8_t)MODE_ORBIT_INNER_LEFT_DEG);
    return;
  }

  if ((uint8_t)(s_forbit_approach_check_tries + 1U) >=
      MODE_ORBIT_APPROACH_CHECK_TRIES)
  {
    mode_orbit_fault(now);
    return;
  }

  s_forbit_approach_check_tries++;
  s_forbit_state = ORBIT_APPROACH_SETTLE;
  s_forbit_phase_ms = now;
  s_forbit_sample_seen = Ultrasonic_GetSampleCount();
}

static void mode_orbit_finish_corner(uint32_t now)
{
  if (s_forbit_corner_count < 4U)
  {
    s_forbit_corner_count++;
  }

  if (s_forbit_corner_count >= 4U)
  {
    mode_orbit_begin_exit_gap(now);
  }
  else
  {
    mode_orbit_begin_side(s_forbit_corner_count, now);
  }
}

static void mode_orbit_update(uint32_t now)
{
  uint8_t valid;
  uint16_t distance_mm;

  switch (s_forbit_state)
  {
    case ORBIT_APPROACH_DRIVE:
      if ((uint32_t)(now - s_forbit_phase_ms) >=
          MODE_ORBIT_APPROACH_MAX_MS)
      {
        mode_orbit_fault(now);
        break;
      }

      Motor_Drive((int16_t)MODE_ORBIT_APPROACH_SPEED, 0);

      if (Ultrasonic_GetSampleCount() != s_forbit_sample_seen)
      {
        s_forbit_sample_seen = Ultrasonic_GetSampleCount();
        valid = Ultrasonic_IsValid();
        distance_mm = Ultrasonic_GetDistanceMm();

        if ((valid != 0U) &&
            (distance_mm <= (uint16_t)MODE_ORBIT_ENTRY_SAFE_MIN_MM))
        {
          if (s_forbit_close_count < 0xFFU)
          {
            s_forbit_close_count++;
          }
        }
        else
        {
          s_forbit_close_count = 0U;
        }

        if ((valid != 0U) &&
            (distance_mm >= (uint16_t)MODE_ORBIT_ENTRY_SAFE_MIN_MM) &&
            (distance_mm <= (uint16_t)MODE_ORBIT_APPROACH_TRIGGER_MM))
        {
          if (s_forbit_obstacle_count < 0xFFU)
          {
            s_forbit_obstacle_count++;
          }
        }
        else
        {
          s_forbit_obstacle_count = 0U;
        }

        if (s_forbit_close_count >=
            MODE_ORBIT_APPROACH_CONFIRM_SAMPLES)
        {
          mode_orbit_fault(now);
          break;
        }

        if (s_forbit_obstacle_count >=
            MODE_ORBIT_APPROACH_CONFIRM_SAMPLES)
        {
          Motor_Stop();
          s_forbit_state = ORBIT_APPROACH_SETTLE;
          s_forbit_phase_ms = now;
          s_forbit_sample_seen = Ultrasonic_GetSampleCount();
          break;
        }
      }

      (void)Ultrasonic_Request();
      break;

    case ORBIT_APPROACH_SETTLE:
      Motor_Stop();
      if ((uint32_t)(now - s_forbit_phase_ms) >=
          MODE_ORBIT_SETTLE_MS)
      {
        s_forbit_sample_seen = Ultrasonic_GetSampleCount();
        if (Ultrasonic_Request() != 0U)
        {
          s_forbit_state = ORBIT_APPROACH_CHECK;
          s_forbit_phase_ms = now;
        }
      }
      break;

    case ORBIT_APPROACH_CHECK:
      Motor_Stop();
      if (Ultrasonic_GetSampleCount() != s_forbit_sample_seen)
      {
        s_forbit_sample_seen = Ultrasonic_GetSampleCount();
        mode_orbit_finish_approach_check(Ultrasonic_IsValid(),
                                         Ultrasonic_GetDistanceMm(), now);
      }
      else if ((uint32_t)(now - s_forbit_phase_ms) >=
               MODE_ORBIT_SAMPLE_TIMEOUT_MS)
      {
        mode_orbit_finish_approach_check(0U, ULTRA_NO_ECHO_MM, now);
      }
      break;

    case ORBIT_ENTRY_TURN:
      Motor_Drive((int16_t)MODE_ORBIT_TURN_SPEED,
                  (int16_t)MODE_ORBIT_TURN_RATE);
      if ((uint32_t)(now - s_forbit_phase_ms) >=
          MODE_ORBIT_ENTRY_TURN_MS)
      {
        Motor_Stop();
        s_forbit_state = ORBIT_ENTRY_CROSS;
        s_forbit_phase_ms = now;
      }
      break;

    case ORBIT_ENTRY_CROSS:
      Motor_Drive((int16_t)MODE_ORBIT_SIDE_SPEED, 0);
      if ((uint32_t)(now - s_forbit_phase_ms) >=
          MODE_ORBIT_ENTRY_CROSS_MS)
      {
        Motor_Stop();
        s_forbit_state = ORBIT_ENTRY_ALIGN_TURN;
        s_forbit_phase_ms = now;
      }
      break;

    case ORBIT_ENTRY_ALIGN_TURN:
      Motor_Drive((int16_t)MODE_ORBIT_TURN_SPEED,
                  -(int16_t)MODE_ORBIT_TURN_RATE);
      if ((uint32_t)(now - s_forbit_phase_ms) >=
          MODE_ORBIT_ALIGN_TURN_MS)
      {
        Motor_Stop();
        s_forbit_corner_count = 0U;
        mode_orbit_begin_side(0U, now);
      }
      break;

    case ORBIT_SIDE:
      Motor_Drive((int16_t)MODE_ORBIT_SIDE_SPEED, 0);

      if (Ultrasonic_GetSampleCount() != s_forbit_sample_seen)
      {
        s_forbit_sample_seen = Ultrasonic_GetSampleCount();
        valid = Ultrasonic_IsValid();
        distance_mm = Ultrasonic_GetDistanceMm();

        if ((valid != 0U) &&
            (distance_mm <= (uint16_t)MODE_ORBIT_SIDE_TOO_CLOSE_MM))
        {
          if (s_forbit_close_count < 0xFFU)
          {
            s_forbit_close_count++;
          }
        }
        else
        {
          s_forbit_close_count = 0U;
        }

        if (s_forbit_close_count >= MODE_ORBIT_SIDE_CLOSE_SAMPLES)
        {
          mode_orbit_fault(now);
          break;
        }

        if ((valid != 0U) &&
            (distance_mm >=
             (uint16_t)MODE_ORBIT_INNER_PRESENT_MIN_MM) &&
            (distance_mm <=
             (uint16_t)MODE_ORBIT_INNER_PRESENT_MAX_MM))
        {
          s_forbit_inner_seen = 1U;
          s_forbit_inner_lost_count = 0U;
        }
        else if ((s_forbit_inner_seen != 0U) &&
                 ((uint32_t)(now - s_forbit_phase_ms) >=
                  MODE_ORBIT_INNER_MIN_RUN_MS))
        {
          if (s_forbit_inner_lost_count < 0xFFU)
          {
            s_forbit_inner_lost_count++;
          }

          if (s_forbit_inner_lost_count ==
              MODE_ORBIT_INNER_LOST_SAMPLES)
          {
            s_forbit_inner_lost_ms = now;
          }
        }
      }

      if (((uint32_t)(now - s_forbit_phase_ms) >=
           s_orbit_side_ms[s_forbit_leg]) ||
          ((s_forbit_leg >= MODE_ORBIT_INNER_TURN_FROM_LEG) &&
           (s_forbit_inner_seen != 0U) &&
           (s_forbit_inner_lost_count >=
            MODE_ORBIT_INNER_LOST_SAMPLES) &&
           ((uint32_t)(now - s_forbit_inner_lost_ms) >=
            MODE_ORBIT_INNER_TURN_LEAD_MS)))
      {
        Motor_Stop();
        mode_orbit_begin_corner(now);
      }
      else
      {
        (void)Ultrasonic_Request();
      }
      break;

    case ORBIT_CORNER_TURN:
      Motor_Drive((int16_t)MODE_ORBIT_TURN_SPEED,
                  -(int16_t)MODE_ORBIT_TURN_RATE);
      if ((uint32_t)(now - s_forbit_phase_ms) >=
          mode_orbit_corner_turn_ms(s_forbit_corner_count))
      {
        Motor_Stop();
        mode_orbit_finish_corner(now);
      }
      break;

    case ORBIT_EXIT_GAP:
      Motor_Drive((int16_t)MODE_ORBIT_SIDE_SPEED, 0);

      if (Ultrasonic_GetSampleCount() != s_forbit_sample_seen)
      {
        s_forbit_sample_seen = Ultrasonic_GetSampleCount();
        valid = Ultrasonic_IsValid();
        distance_mm = Ultrasonic_GetDistanceMm();

        if ((valid != 0U) &&
            (distance_mm <= (uint16_t)MODE_ORBIT_SIDE_TOO_CLOSE_MM))
        {
          if (s_forbit_close_count < 0xFFU)
          {
            s_forbit_close_count++;
          }
        }
        else
        {
          s_forbit_close_count = 0U;
        }

        if (s_forbit_close_count >= MODE_ORBIT_SIDE_CLOSE_SAMPLES)
        {
          mode_orbit_fault(now);
          break;
        }
      }

      if ((uint32_t)(now - s_forbit_phase_ms) >=
          MODE_ORBIT_EXIT_GAP_MS)
      {
        Motor_Stop();
        mode_orbit_begin_exit(now);
      }
      else
      {
        (void)Ultrasonic_Request();
      }
      break;

    case ORBIT_EXIT_TURN:
      Motor_Drive((int16_t)MODE_ORBIT_TURN_SPEED,
                  (int16_t)MODE_ORBIT_TURN_RATE);
      if ((uint32_t)(now - s_forbit_phase_ms) >=
          MODE_ORBIT_EXIT_TURN_MS)
      {
        Motor_Stop();
        s_forbit_state = ORBIT_EXIT_SETTLE;
        s_forbit_phase_ms = now;
      }
      break;

    case ORBIT_EXIT_SETTLE:
      Motor_Stop();
      if ((uint32_t)(now - s_forbit_phase_ms) >=
          MODE_ORBIT_SETTLE_MS)
      {
        s_forbit_state = ORBIT_EXIT_DRIVE;
        s_forbit_phase_ms = now;
        s_forbit_sample_seen = Ultrasonic_GetSampleCount();
        s_forbit_close_count = 0U;
      }
      break;

    case ORBIT_EXIT_DRIVE:
      Motor_Drive((int16_t)MODE_ORBIT_EXIT_SPEED, 0);

      if (Ultrasonic_GetSampleCount() != s_forbit_sample_seen)
      {
        s_forbit_sample_seen = Ultrasonic_GetSampleCount();
        valid = Ultrasonic_IsValid();
        distance_mm = Ultrasonic_GetDistanceMm();

        if ((valid != 0U) &&
            (distance_mm <= (uint16_t)MODE_ORBIT_EXIT_STOP_MM))
        {
          if (s_forbit_close_count < 0xFFU)
          {
            s_forbit_close_count++;
          }
        }
        else
        {
          s_forbit_close_count = 0U;
        }

        if (s_forbit_close_count >=
            MODE_ORBIT_EXIT_CONFIRM_SAMPLES)
        {
          mode_orbit_fault(now);
          break;
        }
      }

      (void)Ultrasonic_Request();
      break;

    case ORBIT_FAULT:
      Motor_Stop();
      break;

    default:
      mode_orbit_fault(now);
      break;
  }
}

static void mode_park_stop(void)
{
  s_fpark_state = PARK_FORWARD;
  s_fpark_phase_ms = 0U;

  Motor_Stop();
}

static void mode_park_start(uint32_t now)
{
  mode_park_stop();
  s_fpark_state = PARK_FORWARD;
  s_fpark_phase_ms = now;
}

static void mode_park_update(uint32_t now)
{
  switch (s_fpark_state)
  {
    case PARK_FORWARD:
      Motor_Drive((int16_t)MODE_PARK_FORWARD_SPEED, 0);
      if ((uint32_t)(now - s_fpark_phase_ms) >=
          MODE_PARK_FORWARD_MS)
      {
        Motor_Stop();
        s_fpark_state = PARK_REVERSE_SETTLE;
        s_fpark_phase_ms = now;
      }
      break;

    case PARK_REVERSE_SETTLE:
      Motor_Stop();
      if ((uint32_t)(now - s_fpark_phase_ms) >=
          MODE_PARK_REVERSE_SETTLE_MS)
      {
        s_fpark_state = PARK_REVERSE_ARC;
        s_fpark_phase_ms = now;
      }
      break;

    case PARK_REVERSE_ARC:
      Motor_Drive(-(int16_t)MODE_PARK_REVERSE_SPEED,
                  -(int16_t)MODE_PARK_REVERSE_TURN);
      if ((uint32_t)(now - s_fpark_phase_ms) >=
          MODE_PARK_REVERSE_ARC_MS)
      {
        Motor_Stop();
        s_fpark_state = PARK_REVERSE_STRAIGHT;
        s_fpark_phase_ms = now;
      }
      break;

    case PARK_REVERSE_STRAIGHT:
      Motor_Drive(-(int16_t)MODE_PARK_REVERSE_STRAIGHT_SPEED, 0);
      if ((uint32_t)(now - s_fpark_phase_ms) >=
          MODE_PARK_REVERSE_STRAIGHT_MS)
      {
        Motor_Stop();
        s_fpark_state = PARK_HOLD;
        s_fpark_phase_ms = now;
      }
      break;

    case PARK_HOLD:
      Motor_Stop();
      if ((uint32_t)(now - s_fpark_phase_ms) >=
          MODE_PARK_HOLD_MS)
      {
        Voice_SpeakParkExit();
        s_fpark_state = PARK_SPEAK_WAIT;
        s_fpark_phase_ms = now;
      }
      break;

    case PARK_SPEAK_WAIT:
      Motor_Stop();
      if ((uint32_t)(now - s_fpark_phase_ms) >=
          MODE_PARK_SPEAK_WAIT_MS)
      {
        s_fpark_state = PARK_EXIT_FORWARD;
        s_fpark_phase_ms = now;
      }
      break;

    case PARK_EXIT_FORWARD:
      Motor_Drive((int16_t)MODE_PARK_EXIT_FORWARD_SPEED, 0);
      if ((uint32_t)(now - s_fpark_phase_ms) >=
          MODE_PARK_EXIT_FORWARD_MS)
      {
        Motor_Stop();
        s_fpark_state = PARK_EXIT_ARC;
        s_fpark_phase_ms = now;
      }
      break;

    case PARK_EXIT_ARC:
      Motor_Drive((int16_t)MODE_PARK_EXIT_TURN_SPEED,
                  -(int16_t)MODE_PARK_EXIT_TURN_RATE);
      if ((uint32_t)(now - s_fpark_phase_ms) >=
          MODE_PARK_EXIT_ARC_MS)
      {
        Motor_Stop();
        s_fpark_state = PARK_EXIT_STRAIGHT;
        s_fpark_phase_ms = now;
      }
      break;

    case PARK_EXIT_STRAIGHT:
      Motor_Drive((int16_t)MODE_PARK_EXIT_STRAIGHT_SPEED, 0);
      if ((uint32_t)(now - s_fpark_phase_ms) >=
          MODE_PARK_EXIT_STRAIGHT_MS)
      {
        Mode_Set(MODE_IDLE);
      }
      break;

    default:
      mode_park_stop();
      break;
  }
}

void Mode_Init(void)
{
  s_mode = MODE_IDLE;
  s_gear = MODE_DEFAULT_GEAR;
  s_dir = 1;
  s_arc_dir = 0;
  s_arc_start = 0U;
  s_fdir_phase = FOLLOW_DIR_SETTLE;
  s_fdir_pos = 0U;
  s_fdir_scan_dir = 1;
  s_fdir_sweep_count = 0U;
  s_fdir_phase_ms = 0U;
  s_fdir_sample_before = 0U;
  s_fdir_driving = 0U;
  s_fdir_reversing = 0U;
  s_fdir_turn = 0;

  s_fdist_phase = FOLLOW_DIST_SETTLE;
  s_fdist_phase_ms = 0U;
  s_fdist_sample_seen = 0U;
  s_fdist_last_valid_ms = 0U;
  s_fdist_distance_mm = ULTRA_NO_ECHO_MM;
  s_fdist_have_distance = 0U;
  s_fdist_speed = 0;
  s_fdist_prompt_latched = 0U;
  s_fdist_normal_active = 0U;
  s_fdist_normal_since_ms = 0U;
  s_fdist_prompt_last_ms = 0U;

  s_favoid_state = AVOID_START;
  s_favoid_phase_ms = 0U;
  s_favoid_sample_seen = 0U;
  s_favoid_obstacle_count = 0U;
  s_favoid_scan_index = 0U;
  s_favoid_left_mm = MODE_AVOID_OPEN_MM;
  s_favoid_right_mm = MODE_AVOID_OPEN_MM;
  s_favoid_dir = 1;
  s_favoid_last_dir = 1;
  s_favoid_clear_far_count = 0U;

  s_forbit_state = ORBIT_APPROACH_DRIVE;
  s_forbit_phase_ms = 0U;
  s_forbit_sample_seen = 0U;
  s_forbit_obstacle_count = 0U;
  s_forbit_close_count = 0U;
  s_forbit_approach_check_tries = 0U;
  s_forbit_corner_count = 0U;
  s_forbit_leg = 0U;

  Servo_Init();
  Ultrasonic_Init();
  Motor_Stop();
}

void Mode_Set(Car_Mode_t mode)
{
  uint32_t now;

  if (mode >= MODE_COUNT)
  {
    return;
  }

  /*
   * 若调试提示恰有一次独立测距在途，先取消，避免新模式的采样流程把
   * 这次旧样本误当成自己的测量结果。原模式自己发起的测量不受影响。
   */
  Ultrasonic_CancelDebugRequest();

  if (s_mode == MODE_LINE_AVOID)
  {
    mode_avoid_stop();
  }
  if (((s_mode == MODE_LINE) || (s_mode == MODE_LINE_AVOID)) &&
      (mode != MODE_LINE) && (mode != MODE_LINE_AVOID))
  {
    Line_Stop();
  }
  if ((s_mode == MODE_FOLLOW_DIR) && (mode != MODE_FOLLOW_DIR))
  {
    mode_follow_dir_stop();
  }
  if ((s_mode == MODE_FOLLOW_DIST) && (mode != MODE_FOLLOW_DIST))
  {
    mode_follow_dist_stop();
  }
  if ((s_mode == MODE_AVOID) && (mode != MODE_AVOID))
  {
    mode_avoid_stop();
  }
  if ((s_mode == MODE_ORBIT) && (mode != MODE_ORBIT))
  {
    mode_orbit_stop();
  }
  if ((s_mode == MODE_PARK) && (mode != MODE_PARK))
  {
    mode_park_stop();
  }

  s_mode = mode;

  switch (mode)
  {
    case MODE_IDLE:
      Motor_Stop();
      break;

    case MODE_MANUAL:
      s_dir = 1;
      break;

    case MODE_LINE:
      Line_Start();
      break;

    case MODE_LINE_AVOID:
      /*
       * 复用 AVOID_DRIVE 只做前方的超声采样状态；此时 s_mode 是
       * MODE_LINE_AVOID，mode_avoid_update() 不会从该状态驱动电机。
       */
      mode_avoid_resume_drive(HAL_GetTick());
      Servo_Center();
      break;

    case MODE_ARC:
      s_arc_start = HAL_GetTick();
      Motor_Stop();
      break;

    case MODE_FOLLOW_DIR:
      now = HAL_GetTick();
      mode_follow_dir_start(now);
      break;

    case MODE_FOLLOW_DIST:
      now = HAL_GetTick();
      mode_follow_dist_start(now);
      break;

    case MODE_AVOID:
      now = HAL_GetTick();
      mode_avoid_start(now);
      break;

    case MODE_ORBIT:
      now = HAL_GetTick();
      mode_orbit_start(now);
      break;

    case MODE_PARK:
      now = HAL_GetTick();
      mode_park_start(now);
      break;

    default:
      Motor_Stop();
      break;
  }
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
      break;

    case MODE_LINE_AVOID:
      mode_avoid_update(HAL_GetTick());
      break;

    case MODE_ARC:
      if ((uint32_t)(HAL_GetTick() - s_arc_start) >= MODE_ARC_MS)
      {
        Mode_Set(MODE_IDLE);
        return;
      }
      Motor_Drive(MODE_ARC_SPEED, (int16_t)(s_arc_dir * MODE_ARC_TURN));
      break;

    case MODE_FOLLOW_DIR:
      mode_follow_dir_update(HAL_GetTick());
      break;

    case MODE_FOLLOW_DIST:
      mode_follow_dist_update(HAL_GetTick());
      break;

    case MODE_AVOID:
      mode_avoid_update(HAL_GetTick());
      break;

    case MODE_ORBIT:
      mode_orbit_update(HAL_GetTick());
      break;

    case MODE_PARK:
      mode_park_update(HAL_GetTick());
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
    case VOICE_LINE_ON:
      Mode_Set(MODE_LINE);
      break;

    case VOICE_STOP:
      Mode_Set(MODE_IDLE);
      break;

    case VOICE_FWD:
      Mode_Set(MODE_MANUAL);
      s_dir = 1;
      break;

    case VOICE_BACK:
      Mode_Set(MODE_MANUAL);
      s_dir = -1;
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

    case VOICE_FOLLOW_DIR_ON:
      Mode_Set(MODE_FOLLOW_DIR);
      break;

    case VOICE_FOLLOW_DIR_OFF:
      Mode_Set(MODE_IDLE);
      break;

    case VOICE_FOLLOW_DIST_ON:
      Mode_Set(MODE_FOLLOW_DIST);
      break;

    case VOICE_FOLLOW_DIST_OFF:
      Mode_Set(MODE_IDLE);
      break;

    case VOICE_AVOID_ON:
      if (s_mode != MODE_LINE_AVOID)
      {
        /* 循迹中追加辅助；其他状态仍进入原来的独立避障。 */
        Mode_Set((s_mode == MODE_LINE) ? MODE_LINE_AVOID : MODE_AVOID);
      }
      break;

    case VOICE_AVOID_OFF:
      if ((s_mode == MODE_LINE_AVOID) &&
          (s_favoid_state == AVOID_DRIVE))
      {
        /* 尚未遇到障碍：只取消辅助，循迹本身不中断。 */
        s_mode = MODE_LINE;
      }
      else
      {
        /* 独立避障关闭，或绕障途中关闭：安全停车。 */
        Mode_Set(MODE_IDLE);
      }
      break;

    case VOICE_ORBIT_ON:
      if ((s_mode == MODE_IDLE) ||
          ((s_mode == MODE_ORBIT) && (s_forbit_state == ORBIT_FAULT)))
      {
        Mode_Set(MODE_ORBIT);
      }
      break;

    case VOICE_ORBIT_OFF:
      if (s_mode == MODE_ORBIT)
      {
        Mode_Set(MODE_IDLE);
      }
      break;

    case VOICE_PARK_IN:
      if ((s_mode == MODE_IDLE) ||
          ((s_mode == MODE_MANUAL) && (s_dir > 0)) ||
          ((s_mode == MODE_ORBIT) &&
           (s_forbit_state == ORBIT_EXIT_DRIVE)))
      {
        Mode_Set(MODE_PARK);
      }
      break;

    case VOICE_ULTRA_ON:
      /* 仅开启调试提示；不调用 Mode_Set，不改变当前行驶状态。 */
      Ultrasonic_DebugSetEnabled(1U);
      break;

    case VOICE_ULTRA_OFF:
      Ultrasonic_DebugSetEnabled(0U);
      break;

    case VOICE_SERVO_CENTER:
      /*
       * 只让舵机回中；自动扫描模式正在占用舵机时忽略，避免把斜向测距
       * 强行改成朝前而影响跟随或避障判断。不调用 Mode_Set，不停止电机。
       */
      if (Mode_IsUltrasonicActive() == 0U)
      {
        Servo_Center();
      }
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

uint8_t Mode_IsUltrasonicActive(void)
{
  switch (s_mode)
  {
    case MODE_LINE_AVOID:
    case MODE_FOLLOW_DIR:
    case MODE_FOLLOW_DIST:
    case MODE_AVOID:
    case MODE_ORBIT:
      return 1U;

    default:
      return 0U;
  }
}
