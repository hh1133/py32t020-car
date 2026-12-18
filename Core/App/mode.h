#ifndef MODE_H
#define MODE_H

#include <stdint.h>

#include "voice.h"

/* 模式调度：停车、手动、循迹、弧线转向、方向、定距跟随、避障绕行。 */

#define MODE_SPEED_MIN        250
#define MODE_SPEED_MAX        900
#define MODE_DEFAULT_GEAR     2

/* 语音左转/右转的一次性圆弧参数。 */
#define MODE_ARC_SPEED        450
#define MODE_ARC_TURN         300
#define MODE_ARC_MS           650U

/*
 * 超声波扫描方向跟随（语音“开始方向跟随”进入）。
 *
 * 舵机在车前扇区左右扫描，每个角度停稳后主动测距一次：
 *   - 取有效范围内最近回波的所在角度作为目标方向；
 *   - 目标在左：turn < 0，小车低速左弯；
 *   - 目标在右：turn > 0，小车低速右弯；
 *   - 居中：turn = 0，小车低速直行；
 *   - 距离只用于筛选目标和安全停车，不控制前进/后退速度；
 *   - 回波必须在 TARGET_MIN_MM～TARGET_MAX_MM 内才当作候选目标；
 *   - 启动或恢复需要目标 >= RESUME_ABOVE_MM；
 *   - 正常前进中目标 < STOP_BELOW_MM 进入停车状态；
 *   - 目标近到 4～10 cm：改为后退，已触发后退后保持到 15 cm 以上；
 *   - 15～20 cm 为回差区：停在这里不再起步，等手退到 20 cm 外再继续。
 *
 * 方向约定：
 *   - 扫描位置 0..4 固定按“左端 -> 右端”排列，120° 为逻辑左、60° 为逻辑右；
 *   - 实测 120° 若指向车右，改 servo.h 的 SERVO_REVERSE 为 1；
 *   - 若舵机方向正确但车反而转错，再把 BEARING_REVERSE 改为 1。
 */
#define MODE_FOLLOW_DIR_SCAN_POINTS          5U
#define MODE_FOLLOW_DIR_SCAN_START_DEG       120U
#define MODE_FOLLOW_DIR_SCAN_END_DEG         60U
#define MODE_FOLLOW_DIR_SCAN_STEP_DEG        15U
#define MODE_FOLLOW_DIR_CENTER_DEG           90U
#define MODE_FOLLOW_DIR_BEARING_REVERSE      0U

#define MODE_FOLLOW_DIR_SETTLE_MS            80U
#define MODE_FOLLOW_DIR_SAMPLE_TIMEOUT_MS    80U
/* 目标检测窗口：4～70 cm；留 1 cm 余量确保 5 cm 能可靠触发后退。 */
#define MODE_FOLLOW_DIR_TARGET_MIN_MM        40U
#define MODE_FOLLOW_DIR_TARGET_MAX_MM        700U
/* 运行回差：低于 15 cm 停车；重新回到 20 cm 以上才恢复。 */
#define MODE_FOLLOW_DIR_STOP_BELOW_MM        150U
#define MODE_FOLLOW_DIR_RESUME_ABOVE_MM      200U
/* 5～10 cm 近距保护：后退，距离回到 15 cm 以上后解除。 */
#define MODE_FOLLOW_DIR_REVERSE_AT_MM        100U
#define MODE_FOLLOW_DIR_REVERSE_UNTIL_MM     150U
#define MODE_FOLLOW_DIR_REVERSE_SPEED        180

/* 先给低速基础速度；若地面阻力大起不来，再逐步调大。 */
#define MODE_FOLLOW_DIR_BASE_SPEED           200
#define MODE_FOLLOW_DIR_TURN_PER_DEG         6
/* 200 - 160 = 40，与循迹内侧轮下限一致，方向跟随不走成单轮反转。 */
#define MODE_FOLLOW_DIR_TURN_MAX             160
#define MODE_FOLLOW_DIR_TURN_DEADBAND_DEG    5

/*
 * 超声波定距直线跟随（语音“开始定距跟随”进入）。
 *
 * 舵机固定回中，只测正前方距离，目标距离 30 cm：
 *   - 30 ± 3 cm：停车保持；
 *   - 33～50 cm：正常速度前进；
 *   - 超过 50 cm：随距离逐步提速，到 2.5 m 达到最高速度；
 *   - 小于 27 cm：后退让开，越近后退越快；
 *   - 超过 3 m、距离小于 3 cm 或连续 350 ms 无有效回波：停车等待。
 *
 * HC-SR04 标称量程 4 m，但手和小纸板在 4 m 处回波较弱，默认用 3 m 更稳；
 * 如果使用大块平整纸板，可把 MODE_FOLLOW_DIST_MAX_MM 改为 4000U。
 */
#define MODE_FOLLOW_DIST_TARGET_MM           300U
#define MODE_FOLLOW_DIST_DEADBAND_MM         30U
#define MODE_FOLLOW_DIST_MIN_MM              30U
#define MODE_FOLLOW_DIST_MAX_MM              3000U

#define MODE_FOLLOW_DIST_NORMAL_FROM_MM      500U
#define MODE_FOLLOW_DIST_RAMP_MM             2000U
#define MODE_FOLLOW_DIST_NORMAL_SPEED        220
#define MODE_FOLLOW_DIST_FAST_SPEED          520
#define MODE_FOLLOW_DIST_REVERSE_MIN_SPEED   200
#define MODE_FOLLOW_DIST_REVERSE_MAX_SPEED   280

#define MODE_FOLLOW_DIST_SETTLE_MS           80U
#define MODE_FOLLOW_DIST_LOST_MS             350U

/*
 * 超声波避障绕行（语音“开启避障”进入）。
 *
 * 没有陀螺仪和编码器，转向、绕行距离仍按时间估算：
 *   直行 -> 确认障碍 -> 扫左右 -> 向空侧弧线转出 -> 前进绕开
 *   -> 向反侧弧线回正 -> 观察内侧确认纸箱已过
 *   -> 小角度向原车道回摆 -> 直行一小段 -> 回正继续直行。
 *
 * 回摆角度小于第一次绕行角度，目标是向原路线靠近而不是精确回线。
 * 内侧确认用于避免固定时间过短或过长；仍假设绕行区域没有第二个障碍物。
 * 下列速度和时长需按实车电池、地面和载重微调。
 */
#define MODE_AVOID_TRIGGER_MM                600U
#define MODE_AVOID_CONFIRM_SAMPLES           2U
#define MODE_AVOID_SETTLE_MS                 80U
#define MODE_AVOID_SAMPLE_TIMEOUT_MS         80U
#define MODE_AVOID_SCAN_LEFT_DEG             120U
#define MODE_AVOID_SCAN_RIGHT_DEG            60U
#define MODE_AVOID_OPEN_MM                   3000U
#define MODE_AVOID_SIDE_MARGIN_MM            80U

#define MODE_AVOID_DRIVE_SPEED               220
#define MODE_AVOID_TURN_SPEED                360
#define MODE_AVOID_TURN_RATE                 260
#define MODE_AVOID_TURN_MS                   550U
#define MODE_AVOID_PASS_SPEED                280
#define MODE_AVOID_PASS_MS                   1200U

/* 绕过后朝内侧看：连续测不到 40 cm 内的纸箱，才认为可以回摆。 */
#define MODE_AVOID_INNER_NEAR_MM             400U
#define MODE_AVOID_CLEAR_CONFIRM_SAMPLES     2U
#define MODE_AVOID_CLEAR_SPEED               200
#define MODE_AVOID_CLEAR_MIN_MS              600U
#define MODE_AVOID_CLEAR_MAX_MS              3000U

/* 小角度回摆，不再重复第一次的大角度和长距离。 */
#define MODE_AVOID_RETURN_TURN_MS            300U
#define MODE_AVOID_RETURN_SPEED              220
#define MODE_AVOID_RETURN_RUN_MS             600U

typedef enum
{
  MODE_IDLE = 0,
  MODE_MANUAL,
  MODE_LINE,
  MODE_ARC,
  MODE_FOLLOW_DIR,
  MODE_FOLLOW_DIST,
  MODE_AVOID,
  MODE_COUNT
} Car_Mode_t;

void Mode_Init(void);
void Mode_Set(Car_Mode_t mode);
void Mode_Update(void);
void Mode_HandleVoice(Voice_Id_t id);
void Mode_SetGear(uint8_t gear);

#endif
