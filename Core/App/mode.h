#ifndef MODE_H
#define MODE_H

#include <stdint.h>

#include "voice.h"

/*
 * 运行模式调度：语音命令进来后，决定谁可以驱动电机。
 *   IDLE   停车
 *   MANUAL 语音手动前进/后退/左转/右转
 *   LINE   循迹
 *   ARC    一次性约 1/4 圆弧转向（语音左转/右转）
 *   AVOID  超声波自动避障（内部子模式，不直接由语音进入）
 *
 * AVOID_ON 打开的是“安全覆盖”：手动前进或循迹过程中检测到障碍，
 * 会暂时接管电机；避让结束后恢复到触发前的模式。
 * 每次收到 AVOID_ON，都会先停车并做一次左右扫描，不会驱动车轮；
 * 扫描结束后保持停车，但避障开关仍为打开状态。
 */

#define MODE_SPEED_MIN        250
#define MODE_SPEED_MAX        900
#define MODE_DEFAULT_GEAR     2
#define MODE_TURN_RATE        500

/*
 * 语音“左转/右转”的一次性圆弧参数（没有陀螺仪，按时间近似 90°）。
 *
 * 轮速 = ARC_SPEED ± ARC_TURN：
 *   ARC_SPEED=450, ARC_TURN=300 -> 内侧 150、外侧 750，两轮都向前，
 *   所以是平滑弧线，不是原地打转。
 *
 * 调参：
 *   转得不够 / 半径太大 -> 增大 ARC_MS 或 ARC_TURN
 *   转得过头 / 半径太小 -> 减小 ARC_MS 或 ARC_TURN
 *   距离太长 -> 减小 ARC_MS
 */
#define MODE_ARC_SPEED        450
#define MODE_ARC_TURN         300
#define MODE_ARC_MS           650U

/*
 * 超声波避障参数。
 *
 * 40cm 触发，连续 2 次有效测距确认（约 120ms）。
 * 舵机扫描后选择更空的一侧；两侧都小于 45cm 时先倒车再右转。
 * 所有动作都是无编码器条件下的定时近似值，实车后按轨迹调这些宏。
 */
#define MODE_AVOID_TRIGGER_MM       400U
#define MODE_AVOID_CONFIRM_SAMPLES  2U
#define MODE_AVOID_MIN_CLEAR_MM     450U
#define MODE_AVOID_COOLDOWN_MS      1200U

#define MODE_AVOID_BRAKE_MS         250U
#define MODE_AVOID_SERVO_MS         350U
#define MODE_AVOID_SAMPLE_TIMEOUT_MS 180U

#define MODE_AVOID_BACK_SPEED       320
#define MODE_AVOID_BACK_MS          500U
#define MODE_AVOID_TURN_SPEED       380
#define MODE_AVOID_TURN_RATE        260
#define MODE_AVOID_TURN_MS          650U
#define MODE_AVOID_PASS_SPEED       320
#define MODE_AVOID_PASS_MS          700U
#define MODE_AVOID_REJOIN_MS        200U

/*
 * 手动模式失联停车时间（ms）。
 * 0 = 一直走到说“停止”。首次实车测试建议改 5000 做保护。
 */
#define MODE_MANUAL_TIMEOUT_MS 0U

typedef enum
{
  MODE_IDLE = 0,
  MODE_MANUAL,
  MODE_LINE,
  MODE_ARC,
  MODE_AVOID,
  MODE_COUNT
} Car_Mode_t;

void Mode_Init(void);
void Mode_Set(Car_Mode_t mode);
Car_Mode_t Mode_Get(void);
void Mode_Update(void);
void Mode_HandleVoice(Voice_Id_t id);
void Mode_SetGear(uint8_t gear);
uint8_t Mode_GetGear(void);
int16_t Mode_GetGearSpeed(void);
uint8_t Mode_IsAvoidEnabled(void);
uint16_t Mode_GetAvoidLeftMm(void);
uint16_t Mode_GetAvoidRightMm(void);
uint8_t Mode_GetAvoidState(void);

#endif
