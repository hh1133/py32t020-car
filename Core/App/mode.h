#ifndef MODE_H
#define MODE_H

#include <stdint.h>

#include "voice.h"

/*
 * 运行模式调度：语音命令进来后，决定谁可以驱动电机。
 * 当前只实现：
 *   IDLE   停车
 *   MANUAL 语音手动前进/后退/左转/右转
 *   LINE   循迹
 *   ARC    一次性约 1/4 圆弧转向（语音左转/右转）
 *
 * 避障/测速命令暂时忽略，等超声波、测速那一步再接。
 */

#define MODE_SPEED_MIN        250
#define MODE_SPEED_MAX        900
#define MODE_DEFAULT_GEAR     5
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

#endif
