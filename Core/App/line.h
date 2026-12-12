#ifndef LINE_H
#define LINE_H

#include <stdint.h>

/*
 * 四路循迹 + 循迹控制，合并成一个精简模块。
 *
 * 硬件：CN6 = 3V3 / X1 / X2 / X3 / X4 / GND
 *       X1 = PA9，X2 = PA10，X3 = PB0，X4 = PB1
 *       模块是比较器输出，检测到黑线为低电平。
 *
 * 这一版按参考工程的现象移植：
 *   - 连续两次相同采样才更新，滤掉单次毛刺；
 *   - 误差按 ±3/±1 权重放大到 ±30；
 *   - 正常在线：按灯位降速 + 两段式转向；
 *   - 四路全黑（十字/横线）：直行通过；
 *   - 四路全白（丢线）：沿最后一次转向低速找线 350ms，然后停车等待；
 *     黑线重新出现后先进入 RECOVER 低速强转，车头回正后再恢复正常速度；
 *     主动“停止”不会自动恢复；
 *   - “开始循迹”调用 Line_Start() 立即起步，不做 3 秒延时。
 *
 * 参考工程的默认 PID 参数是 KI=0、KD=0，实际就是纯 P。
 * 这里直接写 P，省掉通用 PID 的代码和 RAM；以后要加 D/I 再扩。
 */

/*
 * 按探头档位决定速度：
 *   居中 / 两内 / 两外 : 340  （直道）
 *   内侧单灯          : 300  （轻微偏）
 *   内+外 / 三灯      : 260  （中等弯）
 *   最外侧单灯        : 220  （急弯，先降速）
 *   丢线找线          : 260
 *   四路全黑通过      : 340
 *
 * 转弯时先降速，同样的差速会得到更紧的曲率，
 * 车不会因为速度太高而冲过黑线。
 */
#define LINE_SPEED_STRAIGHT   340
#define LINE_SPEED_SMALL      300
#define LINE_SPEED_MID        260
#define LINE_SPEED_LARGE      220
#define LINE_SEARCH_SPEED     260
#define LINE_CROSS_SPEED      340

/* 转向时内侧轮至少保留这个速度，避免内侧轮完全停住变成急转。 */
#define LINE_MIN_WHEEL_SPEED  80

/* 兼容旧名字：直道速度。 */
#define LINE_BASE_SPEED       LINE_SPEED_STRAIGHT

/*
 * 两段式转向映射（方案 B）：
 *   |error| = 10 -> turn = 60   （直线轻微修正，柔和）
 *   |error| = 20 -> turn = 130  （中等弯）
 *   |error| = 30 -> turn 目标 220，但速度降到 220 时，
 *                  内侧轮最低 80，实际 turn 限到 140（轮速 360/80）。
 *
 * 比原来的线性 P（10->80、20->160、30->240）更柔，
 * 但外圈探头仍然给得出足够转向力。
 */
#define LINE_TURN_SMALL       60
#define LINE_TURN_MID         130
#define LINE_TURN_LARGE       220

/* 丢线后继续找线的时间，超时锁停。 */
#define LINE_LOST_HOLD_MS     350U

/*
 * 丢线等待后重新看到黑线的恢复阶段：
 *   低速 + 强转向，先把车头转回黑线；
 *   连续 3 次接近居中后，才回正常速度。
 */
#define LINE_RECOVER_SPEED          180
#define LINE_RECOVER_TURN           100
#define LINE_RECOVER_CENTER_SAMPLES 3U
#define LINE_RECOVER_MAX_MS         400U

/* 连续相同采样次数；2 等于 10ms 控制周期下的 20ms 去抖。 */
#define LINE_DEBOUNCE_SAMPLES 2U

/* 黑线 = 低电平；如果实测相反改成 0。 */
#define LINE_BLACK_IS_LOW     1

/* X1 是最左边探头；模块装反导致往远离线方向转时改成 0。 */
#define LINE_X1_IS_LEFT       1

typedef enum
{
  LINE_LOST = 0,      /* 四路都没压到黑线 */
  LINE_FULL,          /* 四路全黑 */
  LINE_STRAIGHT,      /* 居中 */
  LINE_LEFT,          /* 黑线偏左 */
  LINE_SHARP_LEFT,    /* 黑线远偏左 */
  LINE_RIGHT,         /* 黑线偏右 */
  LINE_SHARP_RIGHT    /* 黑线远偏右 */
} line_state_t;

void Line_Init(void);

/* 每 10ms 调一次：采样、去抖、更新状态；循迹运行中顺便驱动电机。 */
void Line_Update(void);

/* 进入循迹模式：立即起步。 */
void Line_Start(void);

/* 主动退出循迹：硬停，直到下一次 Line_Start。 */
void Line_Stop(void);

uint8_t Line_GetMask(void);
int8_t Line_GetError(void);
line_state_t Line_GetState(void);

#endif
