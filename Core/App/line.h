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
 *   - 四路全白（丢线）：先保持最后一次正常动作 80ms（忽略瞬间盲区），
 *     超过 80ms 仍全白，继续保持最后一次正常的速度和转向量；
 *     速度上限 260，转向量按比例缩放，保持原来的转弯曲率；
 *     不左右交替、不超时；只有主动“停止”/切出循迹才停；
 *     黑线重新出现后先进入 RECOVER 低速强转，车头回正后再恢复正常速度；
 *     主动“停止”不会自动恢复；
 *   - “开始循迹”调用 Line_Start() 立即起步，不做 3 秒延时。
 *   - 循迹中避障时用 Line_PauseDrive() 暂时交出电机，但采样仍持续；
 *     绕障完成后用 Line_ResumeDrive() 低速恢复对线，再交还正常循迹。
 *
 * 圈数计数：
 *   - 四路同时压到黑线（LINE_FULL）视为经过一个十字路口；
 *   - 一圈经过两个十字：第一个遇到的十字只作为参考点，不计数；
 *     之后每经过两次十字才完成一圈；
 *   - 若起步时已经停在十字上，当前位置直接作为参考点，不计为经过；
 *   - 只在“离开十字后再次压到十字”时推进计数，持续压线不重复计数；
 *   - 每次 Line_Start() 将圈数清零；
 *   - 每计一圈经语音模块播报“第一圈、第二圈…”，最多播报到第九圈。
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
 *   丢线保持           : 160
 *   四路全黑通过      : 340
 *
 * 转弯时先降速，同样的差速会得到更紧的曲率，
 * 车不会因为速度太高而冲过黑线。
 */
#define LINE_SPEED_STRAIGHT   340
#define LINE_SPEED_SMALL      300
#define LINE_SPEED_MID        260
#define LINE_SPEED_LARGE      220
#define LINE_CROSS_SPEED      340

/*
 * 转向时内侧轮最低速度。
 * 40 让最外侧急弯有足够差速（400/40），但可能接近堵转；
 * 如果实车出现明显一顿一顿，改回 50~60。
 */
#define LINE_MIN_WHEEL_SPEED  40

/* 兼容旧名字：直道速度。 */
#define LINE_BASE_SPEED       LINE_SPEED_STRAIGHT

/*
 * 两段式转向映射（方案 B）：
 *   |error| = 10 -> turn = 60   （直线轻微修正，柔和）
 *   |error| = 20 -> turn = 150  （中等弯，比之前更早入弯）
 *   |error| = 30 -> turn 目标 220，速度 220、内侧轮最低 40 时，
 *                  实际 turn 限到 180（轮速 400/40）。
 *
 * 比原来的线性 P（10->80、20->160、30->240）更柔，
 * 但外圈探头仍然给得出足够转向力。
 */
#define LINE_TURN_SMALL       60
#define LINE_TURN_MID         150
#define LINE_TURN_LARGE       220

/*
 * 持续弯道补偿：
 * 同一边的 |error| >= 20 连续出现 3 次，说明不是直道轻微摆动，
 * 而是在持续转弯；turn 再补 20，让车更早、更有力地咬住弯道。
 */
#define LINE_CURVE_CONFIRM    3U
#define LINE_CURVE_BOOST      20

/*
 * 丢线保持：
 * 四灯全灭先保持最后正常动作 80ms；
 * 超过 80ms 仍全白，继续使用最后一次正常的速度和 turn，而不是固定 ±60。
 * 如果最后速度高于 260，则降到 260，并把 turn 按相同比例缩放，
 * 这样原来在急弯里的转向曲率不会被削弱成“小试探”。
 * 之后再把 turn 放大到 150%，并保证最小 |turn| = 100，
 * 让丢线后的试探更容易把黑线找回来。
 * 不设超时、不左右交替；只有“停止”/切模式才退出。
 */
#define LINE_LOST_IGNORE_MS   80U
#define LINE_LOST_MAX_SPEED   260
#define LINE_LOST_TURN_GAIN   180
#define LINE_LOST_MIN_TURN    120

/*
 * TODO（实车调优）：
 * 当前 180% / 最小 120 已能完整跑圈，后续可以继续尝试：
 *   1) 把丢灯保持的转向再加大，例如 gain 200、min 130；
 *   2) 或整体提高 LINE_SPEED_STRAIGHT / SMALL / MID / LARGE；
 * 观察是否更流畅、过弯是否更稳。前提是仍能完整跑圈。
 * 如果转过头或开始画小圈，回退到 165/110 或 180/120。
 */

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

/*
 * 暂停/恢复循迹对电机的控制，不退出循迹、不重置圈数。
 * 暂停期间 Line_Update() 仍会更新四路红外的去抖状态，供避障流程找线；
 * Line_ResumeDrive() 会进入现有的低速 RECOVER 流程把车身重新带回黑线。
 */
void Line_PauseDrive(void);
void Line_ResumeDrive(void);

/* 最近一次去抖后的循迹状态，供循迹中避障判断是否重新看到黑线。 */
line_state_t Line_GetState(void);

/* 本次循迹开始并完成参考点同步后，已经完整绕过的圈数。 */
uint16_t Line_GetLapCount(void);

#endif
