#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <stdint.h>

/*
 * HC-SR04 兼容超声波：TRIG=PA11，ECHO=PA12。
 * 回波宽度用 SysTick 扩展成微秒，不额外占用定时器。
 *
 * 方向跟随在舵机停稳后调用 Ultrasonic_Request() 主动发一次波；
 * 每次触发至少间隔 50 ms，保证角度和距离对应。
 */

#define ULTRA_TRIG_PORT          GPIOA
#define ULTRA_TRIG_PIN           GPIO_PIN_11
#define ULTRA_ECHO_PORT          GPIOA
#define ULTRA_ECHO_PIN           GPIO_PIN_12

/* 没有回波时由跟随模块判定为目标丢失。 */
#define ULTRA_NO_ECHO_MM         9999U
#define ULTRA_ECHO_TIMEOUT_US    40000U
#define ULTRA_PERIOD_MS          50U
#define ULTRA_TRIGGER_US         20U

/*
 * 语音“开启超声波/关闭超声波”只控制这里的调试提示，不是行驶模式：
 *   - 默认关闭，不改变电机、舵机及当前模式；
 *   - 连续两次有效回波 <= 20 cm 才报一声“滴”；
 *   - 报过后须持续有效测到 >= 30 cm 满 0.5 s，且距上声满 1 s，
 *     才重新允许触发，避免边界抖动或快速晃动造成连发；
 *   - 无回波不触发，也不解除已经报过的障碍状态；连续确认和持续远离
 *     的计时会被无回波中断，避免把丢波当成已经离开；
 *   - 原模式正在测距时只复用其样本；原本不测距的状态才由调试提示请求。
 */
#define ULTRA_DEBUG_TRIGGER_MM       200U
#define ULTRA_DEBUG_CLEAR_MM         300U
#define ULTRA_DEBUG_CONFIRM_SAMPLES  2U
#define ULTRA_DEBUG_CLEAR_MS         500U
#define ULTRA_DEBUG_MIN_INTERVAL_MS  1000U

void Ultrasonic_Init(void);

/* 主循环中高频调用，负责产生 TRIG 并测量 ECHO。 */
void Ultrasonic_Update(void);

/*
 * 主动请求一次测量。
 * 返回 1 = 已启动；返回 0 = 忙、ECHO 尚未拉低或距离上次触发不足 50 ms。
 * 完成后 Ultrasonic_GetSampleCount() 会增加。
 */
uint8_t Ultrasonic_Request(void);

uint8_t Ultrasonic_IsValid(void);
uint16_t Ultrasonic_GetDistanceMm(void);
uint32_t Ultrasonic_GetSampleCount(void);

/* 语音开关：默认关闭；关闭时会取消尚未完成的调试测量。 */
void Ultrasonic_DebugSetEnabled(uint8_t enabled);
uint8_t Ultrasonic_DebugIsEnabled(void);

/*
 * 主循环高频调用。mode_uses_ultrasonic 为 1 表示当前模式自行控制采样，
 * 此时只判断模式产生的新样本，不额外请求。
 *
 * 返回 1 表示本次新样本刚进入 20 cm 范围，主循环应通知语音模块播放“滴”。
 * 返回 1 时本函数不会启动下一次调试测量，须等播报发送完成后再测。
 */
uint8_t Ultrasonic_DebugUpdate(uint8_t mode_uses_ultrasonic);

/*
 * 切换到自行测距的模式前调用：仅取消由调试提示发起、尚未完成的测量，
 * 不干预原模式自己发起的测量，避免把调试残留在途样本交给新流程。
 */
void Ultrasonic_CancelDebugRequest(void);

#endif
