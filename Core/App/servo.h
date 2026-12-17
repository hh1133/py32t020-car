#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

/*
 * SG90 水平扫描舵机。
 *
 * PA2 / TIM14_CH1：20 ms 周期，500～2500 us 对应 0°～180°。
 * 具体机械位置以舵机实际安装为准，扫描范围只使用中间一段：
 *   60°～120°，避免撞到车体或拉线。
 */

#define SERVO_MIN_US          500U
#define SERVO_MAX_US          2500U
#define SERVO_CENTER_DEG      90U

/* 1 = 软件镜像角度；装反时改这里，不必拆舵机。 */
#define SERVO_REVERSE         0U

/*
 * Servo_Init 只预装比较值，不启动 PWM；第一次 Servo_SetAngle/Servo_Center
 * 才真正启动定时器，避免上电即让与语音模块共用的 +5V 多带一个舵机负载。
 */
void Servo_Init(void);
void Servo_SetAngle(uint8_t deg);
void Servo_Center(void);

#endif
