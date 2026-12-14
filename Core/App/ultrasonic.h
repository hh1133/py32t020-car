#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <stdint.h>

/*
 * HC-SR04 兼容超声波 + SG90 云台。
 *
 * 硬件：
 *   CN5-2 TRIG -> PA11
 *   CN5-3 ECHO -> PA12
 *   舵机 SIG   -> PA2 / TIM14_CH1 / 50Hz
 *
 * TIM14 已经在 Studio_TIM14_Init() 里配置成 1us 计数、20ms 周期。
 * 超时和回波宽度用 SysTick 扩展成微秒，不额外占用定时器。
 */

#define ULTRA_TRIG_PORT          GPIOA
#define ULTRA_TRIG_PIN           GPIO_PIN_11
#define ULTRA_ECHO_PORT          GPIOA
#define ULTRA_ECHO_PIN           GPIO_PIN_12

/* 没有回波按“前方很空”处理；40ms 约对应 6.8m。 */
#define ULTRA_NO_ECHO_MM         9999U
#define ULTRA_ECHO_TIMEOUT_US    40000U
#define ULTRA_PERIOD_MS          120U
#define ULTRA_TRIGGER_US         20U

#define SERVO_CENTER_ANGLE       90U
#define SERVO_SCAN_LEFT_ANGLE    45U
#define SERVO_SCAN_RIGHT_ANGLE   135U

void Ultrasonic_Init(void);

/* 主循环中高频调用，非阻塞地产生 TRIG 并测量 ECHO。 */
void Ultrasonic_Update(void);

/* 请求尽快测一次；正在测量时返回 0。 */
uint8_t Ultrasonic_Request(void);

uint8_t Ultrasonic_IsBusy(void);
uint8_t Ultrasonic_IsValid(void);
uint16_t Ultrasonic_GetDistanceMm(void);
uint32_t Ultrasonic_GetSampleCount(void);

/* SG90：0~180 度，实际可用范围以机械结构为准。 */
void Servo_SetAngle(uint8_t angle);
uint8_t Servo_GetAngle(void);

#endif
