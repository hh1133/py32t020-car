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

#endif
