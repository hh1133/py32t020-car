#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

/*
 * TB6612 两路：
 *   左轮 PWM = PA8 / TIM1_CH1，方向 LIN1 = PA4，LIN2 = PA6
 *   右轮 PWM = PA5 / TIM1_CH2，方向 RIN1 = PA7，RIN2 = PB3
 *   STBY 在板上接 3.3V，程序不用管
 *
 * 转速是千分比，-1000 ~ +1000：
 *   正值 = 逻辑前进，负值 = 逻辑后退，0 = 滑行。
 *
 * 这台车的右电机 BO1/BO2 实物是反的（2026-12-11 实测：
 * 两轮同给正速度时右轮向后）。下面的宏在软件里翻右轮方向，
 * 不要删，否则“前进”会变成原地打转。
 */

#define MOTOR_PWM_FULL       2400U
#define MOTOR_SPEED_MAX      1000
#define MOTOR_RIGHT_INVERT   1

/*
 * 左右轮实际转速校准，单位千分比。
 *
 * 两轮默认都是1000，即相同逻辑速度输出相同PWM占空比。
 * 如果直行时总是往左偏，说明左轮偏慢：
 *   尝试增大 MOTOR_LEFT_TRIM_PERMILLE，例如1050。
 * 如果直行时总是往右偏，说明右轮偏慢：
 *   尝试增大 MOTOR_RIGHT_TRIM_PERMILLE，例如1050。
 * 每次调整10~20，直到直行基本不偏。
 */
#define MOTOR_LEFT_TRIM_PERMILLE   1000U
#define MOTOR_RIGHT_TRIM_PERMILLE  1000U

void Motor_Init(void);

/* 差速辅助：speed 为前进速度，turn > 0 向右偏，turn < 0 向左偏。 */
void Motor_Drive(int16_t speed, int16_t turn);

/* 滑行停车：方向脚全低，PWM=0。 */
void Motor_Stop(void);

#endif
