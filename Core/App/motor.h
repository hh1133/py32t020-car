#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

/*
 * TB6612 两路：
 *   左轮 PWM = PA8 / TIM1_CH1，方向 LIN1 = PA4，LIN2 = PA6
 *   右轮 PWM = PA5 / TIM1_CH2，方向 RIN1 = PA7，RIN2 = PB3
 *   STBY 在板上接 3.3V，程序不用管
 *
 * 转速是千分比，-1000 ~ +1000。
 * 正值前进，负值后退，0 为滑行。
 */

void Motor_Init(void);
void Motor_Set(int16_t left, int16_t right);
void Motor_Stop(void);
void Motor_Brake(void);

#endif
