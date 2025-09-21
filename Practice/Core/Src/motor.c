/*
 * motor.c
 *
 *  Created on: Sep 13, 2025
 *      Author: harshalghate
 */


#include "motor.h"

// Private helper (moved from main.c; keep it file-local)
static inline int apply_deadband_min(int pct) {
    if (pct == 0) return 0;
    int s = (pct > 0) ? +1 : -1;
    int mag = pct * s;
    if (mag < PWM_MIN_EFF) mag = PWM_MIN_EFF;
    if (mag > 100)         mag = 100;
    return s * mag;
}

// Copied exactly from your main.c (no logic change)
void MotorA_SetSpeed(int speed_percent)   // -100..100
{
    speed_percent = apply_deadband_min(speed_percent);
    speed_percent *= MOTOR_DIR_A;

    if (speed_percent > 100) speed_percent = 100;
    if (speed_percent < -100) speed_percent = -100;

    uint32_t arr  = __HAL_TIM_GET_AUTORELOAD(&htim4);
    uint32_t mag  = (speed_percent < 0) ? -speed_percent : speed_percent;
    uint32_t duty = (mag * arr) / 100U;

    if (speed_percent > 0) {
        // Forward: PB9 (CH4) PWM, PB8 (CH3) low
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, duty);
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0);
    } else if (speed_percent < 0) {
        // Reverse: PB8 (CH3) PWM, PB9 (CH4) low
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, duty);
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
    } else {
        // Coast
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0);
    }
}

void MotorB_SetSpeed(int speed_percent)   // -100..100
{
    speed_percent = apply_deadband_min(speed_percent);
    speed_percent *= MOTOR_DIR_B;

    if (speed_percent > 100) speed_percent = 100;
    if (speed_percent < -100) speed_percent = -100;

    uint32_t arr  = __HAL_TIM_GET_AUTORELOAD(&htim9);
    uint32_t mag  = (speed_percent < 0) ? -speed_percent : speed_percent;
    uint32_t duty = (mag * arr) / 100U;

    if (speed_percent > 0) {
        // Forward: PE6 (CH2) PWM, PE5 (CH1) low
        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, duty);
        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, 0);
    } else if (speed_percent < 0) {
        // Reverse: PE5 (CH1) PWM, PE6 (CH2) low
        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, duty);
        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, 0);
    } else {
        // Coast
        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, 0);
    }
}
