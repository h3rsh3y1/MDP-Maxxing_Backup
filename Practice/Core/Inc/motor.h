#ifndef MOTOR_H
#define MOTOR_H

#include "stm32f4xx_hal.h"

// Provided by CubeMX in main.c:
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim9;

// Direction bits live in main.c:
extern volatile int8_t MOTOR_DIR_A; // -1 or +1
extern volatile int8_t MOTOR_DIR_B;

// Your existing minimum effective PWM (from main.c)
#define PWM_MIN_EFF 40

void MotorA_SetSpeed(int speed_percent); // -100..100
void MotorB_SetSpeed(int speed_percent); // -100..100

#endif
