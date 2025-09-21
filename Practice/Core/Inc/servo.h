#ifndef SERVO_H
#define SERVO_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

// Keep your current values from main.c
#define SERVO_MIN     70
#define SERVO_LEFT    80
#define SERVO_CENTER  150
#define SERVO_RIGHT   220
#define SERVO_MAX     230

// Provided by CubeMX in main.c; we only reference it here
extern TIM_HandleTypeDef htim8;

// Owned by main.c; we update it
extern volatile uint16_t servo_duty;

// API
void servo_write(uint16_t duty);

#endif
