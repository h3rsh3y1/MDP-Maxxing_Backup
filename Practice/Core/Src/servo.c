/*
 * servo.c
 *
 *  Created on: Sep 13, 2025
 *      Author: harshalghate
 */


#include "servo.h"

// Implementation copied exactly from your main.c
void servo_write(uint16_t duty)
{
    if ((int)duty < SERVO_MIN) duty = SERVO_MIN;
    if ((int)duty > SERVO_MAX) duty = SERVO_MAX;
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, duty);
    servo_duty = duty;
}
