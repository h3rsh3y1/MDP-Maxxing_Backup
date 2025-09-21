/*
 * pid.h
 *
 *  Created on: Sep 13, 2025
 *      Author: harshalghate
 */

#ifndef PID_H
#define PID_H

int PID_Control_pos(int errorTicks);   // returns signed % speed
int PID_Control_angle(float errorDeg); // returns signed % speed

#endif
