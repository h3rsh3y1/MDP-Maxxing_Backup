/*
 * pid.c
 *
 *  Created on: Sep 13, 2025
 *      Author: harshalghate
 */


#include <math.h>
#include <stdlib.h>
#include "pid.h"

// Defined in main.c:
extern volatile int times_acceptable;

// Copied from your main.c (remove the 'static' and keep logic identical)
int PID_Control_pos(int errorTicks)
{
    int mag = errorTicks;
    int sgn = (mag >= 0) ? +1 : -1;
    mag = abs(mag);

    int out;
    if      (mag > 2000) out = 75;
    else if (mag >  500) out = 55;
    else if (mag >  200) out = 40;
    else if (mag >  100) out = 30;
    else if (mag >    2) { times_acceptable++; out = 22; }
    else                 { times_acceptable++; out = 0;  }

    return sgn * out;
}

// Copied from your main.c (remove 'static')
int PID_Control_angle(float errorDeg)
{
    int sgn = (errorDeg >= 0.0f) ? +1 : -1;
    float magf = fabsf(errorDeg);
    int out;

    if      (magf > 30.0f) out = 85;
    else if (magf > 20.0f) out = 65;
    else if (magf > 15.0f) out = 53;
    else if (magf > 10.0f) out = 45;
    else if (magf >  6.0f) out = 48;
    else if (magf >  3.0f) out = 40;
    else if (magf >  1.0f) { out = 40; times_acceptable++; } // ++ small but nonzero
    else                   { out = 0;  times_acceptable++; } // ++ on target

    return sgn * out;
}
