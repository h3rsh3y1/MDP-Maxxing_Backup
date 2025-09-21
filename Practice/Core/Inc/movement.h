#ifndef MOVEMENT_H
#define MOVEMENT_H

#include <stdint.h>

/**
 * High-level movement primitives.
 * These are blocking (they wait until the motion is finished).
 * Distance is in centimeters; angles are in degrees (positive = left).
 */
void moveCarStraight(float distance_cm);
void moveCarLeft(float angle_deg);
void moveCarRight(float angle_deg);
void moveCarStop(void);

/* ===== Globals consumed/updated by movement.c =====
   Make sure the matching definitions in main.c are *not* static,
   so these externs link correctly. (Change `static int pwmL_pct` to `int pwmL_pct`, etc.)
*/
extern volatile int       e_brake;
extern volatile int       times_acceptable;
extern volatile int32_t   leftTarget, rightTarget;
extern volatile int32_t   leftEncoderVal, rightEncoderVal;
extern volatile float     target_angle_deg;
extern volatile float     yaw_angle_deg;
/* These are used to zero out motor demand when finishing. */
extern int                pwmL_pct, pwmR_pct;

#endif /* MOVEMENT_H */
