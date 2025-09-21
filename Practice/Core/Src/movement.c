#include "movement.h"
#include "cmsis_os.h"    // osDelay
#include "servo.h"       // SERVO_* and servo_write()

/* ===== Local configuration =====
   You used 75 ticks per centimeter originally — keep that default.
   If you want to override at build time, compile with -DTICKS_PER_CM=NN.
*/
#ifndef TICKS_PER_CM
#define TICKS_PER_CM 75
#endif

/* ===== External state from main.c (definitions must be non-static there) ===== */
extern volatile int       e_brake;
extern volatile int       times_acceptable;
extern volatile int32_t   leftTarget, rightTarget;
extern volatile int32_t   leftEncoderVal, rightEncoderVal;
extern volatile float     target_angle_deg;
extern volatile float     yaw_angle_deg;
extern int pwmL_pct, pwmR_pct;
extern volatile int turning;
/* ---- Internal: small gating helper copied from your main.c ---- */
// movement.c
// main.c
int finishCheck(void)
{
    // --- tune these two ---
    const float HEAD_OK_DEG = 3.0f;   // acceptable heading error
    const int   HOLD_MS     = 5;     // consecutive ms inside tolerance

    static int head_ok_ctr = 0;

    // Compute heading error in degrees
    float err_heading = (target_angle_deg - yaw_angle_deg);

    // Count consecutive ms that heading is inside tolerance
    if (fabsf(err_heading) < HEAD_OK_DEG) head_ok_ctr++;
    else                                  head_ok_ctr = 0;

    if (!turning) {
        // ===== Straight move: require both distance & heading to be stable
    	        // ===== Straight move: distance-only finish (no heading hold)
    	        if (times_acceptable > 20) {
    	             e_brake = 1;
    	             pwmL_pct = pwmR_pct = 0;
    	             leftTarget  = leftEncoderVal;
    	             rightTarget = rightEncoderVal;
    	             times_acceptable = 0;

    	            head_ok_ctr = 0;
    	            osDelay(10);   // optional tiny settle
    	             return 0;
    	         }
        return 1;                     // keep going
    } else {

        if (head_ok_ctr >= HOLD_MS) {
            e_brake = 1;
            pwmL_pct = pwmR_pct = 0;
            leftTarget  = leftEncoderVal;
            rightTarget = rightEncoderVal;
            times_acceptable = 0;
            head_ok_ctr = 0;
            turning = 0;              // clear the flag
            osDelay(10);
            return 0;
        }
        return 1;
    }
}


/* ----- High-level moves (distance in cm; angles in deg) ----- */
void moveCarStraight(float distance_cm)
{
	turning=0;
    /* Center steering, brief settle, then set encoder targets as "current + delta". */
    servo_write(SERVO_CENTER);
    osDelay(75);
    target_angle_deg = yaw_angle_deg;
    e_brake = 0;
    times_acceptable = 0;

    leftTarget  = leftEncoderVal  + (int32_t)(distance_cm * TICKS_PER_CM);
    rightTarget = rightEncoderVal + (int32_t)(distance_cm * TICKS_PER_CM);

    while (finishCheck()) {
        osDelay(1);
    }
}

void moveCarStop(void)
{
    e_brake = 1;
    turning=0;
    servo_write(SERVO_CENTER);
    osDelay(200);
}

void moveCarRight(float angle_deg)
{
	turning=1;
    /* Hard-right preset via servo, then drive until PID declares acceptable. */
    servo_write(SERVO_RIGHT);
    osDelay(5);
    e_brake = 0;
    times_acceptable = 0;

    target_angle_deg -= angle_deg;

    while (finishCheck()) {
        osDelay(1);
    }

    /* Reset integrated angle like your original code. */
    yaw_angle_deg = 0.0f;
}

void moveCarLeft(float angle_deg)
{
	turning=1;
    /* Hard-left preset via servo, then drive until PID declares acceptable. */
    servo_write(SERVO_LEFT);
    osDelay(5);
    e_brake = 0;
    times_acceptable = 0;

    target_angle_deg += angle_deg;

    while (finishCheck()) {
        osDelay(1);
    }

    /* Reset integrated angle like your original code. */
    yaw_angle_deg = 0.0f;
}
