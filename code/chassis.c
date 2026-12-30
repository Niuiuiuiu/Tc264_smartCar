#include "chassis.h"
#include "car_cfg.h"
#include "motor_ctrl.h"
#include <math.h>

#define M_PI 3.14159265358979323846f

/* Target magnitudes are normalized to a 10 ms encoder interval. A stopped
 * wheel is a separate mode: never ramp through an unusable low speed. */
#define CHASSIS_PIVOT_ENTER       0.40f
#define CHASSIS_PIVOT_LEAVE       0.47f
#define CHASSIS_PIVOT_CONFIRM_S   0.025f
#define CHASSIS_RISE_10MS         9.0f
#define CHASSIS_FALL_10MS        14.0f

typedef struct {
    int pivot, candidate, side;
    float pending_s, high, low;
} chassis_motion_t;
static chassis_motion_t motion;

/* A camera command lasts about 20 ms. Require more than one such command
 * near either boundary. Very tight turns and straightening stay responsive.
 * On a direction change, release the old pivot before arming the other. */
static int chassis_pivot(int side, float ratio, float dt)
{
    int request = motion.pivot;
    int switched = motion.pivot && motion.pivot != side;
    if (switched || ratio >= .60f)
    {
        motion.pivot = motion.candidate = 0;
        motion.pending_s = 0.0f;
        return 0;
    }
    if (ratio < CHASSIS_PIVOT_ENTER) request = side;
    else if (ratio > CHASSIS_PIVOT_LEAVE) request = 0;

    if (request != motion.candidate) motion.pending_s = 0.0f;
    motion.candidate = request;
    if (request != motion.pivot)
    {
        motion.pending_s += dt;
        if (ratio < .20f || motion.pending_s >= CHASSIS_PIVOT_CONFIRM_S)
            motion.pivot = request;
    }
    else motion.pending_s = 0.0f;
    return motion.pivot;
}

extern motor_ctrl_t motor_left , motor_right;



//可能后面会加显示器或者按键之类
void chassis_init(void)
{
    motion = (chassis_motion_t){0};
    motor_ctrl_init();
}

void chassis_stop(void)
{
    motor_right.restart = (motor_restart_t){0};
    motion = (chassis_motion_t){0};
    motor_left.target_speed = motor_right.target_speed = 0.0f;
    drv_motor_set_duty(&motor_left.info, 0U);
    drv_motor_set_duty(&motor_right.info, 0U);
    lib_pid_reset(&motor_left.pid);
    lib_pid_reset(&motor_right.pid);
    drv_motor_get_encoder(&motor_left.info);
    drv_motor_get_encoder(&motor_right.info);
}

/* Preserve the requested turning ratio where possible. Bound the extra
 * differential introduced by the running floor on low-speed commands. */
void chassis_ctrl(float target_vel, float target_omega, float dt)
{
    if (!(dt > 0.0f) || !isfinite(dt) || !isfinite(target_vel) || !isfinite(target_omega))
    {
        chassis_stop();
        return;
    }
    const float scale = .01f * CAR_ENCODER_COUNTS_PER_WHEEL_REV /
                        (M_PI * CAR_WHEEL_DIAMETER_M);
    const float turn = target_omega * CAR_EFFECTIVE_TRACK_WIDTH_M * .5f;
    float left = (target_vel - turn) * scale;
    float right = (target_vel + turn) * scale;
    float lo = fminf(fabsf(left),fabsf(right));
    float hi = fmaxf(fabsf(left),fabsf(right));
    int side = fabsf(left) < fabsf(right) ? -1 : 1;
    if (hi <= 0.0f || !isfinite(hi))
    {
        chassis_stop();
        return;
    }
    const float interval = dt / .01f;
    const float floor_count = CAR_DRIVE_MIN_COUNTS_10MS;
    int reverse_inner = target_vel > 0.0f && (left < 0.0f || right < 0.0f);
    float ratio = reverse_inner ? 0.0f : lo / hi;
    int pivot = chassis_pivot(side,ratio,dt);
    if (pivot)
    {
        lo = 0.0f;
        hi = fmaxf(hi,floor_count);
    }
    else
    {
        float raw_high = hi;
        float scaled = floor_count / fmaxf(.01f,ratio);
        /* Scale the small-error differential with the running floor so
         * doubling that floor does not halve the steering response. */
        float delta = hi-lo;
        float room = CAR_DRIVE_MAX_COUNTS_10MS - floor_count;
        float bound = floor_count + fminf(2.1f*delta,.75f*room+.25f*delta);
        hi = fmaxf(hi,fminf(scaled,bound));
        /* Ease the outer wheel down during pivot confirmation, before the
         * inner target steps from the running floor to zero. */
        if (motion.candidate) hi = fminf(hi,fmaxf(raw_high,floor_count+32.0f));
        lo = fmaxf(floor_count,fminf(lo,CAR_DRIVE_MAX_COUNTS_10MS*ratio));
    }
    hi = fminf(hi,CAR_DRIVE_MAX_COUNTS_10MS);

    /* Rate-limit the running magnitudes, keeping the inner wheel at zero
     * during a pivot. A sign change cancels old steering immediately. */
    float rise = CHASSIS_RISE_10MS * interval;
    float prev_high = fmaxf(floor_count,motion.high);
    float prev_low = fmaxf(floor_count,motion.low);
    if (motion.side != side) prev_high = prev_low;
    lo = fminf(lo,prev_low + rise);
    hi = fminf(hi,prev_high + rise);
    /* Permit common braking on both wheels. Holding the outside wheel
     * at cruise while the inside drops to its floor creates an unwanted turn. */
    if (hi > lo && motion.side == side && !pivot)
    {
        float drop = fmaxf(CHASSIS_FALL_10MS*interval,prev_low-lo);
        hi = fmaxf(hi,prev_high-drop);
    }
    if (left == right) hi = lo;
    /* During the last right exit the inside wheel may still be stationary.
     * Hold back only the outside left wheel for the first six restart ticks.
     * Use the previous encoder sample; motor_ctrl reads this tick exactly once. */
    const motor_restart_t *r = &motor_right.restart;
    if (r->enabled && r->stopped_ticks >= MOTOR_RESTART_STOP_TICKS &&
        r->drive_ticks < MOTOR_RESTART_BOOST_TICKS && !pivot && side > 0 &&
        left > right && right > 0.0f && dt >= .008f && dt <= .012f &&
        fabsf((float)motor_right.info.speed) < MOTOR_RESTART_CUTOFF)
        hi = fminf(hi, fmaxf(lo, floor_count + 15.0f));
    motion.low = lo;
    motion.high = hi;
    motion.side = side;
    /* A forward command can never turn a small negative inner request into
     * a full reverse command, including during a pivot-side transition. */
    left = (left < 0.0f && !reverse_inner ? -1.0f : 1.0f) * (side < 0 ? lo : hi) * interval;
    right = (right < 0.0f && !reverse_inner ? -1.0f : 1.0f) * (side < 0 ? hi : lo) * interval;
    /* Clear stored drive torque on a stopped inside wheel. Its speed
     * feedback stays active and the encoder is still sampled exactly once. */
    if (left == 0.0f) lib_pid_reset(&motor_left.pid);
    if (right == 0.0f) lib_pid_reset(&motor_right.pid);
    motor_ctrl(&motor_left, left, dt);
    motor_ctrl(&motor_right, -right, dt);
}
