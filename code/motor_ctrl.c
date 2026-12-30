#include "motor_ctrl.h"
#include "drv_motor.h"
#include "lib_pid.h"
#include "lib_math.h"
#include "car_cfg.h"
#include <math.h>
#include <stdlib.h>

#define FFRUN_LEFT 570 //转起来后保留的基础pwm（不存方向）
#define FFRUN_RIGHT 550
#define FF_START_LEFT 1300 //静止时的前馈总量（不存方向）
#define FF_START_RIGHT 1070
#define V_FADE 60.0f
#define V_COMPENSATE 120.0f
#define LEFT_FF_SLOPE 3.0f
#ifndef LEFT_VARIABLE_I
#define LEFT_VARIABLE_I 0U   // 第一轮只测前馈，第二轮改为 1U
#endif
#define LEFT_KP 1.6f         // 确认稳定后再依次试 1.4、1.6、1.8

motor_ctrl_t motor_left;
motor_ctrl_t motor_right;

void motor_ctrl_init(void){            //阻力较大电机以i项驱动为主 p太大速度曲线尖刺太大
    drv_motor_init(&motor_left.info,MOTOR_LEFT_PWM,MOTOR_LEFT_DIR,LEFT,MOTOR_LEFT_ENCODER_TIM,
        MOTOR_LEFT_ENCODER_CH1,MOTOR_LEFT_ENCODER_CH2);
    lib_pid_init(&motor_left.pid, LEFT_KP, 2.0f, 0.0f,1.0f, 0.0f, (float)PWM_DUTY_MAX, 0.0f,
                                        -(float)PWM_DUTY_MAX, (float)PWM_DUTY_MAX, 1225.0f);
    motor_left.ff_run = FFRUN_LEFT;
    motor_left.ff_start = FF_START_LEFT;
    motor_left.ff_slope = LEFT_FF_SLOPE;
    motor_left.variable_i = LEFT_VARIABLE_I;
    motor_left.feedforward = 0.0f;
    motor_left.integral_alpha = 1.0f;
    drv_motor_init(&motor_right.info,MOTOR_RIGHT_PWM,MOTOR_RIGHT_DIR,RIGHT,MOTOR_RIGHT_ENCODER_TIM,
        MOTOR_RIGHT_ENCODER_CH1,MOTOR_RIGHT_ENCODER_CH2);
    lib_pid_init(&motor_right.pid, 0.9f, 1.8f, 0.0f,1.0f, 0.0f, (float)PWM_DUTY_MAX, 0.0f,
                                        -(float)PWM_DUTY_MAX, (float)PWM_DUTY_MAX, 1225.0f);
    motor_right.ff_run = FFRUN_RIGHT;
    motor_right.ff_start = FF_START_RIGHT;
    motor_right.ff_slope = 0.0f;
    motor_right.variable_i = 0U;
    motor_right.feedforward = 0.0f;
    motor_right.integral_alpha = 1.0f;
    motor_right.restart = (motor_restart_t){0};
}

/** 动态前馈计算函数 */
static float motor_calc_speed_feedforward(motor_ctrl_t *motor){
    if(motor->target_speed == 0.0f){return 0.0f;}
    float target_abs = fabsf(motor->target_speed);
    float speed = fabsf((float)motor->info.speed);
    float signed_speed = motor->target_speed > 0.0f ? (float)motor->info.speed : -(float)motor->info.speed;
    float end = fminf(V_COMPENSATE, 0.85f * target_abs);
    float ff = motor->ff_run;
    if (speed < V_FADE)
    {
        // 低目标速度和零斜率均保留原启动曲线。
        float mid = ff + motor->ff_slope * fmaxf(0.0f, end - V_FADE);
        ff = mid + (motor->ff_start - mid) * (1.0f - speed / V_FADE);
    }
    else if (speed < end)
    {
        ff += motor->ff_slope * (end - speed);
    }
    // 低目标速度按比例衰减前馈，避免急弯低速时被启动前馈猛踹回高速。
    if (target_abs < V_FADE)
    {
        ff *= target_abs / V_FADE;
    }
    // 实测速度高于目标速度（需要减速）时平缓撤掉前馈，不与制动反向对抗。
    if (signed_speed > target_abs)
    {
        float brake_fade = 1.0f - fminf(1.0f, (signed_speed - target_abs) / 15.0f);
        ff *= brake_fade;
    }
    return motor->target_speed > 0.0f ? ff : -ff;
}

static float motor_integral_alpha(const motor_ctrl_t *motor)
{
    float error = motor->target_speed - (float)motor->info.speed;
    // 误差反向时允许积分全速回落。
    if (!motor->variable_i || error * motor->pid.integral < 0.0f) return 1.0f;
    return 1.0f - 0.75f * lib_clamp((fabsf(error) - 20.0f) / 60.0f, 0.0f, 1.0f);
}

/* The right drive is negative for forward motion. Count only real pivot
 * samples, then wait two ticks for the normal feedforward to work. A moving
 * wheel, a cancelled demand or the eighth tick ends this one-shot window. */
#define RESTART_END_TICKS (MOTOR_RESTART_WAIT_TICKS + MOTOR_RESTART_BOOST_TICKS)
#define RESTART_PWM       180.0f

/* A fault exhausts this lock's allowance even if vision returns. */
static void right_restart_cancel(void)
{
    motor_right.restart = (motor_restart_t){.drive_ticks = RESTART_END_TICKS};
}

static float right_restart_ff(float target, float dt)
{
    motor_restart_t *r = &motor_right.restart;
    float speed = fabsf((float)motor_right.info.speed);
    if (r->drive_ticks >= RESTART_END_TICKS) return 0.0f;
    if (dt < .008f || dt > .012f || !isfinite(target) || target > 0.0f ||
        fabsf((float)motor_left.info.speed) > CAR_ENCODER_STEP_LIMIT)
    {
        right_restart_cancel();
        return 0.0f;
    }
    if (!r->drive_ticks && target == 0.0f)
    {
        if (speed >= 20.0f) r->stopped_ticks = 0U;
        else if (r->stopped_ticks < MOTOR_RESTART_STOP_TICKS) ++r->stopped_ticks;
        return 0.0f;
    }
    if (r->stopped_ticks < MOTOR_RESTART_STOP_TICKS)
    {
        r->stopped_ticks = 0U;
        return 0.0f;
    }
    if (target > -.75f * CAR_DRIVE_MIN_COUNTS_10MS || speed >= MOTOR_RESTART_CUTOFF)
    {
        right_restart_cancel();
        return 0.0f;
    }
    if (++r->drive_ticks <= MOTOR_RESTART_WAIT_TICKS) return 0.0f;
    return -RESTART_PWM * (1.0f - speed / MOTOR_RESTART_CUTOFF);
}

void motor_ctrl(motor_ctrl_t *motor, float target_speed,float dt)
{
    float speed;
    float pwm;

    // Reject invalid parameters before reading or clearing the encoder.
    if (motor == NULL || !isfinite(dt) || dt <= 0.0f) {
        if (motor_right.restart.enabled) right_restart_cancel();
        return;
    }

    drv_motor_get_encoder(&motor->info);
    speed = -(float)motor->info.encode ;   //读原始编码器值轮子顺时针转为正，取个反
    if (speed > (float)INT16_MAX) {
        speed = (float)INT16_MAX;
    } else if (speed < (float)INT16_MIN) {
        speed = (float)INT16_MIN;
    }
    motor->info.speed = (int16_t)speed;

    motor->target_speed = target_speed;
    /* Preserve the raw measurement for diagnosis. Never let an invalid
     * count become a large torque demand, even for a single control tick. */
    if (fabsf(speed) > CAR_ENCODER_STEP_LIMIT)
    {
        if (motor_right.restart.enabled) right_restart_cancel();
        motor->feedforward = 0.0f;
        motor->info.pwm_output = 0;
        lib_pid_reset(&motor->pid);
        drv_motor_set_duty(&motor->info, 0U);
        return;
    }
    motor->feedforward = motor_calc_speed_feedforward(motor);
    if (motor == &motor_right)
    {
        if (motor->restart.enabled) motor->feedforward += right_restart_ff(target_speed,dt);
        else if (motor->restart.stopped_ticks || motor->restart.drive_ticks) right_restart_cancel();
    }
    motor->integral_alpha = motor_integral_alpha(motor);
    pwm = lib_pid_ff_calc_scaled(&motor->pid, target_speed, (float)motor->info.speed,
        motor->feedforward, 0.0f, dt, motor->integral_alpha);
    if (!isfinite(pwm)) {
        if (motor_right.restart.enabled) right_restart_cancel();
        lib_pid_reset(&motor->pid);
        drv_motor_set_duty(&motor->info, 0U);
        return;
    }
    if (pwm > (float)PWM_DUTY_MAX) {
        pwm = (float)PWM_DUTY_MAX;
    } else if (pwm < -(float)PWM_DUTY_MAX) {
        pwm = -(float)PWM_DUTY_MAX;
    }
    motor->info.pwm_output = (int16_t)pwm;
    if(motor->info.pwm_output >= 0){ drv_motor_set_dir(&motor->info, LEFT);}
    else{drv_motor_set_dir(&motor->info, RIGHT);}
    drv_motor_set_duty(&motor->info, abs(motor->info.pwm_output));
}
