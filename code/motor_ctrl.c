#include "motor_ctrl.h"
#include "drv_motor.h"
#include "lib_pid.h"
#include "lib_math.h"
#include "car_cfg.h"
#include <math.h>
#include <stdlib.h>

#define FFRUN_LEFT 650 //转起来后保留的基础pwm（不存方向）
#define FFRUN_RIGHT 550
#define FF_START_LEFT 1300 //静止时的前馈总量（不存方向）
#define FF_START_RIGHT 1070
#define V_FADE 60 //额外补偿完全去掉时的轮速

motor_ctrl_t motor_left;
motor_ctrl_t motor_right;

//AI给了一版参数 左轮 Kp=1.2、Ki=2.0，右轮 Kp=0.9、Ki=2.3。左轮 +750、右轮 -550 的固定前馈。
//我自己的参数，左轮 Kp=3.0、Ki=4.0，右轮 Kp=3.0、Ki=3.5。
void motor_ctrl_init(void){            //阻力较大电机以i项驱动为主 p太大速度曲线尖刺太大
    drv_motor_init(&motor_left.info,MOTOR_LEFT_PWM,MOTOR_LEFT_DIR,LEFT,MOTOR_LEFT_ENCODER_TIM,
        MOTOR_LEFT_ENCODER_CH1,MOTOR_LEFT_ENCODER_CH2);
    lib_pid_init(&motor_left.pid, 1.2f, 2.0f, 0.0f,1.0f, 0.0f, (float)PWM_DUTY_MAX, 0.0f,
                                        -(float)PWM_DUTY_MAX, (float)PWM_DUTY_MAX, 1225.0f);
    motor_left.ff_run = FFRUN_LEFT;
    motor_left.ff_start = FF_START_LEFT;
    drv_motor_init(&motor_right.info,MOTOR_RIGHT_PWM,MOTOR_RIGHT_DIR,RIGHT,MOTOR_RIGHT_ENCODER_TIM,
        MOTOR_RIGHT_ENCODER_CH1,MOTOR_RIGHT_ENCODER_CH2);
    lib_pid_init(&motor_right.pid, 0.9f, 2.3f, 0.0f,1.0f, 0.0f, (float)PWM_DUTY_MAX, 0.0f,
                                        -(float)PWM_DUTY_MAX, (float)PWM_DUTY_MAX, 1225.0f);
    motor_right.ff_run = FFRUN_RIGHT;
    motor_right.ff_start = FF_START_RIGHT;
}

/** 动态前馈计算函数 */
static float motor_calc_speed_feedforward(motor_ctrl_t *motor){
    if(motor->target_speed == 0.0f){return 0.0f;}
    float ff_run = motor->ff_run;
    float ff_start = motor->ff_start;
    float speed_ratio = fabsf(motor->info.speed) / V_FADE;
    float abs_feedforward = ff_run + (ff_start - ff_run) * lib_clamp(1.0f - speed_ratio, 0.0f, 1.0f);
    return motor->target_speed > 0.0f ? abs_feedforward : -abs_feedforward;

}

void motor_ctrl(motor_ctrl_t *motor, float target_speed,float dt)
{
    float speed;
    float pwm;

    // Reject invalid parameters before reading or clearing the encoder.
    if (motor == NULL || !isfinite(dt) || dt <= 0.0f) {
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
    const float ff_g = motor_calc_speed_feedforward(motor);
    pwm = lib_pid_ff_calc(&motor->pid, target_speed, (float)motor->info.speed,
        ff_g, 0.0f, dt);
    if (!isfinite(pwm)) {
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
