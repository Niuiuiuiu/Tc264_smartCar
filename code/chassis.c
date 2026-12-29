#include "chassis.h"
#include "car_cfg.h"
#include "motor_ctrl.h"
#include <math.h>

#define M_PI 3.14159265358979323846f

#define CHASSIS_INNER_WHEEL_STOP_COUNT 40.0f // 10 ms内侧轮置零阈值
#define CHASSIS_OUTER_WHEEL_MIN_COUNT 60.0f // 10 ms外侧轮最低目标计数

extern motor_ctrl_t motor_left , motor_right;



//可能后面会加显示器或者按键之类
void chassis_init(void)
{
    motor_ctrl_init();
}

void chassis_stop(void)
{
    drv_motor_set_duty(&motor_left.info, 0U);
    drv_motor_set_duty(&motor_right.info, 0U);
    lib_pid_reset(&motor_left.pid);
    lib_pid_reset(&motor_right.pid);
    drv_motor_get_encoder(&motor_left.info);
    drv_motor_get_encoder(&motor_right.info);
}

void chassis_ctrl(float target_vel,float target_omega, float dt){

    float target_speed_left = ((target_vel - target_omega * 
        CAR_EFFECTIVE_TRACK_WIDTH_M * 0.5f) );
    float target_speed_right = ((target_vel + target_omega *
         CAR_EFFECTIVE_TRACK_WIDTH_M * 0.5f) );

    float target_count_left = target_speed_left * dt * CAR_ENCODER_COUNTS_PER_WHEEL_REV
        / (2.0f * M_PI * CAR_WHEEL_RADIUS_M);
    float target_count_right = target_speed_right * dt * CAR_ENCODER_COUNTS_PER_WHEEL_REV
        / (2.0f * M_PI * CAR_WHEEL_RADIUS_M);

    /* 两侧计数绝对值的最大值。 */
    float max_count = fmaxf(fabsf(target_count_left),
                        fabsf(target_count_right));

    /* 超限时，两侧等比例缩小，保留正负方向。 */
    if (max_count > CAR_ENCODER_MAX_COUNTS_PER_DT)
    {
        float scale = CAR_ENCODER_MAX_COUNTS_PER_DT / max_count;

        target_count_left  *= scale;
        target_count_right *= scale;
    }

    /* 急弯时将难以稳定执行的内侧轮低速目标置零，仍由速度环闭环控制。
     * 阈值按10 ms计数定义，随控制周期等比例换算。 */
    float inner_stop_count = CHASSIS_INNER_WHEEL_STOP_COUNT * (dt / 0.01f);
    float outer_min_count = CHASSIS_OUTER_WHEEL_MIN_COUNT * (dt / 0.01f);
    if (dt > 0.0f && target_count_left >= 0.0f && target_count_right >= 0.0f)
    {
        if (target_count_left < inner_stop_count && target_count_right >= outer_min_count)
        {
            target_count_left = 0.0f;
        }
        else if (target_count_right < inner_stop_count && target_count_left >= outer_min_count)
        {
            target_count_right = 0.0f;
        }
    }

    motor_ctrl(&motor_left, target_count_left, dt);
    motor_ctrl(&motor_right, -target_count_right, dt);
}
