#ifndef _MOTOR_CTRL_H_
#define _MOTOR_CTRL_H_

#include "drv_motor.h"
#include "lib_pid.h"

typedef struct{
    motor_info info;
    lib_pid_t pid;
    float target_speed;
} motor_ctrl_t;

/**
 * @brief 初始化两个电机实例
 */
void motor_ctrl_init(void);

/**
 * @brief 执行一次电机速度闭环，并叠加第一前馈。
 * @param[in,out] motor 电机实例，包含编码器反馈和 PID 状态。
 * @param[in] target_speed 当前控制周期内的目标编码器计数，带方向符号。
 * @param[in] ff_g 第一前馈输入。默认增益为 1，直接传带方向符号的 PWM 数值。
 *                 无前馈时传 0.0f。
 * @param[in] dt 控制周期，单位为秒，必须大于 0。
 */
void motor_ctrl(motor_ctrl_t *motor, float target_speed, float ff_g, float dt);






#endif /* _MOTOR_CTRL_H_ */
