#ifndef LINE_FOLLOW_TASK_H_INCLUDED
#define LINE_FOLLOW_TASK_H_INCLUDED

#include <stdint.h>

/** 0 为串口图传，1 为单摄循迹。 */
#ifndef LINE_FOLLOW_ENABLE
#define LINE_FOLLOW_ENABLE 0
#endif

#define LINE_FOLLOW_CONTROL_MS 10U

#if LINE_FOLLOW_ENABLE
/** @brief 在 CPU0 上初始化底盘、IPM 和摄像头，随后可启动控制定时器。 */
void line_follow_task_init(void);

/** @brief 在 CPU0 主循环中尝试处理一张新图像。 */
void line_follow_task_poll(void);

/** @brief 在摄像头 1 的 VSYNC 中断中报告当前边沿。 */
void line_follow_task_camera_edge(uint8_t frame_complete);

/** @brief 在 CCU60_CH0 中断中执行一次底盘控制。 */
void line_follow_task_control_tick(void);
#endif

#endif
