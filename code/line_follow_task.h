#ifndef LINE_FOLLOW_TASK_H_INCLUDED
#define LINE_FOLLOW_TASK_H_INCLUDED

#include <stdint.h>

/** 0 为串口图传，1 为单摄循迹。 */
#ifndef LINE_FOLLOW_ENABLE
#define LINE_FOLLOW_ENABLE 1
#endif

#ifndef LINE_FOLLOW_IMAGE_TX_ENABLE
#define LINE_FOLLOW_IMAGE_TX_ENABLE 1U
#endif
/* 0 restores the original local line follower and original TC01 packets. */
#ifndef LINE_FOLLOW_ROUTE_ENABLE
#define LINE_FOLLOW_ROUTE_ENABLE 1U
#endif
#if LINE_FOLLOW_ENABLE && LINE_FOLLOW_IMAGE_TX_ENABLE
void line_image_tx_poll(void);
#endif

#ifndef LINE_FOLLOW_ANTI_JUMP_ENABLE
#define LINE_FOLLOW_ANTI_JUMP_ENABLE 1U
#endif
#define LINE_ENTRY_JUMP_LIMIT_PX 80
#define LINE_ENTRY_RESEARCH_PX 40
#define LINE_JUMP_HOLD_MS 100U
#define LINE_JUMP_RECOVERY_MS 300U
#define LINE_JUMP_RECOVERY_VEL 0.28f

#define LINE_FOLLOW_CONTROL_MS 10U

#if LINE_FOLLOW_ENABLE
/** VOFA I9，数值固定。一次停车保留首次原因，恢复行驶后清零。 */
typedef enum {
    STOP_NONE = 0,
    STOP_NO_LINE = 1,
    STOP_IPM_FAILED = 2,
    STOP_NO_TARGET = 3,
    STOP_EXIT_LOST = 4,
    STOP_ROUTE_MISMATCH = 5,
    STOP_CAMERA_TIMEOUT = 6,
    STOP_CONTROL_TIMEOUT = 7,
    STOP_FINISH = 8,
    STOP_INVALID_PARAM = 9,
    STOP_CAMERA_NOT_READY = 10,
    /* Older TC01 recordings use 11 and 12 for other conditions. */
    STOP_STALL_LEFT = 13,
    STOP_STALL_RIGHT = 14,
    STOP_STALL_BOTH = 15
} line_follow_stop_reason_t;

#if LINE_FOLLOW_ROUTE_ENABLE
/* Signed millimetres, positive on the left. -128 means unobserved.
 * Margins are measured to the inner tyre edges, positive inside. */
typedef struct {
    int8_t front_y, rear_y, front_gap, rear_gap;
    uint8_t action;
    uint16_t frames, both, risk;
} line_clearance_t;
#endif

typedef struct {
    float left_target, left_speed, right_target, right_speed;
    uint8_t status, exit_mask, locked_exit;
    uint16_t pixel_count, ground_count, wide_rejects;
    line_follow_stop_reason_t reason;
    uint32_t lost_frames, frame_id, stop_events;
    float junction_x_m;  // 路口中心纵向距离，未检测到或投影失败为 -1
    uint16_t exit_lost_frames;  // 连续看到分叉但缺少已锁出口的帧数
    uint8_t jump_state; // 0 normal, 1 research, 2 hold, 3 expired
    uint16_t jump_ms;
    uint8_t route_state, route_visit, route_hits, route_flags;
    uint16_t route_progress_cm, route_age_ms;
    /* STM elapsed time, microseconds. Values saturate at 65535. */
    uint16_t detect_us, route_us, work_us, control_us;
#if LINE_FOLLOW_ROUTE_ENABLE
    line_clearance_t clearance;
#endif
    float age_ms;  // 首帧前为 -1
} line_follow_diagnostics_t;

/** 读取最近一次控制中断实际使用的快照，轮速统一前进为正。 */
void line_follow_get_diagnostics(line_follow_diagnostics_t *out);

/** @brief 在 CPU0 上初始化底盘、IPM 和摄像头，随后可启动控制定时器。 */
void line_follow_task_init(void);

/* Call once after peripheral setup, just before enabling the PIT. */
void line_follow_task_prepare_control(void);

/** @brief 在 CPU0 主循环中尝试处理一张新图像。 */
void line_follow_task_poll(void);

/** @brief 在摄像头 1 的 VSYNC 中断中报告当前边沿。 */
void line_follow_task_camera_edge(uint8_t frame_complete);

/** @brief 在 CCU60_CH0 中断中执行一次底盘控制。 */
void line_follow_task_control_tick(void);
#endif

#endif
