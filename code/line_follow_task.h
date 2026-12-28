#ifndef LINE_FOLLOW_TASK_H_INCLUDED
#define LINE_FOLLOW_TASK_H_INCLUDED

#include <stdint.h>

/** 0 为串口图传，1 为单摄循迹。 */
#ifndef LINE_FOLLOW_ENABLE
#define LINE_FOLLOW_ENABLE 1
#endif

/* 0：原版选路；1：延迟选路、观察减速和出口丢失恢复。两种模式都保留诊断。 */
#ifndef LINE_FOLLOW_DELAYED_ROUTE_ENABLE
#define LINE_FOLLOW_DELAYED_ROUTE_ENABLE 0U
#endif

/* 1：只跟踪原线附近的入口，丢线停车；0：原来的全行评分，供对照测试。 */
#ifndef LINE_FOLLOW_ANTI_JUMP_ENABLE
#define LINE_FOLLOW_ANTI_JUMP_ENABLE 1U
#endif

/* 1：UART2 图传（配合 tools/track_view.py）；0：原 VOFA 17 通道。 */
#ifndef LINE_FOLLOW_IMAGE_TX_ENABLE
#define LINE_FOLLOW_IMAGE_TX_ENABLE 1U
#endif
#if LINE_FOLLOW_ENABLE && LINE_FOLLOW_IMAGE_TX_ENABLE
void line_image_tx_poll(void);  // 仅由 CPU1 主循环调用
#endif

/* 分项对照测试。轮速补偿优先保持差速，可能增大转弯半径。 */
#ifndef LINE_FOLLOW_CURVE_PREVIEW_ENABLE
#define LINE_FOLLOW_CURVE_PREVIEW_ENABLE 1U
#endif
#ifndef LINE_FOLLOW_TARGET_GUARD_ENABLE
#define LINE_FOLLOW_TARGET_GUARD_ENABLE 1U
#endif
#ifndef LINE_FOLLOW_WHEEL_LIMIT_ENABLE
#define LINE_FOLLOW_WHEEL_LIMIT_ENABLE 0U
#endif
#ifndef LINE_FOLLOW_TURN_SEARCH_ENABLE
#define LINE_FOLLOW_TURN_SEARCH_ENABLE 1U
#endif
#ifndef LINE_FOLLOW_EXIT_GRACE_ENABLE
#define LINE_FOLLOW_EXIT_GRACE_ENABLE 1U
#endif
/* 左右轮前进速度，单位为每 10 ms 的编码器计数。 */
#define FOLLOW_MIN_WHEEL_SPEED 100.0f
#define FOLLOW_MAX_WHEEL_SPEED 180.0f

/* 仅普通循迹使用短期路径，不能跨路口续行。 */
#ifndef LINE_FOLLOW_PATH_MEMORY_ENABLE
#define LINE_FOLLOW_PATH_MEMORY_ENABLE 1U
#endif
#define PATH_MEMORY_TIMEOUT_MS 100U
#define PATH_MEMORY_MIN_POINTS 5U
#define PATH_RECOVERY_FRAMES 2U
typedef enum {
    PATH_LIVE, PATH_MISSING, PATH_SHORT, PATH_NEAR,
    PATH_REVERSE, PATH_VERIFY, PATH_EXPIRED
} path_cause_t;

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
    STOP_CAMERA_NOT_READY = 10
} line_follow_stop_reason_t;

typedef struct {
    float left_target, left_speed, right_target, right_speed;
    uint8_t status, exit_mask, locked_exit;
    uint16_t pixel_count, ground_count, wide_rejects;
    line_follow_stop_reason_t reason;
    uint32_t lost_frames, frame_id, stop_events;
    float junction_x_m;  // 路口中心纵向距离，未检测到或投影失败为 -1
    uint16_t exit_lost_frames;  // 连续看到分叉但缺少已锁出口的帧数
    uint8_t using_memory, memory_points, path_cause;
    float path_age_ms;
    float age_ms;  // 首帧前为 -1
} line_follow_diagnostics_t;

/** 读取最近一次控制中断实际使用的快照，轮速统一前进为正。 */
void line_follow_get_diagnostics(line_follow_diagnostics_t *out);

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
