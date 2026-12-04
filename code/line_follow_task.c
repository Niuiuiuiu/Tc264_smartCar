#include "line_follow_task.h"

#if LINE_FOLLOW_ENABLE
#include "chassis.h"
#include "pure_pursuit.h"
#include "zf_common_interrupt.h"
#include "IfxStm.h"
#include "IfxStm_reg.h"

#define LINE_FOLLOW_FRAME_TIMEOUT_MS 100U
#define LINE_FOLLOW_LOOKAHEAD_M      0.30f
#define LINE_FOLLOW_CRUISE_MPS       0.20f
#define LINE_FOLLOW_JUNCTION_MPS     0.12f
#define LINE_FOLLOW_MAX_OMEGA_RADPS  2.0f
#define LINE_FOLLOW_CLEAR_FRAMES     3U

#define PATH_CAPACITY (sizeof(points) / sizeof(points[0]))

static const pure_pursuit_config_t s_config = {
    LINE_FOLLOW_LOOKAHEAD_M,
    LINE_FOLLOW_CRUISE_MPS,
    LINE_FOLLOW_JUNCTION_MPS,
    LINE_FOLLOW_MAX_OMEGA_RADPS,
    LINE_FOLLOW_CLEAR_FRAMES
};

static pure_pursuit_state_t s_pursuit;
static ipm_ground_point_t s_path[PATH_CAPACITY + 1U]; /* Last slot: junction center. */
static uint8_t s_camera_ready;
static float s_tick_seconds;
static uint32_t s_timeout_ticks;
static uint32_t s_last_control_tick;
static uint32_t s_last_frame_tick;

typedef struct
{
    pure_pursuit_command_t command;
    uint32_t frame_tick;
    pure_pursuit_status_t status;
} line_follow_setpoint_t;

/* A short CPU0 interrupt lock makes the command and its timestamp indivisible. */
static volatile line_follow_setpoint_t s_setpoint;

static void publish_setpoint(const line_follow_setpoint_t *setpoint)
{
    uint32 mask = interrupt_global_disable();
    s_setpoint = *setpoint;
    interrupt_global_enable(mask);
}

static size_t build_ground_path(size_t count, const junction_result_t *junction)
{
    size_t i;
    size_t used = 0;
    for (i = 0; i < count; ++i)
    {
        if (junction->valid && points[i].row <= junction->center.row) break;
        if (ipm_point_to_ground(&points[i], &s_path[used]) == IPM_OK) ++used;
    }
    if (junction->valid && ipm_point_to_ground(&junction->center, &s_path[used]) == IPM_OK)
        ++used;
    return used;
}

static pure_pursuit_junction_t build_ground_junction(const junction_result_t *junction)
{
    pure_pursuit_junction_t result = {0};
    result.detected = junction->valid;
    if (!result.detected) return result;

    /* The detector uses the same bit layout: left, straight, right. */
    if ((junction->exit_mask & PURE_PURSUIT_EXIT_LEFT) &&
        ipm_point_to_ground(&junction->left, &result.left) == IPM_OK)
        result.exit_mask |= PURE_PURSUIT_EXIT_LEFT;
    if ((junction->exit_mask & PURE_PURSUIT_EXIT_STRAIGHT) &&
        ipm_point_to_ground(&junction->straight, &result.straight) == IPM_OK)
        result.exit_mask |= PURE_PURSUIT_EXIT_STRAIGHT;
    if ((junction->exit_mask & PURE_PURSUIT_EXIT_RIGHT) &&
        ipm_point_to_ground(&junction->right, &result.right) == IPM_OK)
        result.exit_mask |= PURE_PURSUIT_EXIT_RIGHT;
    return result;
}

void line_follow_task_init(void)
{
    float frequency = IfxStm_getFrequency(&MODULE_STM0);
    chassis_init();
    ipm_init();
    s_pursuit = (pure_pursuit_state_t){0};
    s_setpoint = (line_follow_setpoint_t){0};
    s_camera_ready = 0U;
    if (frequency <= 0.0f) return;

    s_tick_seconds = 1.0f / frequency;
    s_timeout_ticks = (uint32_t)(frequency * (LINE_FOLLOW_FRAME_TIMEOUT_MS / 1000.0f));
    mt9v03x_enable_frame_hold_1();
    s_camera_ready = (mt9v03x_double_init(mt9v03x_1) == 0U);
    s_last_control_tick = IfxStm_getLower(&MODULE_STM0);
    s_last_frame_tick = s_last_control_tick;
}

void line_follow_task_poll(void)
{
    size_t count;
    junction_result_t junction;
    pure_pursuit_junction_t ground_junction;
    line_follow_setpoint_t next = {0};
    uint32_t now;

    if (!s_camera_ready || !mt9v03x_finish_flag_1) return;
    next.frame_tick = mt9v03x_frame_tick_1;
    now = IfxStm_getLower(&MODULE_STM0);
    if (now - next.frame_tick >= s_timeout_ticks)
    {
        mt9v03x_finish_flag_1 = 0U;
        s_pursuit.clear_frames = 0U;
        publish_setpoint(&next);
        return;
    }
    if (next.frame_tick - s_last_frame_tick >= s_timeout_ticks)
        s_pursuit.clear_frames = 0U;
    s_last_frame_tick = next.frame_tick;

    count = line_detect(mt9v03x_image_1, points, PATH_CAPACITY);
    junction_detect(mt9v03x_image_1);
    junction = junction_result;
    mt9v03x_finish_flag_1 = 0U;  /* Release the image; only pixel coordinates remain. */

    count = build_ground_path(count, &junction);
    ground_junction = build_ground_junction(&junction);
    next.status = pure_pursuit_update(&s_pursuit, &s_config, s_path, count,
        &ground_junction, &next.command);
    publish_setpoint(&next);
}

void line_follow_task_control_tick(void)
{
    uint32_t now = IfxStm_getLower(&MODULE_STM0);
    uint32_t elapsed = now - s_last_control_tick;
    s_last_control_tick = now;

    if (!s_camera_ready || elapsed == 0U || elapsed >= s_timeout_ticks ||
        s_setpoint.status == PURE_PURSUIT_STOP || now - s_setpoint.frame_tick >= s_timeout_ticks)
    {
        chassis_stop();
        /* Do not let an expired command become valid again when STM wraps. */
        s_setpoint.status = PURE_PURSUIT_STOP;
        return;
    }
    chassis_ctrl(s_setpoint.command.target_vel, s_setpoint.command.target_omega,
        (float)elapsed * s_tick_seconds);
}
#endif