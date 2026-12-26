#include "line_follow_task.h"

#if LINE_FOLLOW_ENABLE
#include <string.h>
#include <stdlib.h>
#include "IfxStm.h"
#include "IfxStm_reg.h"
#include "chassis.h"
#include "motor_ctrl.h"
extern motor_ctrl_t motor_left, motor_right;
#include "pure_pursuit.h"
#include "zf_common_interrupt.h"
#include "zf_driver_exti.h"
#include "zf_driver_gpio.h"

#define LINE_FOLLOW_FRAME_TIMEOUT_MS 100U
#define LINE_MAX_SEED_SHIFT_PX 30   // 图像底行约 5 cm，超过后停车重新确认
#define LINE_START_MPS 0.20f        // 起步第一拍的车速上限
#define LINE_ACCEL_MPS2 1.2f        // 只限制提速，减速和停车立即生效
#define LINE_FOLLOW_JUNCTION_CONFIRM_FRAMES 2U //路口确认帧数
#define LINE_FOLLOW_FINISH_FRAMES 3U  //停车确认帧数
#define JUNCTION_DECIDE_M 0.22f     // 只看到左右支路时，接近后再选路
#define JUNCTION_HOLD_M 0.14f       // 太近时不再沿入口继续接近
#define JUNCTION_APPROACH_MPS 0.30f
#define EXIT_GRACE_FRAMES 2U
#define EXIT_RESELECT_FRAMES 6U
#define EXIT_STABLE_FRAMES 3U
#define PATH_CAPACITY (sizeof(points) / sizeof(points[0]))
#define EXIT_CAPACITY ((MT9V03X_1_W + LINE_DETECT_ROW_STEP - 1U) / LINE_DETECT_ROW_STEP)

typedef struct
{
    pure_pursuit_command_t command;  //给底盘的速度指令和角速度指令
    pure_pursuit_status_t status;   //循迹状态 普通循迹 TRACK、路口循迹 JUNCTION，或停车 STOP。
    uint32_t frame_tick;    //摄像头完成这一帧采集时的 STM 计数值，单位是计时器 tick。
    line_follow_diagnostics_t diag;
} line_follow_setpoint_t;

static volatile line_follow_diagnostics_t applied;
static uint32_t frame_id, lost_frames, startup_tick;

void line_follow_get_diagnostics(line_follow_diagnostics_t *out)
{
    if (!out) return;
    uint32_t saved = interrupt_global_disable();
    *out = applied;
    interrupt_global_enable(saved);
}

static const pure_pursuit_config_t pursuit_cfg = {      //（puresuit基础配置）实车调试需要看情况修改
    .lookahead_m = 0.30f,
    .cruise_speed_mps = 0.42f,
    .junction_speed_mps = 0.30f,
    .max_omega_radps = 2.0f,
    .junction_clear_frames = 3U,
    .near_lookahead_m = 0.18f,
    .max_lateral_accel_mps2 = 0.50f,
};

/*
 * 按车头方向填写需要选路的岔口，普通弯道不用填。
 * 在末尾的 0U 前依次填 PURE_PURSUIT_EXIT_LEFT、STRAIGHT 或 RIGHT 对应的常量。
 * 只有 0U 时沿用原来的选路规则，方便继续单段调车。
 */
static const uint8_t junction_route[] = {0U};
/** PURE_PURSUIT_EXIT_LEFT,      // 进环
    PURE_PURSUIT_EXIT_STRAIGHT,  // 出环
    PURE_PURSUIT_EXIT_STRAIGHT,  // 第一次过十字口
    PURE_PURSUIT_EXIT_STRAIGHT,  // 绕完方框，第二次过十字口
    先调试单线和普通路口
    */

static size_t route_index;
static enum                     //当前路口处理到哪一步。ROUTE_IDLE 是还未确认需要选路的岔口，
{                               //ROUTE_WAITING_FOR_EXIT 是已确认岔口、等待指定出口可用，
    ROUTE_IDLE,                 //ROUTE_FOLLOWING_EXIT 是已锁定并正在跟踪指定出口。 
    ROUTE_WAITING_FOR_EXIT,
    ROUTE_FOLLOWING_EXIT
} route_step;
static uint8_t junction_confirm_frames;
static uint8_t straight_frames;
static uint16_t exit_lost_frames;
static uint8_t alternate_exit, alternate_frames;

static void reset_exit_watch(void)
{
    exit_lost_frames = 0U;
    alternate_exit = alternate_frames = 0U;
}

static void reset_observation(void)
{
    reset_exit_watch();
    straight_frames = junction_confirm_frames = 0U;
}
static uint8_t finish_frames;

/* CPU0 通过全局地址访问这块 RAM，给本地 RAM 留出空间。 */
#pragma section all "cpu1_dsram" //section all 是 TASKING 的写法，意思是对所有段类型设置统一的命名规则。
static uint8_t frame_copy[MT9V03X_1_H][MT9V03X_1_W];
#pragma section all restore

static line_point_t exit_points[EXIT_CAPACITY];
/* 原路径 + 路口中心 + 出口 + 出口外的白线。 */
static ipm_ground_point_t ground_path[PATH_CAPACITY + 2U + EXIT_CAPACITY];
static pure_pursuit_state_t pursuit_state; // 路口锁定状态。调路口时看锁了哪个出口，
static volatile line_follow_setpoint_t setpoint; //最新的底盘指令
static volatile uint32_t camera_edge;
static volatile uint32_t camera_frame_tick;
static uint32_t last_frame_edge;
static uint32_t last_image_tick;
static int near_col = -1;
static float applied_velocity;  // 仅由控制中断更新，停车时清零
static uint32_t last_control_tick;
static uint32_t timeout_ticks;
static float tick_seconds;
static uint8_t camera_ready; //	摄像头初始化是否成功

static void publish_setpoint(const line_follow_setpoint_t *next)
{
    uint32_t interrupt_state = interrupt_global_disable();
    setpoint = *next;
    interrupt_global_enable(interrupt_state);
}

void line_follow_task_camera_edge(uint8_t frame_complete)
{
    if (frame_complete)
    {
        camera_frame_tick = IfxStm_getLower(&MODULE_STM0);
    }
    ++camera_edge;
}

static uint8_t capture_frame(uint32_t edge, uint32_t *frame_tick)
{
    if (edge == last_frame_edge || !mt9v03x_finish_flag_1 ||
        gpio_get_level(P33_7) || exti_flag_get(MT9V03X_1_VSYNC_PIN))
    {
        return 0U;
    }

    *frame_tick = camera_frame_tick;
    memcpy(frame_copy, mt9v03x_image_1, sizeof(frame_copy));
    __dsync();

    /* 拒绝跨过 VSYNC 边沿的副本，也检查尚未进入 ISR 的边沿。 */
    return !gpio_get_level(P33_7) &&
        !exti_flag_get(MT9V03X_1_VSYNC_PIN) && edge == camera_edge;
}

static size_t build_ground_path(size_t count)
{
    size_t used = 0U;
    for (size_t i = 0U; i < count; ++i)
    {
        if (ipm_point_to_ground(&points[i], &ground_path[used]) != IPM_OK)
            break;
        ++used;
    }
    return used;
}

static pure_pursuit_junction_t build_ground_junction(const junction_result_t *pixels)
{
    pure_pursuit_junction_t junction = {0};
    /* 先用像素出口判断是否分叉，选路时只用通过 IPM 的出口。 */
    uint8_t mask = pixels->exit_mask;
    junction.detected = pixels->valid && (mask & (mask - 1U)) != 0U;
    if (!junction.detected)
    {
        return junction;
    }

    if ((pixels->exit_mask & PURE_PURSUIT_EXIT_LEFT) &&
        ipm_point_to_ground(&pixels->left, &junction.left) == IPM_OK)
    {
        junction.exit_mask |= PURE_PURSUIT_EXIT_LEFT;
    }
    if ((pixels->exit_mask & PURE_PURSUIT_EXIT_STRAIGHT) &&
        ipm_point_to_ground(&pixels->straight, &junction.straight) == IPM_OK)
    {
        junction.exit_mask |= PURE_PURSUIT_EXIT_STRAIGHT;
    }
    if ((pixels->exit_mask & PURE_PURSUIT_EXIT_RIGHT) &&
        ipm_point_to_ground(&pixels->right, &junction.right) == IPM_OK)
    {
        junction.exit_mask |= PURE_PURSUIT_EXIT_RIGHT;
    }
    return junction;
}

/* 保持原锁直到原出口恢复，或默认模式下连续验证了替代出口。 */
static void watch_locked_exit(pure_pursuit_junction_t *junction, float distance,
                              size_t count, uint8_t use_route)
{
    uint8_t locked = pursuit_state.locked_exit;
    if (!locked || !junction->detected || (junction->exit_mask & locked))
    {
        reset_exit_watch();
        return;
    }
    if (exit_lost_frames < UINT16_MAX) ++exit_lost_frames;
    /* 投影失败不视为物理出口改变。指定路线绝不自动改道。 */
    if (use_route || (junction_result.exit_mask & locked) || !junction->exit_mask)
    {
        alternate_exit = alternate_frames = 0U;
        return;
    }
    pure_pursuit_state_t unlocked = {0};
    uint8_t choice = pure_pursuit_select_exit(&unlocked, junction);
    if (choice != alternate_exit)
    {
        alternate_exit = choice;
        alternate_frames = 0U;
    }
    if (alternate_frames < EXIT_STABLE_FRAMES) ++alternate_frames;
    if (exit_lost_frames >= EXIT_RESELECT_FRAMES &&
        alternate_frames >= EXIT_STABLE_FRAMES && choice && count >= 2U)
    {
        pursuit_state.locked_exit = 0U;
        pursuit_state.clear_frames = 0U;
        reset_exit_watch();
    }
    else if (exit_lost_frames <= EXIT_GRACE_FRAMES && count >= 2U &&
             distance > JUNCTION_HOLD_M)
    {
        junction->detected = 0U;  // 仅跟到入口中心，不延伸到其他出口
    }
}

/* 一条可走的线按普通弯道处理。默认选路和路线表都要求连续多帧看到分叉。 */
static uint8_t prepare_route(pure_pursuit_junction_t *junction, size_t line_count,
                             float distance)
{
    uint8_t use_route = junction_route[0] != 0U;
    uint8_t requested_exit = junction_route[route_index];

    if (!junction->detected)
    {
        reset_observation();
    }
    else if (junction->exit_mask & PURE_PURSUIT_EXIT_STRAIGHT)
    {
        if (straight_frames < LINE_FOLLOW_JUNCTION_CONFIRM_FRAMES) ++straight_frames;
    }
    else straight_frames = 0U;

    if (use_route && !requested_exit && !junction_result.valid && line_count == 0U)
    {
        ++finish_frames;
        junction_confirm_frames = 0U;
        return 0U;
    }
    finish_frames = 0U;

    if (!junction->detected)
    {
        junction_confirm_frames = 0U;
        return route_step != ROUTE_WAITING_FOR_EXIT;
    }

    if (pursuit_state.locked_exit == 0U && route_step == ROUTE_IDLE)
    {
        if (junction_confirm_frames < LINE_FOLLOW_JUNCTION_CONFIRM_FRAMES)
            ++junction_confirm_frames;
        if (junction_confirm_frames < LINE_FOLLOW_JUNCTION_CONFIRM_FRAMES)
        {
            /* 只跟到候选路口中心，暂不选支路。 */
            junction->detected = 0U;
            return 1U;
        }
        /* 默认选路时，远处的左右分叉可能在接近后才露出直行线。 */
        if (!use_route && straight_frames < LINE_FOLLOW_JUNCTION_CONFIRM_FRAMES &&
            (distance > JUNCTION_DECIDE_M ||
             ((junction->exit_mask & PURE_PURSUIT_EXIT_STRAIGHT) && distance > JUNCTION_HOLD_M)))
        {
            junction->detected = 0U;
            return 1U;
        }
        if (use_route)
        {
            if (!requested_exit) return 0U;
            route_step = ROUTE_WAITING_FOR_EXIT;
        }
    }

    watch_locked_exit(junction, distance, line_count, use_route);
    if (use_route)
        junction->exit_mask &= requested_exit;
    return 1U;
}

/* 先确定本帧的出口，沿该方向延伸路径。遇到无效投影就保留此前的连续部分。 */
static size_t extend_ground_path(size_t used, pure_pursuit_junction_t *junction)
{
    uint8_t selected = pure_pursuit_select_exit(&pursuit_state, junction);
    if (!selected) return used;

    line_point_t start;
    int direction;
    if (selected == PURE_PURSUIT_EXIT_STRAIGHT)
    {
        start = junction_result.straight;
        direction = 0;
        ground_path[used++] = junction->straight;
    }
    else if (selected == PURE_PURSUIT_EXIT_LEFT)
    {
        start = junction_result.left;
        direction = -1;
        ground_path[used++] = junction->left;
    }
    else
    {
        start = junction_result.right;
        direction = 1;
        ground_path[used++] = junction->right;
    }
    junction->path_exit = selected;
    size_t n = line_trace_exit(frame_copy, start, direction, exit_points, EXIT_CAPACITY);
    for (size_t i = 0U; i < n; ++i)
    {
        if (ipm_point_to_ground(&exit_points[i], &ground_path[used]) != IPM_OK)
            break;
        ++used;
    }
    return used;
}

void line_follow_task_init(void)
{
    uint32_t frequency = IfxStm_getFrequency(&MODULE_STM0);

    applied = (line_follow_diagnostics_t){0};
    setpoint = (line_follow_setpoint_t){0};
    frame_id = lost_frames = 0U;
    reset_observation();
    camera_ready = 0U;
    near_col = -1;
    applied_velocity = 0.0f;
    last_frame_edge = 0U;
    last_image_tick = 0U;
    route_index = 0U;
    route_step = ROUTE_IDLE;
    junction_confirm_frames = 0U;
    finish_frames = 0U;
    pursuit_state = (pure_pursuit_state_t){0};
    chassis_init();
    chassis_stop();
    ipm_init();
    if (frequency < 1000U)
    {
        return;
    }

    tick_seconds = 1.0f / (float)frequency;
    timeout_ticks = (uint32_t)((uint64_t)frequency * LINE_FOLLOW_FRAME_TIMEOUT_MS / 1000U);
    camera_ready = (mt9v03x_double_init(mt9v03x_1) == 0U);
    last_control_tick = IfxStm_getLower(&MODULE_STM0);
    startup_tick = last_control_tick;
}

/* 第一次见线只记位置。丢失一帧时只保留参考列，不沿用上一次的速度。 */
static line_follow_stop_reason_t check_entry(size_t count, uint8_t junction)
{
    /* 普通线至少需要两个采样间隔，真实分叉另有逐像素出口验证。 */
    if (!count || (count < 3U && !junction) ||
        (near_col >= 0 && abs((int)points[0].col - near_col) > LINE_MAX_SEED_SHIFT_PX))
    {
        if (++lost_frames >= 2U) near_col = -1;
        return count ? STOP_NO_TARGET : STOP_NO_LINE;
    }
    uint8_t confirmed = near_col >= 0 && !lost_frames;
    near_col = (int)points[0].col;
    lost_frames = 0U;
    return confirmed ? STOP_NONE : STOP_LINE_CONFIRM;
}

void line_follow_task_poll(void)
{
    line_follow_setpoint_t next = {0};
    uint32_t edge = camera_edge;
    size_t count;
    pure_pursuit_junction_t junction;

    if (!camera_ready || finish_frames >= LINE_FOLLOW_FINISH_FRAMES ||
        !capture_frame(edge, &next.frame_tick))
    {
        return;
    }
    next.diag.junction_x_m = -1.0f;
    next.diag.locked_exit = pursuit_state.locked_exit;
    next.diag.frame_id = frame_id;
    if (edge - last_frame_edge != 2U || next.frame_tick - last_image_tick >= timeout_ticks)
    {
        reset_observation();
        lost_frames = 0U;
        near_col = -1;
        pursuit_state.clear_frames = 0U;
        junction_confirm_frames = 0U;
        finish_frames = 0U;
    }
    last_frame_edge = edge;
    last_image_tick = next.frame_tick;

    if (IfxStm_getLower(&MODULE_STM0) - next.frame_tick >= timeout_ticks)
    {
        pursuit_state.clear_frames = 0U;
        junction_confirm_frames = 0U;
        finish_frames = 0U;
        near_col = -1;
        reset_observation();
        next.diag.reason = STOP_CAMERA_TIMEOUT;
        lost_frames = 0U;
        publish_setpoint(&next);
        return;
    }

    count = line_detect_with_hint(frame_copy, points, PATH_CAPACITY, near_col);
    junction_detect(frame_copy);
    next.diag.frame_id = ++frame_id;
    next.diag.pixel_count = (uint16_t)count;
    next.diag.wide_rejects = line_detect_wide_rejects();
    next.diag.exit_mask = junction_result.exit_mask;
    /* 分叉前已有完整的入口段，横向路径的行号不一定单调。
     * 投影中断时只使用有效前缀，不锁定断点之后的出口。 */
    size_t pixel_count = count;
    count = build_ground_path(pixel_count);
    junction = count == pixel_count ? build_ground_junction(&junction_result)
                                    : (pure_pursuit_junction_t){0};
    next.diag.ground_count = (uint16_t)count;
    /* 没有入口点时仍由原逻辑区分终点、丢线和投影失败。 */
    line_follow_stop_reason_t entry = check_entry(count, junction.detected);
    next.diag.lost_frames = lost_frames;
    if (count && entry != STOP_NONE)
    {
        reset_observation();
        finish_frames = 0U;
        pursuit_state.clear_frames = 0U;
        next.diag.reason = entry;
        publish_setpoint(&next);
        return;
    }
    uint8_t projected_mask = junction.exit_mask;
    uint8_t approach = junction.detected;
    if (approach)
    {
        if (ipm_point_to_ground(&junction_result.center, &ground_path[count]) != IPM_OK)
        {
            reset_observation();
            pursuit_state.clear_frames = 0U;
            next.diag.reason = STOP_IPM_FAILED;
            publish_setpoint(&next);
            return;
        }
        next.diag.junction_x_m = ground_path[count].x;
    }
    if (!prepare_route(&junction, count, next.diag.junction_x_m))
    {
        if (pixel_count && !count) next.diag.reason = STOP_IPM_FAILED;
        else if (finish_frames || (approach && !junction_route[route_index]))
            next.diag.reason = STOP_FINISH;
        else next.diag.reason = STOP_ROUTE_MISMATCH;
        pursuit_state.clear_frames = 0U;
        publish_setpoint(&next);
        return;
    }

    next.diag.exit_lost_frames = exit_lost_frames;
    if (approach)
    {
        ++count;
        if (junction.detected)
            count = extend_ground_path(count, &junction);
    }

    next.diag.ground_count = (uint16_t)count;
    uint8_t observing = approach && !junction.detected;
    pure_pursuit_config_t cfg = pursuit_cfg;
    if (observing)
    {
        pursuit_state.clear_frames = 0U;
        cfg.cruise_speed_mps = JUNCTION_APPROACH_MPS;
        cfg.junction_speed_mps = JUNCTION_APPROACH_MPS;
    }
    next.status = pure_pursuit_update(&pursuit_state, &cfg, ground_path,
        count, &junction, &next.command);
    if (observing) pursuit_state.clear_frames = 0U;

    next.diag.locked_exit = pursuit_state.locked_exit;
    if (next.status == PURE_PURSUIT_STOP)
    {
        if (pursuit_state.failure == PP_FAILURE_INVALID)
            next.diag.reason = STOP_INVALID_PARAM;
        else if (pursuit_state.failure == PP_FAILURE_EXIT)
        {
            uint8_t required = pursuit_state.locked_exit;
            if (!required && junction_route[0]) required = junction_route[route_index];
            if (!required || ((required & junction_result.exit_mask) && !(required & projected_mask)))
                next.diag.reason = STOP_IPM_FAILED;
            else next.diag.reason = pursuit_state.locked_exit ? STOP_EXIT_LOST : STOP_ROUTE_MISMATCH;
        }
        else if (!pixel_count) next.diag.reason = STOP_NO_LINE;
        else if (!count) next.diag.reason = STOP_IPM_FAILED;
        else next.diag.reason = STOP_NO_TARGET;
    }

    if (route_step == ROUTE_WAITING_FOR_EXIT && next.status == PURE_PURSUIT_JUNCTION)
    {
        route_step = ROUTE_FOLLOWING_EXIT;
    }
    else if (route_step == ROUTE_FOLLOWING_EXIT && next.status == PURE_PURSUIT_TRACK &&
        pursuit_state.locked_exit == 0U)
    {
        ++route_index;
        route_step = ROUTE_IDLE;
        junction_confirm_frames = 0U;
    }
    publish_setpoint(&next);
}

void line_follow_task_control_tick(void)
{
    uint32_t now = IfxStm_getLower(&MODULE_STM0);
    uint32_t elapsed = now - last_control_tick;
    last_control_tick = now;

    /* 只在实际控制周期锁存停车事件，主循环发布的新帧不会提前清除原因。 */
    line_follow_diagnostics_t d = setpoint.diag;
    d.stop_events = applied.stop_events;
    if (!d.frame_id) d.junction_x_m = -1.0f;
    d.age_ms = d.frame_id ? (float)(now - setpoint.frame_tick) * tick_seconds * 1000.0f : -1.0f;
    if (!camera_ready) d.reason = STOP_CAMERA_NOT_READY;
    else if (elapsed == 0U || elapsed >= timeout_ticks) d.reason = STOP_CONTROL_TIMEOUT;
    else if ((d.reason == STOP_NONE || d.reason == STOP_LINE_CONFIRM) &&
             d.frame_id && now - setpoint.frame_tick >= timeout_ticks)
        d.reason = STOP_CAMERA_TIMEOUT;
    else if (!d.frame_id && d.reason == STOP_NONE)
        d.reason = now - startup_tick >= timeout_ticks ? STOP_CAMERA_TIMEOUT : STOP_CAMERA_NOT_READY;

    if (!camera_ready || elapsed == 0U || elapsed >= timeout_ticks ||
        setpoint.status == PURE_PURSUIT_STOP || now - setpoint.frame_tick >= timeout_ticks)
    {
        chassis_stop();
        applied_velocity = 0.0f;
        setpoint.status = PURE_PURSUIT_STOP;
        if (d.reason == STOP_NONE) d.reason = STOP_INVALID_PARAM;
        /* 等待首帧或确认入口不计停车，也不遮盖随后的故障。 */
        if (applied.reason != STOP_NONE && applied.reason != STOP_CAMERA_NOT_READY &&
            applied.reason != STOP_LINE_CONFIRM)
            d.reason = applied.reason;
        else if (d.reason != STOP_CAMERA_NOT_READY && d.reason != STOP_LINE_CONFIRM)
            ++d.stop_events;
        d.left_speed = -(float)motor_left.info.encode;
        d.right_speed = (float)motor_right.info.encode;
    }
    else
    {
        /* 按实际控制周期限制提速，角速度同比缩放以保留路径曲率。 */
        float dt = (float)elapsed * tick_seconds;
        float limit = applied_velocity > 0.0f ? applied_velocity + LINE_ACCEL_MPS2 * dt : LINE_START_MPS;
        float speed = setpoint.command.target_vel;
        float omega = setpoint.command.target_omega;
        if (speed > limit)
        {
            omega *= limit / speed;
            speed = limit;
        }
        applied_velocity = speed;
        chassis_ctrl(speed, omega, dt);
        d.status = (uint8_t)setpoint.status;
        d.left_target = motor_left.target_speed;
        d.right_target = -motor_right.target_speed;
        d.left_speed = (float)motor_left.info.speed;
        d.right_speed = -(float)motor_right.info.speed;
    }
    applied = d;
}
#endif
