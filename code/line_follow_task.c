#include "line_follow_task.h"

#if LINE_FOLLOW_ENABLE
#include <string.h>
#include "IfxStm.h"
#include "IfxStm_reg.h"
#include "chassis.h"
#include "pure_pursuit.h"
#include "zf_common_interrupt.h"
#include "zf_driver_exti.h"
#include "zf_driver_gpio.h"

#define LINE_FOLLOW_FRAME_TIMEOUT_MS 100U
#define LINE_FOLLOW_JUNCTION_CONFIRM_FRAMES 2U //路口确认帧数
#define LINE_FOLLOW_FINISH_FRAMES 3U  //停车确认帧数
#define PATH_CAPACITY (sizeof(points) / sizeof(points[0]))
#define EXIT_CAPACITY ((MT9V03X_1_W + LINE_DETECT_ROW_STEP - 1U) / LINE_DETECT_ROW_STEP)

typedef struct
{
    pure_pursuit_command_t command;  //给底盘的速度指令和角速度指令
    pure_pursuit_status_t status;   //循迹状态 普通循迹 TRACK、路口循迹 JUNCTION，或停车 STOP。
    uint32_t frame_tick;    //摄像头完成这一帧采集时的 STM 计数值，单位是计时器 tick。
} line_follow_setpoint_t;

static const pure_pursuit_config_t pursuit_cfg = {      //（puresuit基础配置）实车调试需要看情况修改
    .lookahead_m = 0.30f,
    .cruise_speed_mps = 0.42f,
    .junction_speed_mps = 0.40f,
    .max_omega_radps = 2.0f,
    .junction_clear_frames = 3U,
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

/* 一条可走的线按普通弯道处理。默认选路和路线表都要求连续多帧看到分叉。 */
static uint8_t prepare_route(pure_pursuit_junction_t *junction, size_t line_count)
{
    uint8_t use_route = junction_route[0] != 0U;
    uint8_t requested_exit = junction_route[route_index];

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
        if (use_route)
        {
            if (!requested_exit) return 0U;
            route_step = ROUTE_WAITING_FOR_EXIT;
        }
    }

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

    near_col = -1;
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
    if (edge - last_frame_edge != 2U || next.frame_tick - last_image_tick >= timeout_ticks)
    {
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
        publish_setpoint(&next);
        return;
    }

    count = line_detect_with_hint(frame_copy, points, PATH_CAPACITY, near_col);
    near_col = -1;
    int seed = count && points[0].row >= MT9V03X_1_H - 1 - 2 * LINE_DETECT_ROW_STEP
        ? (int)points[0].col : -1;
    junction_detect(frame_copy);
    /* 分叉前已有完整的入口段，横向路径的行号不一定单调。
     * 投影中断时只使用有效前缀，不锁定断点之后的出口。 */
    size_t pixel_count = count;
    count = build_ground_path(pixel_count);
    junction = count == pixel_count ? build_ground_junction(&junction_result)
                                    : (pure_pursuit_junction_t){0};
    uint8_t approach = junction.detected;
    if (!prepare_route(&junction, count))
    {
        pursuit_state.clear_frames = 0U;
        publish_setpoint(&next);
        return;
    }

    if (approach)
    {
        if (ipm_point_to_ground(&junction_result.center, &ground_path[count]) != IPM_OK)
        {
            pursuit_state.clear_frames = 0U;
            publish_setpoint(&next);
            return;
        }
        ++count;
        if (junction.detected)
            count = extend_ground_path(count, &junction);
    }

    next.status = pure_pursuit_update(&pursuit_state, &pursuit_cfg, ground_path,
        count, &junction, &next.command);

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
    if (next.status != PURE_PURSUIT_STOP) near_col = seed;
    publish_setpoint(&next);
}

void line_follow_task_control_tick(void)
{
    uint32_t now = IfxStm_getLower(&MODULE_STM0);
    uint32_t elapsed = now - last_control_tick;
    last_control_tick = now;

    if (!camera_ready || elapsed == 0U || elapsed >= timeout_ticks ||
        setpoint.status == PURE_PURSUIT_STOP || now - setpoint.frame_tick >= timeout_ticks)
    {
        chassis_stop();
        setpoint.status = PURE_PURSUIT_STOP;
        return;
    }

    chassis_ctrl(setpoint.command.target_vel, setpoint.command.target_omega,
        (float)elapsed * tick_seconds);
}
#endif
