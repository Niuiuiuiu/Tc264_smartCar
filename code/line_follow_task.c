#include "line_follow_task.h"

#if LINE_FOLLOW_ENABLE
#include <string.h>
#include <stdlib.h>
#include <math.h>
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
#define LINE_FOLLOW_JUNCTION_CONFIRM_FRAMES 2U //路口确认帧数
#define LINE_FOLLOW_FINISH_FRAMES 3U  //停车确认帧数
#define JUNCTION_DECIDE_M 0.22f     // 只看到左右支路时，接近后再选路
#define JUNCTION_HOLD_M 0.14f       // 太近时不再沿入口继续接近
#define JUNCTION_APPROACH_MPS 0.30f
#define EXIT_GRACE_FRAMES 2U
#define EXIT_RESELECT_FRAMES 6U
#define EXIT_STABLE_FRAMES 3U
#define STRAIGHT_CLEAR_FRAMES 12U
#define STRAIGHT_RESELECT_FRAMES 12U
#define STRAIGHT_ALTERNATE_STABLE_FRAMES 6U
#define STRAIGHT_COMMAND_HOLD_MS 300U
#define PATH_CAPACITY (sizeof(points) / sizeof(points[0]))
#define EXIT_CAPACITY ((MT9V03X_1_W + LINE_DETECT_ROW_STEP - 1U) / LINE_DETECT_ROW_STEP)

typedef struct
{
    pure_pursuit_command_t command;  //给底盘的速度指令和角速度指令
    pure_pursuit_status_t status;   //循迹状态 普通循迹 TRACK、路口循迹 JUNCTION，或停车 STOP。
    uint32_t jump_tick;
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
static uint8_t straight_frames;
static uint16_t exit_lost_frames;
static uint8_t alternate_exit, alternate_frames;
static uint8_t conflict_exit_frames;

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
#if LINE_FOLLOW_ANTI_JUMP_ENABLE
static int jump_anchor = -1;
static uint8_t jump_active;
static uint32_t jump_start, jump_hold_ticks, jump_limit_ticks;
static pure_pursuit_command_t jump_command;
#endif
#if LINE_FOLLOW_SHORT_TURN_ENABLE
static uint8_t turn_confirm_frames, turn_hold_frames;
static int turn_memory_dir;
static uint32_t turn_memory_tick;
static uint32_t turn_start_tick;
static pure_pursuit_command_t turn_candidate;

static void reset_short_turn(void)
{
    turn_confirm_frames = turn_hold_frames = 0U;
}

/* 短路径突然反转时，先确认新目标和远端路径的方向。 */
static uint8_t filter_short_turn(pure_pursuit_command_t *command,
    const pure_pursuit_command_t *previous, const ipm_ground_point_t *path, size_t count)
{
    float distance_sq = command->aim_x * command->aim_x + command->aim_y * command->aim_y;
    /* A longer path can still contain a close target pointing against its
     * outgoing segment. Check geometry before bypassing reversal protection. */
    int tail_conflict = turn_memory_dir && count >= 3U &&
        command->target_omega * turn_memory_dir > 0.0f &&
        path[count - 1U].y * turn_memory_dir < -0.02f;
    if ((count > LINE_TURN_SHORT_POINTS && !tail_conflict) ||
        distance_sq > LINE_TURN_NEAR_M * LINE_TURN_NEAR_M ||
        fabsf(previous->target_omega) < LINE_TURN_PREVIOUS_OMEGA ||
        command->target_omega * previous->target_omega >= 0.0f)
    {
        reset_short_turn();
        return 0U;
    }

    /* 候选目标和路径远端必须支持同一转向方向，并连续稳定出现。 */
    if (count >= 3U &&
        path[count - 1U].y * command->target_omega > 0.0f)
    {
        float dx = command->aim_x - turn_candidate.aim_x;
        float dy = command->aim_y - turn_candidate.aim_y;
        if (turn_confirm_frames && dx * dx + dy * dy <=
            LINE_TURN_STABLE_M * LINE_TURN_STABLE_M)
            ++turn_confirm_frames;
        else
            turn_confirm_frames = 1U;
        turn_candidate = *command;
        if (turn_confirm_frames >= LINE_TURN_CONFIRM_FRAMES +
            ((turn_memory_dir && command->target_omega * turn_memory_dir > 0.0f) ? 2U : 0U))
        {
            reset_short_turn();
            return 0U;
        }
    }
    else
    {
        turn_confirm_frames = 0U;
    }

    if (turn_hold_frames >= LINE_TURN_MAX_HOLD_FRAMES)
    {
        reset_short_turn();
        return 2U;
    }
    ++turn_hold_frames;
    *command = *previous;
    return 1U;
}
#endif
/* Last verified straight exit command, used only during its short visibility gap. */
static pure_pursuit_command_t straight_command;
static uint32_t straight_command_tick;
static uint8_t straight_command_valid;
static uint32_t last_control_tick;
static uint32_t timeout_ticks;
static float tick_seconds;
static uint8_t camera_ready; //	摄像头初始化是否成功

#if LINE_FOLLOW_IMAGE_TX_ENABLE
#include "zf_device_wireless_uart.h"
#if MT9V03X_1_W != 188 || MT9V03X_1_H != 120 || LINE_DETECT_ROW_STEP != 5
#error Image protocol TC01 requires 188x120 and row step 5
#endif
/* 单生产者/单消费者。CPU0 只写空槽，控制中断提交后 CPU1 才读。
 * 全部槽忙就跳过该帧，绝不等待无线链路。 */
typedef struct {
    uint8_t gray[120][188];
    uint8_t xy[48], u, v;
    uint32_t edge, tick;
    line_follow_diagnostics_t diag;
    volatile uint32_t ready;
} image_slot_t;

#pragma section all "cpu1_dsram"
static image_slot_t slots[2];
static uint8_t packet[3040];
#pragma section all restore
static volatile unsigned write_slot;
static image_slot_t * volatile pending_image;

static image_slot_t *stage_image(const line_follow_setpoint_t *next)
{
    if (pending_image != NULL || !next->diag.frame_id ||
        next->diag.reason == STOP_CAMERA_TIMEOUT) return NULL;
    image_slot_t *s = &slots[write_slot];
    if (s->ready) return NULL;
    __dsync();
    memcpy(s->gray, frame_copy, sizeof(s->gray));
    s->tick = next->frame_tick;
    s->edge = last_frame_edge;
    for (unsigned i = 0; i < next->diag.pixel_count; ++i)
    {
        s->xy[2*i] = (uint8_t)points[i].col;
        s->xy[2*i+1] = (uint8_t)points[i].row;
    }
    s->u = s->v = 255;
    float u, v;
    if (next->status != PURE_PURSUIT_STOP &&
        ipm_ground_to_uv(next->command.aim_x, next->command.aim_y, &u, &v) == IPM_OK &&
        u >= 0 && u <= 187 && v >= 0 && v <= 119)
    {
        s->u = (uint8_t)(u + 0.5f);
        s->v = (uint8_t)(v + 0.5f);
    }
    return s;
}

/* 每行存白段数及闭区间起止列。噪点过多时改为按位打包，限制最坏长度。 */
static unsigned encode_image(const image_slot_t *s, unsigned pos)
{
    unsigned start = pos;
    for (unsigned y=0; y<120; ++y)
    {
        unsigned count = pos++;
        packet[count] = 0;
        for (unsigned x=0; x<188; )
        {
            if (s->gray[y][x] <= LINE_WHITE_THRESHOLD) { ++x; continue; }
            if (pos + 2 > start + 2820) goto bitmap;
            packet[count]++;
            packet[pos++] = (uint8_t)x;
            while (++x < 188 && s->gray[y][x] > LINE_WHITE_THRESHOLD) {}
            packet[pos++] = (uint8_t)(x-1);
        }
        if (pos >= start + 2820) goto bitmap;
    }
    packet[18] = 0;
    return pos;
bitmap:
    packet[18] = 1;
    memset(packet+start, 0, 2820);
    for (unsigned y=0; y<120; ++y)
        for (unsigned x=0; x<188; ++x)
            if (s->gray[y][x] > LINE_WHITE_THRESHOLD)
            {
                unsigned i = y*188+x;
                packet[start+i/8] |= (uint8_t)(1U << (i%8));
            }
    return start+2820;
}

void line_image_tx_poll(void)
{
    static unsigned read_slot;
    image_slot_t *s = &slots[read_slot];
    if (!s->ready) return;
    __dsync();
    const line_follow_diagnostics_t *d = &s->diag;
    /* 保持 I0-I16 顺序。帧号另外按整数发送，避免浮点精度损失。 */
    const float data[] = {
        d->left_target,d->left_speed,d->right_target,d->right_speed,
        d->status,d->pixel_count,d->ground_count,d->exit_mask,d->locked_exit,
        d->reason,d->lost_frames,d->frame_id,d->age_ms,d->wide_rejects,
        d->stop_events,d->junction_x_m,d->exit_lost_frames
    };
    memcpy(packet,"TC01",4);
    memcpy(packet+6,&d->frame_id,4);
    memcpy(packet+10,&s->edge,4);
    memcpy(packet+14,&s->tick,4);
    packet[19] = s->u;
    packet[20] = s->v;
    memcpy(packet+21,data,sizeof(data));
    unsigned n = d->pixel_count * 2U;
    memcpy(packet+89,s->xy,n);
    unsigned pos = 89+n;
    if (d->jump_state)
    {
        packet[pos++] = 0;
        packet[pos++] = (uint8_t)(6U+d->jump_state);
        packet[pos++] = 0;
        packet[pos++] = d->jump_ms > 255U ? 255U : (uint8_t)d->jump_ms;
        packet[pos++] = 0;
    }
    pos = encode_image(s,pos);
    if (d->jump_state) packet[18] |= 0x80U;
    __dsync();
    s->ready = 0;
    read_slot ^= 1U;
    packet[4] = (uint8_t)(pos+2);
    packet[5] = (uint8_t)((pos+2)>>8);
    uint16_t crc = 0xffffU;
    for (unsigned i=0; i<pos; ++i)
    {
        crc ^= (uint16_t)(packet[i]<<8);
        for (unsigned b=0; b<8; ++b)
            crc = (uint16_t)((crc<<1) ^ ((crc & 0x8000U) ? 0x1021U : 0U));
    }
    packet[pos++] = (uint8_t)crc;
    packet[pos++] = (uint8_t)(crc>>8);
    /* 库每 30 字节检查 RTS。超时丢弃余包，接收端靠帧头和 CRC 重同步。 */
    (void)wireless_uart_send_buffer(packet,pos);
}
#endif

static void publish_setpoint(const line_follow_setpoint_t *next)
{
#if LINE_FOLLOW_SHORT_TURN_ENABLE
    if (next->diag.jump_state != 4U) reset_short_turn();
#endif
#if LINE_FOLLOW_IMAGE_TX_ENABLE
    image_slot_t *staged = stage_image(next);
#endif
    uint32_t interrupt_state = interrupt_global_disable();
    setpoint = *next;
#if LINE_FOLLOW_IMAGE_TX_ENABLE
    pending_image = staged;
#endif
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
    /* A straight exit can disappear briefly at a crossing. Require
     * stronger evidence before releasing its lock in default routing. */
    uint8_t straight_locked = locked == PURE_PURSUIT_EXIT_STRAIGHT;
    uint8_t reselect_frames = straight_locked ? STRAIGHT_RESELECT_FRAMES : EXIT_RESELECT_FRAMES;
    uint8_t stable_frames = straight_locked ? STRAIGHT_ALTERNATE_STABLE_FRAMES : EXIT_STABLE_FRAMES;
    if (alternate_frames < stable_frames) ++alternate_frames;
    if (exit_lost_frames >= reselect_frames &&
        alternate_frames >= stable_frames && choice && count >= 2U)
    {
        pursuit_state.locked_exit = 0U;
        pursuit_state.clear_frames = 0U;
        reset_exit_watch();
    }
    else if (count >= 2U &&
             ((straight_locked && exit_lost_frames < reselect_frames) ||
              (exit_lost_frames <= EXIT_GRACE_FRAMES && distance > JUNCTION_HOLD_M)))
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
#if LINE_FOLLOW_SHORT_TURN_ENABLE
    reset_short_turn();
#endif
    camera_ready = 0U;
    near_col = -1;
#if LINE_FOLLOW_ANTI_JUMP_ENABLE
    jump_anchor = -1;
    jump_active = 0;
    jump_hold_ticks = (uint32_t)((uint64_t)frequency*LINE_JUMP_HOLD_MS/1000U);
    jump_limit_ticks = (uint32_t)((uint64_t)frequency*LINE_JUMP_RECOVERY_MS/1000U);
#endif
    last_frame_edge = 0U;
    last_image_tick = 0U;
    route_index = 0U;
    route_step = ROUTE_IDLE;
    junction_confirm_frames = 0U;
    finish_frames = 0U;
    pursuit_state = (pure_pursuit_state_t){0};
    straight_command_valid = 0U;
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
    uint8_t consecutive_frame = edge - last_frame_edge == 2U &&
        next.frame_tick - last_image_tick < timeout_ticks;
    if (!consecutive_frame)
    {
        straight_command_valid = 0U;
        reset_observation();
#if LINE_FOLLOW_SHORT_TURN_ENABLE
        reset_short_turn();
#endif
        lost_frames = 0U;
        near_col = -1;
#if LINE_FOLLOW_ANTI_JUMP_ENABLE
        jump_anchor = -1;
        jump_active = 0U;
#endif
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
#if LINE_FOLLOW_ANTI_JUMP_ENABLE
        jump_anchor = -1;
        jump_active = 0U;
#endif
        reset_observation();
        next.diag.reason = STOP_CAMERA_TIMEOUT;
        lost_frames = 0U;
        publish_setpoint(&next);
        return;
    }

    line_detect_set_locked_exit(pursuit_state.locked_exit);
    count = line_detect_with_hint(frame_copy, points, PATH_CAPACITY, near_col);
#if LINE_FOLLOW_SHORT_TURN_ENABLE
    /* ????????????????????? */
    if (!consecutive_frame || pursuit_state.locked_exit || route_step != ROUTE_IDLE ||
        (next.frame_tick - turn_memory_tick) * tick_seconds * 1000.0f >= LINE_TURN_MEMORY_MS)
        turn_memory_dir = 0;
    if (turn_memory_dir && count < 2U && line_detect_wide_rejects())
    {
        size_t recovered = line_detect_horizontal(frame_copy, points, PATH_CAPACITY,
            near_col, turn_memory_dir);
        if (recovered) count = recovered;
    }
#endif
#if LINE_FOLLOW_ANTI_JUMP_ENABLE
    if (pursuit_state.locked_exit || route_step != ROUTE_IDLE ||
        (junction_route[0] && !junction_route[route_index]))
    {
        jump_anchor = -1;
        jump_active = 0;
    }
    if (jump_anchor >= 0 && (jump_active ||
        (count && abs((int)points[0].col-jump_anchor)>LINE_ENTRY_JUMP_LIMIT_PX)))
    {
        if (!jump_active)
        {
            jump_active = 1U;
            jump_start = next.frame_tick;
        }
        count = line_detect_local(frame_copy,points,PATH_CAPACITY,jump_anchor,LINE_ENTRY_RESEARCH_PX);
        if (count < 2U)
        {
            uint32_t age = next.frame_tick-jump_start;
            next.diag.frame_id = ++frame_id;
            next.diag.pixel_count = (uint16_t)count;
            next.diag.lost_frames = ++lost_frames;
            next.diag.jump_ms = (uint16_t)(age*tick_seconds*1000.0f);
            next.jump_tick = jump_start;
            next.diag.jump_state = 2U;
            if (age < jump_limit_ticks && setpoint.status != PURE_PURSUIT_STOP)
            {
                next.command = jump_command;
                next.status = PURE_PURSUIT_TRACK;
                if (age >= jump_hold_ticks && next.command.target_vel > LINE_JUMP_RECOVERY_VEL)
                    next.command.target_vel = LINE_JUMP_RECOVERY_VEL;
            }
            else
            {
                next.diag.jump_state = 3U;
                next.diag.reason = STOP_NO_LINE;
                jump_active = 0U;
                jump_anchor = -1;
            }
            publish_setpoint(&next);
            return;
        }
        next.diag.jump_state = 1U;
        jump_active = 0;
    }
#endif
#if LINE_FOLLOW_SHORT_TURN_ENABLE
    int previous_near_col = near_col;
#endif
    near_col = -1;
    int seed = count && points[0].row >= MT9V03X_1_H - 1 - 2 * LINE_DETECT_ROW_STEP
        ? (int)points[0].col : -1;
    junction_detect(frame_copy);
    lost_frames = count ? 0U : lost_frames + 1U;
    next.diag.frame_id = ++frame_id;
    next.diag.lost_frames = lost_frames;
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
    if (pursuit_state.locked_exit == PURE_PURSUIT_EXIT_STRAIGHT)
        cfg.junction_clear_frames = STRAIGHT_CLEAR_FRAMES;
    if (observing)
    {
        pursuit_state.clear_frames = 0U;
        cfg.cruise_speed_mps = JUNCTION_APPROACH_MPS;
        cfg.junction_speed_mps = JUNCTION_APPROACH_MPS;
    }
    pursuit_state.turn_hint = 0;
#if LINE_FOLLOW_SHORT_TURN_ENABLE
    if (!approach && route_step == ROUTE_IDLE && !pursuit_state.locked_exit &&
        next.diag.jump_state <= 1U)
        pursuit_state.turn_hint = (int8_t)-turn_memory_dir;
#endif
    next.status = pure_pursuit_update(&pursuit_state, &cfg, ground_path,
        count, &junction, &next.command);
    if (observing) pursuit_state.clear_frames = 0U;

    if (next.status == PURE_PURSUIT_JUNCTION &&
        pursuit_state.locked_exit == PURE_PURSUIT_EXIT_STRAIGHT &&
        junction.detected && (projected_mask & PURE_PURSUIT_EXIT_STRAIGHT))
    {
        /* 同一次直行锁定时，若 probe_exit(0) 突然串到反侧斜支路导致角速度大幅反向跳变，
         * 拒绝覆盖直行指令，继续沿原直行方向穿过路口。 */
        if (straight_command_valid &&
            (next.frame_tick - straight_command_tick) * tick_seconds * 1000.0f <
                STRAIGHT_COMMAND_HOLD_MS &&
            next.command.target_omega * straight_command.target_omega < 0.0f &&
            fabsf(next.command.target_omega - straight_command.target_omega) > 1.5f)
        {
            next.command = straight_command;
        }
        else
        {
            straight_command = next.command;
            straight_command_tick = next.frame_tick;
            straight_command_valid = 1U;
        }
    }
    else if (pursuit_state.locked_exit != PURE_PURSUIT_EXIT_STRAIGHT)
    {
        straight_command_valid = 0U;
    }
    else if (next.status == PURE_PURSUIT_TRACK && straight_command_valid &&
        (next.frame_tick - straight_command_tick) * tick_seconds * 1000.0f <
            STRAIGHT_COMMAND_HOLD_MS)
    {
        /* During a brief crossing gap, reject a strong reversal or the
         * ambiguous approach target while the locked straight exit is hidden. */
        if ((observing && !(projected_mask & PURE_PURSUIT_EXIT_STRAIGHT)) ||
            (!approach && fabsf(next.command.target_omega) >= 1.2f &&
             next.command.target_omega * straight_command.target_omega < -0.3f))
            next.command = straight_command;
    }

    /* 路口锁定期间若只检出与锁定方向冲突的单侧出口，最多短时保持 5 帧；
     * 超过 5 帧说明已进入新的单侧弯道，立即解锁放行，避免把真弯道锁死。 */
    if (pursuit_state.locked_exit && junction_result.valid &&
        (junction_result.exit_mask & (junction_result.exit_mask - 1U)) == 0U &&
        junction_result.exit_mask != pursuit_state.locked_exit)
    {
        if (++conflict_exit_frames <= 5U)
        {
            pursuit_state.clear_frames = 0U;
            if (next.status == PURE_PURSUIT_TRACK && setpoint.status != PURE_PURSUIT_STOP &&
                setpoint.diag.locked_exit == pursuit_state.locked_exit)
            {
                next.command = setpoint.command;
            }
        }
        else
        {
            pursuit_state.locked_exit = 0U;
            pursuit_state.clear_frames = 0U;
            conflict_exit_frames = 0U;
            straight_command_valid = 0U;
        }
    }
    else
    {
        conflict_exit_frames = 0U;
    }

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
#if LINE_FOLLOW_SHORT_TURN_ENABLE
    if (consecutive_frame && next.status == PURE_PURSUIT_TRACK && !approach && !pursuit_state.locked_exit &&
        route_step == ROUTE_IDLE && setpoint.status == PURE_PURSUIT_TRACK &&
        !setpoint.diag.locked_exit && (next.diag.jump_state == 0U ||
            (turn_memory_dir && next.diag.jump_state == 1U)) &&
        (setpoint.diag.jump_state == 0U || setpoint.diag.jump_state == 4U ||
            (turn_memory_dir && (setpoint.diag.jump_state == 1U || setpoint.diag.jump_state == 2U))) &&
        next.frame_tick - setpoint.frame_tick < timeout_ticks)
    {
        pure_pursuit_command_t previous = setpoint.command;
        if (!turn_hold_frames) turn_start_tick = next.frame_tick;
        /* ???????????????????????? */
        uint8_t result = filter_short_turn(&next.command, &previous, ground_path, count);
        if (result == 1U)
        {
            next.diag.jump_state = 4U;
            next.diag.jump_ms = (uint16_t)((next.frame_tick - turn_start_tick) * tick_seconds * 1000.0f);
            near_col = previous_near_col;
            publish_setpoint(&next);
            return;
        }
        if (result == 2U)
        {
            next.status = PURE_PURSUIT_STOP;
            next.command = (pure_pursuit_command_t){0};
            next.diag.reason = STOP_NO_TARGET;
            next.diag.jump_state = 5U;
            next.diag.jump_ms = (uint16_t)((next.frame_tick - turn_start_tick) * tick_seconds * 1000.0f);
        }
    }
#endif
#if LINE_FOLLOW_SHORT_TURN_ENABLE
    if (next.status == PURE_PURSUIT_TRACK && !approach && !pursuit_state.locked_exit &&
        route_step == ROUTE_IDLE && fabsf(next.command.target_omega) >= LINE_TURN_PREVIOUS_OMEGA)
    {
        turn_memory_dir = next.command.target_omega > 0.0f ? -1 : 1;
        turn_memory_tick = next.frame_tick;
    }
    else if (approach || pursuit_state.locked_exit || route_step != ROUTE_IDLE)
        turn_memory_dir = 0;
#endif
    if (next.status != PURE_PURSUIT_STOP) near_col = seed;
#if LINE_FOLLOW_ANTI_JUMP_ENABLE
    if (next.status == PURE_PURSUIT_TRACK && seed >= 0 && !approach)
    {
        jump_anchor = seed;
        jump_command = next.command;
    }
    else if (next.status == PURE_PURSUIT_STOP || approach) jump_anchor = -1;
#endif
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
    else if (d.reason == STOP_NONE && d.frame_id && now - setpoint.frame_tick >= timeout_ticks)
        d.reason = STOP_CAMERA_TIMEOUT;
    else if (!d.frame_id && d.reason == STOP_NONE)
        d.reason = now - startup_tick >= timeout_ticks ? STOP_CAMERA_TIMEOUT : STOP_CAMERA_NOT_READY;

#if LINE_FOLLOW_ANTI_JUMP_ENABLE
    if (d.jump_state == 2U)
    {
        uint32_t age = now-setpoint.jump_tick;
        d.jump_ms = (uint16_t)(age*tick_seconds*1000.0f);
        if (age >= jump_limit_ticks)
        {
            d.jump_state = 3U;
            if (d.reason == STOP_NONE) d.reason = STOP_NO_LINE;
            setpoint.status = PURE_PURSUIT_STOP;
        }
    }
#endif
    if (!camera_ready || elapsed == 0U || elapsed >= timeout_ticks ||
        setpoint.status == PURE_PURSUIT_STOP || now - setpoint.frame_tick >= timeout_ticks)
    {
        chassis_stop();
        setpoint.status = PURE_PURSUIT_STOP;
        if (d.reason == STOP_NONE) d.reason = STOP_INVALID_PARAM;
        /* 首帧前等待不计停车，也不遮盖第一帧的故障。 */
        if (applied.reason != STOP_NONE && applied.reason != STOP_CAMERA_NOT_READY)
            d.reason = applied.reason;
        else if (d.reason != STOP_CAMERA_NOT_READY)
            ++d.stop_events;
        d.left_speed = -(float)motor_left.info.encode;
        d.right_speed = (float)motor_right.info.encode;
    }
    else
    {
        chassis_ctrl(setpoint.command.target_vel, setpoint.command.target_omega,
            (float)elapsed * tick_seconds);
        d.status = (uint8_t)setpoint.status;
        d.left_target = motor_left.target_speed;
        d.right_target = -motor_right.target_speed;
        d.left_speed = (float)motor_left.info.speed;
        d.right_speed = -(float)motor_right.info.speed;
    }
    applied = d;
#if LINE_FOLLOW_IMAGE_TX_ENABLE
    /* 一张图只绑定首次实际控制结果，不在中断内压缩或发送。 */
    image_slot_t *s = pending_image;
    if (s)
    {
        pending_image = NULL;
        s->diag = d;
        __dsync();
        s->ready = 1U;
        write_slot ^= 1U;
    }
#endif
}
#endif
