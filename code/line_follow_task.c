#include "line_follow_task.h"

#if LINE_FOLLOW_ENABLE
#include <string.h>
#include <math.h>
#include "car_cfg.h"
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
#define PATH_CAPACITY (sizeof(points) / sizeof(points[0]))
#define EXIT_CAPACITY ((MT9V03X_1_W + LINE_DETECT_ROW_STEP - 1U) / LINE_DETECT_ROW_STEP)

typedef struct
{
    pure_pursuit_command_t command;  //给底盘的速度指令和角速度指令
    pure_pursuit_status_t status;   //循迹状态 普通循迹 TRACK、路口循迹 JUNCTION，或停车 STOP。
    uint32_t memory_tick, memory_epoch;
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
#if LINE_FOLLOW_ANTI_JUMP_ENABLE
#define ENTRY_RECOVERY_FRAMES 3U // 调大可抑制误恢复，但停车等待更久
static line_history_t history;
static line_history_t recovery_anchor;

/* 三帧必须对应同一候选入口。用第一帧作锚，不能靠逐帧小跳移到另一条线。 */
static uint8_t same_recovery_entry(const line_history_t *sample)
{
    int matches = 0;
    for (int i = 0; i < 6; ++i)
    {
        if (!(sample->valid_mask & recovery_anchor.valid_mask & (1U << i))) continue;
        int delta = sample->col[i] - recovery_anchor.col[i];
        if (delta < -LINE_ENTRY_NEAR_PX || delta > LINE_ENTRY_NEAR_PX) return 0U;
        ++matches;
    }
    return matches >= 2;
}
#else
static int near_col = -1;
#endif
static uint32_t last_control_tick;
static uint32_t timeout_ticks;
static float tick_seconds;
#if LINE_FOLLOW_PATH_MEMORY_ENABLE
/* 中断复用本周期左右轮实际增量，坐标系与 IPM 一致，向前为 x 正、向左为 y 正。
 * 仅累计无符号计数，短窗口内相减允许计数器自然回绕。 */
typedef struct { uint32_t left, right, epoch; } path_odo_t;
static volatile path_odo_t path_odo;
static uint32_t memory_ticks;
static struct {
    ipm_ground_point_t path[PATH_CAPACITY];
    size_t count;
    path_odo_t origin;
    uint32_t tick;
    float distance_sq, omega;
    ipm_ground_point_t recovery_entry;
    uint8_t active, recovery;
} memory;
static ipm_ground_point_t remaining[PATH_CAPACITY];

static path_odo_t read_odo(void)
{
    uint32_t saved = interrupt_global_disable();
    path_odo_t value = path_odo;
    interrupt_global_enable(saved);
    return value;
}

/* 将可信帧中的路径按窗口内差速圆弧运动变换到当前车体，不反复改写原点集。 */
static size_t project_memory(path_odo_t now)
{
    const float scale = 6.2831853f * CAR_WHEEL_RADIUS_M / CAR_ENCODER_COUNTS_PER_WHEEL_REV;
    float left = (float)(int32_t)(now.left-memory.origin.left)*scale;
    float right = (float)(int32_t)(now.right-memory.origin.right)*scale;
    float angle = (right-left)/CAR_EFFECTIVE_TRACK_WIDTH_M;
    float ds = 0.5f*(right+left);
    float c = cosf(angle), s = sinf(angle);
    float dx = fabsf(angle)<0.0001f ? ds : ds*s/angle;
    float dy = fabsf(angle)<0.0001f ? ds*angle*0.5f : ds*(1.0f-c)/angle;
    size_t used = 0U;
    for (size_t i=0; i<memory.count; ++i)
    {
        float x=memory.path[i].x-dx, y=memory.path[i].y-dy;
        float ahead=c*x+s*y;
        if (ahead <= 0.005f)
        {
            if (used) break;
            continue;
        }
        remaining[used++] = (ipm_ground_point_t){ahead,c*y-s*x};
    }
    return used;
}

/* 仅在普通路径上接管。分叉、终点和投影失败仍由原状态机处理。
 * 返回 1 表示本帧已作出决定，禁止用预测结果更新视觉历史。 */
static int try_memory(line_follow_setpoint_t *next, size_t count, path_odo_t now)
{
    if (!memory.count) return 0;
    uint32_t age = next->frame_tick-memory.tick;
    int valid = age < memory_ticks && now.epoch == memory.origin.epoch;
    size_t n = valid ? project_memory(now) : 0U;
    pure_pursuit_state_t trial = pursuit_state;
    pure_pursuit_command_t cmd = {0};
    uint8_t cause = PATH_LIVE;
    if (!count) cause = PATH_MISSING;
    else if (pure_pursuit_update(&trial,&pursuit_cfg,ground_path,count,NULL,&cmd) == PURE_PURSUIT_STOP)
        cause = PATH_SHORT;
    else if (count*2U < memory.count && fabsf(memory.omega)>1.0f &&
             cmd.target_omega*memory.omega < 0.0f) cause = PATH_REVERSE;
    else if (memory.count >= 10U && count < PATH_MEMORY_MIN_POINTS) cause = PATH_SHORT;
    else if (cmd.aim_x*cmd.aim_x+cmd.aim_y*cmd.aim_y < 0.25f*memory.distance_sq)
        cause = PATH_NEAR;

    if (cause == PATH_LIVE && !memory.active) return 0;
    /* 短路径若仍与历史入口重合且朝向一致，可用两张独立实测帧确认。
     * 到期当拍只允许切回已确认的新路径，绝不延长历史指令。 */
    if ((cause == PATH_LIVE || (cause == PATH_NEAR && cmd.target_omega*memory.omega >= 0.0f)) &&
        count >= PATH_MEMORY_MIN_POINTS && now.epoch == memory.origin.epoch)
    {
        /* 找回时要求入口接近原路径，防止横跳到相邻直线。 */
        float best = 1.0f;
        for (size_t i=0; i<n; ++i)
        {
            float x=ground_path[0].x-remaining[i].x, y=ground_path[0].y-remaining[i].y;
            best=fminf(best,x*x+y*y);
        }
        float ex = ground_path[0].x-memory.recovery_entry.x;
        float ey = ground_path[0].y-memory.recovery_entry.y;
        int consistent = memory.recovery && ex*ex+ey*ey <= 0.035f*0.035f;
        if (best <= 0.05f*0.05f || (consistent && !valid))
        {
            memory.recovery_entry = ground_path[0];
            memory.recovery = consistent ? memory.recovery+1U : 1U;
            if (memory.recovery >= PATH_RECOVERY_FRAMES)
            {
                memory.active = 0U;
                memory.recovery = 0U;
                return 0;
            }
        }
        else memory.recovery = 0U;
    }
    else memory.recovery = 0U;
    next->diag.path_cause = cause ? cause : PATH_VERIFY;
    next->diag.path_age_ms = (float)age*tick_seconds*1000.0f;
    next->diag.memory_points = (uint8_t)n;
    next->diag.ground_count = (uint16_t)count;
    next->memory_tick = memory.tick;
    next->memory_epoch = memory.origin.epoch;
    memory.active = 1U;
    junction_confirm_frames = 0U;
    reset_observation();
    if (valid && n >= 2U)
    {
        pure_pursuit_config_t cfg = pursuit_cfg;
        cfg.cruise_speed_mps = cfg.junction_speed_mps = 0.28f;
        trial = pursuit_state;
        next->status = pure_pursuit_update(&trial,&cfg,remaining,n,NULL,&next->command);
        if (next->status == PURE_PURSUIT_TRACK)
        {
            next->diag.using_memory = 1U;
            return 1;
        }
    }
    next->diag.path_cause = PATH_EXPIRED;
    next->diag.reason = count ? STOP_NO_TARGET : STOP_NO_LINE;
    memory.count = 0U;
    return 1;
}
#endif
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
    uint8_t overlay[48], visible;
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
    s->visible = 0U;
#if LINE_FOLLOW_PATH_MEMORY_ENABLE
    for (unsigned i=0; i<next->diag.memory_points; ++i)
    {
        float x,y;
        if (ipm_ground_to_uv(remaining[i].x,remaining[i].y,&x,&y)==IPM_OK &&
            x>=0 && x<=187 && y>=0 && y<=119)
        {
            s->overlay[2*s->visible] = (uint8_t)(x+0.5f);
            s->overlay[2*s->visible+1] = (uint8_t)(y+0.5f);
            ++s->visible;
        }
    }
#endif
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
    /* TC01 模式高位表示附带路径状态及可见历史点，I0-I16 顺序不变。 */
    unsigned pos = 89+n;
    packet[pos++] = d->using_memory;
    packet[pos++] = d->path_cause;
    packet[pos++] = d->memory_points;
    packet[pos++] = (uint8_t)fminf(255.0f,d->path_age_ms);
    packet[pos++] = s->visible;
    memcpy(packet+pos,s->overlay,2U*s->visible);
    pos = encode_image(s,pos+2U*s->visible);
    packet[18] |= 0x80U;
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
#if LINE_FOLLOW_IMAGE_TX_ENABLE
    image_slot_t *staged = stage_image(next);
#endif
    if (next->status == PURE_PURSUIT_STOP)
    {
        pursuit_state.last_distance_sq = pursuit_state.last_speed = 0.0f;
        pursuit_state.short_pending = pursuit_state.sharp_turn = 0U;
    }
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
#if LINE_FOLLOW_EXIT_GRACE_ENABLE
    /* 仅容忍视觉出口短暂缺失，不掩盖投影失败，不改选其他方向。 */
    (void)distance;
    (void)use_route;
    if (exit_lost_frames <= EXIT_GRACE_FRAMES && count >= 2U &&
        !(junction_result.exit_mask & locked))
        junction->detected = 0U;
#elif !LINE_FOLLOW_DELAYED_ROUTE_ENABLE
    /* 原版只记录 I16，不改变出口锁定或停车行为。 */
    (void)distance;
    (void)count;
    (void)use_route;
#else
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
#endif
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
#if LINE_FOLLOW_DELAYED_ROUTE_ENABLE
        /* 默认选路时，远处的左右分叉可能在接近后才露出直行线。 */
        if (!use_route && straight_frames < LINE_FOLLOW_JUNCTION_CONFIRM_FRAMES &&
            (distance > JUNCTION_DECIDE_M ||
             ((junction->exit_mask & PURE_PURSUIT_EXIT_STRAIGHT) && distance > JUNCTION_HOLD_M)))
        {
            junction->detected = 0U;
            return 1U;
        }
#endif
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

#if LINE_FOLLOW_PATH_MEMORY_ENABLE
    memset(&memory,0,sizeof(memory));
    path_odo = (path_odo_t){0};
    memory_ticks = (uint32_t)((uint64_t)frequency * PATH_MEMORY_TIMEOUT_MS / 1000U);
#endif
    applied = (line_follow_diagnostics_t){0};
    setpoint = (line_follow_setpoint_t){0};
    frame_id = lost_frames = 0U;
    reset_observation();
    camera_ready = 0U;
#if LINE_FOLLOW_ANTI_JUMP_ENABLE
    history = (line_history_t){0}; // 只有任务重新初始化才允许重新全图选线
#else
    near_col = -1;
#endif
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
#if LINE_FOLLOW_PATH_MEMORY_ENABLE
        memory.count = 0U;
#endif
        reset_observation();
        lost_frames = 0U;
#if LINE_FOLLOW_ANTI_JUMP_ENABLE
        history.confirm_frames = 0U; // 断帧打断连续确认，保留停车前的原线
#else
        near_col = -1;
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
#if LINE_FOLLOW_ANTI_JUMP_ENABLE
        history.confirm_frames = 0U; // 断帧打断连续确认，保留停车前的原线
#else
        near_col = -1;
#endif
        reset_observation();
        next.diag.reason = STOP_CAMERA_TIMEOUT;
        lost_frames = 0U;
        publish_setpoint(&next);
        return;
    }

#if LINE_FOLLOW_ANTI_JUMP_ENABLE
    line_history_t sample;
    count = line_detect_tracked(frame_copy, points, PATH_CAPACITY, &history, &sample);
#else
    count = line_detect_with_hint(frame_copy, points, PATH_CAPACITY, near_col);
    near_col = -1;
    int seed = count && points[0].row >= MT9V03X_1_H - 1 - 2 * LINE_DETECT_ROW_STEP
        ? (int)points[0].col : -1;
#endif
    junction_detect(frame_copy);
    lost_frames = count ? 0U : lost_frames + 1U;
    next.diag.frame_id = ++frame_id;
    next.diag.lost_frames = lost_frames;
    next.diag.pixel_count = (uint16_t)count;
    next.diag.wide_rejects = line_detect_wide_rejects();
    next.diag.exit_mask = junction_result.exit_mask;
#if LINE_FOLLOW_PATH_MEMORY_ENABLE
    path_odo_t pose = read_odo();
    size_t projected = build_ground_path(count);
    int ordinary = !junction_result.valid && !pursuit_state.locked_exit &&
        route_step == ROUTE_IDLE && (!junction_route[0] || junction_route[route_index]) &&
        projected == count;
#if LINE_FOLLOW_ANTI_JUMP_ENABLE
    if (history.lost_frames) ordinary = 0;
#endif
    if (!ordinary) memory.count = 0U;
    else if (try_memory(&next,projected,pose))
    {
#if LINE_FOLLOW_ANTI_JUMP_ENABLE
        if (next.status == PURE_PURSUIT_STOP && history.valid_mask)
        {
            history.lost_frames = 1U;
            history.confirm_frames = 0U;
        }
#endif
        publish_setpoint(&next);
        return;
    }
#endif
#if LINE_FOLLOW_ANTI_JUMP_ENABLE
    if (history.valid_mask)
    {
        if (!count)
        {
            if (history.lost_frames < UINT8_MAX) ++history.lost_frames;
            history.confirm_frames = 0U;
        }
        else if (history.lost_frames)
        {
            if (!history.confirm_frames || !same_recovery_entry(&sample))
            {
                recovery_anchor = sample;
                history.confirm_frames = 1U;
            }
            else if (history.confirm_frames < ENTRY_RECOVERY_FRAMES)
                ++history.confirm_frames;
        }
        /* 丢线或尚未连续找回原线时保持停车，不推进选路、终点计数或覆盖参考列。 */
        if (history.lost_frames && history.confirm_frames < ENTRY_RECOVERY_FRAMES &&
            !(junction_route[0] && !junction_route[route_index] && !count))
        {
            reset_observation();
            pursuit_state.clear_frames = 0U;
            next.diag.reason = STOP_NO_LINE;
            publish_setpoint(&next);
            return;
        }
    }
#endif
    /* 分叉前已有完整的入口段，横向路径的行号不一定单调。
     * 投影中断时只使用有效前缀，不锁定断点之后的出口。 */
    size_t pixel_count = count;
#if LINE_FOLLOW_PATH_MEMORY_ENABLE
    count = projected;
#else
    count = build_ground_path(pixel_count);
#endif
    junction = count == pixel_count ? build_ground_junction(&junction_result)
                                    : (pure_pursuit_junction_t){0};
    next.diag.ground_count = (uint16_t)count;
    uint8_t projected_mask = junction.exit_mask;
    uint8_t approach = junction.detected;
    uint8_t route_ready;
#if !LINE_FOLLOW_DELAYED_ROUTE_ENABLE
    /* 原版先确认路口，再投影中心；距离仅用于 I15。 */
    route_ready = prepare_route(&junction, count, next.diag.junction_x_m);
#endif
    if (approach)
    {
        if (ipm_point_to_ground(&junction_result.center, &ground_path[count]) != IPM_OK)
        {
#if LINE_FOLLOW_DELAYED_ROUTE_ENABLE
            reset_observation();
#else
            next.diag.exit_lost_frames = exit_lost_frames;
#endif
            pursuit_state.clear_frames = 0U;
            next.diag.reason = STOP_IPM_FAILED;
            publish_setpoint(&next);
            return;
        }
        next.diag.junction_x_m = ground_path[count].x;
    }
#if LINE_FOLLOW_DELAYED_ROUTE_ENABLE
    route_ready = prepare_route(&junction, count, next.diag.junction_x_m);
#endif
    if (!route_ready)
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
#if LINE_FOLLOW_DELAYED_ROUTE_ENABLE || LINE_FOLLOW_EXIT_GRACE_ENABLE
    uint8_t observing = approach && !junction.detected &&
        (LINE_FOLLOW_DELAYED_ROUTE_ENABLE || exit_lost_frames != 0U);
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
#else
    next.status = pure_pursuit_update(&pursuit_state, &pursuit_cfg, ground_path,
        count, &junction, &next.command);
#endif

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
#if LINE_FOLLOW_ANTI_JUMP_ENABLE
    /* 仅提交本帧有效的入口，投影失败、停车或横向延伸均不能带偏历史。 */
    if (next.status != PURE_PURSUIT_STOP && sample.valid_mask)
    {
#if LINE_FOLLOW_TURN_SEARCH_ENABLE
        /* 只从连续有效入口估计横移，丢线后禁止外推。 */
        for (int j=0; j<LINE_HISTORY_ROWS && !history.lost_frames; ++j)
        {
            if (!(history.valid_mask & sample.valid_mask & (1U<<j))) continue;
            int shift = sample.col[j]-history.col[j];
            sample.shift = (int16_t)(shift > 15 ? 15 : shift < -15 ? -15 : shift);
            break;
        }
        sample.turn = pursuit_state.sharp_turn || next.command.target_omega > 1.6f ||
                      next.command.target_omega < -1.6f;
#endif
        history = sample;
    }
#else
    if (next.status != PURE_PURSUIT_STOP) near_col = seed;
#endif
#if LINE_FOLLOW_PATH_MEMORY_ENABLE
    /* 只保存真实、无分叉、未截断的路径，短帧和预测结果不能续期。 */
    if (ordinary && next.status == PURE_PURSUIT_TRACK && count >= PATH_MEMORY_MIN_POINTS &&
        count <= PATH_CAPACITY)
    {
        memcpy(memory.path,ground_path,count*sizeof(ground_path[0]));
        memory.count = count;
        memory.origin = pose;
        memory.tick = next.frame_tick;
        memory.omega = next.command.target_omega;
        memory.distance_sq = next.command.aim_x*next.command.aim_x + next.command.aim_y*next.command.aim_y;
        memory.active = memory.recovery = 0U;
    }
    else memory.count = 0U;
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

#if LINE_FOLLOW_PATH_MEMORY_ENABLE
    /* 即使主循环未发布下一帧，中断也必须按原图时间独立终止预测。 */
    if (d.using_memory)
    {
        d.path_age_ms = (float)(now-setpoint.memory_tick)*tick_seconds*1000.0f;
        if (d.reason != STOP_NONE || now-setpoint.memory_tick >= memory_ticks ||
            path_odo.epoch != setpoint.memory_epoch)
        {
            if (d.reason == STOP_NONE) d.reason = STOP_NO_TARGET;
            d.path_cause = PATH_EXPIRED;
            d.using_memory = 0U;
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
#if LINE_FOLLOW_PATH_MEMORY_ENABLE
    /* speed 已统一前进为正。异常采样使旧快照失效，不额外读取编码器。 */
    if (d.reason != STOP_NONE || !isfinite(d.left_speed) || !isfinite(d.right_speed) ||
        fabsf(d.left_speed)>600.0f || fabsf(d.right_speed)>600.0f)
    {
        ++path_odo.epoch;
        if (d.using_memory)
        {
            drv_motor_set_duty(&motor_left.info,0U);
            drv_motor_set_duty(&motor_right.info,0U);
            lib_pid_reset(&motor_left.pid);
            lib_pid_reset(&motor_right.pid);
            setpoint.status = PURE_PURSUIT_STOP;
            d.status = PURE_PURSUIT_STOP;
            d.left_target = d.right_target = 0.0f;
            d.reason = STOP_NO_TARGET;
            d.path_cause = PATH_EXPIRED;
            d.using_memory = 0U;
            ++d.stop_events;
        }
    }
    else
    {
        path_odo.left += (uint32_t)(int32_t)d.left_speed;
        path_odo.right += (uint32_t)(int32_t)d.right_speed;
    }
#endif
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
