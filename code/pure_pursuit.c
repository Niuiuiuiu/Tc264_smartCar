#include "pure_pursuit.h"
#include <math.h>
#include "line_follow_task.h"
#include "car_cfg.h"

#define PP_MIN_DISTANCE_SQ (1e-6f)

static float distance_sq(ipm_ground_point_t point)
{
    return point.x * point.x + point.y * point.y;
}

static int usable_point(ipm_ground_point_t point)
{
    float dist_sq = distance_sq(point);
    return point.x > 0.0f && isfinite(dist_sq) && dist_sq >= PP_MIN_DISTANCE_SQ;
}

static int valid_config(const pure_pursuit_config_t *config)
{
    return config != NULL && config->lookahead_m > 0.0f &&
        isfinite(config->lookahead_m * config->lookahead_m) &&
        config->lookahead_m * config->lookahead_m >= PP_MIN_DISTANCE_SQ &&
        isfinite(config->cruise_speed_mps) && config->cruise_speed_mps > 0.0f &&
        isfinite(config->junction_speed_mps) && config->junction_speed_mps > 0.0f &&
        config->junction_speed_mps <= config->cruise_speed_mps &&
        isfinite(config->max_omega_radps) && config->max_omega_radps > 0.0f &&
        config->junction_clear_frames > 0U;
}

static uint8_t junction_exits(const pure_pursuit_junction_t *junction)
{
    uint8_t mask = 0U;
    if ((junction->exit_mask & PURE_PURSUIT_EXIT_STRAIGHT) && usable_point(junction->straight))
        mask |= PURE_PURSUIT_EXIT_STRAIGHT;
    if ((junction->exit_mask & PURE_PURSUIT_EXIT_LEFT) && usable_point(junction->left))
        mask |= PURE_PURSUIT_EXIT_LEFT;
    if ((junction->exit_mask & PURE_PURSUIT_EXIT_RIGHT) && usable_point(junction->right))
        mask |= PURE_PURSUIT_EXIT_RIGHT;
    return mask;
}

uint8_t pure_pursuit_select_exit(const pure_pursuit_state_t *state,
    const pure_pursuit_junction_t *junction)
{
    if (state == NULL || junction == NULL || !junction->detected) return 0U;
    uint8_t mask = junction_exits(junction);
    if (state->locked_exit != 0U) return mask & state->locked_exit;
    if (mask & PURE_PURSUIT_EXIT_STRAIGHT) return PURE_PURSUIT_EXIT_STRAIGHT;
    if (mask & PURE_PURSUIT_EXIT_LEFT) return PURE_PURSUIT_EXIT_LEFT;
    return mask & PURE_PURSUIT_EXIT_RIGHT;
}

/* 求从前视圆内到圆外的路径线段与圆的交点。 */
static ipm_ground_point_t circle_crossing(ipm_ground_point_t a,
    ipm_ground_point_t b, float radius_sq)
{
    float dx = b.x - a.x;
    float dy = b.y - a.y;
    float aa = dx * dx + dy * dy;
    float ab = a.x * dx + a.y * dy;
    float gap = radius_sq - distance_sq(a);
    if (aa > 0.0f)
    {
        float root = sqrtf(ab * ab + aa * gap);
        /* 按 ab 的符号选用等价公式，避免两个接近的数相减导致精度损失。 */
        float t = ab > 0.0f ? gap / (root + ab) : (root - ab) / aa;
        t = fminf(1.0f, fmaxf(0.0f, t));
        b.x = a.x + t * dx;
        b.y = a.y + t * dy;
    }
    return b;
}

/* 路径未到达前视圆时，以连续路径上最远的有效点为目标。 */
static int find_target(const ipm_ground_point_t *path, size_t count,
    const ipm_ground_point_t *exit, float radius_sq, int prefer_end, ipm_ground_point_t *out)
{
    size_t i;
    int found = 0;
    float farthest = 0.0f;
    ipm_ground_point_t previous = {0.0f, 0.0f};

    for (i = 0; i < count || (i == count && exit != NULL); ++i)
    {
        ipm_ground_point_t point = (i == count) ? *exit : path[i];
        if (!usable_point(point))
            break;
        float dist = distance_sq(point);
        if (dist >= radius_sq)
        {
            *out = found ? circle_crossing(previous, point, radius_sq) : point;
            return 1;
        }
        /* 路径折返时，短路径采用沿线末端，避免跳回之前的弯顶。 */
        if (prefer_end || dist >= farthest)
        {
            farthest = dist;
            *out = point;
        }
        previous = point;
        found = 1;
    }
    return found;
}

#if LINE_FOLLOW_CURVE_PREVIEW_ENABLE
/* 按弧长取近、远两段，限制观测范围，避免远处第二个弯抵消第一个弯。 */
static float preview_angle(const ipm_ground_point_t *p, size_t n)
{
    if (n < 3 || !usable_point(p[0])) return -1.0f;
    size_t end = 0, mid = 1;
    float length = 0.0f, walked = 0.0f;
    while (end+1 < n && usable_point(p[end+1]) && length < 0.32f)
    {
        float dx = p[end+1].x-p[end].x, dy = p[end+1].y-p[end].y;
        length += sqrtf(dx*dx+dy*dy);
        ++end;
    }
    if (end < 2 || length < 0.06f) return -1.0f;
    for (; mid < end-1; ++mid)
    {
        float dx = p[mid].x-p[mid-1].x, dy = p[mid].y-p[mid-1].y;
        walked += sqrtf(dx*dx+dy*dy);
        if (walked >= 0.5f*length) break;
    }
    float ax=p[mid].x-p[0].x, ay=p[mid].y-p[0].y;
    float bx=p[end].x-p[mid].x, by=p[end].y-p[mid].y;
    if (ax*ax+ay*ay < 0.0004f || bx*bx+by*by < 0.0004f) return -1.0f;
    return atan2f(fabsf(ax*by-ay*bx), ax*bx+ay*by)*57.29578f;
}
#endif

#if LINE_FOLLOW_WHEEL_LIMIT_ENABLE
/* 仅用于循迹前进指令。两轮速度为 v ± omega*b/2，平移共同速度保留差速。
 * 如果所需差速超过整个可用区间，才把角速度降到可实现的最大值。 */
static void limit_wheels(float *v, float *omega, uint8_t *limited)
{
    if (*v <= 0.0f) return;
    const float unit = 6.2831853f * CAR_WHEEL_RADIUS_M * 1000.0f /
        (LINE_FOLLOW_CONTROL_MS * CAR_ENCODER_COUNTS_PER_WHEEL_REV);
    const float lo = FOLLOW_MIN_WHEEL_SPEED * unit;
    const float hi = FOLLOW_MAX_WHEEL_SPEED * unit;
    const float max_rate = (hi - lo) / CAR_EFFECTIVE_TRACK_WIDTH_M;
    float rate = fmaxf(-max_rate, fminf(*omega, max_rate));
    float half_diff = 0.5f * fabsf(rate) * CAR_EFFECTIVE_TRACK_WIDTH_M;
    float speed = fmaxf(lo + half_diff, fminf(*v, hi - half_diff));
    *limited = speed != *v || rate != *omega;
    *v = speed;
    *omega = rate;
}
#endif

pure_pursuit_status_t pure_pursuit_update(pure_pursuit_state_t *state,
    const pure_pursuit_config_t *config, const ipm_ground_point_t *path,
    size_t count, const pure_pursuit_junction_t *junction,
    pure_pursuit_command_t *command)
{
    const ipm_ground_point_t *exit = NULL;
    ipm_ground_point_t target;
    float radius_sq;
    float target_dist_sq;
    float curvature;
    float speed;

    if (state) state->failure = PP_FAILURE_INVALID;
    if (command == NULL) return PURE_PURSUIT_STOP;
    *command = (pure_pursuit_command_t){0};
    if (state == NULL || !valid_config(config) || (path == NULL && count != 0U))
        return PURE_PURSUIT_STOP;

    uint8_t selected = pure_pursuit_select_exit(state, junction);
    if (junction != NULL && junction->detected)
    {
        state->clear_frames = 0U;
        if (!selected || (junction->path_exit && junction->path_exit != selected))
        {
            state->failure = PP_FAILURE_EXIT;
            return PURE_PURSUIT_STOP;
        }

        state->locked_exit = selected;
        /* 兼容只提供到路口中心的路径，已延伸的路径不能再折返到出口。 */
        if (!junction->path_exit)
        {
            if (selected == PURE_PURSUIT_EXIT_STRAIGHT) exit = &junction->straight;
            else if (selected == PURE_PURSUIT_EXIT_LEFT) exit = &junction->left;
            else exit = &junction->right;
        }
    }

    state->failure = PP_FAILURE_TARGET;
    float radius = config->lookahead_m;
    speed = selected ? config->junction_speed_mps : config->cruise_speed_mps;
    state->sharp_turn = state->wheel_limited = 0U;
#if LINE_FOLLOW_CURVE_PREVIEW_ENABLE
    float angle = preview_angle(path,count);
    state->sharp_turn = angle >= 45.0f;
    float level = angle < 0 ? 2.0f : angle <= 25.0f ?
        fmaxf(0.0f,(angle-10.0f)/15.0f) : 1.0f+fminf(1.0f,(angle-25.0f)/20.0f);
    /* 保持配置的前视半径。普通路径从直线 0.42 平滑过渡到急弯 0.28 m/s。 */
    if (!selected) speed = fminf(speed, 0.42f - 0.07f * level);
#endif
    radius_sq = radius*radius;
    if (!find_target(path, count, exit, radius_sq, LINE_FOLLOW_TARGET_GUARD_ENABLE, &target))
    {
        state->clear_frames = 0U;
        return PURE_PURSUIT_STOP;
    }
    if (!usable_point(target))
    {
        state->clear_frames = 0U;
        return PURE_PURSUIT_STOP;
    }
    /* 解锁计数只决定何时释放方向，等待期间继续跟踪当前帧的有效白线。 */
    if (!selected && state->locked_exit != 0U &&
        ++state->clear_frames >= config->junction_clear_frames)
    {
        state->locked_exit = 0U;
        state->clear_frames = 0U;
    }

    state->failure = PP_FAILURE_NONE;
    target_dist_sq = distance_sq(target);

    /* IPM 坐标系中，x 向前为正，y 向左为正，曲率 kappa = 2*y / (x*x + y*y)。 */

#if LINE_FOLLOW_TARGET_GUARD_ENABLE
    /* 首帧突缩只限速，不向已经消失的旧目标打方向。连续两帧才更新距离基准。 */
    /* 急弯的横向扫描可能折回车头下方。明显折返时截在最远点，避免反向打舵。 */
    if (target_dist_sq < radius_sq)
    {
        ipm_ground_point_t peak;
        if (find_target(path,count,exit,radius_sq,0,&peak) &&
            (target.y*peak.y < 0.0f || target_dist_sq < 0.64f*distance_sq(peak)))
        {
            target = peak;
            target_dist_sq = distance_sq(target);
        }
    }
    if (selected != state->last_exit) state->last_distance_sq = 0.0f;
    state->last_exit = selected;
    if (target_dist_sq < 0.25f*state->last_distance_sq && !state->short_pending)
    {
        state->short_pending = 1U;
        /* 首次突缩时优先本帧连续段的最远点，防止折返末端误导转向。 */
        find_target(path,count,exit,radius_sq,0,&target);
        target_dist_sq = distance_sq(target);
        speed = fminf(speed,0.30f);
    }
    else
    {
        state->short_pending = 0U;
        state->last_distance_sq = target_dist_sq;
    }
#endif
    curvature = 2.0f * target.y / target_dist_sq;
    if (target_dist_sq < radius_sq) speed *= sqrtf(target_dist_sq / radius_sq);
    if (curvature != 0.0f) speed = fminf(speed, config->max_omega_radps / fabsf(curvature));
#if LINE_FOLLOW_CURVE_PREVIEW_ENABLE
    /* 每个有效图像帧最多恢复 0.01 m/s，减速立即生效。 */
    if (state->last_speed > 0.0f) speed = fminf(speed,state->last_speed+0.01f);
#endif
    /* 先确定转向，再调整共同速度。补偿后不能再用新速度乘原曲率。 */
    float omega = speed * curvature;
#if LINE_FOLLOW_WHEEL_LIMIT_ENABLE
    limit_wheels(&speed, &omega, &state->wheel_limited);
#endif
    state->last_speed = speed;
    command->aim_x = target.x;
    command->aim_y = target.y;
    command->target_vel = speed;
    command->target_omega = omega;
    return selected ? PURE_PURSUIT_JUNCTION : PURE_PURSUIT_TRACK;
}