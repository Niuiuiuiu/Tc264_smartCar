#include "pure_pursuit.h"
#include <math.h>

#define PP_MIN_DISTANCE_SQ (1e-6f)
#define PP_NEAR_BLEND_START_M 0.02f
#define PP_NEAR_BLEND_END_M   0.06f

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
        config->junction_clear_frames > 0U &&
        (config->near_lookahead_m == 0.0f ||
         (config->near_lookahead_m > 0.0f && config->near_lookahead_m < config->lookahead_m &&
          config->near_lookahead_m * config->near_lookahead_m >= PP_MIN_DISTANCE_SQ)) &&
        isfinite(config->max_lateral_accel_mps2) && config->max_lateral_accel_mps2 >= 0.0f;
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
    const ipm_ground_point_t *exit, float radius_sq, ipm_ground_point_t *out)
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
            /* 圆外首点没有连续的入口段，不能据此给出巡航速度。 */
            if (!found && dist > radius_sq) return 0;
            *out = found ? circle_crossing(previous, point, radius_sq) : point;
            return 1;
        }
        if (dist >= farthest)
        {
            farthest = dist;
            *out = point;
        }
        previous = point;
        found = 1;
    }
    return found;
}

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

        /* 兼容只提供到路口中心的路径，已延伸的路径不能再折返到出口。 */
        if (!junction->path_exit)
        {
            if (selected == PURE_PURSUIT_EXIT_STRAIGHT) exit = &junction->straight;
            else if (selected == PURE_PURSUIT_EXIT_LEFT) exit = &junction->left;
            else exit = &junction->right;
        }
    }

    state->failure = PP_FAILURE_TARGET;
    radius_sq = config->lookahead_m * config->lookahead_m;
    if (!find_target(path, count, exit, radius_sq, &target))
    {
        state->clear_frames = 0U;
        return PURE_PURSUIT_STOP;
    }
    if (!usable_point(target))
    {
        state->clear_frames = 0U;
        return PURE_PURSUIT_STOP;
    }
    if (selected) state->locked_exit = selected;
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
    curvature = 2.0f * target.y / target_dist_sq;
    float peak = fabsf(curvature);
    if (config->near_lookahead_m > 0.0f)
    {
        /* 远点预判入弯。近点已经明显偏离时，防止锯齿的下一折拉偏本次转向。
         * 近点还在正前方时保持远点指令，避免等到直角跟前才转。 */
        ipm_ground_point_t near_target;
        float near_sq = config->near_lookahead_m * config->near_lookahead_m;
        if (target_dist_sq > near_sq && find_target(path, count, exit, near_sq, &near_target))
        {
            float near_curvature = 2.0f * near_target.y / distance_sq(near_target);
            float weight = (fabsf(near_target.y) - PP_NEAR_BLEND_START_M) /
                (PP_NEAR_BLEND_END_M - PP_NEAR_BLEND_START_M);
            weight = fminf(1.0f, fmaxf(0.0f, weight));
            /* 同向时不削弱远点已经预判到的急弯。 */
            if (curvature * near_curvature <= 0.0f || fabsf(near_curvature) > peak)
                curvature += weight * (near_curvature - curvature);
            peak = fmaxf(peak, fabsf(near_curvature));
        }
    }
    speed = selected ? config->junction_speed_mps : config->cruise_speed_mps;
    if (target_dist_sq < radius_sq) speed *= sqrtf(target_dist_sq / radius_sq);

    /* a = v^2 * |k|。连续反向弯中，两次转向相消时也要提前限速。 */
    if (config->max_lateral_accel_mps2 > 0.0f && peak > 0.0f)
        speed = fminf(speed, sqrtf(config->max_lateral_accel_mps2 / peak));
    if (curvature != 0.0f) speed = fminf(speed, config->max_omega_radps / fabsf(curvature));
    command->target_vel = speed;
    command->target_omega = speed * curvature;
    return selected ? PURE_PURSUIT_JUNCTION : PURE_PURSUIT_TRACK;
}